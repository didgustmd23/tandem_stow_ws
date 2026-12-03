#!/usr/bin/env python3
"""로봇 한 대의 가제보↔ROS 중계(ros_gz_bridge·ros_gz_image)를 프로세스 두 개로 합친다(시뮬레이션 전용).

Clearpath 생성기(clearpath_generator_gz)는 센서마다 parameter_bridge·image_bridge 프로세스를 따로 만든다(조작 로봇
한 대에 parameter_bridge 8개 + image_bridge 5개). 4대를 띄우면 중계 프로세스가 50개를 넘고, 프로세스마다 ROS·DDS
라이브러리와 통신 버퍼를 따로 들어 약 4 GB를 썼다(docs/fleet.md 2절). 실제 로봇에는 이 중계가 없다(센서 드라이버가 바로 낸다).

하는 일(생성기를 돌린 뒤, 로봇을 만들기 전에 부른다. 생성 파일은 로봇을 만들 때마다 다시 쓰이므로 매번 부른다):
  1. robots/<id>/platform·sensors/launch/*.launch.py에서 중계 노드를 찾아(ast로 읽는다) 그 노드를 띄우지 않게 지운다
  2. 그 설정을 모아 parameter_bridge 설정 파일 하나(robots/<id>/sensors/config/merged_bridges.yaml)로 쓴다.
     인자 형식(topic@ros_type[gz_type)과 이름공간·remap은 절대 ROS 토픽 이름으로 풀어 넣는다
  3. image_bridge는 토픽과 remap을 모아 한 프로세스로 띄울 명령 인자를 쓴다(robots/<id>/sensors/config/merged_images.args)
  --extra 'gz_topic@ros_type[gz_type' 로 생성기가 모르는 중계(집게 센서·적재 광선)도 같은 설정에 넣는다.
  --lidar-depth N 으로 2D 라이다 중계의 발행 큐 깊이를 정한다(예전에는 생성기가 띄운 중계를 끄고 다시 띄워 바꿨다).
  --lazy-cameras 로 카메라 영상을 image_bridge 대신 parameter_bridge로 넘기고, 카메라 중계를 모두 lazy로 둔다.
    image_bridge는 가제보 토픽을 늘 구독해, 아무도 보지 않는 카메라도 가제보가 계속 그렸다(docs/fleet.md 7절).
중계 프로세스는 생성기 출력과 같은 enclave(platform_<id>)로 띄운다: cmd_vel 중계가 보호 이름을 쓴다(scripts/sim_fleet.sh).

사용: merge_bridges.py <robot_dir> [--extra 인자 ...] [--lidar-depth N] [--lazy-cameras] [--dry-run]
"""
import argparse
import ast
import glob
import os
import sys

import yaml

PACKAGES = ('ros_gz_bridge', 'ros_gz_image')
DIRECTION = {'[': 'GZ_TO_ROS', ']': 'ROS_TO_GZ', '@': 'BIDIRECTIONAL'}


def literal(node):
    try:
        return ast.literal_eval(node)
    except ValueError:
        return None


def find_bridges(tree):
    """`이름 = Node(package='ros_gz_bridge', ...)` 꼴의 대입을 찾는다. (변수 이름, 인자 dict) 목록."""
    found = []
    for stmt in ast.walk(tree):
        if not (isinstance(stmt, ast.Assign) and isinstance(stmt.value, ast.Call)):
            continue
        call = stmt.value
        if getattr(call.func, 'id', None) != 'Node':
            continue
        kw = {k.arg: literal(k.value) for k in call.keywords}
        if kw.get('package') in PACKAGES and len(stmt.targets) == 1:
            found.append((stmt.targets[0].id, kw))
    return found


def resolve(name, namespace):
    """노드 이름공간 기준의 ROS 이름을 절대 이름으로."""
    if name.startswith('/'):
        return name
    ns = '/' + namespace.strip('/') if namespace.strip('/') else ''
    return f'{ns}/{name}'


def remap_table(kw):
    ns = kw.get('namespace') or ''
    return {resolve(src, ns): resolve(dst, ns) for src, dst in (kw.get('remappings') or [])}


def parse_arg(arg):
    """'topic@ros_type[gz_type' → (topic, ros_type, gz_type, 방향)."""
    topic, rest = arg.split('@', 1)
    for sep in '[]@':
        if sep in rest:
            ros_type, gz_type = rest.split(sep, 1)
            return topic, ros_type, gz_type, DIRECTION[sep]
    raise ValueError(f'중계 인자를 읽지 못했다: {arg}')


def entries_of(kw, robot_dir):
    """parameter_bridge 노드 하나를 설정 항목 목록으로."""
    ns = kw.get('namespace') or ''
    remap = remap_table(kw)
    out = []
    for arg in kw.get('arguments') or []:
        topic, ros_type, gz_type, direction = parse_arg(arg)
        ros = resolve(topic, ns)
        out.append(dict(ros_topic_name=remap.get(ros, ros), gz_topic_name=topic, ros_type_name=ros_type,
                        gz_type_name=gz_type, direction=direction))
    for params in kw.get('parameters') or []:
        path = (params or {}).get('config_file')
        if not path:
            continue
        for e in yaml.safe_load(open(path)) or []:
            e = dict(e)
            ros = resolve(e['ros_topic_name'], ns)
            e['ros_topic_name'] = remap.get(ros, ros)
            out.append(e)
        leftover = {k: v for k, v in params.items() if k not in ('config_file', 'use_sim_time')}
        if leftover:
            sys.exit(f'합치지 못하는 중계 매개변수가 있다({kw.get("name")}): {leftover}')
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('robot_dir')
    ap.add_argument('--extra', nargs='*', default=[])
    ap.add_argument('--lidar-depth', type=int, help='2D 라이다 중계의 발행 큐 깊이(publisher_queue). 주지 않으면 중계 기본값')
    ap.add_argument('--lazy-cameras', action='store_true',
                    help='카메라 영상도 parameter_bridge로 넘기고 카메라 중계를 lazy로(받는 노드가 없으면 가제보가 그리지 않는다)')
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    robot_dir = os.path.abspath(a.robot_dir)
    entries, images, image_remaps, image_entries = [], [], [], []
    edits = {}
    for path in sorted(glob.glob(os.path.join(robot_dir, 'platform', 'launch', '*.launch.py'))
                       + glob.glob(os.path.join(robot_dir, 'sensors', 'launch', '*.launch.py'))):
        src = open(path).read()
        found = find_bridges(ast.parse(src))
        if not found:
            continue
        for var, kw in found:
            if kw['package'] == 'ros_gz_bridge':
                entries += entries_of(kw, robot_dir)
            else:
                images += kw.get('arguments') or []
                image_remaps += [f'{s}:={d}' for s, d in remap_table(kw).items()]
                remap = remap_table(kw)
                for topic in kw.get('arguments') or []:
                    ros = resolve(topic, kw.get('namespace') or '')
                    image_entries.append(dict(ros_topic_name=remap.get(ros, ros), gz_topic_name=topic,
                                              ros_type_name='sensor_msgs/msg/Image', gz_type_name='gz.msgs.Image',
                                              direction='GZ_TO_ROS'))
                if any(set(p or {}) - {'use_sim_time'} for p in kw.get('parameters') or []):
                    sys.exit(f'합치지 못하는 영상 중계 매개변수가 있다({kw.get("name")}): {kw["parameters"]}')
        # 그 노드를 띄우는 줄(ld.add_action(<변수>))만 지운다. 정의는 남겨도 쓰이지 않는다
        lines = [ln for ln in src.splitlines(keepends=True)
                 if ln.strip() not in {f'ld.add_action({v})' for v, _ in found}]
        if len(src.splitlines()) - len(lines) != len(found):
            sys.exit(f'{path}: 중계 노드 {len(found)}개 중 띄우는 줄을 모두 찾지 못했다')
        edits[path] = ''.join(lines)
    for arg in a.extra:
        topic, ros_type, gz_type, direction = parse_arg(arg)
        entries.append(dict(ros_topic_name=topic, gz_topic_name=topic, ros_type_name=ros_type,
                            gz_type_name=gz_type, direction=direction))
    if a.lazy_cameras:
        # 영상도 parameter_bridge로 넘기고, 카메라 중계(영상·보정값·점구름)는 ROS 쪽에 받는 노드가 있을 때만 가제보를 구독한다.
        # 가제보는 구독이 없는 렌더 센서를 그리지 않으므로, 아무도 보지 않는 카메라의 렌더 비용이 사라진다.
        # 압축 영상(image_transport)은 없어진다. 관제 중계는 원본 영상을 받아 스스로 JPEG로 바꾼다
        entries += image_entries
        images, image_remaps = [], []
        for e in entries:
            if '/sensors/camera_' in e['ros_topic_name'] and e['direction'] == 'GZ_TO_ROS':
                e['lazy'] = True
    if a.lidar_depth:
        for e in entries:
            if '/sensors/lidar2d_' in e['ros_topic_name']:
                e['publisher_queue'] = a.lidar_depth
    seen = set()
    for e in entries:
        key = (e['ros_topic_name'], e['gz_topic_name'], e['direction'])
        if key in seen:
            sys.exit(f'같은 중계가 두 번 나온다: {key}')
        seen.add(key)
    cfg = os.path.join(robot_dir, 'sensors', 'config')
    if a.dry_run:
        print(yaml.safe_dump(entries, sort_keys=False, allow_unicode=True))
        print('image_bridge', ' '.join(images), '--ros-args', ' '.join(f'-r {r}' for r in image_remaps))
        print('고칠 파일:', ', '.join(os.path.relpath(p, robot_dir) for p in edits))
        return
    for path, text in edits.items():
        open(path, 'w').write(text)
    with open(os.path.join(cfg, 'merged_bridges.yaml'), 'w') as f:
        f.write('# scripts/merge_bridges.py가 생성기 출력에서 모은 것. 고치지 않는다(로봇을 만들 때마다 다시 쓴다)\n')
        yaml.safe_dump(entries, f, sort_keys=False, allow_unicode=True)
    with open(os.path.join(cfg, 'merged_images.args'), 'w') as f:
        f.write(' '.join(images + ['--ros-args'] + [x for r in image_remaps for x in ('-r', r)]) + '\n')
    lazy = sum(1 for e in entries if e.get('lazy'))
    print(f'[merge_bridges] {os.path.basename(robot_dir)}: 중계 {len(entries)}개(받는 노드가 있을 때만 {lazy}개) '
          f'→ parameter_bridge 1개, 영상 {len(images)}개 → image_bridge {1 if images else 0}개, 고친 파일 {len(edits)}개')


if __name__ == '__main__':
    main()
