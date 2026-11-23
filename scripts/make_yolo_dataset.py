#!/usr/bin/env python3
"""YOLO 학습 영상을 가제보에서 만든다: 촬영용 카메라를 옮겨 가며 찍고, 정답 상자는 가제보의 실제 값으로 매긴다.

사람이 정답을 그리지 않는다. 영상마다 깊이 영상과 물체의 실제 자세로 "그 물체가 보이는 화소"를 구해
감싸는 사각형을 정답으로 쓴다(src/ts_perception/ts_perception/labeling.py). 가려진 부분은 저절로 빠진다.

클래스: box(상자), robot(로봇: 차체와 팔 전체), person(사람 모형)

장면마다 바꾸는 것(시뮬레이션에 맞춰지는 것을 줄이려는 것이다. 없애지는 못한다)
  상자   개수, 크기(가로·세로·높이 따로), 색, 자리, 방향, 쌓기
  사람   수, 키, 옷 색, 자리, 방향
  로봇   자리와 방향(두 대)
  카메라 자리, 높이, 보는 방향, 기울기
  조명   밝기와 방향

촬영용 카메라는 로봇의 카메라와 같은 화각·해상도다(320×240, 수평 화각 1.25 rad).
상자·사람 모형·카메라는 중력과 충돌이 없는 모델이라, 놓은 자리에 그대로 있다(물리 계산에 끼지 않는다).

사용(시뮬레이션이 떠 있어야 한다. scripts/demo_yolo_dataset.sh 가 띄우고 이것을 부른다):
  python3 scripts/make_yolo_dataset.py --scenes 500 --views 4 --area west --seed 1
  python3 scripts/make_yolo_dataset.py --scenes 80 --area east --split test --seed 9     # 다른 구역 = 시험용

결과: datasets/warehouse/{images,labels}/{train,val,test}/, data.yaml, preview/(정답을 그려 넣은 확인용 영상)
실제 사진을 더하려면 같은 폴더에 영상과 같은 이름의 .txt(YOLO 형식)를 넣으면 된다.
"""
import argparse
import json
import math
import os
import random
import sys
import threading
import time

import cv2
import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.image_pb2 import Image
from gz.msgs10.light_pb2 import Light
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, 'src', 'ts_perception'))
from ts_perception import labeling as L           # noqa: E402

WORLD = 'tandem_warehouse'
WIDTH, HEIGHT, HFOV = 320, 240, 1.25
FX = L.focal_length(WIDTH, HFOV)
INTRINSICS = (FX, FX, WIDTH / 2, HEIGHT / 2)
BOX, ROBOT, PERSON = 0, 1, 2
AREAS = {'west': (-7.6, -2.9, -5.6, 6.2), 'east': (2.9, 7.6, -5.6, 6.2)}      # x0, x1, y0, y1: 로봇이 다니는 빈 바닥
ROBOTS = ['robot_1', 'robot_2']
ROBOT_Z = 0.14
# 로봇의 정답 상자(차체 기준, m): 차체와 접은 팔을 넉넉히 감싼다. 이 안에 다른 물체를 두지 않는다(ROBOT_KEEP_OUT)
ROBOT_LOW, ROBOT_HIGH = (-0.56, -0.42, -ROBOT_Z + 0.02), (0.95, 0.42, 1.25)
ROBOT_KEEP_OUT = 1.15
CARDBOARD = [(0.79, 0.64, 0.42), (0.85, 0.73, 0.54), (0.73, 0.56, 0.37), (0.88, 0.79, 0.63), (0.62, 0.47, 0.31)]
PARK = (60.0, 60.0, -5.0)                         # 쓰지 않는 모형을 치워 두는 곳(건물 밖, 바닥 아래)
COLORS_BGR = {BOX: (0, 200, 255), ROBOT: (255, 120, 0), PERSON: (80, 220, 80)}


def rgb(c):
    return f'{c[0]:.2f} {c[1]:.2f} {c[2]:.2f} 1'


def material(c):
    return f'<material><ambient>{rgb(c)}</ambient><diffuse>{rgb(c)}</diffuse><specular>0.05 0.05 0.05 1</specular></material>'


def free_model(name, body):
    """중력·충돌이 없는 모델: 놓은 자리에 떠 있고, set_pose로 옮길 수 있다."""
    return (f'<sdf version="1.9"><model name="{name}"><link name="link"><gravity>false</gravity>'
            f'<inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz><ixy>0</ixy><ixz>0</ixz>'
            f'<iyz>0</iyz></inertia></inertial>{body}</link></model></sdf>')


def box_model(name, size, color):
    w, d, h = size
    return free_model(name, f'<visual name="v"><geometry><box><size>{w} {d} {h}</size></box></geometry>{material(color)}</visual>')


def person_model(name, scale, shirt, pants, skin):
    """도형으로 만든 사람 모형. 원점은 두 발 사이의 바닥. 실제 사람의 모습과는 거리가 멀다(문서에 한계로 적는다)."""
    s = scale

    def part(n, geometry, xyz, color):
        return f'<visual name="{n}"><pose>{xyz[0] * s} {xyz[1] * s} {xyz[2] * s} 0 0 0</pose><geometry>{geometry}</geometry>{material(color)}</visual>'

    def cylinder(r, length):
        return f'<cylinder><radius>{r * s}</radius><length>{length * s}</length></cylinder>'
    body = ''.join([
        part('leg_l', cylinder(0.075, 0.86), (0, 0.10, 0.43), pants), part('leg_r', cylinder(0.075, 0.86), (0, -0.10, 0.43), pants),
        part('torso', f'<box><size>{0.24 * s} {0.40 * s} {0.60 * s}</size></box>', (0, 0, 1.16), shirt),
        part('arm_l', cylinder(0.05, 0.62), (0, 0.255, 1.13), shirt), part('arm_r', cylinder(0.05, 0.62), (0, -0.255, 1.13), shirt),
        part('neck', cylinder(0.05, 0.08), (0, 0, 1.49), skin),
        part('head', f'<sphere><radius>{0.115 * s}</radius></sphere>', (0, 0, 1.63), skin)])
    return free_model(name, body)


def rig_model():
    return free_model('yolo_rig', f"""
<sensor name="camera" type="rgbd_camera"><topic>yolo_rig</topic><update_rate>10</update_rate><always_on>1</always_on>
<camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{WIDTH}</width><height>{HEIGHT}</height><format>R8G8B8</format></image>
<clip><near>0.05</near><far>40</far></clip><depth_camera><clip><near>0.05</near><far>40</far></clip></depth_camera>
</camera></sensor>""")


class Studio:
    """가제보와의 통신: 모형 만들기, 옮기기, 영상 받기, 로봇의 실제 자세 읽기."""

    def __init__(self):
        self.node = Node()
        self.lock = threading.Lock()
        self.frames = {}                 # (sec, nsec) -> {'rgb':..., 'depth':...}
        self.count = 0                   # 받은 컬러 영상 수
        self.poses = {}                  # 모델 이름 -> (xyz, 회전 행렬)
        self.node.subscribe(Image, '/yolo_rig/image', self.on_rgb)
        self.node.subscribe(Image, '/yolo_rig/depth_image', self.on_depth)
        self.node.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self.on_poses)

    def keep(self, msg, kind, array):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nsec)
        with self.lock:
            self.frames.setdefault(stamp, {})[kind] = array
            for old in sorted(self.frames)[:-12]:
                del self.frames[old]
            if kind == 'rgb':
                self.count += 1

    def on_rgb(self, msg):
        self.keep(msg, 'rgb', np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3).copy())

    def on_depth(self, msg):
        self.keep(msg, 'depth', np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width).copy())

    def on_poses(self, msg):
        with self.lock:
            for p in msg.pose:
                if p.name.endswith('/robot'):
                    o = p.orientation
                    self.poses[p.name.split('/')[0]] = ((p.position.x, p.position.y, p.position.z),
                                                        L.quaternion_rotation(o.x, o.y, o.z, o.w))

    def call(self, service, request, request_type, timeout=3000):
        for _ in range(3):
            ok, reply = self.node.request(f'/world/{WORLD}/{service}', request, request_type, Boolean, timeout)
            if ok and reply.data:
                return True
            time.sleep(0.2)
        return False

    def create(self, sdf):
        request = EntityFactory()
        request.sdf = sdf
        request.pose.position.x, request.pose.position.y, request.pose.position.z = PARK
        request.pose.orientation.w = 1.0
        return self.call('create', request, EntityFactory)

    def move(self, name, xyz, rpy=(0.0, 0.0, 0.0)):
        request = Pose()
        request.name = name
        request.position.x, request.position.y, request.position.z = xyz
        q = L.rpy_quaternion(*rpy)
        request.orientation.x, request.orientation.y, request.orientation.z, request.orientation.w = q
        return self.call('set_pose', request, Pose)

    def light(self, level, direction):
        request = Light()
        request.name, request.type, request.cast_shadows = 'sun', Light.DIRECTIONAL, False
        request.pose.position.z, request.pose.orientation.w = 12.0, 1.0
        for color, value in ((request.diffuse, level), (request.specular, 0.1)):
            color.r, color.g, color.b, color.a = value, value, value, 1.0
        request.direction.x, request.direction.y, request.direction.z = direction
        request.intensity = 1.0
        return self.call('light_config', request, Light, 1500)

    def shot(self, frames=3, timeout=20.0):
        """지금부터 컬러 영상을 frames장 더 받은 뒤의, 시각이 같은 (컬러, 깊이) 한 쌍."""
        with self.lock:
            target = self.count + frames
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                if self.count >= target:
                    for stamp in sorted(self.frames, reverse=True):
                        pair = self.frames[stamp]
                        if 'rgb' in pair and 'depth' in pair:
                            return pair['rgb'], pair['depth']
            time.sleep(0.02)
        return None


def shelf_cartons():
    """창고 모형에 처음부터 있는 선반 위 재고 상자들(축 정렬). 이것들도 상자이므로 정답에 넣는다.
    넣지 않으면 영상에는 상자가 보이는데 정답은 없어서, 모델이 "선반의 상자는 상자가 아니다"로 배운다.
    창고 모형(scene.json)에서 상자 크기의 묶음을 고른다: 25개 이상이고 세 변의 중앙값이 모두 0.3~0.8 m."""
    out = []
    with open(os.path.join(WS, 'worlds', f'{WORLD}.scene.json')) as f:
        groups = json.load(f)['groups']
    for g in groups:
        boxes = g['boxes']
        if len(boxes) < 25 or not all(0.3 <= float(np.median([b[k] for b in boxes])) <= 0.8 for k in range(3)):
            continue
        for sx, sy, sz, x, y, z in boxes:
            out.append((BOX, (x, y, z), None, (-sx / 2, -sy / 2, -sz / 2 + 0.02), (sx / 2, sy / 2, sz / 2), 0.3))
    return out


def spread(rng, area, items, fixed=()):
    """items [(이름, 반지름)]를 구역 안에 서로 겹치지 않게 놓는다. {이름: (x, y)}. 자리가 없으면 그 물체는 뺀다."""
    x0, x1, y0, y1 = area
    placed, out = list(fixed), {}
    for name, radius in items:
        for _ in range(60):
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
            if all(math.hypot(x - px, y - py) > radius + pr for px, py, pr in placed):
                placed.append((x, y, radius))
                out[name] = (x, y)
                break
    return out


class Generator:
    def __init__(self, args):
        self.args, self.rng = args, random.Random(args.seed)
        self.studio = Studio()
        self.out = args.out
        self.boxes, self.persons = {}, {}             # 이름 -> 사양
        self.robot_at = {}                            # 로봇 -> (x, y): 마지막으로 옮긴 자리
        self.stats = {BOX: 0, ROBOT: 0, PERSON: 0, 'images': 0, 'empty': 0}
        self.previews = 0
        self.cartons = shelf_cartons()
        self.carton_xyz = np.array([c[1] for c in self.cartons]) if self.cartons else np.zeros((0, 3))
        print(f'선반 위 재고 상자 {len(self.cartons)}개를 정답에 넣는다')

    def nearby_cartons(self, camera_xyz, limit=18.0):
        """카메라에서 limit m 안의 선반 상자(더 먼 것은 영상에서 너무 작아 어차피 빠진다)."""
        if not self.cartons:
            return []
        near = np.nonzero(np.linalg.norm(self.carton_xyz - np.asarray(camera_xyz), axis=1) < limit)[0]
        return [self.cartons[i] for i in near]

    def build(self):
        rng, st = random.Random(self.args.seed * 7919 + 1), self.studio
        tag = f's{self.args.seed}'
        if not st.create(rig_model()):
            print('촬영용 카메라는 이미 있다(다시 쓴다)')
        for i in range(self.args.boxes):
            if rng.random() < 0.3:
                side = rng.uniform(0.085, 0.14)
                size = (side, side, side)             # 작업대에 오르는 작은 정육면체 상자
            else:
                size = (rng.uniform(0.15, 0.6), rng.uniform(0.15, 0.6), rng.uniform(0.1, 0.5))
            color = rng.choice(CARDBOARD) if rng.random() < 0.6 else tuple(rng.uniform(0.08, 0.95) for _ in range(3))
            name = f'ybox_{tag}_{i:02d}'
            st.create(box_model(name, size, color))
            self.boxes[name] = dict(size=size)
        for i in range(self.args.persons):
            scale = rng.uniform(0.88, 1.12)
            shirt, pants = (tuple(rng.uniform(0.05, 0.95) for _ in range(3)) for _ in range(2))
            skin = rng.choice([(0.96, 0.80, 0.69), (0.87, 0.67, 0.50), (0.62, 0.44, 0.31), (0.40, 0.27, 0.19)])
            name = f'yperson_{tag}_{i:02d}'
            st.create(person_model(name, scale, shirt, pants, skin))
            self.persons[name] = dict(scale=scale)
        time.sleep(1.0)
        if st.shot(5, 60.0) is None:
            sys.exit('촬영용 카메라의 영상이 오지 않는다')
        print(f'모형 준비: 상자 {len(self.boxes)}개, 사람 {len(self.persons)}개')

    def scene(self, area):
        """장면 하나를 차린다. 정답용 물체 목록 [(클래스, xyz, 회전, low, high)]과 초점 후보 [(x, y, z)]를 돌려준다."""
        rng, st = self.rng, self.studio
        objects, focus, fixed = [], [], []
        moved_robot = False
        robots = [r for r in ROBOTS if rng.random() < 0.7]
        for r in ROBOTS:                               # 옮기지 않는 로봇이 차지한 자리는 비워 둔다
            if r not in robots and r in self.robot_at:
                fixed.append((*self.robot_at[r], ROBOT_KEEP_OUT))
        with st.lock:
            for r in ROBOTS:
                if r not in robots and r not in self.robot_at and r in st.poses:
                    fixed.append((*st.poses[r][0][:2], ROBOT_KEEP_OUT))
        boxes = rng.sample(sorted(self.boxes), rng.choice([0, 1, 2, 3, 4, 5, 6, 8, 10]) if self.boxes else 0)
        persons = rng.sample(sorted(self.persons), rng.choice([0, 0, 1, 1, 2, 3]) if self.persons else 0)
        stacked = [b for b in boxes if rng.random() < 0.25]
        ground = [b for b in boxes if b not in stacked]
        items = ([(r, ROBOT_KEEP_OUT) for r in robots] + [(p, 0.45) for p in persons]
                 + [(b, 0.6 * math.hypot(*self.boxes[b]['size'][:2]) + 0.08) for b in ground])
        spots = spread(rng, area, items, fixed)
        for r in robots:
            if r in spots:
                x, y = spots[r]
                st.move(f'{r}/robot', (x, y, ROBOT_Z), (0, 0, rng.uniform(-math.pi, math.pi)))
                self.robot_at[r] = (x, y)
                moved_robot = True
        tops = {}                                      # 바닥에 놓인 상자 -> (x, y, 윗면 높이, 크기)
        for b in ground:
            w, d, h = self.boxes[b]['size']
            if b in spots:
                x, y = spots[b]
                yaw = rng.uniform(-math.pi, math.pi)
                st.move(b, (x, y, h / 2), (0, 0, yaw))
                tops[b] = (x, y, h, (w, d))
                objects.append((BOX, (x, y, h / 2), L.rotation(0, 0, yaw), (-w / 2, -d / 2, -h / 2 + 0.02), (w / 2, d / 2, h / 2), 0.25))
                focus.append((x, y, h / 2))
            else:
                st.move(b, PARK)
        for b in stacked:
            w, d, h = self.boxes[b]['size']
            bases = [k for k, v in tops.items() if min(v[3]) >= 0.8 * max(w, d)]
            if not bases:
                st.move(b, PARK)
                continue
            base = rng.choice(bases)
            x, y, top, _ = tops.pop(base)              # 한 상자 위에는 하나만 올린다
            yaw = rng.uniform(-math.pi, math.pi)
            st.move(b, (x, y, top + h / 2), (0, 0, yaw))
            objects.append((BOX, (x, y, top + h / 2), L.rotation(0, 0, yaw), (-w / 2, -d / 2, -h / 2 + 0.02), (w / 2, d / 2, h / 2), 0.25))
        for b in set(self.boxes) - set(boxes):
            st.move(b, PARK)
        for p in self.persons:
            if p in persons and p in spots:
                s, (x, y) = self.persons[p]['scale'], spots[p]
                yaw = rng.uniform(-math.pi, math.pi)
                st.move(p, (x, y, 0.0), (0, 0, yaw))
                objects.append((PERSON, (x, y, 0.0), L.rotation(0, 0, yaw), (-0.14 * s, -0.31 * s, 0.02), (0.14 * s, 0.31 * s, 1.75 * s), 0.08))
                focus.append((x, y, 0.9 * s))
            else:
                st.move(p, PARK)
        if rng.random() < 0.8:
            a = rng.uniform(0, 2 * math.pi)
            self.light_ok = st.light(rng.uniform(0.25, 0.95), (0.6 * math.cos(a), 0.6 * math.sin(a), -1.0))
        for r in ROBOTS:
            if r in self.robot_at:
                focus.append((*self.robot_at[r], 0.4))
        return objects, focus, moved_robot

    def view(self, area, focus):
        """카메라 자세 하나: (xyz, (roll, pitch, yaw))."""
        rng = self.rng
        x0, x1, y0, y1 = area
        for _ in range(40):
            if focus and rng.random() < 0.75:
                tx, ty, tz = rng.choice(focus)
            else:
                tx, ty, tz = rng.uniform(x0, x1), rng.uniform(y0, y1), rng.uniform(0.0, 1.0)
            distance, bearing = rng.uniform(0.9, 6.5), rng.uniform(0, 2 * math.pi)
            x = min(max(tx + distance * math.cos(bearing), x0 - 1.5), x1 + 1.5)
            y = min(max(ty + distance * math.sin(bearing), y0 - 1.2), y1 + 1.2)
            z = rng.uniform(0.25, 1.9)
            if any(math.hypot(x - fx, y - fy) < 0.7 for fx, fy, _ in focus):
                continue                               # 물체 속이나 바로 옆에서는 찍지 않는다
            pitch, yaw = L.look_at((x, y, z), (tx, ty, tz))
            return (x, y, z), (rng.uniform(-0.06, 0.06), pitch + rng.uniform(-0.15, 0.15), yaw + rng.uniform(-0.25, 0.25))
        return (x, y, z), (0.0, pitch, yaw)

    def robot_objects(self):
        with self.studio.lock:
            return [(ROBOT, xyz, rot, ROBOT_LOW, ROBOT_HIGH, 0.06) for xyz, rot in self.studio.poses.values()]

    def save(self, split, stem, rgb, lines, boxes, meta):
        for kind in ('images', 'labels'):
            os.makedirs(os.path.join(self.out, kind, split), exist_ok=True)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.imwrite(os.path.join(self.out, 'images', split, stem + '.jpg'), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        with open(os.path.join(self.out, 'labels', split, stem + '.txt'), 'w') as f:
            f.write('\n'.join(lines) + ('\n' if lines else ''))
        with open(os.path.join(self.out, f'meta_{split}.jsonl'), 'a') as f:
            f.write(json.dumps(dict(stem=stem, **meta)) + '\n')
        self.stats['images'] += 1
        self.stats['empty'] += not boxes
        for b in boxes:
            self.stats[b[0]] += 1
        if self.previews < self.args.previews and ((self.stats['images'] - 1) % self.args.preview_every == 0):
            os.makedirs(os.path.join(self.out, 'preview'), exist_ok=True)
            big = cv2.resize(bgr, (WIDTH * 2, HEIGHT * 2), interpolation=cv2.INTER_NEAREST)
            for class_id, u0, v0, u1, v1 in boxes:
                cv2.rectangle(big, (u0 * 2, v0 * 2), (u1 * 2 - 1, v1 * 2 - 1), COLORS_BGR[class_id], 1)
                cv2.putText(big, L.CLASSES[class_id], (u0 * 2, max(v0 * 2 - 3, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                            COLORS_BGR[class_id], 1)
            cv2.imwrite(os.path.join(self.out, 'preview', f'{split}_{stem}.jpg'), big)
            self.previews += 1

    def run(self):
        a, st = self.args, self.studio
        self.build()
        areas = list(AREAS) if a.area == 'both' else [a.area]
        t0 = time.time()
        for n in range(a.scenes):
            area_name = areas[n % len(areas)]
            area = AREAS[area_name]
            split = a.split if a.split != 'auto' else ('val' if self.rng.random() < a.val else 'train')
            objects, focus, moved_robot = self.scene(area)
            if moved_robot and st.shot(12) is None:    # 옮긴 로봇이 바닥에 자리 잡을 때까지(시뮬레이션 약 1.2초)
                print('영상이 끊겼다'); break
            for v in range(a.views):
                xyz, rpy = self.view(area, focus)
                st.move('yolo_rig', xyz, rpy)
                pair = st.shot(3)
                if pair is None:
                    print('영상이 끊겼다'); return self.finish(t0)
                rgb, depth = pair
                everything = objects + self.robot_objects() + self.nearby_cartons(xyz)
                lines, boxes = L.label_scene(depth, INTRINSICS, (xyz, L.rotation(*rpy)), everything)
                self.save(split, f'{area_name}_s{a.seed}_{n:04d}_{v}', rgb, lines, boxes,
                          dict(camera=[*xyz, *rpy], boxes=boxes))
            if (n + 1) % 20 == 0:
                s = self.stats
                print(f'장면 {n + 1}/{a.scenes}: 영상 {s["images"]}장(빈 것 {s["empty"]}), 상자 {s[BOX]} 로봇 {s[ROBOT]} '
                      f'사람 {s[PERSON]}, {time.time() - t0:.0f}초', flush=True)
        return self.finish(t0)

    def finish(self, t0):
        for name in list(self.boxes) + list(self.persons):
            self.studio.move(name, PARK)
        with open(os.path.join(self.out, 'data.yaml'), 'w') as f:
            f.write(f'path: {os.path.abspath(self.out)}\ntrain: images/train\nval: images/val\ntest: images/test\n'
                    f'names:\n' + ''.join(f'  {i}: {c}\n' for i, c in enumerate(L.CLASSES)))
        s = self.stats
        print(f'끝: 영상 {s["images"]}장(물체 없는 것 {s["empty"]}), 정답 상자 — 상자 {s[BOX]}, 로봇 {s[ROBOT]}, 사람 {s[PERSON]}. '
              f'{time.time() - t0:.0f}초. 조명 바꾸기 {"됨" if getattr(self, "light_ok", False) else "안 됨"} → {self.out}')
        return 0 if s['images'] else 1


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--scenes', type=int, default=500)
    p.add_argument('--views', type=int, default=4, help='장면마다 찍는 장수')
    p.add_argument('--area', default='west', choices=['west', 'east', 'both'])
    p.add_argument('--split', default='auto', choices=['auto', 'train', 'val', 'test'], help='auto: 장면 단위로 train/val')
    p.add_argument('--val', type=float, default=0.15)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--boxes', type=int, default=16, help='만들어 둘 상자 모형 수')
    p.add_argument('--persons', type=int, default=6)
    p.add_argument('--out', default=os.path.join(WS, 'datasets', 'warehouse'))
    p.add_argument('--previews', type=int, default=40)
    p.add_argument('--preview-every', type=int, default=25)
    sys.exit(Generator(p.parse_args()).run())


if __name__ == '__main__':
    main()
