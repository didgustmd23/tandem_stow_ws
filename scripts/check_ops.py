#!/usr/bin/env python3
"""작업 관리 점검: 작업 관리(ts_operations)가 입고 작업을 등록해 끝까지 처리하는지 지켜보고, 실제 결과와 대조한다.

사용: python3 scripts/check_ops.py <작업 수> [--timeout 초=1500]
작업·통로 상태(/fleet/tasks, /fleet/corridors)가 바뀔 때마다 한 줄씩 출력한다. 작업이 모두 끝나고
(완료 또는 실패) 팀이 복귀하거나 멈추면, 시뮬레이터의 실제 값으로 판정한다:
  - 완료라고 한 작업의 상자가 정말 그 목적지 자리(선반 2단)에 있는가
  - 통로가 모두 FREE로 돌아왔는가
  - 두 통로가 동시에 쓰인 적이 있는가(두 로봇이 나란히 건넜는지: 참고 정보)
실제 값은 판정에만 쓴다. 실제 값의 출처는 환경 변수 TS_TRUTH로 고른다: gazebo(기본, gz model 조회) 또는
isaac(Isaac이 내는 /isaac/boxes와 /<로봇>/sim/ground_truth_pose, isaac/ops_isaac.sh가 쓴다).
"""
import json
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from ts_interfaces.msg import ActuationState, CorridorState, CorridorStateList, GroupTask, GroupTaskList

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
expected = int(sys.argv[1])
# 복구 시험에서 기대하는 결과: --expect task-0002=FAILED,... (적지 않은 작업은 COMPLETED를 기대한다)
#                              --expect-corridor C-01=BLOCKED_UNKNOWN,... (적지 않은 통로는 FREE를 기대한다)
#                              --expect-retry grasp,reroute,... (기록에 그 종류의 추가 시도가 한 번 이상 있어야 한다)
#                              --expect-stop (팀이 중간에 멈추는 것이 기대한 결과다)
#                              --expect-event load_alarm,... (기록에 그 종류의 사건이 있어야 한다)
#                              --expect-lock robot_2=protection:load,... (끝났을 때 그 로봇의 구동이 그 주체로 잠겨 있어야 한다)
#                              --any-corridor (통로의 마지막 상태는 판정하지 않는다)
#                              --expect-stop-team team_1,... (그 팀이 격리돼 멈추는 것이 기대한 결과다. 다른 팀은 끝까지 일하고
#                                                            돌아와야 한다. 그 팀의 끝나지 않은 작업은 실패로 끝나야 한다: 설계 13.2절 P6)


def option(name):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv else ''


expect_task = dict(item.split('=') for item in option('--expect').split(',') if item)
expect_corridor = dict(item.split('=') for item in option('--expect-corridor').split(',') if item)
expect_retry = [item for item in option('--expect-retry').split(',') if item]
expect_stop, any_corridor = '--expect-stop' in sys.argv, '--any-corridor' in sys.argv
expect_event = [item for item in option('--expect-event').split(',') if item]
expect_stop_team = [item for item in option('--expect-stop-team').split(',') if item]
expect_lock = dict(item.split('=') for item in option('--expect-lock').split(',') if item)
timeout = float(sys.argv[sys.argv.index('--timeout') + 1]) if '--timeout' in sys.argv else 1500.0
layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
ledger = os.path.join(WS, 'log', 'ops_ledger.jsonl')
TASK = {GroupTask.STATE_QUEUED: '대기', GroupTask.STATE_ASSIGNED: '배정', GroupTask.STATE_RUNNING: '진행',
        GroupTask.STATE_COMPLETED: '완료', GroupTask.STATE_FAILED: '실패', GroupTask.STATE_CANCELED: '취소',
        GroupTask.STATE_RETRY_PENDING: '복구 중'}
CORRIDOR = {CorridorState.STATE_FREE: 'FREE', CorridorState.STATE_RESERVED: 'RESERVED',
            CorridorState.STATE_OCCUPIED: 'OCCUPIED', CorridorState.STATE_BLOCKED_UNKNOWN: 'BLOCKED_UNKNOWN'}
SHELF_LATERAL = (0.0, 0.15, -0.15)       # src/ts_operations/ts_operations/site.py와 같은 값
SHELF_INSET, BOX = 0.10, 0.10

rclpy.init()
node = Node('check_ops')
qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
t0 = time.time()
tasks, corridors, shown = {}, {}, {}
max_busy = [0]


def stamp():
    return f'{time.time() - t0:5.0f}s'


def on_tasks(msg):
    for t in msg.tasks:
        tasks[t.task_id] = t
        key = (t.state, t.step)
        if shown.get(t.task_id) != key:
            shown[t.task_id] = key
            print(f'[{stamp()}] 작업 {t.task_id} ({t.object_id}): {TASK.get(t.state, "?")} {t.step}'
                  + (f' → {t.destination_location_id}' if t.destination_location_id else '')
                  + (f' — {t.message}' if t.message else ''), flush=True)


def on_corridors(msg):
    busy = 0
    for c in msg.corridors:
        if corridors.get(c.corridor_id) != (c.state, c.owner_robot_id):
            corridors[c.corridor_id] = (c.state, c.owner_robot_id)
            if c.corridor_revision > 0:
                print(f'[{stamp()}] 통로 {c.corridor_id}: {CORRIDOR.get(c.state, "?")}'
                      + (f' ({c.owner_robot_id})' if c.owner_robot_id else ''), flush=True)
        busy += c.state in (CorridorState.STATE_RESERVED, CorridorState.STATE_OCCUPIED)
    max_busy[0] = max(max_busy[0], busy)


node.create_subscription(GroupTaskList, '/fleet/tasks', on_tasks, qos)
node.create_subscription(CorridorStateList, '/fleet/corridors', on_corridors, qos)
gates = {}                                # 로봇 -> 최종 구동 게이트가 낸 마지막 구동 상태
# 판정할 로봇: TS_FLEET(띄운 로봇 전부, 예비 포함). 기본 robot_1 robot_2
FLEET = os.environ.get('TS_FLEET', 'robot_1 robot_2').split()
for _robot in FLEET:
    node.create_subscription(ActuationState, f'/{_robot}/actuation_state', lambda m, r=_robot: gates.__setitem__(r, m), 10)
# 실제 값의 출처. Isaac이면 지켜보는 동안 받은 마지막 값을 쓴다(가제보처럼 끝난 뒤 따로 물을 곳이 없다)
TRUTH = os.environ.get('TS_TRUTH', 'gazebo')
truth = {}                                # 이름(상자 이름 또는 '<로봇>/robot') -> [x, y, z]
if TRUTH == 'isaac':
    def on_boxes(msg):
        for name, v in json.loads(msg.data).get('boxes', {}).items():
            truth[name] = v[:3]
    node.create_subscription(String, '/isaac/boxes', on_boxes, 10)
    for _robot in FLEET:
        node.create_subscription(PoseStamped, f'/{_robot}/sim/ground_truth_pose',
                                 lambda m, r=_robot: truth.__setitem__(f'{r}/robot', [m.pose.position.x, m.pose.position.y,
                                                                                    m.pose.position.z]), 10)


# 운영하는 팀: TS_TEAMS(기본 team_1). 팀이 여럿이면 모든 팀이 끝나야 끝이다(설계 13.2절 P6)
TEAMS = os.environ.get('TS_TEAMS', 'team_1').split()


def team_finished():
    """팀마다 기록 파일의 마지막 팀 사건(회차 끝, 팀 멈춤, 입고 지점 보류)."""
    last = {}
    try:
        for line in open(ledger):
            entry = json.loads(line)
            if entry['wall_time'] >= t0 - 5 and entry['kind'] in ('trip_done', 'team_stopped', 'station_hold'):
                last[entry.get('team', '')] = entry
    except (OSError, ValueError):
        pass
    return last


RUNNING = [t for t in TEAMS if t not in expect_stop_team]      # 끝까지 일해야 하는 팀
TEAM_ROBOTS = {t: (layout['teams'][t]['manipulator'], layout['teams'][t]['transport']) for t in TEAMS}


def summarize(last):
    """판정에 쓸 하나의 사건: 멈춘 팀이 있으면 그것(격리를 기대한 팀은 빼고), 끝까지 일할 팀이 모두 대기 위치로
    돌아왔으면 마지막 복귀(격리를 기대한 팀은 멈춘 뒤여야 한다), 아니면 None."""
    stopped = [e for t, e in last.items() if e['kind'] in ('team_stopped', 'station_hold') and t not in expect_stop_team]
    if stopped:
        return stopped[0]
    if any(last.get(t, {}).get('kind') != 'team_stopped' for t in expect_stop_team):
        return None
    if not RUNNING:
        return last[expect_stop_team[0]]
    if all(t in last and last[t].get('returned_to') == 'home' for t in RUNNING):
        return max((last[t] for t in RUNNING), key=lambda e: e['wall_time'])
    return None


finished = None
while time.time() - t0 < timeout:
    rclpy.spin_once(node, timeout_sec=0.5)
    # 격리를 기대한 팀의 작업은 끝나기를 기다리지 않는다(입고 도크에 남은 대기 작업은 사람이 처리할 때까지 그대로다)
    watched = [t for t in tasks.values() if t.team_id not in expect_stop_team]
    terminal = [t for t in watched if t.state in (GroupTask.STATE_COMPLETED, GroupTask.STATE_FAILED, GroupTask.STATE_CANCELED)]
    finished = summarize(team_finished())
    # 팀이 멈췄거나 입고 지점을 보류했으면(대기 작업이 남아 있어도) 끝이다
    if finished and finished['kind'] in ('team_stopped', 'station_hold'):
        break
    # 작업이 모두 끝났어도 모든 팀이 대기 위치로 돌아온 것이어야 끝이다(입고 도크로 돌아왔으면 다음 회차가 이어진다)
    # 격리된 팀의 입고 도크로 간 상자는 작업대가 비지 않아 등록되지 않을 수 있다: 그때는 등록된 작업 수를 따지지 않는다
    if (len(tasks) >= expected or expect_stop_team) and len(terminal) == len(watched) and finished and finished.get('returned_to') == 'home':
        break
    finished = None
for _ in range(6):
    rclpy.spin_once(node, timeout_sec=0.5)
rclpy.shutdown()


def pose(model):
    if TRUTH == 'isaac':
        return truth.get(model)
    for _ in range(5):
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=10).stdout
        rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
        if len(rows) >= 2:
            return [float(v) for v in rows[0]]
        time.sleep(0.5)
    return None


print(f'--- 판정 (총 {time.time() - t0:.0f}s 벽시계)')
ok = True
if len(tasks) < expected:
    print(f'[결과] 등록된 작업이 {len(tasks)}개뿐이다(기대 {expected}개)'
          + (' — 격리된 팀의 도크로 간 상자는 등록되지 않을 수 있다' if expect_stop_team else ''))
    ok = ok and bool(expect_stop_team)
# 격리를 기대한 팀: 정말 멈췄는가, 무엇 때문인가
_last = team_finished()
for t in expect_stop_team:
    e = _last.get(t, {})
    if e.get('kind') == 'team_stopped':
        print(f'[결과] {t} 격리(기대한 대로): {e.get("reason", "")}')
    else:
        print(f'[결과] {t}가 멈추지 않았다(기대: 격리). 마지막 팀 사건: {e.get("kind", "없음")}'); ok = False
if finished is None:
    print('[결과] 제한 시간 안에 끝나지 않았다'); ok = False
elif finished['kind'] == 'team_stopped':
    print(f'[결과] 팀이 중간에 멈췄다: {finished.get("reason", "")}' + (' (기대한 대로)' if expect_stop else ''))
    ok = ok and expect_stop
elif finished['kind'] == 'station_hold':
    print(f'[결과] 입고 지점 보류: {finished.get("reason", "")}')
    ok = ok and bool(expect_task)                 # 실패를 기대한 시험에서만 정상이다
NAMES = {GroupTask.STATE_QUEUED: 'QUEUED', GroupTask.STATE_ASSIGNED: 'ASSIGNED', GroupTask.STATE_RUNNING: 'RUNNING',
         GroupTask.STATE_COMPLETED: 'COMPLETED', GroupTask.STATE_FAILED: 'FAILED', GroupTask.STATE_CANCELED: 'CANCELED'}
for task_id in sorted(tasks):
    t = tasks[task_id]
    want = expect_task.get(task_id, 'COMPLETED')
    # 격리된 팀의 작업: 이미 끝낸 것은 위치를 보고, 진행 중이던 것은 실패로, 아직 시작하지 않은 것은 대기로 남아야 한다
    if t.team_id in expect_stop_team and task_id not in expect_task and t.state != GroupTask.STATE_COMPLETED:
        want = 'QUEUED' if t.state == GroupTask.STATE_QUEUED else 'FAILED'
    if NAMES.get(t.state, '?') != want:
        print(f'[결과] {task_id} ({t.object_id}): {TASK.get(t.state, "?")} {t.step} — {t.message} (기대: {want})'); ok = False
        continue
    if t.state != GroupTask.STATE_COMPLETED:
        print(f'[결과] {task_id} ({t.object_id}): {TASK.get(t.state, "?")} {t.step} — {t.message} (기대한 대로)')
        continue
    rack, level, index = t.destination_location_id.split('/')
    target = (layout['rack_x'] - 0.40 + SHELF_INSET, layout['slots'][rack]['y'] + SHELF_LATERAL[int(index)],
              layout['shelf_top_z'][int(level[1:]) - 1] + BOX / 2)
    b = pose(t.object_id)
    if b is None:
        print(f'[결과] {task_id}: 시뮬레이터({TRUTH})에서 {t.object_id}를 찾지 못했다'); ok = False
        continue
    dxy = math.hypot(b[0] - target[0], b[1] - target[1])
    there = dxy < 0.04 and abs(b[2] - target[2]) < 0.02
    print(f'[결과] {task_id} ({t.object_id}) 완료 → {t.destination_location_id}: 실제 위치 ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}), '
          f'그 자리에서 수평 {dxy:.3f} m — {"맞음" if there else "그 자리에 없다"}')
    ok = ok and there
# 격리된 팀의 로봇이 쥔 통로는 그대로 남는 것이 맞다(사람이 확인할 때까지 풀지 않는다). 그 통로는 판정하지 않고 보인다
STOPPED_ROBOTS = {r for t in expect_stop_team for r in TEAM_ROBOTS[t]}
kept = {cid: who for cid, (state, who) in corridors.items() if who in STOPPED_ROBOTS and state != CorridorState.STATE_FREE}
if kept:
    print('[결과] 격리된 팀이 쥔 채 남은 통로: ' + ', '.join(f'{cid} ({who})' for cid, who in sorted(kept.items())))
wrong = [f'{cid}={CORRIDOR.get(state, "?")}' for cid, (state, _) in sorted(corridors.items())
         if cid not in kept and CORRIDOR.get(state, '?') != expect_corridor.get(cid, 'FREE')]
print('[결과] 통로: ' + ', '.join(f'{cid} {CORRIDOR.get(state, "?")}' for cid, (state, _) in sorted(corridors.items()))
      + (' — 판정하지 않음(로봇이 선 자리 그대로)' if any_corridor else ' — 기대한 대로' if not wrong else ' — 기대와 다름: ' + ', '.join(wrong)) + f'; 동시에 허가된 통로 수의 최대 {max_busy[0]}')
ok = ok and (not wrong or any_corridor)
# 팀별 완료 수(팀이 여럿일 때만): 팀마다 기대한 만큼 끝났는지는 위의 작업별 판정이 본다. 여기서는 나눠 보인다
if len(TEAMS) > 1:
    per = {t: sum(1 for x in tasks.values() if x.team_id == t and x.state == GroupTask.STATE_COMPLETED) for t in TEAMS}
    print('[결과] 팀별 완료: ' + ', '.join(f'{t} {n}개' for t, n in per.items()))
    idle = [t for t, n in per.items() if n == 0 and t not in expect_stop_team]
    if idle:
        print(f'[결과] 일하지 않은 팀이 있다: {", ".join(idle)}'); ok = False
# 통로 단일 점유(기록 기준): 한 통로가 FREE로 돌아오기 전에 다른 로봇이 그 통로를 받은 적이 있는가
owner, overlap = {}, []
try:
    for line in open(ledger):
        entry = json.loads(line)
        if entry['wall_time'] < t0 - 5:
            continue
        if entry['kind'] == 'corridor':
            cid, state, who = entry['corridor'], entry['state'], entry.get('owner', '')
            if state == 'FREE' or not who:
                owner.pop(cid, None)
            elif owner.get(cid) and owner[cid] != who:
                overlap.append(f'{cid}: {owner[cid]}·{who}')
            else:
                owner[cid] = who
except (OSError, ValueError):
    pass
print('[결과] 통로 단일 점유: ' + ('겹침 없음' if not overlap else '겹침 ' + ', '.join(overlap)))
ok = ok and not overlap
retries = {}
try:
    for line in open(ledger):
        entry = json.loads(line)
        if entry['kind'] == 'retry' and entry['wall_time'] >= t0 - 5:
            key = entry.get('task_id') or entry.get('robot')
            retries.setdefault(entry['what'], []).append(f'{key} {entry["used"]}/{entry["limit"]}')
except (OSError, ValueError):
    pass
print('[결과] 추가 시도: ' + ('없음' if not retries else '; '.join(f'{k}: {", ".join(v)}' for k, v in sorted(retries.items()))))
missing = [k for k in expect_retry if k not in retries]
if missing:
    print(f'[결과] 기대한 복구가 일어나지 않았다: {", ".join(missing)}'); ok = False
# 실행 계층(A)을 거친 기록: 인계 잠금, 적재 확인, 실행 조건 위반, 적재 이상
counts, events = {}, {}
try:
    for line in open(ledger):
        entry = json.loads(line)
        if entry['wall_time'] < t0 - 5:
            continue
        events[entry['kind']] = events.get(entry['kind'], 0) + 1
        if entry['kind'] == 'handover':
            key = ('잠금' if entry['action'] == 'lock' else '해제') + (' 성공' if entry['ok'] else ' 실패')
            counts[key] = counts.get(key, 0) + 1
        elif entry['kind'] == 'load_confirm':
            key = f'적재 확인({entry["expected"]}) ' + ('성공' if entry['ok'] else '실패')
            counts[key] = counts.get(key, 0) + 1
        elif entry['kind'] == 'interlock':
            counts['실행 조건 위반'] = counts.get('실행 조건 위반', 0) + 1
        elif entry['kind'] == 'load_alarm':
            print(f'[결과] 적재 경보: {entry["reason"]}')
        elif entry['kind'] == 'charge':
            print(f'[결과] 충전 {"시작" if entry["phase"] == "start" else "끝" if entry["ok"] else "실패"}: 잔량 {entry["percent"]}'
                  + (f' (저전력: {", ".join(entry["low"])})' if entry['phase'] == 'start' else ''))
except (OSError, ValueError):
    pass
print('[결과] 실행 계층: ' + (', '.join(f'{k} {v}건' for k, v in sorted(counts.items())) or '기록 없음'))
bad = [k for k in counts if k.endswith('실패') or k == '실행 조건 위반']
if bad and not expect_stop:
    ok = False
missing = [k for k in expect_event if k not in events]
if missing:
    print(f'[결과] 기대한 사건이 기록에 없다: {", ".join(missing)}'); ok = False
MOTION = {ActuationState.MOTION_MOVING: '이동 중', ActuationState.MOTION_STOPPING: '정지 중',
          ActuationState.MOTION_STOPPED: '정지 확인', ActuationState.MOTION_UNKNOWN: '알 수 없음'}
for robot in FLEET:
    g = gates.get(robot)
    if g is None:
        print(f'[결과] {robot} 구동 상태를 받지 못했다'); ok = False
        continue
    holders = list(g.lock_holders)
    print(f'[결과] {robot} 구동: {"잠김 " + str(holders) if holders else "잠금 없음"}, {MOTION.get(g.motion, "?")}, '
          f'잠금 중 차단한 주행 명령 {g.blocked_command_count}건')
    want = expect_lock.get(robot)
    if (want and want not in holders) or (not want and holders):
        print(f'[결과] {robot}의 잠금이 기대와 다르다(기대: {want or "없음"})'); ok = False
# 대기 위치로 돌아왔다고 기록됐으면 실제로 거기 있는지 시뮬레이터의 위치로 확인한다. 작업 관리는 Nav2의 "도착" 보고만 믿는데,
# 위치 추정이 어긋나면 엉뚱한 곳에 서서도 도착했다고 보고한다(실제로 그런 실행이 통과로 판정된 적이 있다).
homes = {r: h for team in layout['teams'].values() for r, h in team['home'].items()}
came_home = finished is not None and finished.get('returned_to') == 'home'
for robot in FLEET:
    p = pose(f'{robot}/robot')
    if p:
        away = math.hypot(p[0] - homes[robot][0], p[1] - homes[robot][1])
        note = ''
        if robot in STOPPED_ROBOTS:
            note = ' — 격리된 팀(선 자리 그대로)'
        elif came_home:
            note = f' — 대기 위치에서 {away:.2f} m' + ('' if away < 0.6 else ' (대기 위치가 아니다: 도착 보고와 실제가 다르다)')
            ok = ok and away < 0.6
        print(f'[결과] {robot} 마지막 위치 ({p[0]:.2f}, {p[1]:.2f}){note}')
print('종합:', '통과' if ok else '실패')
sys.exit(0 if ok else 1)
