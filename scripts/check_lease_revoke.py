#!/usr/bin/env python3
"""조작 중 lease 철회 시험(설계 9.7절 lease, docs/lease.md): 상자를 집어 들어 올리는 도중 실행기가 lease를 철회하면
조작 서버가 팔을 멈추고, 다시 움직이지 않고, 쥔 상자를 놓지 않는지 본다.

scripts/demo_lease_revoke.sh가 두 로봇을 입고 도크 정차 자세에 놓고(상자 1개, 인식 노드) lease를 켠 채로 부른다.
작업 관리 없이 실행기를 직접 부르므로 배정 확인만 끈다(lease는 켠다: 이 시험의 대상이다).

  1. 두 로봇을 인계 잠금한다.
  2. 실행기를 거쳐 상자를 집는다. 들어 올리는 단계(LIFT)가 시작되면 운송 로봇의 인계 잠금을 바깥에서 푼다.
     실행기는 "실행 조건이 깨졌다"로 lease를 철회하고 조작 취소를 보낸다.
  판정
  a. 실행기가 조작을 중단시켰다(ERROR_INTERLOCK_TRIPPED).
  b. 조작 서버가 철회를 받았다(기록의 LEASE_REVOKED).
  c. 철회 뒤 팔 실행 요청이 다시 나가지 않았다(조작 서버 기록에서 철회 뒤의 "Execute request accepted" 0건).
  d. 철회 1초 뒤부터 끝까지 팔 관절이 움직이지 않았다(관절마다 0.01 rad 미만).
  e. 집게가 열리지 않았다(철회 때보다 0.02 이상 벌어지지 않음): 쥔 상자를 공중에서 놓지 않는다.
"""
import os
import re
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from ts_interfaces.action import ExecuteLocalTask, ManipulateObject
from ts_interfaces.srv import SetDriveLock
from ts_operations.site import Site

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
G, R = ExecuteLocalTask.Goal, ExecuteLocalTask.Result
ERR = {v: k[6:] for k, v in vars(R).items() if isinstance(v, int) and k.startswith('ERROR_')}
STATUS = {v: k[7:] for k, v in vars(R).items() if isinstance(v, int) and k.startswith('STATUS_')}
ARM = ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')
MANIP_LOG = os.path.join(WS, 'log', 'manipulation_robot_1.log')

rclpy.init()
node = Node('check_lease_revoke')
site = Site(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml'))
M, T = site.team('team_1')['manipulator'], site.team('team_1')['transport']
client = {r: ActionClient(node, ExecuteLocalTask, f'/{r}/execute_local_task') for r in (M, T)}
gate = node.create_client(SetDriveLock, f'/{T}/set_drive_lock')
samples = []          # (시각, {관절: 위치})


def on_joints(m):
    samples.append((time.time(), dict(zip(m.name, m.position))))


node.create_subscription(JointState, f'/{M}/platform/joint_states', on_joints, qos_profile_sensor_data)
results = []


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def verdict(name, ok, detail):
    results.append(ok)
    print(f'[{"통과" if ok else "실패"}] {name}: {detail}', flush=True)


def text(r):
    return '응답 없음' if r is None else f'{STATUS.get(r.status, "?")}/{ERR.get(r.error_code, "?")} — {r.message}'


def run(robot, timeout=200.0, during=None, **fields):
    if not client[robot].wait_for_server(timeout_sec=30.0):
        return None
    future = client[robot].send_goal_async(G(task_id='check-revoke', **fields),
                                           feedback_callback=lambda m: during and during(m.feedback.phase))
    rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
    handle = future.result()
    if handle is None or not handle.accepted:
        return None
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=timeout)
    return done.result().result if done.done() else None


def joint(sample, key):
    """관절 이름에 key가 들어 있는 첫 관절의 위치(이름 앞에 로봇 접두사가 붙는다)."""
    for name, value in sample.items():
        if key in name:
            return value
    return None


def log_lines():
    try:
        with open(MANIP_LOG, encoding='utf-8', errors='replace') as f:
            return f.readlines()
    except OSError:
        return []


spin(3.0)

# 1. 인계 잠금
ok = all((r := run(robot, kind=G.KIND_LOCK, transfer_id='revoke-x1')) is not None and r.status == R.STATUS_SUCCEEDED
         for robot in (M, T))
if not ok:
    verdict('준비: 인계 잠금', False, '잠그지 못했다')
    sys.exit(1)

# 2. 집다가 LIFT에서 상대 잠금을 푼다
mark = {'t': None, 'log': 0}


def trip(p):
    if p == 'LIFT' and mark['t'] is None:
        mark['t'] = time.time()
        mark['log'] = len(log_lines())
        gate.call_async(SetDriveLock.Request(holder='handover', locked=False))
        print(f'       (조작 단계 {p}에서 {T}의 인계 잠금을 풀었다)', flush=True)


OP = ManipulateObject.Goal
goal = G(kind=G.KIND_MANIPULATE, object_id='box_001', partner_robot_id=T, operation=OP.OPERATION_PICK, use_perception=True)
goal.target_pose.header.frame_id = 'base_link'
p = goal.target_pose.pose
p.position.x, p.position.y, p.position.z = map(float, site.table_pick('team_1'))
p.orientation.w = 1.0
# lease는 실행 ID에 묶인다(작업 관리가 발급하는 값을 이 시험이 대신 만든다)
r = run(M, during=trip, kind=goal.kind, object_id=goal.object_id, partner_robot_id=T, operation=goal.operation,
        use_perception=True, target_pose=goal.target_pose, execution_id=f'ex-revoke-{int(time.time())}')
spin(4.0)                                         # 결과 뒤에 늦게 움직이는 것도 잡는다
if mark['t'] is None:
    verdict('준비: LIFT 단계 도달', False, f'LIFT 전에 끝났다 — {text(r)}')
    sys.exit(1)

verdict('a 실행기가 조작 중단', r is not None and r.error_code == R.ERROR_INTERLOCK_TRIPPED, text(r))

after = log_lines()[mark['log']:]
revoked = next((i for i, l in enumerate(after) if 'LEASE_REVOKED' in l), None)
verdict('b 조작 서버가 철회를 받음', revoked is not None,
        after[revoked].strip()[-110:] if revoked is not None else '기록에 LEASE_REVOKED 없음')

again = [l for l in after[(revoked or 0) + 1:] if 'Execute request accepted' in l]
stamp = re.search(r'\[(\d+\.\d+)\]', again[0]) if again else None
verdict('c 철회 뒤 팔 실행 요청 없음', revoked is not None and not again,
        f'철회 뒤 실행 요청 {len(again)}건' + (f' (처음 {stamp.group(1)})' if stamp else ''))

t0 = mark['t']
base = next((s for t, s in samples if t >= t0 + 1.0), None)
late = [s for t, s in samples if t >= t0 + 1.0]
if base is None or not late:
    verdict('d 철회 뒤 팔 정지', False, '관절 상태를 받지 못했다')
else:
    drift = {k: max(abs(joint(s, k) - joint(base, k)) for s in late) for k in ARM if joint(base, k) is not None}
    worst = max(drift, key=drift.get)
    verdict('d 철회 뒤 팔 정지', len(drift) == len(ARM) and drift[worst] < 0.01,
            f'철회 1초 뒤부터 {samples[-1][0] - t0:.1f}초까지 가장 많이 움직인 관절 {worst} {drift[worst]:.4f} rad')

at_trip = next((s for t, s in samples if t >= t0), None)
g0 = joint(at_trip, 'finger_joint') if at_trip else None
g_min = min((joint(s, 'finger_joint') for t, s in samples if t >= t0), default=None)
if g0 is None or g_min is None:
    verdict('e 집게 그대로', False, '집게 관절(finger_joint)을 받지 못했다')
else:
    verdict('e 집게 그대로', g_min > g0 - 0.02,
            f'철회 때 {g0:.3f}, 그 뒤 가장 벌어졌을 때 {g_min:.3f} (0 = 완전히 벌림)')

passed = sum(results)
print(f'[종합] {passed}/{len(results)} 통과', flush=True)
sys.exit(0 if all(results) else 1)
