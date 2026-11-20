#!/usr/bin/env python3
"""실행 계층(A) 시험: 최종 구동 게이트와 로컬 작업 실행기가 설계대로 막고·확인하고·중단시키는지 본다.

두 로봇이 입고 도크 정차 자세에 놓여 있고(scripts/pick_setup.sh 기본 배치, 상자 2개), 인식 노드가 떠 있어야 한다.
scripts/demo_executor.sh가 그렇게 준비한 뒤 이 스크립트를 부른다.

  1. 잠그기 전의 조작 요청은 거절된다(팔이 움직이지 않는다).
  2. 인계 잠금: 두 로봇 모두 "잠김 + 실제 정지 확인"이 된다.
  3. 잠긴 로봇에 주행 명령을 보내도 움직이지 않고, 게이트가 차단 건수를 센다.
  4. 빈 적재함: "비었다" 확인은 성공, "실렸다" 확인은 실패한다.
  5. 실행기를 거쳐 상자를 집어 적재함에 싣는다(A → C).
  6. 실은 뒤 "실렸다" 확인이 성공한다.
  7. 조작 도중 상대 로봇의 잠금이 풀리면 실행기가 조작을 중단시킨다.
  8. 팔이 접히지 않은 상태에서는 잠금 해제가 거절된다. 팔을 접으면 풀린다.
  9. 운송 로봇이 잠금이 풀린 뒤(이동 중인 상태) 실은 상자가 사라지면 LOST로 판정하고 스스로 구동을 잠근다.
"""
import math
import os
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from rclpy.action import ActionClient
from rclpy.node import Node

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GzNode
from ts_interfaces.action import ExecuteLocalTask, ManipulateObject
from ts_interfaces.msg import ActuationState, LoadState
from ts_interfaces.srv import SetDriveLock
from ts_operations.site import Site

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
G, R = ExecuteLocalTask.Goal, ExecuteLocalTask.Result
ERR = {v: k[6:] for k, v in vars(R).items() if isinstance(v, int) and k.startswith('ERROR_')}
STATUS = {v: k[7:] for k, v in vars(R).items() if isinstance(v, int) and k.startswith('STATUS_')}
SLOT = {v: k[5:] for k, v in vars(LoadState).items() if isinstance(v, int) and k.startswith('SLOT_')}
MOTION = {v: k[7:] for k, v in vars(ActuationState).items() if isinstance(v, int) and k.startswith('MOTION_')}

rclpy.init()
node = Node('check_executor')
site = Site(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml'))
M, T = site.team('team_1')['manipulator'], site.team('team_1')['transport']
client = {r: ActionClient(node, ExecuteLocalTask, f'/{r}/execute_local_task') for r in (M, T)}
state, load, phase = {}, {}, {'now': ''}
for r in (M, T):
    node.create_subscription(ActuationState, f'/{r}/actuation_state', lambda m, r=r: state.__setitem__(r, m), 10)
node.create_subscription(LoadState, f'/{T}/load_state', lambda m: load.__setitem__('msg', m), 10)
cmd = node.create_publisher(TwistStamped, f'/{T}/cmd_vel_request', 10)
gate = node.create_client(SetDriveLock, f'/{T}/set_drive_lock')
results = []


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def verdict(name, ok, detail):
    results.append(ok)
    print(f'[{"통과" if ok else "실패"}] {name}: {detail}', flush=True)


def run(robot, timeout=200.0, during=None, **fields):
    """로컬 작업 하나를 실행기에 보내고 결과를 받는다. during(phase)는 실행 중 피드백마다 불린다."""
    if not client[robot].wait_for_server(timeout_sec=30.0):
        return None
    goal = G(task_id='check', **fields)

    def on_feedback(m):
        phase['now'] = m.feedback.phase
        if during:
            during(m.feedback.phase)

    future = client[robot].send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
    handle = future.result()
    if handle is None or not handle.accepted:
        return None
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=timeout)
    return done.result().result if done.done() else None


def text(r):
    return '응답 없음' if r is None else f'{STATUS.get(r.status, "?")}/{ERR.get(r.error_code, "?")} — {r.message}'


def manip_goal(operation, target=(0.0, 0.0, 0.0), container=None, perception=False, object_id='', partner=T):
    f = dict(kind=G.KIND_MANIPULATE, object_id=object_id, partner_robot_id=partner, operation=operation,
             use_perception=perception or container is not None)
    goal = G(**f)
    goal.target_pose.header.frame_id = 'base_link'
    goal.target_pose.pose.position.x, goal.target_pose.pose.position.y, goal.target_pose.pose.position.z = map(float, target)
    goal.target_pose.pose.orientation.w = 1.0
    if container is not None:
        goal.container_pose.header.frame_id = 'base_link'
        p = goal.container_pose.pose
        p.position.x, p.position.y, p.position.z = map(float, container[:3])
        p.orientation.z, p.orientation.w = math.sin(container[3] / 2), math.cos(container[3] / 2)
    f.update(target_pose=goal.target_pose, container_pose=goal.container_pose)
    return f


def gz_pose(model):
    for _ in range(5):
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=10).stdout
        rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
        if len(rows) >= 2:
            return [float(v) for v in rows[0]]
        time.sleep(0.5)
    return None


def set_gate(holder, locked):
    gate.wait_for_service(timeout_sec=5.0)
    future = gate.call_async(SetDriveLock.Request(holder=holder, locked=locked))
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)


source = {r: site.source_dock('team_1', r) for r in (M, T)}
tray = site.tray(source[M][0], source[T][0])
OP = ManipulateObject.Goal
spin(3.0)

# 1. 잠그기 전의 조작 요청
r = run(M, **manip_goal(OP.OPERATION_STOW))
verdict('1 잠금 전 조작 거절', r is not None and r.status == R.STATUS_REJECTED and r.error_code == R.ERROR_NOT_LOCKED, text(r))

# 2. 인계 잠금
ok = True
for robot in (M, T):
    r = run(robot, kind=G.KIND_LOCK, transfer_id='check-x1')
    ok = ok and r is not None and r.status == R.STATUS_SUCCEEDED
spin(0.5)
detail = ', '.join(f'{k}: {"잠김" if s.drive_locked else "안 잠김"}·{MOTION.get(s.motion, "?")}' for k, s in sorted(state.items()))
verdict('2 인계 잠금 + 실제 정지 확인', ok and all(s.drive_locked and s.motion == ActuationState.MOTION_STOPPED for s in state.values()) and len(state) == 2, detail)

# 3. 잠긴 로봇에 주행 명령
before, blocked0 = gz_pose(f'{T}/robot'), state[T].blocked_command_count
end = time.time() + 3.0
while time.time() < end:
    msg = TwistStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.twist.linear.x = 0.3
    cmd.publish(msg)
    spin(0.05)
spin(1.0)
after = gz_pose(f'{T}/robot')
moved = math.hypot(after[0] - before[0], after[1] - before[1])
blocked = state[T].blocked_command_count - blocked0
verdict('3 잠금 중 주행 명령 차단', moved < 0.005 and blocked > 10, f'0.3 m/s를 3초 보냄 → 이동 {moved * 1000:.1f} mm, 게이트가 차단한 명령 {blocked}건')

# 4. 빈 적재함의 확인
r1 = run(T, kind=G.KIND_CONFIRM_LOAD, slot_index=0, expected_load_state=LoadState.SLOT_EMPTY)
r2 = run(T, kind=G.KIND_CONFIRM_LOAD, slot_index=0, expected_load_state=LoadState.SLOT_STOWED, object_id='box_001')
verdict('4 빈 자리 확인', r1 is not None and r1.status == R.STATUS_SUCCEEDED and r2 is not None and r2.error_code == R.ERROR_LOAD_MISMATCH,
        f'"비었다" → {text(r1)} / "실렸다" → {text(r2)}')

# 5. 실행기를 거쳐 싣기
r = run(M, **manip_goal(OP.OPERATION_PICK, site.table_pick('team_1'), perception=True, object_id='box_001'))
picked = r is not None and r.status == R.STATUS_SUCCEEDED
if picked:
    r = run(M, **manip_goal(OP.OPERATION_PLACE, Site.tray_slot(tray, 0, lift=0.01), container=tray, object_id='box_001'))
loaded = picked and r is not None and r.status == R.STATUS_SUCCEEDED
verdict('5 실행기를 거친 집기·싣기 (A → C)', loaded, text(r))

# 6. 실은 뒤의 확인
r = run(T, kind=G.KIND_CONFIRM_LOAD, slot_index=0, expected_load_state=LoadState.SLOT_STOWED, object_id='box_001')
spin(0.5)
verdict('6 적재 확인', r is not None and r.status == R.STATUS_SUCCEEDED and load['msg'].slot_states[0] == LoadState.SLOT_STOWED,
        text(r) + f' / 자리별 판정 {[SLOT.get(s, "?") for s in load["msg"].slot_states]}')

# 7. 조작 도중 상대 로봇의 잠금이 풀린다
tripped = {'done': False}


def unlock_partner(p):
    if p in ('APPROACH', 'DESCEND') and not tripped['done']:
        tripped['done'] = True
        gate.call_async(SetDriveLock.Request(holder='handover', locked=False))
        print(f'       (조작 단계 {p}에서 {T}의 인계 잠금을 풀었다)', flush=True)


r = run(M, during=unlock_partner, **manip_goal(OP.OPERATION_PICK, site.table_pick('team_1'), perception=True, object_id='box_002'))
verdict('7 실행 중 조건이 깨지면 조작 중단', r is not None and r.error_code == R.ERROR_INTERLOCK_TRIPPED,
        text(r) + (f' (멈춘 조작 단계: {r.failed_phase or phase["now"]})' if r is not None else ''))

# 8. 팔이 접히지 않았으면 잠금을 풀지 않는다
r1 = run(M, kind=G.KIND_UNLOCK, transfer_id='check-x1')
set_gate('handover', True)                     # 상대를 다시 잠가야 팔을 접을 수 있다
spin(1.5)
r2 = run(M, **manip_goal(OP.OPERATION_STOW))
r3 = run(M, kind=G.KIND_UNLOCK, transfer_id='check-x1')
verdict('8 팔을 접어야 잠금 해제', r1 is not None and r1.error_code == R.ERROR_ARM_NOT_STOWED and r2 is not None
        and r2.status == R.STATUS_SUCCEEDED and r3 is not None and r3.status == R.STATUS_SUCCEEDED,
        f'팔을 뻗은 채 → {text(r1)} / 접은 뒤 → {text(r3)}')

# 9. 이동 중(잠금 해제 뒤) 실은 상자가 사라진다
r = run(T, kind=G.KIND_UNLOCK, transfer_id='check-x1')
spin(2.0)
calm = load['msg'].slot_states[0] == LoadState.SLOT_STOWED and not state[T].drive_locked
req = Entity()
req.name, req.type = 'box_001', Entity.MODEL
GzNode().request(f'/world/{site.layout["world"]}/remove', req, Entity, Boolean, 5000)
t0 = time.time()
while time.time() - t0 < 8.0 and not (load['msg'].slot_states[0] == LoadState.SLOT_LOST and 'protection:load' in state[T].lock_holders):
    spin(0.1)
took = time.time() - t0
verdict('9 운송 중 적재 이탈 → LOST + 보호 잠금', calm and load['msg'].slot_states[0] == LoadState.SLOT_LOST and 'protection:load' in state[T].lock_holders,
        f'상자를 없앤 뒤 {took:.1f}초: 자리 0 {SLOT.get(load["msg"].slot_states[0], "?")}, {T} 잠금 {list(state[T].lock_holders)}')

print(f'종합: {"통과" if all(results) else "실패"} ({sum(results)}/{len(results)})')
rclpy.shutdown()
sys.exit(0 if all(results) else 1)
