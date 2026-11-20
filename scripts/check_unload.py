#!/usr/bin/env python3
"""선반에 내려놓기 점검: 목적지에서 조작 로봇이 운송 로봇 적재함의 상자를 집어 선반 2단에 놓는지 확인한다.

사용: python3 scripts/check_unload.py <조작 robot_id> <운송 robot_id> <상자 모델 이름> [--slot 0~2] [--shelf 0~2] [--verify]
  --slot    상자가 놓여 있는 적재함 자리(입고 때 놓은 자리, scripts/check_pick.py와 같은 번호)
  --shelf   선반 위의 놓을 자리(가운데, 왼쪽, 오른쪽 순)
  --verify  동작은 하지 않고, 상자가 지금 선반의 그 자리에 있는지만 판정한다
두 로봇은 목적지 정차 자세에 서 있어야 한다(scripts/demo_dock.sh --deliver 또는 scripts/demo_unload.sh).

서버에 보내는 것(실제 값은 쓰지 않는다. 모두 "정차 자세에 정확히 섰다면"의 예상 값이다):
  집기  적재함의 예상 자세와 그 안의 자리. 서버가 집게 카메라로 적재함을 찾아 보정한다. 상자 자체를 다시 찾지는 않는다.
  놓기  선반 2단 앞쪽 가장자리의 자리. 선반은 카메라로 재지 않는다(정밀 정차 결과를 믿는다).
결과 판정에는 가제보의 실제 값을 쓴다.

선반 1단은 쓰지 않는다: 바로 위에 2단 판이 있어 위에서 내려놓는 팔이 들어가지 못한다.
"""
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from ts_interfaces.action import ManipulateObject

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
manip, transport, box = sys.argv[1], sys.argv[2], sys.argv[3]


def option(name, default):
    return int(sys.argv[sys.argv.index(name) + 1]) if name in sys.argv else default


slot, shelf = option('--slot', 0), option('--shelf', 0)
BOX = 0.10
BASE_Z = 0.132                               # 바닥에서 차체 기준점(base_link)까지
TRAY_FLOOR = 0.224 + 0.01 + 0.15 + 0.01      # base_link에서 적재함 바닥 윗면까지(tray.urdf.xacro)
TRAY_OFFSET = ((0.15, 0.0, -0.15)[slot], 0.10)   # 적재함 자리: scripts/check_pick.py와 같다
# 선반 위의 자리. 앞뒤: 선반 앞 가장자리에서 0.10 m 안(상자 앞면이 가장자리에서 5 cm 안).
# 좌우: 가운데, 왼쪽, 오른쪽(팔 받침에서 0.65~0.67 m).
SHELF_INSET = 0.10
SHELF_LATERAL = (0.0, 0.15, -0.15)[shelf]
SHELF_APPROACH = 0.08                        # 선반 위 접근 높이(m). 팔이 멀리 뻗는 자리라 기본값 0.12보다 낮춘다
GOAL_TIMEOUT = 150.0

layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
team = next(t for t in layout['teams'].values() if t['manipulator'] == manip)
slot_name = team['slots'][0]
dest = team['dest'][slot_name]
shelf_top = layout['shelf_top_z'][1]
# 선반 위 놓을 자리(월드): 판정에 쓰는 실제 목표
place_w = (layout['rack_x'] - 0.40 + SHELF_INSET, layout['slots'][slot_name]['y'] + SHELF_LATERAL, shelf_top + BOX / 2)


def pose(model):
    for _ in range(5):               # 가제보가 바쁘면 응답이 비어 올 때가 있어 다시 묻는다
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=10).stdout
        rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
        if len(rows) >= 2:
            return [float(v) for v in rows[0]], float(rows[1][2])
        time.sleep(0.5)
    sys.exit(f'가제보에서 {model}의 자세를 읽지 못했다')


def to_base(p, base_xyz, base_yaw):
    dx, dy = p[0] - base_xyz[0], p[1] - base_xyz[1]
    c, s = math.cos(-base_yaw), math.sin(-base_yaw)
    return c * dx - s * dy, s * dx + c * dy, p[2] - base_xyz[2]


def verify():
    b, _ = pose(box)
    dxy = math.hypot(b[0] - place_w[0], b[1] - place_w[1])
    on_shelf = abs(b[2] - place_w[2]) < 0.02
    print(f'[결과] 상자 최종 위치 ({b[0]:.3f}, {b[1]:.3f}, {b[2]:.3f}): 목표 ({place_w[0]:.3f}, {place_w[1]:.3f})에서 '
          f'수평 {dxy:.3f} m, 선반 2단 위 {"예" if on_shelf else "아니오"}')
    return on_shelf and dxy < 0.04


if '--verify' in sys.argv:
    ok = verify()
    print('종합:', '통과' if ok else '실패')
    sys.exit(0 if ok else 1)

# 서버에 보낼 예상 값(조작 로봇 차체 기준): 두 로봇이 목적지 정차 자세에 정확히 섰다고 가정한다
pm, pt = dest['park'][manip], dest['park'][transport]
nx, ny, _ = to_base((pt[0], pt[1], 0.0), (pm[0], pm[1], 0.0), pm[2])
nyaw = pt[2] - pm[2]
nominal_tray = (nx, ny, TRAY_FLOOR, nyaw)
side = 1.0 if -(-nx * math.sin(nyaw) + ny * math.cos(nyaw)) > 0 else -1.0     # 적재함에서 조작 로봇이 있는 쪽
ox, oy = TRAY_OFFSET[0], side * TRAY_OFFSET[1]
nominal_pick = (nx + ox * math.cos(nyaw) - oy * math.sin(nyaw), ny + ox * math.sin(nyaw) + oy * math.cos(nyaw),
                TRAY_FLOOR + BOX / 2)
px, py, _ = to_base((place_w[0], place_w[1], 0.0), (pm[0], pm[1], 0.0), pm[2])
nominal_place = (px, py, place_w[2] - BASE_Z + 0.01)        # 1 cm 위에서 놓는다
ARM_X = 0.20
(m_xyz, m_yaw), (b_xyz, _) = pose(f'{manip}/robot'), pose(box)
true_pick = to_base(b_xyz, m_xyz, m_yaw)
print(f'[입력] 집을 곳(예상) ({nominal_pick[0]:.3f}, {nominal_pick[1]:.3f}, {nominal_pick[2]:.3f}), 실제 상자와의 차이 '
      f'{math.hypot(nominal_pick[0] - true_pick[0], nominal_pick[1] - true_pick[1]) * 1000:.0f} mm, '
      f'팔 받침에서 수평 {math.hypot(nominal_pick[0] - ARM_X, nominal_pick[1]):.2f} m')
print(f'[입력] 놓을 곳(예상) ({nominal_place[0]:.3f}, {nominal_place[1]:.3f}, {nominal_place[2]:.3f}) = {slot_name} 2단, '
      f'팔 받침에서 수평 {math.hypot(nominal_place[0] - ARM_X, nominal_place[1]):.2f} m', flush=True)

rclpy.init()
node = rclpy.create_node('check_unload')
client = ActionClient(node, ManipulateObject, f'/{manip}/manipulate_object')
STATUS = {ManipulateObject.Result.STATUS_SUCCEEDED: '성공', ManipulateObject.Result.STATUS_FAILED: '실패',
          ManipulateObject.Result.STATUS_CANCELED: '취소됨', ManipulateObject.Result.STATUS_REJECTED: '거절됨'}


def send(name, operation, xyz, container=None, approach=0.0):
    """Goal 하나를 보내고 끝날 때까지 기다린다. (성공 여부, 결과 또는 None)을 돌려준다."""
    goal = ManipulateObject.Goal()
    goal.task_id, goal.object_id, goal.operation = f'unload_{box}', box, operation
    goal.target_pose.header.frame_id = 'base_link'
    goal.target_pose.pose.position.x, goal.target_pose.pose.position.y, goal.target_pose.pose.position.z = \
        (float(v) for v in xyz)
    goal.target_pose.pose.orientation.w = 1.0
    goal.approach_height_m = approach
    if container is not None:
        goal.use_perception = True
        c = goal.container_pose
        c.header.frame_id = 'base_link'
        c.pose.position.x, c.pose.position.y, c.pose.position.z = (float(v) for v in container[:3])
        c.pose.orientation.z, c.pose.orientation.w = math.sin(container[3] / 2), math.cos(container[3] / 2)
    started, phases = time.time(), []

    def on_feedback(msg):
        if not phases or phases[-1] != msg.feedback.phase:
            phases.append(msg.feedback.phase)

    sent = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
    handle = sent.result() if sent.done() else None
    if handle is None or not handle.accepted:
        print(f'[{name}] 서버가 Goal을 받지 않았다(거절 또는 응답 없음)')
        return False, None
    done = handle.get_result_async()
    rclpy.spin_until_future_complete(node, done, timeout_sec=GOAL_TIMEOUT)
    if not done.done():
        print(f'[{name}] {GOAL_TIMEOUT:.0f}초 안에 끝나지 않아 취소를 요청했다 (거친 단계: {" → ".join(phases)})')
        rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=5.0)
        return False, None
    result = done.result().result
    ok = done.result().status == GoalStatus.STATUS_SUCCEEDED and result.status == ManipulateObject.Result.STATUS_SUCCEEDED
    print(f'[{name}] {STATUS.get(result.status, "알 수 없음")}, 소요 {time.time() - started:.0f}s(벽시계), '
          f'단계 {" → ".join(phases)}' + (f' — {result.message}' if result.message else ''), flush=True)
    return ok, result


def robots(tag):
    """두 로봇의 실제 자세를 한 줄로 남긴다(작업 중에 로봇이 밀리지 않았는지 보려고)."""
    (m, myaw), (t, tyaw) = pose(f'{manip}/robot'), pose(f'{transport}/robot')
    print(f'[로봇 위치/{tag}] {manip} ({m[0]:.3f}, {m[1]:.3f}, {math.degrees(myaw):.1f}도), '
          f'{transport} ({t[0]:.3f}, {t[1]:.3f}, {math.degrees(tyaw):.1f}도)', flush=True)


done = False
if not client.wait_for_server(timeout_sec=90.0):
    print(f'[결과] 조작 액션 서버 /{manip}/manipulate_object 가 90초 안에 나타나지 않았다')
else:
    robots('시작')
    picked, result = send('집기', ManipulateObject.Goal.OPERATION_PICK, nominal_pick, container=nominal_tray)
    robots('집은 뒤')
    if picked and result is not None:
        p = result.object_pose.pose.position
        print(f'[집기] 보정된 집을 곳과 실제 상자의 차이 x {(p.x - true_pick[0]) * 1000:+.0f} mm, y {(p.y - true_pick[1]) * 1000:+.0f} mm')
        done, _ = send('놓기', ManipulateObject.Goal.OPERATION_PLACE, nominal_place, approach=SHELF_APPROACH)
        robots('놓은 뒤')
    else:
        print('[놓기] 집기가 끝나지 않아 보내지 않았다')
node.destroy_node()
rclpy.shutdown()

time.sleep(3.0)
ok = verify() and done
print(f'[결과] 액션 두 개 {"모두 성공" if done else "중 실패 있음"}')
print('종합:', '통과' if ok else '실패')
sys.exit(0 if ok else 1)
