#!/usr/bin/env python3
"""집어 옮기기 점검: 작업대의 상자를 조작 로봇이 집어 운송 로봇의 적재함에 놓는지 확인한다.

사용: python3 scripts/check_pick.py <조작 robot_id> <운송 robot_id> <상자 모델 이름> [--camera] [--slot 0~2] [--verify]
  --tray-camera  놓을 자리를 운송 로봇의 실제 위치로 계산하지 않고, 서버가 집게 카메라로 적재함을 찾아 정하게 한다.
  --verify  동작은 하지 않고, 상자가 지금 그 자리에 놓여 있는지만 판정한다. 뒤 상자를 옮기다가 먼저 놓은
            상자를 건드리지 않았는지 보려고, 모든 상자를 옮긴 뒤 상자마다 한 번씩 부른다.
조작 로봇의 조작 액션 서버(/<robot>/manipulate_object)에 PICK, PLACE Goal을 차례로 보낸다.
서버는 미리 떠 있어야 한다(scripts/pick_setup.sh가 띄운다).

--camera가 없으면 집을 위치로 가제보의 실제 상자 위치를 보낸다. --camera면 예상 지점만 보내고
실제 위치는 서버가 집게 카메라 인식으로 정한다. 놓을 자리는 운송 로봇의 실제 위치에서 계산한다
(적재함 인식은 아직 없다). 결과 판정에는 가제보의 실제 값을 쓴다.
"""
import math
import os
import subprocess
import sys
import time

import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from ts_interfaces.action import ManipulateObject

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
manip, transport, box = sys.argv[1], sys.argv[2], sys.argv[3]
use_camera = '--camera' in sys.argv          # 상자 위치를 카메라 인식으로 받는다(기본은 가제보 실제 값)
tray_camera = '--tray-camera' in sys.argv    # 놓을 자리도 적재함을 카메라로 찾아 정한다(기본은 가제보 실제 값)
# 관측 지점(차체 기준): 로봇이 정차 위치에 정확히 섰다고 가정했을 때의 집기 예상 위치. 실제 값을 쓰지 않는다.
# x: 정차 자세(-8.53)에서 집기 지점(pick_x -9.38)까지 0.85 m. z: 작업대 윗면 높이 0.50 - 차체 기준점 높이 0.132
OBSERVE = (0.85, 0.0, 0.368)
BOX = 0.10                       # 상자 한 변
TRAY_FLOOR = 0.224 + 0.01 + 0.15 + 0.01    # base_link에서 적재함 바닥 윗면까지(tray.urdf.xacro)
# 적재함 안의 놓을 자리 3곳: 적재함 중심에서 앞뒤로 (0.15, 0, -0.15) m, 모두 조작 로봇 쪽으로 0.10 m.
# 조작 로봇에서 먼 쪽 절반은 팔 도달 범위(0.80 m)를 넘어서 쓰지 않는다.
# 조작 로봇은 운송 로봇보다 0.15 m 뒤에 선다(팔 받침이 차체 중심보다 0.20 m 앞이라, 그래야 세 자리가
# 모두 팔 받침에서 0.71 m 이내다. 나란히 서면 맨 뒷자리가 0.76 m가 되어 팔이 스스로와 스치는 경로가 나온다).
slot = int(sys.argv[sys.argv.index('--slot') + 1]) if '--slot' in sys.argv else 0
TRAY_OFFSET = ((0.15, 0.0, -0.15)[slot], 0.10)
GOAL_TIMEOUT = 150.0             # Goal 하나의 제한 시간(벽시계 초)


def pose(model):
    for _ in range(5):               # 가제보가 바쁘면 응답이 비어 올 때가 있어 다시 묻는다
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=10).stdout
        rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
        if len(rows) >= 2:
            return [float(v) for v in rows[0]], float(rows[1][2])
        time.sleep(0.5)
    sys.exit(f'가제보에서 {model}의 자세를 읽지 못했다')


def wrap(a):
    """각도를 -π ~ π로 접는다."""
    return math.atan2(math.sin(a), math.cos(a))


def to_base(p, base_xyz, base_yaw):
    dx, dy = p[0] - base_xyz[0], p[1] - base_xyz[1]
    c, s = math.cos(-base_yaw), math.sin(-base_yaw)
    return c * dx - s * dy, s * dx + c * dy, p[2] - base_xyz[2]


(m_xyz, m_yaw), (t_xyz, t_yaw), (b_xyz, _) = pose(f'{manip}/robot'), pose(f'{transport}/robot'), pose(box)
# 놓을 지점(월드): 적재함 중심에서 앞으로, 그리고 조작 로봇 쪽으로 치우친 곳
fwd = (math.cos(t_yaw), math.sin(t_yaw))
left = (-math.sin(t_yaw), math.cos(t_yaw))
side = 1.0 if (m_xyz[0] - t_xyz[0]) * left[0] + (m_xyz[1] - t_xyz[1]) * left[1] > 0 else -1.0
place_w = (t_xyz[0] + TRAY_OFFSET[0] * fwd[0] + side * TRAY_OFFSET[1] * left[0],
           t_xyz[1] + TRAY_OFFSET[0] * fwd[1] + side * TRAY_OFFSET[1] * left[1],
           t_xyz[2] + TRAY_FLOOR + BOX / 2 + 0.01)
pick_b, place_b = to_base(b_xyz, m_xyz, m_yaw), to_base(place_w, m_xyz, m_yaw)
ARM_X = 0.20
print(f'[입력] 상자 월드 ({b_xyz[0]:.3f}, {b_xyz[1]:.3f}, {b_xyz[2]:.3f}) → 차체 기준 ({pick_b[0]:.3f}, {pick_b[1]:.3f}, {pick_b[2]:.3f}), '
      f'팔 받침에서 수평 {math.hypot(pick_b[0] - ARM_X, pick_b[1]):.2f} m')
print(f'[입력] 놓을 곳 월드 ({place_w[0]:.3f}, {place_w[1]:.3f}, {place_w[2]:.3f}) → 차체 기준 ({place_b[0]:.3f}, {place_b[1]:.3f}, {place_b[2]:.3f}), '
      f'팔 받침에서 수평 {math.hypot(place_b[0] - ARM_X, place_b[1]):.2f} m')
if use_camera:
    print('[입력] 상자 위치는 카메라 인식 결과를 쓴다(위의 실제 값은 비교용)')

# 적재함도 카메라로 찾을 때: 서버에는 "두 로봇이 정차 자세에 정확히 섰다면 적재함이 있을 자리"(예상 자세)와
# 그 적재함 안의 놓을 자리만 보낸다. 실제 위치는 서버가 집게 카메라로 재서 보정한다. 실제 값은 비교에만 쓴다.
if tray_camera:
    import yaml
    team = next(t for t in yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))['teams'].values()
                if t['manipulator'] == manip)
    pm, pt = team['source_park'][manip], team['source_park'][transport]
    nx, ny, _ = to_base((pt[0], pt[1], 0.0), (pm[0], pm[1], 0.0), pm[2])
    nyaw = pt[2] - pm[2]
    nominal_tray_b = (nx, ny, TRAY_FLOOR, nyaw)
    # 조작 로봇 쪽 = 적재함 좌표에서 조작 로봇(차체 기준 원점)이 있는 쪽
    nside = 1.0 if -(-nx * math.sin(nyaw) + ny * math.cos(nyaw)) > 0 else -1.0
    ox, oy = TRAY_OFFSET[0], nside * TRAY_OFFSET[1]
    nominal_place_b = (nx + ox * math.cos(nyaw) - oy * math.sin(nyaw), ny + ox * math.sin(nyaw) + oy * math.cos(nyaw),
                       TRAY_FLOOR + BOX / 2 + 0.01)
    tx, ty, tz = to_base(t_xyz, m_xyz, m_yaw)
    true_tray_b = (tx, ty, tz + TRAY_FLOOR, t_yaw - m_yaw)
    print(f'[입력] 놓을 자리는 적재함을 카메라로 찾아 정한다. 서버에 보내는 예상 자리 ({nominal_place_b[0]:.3f}, {nominal_place_b[1]:.3f}), '
          f'실제 자리와의 차이 {math.hypot(nominal_place_b[0] - place_b[0], nominal_place_b[1] - place_b[1]) * 1000:.0f} mm')
sys.stdout.flush()

rclpy.init()
node = rclpy.create_node('check_pick')
client = ActionClient(node, ManipulateObject, f'/{manip}/manipulate_object')
STATUS = {ManipulateObject.Result.STATUS_SUCCEEDED: '성공', ManipulateObject.Result.STATUS_FAILED: '실패',
          ManipulateObject.Result.STATUS_CANCELED: '취소됨', ManipulateObject.Result.STATUS_REJECTED: '거절됨'}


def send(name, operation, xyz, perception=False, container=None):
    """Goal 하나를 보내고 끝날 때까지 기다린다. (성공 여부, 결과 또는 None)을 돌려준다.
    container는 (x, y, z, yaw): 인식으로 놓을 때의 예상 적재함 자세(차체 기준)."""
    goal = ManipulateObject.Goal()
    goal.task_id, goal.object_id, goal.operation, goal.use_perception = f'check_{box}', box, operation, perception
    goal.target_pose.header.frame_id = 'base_link'
    goal.target_pose.pose.position.x, goal.target_pose.pose.position.y, goal.target_pose.pose.position.z = \
        (float(v) for v in xyz)
    goal.target_pose.pose.orientation.w = 1.0
    if container is not None:
        c = goal.container_pose
        c.header.frame_id = 'base_link'
        c.pose.position.x, c.pose.position.y, c.pose.position.z = (float(v) for v in container[:3])
        c.pose.orientation.z, c.pose.orientation.w = math.sin(container[3] / 2), math.cos(container[3] / 2)
    started = time.time()
    phases = []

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


t0 = time.time()
done = False
if '--verify' in sys.argv:
    done = True                  # 동작 없이 상자가 지금도 지정한 자리에 있는지만 본다
elif not client.wait_for_server(timeout_sec=90.0):
    print(f'[결과] 조작 액션 서버 /{manip}/manipulate_object 가 90초 안에 나타나지 않았다')
else:
    PICK, PLACE = ManipulateObject.Goal.OPERATION_PICK, ManipulateObject.Goal.OPERATION_PLACE
    picked, result = send('집기', PICK, OBSERVE if use_camera else pick_b, perception=use_camera)
    if result is not None and use_camera and picked:
        p = result.object_pose.pose.position
        err = [d - q for d, q in zip((p.x, p.y, p.z), pick_b)]
        print(f'[인식] 실제 대비 오차 x {err[0] * 1000:+.0f} mm, y {err[1] * 1000:+.0f} mm, z {err[2] * 1000:+.0f} mm')
    if picked and tray_camera:
        done, result = send('놓기', PLACE, nominal_place_b, perception=True, container=nominal_tray_b)
        if result is not None and result.container_pose.header.frame_id:
            c, q = result.container_pose.pose.position, result.container_pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            print(f'[적재함 인식] 실제 대비 오차 x {(c.x - true_tray_b[0]) * 1000:+.0f} mm, y {(c.y - true_tray_b[1]) * 1000:+.0f} mm, '
                  f'방향 {math.degrees(wrap(yaw - true_tray_b[3])):+.1f}도 '
                  f'(실제 적재함은 예상에서 x {(true_tray_b[0] - nominal_tray_b[0]) * 1000:+.0f} mm, '
                  f'y {(true_tray_b[1] - nominal_tray_b[1]) * 1000:+.0f} mm, {math.degrees(wrap(true_tray_b[3] - nominal_tray_b[3])):+.1f}도 벗어나 있었다)')
    elif picked:
        done, _ = send('놓기', PLACE, place_b)
    else:
        print('[놓기] 집기가 끝나지 않아 보내지 않았다')
node.destroy_node()
rclpy.shutdown()

time.sleep(3.0)
(b2, _), (t2, _) = pose(box), pose(f'{transport}/robot')
dxy = math.hypot(b2[0] - place_w[0], b2[1] - place_w[1])
in_tray = abs(to_base(b2, t2, t_yaw)[0]) < 0.28 - BOX / 2 and abs(to_base(b2, t2, t_yaw)[1]) < 0.23 - BOX / 2
height_ok = abs(b2[2] - (t2[2] + TRAY_FLOOR + BOX / 2)) < 0.02
spot_ok = dxy < 0.04             # 지정한 자리에 놓였는지(옆 자리와의 간격이 0.05 m다)
print(f'[결과] 전체 소요 {time.time() - t0:.0f}s(벽시계)')
print(f'[결과] 상자 최종 위치 ({b2[0]:.3f}, {b2[1]:.3f}, {b2[2]:.3f}): 목표에서 수평 {dxy:.3f} m, '
      f'적재함 안 {"예" if in_tray else "아니오"}, 바닥에 놓임 {"예" if height_ok else "아니오"}')
if '--verify' not in sys.argv:
    print(f'[결과] 액션 두 개 {"모두 성공" if done else "중 실패 있음"}')
if not spot_ok:
    print('[결과] 지정한 자리에서 0.04 m 넘게 벗어났다')
ok = done and in_tray and height_ok and spot_ok
print('종합:', '통과' if ok else '실패')
sys.exit(0 if ok else 1)
