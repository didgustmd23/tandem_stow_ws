#!/usr/bin/env python3
"""지도 작성 주행: 정해진 경유점을 Nav2로 차례로 돈다(SLAM이 위치를 제공).

사용: python3 scripts/mapping_drive.py <robot_id>
경유점은 월드 좌표이며, 로봇을 월드 원점에 두고 SLAM을 시작했다는 전제다.
각 경유점에서 SLAM 추정 위치와 가제보 실제 위치의 차이를 기록한다(실제 위치는 평가에만 쓴다).
"""
import math
import subprocess
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener

# 동쪽 구역 한 바퀴 → 북쪽 통로 C-02로 서쪽에 → 서쪽 구역 한 바퀴 → 남쪽 통로 C-03으로 동쪽에
# → 가운데 통로 C-01로 다시 서쪽에 → 통로 중앙으로 복귀. 세 통로를 모두 한 번씩 지난다.
WAYPOINTS = [(3.2, 0.0), (3.2, -6.0), (7.8, -6.0), (7.8, 0.0), (7.8, 5.0), (5.8, 3.8), (3.2, 4.45),
             (-3.2, 4.45), (-7.5, 5.3), (-8.2, 3.3), (-8.2, -3.3), (-7.5, -6.0), (-3.2, -4.45),
             (3.2, -4.45), (3.2, 0.0), (-3.2, 0.0), (0.0, 0.0)]

robot = sys.argv[1] if len(sys.argv) > 1 else 'robot_2'
rclpy.init()
n = Node('mapping_drive', namespace=robot)
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
buf = Buffer()
TransformListener(buf, n)       # 노드 namespace의 tf 토픽은 아래 remap으로 연결된다
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def truth():
    out = subprocess.run(['gz', 'model', '-m', f'{robot}/robot', '-p'], capture_output=True, text=True, timeout=10).stdout
    rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
    return float(rows[0][0]), float(rows[0][1]), float(rows[1][2])


def estimate():
    try:
        t = buf.lookup_transform('map', 'base_link', Time(), Duration(seconds=0.5)).transform
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    except Exception:
        return None


if not nav.wait_for_server(timeout_sec=90.0):
    print('navigate_to_pose 액션 서버 없음'); sys.exit(1)
spin(3.0)
ok_count, errs = 0, []
t_start = time.time()
for i, (x, y) in enumerate(WAYPOINTS):
    nx, ny = WAYPOINTS[i + 1] if i + 1 < len(WAYPOINTS) else (x + 1.0, y)
    yaw = math.atan2(ny - y, nx - x)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    gh = None
    for attempt in range(8):
        # 시각을 0으로 둔다(= 가장 최근 변환 사용). 현재 시각을 넣으면 SLAM의 map→odom 변환이
        # 그 시각보다 약간 늦어, 제어기가 "미래 시각의 변환이 없다"며 목표를 중단한다.
        fut = nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh and gh.accepted:
            break
        spin(4.0)
    if not gh or not gh.accepted:
        print(f'[{i + 1:2d}/{len(WAYPOINTS)}] ({x:5.1f}, {y:5.1f}) 목표 거절', flush=True)
        continue
    rf = gh.get_result_async()
    t0 = time.time()
    while not rf.done() and time.time() - t0 < 240:
        spin(0.5)
    if not rf.done():
        gh.cancel_goal_async(); spin(2.0); status = 'timeout'
    else:
        status = rf.result().status
    spin(1.0)
    est, (tx, ty, tyaw) = estimate(), truth()
    err = math.hypot(est[0] - tx, est[1] - ty) if est else float('nan')
    errs.append(err)
    ok_count += status == 4
    print(f'[{i + 1:2d}/{len(WAYPOINTS)}] 목표 ({x:5.1f}, {y:5.1f}) 상태 {status} | 실제 ({tx:6.2f}, {ty:6.2f}) '
          f'SLAM 추정 {"(%6.2f, %6.2f)" % est[:2] if est else "없음"} 오차 {err:.3f} m | {time.time() - t0:4.0f}s', flush=True)
valid = [e for e in errs if e == e]
print(f'경유점 {ok_count}/{len(WAYPOINTS)} 도달, SLAM 위치 오차 평균 {sum(valid) / max(1, len(valid)):.3f} m, '
      f'최대 {max(valid) if valid else float("nan"):.3f} m, 총 {time.time() - t_start:.0f}s(벽시계)')
rclpy.shutdown()
sys.exit(0 if ok_count >= len(WAYPOINTS) - 2 else 1)
