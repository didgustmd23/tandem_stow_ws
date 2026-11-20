#!/usr/bin/env python3
"""정밀 정차 점검: Nav2로 접근 시작점까지 간 뒤 정밀 정차 액션으로 목표 자세에 세우고, 실제 위치와 비교한다.

사용: python3 scripts/check_dock.py <robot_id> <x> <y> <yaw> [--init x y yaw] [--standoff 1.2] [--no-nav]
                                    [--tolerance 0.03] [--pass-error 0.05]
  목표는 map 기준 정차 자세다. 접근 시작점은 목표에서 목표 방향의 반대로 standoff만큼 물러난 곳이다.
  --init    그 자세로 AMCL을 초기화한다(생략하면 이미 초기화된 것으로 본다).
  --init-only  AMCL 초기화만 하고 끝낸다. Nav2는 위치 추정이 시작돼야 켜지고 오래 기다리면 기동을 포기하므로,
            여러 대를 차례로 움직일 때는 먼저 모든 로봇을 초기화해 둔다.
  --no-nav  Nav2 주행을 건너뛰고 지금 자리에서 바로 정밀 정차를 부른다.
  --edge    정차 기준선(map 기준 양 끝점). 주면 서버가 라이다로 이 면을 보고 정차한다. 없으면 위치 추정만 쓴다.
가제보 실제 위치는 평가에만 쓴다(위치 추정·제어 입력으로 쓰지 않는다).
통과 기준: 액션 성공, 그리고 실제 위치의 접근선 방향·옆 방향 오차가 각각 pass-error 이내, 방향 오차 0.05 rad 이내.
"""
import argparse
import math
import subprocess
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from ts_interfaces.action import DockAtPose

ap = argparse.ArgumentParser()
ap.add_argument('robot'); ap.add_argument('x', type=float); ap.add_argument('y', type=float); ap.add_argument('yaw', type=float)
ap.add_argument('--init', type=float, nargs=3)
ap.add_argument('--standoff', type=float, default=1.2)
ap.add_argument('--no-nav', action='store_true')
ap.add_argument('--init-only', action='store_true')
ap.add_argument('--edge', type=float, nargs=4, metavar=('AX', 'AY', 'BX', 'BY'))
ap.add_argument('--tolerance', type=float, default=0.03)
ap.add_argument('--pass-error', type=float, default=0.05)
args = ap.parse_args()


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def truth():
    """가제보의 실제 자세 (x, y, yaw)."""
    out = subprocess.run(['gz', 'model', '-m', f'{args.robot}/robot', '-p'], capture_output=True, text=True, timeout=10).stdout
    rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
    return float(rows[0][0]), float(rows[0][1]), float(rows[1][2])


def line_errors(x, y, yaw):
    """목표 접근선 기준 오차: (접근선 방향으로 남은 거리, 옆으로 벗어난 거리(왼쪽 +), 방향 차이)."""
    dx, dy = args.x - x, args.y - y
    c, s = math.cos(args.yaw), math.sin(args.yaw)
    return dx * c + dy * s, -(-dx * s + dy * c), wrap(yaw - args.yaw)


rclpy.init()
n = Node('check_dock', namespace=args.robot)
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
est = {}
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: est.update(p=m.pose.pose), qos)
init_pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
dock = ActionClient(n, DockAtPose, 'dock_at_pose')


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def fail(text):
    print(text); print('종합: 실패'); rclpy.shutdown(); sys.exit(1)


def pose_msg(target, x, y, yaw):
    target.header.frame_id = 'map'            # 시각은 0으로 둔다(= 가장 최근 변환 사용)
    target.pose.position.x, target.pose.position.y = x, y
    target.pose.orientation.z, target.pose.orientation.w = quat(yaw)


if args.init:
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = args.init[0], args.init[1]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = quat(args.init[2])
    m.pose.covariance[0] = m.pose.covariance[7] = 0.25 ** 2
    m.pose.covariance[35] = 0.2 ** 2
    for _ in range(60):                    # AMCL이 활성화될 때까지 반복해서 보낸다
        m.header.stamp = n.get_clock().now().to_msg()
        init_pub.publish(m)
        spin(0.5)
        if 'p' in est:
            break
    spin(2.0)
    if 'p' not in est:
        fail('AMCL 추정이 나오지 않음')
    if args.init_only:
        print(f'[초기화] {args.robot}의 위치 추정을 시작했다'); rclpy.shutdown(); sys.exit(0)

t0 = time.time()
if not args.no_nav:
    if not nav.wait_for_server(timeout_sec=90.0):
        fail('navigate_to_pose 액션 서버 없음')
    sx, sy = args.x - args.standoff * math.cos(args.yaw), args.y - args.standoff * math.sin(args.yaw)
    goal = NavigateToPose.Goal()
    pose_msg(goal.pose, sx, sy, args.yaw)
    gh = None
    for attempt in range(8):                   # Nav2가 막 활성화될 때는 목표를 거절할 수 있다
        fut = nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh and gh.accepted:
            break
        spin(5.0)
    if not gh or not gh.accepted:
        fail('[주행] 목표 거절')
    rf = gh.get_result_async()
    rclpy.spin_until_future_complete(n, rf, timeout_sec=180.0)
    if not rf.done():
        gh.cancel_goal_async(); spin(2.0)
        fail('[주행] 시간 초과 — 목표 취소')
    spin(2.0)
    a, c, h = line_errors(*truth())
    print(f'[주행] 접근 시작점 ({sx:.2f}, {sy:.2f}) 도착, 상태 {rf.result().status} (4=성공), 소요 {time.time() - t0:.0f}s(벽시계). '
          f'실제 위치는 목표까지 {a:.3f} m, 옆 {c * 1000:+.0f} mm, 방향 {h:+.3f} rad', flush=True)
    if rf.result().status != GoalStatus.STATUS_SUCCEEDED:
        fail('[주행] Nav2가 접근 시작점에 도착하지 못했다')

if not dock.wait_for_server(timeout_sec=60.0):
    fail('dock_at_pose 액션 서버 없음')
goal = DockAtPose.Goal()
goal.task_id, goal.location_id = 'check_dock', f'{args.robot}_dock'
pose_msg(goal.target_pose, args.x, args.y, args.yaw)
goal.position_tolerance_m = args.tolerance
if args.edge:
    goal.reference_edge = [Point(x=args.edge[0], y=args.edge[1]), Point(x=args.edge[2], y=args.edge[3])]
print('[정차] 위치 기준: ' + ('라이다로 본 정차 기준선(작업대 앞면 또는 선반 뒷판)' if args.edge else '위치 추정(AMCL)만'), flush=True)
phases = []


def on_feedback(msg):
    if not phases or phases[-1] != msg.feedback.phase:
        phases.append(msg.feedback.phase)


t1 = time.time()
fut = dock.send_goal_async(goal, feedback_callback=on_feedback)
rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
gh = fut.result() if fut.done() else None
if not gh or not gh.accepted:
    fail('[정차] 서버가 Goal을 받지 않았다')
rf = gh.get_result_async()
rclpy.spin_until_future_complete(n, rf, timeout_sec=150.0)
if not rf.done():
    rclpy.spin_until_future_complete(n, gh.cancel_goal_async(), timeout_sec=5.0)
    fail('[정차] 150초 안에 끝나지 않아 취소를 요청했다')
r = rf.result().result
succeeded = rf.result().status == GoalStatus.STATUS_SUCCEEDED and r.status == DockAtPose.Result.STATUS_SUCCEEDED
print(f'[정차] {"성공" if succeeded else "실패"}, 소요 {time.time() - t1:.0f}s(벽시계), 물러나 다시 들어온 횟수 {r.correction_count}, '
      f'단계 {" → ".join(phases)}' + (f' — {r.message}' if r.message else ''))
print(f'[정차] 서버가 본 오차:접근선 방향 {r.along_error_m * 1000:+.0f} mm, 옆 {r.cross_error_m * 1000:+.0f} mm, 방향 {r.yaw_error_rad:+.3f} rad')
spin(2.0)
tx, ty, tyaw = truth()
a, c, h = line_errors(tx, ty, tyaw)
print(f'[결과] 실제 위치 ({tx:.3f}, {ty:.3f}, {tyaw:.3f}) — 실제 오차: 접근선 방향 {a * 1000:+.0f} mm, 옆 {c * 1000:+.0f} mm, 방향 {h:+.3f} rad')
if 'p' in est:
    p = est['p']
    print(f'[결과] 위치 추정 오차(AMCL 추정 - 실제): {math.hypot(p.position.x - tx, p.position.y - ty) * 1000:.0f} mm, '
          f'방향 {wrap(yaw_of(p.orientation) - tyaw):+.3f} rad (AMCL의 마지막 갱신 기준)')
ok = succeeded and abs(a) <= args.pass_error and abs(c) <= args.pass_error and abs(h) <= 0.05
print('종합:', '통과' if ok else '실패')
rclpy.shutdown()
sys.exit(0 if ok else 1)
