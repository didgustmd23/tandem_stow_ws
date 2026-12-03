#!/usr/bin/env python3
"""Nav2 자율 주행 점검: 초기 위치를 주고 목표까지 주행시킨 뒤, 가제보의 실제 위치와 비교한다.

사용: python3 scripts/check_nav.py <robot_id> <x> <y> <yaw> [--init x y yaw] [--timeout 초]
  --init 을 주면 그 자세로 AMCL을 초기화한다(생략하면 이미 초기화된 것으로 본다).
가제보 실제 위치는 평가에만 쓴다(위치 추정 입력으로 쓰지 않는다).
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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose

ap = argparse.ArgumentParser()
ap.add_argument('robot'); ap.add_argument('x', type=float); ap.add_argument('y', type=float); ap.add_argument('yaw', type=float)
ap.add_argument('--init', type=float, nargs=3)
ap.add_argument('--init-truth', action='store_true',
                help='시뮬레이터의 실제 자세로 AMCL을 초기화한다(앞 시험이 끝난 자리에서 이어서 시험할 때)')
ap.add_argument('--timeout', type=float, default=180.0)
ap.add_argument('--truth-topic', default='',
                help='실제 자세를 가제보 대신 이 PoseStamped 토픽에서 읽는다(Isaac: sim/ground_truth_pose)')
args = ap.parse_args()


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


TRUTH = {}


def truth(robot):
    """시뮬레이터의 실제 자세 (x, y, yaw). --truth-topic이 있으면 그 토픽, 없으면 가제보."""
    if args.truth_topic:
        end = time.time() + 5
        while 'p' not in TRUTH and time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
        p = TRUTH['p']
        return p.position.x, p.position.y, yaw_of(p.orientation)
    out =subprocess.run(['gz', 'model', '-m', f'{robot}/robot', '-p'], capture_output=True, text=True, timeout=10).stdout
    rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
    return float(rows[0][0]), float(rows[0][1]), float(rows[1][2])


rclpy.init()
# Clearpath 로봇은 TF를 /<로봇>/tf로 낸다. 이 노드의 TF 수신만 그쪽으로 돌린다
n = Node('check_nav', namespace=args.robot,
         cli_args=['--ros-args', '-r', f'/tf:=/{args.robot}/tf', '-r', f'/tf_static:=/{args.robot}/tf_static'])
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
from tf2_ros import Buffer, TransformListener  # noqa: E402

tf_buf = Buffer()
TransformListener(tf_buf, n, spin_thread=False)


def tf_pose():
    """Nav2가 실제로 쓰는 위치: TF map → base_link(AMCL 보정 + EKF 오도메트리). amcl_pose는 AMCL이 갱신할 때만
    (0.25 m·0.2 rad 움직일 때마다) 나와 그 사이 움직임이 빠진다."""
    try:
        t = tf_buf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)
    except Exception:  # noqa: BLE001
        return None
est = {}
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: est.update(p=m.pose.pose, c=m.pose.covariance), qos)
init_pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
if args.truth_topic:
    n.create_subscription(PoseStamped, args.truth_topic, lambda m: TRUTH.update(p=m.pose), 10)
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def report(tag):
    tx, ty, tyaw = truth(args.robot)
    if 'p' not in est:
        print(f'[{tag}] 실제 ({tx:.2f}, {ty:.2f}, {tyaw:.2f}), 추정 없음')
        return None
    p = est['p']
    ex, ey, eyaw = tf_pose() or (p.position.x, p.position.y, yaw_of(p.orientation))
    err = math.hypot(ex - tx, ey - ty)
    dyaw = abs(math.atan2(math.sin(eyaw - tyaw), math.cos(eyaw - tyaw)))
    aerr = math.hypot(p.position.x - tx, p.position.y - ty)
    print(f'[{tag}] 실제 ({tx:.2f}, {ty:.2f}, {tyaw:.2f}), 추정 ({ex:.2f}, {ey:.2f}, {eyaw:.2f}), '
          f'위치 오차 {err:.3f} m, 방향 오차 {dyaw:.3f} rad (amcl_pose 기준 {aerr:.3f} m)')
    return err


if args.init_truth:
    args.init = list(truth(args.robot))
    print(f'[초기화] 실제 자세 ({args.init[0]:.2f}, {args.init[1]:.2f}, {args.init[2]:.2f})로 넣음')
if args.init:
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x, m.pose.pose.position.y = args.init[0], args.init[1]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = quat(args.init[2])
    m.pose.covariance[0] = m.pose.covariance[7] = 0.25 ** 2
    m.pose.covariance[35] = 0.2 ** 2
    for _ in range(40):                    # AMCL이 활성화될 때까지 반복해서 보낸다
        m.header.stamp = n.get_clock().now().to_msg()
        init_pub.publish(m)
        spin(0.5)
        if 'p' in est:
            break
    spin(2.0)
    if report('초기화') is None:
        print('AMCL 추정이 나오지 않음'); rclpy.shutdown(); sys.exit(1)

if not nav.wait_for_server(timeout_sec=60.0):
    print('navigate_to_pose 액션 서버 없음'); rclpy.shutdown(); sys.exit(1)
goal = NavigateToPose.Goal()
goal.pose.header.frame_id = 'map'
goal.pose.pose.position.x, goal.pose.pose.position.y = args.x, args.y
goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = quat(args.yaw)
t0 = time.time()
gh = None
for attempt in range(6):                   # Nav2가 막 활성화될 때는 목표를 거절할 수 있다
    # 목표 시각은 0으로 둔다(= 가장 최근 변환 사용). 현재 시각을 넣으면 map→odom 변환이
    # 그보다 늦을 때 제어기가 목표를 중단한다.
    fut = nav.send_goal_async(goal)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh and gh.accepted:
        break
    spin(5.0)
if not gh or not gh.accepted:
    print('목표 거절'); rclpy.shutdown(); sys.exit(1)
print(f'[목표] ({args.x:.2f}, {args.y:.2f}, {args.yaw:.2f}) 수락')
rf = gh.get_result_async()
last = 0
while not rf.done() and time.time() - t0 < args.timeout:
    spin(1.0)
    if time.time() - last > 10:
        last = time.time(); report(f'{time.time() - t0:4.0f}s')
if not rf.done():
    print('시간 초과 — 목표 취소'); gh.cancel_goal_async(); spin(2.0); rclpy.shutdown(); sys.exit(1)
status = rf.result().status              # 4 = SUCCEEDED
spin(2.0)
report('도착')
tx, ty, tyaw = truth(args.robot)
gerr = math.hypot(tx - args.x, ty - args.y)
print(f'결과 상태 {status} (4=성공), 소요 {time.time() - t0:.0f}s(벽시계), 목표 대비 실제 위치 오차 {gerr:.3f} m')
ok = status == 4 and gerr < 0.5
print('종합:', '통과' if ok else '실패')
rclpy.shutdown()
sys.exit(0 if ok else 1)
