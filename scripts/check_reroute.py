#!/usr/bin/env python3
"""통로 우회 점검: 가운데 통로가 막히면 Nav2가 다른 통로로 돌아가는지 확인한다.

사용: python3 scripts/check_reroute.py <robot_id>     (로봇은 서쪽 (-3.5, 0)에 동쪽을 보고 서 있어야 한다)
순서:
  1) 서쪽 (-3.5, 0) → 동쪽 (3.5, 0): 막힌 곳이 없을 때 어느 통로로 가는지 기록한다(가운데 C-01이 가장 짧다).
  2) C-01 한가운데에 통로를 가로막는 장애물(1.0 x 2.4 x 1.0 m 상자)을 만든다. 지도에는 없는 물체다.
  3) 동쪽 (3.5, 0) → 서쪽 (-3.5, 0): 라이다로 장애물을 보고 C-02나 C-03으로 돌아가야 한다.
어느 통로를 지났는지는 가제보의 실제 위치로 판정한다(|x| < 1.0 구간에서의 y). 실제 위치는 평가에만 쓴다.
이 시험은 Nav2의 기본 재계획만 본다. 설계의 통로 예약·막힘 상태 관리는 아직 없다.
"""
import math
import os
import subprocess
import sys
import time

import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.transport13 import Node as GzNode

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
robot = sys.argv[1]
layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
CORRIDORS = {cid: c['y'] for cid, c in layout['corridors'].items()}
WEST, EAST = (-3.5, 0.0), (3.5, 0.0)


def truth():
    for _ in range(5):                         # 가제보가 바쁘면 응답이 비어 올 때가 있어 다시 묻는다
        out = subprocess.run(['gz', 'model', '-m', f'{robot}/robot', '-p'], capture_output=True, text=True, timeout=10).stdout
        rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
        if len(rows) >= 2:
            return float(rows[0][0]), float(rows[0][1]), float(rows[1][2])
        time.sleep(0.3)
    sys.exit('가제보에서 로봇의 실제 위치를 읽지 못했다')


rclpy.init()
n = Node('check_reroute', namespace=robot)
n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
est = {}
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', lambda m: est.update(p=m.pose.pose), qos)
init_pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')


def spin(sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def fail(text):
    print(text); print('종합: 실패'); rclpy.shutdown(); sys.exit(1)


def drive(tag, x, y, yaw, timeout=240.0):
    """목표까지 주행하고 (도착 여부, 지난 통로 이름 또는 None, 소요 초)를 돌려준다. 중단되면 두 번까지 다시 보낸다."""
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'          # 시각은 0으로 둔다(= 가장 최근 변환 사용)
    goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    t0, crossing, last_x, closest = time.time(), [], None, None
    for attempt in range(3):
        gh = None
        for _ in range(8):                     # Nav2가 막 활성화될 때는 목표를 거절할 수 있다
            fut = nav.send_goal_async(goal)
            rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
            gh = fut.result()
            if gh and gh.accepted:
                break
            spin(5.0)
        if not gh or not gh.accepted:
            fail(f'[{tag}] 목표 거절')
        rf = gh.get_result_async()
        while not rf.done() and time.time() - t0 < timeout:
            spin(0.2)
            tx, ty, _ = truth()
            # 가운데 랙 줄의 중앙선(x = 0)을 넘는 순간의 y로 지난 통로를 판정한다. 막힌 통로에 들어갔다가
            # 되돌아 나온 것은 넘은 것이 아니다.
            if last_x is not None and last_x * tx < 0:
                crossing.append(ty)
            last_x = tx
            # 통로 C-01 안에서 중앙에 가장 가까이 간 거리(막힌 통로로 얼마나 들어갔는지)
            if abs(ty - CORRIDORS['C-01']) < 1.3 and (closest is None or abs(tx) < closest):
                closest = abs(tx)
        if not rf.done():
            gh.cancel_goal_async(); spin(2.0)
            fail(f'[{tag}] {timeout:.0f}초 안에 도착하지 못했다')
        if rf.result().status == GoalStatus.STATUS_SUCCEEDED:
            break
        print(f'[{tag}] Nav2가 주행을 중단했다(상태 {rf.result().status}) — 같은 목표를 다시 보낸다 ({attempt + 1}/3)', flush=True)
        spin(2.0)
    tx, ty, _ = truth()
    arrived = math.hypot(tx - x, ty - y) < 0.5
    used = None
    if crossing:
        used = min(CORRIDORS, key=lambda c: abs(CORRIDORS[c] - crossing[-1]))
    print(f'[{tag}] 목표 ({x:.1f}, {y:.1f}) {"도착" if arrived else "미도착"}: 실제 ({tx:.2f}, {ty:.2f}), '
          f'지난 통로 {used or "없음"}, 소요 {time.time() - t0:.0f}s(벽시계)'
          + (f', C-01 중앙선까지 가장 가까이 간 거리 {closest:.2f} m' if closest is not None and used != 'C-01' else ''),
          flush=True)
    return arrived, used


# AMCL 초기화: 서쪽 출발점
m = PoseWithCovarianceStamped()
m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = WEST
m.pose.pose.orientation.w = 1.0
m.pose.covariance[0] = m.pose.covariance[7] = 0.25 ** 2
m.pose.covariance[35] = 0.2 ** 2
for _ in range(60):
    m.header.stamp = n.get_clock().now().to_msg()
    init_pub.publish(m)
    spin(0.5)
    if 'p' in est:
        break
if 'p' not in est:
    fail('AMCL 추정이 나오지 않음')
if not nav.wait_for_server(timeout_sec=90.0):
    fail('navigate_to_pose 액션 서버 없음')
spin(3.0)

ok1, free_corridor = drive('막힘 없음', *EAST, 0.0)

# C-01을 가로막는 장애물. 통로 폭 2.6 m 가운데 2.4 m를 막는다(남는 틈 0.1 m로는 로봇이 못 지나간다).
req = EntityFactory()
req.sdf = ('<sdf version="1.9"><model name="corridor_block"><static>true</static><link name="link">'
           '<visual name="v"><geometry><box><size>1.0 2.4 1.0</size></box></geometry>'
           '<material><ambient>0.85 0.2 0.15 1</ambient><diffuse>0.85 0.2 0.15 1</diffuse></material></visual>'
           '<collision name="c"><geometry><box><size>1.0 2.4 1.0</size></box></geometry></collision>'
           '</link></model></sdf>')
req.pose.position.x, req.pose.position.y, req.pose.position.z = 0.0, CORRIDORS['C-01'], 0.5
ok, rep = GzNode().request(f'/world/{layout["world"]}/create', req, EntityFactory, Boolean, 5000)
if not (ok and rep.data):
    fail('장애물을 만들지 못했다(가제보 응답 없음)')
print('[장애물] 통로 C-01 한가운데를 막았다 (1.0 x 2.4 m)', flush=True)
spin(3.0)

ok2, blocked_corridor = drive('C-01 막힘', *WEST, math.pi)
ok = ok1 and ok2 and free_corridor == 'C-01' and blocked_corridor in ('C-02', 'C-03')
print(f'[결과] 막힘 없을 때 {free_corridor}, C-01이 막혔을 때 {blocked_corridor}')
print('종합:', '통과' if ok else '실패')
rclpy.shutdown()
sys.exit(0 if ok else 1)
