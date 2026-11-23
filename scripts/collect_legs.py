#!/usr/bin/env python3
"""주행 구간 자료를 모은다: 두 로봇을 무작위 목표로 계속 보내며 구간마다 특징과 걸린 시간을 적는다.

이동시간 예측(ts_eta_ml)의 학습 자료다. 같은 주행 동안 위치 이상 탐지 노드(ts_localization_ml)를 함께 띄워 두면
정상 주행의 위치 특징도 같이 모인다(scripts/demo_collect.sh가 그렇게 한다).

사용: python3 scripts/collect_legs.py [--minutes 40] [--out log/legs.csv] [--append] [--model models/eta_a200.pkl]
  시뮬레이션과 두 로봇의 위치 추정·Nav2가 떠 있어야 한다(scripts/pick_setup.sh --drive).
  --model 을 주면 구간마다 출발 전에 예측을 함께 적는다(학습에 쓰지 않은 새 구간으로 모델을 평가할 때).

구간 하나
  1. 로봇의 지금 자세(위치 추정)에서, 자기 구역 안의 빈 곳 하나를 무작위로 목표로 고른다.
  2. Nav2 계획기에 경로를 묻는다(ComputePathToPose). 그 경로로 특징을 낸다(경로 길이, 회전량 등).
  3. 그 목표로 주행시키고(NavigateToPose), 시뮬레이션 시각으로 걸린 시간을 잰다.
두 로봇이 서로 막지 않게 구역을 나눈다: robot_1은 북쪽(통로 C-01·C-02), robot_2는 남쪽(통로 C-03).
목표는 지도에서 장애물과 0.9 m 넘게 떨어진 빈 칸에서만 고른다. 가제보의 실제 위치는 쓰지 않는다.
"""
import argparse
import csv
import math
import os
import random
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from ts_eta_ml.features import FEATURES, leg_features
from ts_localization_ml.features import MapField

WS = os.environ.get('TS_WS', os.getcwd())
# 로봇 -> (x 범위, y 범위, 조작 로봇인가). 두 구역 사이에 1.6 m를 띄운다
REGIONS = {'robot_1': ((-8.0, 7.8), (-1.0, 5.6), True), 'robot_2': ((-8.0, 7.8), (-6.2, -2.6), False)}
CLEARANCE = 0.9


class Collector(Node):
    def __init__(self, args):
        super().__init__('leg_collector', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args = args
        self.group = ReentrantCallbackGroup()
        self.field = MapField(os.path.join(WS, 'maps', 'tandem_warehouse_slam.yaml'))
        cx, cy = self.field.clearance_cells(CLEARANCE)
        self.cells, self.poses, self.nav, self.planner = {}, {}, {}, {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot, ((x0, x1), (y0, y1), _) in REGIONS.items():
            keep = (cx > x0) & (cx < x1) & (cy > y0) & (cy < y1)
            self.cells[robot] = list(zip(cx[keep].tolist(), cy[keep].tolist()))
            self.nav[robot] = ActionClient(self, NavigateToPose, f'/{robot}/navigate_to_pose', callback_group=self.group)
            self.planner[robot] = ActionClient(self, ComputePathToPose, f'/{robot}/compute_path_to_pose', callback_group=self.group)
            self.create_subscription(PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                                     lambda m, r=robot: self.on_pose(r, m), qos, callback_group=self.group)
        self.model = None
        if args.model:
            from ts_eta_ml.model import EtaModel
            self.model = EtaModel.load(args.model)
        new = not (args.append and os.path.exists(args.out))
        self.file = open(args.out, 'a' if args.append else 'w', newline='', buffering=1)
        self.writer = csv.writer(self.file)
        if new:
            self.writer.writerow(['wall_time', 'robot', 'start_x', 'start_y', 'start_yaw', 'goal_x', 'goal_y', 'goal_yaw']
                                 + FEATURES + ['duration_s', 'success', 'predicted_s', 'predicted_by'])
        self.lock = threading.Lock()
        self.count = {r: [0, 0] for r in REGIONS}     # 로봇 -> [성공, 실패]
        self.get_logger().info('구간 수집 시작: ' + ', '.join(f'{r} 목표 후보 {len(c)}칸' for r, c in self.cells.items()))

    def on_pose(self, robot, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.poses[robot] = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def call(self, client, goal, timeout):
        """액션 Goal을 보내고 끝날 때까지 기다린다. 결과 응답 또는 None."""
        if not client.wait_for_server(timeout_sec=20.0):
            return None
        accepted, done, box = threading.Event(), threading.Event(), {}
        client.send_goal_async(goal).add_done_callback(lambda f: (box.__setitem__('handle', f.result()), accepted.set()))
        if not accepted.wait(15.0) or box['handle'] is None or not box['handle'].accepted:
            return None
        box['handle'].get_result_async().add_done_callback(lambda f: (box.__setitem__('result', f.result()), done.set()))
        if not done.wait(timeout):
            box['handle'].cancel_goal_async()
            done.wait(10.0)
            return None
        return box['result']

    @staticmethod
    def pose_goal(goal, target):
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = float(target[0]), float(target[1])
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(target[2] / 2), math.cos(target[2] / 2)

    def sim_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def run_robot(self, robot, until):
        rng = random.Random(hash((robot, self.args.seed)))
        manipulator = REGIONS[robot][2]
        while rclpy.ok() and self.sim_now() <= 0.0:   # 시뮬레이션 시계를 받기 전에는 시간을 잴 수 없다
            time.sleep(0.2)
        while rclpy.ok() and time.time() < until:
            start = self.poses.get(robot)
            if start is None:
                time.sleep(1.0)
                continue
            # 목표: 지금 자리에서 1.5 m 넘게 떨어진 빈 칸. 세 번에 한 번은 통로 건너편에서 고른다(긴 구간을 섞는다)
            for _ in range(200):
                gx, gy = rng.choice(self.cells[robot])
                far_side = (gx > 1.9 and start[0] < -1.9) or (gx < -1.9 and start[0] > 1.9)
                if math.hypot(gx - start[0], gy - start[1]) > 1.5 and (far_side or rng.random() < 0.67):
                    break
            target = (gx, gy, rng.choice([0.0, math.pi / 2, math.pi, -math.pi / 2]) + rng.uniform(-0.3, 0.3))
            plan = ComputePathToPose.Goal(use_start=False)
            self.pose_goal(plan.goal, target)
            response = self.call(self.planner[robot], plan, 10.0)
            path = None
            if response is not None and response.status == GoalStatus.STATUS_SUCCEEDED and len(response.result.path.poses) >= 2:
                path = [(p.pose.position.x, p.pose.position.y) for p in response.result.path.poses]
            if path is None:
                continue                              # 갈 수 없는 목표다: 다른 곳을 고른다
            start = self.poses.get(robot, start)
            x = leg_features(start, target, path, manipulator)
            predicted, source = self.model.predict(x) if self.model else (float('nan'), '')
            goal = NavigateToPose.Goal()
            self.pose_goal(goal.pose, target)
            t0 = self.sim_now()
            response = self.call(self.nav[robot], goal, 240.0)
            duration = self.sim_now() - t0
            ok = response is not None and response.status == GoalStatus.STATUS_SUCCEEDED
            with self.lock:
                self.count[robot][0 if ok else 1] += 1
                self.writer.writerow([round(time.time(), 2), robot] + [round(v, 3) for v in start + target]
                                     + [round(v, 4) for v in x] + [round(duration, 2), int(ok), round(predicted, 2), source])
                total = sum(c[0] for c in self.count.values())
            if not ok:
                self.get_logger().warn(f'{robot}: ({target[0]:.1f}, {target[1]:.1f})로의 주행 실패 ({duration:.0f}초)')
                time.sleep(2.0)
            elif total % 10 == 0:
                self.get_logger().info(f'구간 {total}개 (' + ', '.join(f'{r} 성공 {c[0]} 실패 {c[1]}' for r, c in self.count.items()) + ')')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--minutes', type=float, default=40.0)
    ap.add_argument('--out', default=os.path.join(WS, 'log', 'legs.csv'))
    ap.add_argument('--append', action='store_true')
    ap.add_argument('--model', default='')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--robots', nargs='+', default=list(REGIONS))
    args = ap.parse_args()
    rclpy.init()
    node = Collector(args)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    until = time.time() + args.minutes * 60.0
    threads = [threading.Thread(target=node.run_robot, args=(r, until), daemon=True) for r in args.robots]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    done = {r: c for r, c in node.count.items()}
    print(f'[수집] 끝: ' + ', '.join(f'{r} 성공 {c[0]} 실패 {c[1]}' for r, c in done.items()) + f' → {args.out}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
