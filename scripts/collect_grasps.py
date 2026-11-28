#!/usr/bin/env python3
"""집기 자료 수집: 작업대에 상자를 조건을 바꿔 가며 놓고, 조작 로봇이 카메라로 찾아 집게 한 뒤 결과를 적는다.

사용: python3 scripts/collect_grasps.py [--minutes 30] [--count 0] [--out log/grasps.csv] [--append] [--seed 0]
  환경은 scripts/pick_setup.sh --no-feed 가 준비한다(scripts/demo_grasp_collect.sh가 이어서 부른다).
바꾸는 조건(상자마다 무작위)
  크기        한 변 8.5~12.5 cm (집게를 닫는 위치는 10 cm 상자에 맞춰져 있다)
  방향        0~90도 (셋 중 하나는 0도 근처)
  위치        예상 지점에서 로봇 쪽으로 2 cm ~ 먼 쪽으로 7 cm, 좌우 ±8 cm
  접근 높이   기본(0.12), 0.10, 0.15 m
적는 것
  특징        집기 전의 인식 결과(perception/box_info)로 만든 값. ts_grasp_ml.features.FEATURES
  결과        success: 조작 서버가 성공으로 끝냈고, 가제보에서 상자가 실제로 들려 있다
  참고        조작 서버의 상태·실패 단계·보유 판정, 놓은 조건의 실제 값(학습에는 쓰지 않는다)
집기가 끝나면 상자를 지우고 다음 상자를 놓는다. 실패했으면 팔을 접고 시작한다.
"""
import argparse
import csv
import math
import os
import random
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from inbound_feeder import COLORS, box_sdf      # noqa: E402  (상자 모델은 유입 장치의 것을 그대로 쓴다)
from gz.msgs10.boolean_pb2 import Boolean       # noqa: E402
from gz.msgs10.entity_factory_pb2 import EntityFactory      # noqa: E402
from gz.msgs10.entity_pb2 import Entity         # noqa: E402
from gz.transport13 import Node as GzNode       # noqa: E402
from ts_grasp_ml.features import OBSERVED, grasp_features, parse_info      # noqa: E402
from ts_interfaces.action import ManipulateObject      # noqa: E402
from ts_interfaces.msg import GraspEstimate     # noqa: E402

WORLD = 'tandem_warehouse'
PICK_WORLD = (-9.38, -1.60)          # 예상 집기 지점(월드). worlds/tandem_warehouse.layout.yaml의 pick_x, dock_y
TABLE_Z = 0.50
OBSERVE = (0.85, 0.0, 0.368)         # 서버에 보내는 예상 지점(차체 기준). scripts/check_pick.py와 같다
GOAL_TIMEOUT = 150.0
TRUTH = ['true_size', 'true_yaw_deg', 'true_dx', 'true_dy', 'true_mass']
OUTCOME = ['status', 'error_code', 'failed_phase', 'tool_holding', 'lifted', 'lift_m', 'duration_s',
           'estimate', 'estimate_source',
           # 집기 후보: 같은 조건의 묶음 번호, 요청한 후보, 서버가 실제로 쓴 후보, 집게를 돌린 각, 인식된 상자의 방향
           'pair', 'candidate_requested', 'candidate_used', 'grasp_yaw_deg', 'detected_yaw_deg',
           # 결과가 나온 순간의 들린 높이, 그때와 2초 뒤에 집게 감지 센서가 잰 거리(m)
           'lift_at_result_m', 'hand_range_result', 'hand_range_after', 'hand_range_trace',
           # 서버가 집게를 닫을 때 쓴 물체의 폭(0 = 고정 위치)과 보유 확인 동안 잰 미끄러지는 속도
           'grasp_width_m', 'slip_rate_mm_s']
COLUMNS = ['n', 'wall', 'box', 'has_features'] + OBSERVED + ['success'] + TRUTH + OUTCOME


def gz_pose(model):
    """모델의 (x, y, z). 없거나 읽지 못하면 None."""
    for _ in range(4):
        try:
            out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=10).stdout
        except subprocess.TimeoutExpired:
            continue
        rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
        if len(rows) >= 2:
            return [float(v) for v in rows[0]]
        time.sleep(0.4)
    return None


class Collector:
    def __init__(self, args):
        self.args = args
        self.rng = random.Random(args.seed)
        self.gz = GzNode()
        rclpy.init()
        self.node = rclpy.create_node('collect_grasps')
        self.client = ActionClient(self.node, ManipulateObject, '/robot_1/manipulate_object')
        self.info = None                 # 가장 최근의 인식 결과 문자열
        self.estimate = None             # 가장 최근의 성공 확률 추정(추정 노드를 함께 띄웠을 때만 온다)
        self.phase = ''
        self.frozen = None               # 집기 직전(DETECT가 끝난 순간)의 인식 결과와 추정
        self.node.create_subscription(String, '/robot_1/perception/box_info', self.on_info, 10)
        self.node.create_subscription(GraspEstimate, '/robot_1/perception/grasp_estimate',
                                      lambda m: setattr(self, 'estimate', m), 10)

        self.hand_range = float('nan')   # 집게 손바닥 감지 센서가 가장 최근에 잰 거리(m)
        self.node.create_subscription(String, '/robot_1/perception/in_hand_info', self.on_hand, 10)

    def on_info(self, msg):
        self.info = (msg.data, time.time())

    def on_hand(self, msg):
        try:
            self.hand_range = float(msg.data.split('range=')[1].split()[0])
        except (IndexError, ValueError):
            self.hand_range = float('nan')

    def spin_for(self, seconds):
        """구독을 받으면서 기다린다."""
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call(self, service, req, req_type):
        ok, rep = self.gz.request(f'/world/{WORLD}/{service}', req, req_type, Boolean, 3000)
        return ok and rep.data

    def spawn(self, name, size, mass, x, y, yaw):
        req = EntityFactory()
        req.sdf = box_sdf(name, size, mass, self.rng.choice(COLORS), False)
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, TABLE_Z + size / 2 + 0.003
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.call('create', req, EntityFactory)
        for _ in range(8):               # 응답과 별개로 실제로 생겼는지 본다(유입 장치와 같은 이유)
            if gz_pose(name):
                return True
            time.sleep(0.4)
        return False

    def remove(self, name):
        req = Entity()
        req.name, req.type = name, Entity.MODEL
        for _ in range(3):
            self.call('remove', req, Entity)
            time.sleep(0.5)
            if gz_pose(name) is None:
                return True
        return False

    def send(self, operation, approach=0.0, box='', candidate=''):
        """Goal 하나를 보내고 끝날 때까지 기다린다. (결과 또는 None, 걸린 벽시계 초).
        candidate를 주면 그 집기 후보(fixed | aligned)를 선호한다고 Goal에 싣는다. 쓸지는 서버가 정한다."""
        goal = ManipulateObject.Goal()
        if candidate:
            goal.has_candidate_preference, goal.preferred_candidate_id = True, candidate
        goal.task_id, goal.object_id, goal.operation = f'collect_{box}', box, operation
        goal.use_perception = operation == ManipulateObject.Goal.OPERATION_PICK
        goal.target_pose.header.frame_id = 'base_link'
        p = goal.target_pose.pose.position
        p.x, p.y, p.z = OBSERVE
        goal.target_pose.pose.orientation.w = 1.0
        goal.approach_height_m = float(approach)
        self.phase, self.frozen = '', None
        started = time.time()

        def on_feedback(msg):
            phase = msg.feedback.phase
            # DETECT 다음 단계로 넘어가는 순간의 인식 결과가 서버가 집는 데 쓴 것이다
            if self.phase == 'DETECT' and phase != 'DETECT' and self.frozen is None and self.info:
                self.frozen = (self.info[0], self.estimate)
            self.phase = phase

        sent = self.client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        handle = sent.result() if sent.done() else None
        if handle is None or not handle.accepted:
            return None, time.time() - started
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=GOAL_TIMEOUT)
        if not done.done():
            rclpy.spin_until_future_complete(self.node, handle.cancel_goal_async(), timeout_sec=5.0)
            return None, time.time() - started
        result = done.result().result
        result = result if done.result().status == GoalStatus.STATUS_SUCCEEDED or result.status else None
        return result, time.time() - started

    def condition(self):
        """상자 하나의 조건을 무작위로 정한다: (크기, 회전, 자리 dx·dy, 접근 높이)."""
        rng, a = self.rng, self.args
        size = rng.uniform(a.min_size, a.max_size)
        if a.min_yaw is None:
            yaw = math.radians(rng.uniform(-6.0, 6.0) if rng.random() < 0.33 else rng.uniform(0.0, 90.0))
        else:
            yaw = math.radians(rng.uniform(a.min_yaw, a.max_yaw))
        dx, dy = rng.uniform(-0.07, 0.02), rng.uniform(-0.08, 0.08)       # 월드 x가 작을수록 로봇에서 멀다
        return size, yaw, dx, dy, rng.choice([0.0, 0.0, 0.10, 0.15])

    def attempt(self, n, condition, candidate='', pair=''):
        size, yaw, dx, dy, approach = condition
        mass = 0.3 * (size / 0.10) ** 3
        box = f'grasp_{n:04d}'
        row = dict(n=n, wall=f'{time.time():.0f}', box=box, has_features=0, success=0, pair=pair, candidate_requested=candidate,
                   true_size=f'{size:.4f}', true_yaw_deg=f'{math.degrees(yaw):.1f}', true_dx=f'{dx:.3f}',
                   true_dy=f'{dy:.3f}', true_mass=f'{mass:.3f}')
        if not self.spawn(box, size, mass, PICK_WORLD[0] + dx, PICK_WORLD[1] + dy, yaw):
            print(f'[{n}] 상자를 만들지 못했다', flush=True)
            return None
        time.sleep(1.5)
        before = gz_pose(box)
        result, duration = self.send(ManipulateObject.Goal.OPERATION_PICK, approach, box, candidate)
        # 서버가 결과를 낸 순간과 2초 뒤를 따로 본다: 보유 확인을 통과한 뒤에 떨어뜨렸는지, 처음부터 들지 못했는지를 가른다
        at_result, range_result = gz_pose(box), self.hand_range
        # 들고 멈춘 뒤에도 물고 있는지 본다(미끄러져 떨어지는 경우를 가른다). 그동안 센서 거리를 0.5초마다 적는다
        trace = []
        for _ in range(max(1, round(self.args.hold_s / 0.5))):
            self.spin_for(0.5)
            trace.append(f'{self.hand_range:.3f}')
        row['hand_range_trace'] = ' '.join(trace)
        after = gz_pose(box)
        lift = (after[2] - before[2]) if before and after else float('nan')
        lifted = lift > 0.05
        if before and at_result:
            row['lift_at_result_m'] = f'{at_result[2] - before[2]:.3f}'
        row['hand_range_result'], row['hand_range_after'] = f'{range_result:.3f}', f'{self.hand_range:.3f}'
        row['duration_s'] = f'{duration:.1f}'
        row['lift_m'], row['lifted'] = f'{lift:.3f}', int(lifted)
        if result is not None:
            row.update(status=result.status, error_code=result.error_code, failed_phase=result.failed_phase,
                       tool_holding=result.tool_holding, candidate_used=result.grasp_candidate,
                       grasp_yaw_deg=f'{math.degrees(result.grasp_yaw_rad):.1f}',
                       grasp_width_m=f'{result.grasp_width_m:.4f}', slip_rate_mm_s=f'{result.slip_rate_m_s * 1000:.2f}')
            row['success'] = int(result.status == ManipulateObject.Result.STATUS_SUCCEEDED and lifted)
        if self.frozen:
            info, estimate = self.frozen
            parsed = parse_info(info)
            if 'yaw' in parsed:
                row['detected_yaw_deg'] = f'{parsed["yaw"]:.1f}'
            features = grasp_features(parsed, OBSERVE[:2], approach)
            if features:
                row['has_features'] = 1
                row.update({k: f'{v:.4f}' for k, v in zip(OBSERVED, features)})
            if estimate is not None and estimate.evaluated:
                row['estimate'], row['estimate_source'] = f'{estimate.probability:.3f}', estimate.source
        print(f'[{n}] 크기 {size * 100:.1f} cm, {math.degrees(yaw):.0f}도, 위치 ({dx * 100:+.0f}, {dy * 100:+.0f}) cm, '
              f'접근 {approach or 0.12:.2f}'
              + (f', 후보 {candidate}→{row.get("candidate_used", "?")}({row.get("grasp_yaw_deg", "?")}도)' if candidate else '')
              + f' → {"성공" if row["success"] else "실패"}'
              f'{" (" + row.get("failed_phase", "") + ")" if row.get("failed_phase") else ""}, 들림 {lift * 100:.0f} cm'
              f'(결과 시점 {row.get("lift_at_result_m", "?")} m, 센서 {row["hand_range_result"]}→{row["hand_range_after"]}), '
              f'{duration:.0f}초' + (f', 추정 {row["estimate"]}' if row.get('estimate') else '')
              + ('' if row['has_features'] else ', 인식 결과 없음'), flush=True)
        self.remove(box)
        if not row['success']:
            self.send(ManipulateObject.Goal.OPERATION_STOW)       # 실패 뒤에는 접은 자세에서 다시 시작한다
        return row

    def run(self):
        if not self.client.wait_for_server(timeout_sec=120.0):
            print('조작 액션 서버가 120초 안에 나타나지 않았다')
            return 1
        args = self.args
        os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
        start_n = start_pair = 0
        if args.append and os.path.exists(args.out):
            with open(args.out) as f:
                old = list(csv.DictReader(f))
            start_n = len(old)
            # 이어 붙일 때 쌍 번호가 앞의 것과 겹치지 않게 한다
            start_pair = max((int(r['pair']) for r in old if (r.get('pair') or '').isdigit()), default=0)
        new_file = not (args.append and os.path.exists(args.out))
        deadline = time.time() + args.minutes * 60
        done = ok = 0
        with open(args.out, 'w' if new_file else 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction='ignore')
            if new_file:
                writer.writeheader()
            pair = start_pair
            while time.time() < deadline and (args.count <= 0 or done < args.count):
                condition = self.condition()
                pair += 1
                # both: 같은 조건의 상자를 두 후보로 한 번씩 집는다(순서는 무작위). 조건의 차이 없이 후보만 견주려는 것이다
                order = [args.candidate] if args.candidate != 'both' else self.rng.sample(['fixed', 'aligned'], 2)
                for candidate in order:
                    row = self.attempt(start_n + done + 1, condition, candidate, pair if args.candidate == 'both' else '')
                    if row is None:
                        time.sleep(2.0)
                        continue
                    writer.writerow(row)
                    f.flush()
                    done += 1
                    ok += row['success']
        print(f'집기 {done}건 (성공 {ok}, 실패 {done - ok}) → {args.out}')
        return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--minutes', type=float, default=30.0)
    ap.add_argument('--count', type=int, default=0)
    ap.add_argument('--out', default='log/grasps.csv')
    ap.add_argument('--append', action='store_true')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--candidate', default='', choices=['', 'fixed', 'aligned', 'both'],
                    help='집기 후보 선호를 Goal에 싣는다. both면 같은 조건의 상자를 두 후보로 한 번씩 집는다. 비우면 싣지 않는다(서버 기본)')
    ap.add_argument('--hold-s', type=float, default=2.0, help='결과가 나온 뒤 이 시간만큼 든 채로 두고 나서 들려 있는지 본다')
    ap.add_argument('--min-size', type=float, default=0.085, help='상자 한 변의 최솟값(m)')
    ap.add_argument('--max-size', type=float, default=0.125)
    ap.add_argument('--min-yaw', type=float, default=None, help='상자 회전의 범위(도). 주지 않으면 기본 분포(0도 근처 33%, 나머지 0~90도)')
    ap.add_argument('--max-yaw', type=float, default=90.0)
    collector = Collector(ap.parse_args())
    try:
        return collector.run()
    finally:
        collector.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
