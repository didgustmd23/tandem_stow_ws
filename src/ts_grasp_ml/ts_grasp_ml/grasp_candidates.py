"""집기 후보 게시 노드(설계 7.13절의 "후보 공개"): 인식한 상자의 집기 후보 묶음을 낸다. 읽기 전용이며 집기 실행이 아니다.

입력: perception/box_info (std_msgs/String, ts_perception/box_detector의 진단 문자열)
출력: perception/grasp_candidates (ts_interfaces/CandidateSet)

작업 관리가 이 묶음을 그 로봇의 Agent용 snapshot에 넣고, 조작 로봇 Agent가 그 안의 후보 ID로 선호 의견을 낸다.
조작 서버는 이 묶음을 읽지 않는다. Goal에 실려 온 후보 ID(fixed | aligned)만 받아, 자기 인식 결과로 다시 확인하고 집는다.

매개변수
  model         성공 확률 모델 파일. 없으면 확률을 -1로 낸다(규칙 점수로만 순위가 정해진다)
  expected_x/y  집으려는 예상 지점(차체 기준)
  approach_height  접근 높이(m). 0이면 조작 서버의 기본값
  frame_id      후보 자세의 기준 프레임(기본: <로봇>/base_link)
  observe_plane, observe_plane_tolerance  관찰 자세에서 카메라와 받침면의 거리(m)와 허용 폭. 이 거리에서 본 결과에만 후보를 낸다
"""
import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ts_grasp_ml.candidates import (GONE_S, OBSERVE_PLANE_M, OBSERVE_PLANE_TOLERANCE_M, PICK_RADIUS_M, SceneTracker,
                                    at_observation_pose, build_set, near_pick_spot)
from ts_grasp_ml.features import parse_info
from ts_grasp_ml.model import GraspModel
from ts_interfaces.msg import CandidateSet, GraspCandidate

MIN_PERIOD = 0.4             # 인식 결과가 더 자주 와도 이 간격으로만 낸다(초)


class GraspCandidates(Node):
    def __init__(self):
        super().__init__('grasp_candidates')
        p = self.declare_parameter
        self.robot_id = p('robot_id', self.get_namespace().strip('/')).value
        self.expected = (p('expected_x', 0.85).value, p('expected_y', 0.0).value)
        self.approach = p('approach_height', 0.0).value
        self.frame = p('frame_id', '').value or f'{self.robot_id}/base_link'
        self.plane = (p('observe_plane', OBSERVE_PLANE_M).value, p('observe_plane_tolerance', OBSERVE_PLANE_TOLERANCE_M).value)
        self.pick_radius = p('pick_radius', PICK_RADIUS_M).value
        path = p('model', '').value
        self.model = None
        try:
            self.model = GraspModel.load(path) if path else None
        except Exception as e:           # 파일이 없거나 옛 모델이다. 확률 없이 계속 돈다
            self.get_logger().warn(f'모델을 읽지 못했다({path}): {e}')
        self.tracker, self.last_sent, self.last_seen, self.valid = SceneTracker(), 0.0, None, False
        self.pub = self.create_publisher(CandidateSet, 'perception/grasp_candidates', 10)
        self.create_subscription(String, 'perception/box_info', self.on_info, 10)
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info(f'집기 후보 게시 시작: 모델 {"있음" if self.model else "없음"}')

    def on_info(self, msg):
        now = time.monotonic()
        info = parse_info(msg.data)
        if not at_observation_pose(info, *self.plane):
            return                                    # 관찰 자세가 아닌 곳에서 본 결과다(모델의 학습 조건 밖)
        if not near_pick_spot(info, self.expected, self.pick_radius):
            return                                    # 집을 곳이 아닌 곳(예: 적재함 안)의 상자다
        before, gap = self.tracker.revision, (now - self.tracker.seen) if self.tracker.seen is not None else -1.0
        revision = self.tracker.update(info, now)
        if revision is None:
            return
        if revision != before:
            self.get_logger().info(f'장면 revision {before} → {revision} (직전 인식 뒤 {gap:.2f}초)')
        self.last_seen = now
        if now - self.last_sent < MIN_PERIOD and self.valid:
            return
        candidates, ranking = build_set(info, self.expected, self.approach, self.model)
        if not candidates:
            return
        out = CandidateSet(stamp=self.get_clock().now().to_msg(), robot_id=self.robot_id, valid=True,
                           candidate_set_id=f'cs-{self.robot_id}-{revision}', scene_revision=revision,
                           default_ranking=ranking)
        cx, cy, cz = info['center']
        for c in candidates:
            g = GraspCandidate(candidate_id=c['candidate_id'], grasp_yaw_deg=c['grasp_yaw_deg'], rule_score=c['rule_score'],
                               success_probability=c['success_probability'], executable=c['executable'])
            g.tool_target.header.stamp, g.tool_target.header.frame_id = out.stamp, self.frame
            g.tool_target.pose.position.x, g.tool_target.pose.position.y, g.tool_target.pose.position.z = cx, cy, cz
            # 방향: 집게를 기본 방향에서 돌리는 각(차체의 z축 둘레). 실행할 수 없는 후보(방향을 모름)는 돌리지 않은 것으로 둔다
            turn = math.radians(c['grasp_yaw_deg']) if c['executable'] else 0.0
            g.tool_target.pose.orientation.z, g.tool_target.pose.orientation.w = math.sin(turn / 2.0), math.cos(turn / 2.0)
            out.candidates.append(g)
        self.pub.publish(out)
        self.last_sent, self.valid = now, True
        # "인식이 끊겼다"는 판단은 이 처리가 끝난 때부터 잰다. 모델의 첫 예측은 몇 초 걸리는데, 그동안 밀린 인식 결과를
        # "끊겼다가 다시 온 것"으로 보고 장면 revision을 올린 적이 있다(같은 상자에 제안이 두 번 나갔다)
        self.tracker.seen = self.last_seen = time.monotonic()

    def on_timer(self):
        """인식이 끊기면 "유효하지 않음"을 한 번 낸다(낡은 후보가 쓰이지 않게)."""
        if self.valid and self.last_seen is not None and time.monotonic() - self.last_seen > GONE_S:
            self.pub.publish(CandidateSet(stamp=self.get_clock().now().to_msg(), robot_id=self.robot_id, valid=False,
                                          candidate_set_id=f'cs-{self.robot_id}-{self.tracker.revision}',
                                          scene_revision=self.tracker.revision))
            self.valid = False


def main():
    rclpy.init()
    node = GraspCandidates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
