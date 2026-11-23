"""집기 성공 확률 추정 노드: 상자 인식 결과가 올 때마다 "지금 집으면 성공할 확률"을 낸다.

입력: perception/box_info (std_msgs/String, ts_perception/box_detector의 진단 문자열)
출력: perception/grasp_estimate (ts_interfaces/GraspEstimate)

참고값만 낸다. 조작 서버는 이 값을 읽지 않는다(설계의 "후보 비교"는 조작 서버가 집는 방법을 하나만 갖고 있어
아직 비교할 후보가 없다). 모델 파일이 없거나 읽지 못하면 model_available = false로 계속 낸다.

매개변수
  model         모델 파일(ros2 run ts_grasp_ml train 이 만든다)
  expected_x/y  집으려는 예상 지점(차체 기준). 기본값은 입고 도크에 정차했을 때의 집기 지점이다
  approach_height  접근 높이(m). 0이면 조작 서버의 기본값
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from ts_grasp_ml.features import FEATURES, grasp_features, parse_info
from ts_grasp_ml.model import GraspModel
from ts_interfaces.msg import GraspEstimate


class GraspEstimator(Node):
    def __init__(self):
        super().__init__('grasp_estimator')
        p = self.declare_parameter
        self.robot_id = p('robot_id', self.get_namespace().strip('/')).value
        self.expected = (p('expected_x', 0.85).value, p('expected_y', 0.0).value)
        self.approach = p('approach_height', 0.0).value
        path = p('model', '').value
        self.model = None
        try:
            self.model = GraspModel.load(path) if path else None
        except Exception as e:           # 파일이 없거나 옛 모델이다. 추정 없이 계속 돈다
            self.get_logger().warn(f'모델을 읽지 못했다({path}): {e}')
        self.pub = self.create_publisher(GraspEstimate, 'perception/grasp_estimate', 10)
        self.create_subscription(String, 'perception/box_info', self.on_info, 10)
        self.get_logger().info(f'집기 성공 확률 추정 시작: 모델 {"있음" if self.model else "없음"}')

    def on_info(self, msg):
        out = GraspEstimate()
        out.stamp = self.get_clock().now().to_msg()
        out.robot_id = self.robot_id
        out.model_available = self.model is not None
        row = grasp_features(parse_info(msg.data), self.expected, self.approach)
        if row is not None:
            values = dict(zip(FEATURES, row))
            out.reach, out.angle, out.deviation = values['reach'], values['angle'], values['deviation']
            out.rect_short, out.rect_long = values['rect_short'], values['rect_long']
            if self.model is not None:
                probability, out.source = self.model.predict(row)
                out.probability = float(min(max(probability, 0.0), 1.0))
                out.evaluated = True
        self.pub.publish(out)


def main():
    rclpy.init()
    node = GraspEstimator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
