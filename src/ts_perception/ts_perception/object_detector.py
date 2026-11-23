"""물체 인식 노드(설계 4.2절 B): 카메라의 컬러 영상에서 상자·로봇·사람을 찾아 낸다(YOLO11n, ONNX).

  구독  <camera>/color/image        컬러 영상(rgb8 또는 bgr8)
        <camera>/depth/image        깊이 영상(32FC1, 선택): 있으면 물체까지의 3D 점을 함께 낸다
        <camera>/color/camera_info  카메라 내부 값(3D 점 계산에 쓴다)
  발행  perception/detections       vision_msgs/Detection2DArray
          bbox                     영상에서의 상자(화소)
          results[0].hypothesis    클래스 이름(box | robot | person)과 점수
          results[0].pose          물체까지의 3D 점(카메라 광학 좌표, m). 깊이가 없으면 0이고 covariance[0] = -1
        perception/detections_info  사람이 읽는 한 줄 요약(std_msgs/String)

참고용 인식이다. 안전 판단(사람 접근 시 정지 등)에 쓰지 않는다: 시뮬레이션 영상으로만 학습·평가했고
실제 영상에서는 검증하지 않았다(docs/ml.md).

매개변수
  model     ONNX 파일 경로. 비었거나 없으면 노드는 뜨되 아무것도 내지 않는다
  camera    카메라 토픽의 앞부분(기본 sensors/camera_0)
  conf      이 점수 이상만 낸다(기본 0.35)
  iou       겹친 상자를 지우는 기준(기본 0.5)
  max_rate  초당 처리 횟수의 상한(기본 5). 영상이 더 자주 와도 건너뛴다
"""
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from ts_perception.yolo_decode import CLASSES, Detector, box_point


def to_rgb(msg):
    """sensor_msgs/Image → H×W×3 RGB 배열. 지원하지 않는 형식이면 None."""
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
    return image if msg.encoding == 'rgb8' else image[:, :, ::-1]


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        p = self.declare_parameter
        model = p('model', '').value
        self.camera = p('camera', 'sensors/camera_0').value
        self.period = 1.0 / max(float(p('max_rate', 5.0).value), 0.1)
        self.detector = None
        if model and os.path.isfile(model):
            self.detector = Detector(model, conf=float(p('conf', 0.35).value), iou=float(p('iou', 0.5).value))
            self.get_logger().info(f'물체 인식 시작: {model}, 입력 {self.detector.size[1]}×{self.detector.size[0]}')
        else:
            p('conf', 0.35), p('iou', 0.5)
            self.get_logger().warn(f'모델 파일이 없다({model!r}). 인식 결과를 내지 않는다')
        self.info, self.depth, self.last, self.count, self.warned = None, None, 0.0, 0, False
        self.pub = self.create_publisher(Detection2DArray, 'perception/detections', 10)
        self.pub_info = self.create_publisher(String, 'perception/detections_info', 10)
        self.create_subscription(CameraInfo, self.camera + '/color/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Image, self.camera + '/depth/image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, self.camera + '/color/image', self.on_image, qos_profile_sensor_data)

    def on_depth(self, msg):
        if msg.encoding == '32FC1':
            self.depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)

    def on_image(self, msg):
        now = time.monotonic()
        if self.detector is None or now - self.last < self.period:
            return
        image = to_rgb(msg)
        if image is None:
            if not self.warned:
                self.get_logger().warn(f'지원하지 않는 영상 형식 {msg.encoding}')
                self.warned = True
            return
        self.last = now
        found = self.detector.detect(image)
        out = Detection2DArray()
        out.header = msg.header
        depth = self.depth if self.depth is not None and self.depth.shape == image.shape[:2] else None
        words = []
        for class_id, score, u0, v0, u1, v1 in found:
            d = Detection2D()
            d.header = msg.header
            d.bbox.center.position.x, d.bbox.center.position.y = (u0 + u1) / 2, (v0 + v1) / 2
            d.bbox.size_x, d.bbox.size_y = u1 - u0, v1 - v0
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id, h.hypothesis.score = CLASSES[class_id], score
            point = None
            if depth is not None and self.info is not None:
                k = self.info.k
                point = box_point(depth, (u0, v0, u1, v1), k[0], k[4], k[2], k[5])
            if point is None:
                h.pose.covariance[0] = -1.0           # 3D 점이 없다는 표시
            else:
                h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = point
                h.pose.pose.orientation.w = 1.0
            d.results.append(h)
            out.detections.append(d)
            words.append(f'{CLASSES[class_id]} {score:.2f}' + (f' {point[2]:.2f}m' if point else ''))
        self.pub.publish(out)
        self.pub_info.publish(String(data=f'{len(found)}개 [{", ".join(words)}] {self.detector.last_seconds * 1000:.0f}ms'))
        self.count += 1
        if self.count % 50 == 1:
            self.get_logger().info(f'영상 {self.count}장째: {len(found)}개, 추론 {self.detector.last_seconds * 1000:.0f} ms')


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
