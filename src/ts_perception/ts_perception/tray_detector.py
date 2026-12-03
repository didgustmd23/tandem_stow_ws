"""집게 카메라(RGB-D)의 깊이 영상에서 운송 로봇의 적재함을 찾아 조작 로봇 차체 기준 자세를 낸다.

적재함은 테두리가 있는 얕은 직사각형 상자다(robots/robot_2/tray.urdf.xacro). 위에서 내려다보면
테두리 윗면이 바닥보다 일정 높이 위에 있는 가는 직사각형 띠로 보인다. 이 띠에 직사각형을 맞춘다.

방법(학습 모델 없이 깊이만 사용):
  1. 깊이 화소를 3D 점으로 바꿔 차체(base_link) 좌표로 옮긴다.
  2. 예상 자세(perception/tray_hint)의 바닥 높이를 기준으로, 테두리 윗면 높이 띠에 드는 점만 남긴다.
     적재함 안에 놓인 상자(더 높다)와 집게가 들고 있는 상자(훨씬 높다)는 이 띠에 들지 않는다.
  3. 예상 자세에서 출발해, 점들과 테두리 중심선 직사각형 사이의 거리가 줄도록 자세(x, y, 방향)를 반복해서
     고친다. 멀리 떨어진 점(상자 옆면 등)은 매번 걸러 낸다.
  4. 긴 변과 짧은 변이 모두 충분히 보였고 맞춤 오차가 작을 때만 결과를 낸다. 한쪽 방향 변만 보이면
     그 변을 따라가는 방향의 위치를 정할 수 없기 때문이다.

입력: perception/tray_hint (geometry_msgs/PoseStamped, frame = base_link): 적재함 바닥 윗면 중심의 예상 자세.
      조작 서버가 관측 자세에 도착한 뒤 보낸다. 받기 전에는 아무것도 내지 않는다.
출력: perception/tray_pose (geometry_msgs/PoseStamped, frame = base_link): 바닥 윗면 중심과 방향.
        높이(z)는 재지 않고 예상값을 그대로 돌려준다.
      perception/tray_info (std_msgs/String): 진단용 문자열.

한계:
  - 적재함 바닥의 높이는 예상값을 믿는다(두 로봇이 같은 평평한 바닥에 있다는 전제).
  - 직사각형은 180도 돌려도 같으므로 방향은 예상 방향에 가까운 쪽으로 정한다.
  - 예상 자세에서 0.12 m, 20도 넘게 벗어난 적재함은 찾지 못한다.

좌표 주의: box_detector.py의 설명과 같다(영상은 …_link 원점에서 그려진다).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from ts_perception.box_detector import quat_to_matrix


def closest_on_rectangle(points, half_x, half_y):
    """원점 중심, 축 정렬 직사각형(반변 half_x, half_y)의 둘레에서 각 점에 가장 가까운 점과, 그 점이 놓인 변의 번호.
    변 번호: 0 = +y 쪽 긴 변, 1 = -y 쪽 긴 변, 2 = +x 쪽 짧은 변, 3 = -x 쪽 짧은 변."""
    x, y = points[:, 0], points[:, 1]
    cx, cy = np.clip(x, -half_x, half_x), np.clip(y, -half_y, half_y)
    # 네 변 각각으로 내린 수선의 발
    candidates = np.stack([
        np.stack([cx, np.full_like(y, half_y)], 1), np.stack([cx, np.full_like(y, -half_y)], 1),
        np.stack([np.full_like(x, half_x), cy], 1), np.stack([np.full_like(x, -half_x), cy], 1)], 0)
    distance = np.linalg.norm(candidates - points[None, :, :], axis=2)
    side = distance.argmin(0)
    return candidates[side, np.arange(len(points))], side, distance.min(0)



def depth_array(msg):
    """깊이 영상을 m 단위 float32 배열로. 32FC1(m, 가제보·Isaac)과 16UC1(mm, 실제 RealSense 드라이버 기본)을 받는다.
    16UC1의 0은 "깊이 없음"이라 NaN으로 바꾼다. 다른 형식이면 None"""
    if msg.encoding == '32FC1':
        return np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    if msg.encoding in ('16UC1', 'mono16'):
        raw = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        d = raw.astype(np.float32) * 0.001
        d[raw == 0] = np.nan
        return d
    return None

class TrayDetector(Node):
    def __init__(self):
        super().__init__('tray_detector')
        p = self.declare_parameter
        self.camera = p('camera', 'sensors/camera_2').value
        self.camera_link = p('camera_link', 'camera_2_link').value
        self.base_frame = p('base_frame', 'base_link').value
        # 적재함 치수(tray.urdf.xacro): 바깥 0.60 x 0.50 m, 테두리 두께 0.02 m, 테두리 윗면은 바닥 윗면보다 0.06 m 위
        self.length = p('tray_length', 0.60).value
        self.width = p('tray_width', 0.50).value
        self.rim_thickness = p('rim_thickness', 0.02).value
        self.rim_height = p('rim_height', 0.06).value
        self.band = p('height_band', 0.02).value           # 테두리 윗면 높이에서 위아래로 이만큼까지 테두리로 본다
        self.max_tilt_deg = p('max_tilt_deg', 12.0).value
        # 변 하나에서 필요한 점 수. 관측 자세에서는 변마다 1,000개 넘게 보인다. 낮게 잡으면(처음에는 40 / 15)
        # 팔이 움직이는 도중 짧은 변이 귀퉁이만 보일 때도 통과해서, 위치가 4 cm 틀린 결과가 나왔다.
        self.min_long = p('min_long_side_points', 400).value
        self.min_short = p('min_short_side_points', 200).value
        self.max_rms = p('max_rms', 0.008).value               # 맞춤 뒤 남은 거리의 제곱평균제곱근 상한(m)
        self.info = None
        self.hint = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PoseStamped, 'perception/tray_pose', 10)
        self.pub_info = self.create_publisher(String, 'perception/tray_info', 10)
        self.create_subscription(PoseStamped, 'perception/tray_hint', self.on_hint, 10)
        self.create_subscription(CameraInfo, self.camera + '/color/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Image, self.camera + '/depth/image', self.on_depth, qos_profile_sensor_data)
        self.last_reason = ''
        self.get_logger().info(f'적재함 인식 시작: 카메라 {self.camera}, 기준 좌표계 {self.base_frame}')

    def on_hint(self, msg):
        if msg.header.frame_id != self.base_frame:
            return self.skip(f'예상 자세의 좌표계가 {self.base_frame}가 아님: {msg.header.frame_id}')
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.hint = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, yaw)

    def skip(self, reason):
        if reason != self.last_reason:          # 같은 이유는 한 번만 알린다
            self.get_logger().info(f'인식 결과 없음: {reason}')
            self.pub_info.publish(String(data='none: ' + reason))
            self.last_reason = reason

    def on_depth(self, msg):
        if self.hint is None:
            return                              # 요청(예상 자세)이 오기 전에는 찾지 않는다
        if self.info is None:
            return self.skip('카메라 보정값(camera_info) 미수신')
        depth = depth_array(msg)
        if depth is None:
            return self.skip(f'지원하지 않는 깊이 형식 {msg.encoding}')
        try:
            tf = self.tf.lookup_transform(self.base_frame, self.camera_link, Time()).transform
        except Exception as e:
            return self.skip(f'좌표 변환 없음 ({str(e)[:60]})')
        rot = quat_to_matrix(tf.rotation)
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -rot[2, 0]))))
        if tilt > self.max_tilt_deg:
            return self.skip(f'카메라가 아래를 보고 있지 않음 (수직에서 {tilt:.0f}도)')

        # 1) 깊이 화소 → 차체 좌표의 3D 점
        rows, cols = np.nonzero(np.isfinite(depth) & (depth > 0.05))
        d = depth[rows, cols]
        fx, fy, cx, cy = self.info.k[0], self.info.k[4], self.info.k[2], self.info.k[5]
        link = np.stack([d, -(cols + 0.5 - cx) / fx * d, -(rows + 0.5 - cy) / fy * d], 1)   # x 앞, y 왼쪽, z 위
        points = origin + link @ rot.T

        # 2) 테두리 윗면 높이 띠, 그리고 예상 테두리 근처의 점만 남긴다
        hx, hy, hz, hyaw = self.hint
        top = hz + self.rim_height
        rim = points[np.abs(points[:, 2] - top) < self.band][:, :2]
        half_x, half_y = (self.length - self.rim_thickness) / 2, (self.width - self.rim_thickness) / 2   # 테두리 중심선
        if len(rim) < 100:
            return self.skip(f'테두리 높이({top:.3f} m)의 점이 너무 적음 ({len(rim)}개)')

        # 3) 예상 자세에서 출발해 반복해서 맞춘다. 허용 거리를 0.12 m에서 0.025 m까지 줄여 가며 먼 점을 걸러 낸다.
        x, y, yaw = hx, hy, hyaw
        side = keep = None
        # 점과 가장 가까운 둘레 점을 짝짓는 방식은 변을 따라 미끄러지는 방향(특히 회전)으로 천천히 수렴한다.
        # 8번만 돌렸을 때는 방향을 실제의 절반만 따라갔다(2.8도 → 1.3도). 그래서 마지막 허용 거리에서 충분히 더 돈다.
        for gate in (0.12, 0.09, 0.06, 0.04, 0.03) + (0.025,) * 40:
            c, s = math.cos(yaw), math.sin(yaw)
            local = (rim - (x, y)) @ np.array([[c, -s], [s, c]])        # 적재함 좌표로(R^T (p - t))
            target, side, distance = closest_on_rectangle(local, half_x, half_y)
            keep = distance < gate
            if keep.sum() < 60:
                return self.skip(f'테두리에 맞는 점이 너무 적음 ({int(keep.sum())}개, 허용 거리 {gate} m)')
            # p ≈ R q + t 가 되는 R, t (2D 강체 맞춤)
            q, pts = target[keep], rim[keep]
            qm, pm = q.mean(0), pts.mean(0)
            u, _, vt = np.linalg.svd((q - qm).T @ (pts - pm))
            r = (u @ np.diag([1.0, np.linalg.det(u @ vt)]) @ vt).T
            yaw = math.atan2(r[1, 0], r[0, 0])
            x, y = (pm - r @ qm)
        c, s = math.cos(yaw), math.sin(yaw)
        local = (rim - (x, y)) @ np.array([[c, -s], [s, c]])
        _, side, distance = closest_on_rectangle(local, half_x, half_y)
        keep = distance < 0.025
        rms = float(np.sqrt((distance[keep] ** 2).mean()))
        counts = [int((keep & (side == k)).sum()) for k in range(4)]

        # 4) 믿을 수 있는지 판정
        info = (f'pose=({x:.3f},{y:.3f},{math.degrees(yaw):.1f}deg) hint_diff=({x - hx:+.3f},{y - hy:+.3f},'
                f'{math.degrees(yaw - hyaw):+.1f}deg) rms={rms * 1000:.1f}mm sides(+y,-y,+x,-x)={counts} tilt={tilt:.1f}')
        if max(counts[0], counts[1]) < self.min_long or max(counts[2], counts[3]) < self.min_short:
            return self.skip(f'긴 변과 짧은 변이 함께 보이지 않음: {info}')
        if rms > self.max_rms:
            return self.skip(f'맞춤 오차가 큼: {info}')
        if math.hypot(x - hx, y - hy) > 0.12 or abs(math.degrees(yaw - hyaw)) > 20.0:
            return self.skip(f'예상 자세에서 너무 멀리 나옴: {info}')

        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.base_frame
        out.pose.position.x, out.pose.position.y, out.pose.position.z = float(x), float(y), float(hz)
        out.pose.orientation.z, out.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub.publish(out)
        self.pub_info.publish(String(data=info))
        if self.last_reason != 'ok':            # 성공도 한 번은 기록한다(어느 변이 얼마나 보였는지 확인용)
            self.get_logger().info(f'인식 성공: {info}')
        self.last_reason = 'ok'


def main():
    rclpy.init()
    node = TrayDetector()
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
