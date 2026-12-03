"""집게 카메라(RGB-D)의 깊이 영상에서 작업대 위 상자를 찾아 로봇 차체 기준 위치를 낸다.

방법(학습 모델 없이 깊이만 사용):
  1. 카메라가 아래를 보고 있을 때, 깊이 영상에서 가장 넓게 나타나는 깊이를 받침면(작업대·적재함 바닥)으로 본다.
  2. 받침면보다 일정 높이(기본 5~16 cm) 가까운 화소 덩어리마다 가장 흔한 깊이 ±2 cm만 남겨 윗면만 추리고,
     상자처럼 생긴 것(긴 변/짧은 변 2.5 이하, 채움 0.6 이상) 가운데 가장 넓은 것을 상자 윗면으로 본다(select_top_mask).
  3. 덩어리 중심 화소와 깊이로 3D 점을 계산하고, 카메라 → 차체(base_link) 변환을 적용한다.
  4. 상자 중심 = 윗면 중심에서 (측정된 높이 / 2)만큼 아래.

출력: perception/box_pose (geometry_msgs/PoseStamped, frame = base_link). 방향은 추정하지 않는다(단위 사원수).
      perception/box_info (std_msgs/String): 측정된 크기 등 진단용 문자열.
      perception/box_size (geometry_msgs/Vector3Stamped): 윗면의 짧은 변, 긴 변, 높이(m).

한계:
  - 상자가 차체 축에 나란히 놓였다고 가정한다(회전 추정 없음).
  - 받침면 위에 상자가 하나만 있다고 가정한다(가장 큰 덩어리만 사용).
  - 설계의 검출 모델(YOLO)·식별은 아직 아니다. 이 노드는 "카메라 → 좌표 → 집기" 흐름을 잇기 위한 첫 구현이다.

좌표 주의: Clearpath의 RealSense 모델은 영상 머리말의 좌표계(…_color_optical_frame)가 실제 가제보 센서
위치(…_link)에서 15 mm 떨어져 있다. 영상은 …_link 원점에서 그려지므로, 광학 좌표를 …_link 축으로
옮긴 뒤 …_link → base_link 변환을 쓴다(광학 좌표계를 그대로 쓰면 15 mm 오차가 난다).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

try:
    import cv2
except ImportError:          # 없으면 덩어리 분리 없이 전체 화소를 쓴다
    cv2 = None


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mask_shape(mask):
    """덩어리의 모양: (짧은 변 화소, 긴 변 화소, 영상 축에서 돌아간 각도 0~45도, 채움 비율).
    덩어리를 감싸는 가장 작은 기울어진 사각형으로 잰다. 채움 비율은 화소 수 / 그 사각형의 넓이다.
    cv2가 없거나 화소가 너무 적으면 None."""
    rows, cols = np.nonzero(mask)
    if cv2 is None or len(rows) < 5:
        return None
    (_, _), (w, h), angle = cv2.minAreaRect(np.column_stack([cols, rows]).astype(np.float32))
    short, long = (w, h) if w <= h else (h, w)
    angle = abs(angle) % 90.0
    angle = min(angle, 90.0 - angle)          # 정사각형에 가까운 물체는 90도마다 같은 모양이다
    # 화소 중심 사이의 거리로 잰 사각형이라 한 화소만큼 작다. 넓이는 화소 수와 맞추려고 한 화소씩 더한다
    fill = len(rows) / max((short + 1.0) * (long + 1.0), 1.0)
    return float(short + 1.0), float(long + 1.0), float(angle), float(min(fill, 1.0))


def select_top_mask(depth, valid, plane, min_height, max_height, min_pixels, band=0.02, max_aspect=2.5, min_fill=0.6):
    """받침면보다 min_height~max_height 솟은 화소 덩어리 가운데 상자 윗면으로 볼 것을 고른다.

    덩어리마다 가장 흔한 깊이 ±band만 남겨 윗면만 추린다(높이가 다른 것—적재함 테두리, 옆 물체—를 떼어 낸다).
    그 가운데 상자처럼 생긴 것(긴 변/짧은 변 ≤ max_aspect, 채움 비율 ≥ min_fill)을 먼저, 그다음 넓은 것을 고른다.
    예전에는 가장 큰 덩어리를 그대로 써서, 적재함 위에서 테두리(바닥보다 6 cm 높다)까지 묶여 긴 변이 0.37 m로
    나온 적이 있다(실제 0.10 m, 2026-12-02). 고를 것이 없으면 빈 마스크."""
    band_mask = valid & (depth < plane - min_height) & (depth > plane - max_height)
    if cv2 is None or not band_mask.any():
        return band_mask
    count, labels, stats, _ = cv2.connectedComponentsWithStats(band_mask.astype(np.uint8), connectivity=8)
    candidates = []
    for i in range(1, count):
        if stats[i, cv2.CC_STAT_AREA] < min_pixels:
            continue
        comp = labels == i
        d = depth[comp]
        edges = np.arange(d.min(), d.max() + 0.0051, 0.005)
        if len(edges) < 2:
            mode = float(d.min())
        else:
            hist, edges = np.histogram(d, bins=edges)
            k = int(hist.argmax())
            mode = float((edges[k] + edges[k + 1]) / 2.0)
        top = comp & (np.abs(depth - mode) <= band)
        n2, labels2, stats2, _ = cv2.connectedComponentsWithStats(top.astype(np.uint8), connectivity=8)
        if n2 <= 1:
            continue
        j = 1 + int(stats2[1:, cv2.CC_STAT_AREA].argmax())
        area = int(stats2[j, cv2.CC_STAT_AREA])
        if area < min_pixels:
            continue
        piece = labels2 == j
        shape = mask_shape(piece)
        boxlike = shape is not None and shape[1] / max(shape[0], 1.0) <= max_aspect and shape[3] >= min_fill
        candidates.append((boxlike, area, piece))
    if not candidates:
        return np.zeros_like(band_mask)
    candidates.sort(key=lambda c: (c[0], c[1]), reverse=True)
    return candidates[0][2]


def fold_quarter(angle):
    """각도를 90도 주기로 접어 (-45도, 45도] 안의 값으로(rad). 네모난 물체는 90도 돌려도 같은 모양이다."""
    a = math.fmod(angle, math.pi / 2)
    if a > math.pi / 4:
        a -= math.pi / 2
    elif a <= -math.pi / 4:
        a += math.pi / 2
    return a


def mask_edge_angle(mask):
    """덩어리를 감싸는 가장 작은 기울어진 사각형의 변이 영상의 가로축에서 돌아간 각(rad, 영상 좌표: u 오른쪽, v 아래).
    cv2가 없거나 화소가 너무 적으면 None."""
    rows, cols = np.nonzero(mask)
    if cv2 is None or len(rows) < 5:
        return None
    return math.radians(cv2.minAreaRect(np.column_stack([cols, rows]).astype(np.float32))[2])


def edge_yaw_in_base(image_angle, rot):
    """영상에서 잰 변의 방향을 기준 좌표계(차체)의 수평 방향으로 옮긴다: z축 둘레의 각(rad), (-45도, 45도]로 접은 값.
    rot는 카메라 링크 → 기준 좌표계의 회전 행렬. 카메라가 아래를 보고 있을 때만 뜻이 있다."""
    du, dv = math.cos(image_angle), math.sin(image_angle)       # 영상(광학 좌표의 x 오른쪽, y 아래)에서의 방향
    link = np.array([0.0, -du, -dv])                            # 링크 좌표: x 앞, y 왼쪽, z 위
    base = rot @ link
    return fold_quarter(math.atan2(base[1], base[0]))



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

class BoxDetector(Node):
    def __init__(self):
        super().__init__('box_detector')
        p = self.declare_parameter
        self.camera = p('camera', 'sensors/camera_2').value
        self.camera_link = p('camera_link', 'camera_2_link').value
        self.base_frame = p('base_frame', 'base_link').value
        self.min_height = p('min_height', 0.05).value      # 받침면 위로 이만큼 이상 솟은 것만 상자로 본다
        self.max_height = p('max_height', 0.16).value
        self.min_pixels = p('min_pixels', 150).value
        self.max_tilt_deg = p('max_tilt_deg', 12.0).value  # 카메라가 수직에서 이보다 기울면 내지 않는다
        self.info = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PoseStamped, 'perception/box_pose', 10)
        self.pub_info = self.create_publisher(String, 'perception/box_info', 10)
        self.pub_size = self.create_publisher(Vector3Stamped, 'perception/box_size', 10)
        self.create_subscription(CameraInfo, self.camera + '/color/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Image, self.camera + '/depth/image', self.on_depth, qos_profile_sensor_data)
        self.last_reason = ''
        self.get_logger().info(f'상자 인식 시작: 카메라 {self.camera}, 기준 좌표계 {self.base_frame}')

    def skip(self, reason):
        if reason != self.last_reason:          # 같은 이유는 한 번만 알린다
            self.get_logger().info(f'인식 결과 없음: {reason}')
            self.last_reason = reason

    @staticmethod
    def shape_text(mask, fx, top):
        """윗면의 기울어진 사각형(m)과 돌아간 각도, 채움 비율. 집기 성공 확률 추정(ts_grasp_ml)이 읽는다."""
        shape = mask_shape(mask)
        if shape is None:
            return ''
        short, long, angle, fill = shape
        return f' rect=({short / fx * top:.3f},{long / fx * top:.3f}) angle={angle:.1f} fill={fill:.2f}'

    def on_depth(self, msg):
        if self.info is None:
            return self.skip('카메라 보정값(camera_info) 미수신')
        depth = depth_array(msg)
        if depth is None:
            return self.skip(f'지원하지 않는 깊이 형식 {msg.encoding}')
        try:
            tf = self.tf.lookup_transform(self.base_frame, self.camera_link, Time()).transform
        except Exception as e:      # 변환이 아직 없을 수 있다
            return self.skip(f'좌표 변환 없음 ({str(e)[:60]})')
        rot = quat_to_matrix(tf.rotation)
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        # 카메라가 보는 방향 = 링크의 x축. 아래(-z)를 보고 있을 때만 받침면 가정이 성립한다.
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -rot[2, 0]))))
        if tilt > self.max_tilt_deg:
            return self.skip(f'카메라가 아래를 보고 있지 않음 (수직에서 {tilt:.0f}도)')
        valid = np.isfinite(depth) & (depth > 0.05)
        if valid.sum() < 0.3 * depth.size:
            return self.skip('유효한 깊이 화소가 30% 미만')
        # 받침면: 1 cm 간격 도수분포에서 가장 흔한 깊이
        values = depth[valid]
        bins = np.arange(values.min(), values.max() + 0.02, 0.01)
        hist, edges = np.histogram(values, bins=bins)
        k = int(hist.argmax())
        in_plane = valid & (depth >= edges[k] - 0.01) & (depth <= edges[k + 1] + 0.01)
        plane = float(np.median(depth[in_plane]))
        # 윗면만 추리고 상자처럼 생긴 덩어리를 고른다(적재함 테두리 등과 묶이지 않게)
        mask = select_top_mask(depth, valid, plane, self.min_height, self.max_height, self.min_pixels)
        if mask.sum() < self.min_pixels:
            return self.skip(f'받침면({plane:.3f} m) 위에 상자로 볼 덩어리가 없음 (화소 {int(mask.sum())}개)')

        rows, cols = np.nonzero(mask)
        top = float(np.median(depth[mask]))
        fx, fy, cx, cy = self.info.k[0], self.info.k[4], self.info.k[2], self.info.k[5]
        # 화소 중심 기준(+0.5)으로 계산한다
        u, v = cols.mean() + 0.5, rows.mean() + 0.5
        optical = np.array([(u - cx) / fx * top, (v - cy) / fy * top, top])      # 광학 좌표: x 오른쪽, y 아래, z 앞
        link = np.array([optical[2], -optical[0], -optical[1]])                 # 링크 좌표: x 앞, y 왼쪽, z 위
        top_center = origin + rot @ link
        height = plane - top
        center = top_center.copy()
        center[2] -= height / 2.0
        size_u = (cols.max() - cols.min() + 1) / fx * top
        size_v = (rows.max() - rows.min() + 1) / fy * top

        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.base_frame
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(c) for c in center)
        # 상자의 방향: 윗면 사각형의 변이 차체의 앞 방향에서 돌아간 각(-45~45도). 조작 서버가 집게를 상자에 맞춰 돌릴 때 쓴다
        edge = mask_edge_angle(mask)
        yaw = edge_yaw_in_base(edge, rot) if edge is not None else 0.0
        out.pose.orientation.z, out.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        # 윗면의 크기(m): x = 짧은 변, y = 긴 변, z = 높이. 조작 서버가 집게를 닫는 폭을 정할 때 쓴다.
        # box_pose보다 먼저 낸다: 조작 서버는 box_pose를 받은 순간의 크기를 쓴다
        shape = mask_shape(mask)
        size = Vector3Stamped()
        size.header = out.header
        if shape is not None:
            size.vector.x, size.vector.y = shape[0] / fx * top, shape[1] / fx * top
        else:
            size.vector.x, size.vector.y = min(size_u, size_v), max(size_u, size_v)
        size.vector.z = float(height)
        self.pub_size.publish(size)
        self.pub.publish(out)
        self.pub_info.publish(String(data=f'center=({center[0]:.3f},{center[1]:.3f},{center[2]:.3f}) '
                                          f'height={height:.3f} size=({size_u:.3f},{size_v:.3f}) '
                                          f'plane={plane:.3f} pixels={int(mask.sum())} tilt={tilt:.1f}'
                                          + self.shape_text(mask, fx, top)
                                          + (f' yaw={math.degrees(yaw):.1f}' if edge is not None else '')))
        self.last_reason = ''


def main():
    rclpy.init()
    node = BoxDetector()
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
