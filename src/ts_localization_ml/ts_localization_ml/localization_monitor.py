"""위치 이상 탐지 노드(설계 4.2절, B): 로봇 한 대의 위치 추정이 믿을 만한지를 본다.

로봇 namespace 아래에서 띄운다(tf도 그 로봇의 것으로 돌린다):
  ros2 run ts_localization_ml localization_monitor --ros-args -r __ns:=/robot_2 -r /tf:=tf -r /tf_static:=tf_static \
      -p use_sim_time:=true -p map:=maps/tandem_warehouse_slam.yaml

구독  amcl_pose                  AMCL의 추정과 분산
      sensors/lidar2d_0/scan     전방 라이다(AMCL이 쓰는 것과 같다)
      tf                         map→odom→base_link, base_link→라이다
발행  localization_anomaly       판정 결과(ts_interfaces/LocalizationAnomaly), 0.5초마다

0.5초마다 표본 하나를 만들고(features.py), 최근 3초의 표본으로 구간 특징을 낸다. 로봇이 그 3초 동안 거의 움직이지 않았으면
판정하지 않는다(AMCL은 움직일 때만 추정을 고치므로, 서 있을 때의 값은 뜻이 다르다).
경보는 최근 판정 구간 alarm_window개 가운데 alarm_count개 이상이 이상일 때만 낸다.

진단 보조다: 경보로 로봇을 세우지 않는다. 가제보의 실제 위치는 어디에도 쓰지 않는다.
"""
import collections
import csv
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from ts_interfaces.msg import LocalizationAnomaly
from ts_localization_ml.features import FEATURES, MapField, correction, correction_jump, window_features
from ts_localization_ml.model import LocalizationModel

SAMPLE_S, WINDOW_S = 0.5, 3.0
MOVED = 0.15                                  # 구간 동안 odometry로 이만큼(m) 또는 0.15 rad 넘게 움직였어야 판정한다


def pose2d(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__('localization_monitor')
        workspace = os.environ.get('TS_WS', os.getcwd())
        self.robot_id = self.get_namespace().strip('/') or 'robot'
        map_path = self.declare_parameter('map', os.path.join(workspace, 'maps', 'tandem_warehouse_slam.yaml')).value
        self.model_path = self.declare_parameter('model', os.path.join(workspace, 'models', 'localization_iforest_a200.pkl')).value
        self.csv_path = self.declare_parameter('csv', '').value           # 주면 구간마다 특징과 판정을 기록한다
        self.alarm_window = self.declare_parameter('alarm_window', 8).value
        self.alarm_count = self.declare_parameter('alarm_count', 5).value
        self.field = MapField(map_path)
        self.model, self.model_mtime = None, 0.0
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self)
        self.cov, self.pose_stamp = None, None        # AMCL의 마지막 분산 (cov_xy, cov_yaw)과 그 시각
        self.scan = None
        self.previous = None                          # 직전 표본의 (map→odom 보정)
        self.samples = collections.deque(maxlen=int(WINDOW_S / SAMPLE_S))
        self.recent = collections.deque(maxlen=self.alarm_window)
        self.alarm, self.ticks = False, 0
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, 'sensors/lidar2d_0/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.pub = self.create_publisher(LocalizationAnomaly, 'localization_anomaly', 10)
        self.writer = None
        if self.csv_path:
            os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
            self.file = open(self.csv_path, 'w', newline='', buffering=1)
            self.writer = csv.writer(self.file)
            self.writer.writerow(['wall_time', 'sim_time', 'evaluated'] + FEATURES
                                 + ['score', 'threshold', 'window_anomalous', 'alarm', 'furthest', 'est_x', 'est_y', 'est_yaw'])
        self.create_timer(SAMPLE_S, self.on_tick)     # 시뮬레이션 시계로 돈다
        self.get_logger().info(f'위치 이상 탐지 시작 ({self.robot_id}), 지도 {os.path.basename(map_path)}, 모델 {self.model_path}')

    def on_pose(self, msg):
        c = msg.pose.covariance
        self.cov = (math.sqrt(max(c[0] + c[7], 0.0)), math.sqrt(max(c[35], 0.0)))
        self.pose_stamp = Time.from_msg(msg.header.stamp)

    def reload_model(self):
        try:
            mtime = os.path.getmtime(self.model_path)
        except OSError:
            return
        if mtime != self.model_mtime:
            try:
                self.model, self.model_mtime = LocalizationModel.load(self.model_path), mtime
                self.recent.clear()
                self.get_logger().info(f'모델을 읽었다: 학습 구간 {self.model.train_count}개, 기준값 {self.model.threshold:.3f}')
            except Exception as e:                    # 쓰는 중인 파일이거나 구성이 다른 모델
                self.get_logger().warn(f'모델을 읽지 못했다: {e}', throttle_duration_sec=10.0)

    def lookup(self, target, source, stamp=None):
        """source를 target에서 본 자세. stamp를 주면 그 시각의 것(없으면 가장 최근 것)."""
        try:
            return pose2d(self.tf.lookup_transform(target, source, stamp or Time()))
        except Exception:                             # 아직 변환이 없거나 그 시각의 것이 없다
            return None

    def sample(self):
        """지금의 표본 하나. 변환이나 AMCL 추정이 아직 없으면 None."""
        map_base, odom_base = self.lookup('map', 'base_link'), self.lookup('odom', 'base_link')
        if map_base is None or odom_base is None or self.cov is None:
            return None
        now = self.get_clock().now()
        corr = correction(map_base, odom_base)
        jump = correction_jump(self.previous, corr, odom_base) if self.previous is not None else (0.0, 0.0)
        self.previous = corr
        s = dict(cov_xy=self.cov[0], cov_yaw=self.cov[1], jump_xy=jump[0], jump_yaw=jump[1], scan_dist=None, scan_far=None,
                 pose_age=max((now - self.pose_stamp).nanoseconds / 1e9, 0.0), odom=odom_base, est=map_base)
        scan = self.scan
        if scan is not None:
            # 라이다를 잰 시각의 자세로 올린다. 가장 최근 자세를 쓰면, 도는 동안에는 그 사이(0.1초 안팎)에 돈 각도만큼
            # 끝점이 통째로 돌아가 지도와 어긋나 보인다(첫 수집에서 회전 0.4 rad/s 이상일 때 거리 중앙값이 0.12 → 0.5 m)
            laser = self.lookup('map', scan.header.frame_id, Time.from_msg(scan.header.stamp))
            match = laser and self.field.scan_match(laser, scan.ranges, scan.angle_min, scan.angle_increment, scan.range_max)
            if match:
                s['scan_dist'], s['scan_far'] = match[0], match[1]
        return s

    def on_tick(self):
        self.ticks += 1
        if self.ticks % 10 == 1:
            self.reload_model()
        s = self.sample()
        if s is None:
            return
        self.samples.append(s)
        if len(self.samples) < self.samples.maxlen:
            return
        x = window_features(self.samples)
        first, last = self.samples[0]['odom'], self.samples[-1]['odom']
        moved = math.hypot(last[0] - first[0], last[1] - first[1]) > MOVED or abs(last[2] - first[2]) > MOVED
        evaluated = bool(moved and np.all(np.isfinite(x)))
        msg = LocalizationAnomaly(robot_id=self.robot_id, model_available=self.model is not None, evaluated=evaluated)
        msg.stamp = self.get_clock().now().to_msg()
        msg.cov_xy = float(x[0])
        msg.scan_dist = float(x[4]) if math.isfinite(x[4]) else -1.0
        if self.model is not None:
            msg.threshold = float(self.model.threshold)
            if evaluated:
                msg.anomaly_score = float(self.model.score(x)[0])
                msg.window_anomalous = bool(self.model.anomalous(x)[0])
                msg.furthest_feature = self.model.furthest(x)[0]
                self.recent.append(msg.window_anomalous)
                alarm = sum(self.recent) >= self.alarm_count
                if alarm != self.alarm:
                    self.alarm = alarm
                    if alarm:
                        self.get_logger().warn(f'위치 이상 경보: 점수 {msg.anomaly_score:.3f} (기준 {msg.threshold:.3f}), '
                                               f'가장 벗어난 특징 {msg.furthest_feature}, 라이다-지도 거리 {msg.scan_dist:.2f} m')
                    else:
                        self.get_logger().info('위치 이상 경보 해제')
        msg.anomalous = self.alarm
        self.pub.publish(msg)
        if self.writer:
            est = self.samples[-1]['est']
            self.writer.writerow([round(time.time(), 3), round(self.get_clock().now().nanoseconds / 1e9, 2), int(evaluated)]
                                 + [round(float(v), 5) for v in x]
                                 + [round(msg.anomaly_score, 4), round(msg.threshold, 4), int(msg.window_anomalous),
                                    int(msg.anomalous), msg.furthest_feature] + [round(v, 3) for v in est])


def main():
    rclpy.init()
    node = LocalizationMonitor()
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
