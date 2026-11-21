"""로봇 한 대의 제어 이상 탐지 (설계 4.1절: A의 진단 보조). 로봇 namespace 아래에서 돈다.

구독  cmd_vel_request          주행 명령(최종 구동 게이트에 들어가는 요청)
      platform/odom/filtered   실제 속도(바퀴 + 관성 센서 추정)
      platform/odom            바퀴만으로 계산한 속도
      sensors/imu_0/data       관성 센서
발행  control_anomaly  ts_interfaces/ControlAnomaly  (0.5초마다: 이상 점수, 이상 여부, 모델을 쓸 수 있는가)

20 Hz로 신호를 모아 3초 구간마다 특징을 뽑고(ts_control_ml/features.py) Isolation Forest 점수를 낸다.
모델 파일이 없으면 model_available = false로 내고 판정하지 않는다(특징 기록은 계속한다). 모델 파일이 바뀌면 다시 읽는다.
이 노드는 진단만 한다: 로봇을 세우거나 잠그지 않는다(물리적 안전 한계와 정지 판단을 대신하지 않는다).
"""
import collections
import csv
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from ts_control_ml.features import FEATURES, window_features
from ts_control_ml.model import ControlModel
from ts_interfaces.msg import ControlAnomaly

RATE_HZ, WINDOW_S, HOP_S = 20.0, 3.0, 0.5


class ControlMonitor(Node):
    def __init__(self):
        super().__init__('control_monitor')
        workspace = os.environ.get('TS_WS', os.getcwd())
        self.robot_id = self.get_namespace().strip('/')
        self.model_path = self.declare_parameter('model', os.path.join(workspace, 'models', 'control_iforest_a200.pkl')).value
        self.csv_path = self.declare_parameter('csv', '').value           # 주면 구간마다 특징과 판정을 기록한다
        # 경보 규칙: 최근 alarm_window개 판정 구간 가운데 alarm_count개 이상이 이상이면 경보.
        # 판정 구간은 3초 길이로 0.5초씩 옮겨 가므로 서로 겹친다: 몇 초 이어지는 정상 기동(큰 선회, 출발 직후) 하나가
        # 구간 여러 개를 연달아 이상으로 만든다. 6개 중 4개, 8개 중 6개, 10개 중 7개 규칙은 모두 그런 기동 한 번에 울린 적이 있다.
        # 12개 중 8개는 2026-11-20의 실행 아홉 벌(실행 하나를 빼고 학습해 그 실행으로 평가)에서 정상 주행 약 30분 동안
        # 한 번도 울리지 않았고, 구동력 저하 경보는 4.5~6.5초에 났다. 대가로 경보가 규칙 6개 중 4개 때보다 2~3초 늦다.
        self.alarm_window = self.declare_parameter('alarm_window', 12).value
        self.alarm_count = self.declare_parameter('alarm_count', 8).value
        self.model, self.model_mtime = None, 0.0
        self.cmd, self.cmd_at = (0.0, 0.0), 0.0
        self.odom, self.wheel, self.accel = (0.0, 0.0), (0.0, 0.0), 0.0
        self.samples = collections.deque(maxlen=int(WINDOW_S * RATE_HZ))
        self.recent = collections.deque(maxlen=self.alarm_window)
        self.alarm, self.ticks = False, 0
        self.create_subscription(TwistStamped, 'cmd_vel_request', self.on_cmd, 10)
        self.create_subscription(Odometry, 'platform/odom/filtered', lambda m: setattr(self, 'odom', self.twist(m)), qos_profile_sensor_data)
        self.create_subscription(Odometry, 'platform/odom', lambda m: setattr(self, 'wheel', self.twist(m)), qos_profile_sensor_data)
        self.create_subscription(Imu, 'sensors/imu_0/data', lambda m: setattr(self, 'accel', m.linear_acceleration.x), qos_profile_sensor_data)
        self.pub = self.create_publisher(ControlAnomaly, 'control_anomaly', 10)
        self.writer = None
        if self.csv_path:
            os.makedirs(os.path.dirname(self.csv_path), exist_ok=True)
            self.file = open(self.csv_path, 'w', newline='', buffering=1)
            self.writer = csv.writer(self.file)
            self.writer.writerow(['wall_time', 'sim_time', 'evaluated'] + FEATURES + ['score', 'threshold', 'window_anomalous', 'alarm', 'furthest'])
        self.create_timer(1.0 / RATE_HZ, self.on_tick)                    # 시뮬레이션 시계로 돈다: 배속이 달라도 구간 길이가 같다
        self.get_logger().info(f'제어 이상 탐지 시작 ({self.robot_id}), 모델 {self.model_path}')

    @staticmethod
    def twist(msg):
        return msg.twist.twist.linear.x, msg.twist.twist.angular.z

    def on_cmd(self, msg):
        self.cmd, self.cmd_at = (msg.twist.linear.x, msg.twist.angular.z), time.monotonic()

    def reload_model(self):
        try:
            mtime = os.path.getmtime(self.model_path)
        except OSError:
            return
        if mtime != self.model_mtime:
            try:
                self.model, self.model_mtime = ControlModel.load(self.model_path), mtime
                self.recent.clear()
                self.get_logger().info(f'모델을 읽었다: 학습 구간 {self.model.train_count}개, 기준값 {self.model.threshold:.3f}, 구현 {self.model.backend}')
            except Exception as e:                                        # 쓰는 중인 파일이거나 구성이 다른 모델
                self.get_logger().warn(f'모델을 읽지 못했다: {e}', throttle_duration_sec=10.0)

    def on_tick(self):
        cmd = self.cmd if time.monotonic() - self.cmd_at < 0.5 else (0.0, 0.0)   # 명령이 끊기면 게이트가 0을 낸다
        self.samples.append(cmd + self.odom + self.wheel + (self.accel,))
        self.ticks += 1
        if len(self.samples) < self.samples.maxlen or self.ticks % int(HOP_S * RATE_HZ):
            return
        if self.ticks % int(5 * RATE_HZ) == 0:
            self.reload_model()
        data = np.array(self.samples).T
        x, evaluated = window_features(*data, 1.0 / RATE_HZ)
        msg = ControlAnomaly(robot_id=self.robot_id, model_available=self.model is not None, evaluated=evaluated)
        msg.stamp = self.get_clock().now().to_msg()
        if self.model is not None:
            msg.threshold = float(self.model.threshold)
            if evaluated:
                msg.anomaly_score = float(self.model.score(x)[0])
                msg.window_anomalous = bool(self.model.anomalous(x)[0])   # 숲 점수가 기준값을 넘거나 특징 하나가 정상 범위 밖
                msg.furthest_feature = self.model.furthest(x)
                self.recent.append(msg.window_anomalous)
                alarm = sum(self.recent) >= self.alarm_count
                if alarm != self.alarm:
                    self.alarm = alarm
                    if alarm:
                        self.get_logger().warn(f'제어 이상 경보: 점수 {msg.anomaly_score:.3f} > 기준 {msg.threshold:.3f}, 가장 벗어난 특징 {msg.furthest_feature}')
                    else:
                        self.get_logger().info('제어 이상 경보 해제')
        msg.anomalous = self.alarm
        self.pub.publish(msg)
        if self.writer:
            self.writer.writerow([round(time.time(), 3), round(self.get_clock().now().nanoseconds / 1e9, 2), int(evaluated)]
                                 + [round(float(v), 5) for v in x]
                                 + [round(msg.anomaly_score, 4), round(msg.threshold, 4), int(msg.window_anomalous), int(msg.anomalous), msg.furthest_feature])


def main():
    rclpy.init()
    node = ControlMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
