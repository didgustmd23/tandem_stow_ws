"""로봇 한 대의 모의 배터리. 로봇 namespace 아래에서 돈다.

발행    battery_state   sensor_msgs/BatteryState  (TRANSIENT_LOCAL: 늦게 구독해도 마지막 값을 받는다)
구독    platform/odom/filtered  nav_msgs/Odometry  (주행 거리와 속도)
        amcl_pose               (충전 자리에 있는지 판단)
서비스  battery/reset   std_srvs/Trigger          (잔량을 initial_percent로 되돌린다)
액션    battery/charge  ts_interfaces/Charge      (목표 잔량까지 충전, 진행률 피드백)

~/amr_ws_ref/src/amr_mission/amr_mission/battery_sim.py 를 옮기면서 고친 점
  - 충전은 충전 자리(charger_x, charger_y에서 charger_radius 안)에 멈춰 서 있을 때만 받는다.
    원본은 어디서든, 달리는 중에도 충전됐다.
  - 충전 도중 로봇이 움직이면 충전을 끊는다.
  - 이미 충전 중일 때·조건이 안 맞을 때 Goal을 말없이 거절하지 않고, 받아서 이유를 담은 결과로 끝낸다.
  - 잔량·충전 상태는 타이머와 액션 스레드가 함께 쓰므로 잠금으로 보호한다.
  - 모르는 값(전압·전류 등)은 0이 아니라 NaN으로 낸다(BatteryState 규약: 0은 "0 V로 측정됨"이라는 뜻이 된다).
  - 주행 거리는 오도메트리 위치 차이로 잰다(원본과 같다). 순간 이동(1 m 넘는 점프)은 무시한다.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_srvs.srv import Trigger

from ts_interfaces.action import Charge
from ts_power import battery_model as bm

RATES = ('idle_drain_per_sec', 'drain_per_meter', 'charge_per_sec')


class BatterySim(Node):
    def __init__(self):
        super().__init__('battery_sim')
        self.declare_parameter('initial_percent', 100.0)
        self.declare_parameter('idle_drain_per_sec', 0.01)     # 정지 상태 소모(%/s)
        self.declare_parameter('drain_per_meter', 0.15)        # 주행 1 m당 소모(%)
        self.declare_parameter('charge_per_sec', 2.0)          # 충전 속도(%/s)
        self.declare_parameter('publish_rate_hz', 2.0)
        # 충전 자리(지도 좌표). 반경을 0으로 주면 자리 확인을 하지 않는다(원본과 같은 동작)
        self.declare_parameter('charger_x', 0.0)
        self.declare_parameter('charger_y', 0.0)
        self.declare_parameter('charger_radius', 0.0)
        self.declare_parameter('stopped_speed_mps', 0.03)      # 이보다 느려야 멈춘 것으로 본다

        self.percent = float(self.get_parameter('initial_percent').value)
        self.charging = False
        self.pending_distance = 0.0
        self.last_xy, self.map_xy, self.speed = None, None, 0.0
        self.last_time = self.get_clock().now()
        self.lock = threading.Lock()
        self.add_on_set_parameters_callback(self.on_set_parameters)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        group = ReentrantCallbackGroup()
        self.pub = self.create_publisher(BatteryState, 'battery_state', latched)
        self.create_subscription(Odometry, 'platform/odom/filtered', self.on_odom, qos_profile_sensor_data, callback_group=group)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, latched, callback_group=group)
        self.create_service(Trigger, 'battery/reset', self.on_reset, callback_group=group)
        self.action_server = ActionServer(self, Charge, 'battery/charge', execute_callback=self.execute_charge,
                                          goal_callback=lambda _goal: GoalResponse.ACCEPT,
                                          cancel_callback=lambda _goal: CancelResponse.ACCEPT, callback_group=group)
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.timer = self.create_timer(1.0 / rate, self.on_timer, callback_group=group)
        self.get_logger().info(f'모의 배터리 시작: {self.percent:.1f}%')

    def on_set_parameters(self, params):
        for p in params:
            if p.name in RATES and p.value < 0:
                return SetParametersResult(successful=False, reason=f'{p.name}은 0 이상이어야 한다')
            if p.name == 'publish_rate_hz':
                return SetParametersResult(successful=False, reason='publish_rate_hz는 실행 중에 바꿀 수 없다')
        return SetParametersResult(successful=True)

    # ── 구독 ────────────────────────────────────────────────────────────
    def on_odom(self, msg):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        with self.lock:
            if self.last_xy is not None:
                step = math.hypot(x - self.last_xy[0], y - self.last_xy[1])
                if step < 1.0:                 # 순간 이동(시뮬레이터에서 로봇을 옮겨 놓은 경우)은 세지 않는다
                    self.pending_distance += step
            self.last_xy = (x, y)
            self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def on_pose(self, msg):
        with self.lock:
            self.map_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    # ── 잔량 갱신과 발행 ─────────────────────────────────────────────────
    def on_timer(self):
        now = self.get_clock().now()
        with self.lock:
            dt = (now - self.last_time).nanoseconds * 1e-9
            self.last_time = now
            if dt <= 0.0:                      # 시뮬레이션 시계가 아직 흐르지 않는다
                return
            if self.charging:
                self.percent = bm.charge(self.percent, dt, self.get_parameter('charge_per_sec').value)
            else:
                self.percent = bm.drain(self.percent, dt, self.pending_distance,
                                        self.get_parameter('idle_drain_per_sec').value,
                                        self.get_parameter('drain_per_meter').value)
            self.pending_distance = 0.0
            percent, charging = self.percent, self.charging
        msg = BatteryState()
        msg.header.stamp = now.to_msg()
        msg.percentage = percent / 100.0       # BatteryState는 0~1 범위
        msg.present = True
        msg.voltage = msg.current = msg.charge = msg.capacity = msg.design_capacity = msg.temperature = float('nan')
        msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging
                                   else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        self.pub.publish(msg)

    def on_reset(self, _req, res):
        with self.lock:
            self.percent = float(self.get_parameter('initial_percent').value)
            res.message = f'잔량을 {self.percent:.1f}%로 되돌렸다'
        res.success = True
        self.get_logger().info(res.message)
        return res

    # ── 충전 ────────────────────────────────────────────────────────────
    def cannot_charge(self):
        """지금 충전할 수 없는 이유. 할 수 있으면 빈 문자열. 잠금을 쥔 채 부른다."""
        if self.speed > self.get_parameter('stopped_speed_mps').value:
            return '로봇이 움직이고 있다'
        radius = self.get_parameter('charger_radius').value
        if radius <= 0.0:
            return ''
        if self.map_xy is None:
            return '로봇의 위치를 몰라 충전 자리에 있는지 확인할 수 없다'
        away = math.hypot(self.map_xy[0] - self.get_parameter('charger_x').value,
                          self.map_xy[1] - self.get_parameter('charger_y').value)
        return '' if away <= radius else f'충전 자리에서 {away:.2f} m 떨어져 있다(허용 {radius:.2f} m)'

    def execute_charge(self, goal_handle):
        target = goal_handle.request.target_percent
        result = Charge.Result(status=Charge.Result.STATUS_REJECTED)
        with self.lock:
            why = ('target_percent는 0보다 크고 100 이하여야 한다' if not 0.0 < target <= 100.0
                   else '이미 충전 중이다' if self.charging else self.cannot_charge())
            if not why:
                self.charging = True
            result.final_percent = self.percent
        if why:
            result.message = why
            self.get_logger().warn(f'충전을 시작하지 않았다: {why}')
            goal_handle.abort()
            return result
        self.get_logger().info(f'충전 시작: {result.final_percent:.1f}% → {target:.1f}%')
        feedback = Charge.Feedback()
        try:
            while rclpy.ok():
                with self.lock:
                    percent, why = self.percent, self.cannot_charge()
                if percent >= target:
                    result.status, result.message = Charge.Result.STATUS_SUCCEEDED, '충전 완료'
                    goal_handle.succeed()
                    break
                if goal_handle.is_cancel_requested:
                    result.status, result.message = Charge.Result.STATUS_CANCELED, '충전 취소'
                    goal_handle.canceled()
                    break
                if why:                        # 충전 도중 자리를 떴다
                    result.status, result.message = Charge.Result.STATUS_INTERRUPTED, f'충전이 끊겼다: {why}'
                    goal_handle.abort()
                    break
                feedback.percent = percent
                goal_handle.publish_feedback(feedback)
                time.sleep(0.2)
        finally:
            with self.lock:
                self.charging = False
                result.final_percent = self.percent
        self.get_logger().info(f'{result.message}: {result.final_percent:.1f}%')
        return result


def main():
    rclpy.init()
    node = BatterySim()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
