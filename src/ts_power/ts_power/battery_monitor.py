"""로봇 한 대의 배터리 감시. 로봇 namespace 아래에서 돈다.

구독  battery_state  sensor_msgs/BatteryState
발행  battery_low    std_msgs/Bool  (TRANSIENT_LOCAL, 상태가 바뀔 때와 1초마다)

~/amr_ws_ref/src/amr_mission/amr_mission/battery_monitor.py 를 옮겼다. 고친 점: 잔량을 한 번도 받지 못했으면
아무것도 내지 않는다(원본은 "저전력 아님"을 냈다 — 모르는 것을 정상으로 알리는 셈이었다).
"""
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

from ts_power.battery_model import next_low_state


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('battery_monitor')
        self.declare_parameter('low_threshold', 30.0)        # 이 값 미만이면 저전력
        self.declare_parameter('recover_threshold', 60.0)    # 이 값 이상으로 회복해야 해제
        # 실행 중 매개변수 변경은 받지 않는다: 기준값을 실행 중에 읽으므로, 바깥 프로세스가 기준을 0으로 바꾸면
        # 저전력이 감춰진다(docs/auth-design.md 9.3절). 선언이 끝난 뒤에 건다
        self.add_on_set_parameters_callback(
            lambda params: SetParametersResult(successful=False, reason='저전력 감시의 매개변수는 실행 중에 바꿀 수 없다'))
        self.is_low, self.last_percent = False, None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Bool, 'battery_low', latched)
        self.create_subscription(BatteryState, 'battery_state', self.on_battery, latched)
        self.create_timer(1.0, self.publish_state)

    def on_battery(self, msg):
        percent = msg.percentage * 100.0
        low = next_low_state(percent, self.is_low, self.get_parameter('low_threshold').value,
                             self.get_parameter('recover_threshold').value)
        first, self.last_percent = self.last_percent is None, percent
        if low != self.is_low or first:
            if low:
                self.get_logger().warn(f'저전력: {percent:.1f}%')
            elif not first:
                self.get_logger().info(f'저전력 해제: {percent:.1f}%')
            self.is_low = low
            self.publish_state()

    def publish_state(self):
        if self.last_percent is not None:
            self.pub.publish(Bool(data=self.is_low))


def main():
    rclpy.init()
    node = BatteryMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
