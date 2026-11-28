"""집게의 물체 감지 센서로 집게가 물체를 물고 있는지 본다.

센서: 집게 손바닥에서 손가락 사이로 내다보는 한 줄기 거리 센서(robots/robot_1/grip_sensor.urdf.xacro).
물고 있으면 바로 앞에 물체 윗면이 잡히고(폭 0.10 m 상자에서 약 3 cm), 비어 있으면 그보다 훨씬 먼 거리가 나온다.

출력: perception/in_hand (std_msgs/Bool): 손바닥 앞 present_max 안에 물체가 있는가.
      perception/in_hand_info (std_msgs/String): 잰 거리 등 진단용 문자열.
      perception/in_hand_range (std_msgs/Float32): 잰 거리(m). 조작 서버가 물체가 미끄러지는지 볼 때 쓴다
          (물고 있는 물체가 아래로 미끄러지면 이 거리가 늘어난다).

주의: 이 값은 "손바닥 앞에 물체가 있다"는 사실이다. 집게를 닫기 전에 물체 위로 내려가 있을 때도 참이 된다.
"물고 있다"는 판정은 조작 서버가 집게를 닫고 들어 올린 뒤에 이 값을 읽어서 내린다.

다른 방법을 쓰지 않은 이유(둘 다 실제로 재 보았다):
  - 집게 관절 위치: 닫는 목표 위치가 상자 폭에 맞춰져 있어, 상자를 물었을 때와 빈 집게일 때 같은 위치(0.251 →
    조금 뒤 0.260)까지 닫힌다.
  - 집게 카메라의 깊이 영상: 0.3 m보다 가까운 것은 재지 못하고, 물고 있는 상자(카메라에서 0.13 m)는 영상에
    아예 나타나지 않는다.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String


class HandMonitor(Node):
    def __init__(self):
        super().__init__('hand_monitor')
        self.topic = self.declare_parameter('scan_topic', 'sensors/grip_sensor/scan').value
        # 이 거리(m) 안에 물체가 잡히면 손바닥 앞에 있다고 본다. 상자를 물었을 때 약 0.03, 빈 집게로 들어 올렸을 때는
        # 0.2 이상이었다(잰 값). 그 사이에 둔다.
        self.present_max = self.declare_parameter('present_max', 0.08).value
        self.pub = self.create_publisher(Bool, 'perception/in_hand', 10)
        self.pub_info = self.create_publisher(String, 'perception/in_hand_info', 10)
        self.pub_range = self.create_publisher(Float32, 'perception/in_hand_range', 10)
        self.create_subscription(LaserScan, self.topic, self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'보유 감시 시작: 센서 {self.topic}, 기준 거리 {self.present_max} m')

    def on_scan(self, msg):
        distance = msg.ranges[0] if msg.ranges else float('nan')
        present = math.isfinite(distance) and distance < self.present_max
        self.pub.publish(Bool(data=present))
        self.pub_range.publish(Float32(data=float(distance)))
        self.pub_info.publish(String(data=f'range={distance:.3f} present={present}'))


def main():
    rclpy.init()
    node = HandMonitor()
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
