"""시계 감시(설계 7.6절 "sim time 정지·역행·RTF 이탈의 감지 주체는 A의 공용 감독기다"): /clock의 진행을 CLOCK_BOOTTIME과
견주어 /fleet/time_validity(TimeValidity)를 1초마다 낸다. 판정은 time_validity.ClockJudge.

공용 감독기(supervisor.py)와 따로 띄운다: 감독기는 시연 설정(TS_SUPERVISE)에 따라 없을 수 있지만, 시간 유효성은 작업 관리·
실행기·구동 게이트가 늘 본다(없으면 무효로 보고 새 실행을 막는다). 이 노드는 sim time을 쓰지 않는다(use_sim_time 끔):
자기 발행 주기와 판정은 단조 시계로 돈다. sim time이 멈춰도 계속 낸다.

사용: ros2 run ts_supervisor time_monitor [--ros-args -p window_s:=5.0 -p pause_s:=3.0 -p rtf_min:=0.5 -p rtf_max:=1.5]
"""
import uuid

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as ClockMsg
from ts_interfaces.msg import TimeValidity

from ts_supervisor.time_validity import NAMES, VALID, ClockJudge, boottime


class TimeMonitor(Node):
    def __init__(self):
        super().__init__('time_monitor', namespace='/fleet')
        p = self.declare_parameter
        # 계약 D-09의 개발 초깃값. 시험 설정에 고정한다
        self.judge = ClockJudge(window=float(p('window_s', 5.0).value), pause_s=float(p('pause_s', 3.0).value),
                                rtf_min=float(p('rtf_min', 0.5).value), rtf_max=float(p('rtf_max', 1.5).value))
        self.session = uuid.uuid4().hex[:12]
        self.revision = 0
        self.last_state = None
        self.last_stamp = None
        self.pub = self.create_publisher(TimeValidity, '/fleet/time_validity', 10)
        # /clock은 clock_throttle이 신뢰성 있게 낸다. 받는 쪽은 best effort로 받아도 맞는다(sim time 노드와 같게)
        self.create_subscription(ClockMsg, '/clock', self.on_clock,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_timer(1.0, self.publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'시계 감시 시작: 측정 창 {self.judge.window}초, 정지 {self.judge.pause_s}초, '
                               f'RTF {self.judge.rtf_min}~{self.judge.rtf_max}')

    def on_clock(self, msg):
        self.last_stamp = msg.clock
        self.judge.on_clock(boottime(), msg.clock.sec + msg.clock.nanosec * 1e-9)

    def publish(self):
        state, rtf, since, detail = self.judge.judge(boottime())
        self.revision += 1
        out = TimeValidity(state=state, rtf=float(rtf), window_s=float(self.judge.window), rtf_min=float(self.judge.rtf_min),
                           rtf_max=float(self.judge.rtf_max), since_progress_s=float(since), source_session_id=self.session,
                           revision=self.revision, detail=detail)
        if self.last_stamp is not None:
            out.stamp = self.last_stamp
        self.pub.publish(out)
        if state != self.last_state:
            text = f'시간 유효성 {NAMES[state]}: {detail}'
            if state == VALID:
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
            self.last_state = state


def main():
    rclpy.init()
    node = TimeMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
