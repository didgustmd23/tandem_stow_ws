#!/usr/bin/env python3
"""제어 평면 인증 점검(scripts/check_control_auth.py)이 따로 띄우는 작은 프로세스. 보안 설정(환경 변수)은 띄우는 쪽이 정한다.

  python3 scripts/control_probe.py drive <토픽> <초>          # 회전 명령(TwistStamped, 0.5 rad/s)을 10 Hz로 낸다
  python3 scripts/control_probe.py spoof <종류> <로봇> <초>   # 표시(spoof)를 붙인 거짓 메시지를 10 Hz로 낸다
      종류: actuation(정지 확인), load(적재), time(시간 유효성), amcl(위치), battery(잔량), receipt(입고)
종료 코드: 참여자·발행자를 만들지 못하면(권한 없음 등) 3, 그 밖 0.
"""
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from sensor_msgs.msg import BatteryState
from ts_interfaces.msg import ActuationState, LoadState, ReceiptEvent, TimeValidity

MARK = 'spoof'          # 점검이 받은 메시지에서 거짓을 가려내는 표시
MARK_NUM = 77.0


def spoof_message(kind, robot):
    if kind == 'actuation':
        return f'/{robot}/actuation_state', ActuationState(robot_id=MARK, motion=ActuationState.MOTION_STOPPED)
    if kind == 'load':
        return f'/{robot}/load_state', LoadState(robot_id=MARK, slot_states=[LoadState.SLOT_EMPTY] * 3,
                                                 slot_object_ids=['', '', ''], slot_range_m=[1.0, 1.0, 1.0])
    if kind == 'time':
        return '/fleet/time_validity', TimeValidity(state=TimeValidity.STATE_VALID, rtf=MARK_NUM)
    if kind == 'amcl':
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x = MARK_NUM
        m.pose.pose.orientation.w = 1.0
        return f'/{robot}/amcl_pose', m
    if kind == 'battery':
        return f'/{robot}/battery_state', BatteryState(voltage=MARK_NUM, percentage=1.0, serial_number=MARK)
    if kind == 'receipt':
        return '/inbound/receipts', ReceiptEvent(receipt_event_id=f'{MARK}-receipt', object_id=f'{MARK}_box', station_id='IB-01')
    raise SystemExit(f'모르는 종류: {kind}')


def main(argv):
    try:
        rclpy.init()
        node = rclpy.create_node('control_probe')
    except Exception as e:                       # 권한·서명 문제로 참여자를 만들지 못했다
        print(f'INIT_FAILED {type(e).__name__}: {e}', flush=True)
        return 3
    try:
        if argv[0] == 'drive':
            topic, secs, msg_type, msg = argv[1], float(argv[2]), TwistStamped, None
        else:
            topic, msg = spoof_message(argv[1], argv[2])
            secs, msg_type = float(argv[3]), type(msg)
        try:
            pub = node.create_publisher(msg_type, topic, 10)
        except Exception as e:
            print(f'PUB_FAILED {type(e).__name__}: {e}', flush=True)
            return 3
        time.sleep(1.5)                          # 디스커버리
        end = time.time() + secs
        n = 0
        while time.time() < end:
            if msg is None:
                m = TwistStamped()
                m.header.stamp = node.get_clock().now().to_msg()
                m.twist.angular.z = 0.5
                pub.publish(m)
            else:
                if hasattr(msg, 'stamp'):
                    msg.stamp = node.get_clock().now().to_msg()
                elif hasattr(msg, 'header'):
                    msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
            n += 1
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f'PUBLISHED {n}', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
