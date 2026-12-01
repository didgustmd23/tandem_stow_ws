#!/usr/bin/env python3
"""Fleet 기본 부하·분리 측정(설계 13.2절 P2). scripts/fleet_load.sh가 시뮬레이션을 띄운 뒤 부른다.

  1. 대기 측정(--idle 초): 실시간 배율(RTF, /clock), 로봇별 토픽 주기(오도메트리, 관절 상태, 라이다, 카메라, 구동 상태),
     상태 만료(구동 상태가 1초 넘게 끊긴 횟수), 로봇별 TF 프레임이 자기 이름 공간에만 있는지
  2. 개별 주행: 한 대씩 제자리 회전 명령(구동 게이트 입력 cmd_vel_request)을 2초 낸 뒤 구동 잠금(정지 요청)을 건다.
     정지 요청부터 실제 정지(구동 게이트가 낸 motion=STOPPED, 오도메트리 각속도 0.02 rad/s 미만)까지 걸린 벽시계 시간과
     그동안 다른 로봇이 움직였는지(명령 분리)를 잰다. 잠금은 끝나면 푼다.
결과는 한 줄짜리 JSON으로 표준 출력에 낸다(사람이 읽는 요약은 fleet_load.sh가 만든다).
사용: fleet_probe.py --robots robot_1 robot_2 [--idle 60] [--drive]
"""
import argparse
import json
import os
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState, LaserScan
from tf2_msgs.msg import TFMessage
from ts_interfaces.msg import ActuationState
from ts_interfaces.srv import SetDriveLock


class Probe(Node):
    def __init__(self, robots):
        super().__init__('fleet_probe')
        self.robots = robots
        self.lock = threading.Lock()
        self.counts = {r: {} for r in robots}
        self.clock = []                                  # (벽시계, 시뮬레이션 시각)
        self.motion = {}                                 # 로봇 -> (motion, 벽시계)
        self.gaps = {r: 0 for r in robots}               # 구동 상태가 1초 넘게 끊긴 횟수
        self.yaw_rate = {r: 0.0 for r in robots}
        self.max_other = {r: 0.0 for r in robots}
        self.frames = {r: set() for r in robots}
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        for r in robots:
            self.sub(r, 'odom', Odometry, f'/{r}/platform/odom/filtered')
            self.sub(r, 'joint_states', JointState, f'/{r}/platform/joint_states')
            self.sub(r, 'lidar', LaserScan, f'/{r}/sensors/lidar2d_0/scan')
            self.sub(r, 'camera_0', Image, f'/{r}/sensors/camera_0/color/image')
            self.create_subscription(ActuationState, f'/{r}/actuation_state', lambda m, r=r: self.on_act(r, m), 10)
            self.create_subscription(TFMessage, f'/{r}/tf', lambda m, r=r: self.on_tf(r, m), 50)
        self.lock_cli = {r: self.create_client(SetDriveLock, f'/{r}/set_drive_lock') for r in robots}
        self.cmd_pub = {r: self.create_publisher(TwistStamped, f'/{r}/cmd_vel_request', 10) for r in robots}

    def sub(self, r, key, typ, topic):
        def cb(msg, r=r, key=key):
            with self.lock:
                self.counts[r][key] = self.counts[r].get(key, 0) + 1
                if key == 'odom':
                    self.yaw_rate[r] = abs(msg.twist.twist.angular.z)
        self.create_subscription(typ, topic, cb, qos_profile_sensor_data)

    def on_clock(self, msg):
        with self.lock:
            self.clock.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9))

    def on_act(self, r, msg):
        now = time.monotonic()
        with self.lock:
            prev = self.motion.get(r)
            if prev and now - prev[1] > 1.0:
                self.gaps[r] += 1
            self.motion[r] = (msg.motion, now)
            self.counts[r]['actuation'] = self.counts[r].get('actuation', 0) + 1

    def on_tf(self, r, msg):
        with self.lock:
            for t in msg.transforms:
                self.frames[r].add(t.child_frame_id)

    def reset(self):
        with self.lock:
            self.counts = {r: {} for r in self.robots}
            self.clock = []
            self.gaps = {r: 0 for r in self.robots}

    def idle(self, seconds):
        self.reset()
        t0 = time.monotonic()
        time.sleep(seconds)
        dt = time.monotonic() - t0
        with self.lock:
            rates = {r: {k: round(v / dt, 2) for k, v in c.items()} for r, c in self.counts.items()}
            clock = list(self.clock)
            gaps = dict(self.gaps)
            frames = {r: sorted(f) for r, f in self.frames.items()}
        rtf = None
        if len(clock) > 2:
            rtf = round((clock[-1][1] - clock[0][1]) / (clock[-1][0] - clock[0][0]), 3)
        # 프레임 분리: 다른 로봇의 TF 토픽에 같은 이름의 움직이는 프레임이 있어도(같은 모델이라 링크 이름은 같다)
        # 토픽이 로봇별로 나뉘어 있으면 섞이지 않는다. 다른 로봇의 이름이 들어간 프레임이 있는지만 본다
        leaks = {r: [f for f in fs if any(o in f for o in self.robots if o != r)] for r, fs in frames.items()}
        return dict(seconds=round(dt, 1), rtf=rtf, rates=rates, actuation_gaps=gaps,
                    tf_frames={r: len(f) for r, f in frames.items()}, tf_foreign_frames=leaks)

    def call_lock(self, r, locked):
        cli = self.lock_cli[r]
        if not cli.wait_for_service(timeout_sec=5.0):
            return False
        fut = cli.call_async(SetDriveLock.Request(holder='fleet_probe', locked=locked))
        end = time.monotonic() + 5.0
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.done() and fut.result().accepted

    def drive(self, r, seconds=2.0, w=0.5):
        """한 대만 제자리 회전시킨 뒤 정지 요청(구동 잠금). 결과: 정지까지 걸린 시간, 다른 로봇의 최대 각속도."""
        with self.lock:
            self.max_other = {o: 0.0 for o in self.robots}
        t_end = time.monotonic() + seconds
        moved = False
        while time.monotonic() < t_end:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.angular.z = w
            self.cmd_pub[r].publish(msg)
            with self.lock:
                moved = moved or self.yaw_rate[r] > 0.1
                for o in self.robots:
                    if o != r:
                        self.max_other[o] = max(self.max_other[o], self.yaw_rate[o])
            time.sleep(0.05)
        t_req = time.monotonic()
        ok = self.call_lock(r, True)
        stop_s = None
        end = t_req + 10.0
        while time.monotonic() < end:
            # 정지 요청 뒤에도 명령은 계속 낸다(게이트가 막는지 본다)
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.twist.angular.z = w
            self.cmd_pub[r].publish(msg)
            with self.lock:
                m = self.motion.get(r)
                if m and m[0] == ActuationState.MOTION_STOPPED and m[1] > t_req and self.yaw_rate[r] < 0.02:
                    stop_s = round(time.monotonic() - t_req, 2)
                    break
            time.sleep(0.02)
        self.call_lock(r, False)
        with self.lock:
            others = {o: round(v, 3) for o, v in self.max_other.items() if o != r}
        return dict(robot=r, moved=moved, lock_accepted=ok, stop_s=stop_s, other_max_yaw_rate=others)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--robots', nargs='+', required=True)
    ap.add_argument('--idle', type=float, default=60.0)
    ap.add_argument('--drive', action='store_true')
    args = ap.parse_args()
    rclpy.init()
    node = Probe(args.robots)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    time.sleep(5.0)                                       # 구독이 붙을 시간
    result = dict(robots=args.robots, idle=node.idle(args.idle))
    if args.drive:
        result['drive'] = []
        for r in args.robots:
            result['drive'].append(node.drive(r))
            time.sleep(2.0)
    print(json.dumps(result, ensure_ascii=False), flush=True)
    # 회전 중인 스핀 스레드가 있는 채로 노드를 지우면 종료 중에 abort가 났다(결과는 이미 냈다): 정리 없이 끝낸다
    os._exit(0)


if __name__ == '__main__':
    main()
