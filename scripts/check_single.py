#!/usr/bin/env python3
"""로봇 한 대의 기본 동작 점검: 센서 수신, 전진 주행, 팔 궤적 추종.

사용: python3 scripts/check_single.py [robot_1]
시뮬레이션(scripts/sim_single.sh)이 떠 있는 상태에서 실행한다.
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
              'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
STOW = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]


class Check(Node):
    def __init__(self, ns):
        super().__init__('check_single', namespace=ns)
        self.odom = None
        self.joints = {}
        self.scans = {0: None, 1: None}
        self.create_subscription(Odometry, 'platform/odom', self._odom, 10)
        self.create_subscription(JointState, 'platform/joint_states', self._js, 10)
        for i in (0, 1):
            self.create_subscription(LaserScan, f'sensors/lidar2d_{i}/scan',
                                     lambda m, i=i: self.scans.__setitem__(i, m),
                                     qos_profile_sensor_data)
        self.cmd = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.arm = ActionClient(self, FollowJointTrajectory,
                                'arm_0_joint_trajectory_controller/follow_joint_trajectory')

    def _odom(self, m):
        self.odom = m

    def _js(self, m):
        self.joints.update(zip(m.name, m.position))

    def spin_for(self, sec, fn=None):
        end = time.time() + sec
        while time.time() < end:
            if fn:
                fn()
            rclpy.spin_once(self, timeout_sec=0.05)

    def now_sim(self):
        return self.get_clock().now().nanoseconds / 1e9


def main():
    ns = sys.argv[1] if len(sys.argv) > 1 else 'robot_1'
    rclpy.init()
    n = Check(ns)
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    ok = True

    n.spin_for(4.0)
    arm_names = [j for j in n.joints if any(a in j for a in ARM_JOINTS)]
    print(f'[센서] odom={"수신" if n.odom else "없음"}, 관절 {len(n.joints)}개(팔 {len(arm_names)}개)')
    for i, s in n.scans.items():
        if s is None:
            print(f'[센서] lidar2d_{i}: 없음'); ok = False
        else:
            fin = [r for r in s.ranges if math.isfinite(r)]
            print(f'[센서] lidar2d_{i}: 광선 {len(s.ranges)}개, 각도 {s.angle_min:.2f}~{s.angle_max:.2f} rad, 유한값 {len(fin)}개')
    has_arm = len(arm_names) == 6      # 운송 로봇은 팔이 없다
    if not n.odom or len(arm_names) not in (0, 6):
        print('기본 입력이 없어 중단'); rclpy.shutdown(); sys.exit(1)

    # 전진 0.3 m/s를 sim time 4초 동안
    x0, y0 = n.odom.pose.pose.position.x, n.odom.pose.pose.position.y
    t0 = n.now_sim()

    def drive():
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.twist.linear.x = 0.3
        n.cmd.publish(m)
    while n.now_sim() - t0 < 4.0:
        n.spin_for(0.05, drive)
    n.spin_for(5.0)  # 명령 만료·감속이 끝날 때까지 대기
    p = n.odom.pose.pose.position
    dist = math.hypot(p.x - x0, p.y - y0)
    v = n.odom.twist.twist.linear.x
    print(f'[주행] 0.3 m/s × 4 s → odom 이동 {dist:.3f} m (기대 약 1.2), 정지 후 속도 {v:.3f} m/s')
    ok &= 0.8 < dist < 1.5 and abs(v) < 0.02

    if not has_arm:
        print('[팔] 없음(운송 로봇) — 건너뜀')
        print('종합:', '통과' if ok else '실패')
        rclpy.shutdown()
        sys.exit(0 if ok else 1)

    # 팔: 접은 자세로 이동
    pan = next(a for a in arm_names if 'shoulder_pan_joint' in a)
    prefix = pan[:pan.index('shoulder_pan_joint')]
    names = [prefix + j for j in ARM_JOINTS]
    before = [n.joints[j] for j in names]
    if not n.arm.wait_for_server(timeout_sec=10.0):
        print('[팔] 궤적 액션 서버 없음'); ok = False
    else:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        # 이미 접은 자세면 차이가 보이도록 어깨를 0.5 rad 돌린 자세를 목표로 한다
        target = list(STOW)
        if max(abs(a - b) for a, b in zip(before, STOW)) < 0.1:
            target[0] = 0.5
        goal.trajectory.points = [JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=5))]
        fut = n.arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            print('[팔] 목표 거절'); ok = False
        else:
            rf = gh.get_result_async()
            rclpy.spin_until_future_complete(n, rf, timeout_sec=60.0)
            n.spin_for(3.0)  # 궤적 종료 뒤 안착 대기
            after = [n.joints[j] for j in names]
            err = max(abs(a - b) for a, b in zip(after, target))
            code = rf.result().result.error_code if rf.result() else 'timeout'
            print(f'[팔] 관절 이름 접두사 "{prefix}", 시작 {[round(b, 2) for b in before]}')
            print(f'[팔] 결과 코드 {code}, 도달 {[round(a, 2) for a in after]}, 최대 오차 {err:.4f} rad')
            ok &= code == 0 and err < 0.05

    print('종합:', '통과' if ok else '실패')
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
