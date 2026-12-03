"""Isaac Sim 로봇의 팔·집게 제어기 자리를 맡는 중계 노드(WSL에서 돈다).

가제보에서는 ros2_control(gz_ros2_control)이, 실제 로봇에서는 UR·Robotiq 드라이버가 아래 두 Action을 낸다. MoveIt과 조작
서버(ts_manipulation)는 이 이름만 알면 되므로, Isaac에서도 같은 이름·같은 동작으로 내어 위쪽을 그대로 쓴다.
  <ns>/arm_0_joint_trajectory_controller/follow_joint_trajectory  (control_msgs/FollowJointTrajectory)
  <ns>/arm_0_gripper_controller/gripper_cmd                       (control_msgs/GripperCommand)
Isaac 쪽(isaac/run_robot.py)과는 토픽 두 개로만 주고받는다.
  냄    <ns>/isaac/joint_commands  (sensor_msgs/JointState: 관절 이름·목표 위치·목표 속도)
  받음  <ns>/platform/joint_states (Isaac이 내는 실제 관절 상태)

동작은 control.yaml의 제어기 설정을 따른다.
  팔: 궤적을 100 Hz로 보간(점에 속도가 있으면 3차 에르미트, 없으면 직선)해 위치·속도 목표로 보낸다. goal_time 0,
      stopped_velocity_tolerance 0이라 원래 제어기는 궤적 시간이 끝나면 성공으로 끝낸다. 여기서는 끝난 뒤 최대 1초 동안
      실제 관절이 목표의 0.01 rad(MoveIt allowed_start_tolerance) 안으로 들어오기를 기다리고, 그래도 벗어나 있으면 기록만
      남기고 성공으로 끝낸다(원래 제어기와 같은 판정). 새 Goal이 오면 하던 궤적을 그만두고 새것을 따른다.
  집게: finger_joint 목표를 0~0.7 rad로 자르고 1 rad/s로 옮겨 간다. 목표에 0.01 rad 안으로 들어오면 reached_goal,
        0.3초 동안 3 mm도 못 나갔는데 목표에 못 미치면(물체를 물었다) stalled로 끝낸다. GripperActionController와 같은 결과 형식이다.

사용: python3 isaac/arm_bridge.py --ros-args -r __ns:=/robot_1 -p use_sim_time:=true
"""
import math
import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory, GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM = ['arm_0_shoulder_pan_joint', 'arm_0_shoulder_lift_joint', 'arm_0_elbow_joint',
       'arm_0_wrist_1_joint', 'arm_0_wrist_2_joint', 'arm_0_wrist_3_joint']
FINGER = 'arm_0_gripper_finger_joint'
GRIP_MAX, GRIP_SPEED = 0.7, 1.0
# 물체에 막혀 멎으면 목표를 실제 위치보다 이만큼(rad) 더 닫힌 쪽으로 옮겨 계속 조인다. 위치 구동(0.1 N·m/도)이라 목표와 실제의
# 차이가 무는 힘인데, 상자 폭에 맞춘 목표(0.213)와 멎은 위치(0.170)의 차이는 2.5도(약 0.25 N·m)뿐이었다. 그 힘으로는 놓기 전
# 관측 자세로 팔을 크게 돌릴 때 상자가 빠져 조작 로봇 뒤 바닥에 떨어졌다(2026-12-03). 실제 Robotiq도 설정한 힘으로 계속 문다
GRIP_SQUEEZE = 0.15
RATE = 100.0
SETTLE_TOL, SETTLE_S = 0.01, 1.0


def hermite(t, t0, t1, p0, p1, v0, v1):
    h = t1 - t0
    if h <= 1e-9:
        return p1, np.zeros_like(p1)
    s = (t - t0) / h
    h00, h10, h01, h11 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s, -2 * s**3 + 3 * s**2, s**3 - s**2
    p = h00 * p0 + h10 * h * v0 + h01 * p1 + h11 * h * v1
    d00, d10, d01, d11 = 6 * s**2 - 6 * s, 3 * s**2 - 4 * s + 1, -6 * s**2 + 6 * s, 3 * s**2 - 2 * s
    v = (d00 * p0 + d01 * p1) / h + d10 * v0 + d11 * v1
    return p, v


class ArmBridge(Node):
    def __init__(self):
        super().__init__('isaac_arm_bridge')
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.q, self.dq, self.stamp = {}, {}, 0.0
        self.arm_target = None            # 마지막으로 보낸 팔 목표(위치)
        self.grip_target = None
        self.arm_gen = 0                  # 새 궤적이 오면 늘린다(하던 궤적은 이 값이 바뀐 것을 보고 그만둔다)
        self.pub = self.create_publisher(JointState, 'isaac/joint_commands', 10)
        self.create_subscription(JointState, 'platform/joint_states', self.on_js, 20, callback_group=cb)
        ActionServer(self, FollowJointTrajectory, 'arm_0_joint_trajectory_controller/follow_joint_trajectory',
                     execute_callback=self.run_traj, goal_callback=self.check_traj,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        ActionServer(self, GripperCommand, 'arm_0_gripper_controller/gripper_cmd',
                     execute_callback=self.run_grip, goal_callback=lambda _: GoalResponse.ACCEPT,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.create_timer(0.5, self.hold, callback_group=cb)
        self.get_logger().info('Isaac 팔·집게 중계 시작: 팔 궤적·집게 Action → isaac/joint_commands')

    # ── 공통 ─────────────────────────────────────────────────────────
    def on_js(self, m):
        with self.lock:
            for i, n in enumerate(m.name):
                if i < len(m.position):
                    self.q[n] = m.position[i]
                if i < len(m.velocity):
                    self.dq[n] = m.velocity[i]
            self.stamp = time.monotonic()

    def actual(self, names):
        with self.lock:
            return np.array([self.q.get(n, math.nan) for n in names])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send(self, names, pos, vel=None):
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = list(names)
        m.position = [float(x) for x in pos]
        m.velocity = [float(x) for x in (vel if vel is not None else np.zeros(len(pos)))]
        self.pub.publish(m)

    def sleep_sim(self, dt):
        """시뮬레이션 시계로 dt초 기다린다(시계가 멈추면 벽시계 5배까지만)."""
        t_end, w_end = self.now() + dt, time.monotonic() + dt * 5
        while self.now() < t_end and time.monotonic() < w_end and rclpy.ok():
            time.sleep(0.002)

    def hold(self):
        """마지막 목표를 0.5초마다 다시 보낸다(Isaac이 나중에 뜨거나 메시지 하나를 잃어도 목표가 맞춰진다)."""
        with self.lock:
            arm, grip = self.arm_target, self.grip_target
        if arm is not None:
            self.send(ARM, arm)
        if grip is not None:
            self.send([FINGER], [grip])

    # ── 팔 궤적 ──────────────────────────────────────────────────────
    def check_traj(self, goal):
        names = list(goal.trajectory.joint_names)
        if sorted(names) != sorted(ARM) or not goal.trajectory.points:
            self.get_logger().warn(f'궤적 거절: 관절 {names}, 점 {len(goal.trajectory.points)}개')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def run_traj(self, gh):
        tr = gh.request.trajectory
        order = [list(tr.joint_names).index(n) for n in ARM]
        ts = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in tr.points])
        P = np.array([[p.positions[i] for i in order] for p in tr.points])
        V = np.array([[p.velocities[i] for i in order] if len(p.velocities) == len(order) else [math.nan] * 6
                      for p in tr.points])
        q0 = self.actual(ARM)
        if not np.all(np.isfinite(q0)):
            self.get_logger().error('팔 관절 상태를 아직 받지 못해 궤적을 실행하지 않음')
            gh.abort()
            return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.INVALID_JOINTS,
                                                error_string='no joint state')
        if ts[0] > 1e-6:                                     # 첫 점이 0초가 아니면 지금 자세에서 출발한다
            ts, P = np.concatenate([[0.0], ts]), np.vstack([q0, P])
            V = np.vstack([np.zeros(6), V])
        has_v = np.all(np.isfinite(V))
        with self.lock:
            self.arm_gen += 1
            gen = self.arm_gen
        t_start = self.now()
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = ARM
        k = 0
        while rclpy.ok():
            if gh.is_cancel_requested:
                self.stop_arm()
                gh.canceled()
                return FollowJointTrajectory.Result(error_string='canceled')
            if self.arm_gen != gen:                          # 새 궤적이 들어왔다
                gh.abort()
                return FollowJointTrajectory.Result(error_string='preempted')
            t = self.now() - t_start
            if t >= ts[-1]:
                break
            while k + 1 < len(ts) - 1 and t >= ts[k + 1]:
                k += 1
            if has_v:
                p, v = hermite(t, ts[k], ts[k + 1], P[k], P[k + 1], V[k], V[k + 1])
            else:
                s = (t - ts[k]) / max(ts[k + 1] - ts[k], 1e-9)
                p, v = P[k] + s * (P[k + 1] - P[k]), (P[k + 1] - P[k]) / max(ts[k + 1] - ts[k], 1e-9)
            with self.lock:
                self.arm_target = p
            self.send(ARM, p, v)
            fb.desired.positions = [float(x) for x in p]
            fb.actual.positions = [float(x) for x in self.actual(ARM)]
            gh.publish_feedback(fb)
            self.sleep_sim(1.0 / RATE)
        with self.lock:
            self.arm_target = P[-1]
        self.send(ARM, P[-1])
        t_end = self.now()
        err = np.inf
        while self.now() - t_end < SETTLE_S and rclpy.ok():  # 실제 관절이 끝점에 들어오기를 잠깐 기다린다
            err = float(np.max(np.abs(self.actual(ARM) - P[-1])))
            if err < SETTLE_TOL:
                break
            self.sleep_sim(0.02)
        if err >= SETTLE_TOL:
            self.get_logger().warn(f'궤적 끝 오차 {err:.4f} rad (허용 {SETTLE_TOL})')
        gh.succeed()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)

    def stop_arm(self):
        q = self.actual(ARM)
        if np.all(np.isfinite(q)):
            with self.lock:
                self.arm_target = q
            self.send(ARM, q)

    # ── 집게 ─────────────────────────────────────────────────────────
    def run_grip(self, gh):
        goal = float(np.clip(gh.request.command.position, 0.0, GRIP_MAX))
        res = GripperCommand.Result()
        g = self.actual([FINGER])[0]
        if not math.isfinite(g):
            gh.abort()
            return res
        cmd, t_last, t0 = g, self.now(), self.now()
        hist = []                                            # (시각, 손가락 위치): 멎음 판정용
        while rclpy.ok():
            if gh.is_cancel_requested:
                gh.canceled()
                break
            now = self.now()
            step = GRIP_SPEED * max(now - t_last, 0.0)
            t_last = now
            cmd = goal if abs(goal - cmd) <= step else cmd + math.copysign(step, goal - cmd)
            with self.lock:
                self.grip_target = cmd
            self.send([FINGER], [cmd])
            q = self.actual([FINGER])[0]
            res.position, res.effort = float(q), 0.0
            if abs(q - goal) < 0.01:
                res.reached_goal = True
                break
            # 목표 명령은 다 냈는데 손가락이 0.3초 동안 3 mm도 못 나갔다 = 물체를 물었다. 예전에는 순간 속도(< 0.02)로
            # 판정했는데, 상자를 미는 손가락이 미세하게 떨려 속도 조건을 못 채웠다. 그래서 시간 초과(시뮬레이션 8초, 배속 0.38에서
            # 실제 21초)까지 끌다가 조작 서버가 먼저 포기했다(집게 닫기 실패, 실제로는 상자를 물고 있음, 2026-12-03)
            hist.append((now, q))
            while hist and now - hist[0][0] > 0.3:
                hist.pop(0)
            if cmd == goal and now - t0 > 0.6 and len(hist) > 2 and now - hist[0][0] > 0.25                     and max(h[1] for h in hist) - min(h[1] for h in hist) < 0.003:
                res.stalled = True
                with self.lock:
                    self.grip_target = min(q + GRIP_SQUEEZE, GRIP_MAX)
                self.send([FINGER], [self.grip_target])
                break
            if now - t0 > 8.0:
                self.get_logger().warn(f'집게 시간 초과: 목표 {goal:.3f}, 실제 {q:.3f}')
                break
            fb = GripperCommand.Feedback(position=float(q), effort=0.0, stalled=False, reached_goal=False)
            gh.publish_feedback(fb)
            self.sleep_sim(1.0 / RATE)
        if not gh.is_cancel_requested:
            gh.succeed()
        self.get_logger().info(f'집게 {goal:.3f} → 실제 {res.position:.3f} (도달 {res.reached_goal}, 멎음 {res.stalled})')
        return res


def main():
    rclpy.init()
    node = ArmBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
