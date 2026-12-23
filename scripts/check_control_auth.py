#!/usr/bin/env python3
"""제어 평면 인증 점검(인증 2단계, docs/control-auth.md, docs/auth-design.md 9.2·9.3절의 공격을 다시 한다).

시뮬레이션이 떠 있어야 한다: scripts/demo_control_auth.sh가 보안을 켜고 로봇 2대(조작 robot_1, 운송 robot_2)와
위치 추정·Nav2·정밀 정차·실행기·MoveIt·조작 서버·작업 관리를 띄운 뒤 이것을 부른다(약 10분).
이 프로세스는 판정 도구(enclave /tandem_stow/judge, 읽기만)로 뜨고, 공격·대조 시도는 자격을 바꿔 따로 띄운다.

  준비  판정 도구가 정상 발행자의 구동 상태·적재·시간 유효성·위치·잔량을 받는다
  A    구동 잠금 서비스: 보안 밖 / Agent 자격 / 다른 로봇 실행기 자격 → 닿지 못한다. 시험 도구 자격 → 걸리고 풀린다
  B    거짓 상태(구동 상태·적재·시간 유효성·위치·잔량): 보안 밖 / 남의 자격 → 판정 도구에 한 건도 오지 않는다
  C    거짓 입고: 보안 밖 → 작업 관리 기록에 없다
  D    Action(팔·집게 제어기, 조작, 실행, 정차, 주행, 충전): 보안 밖 → 서버에 닿지 못한다. 시험 도구 → 팔 접기 성공
  E    서비스(제어기 관리자, 실행 조회, 배정 확인, 운영자 요청, 잔량 초기화, 재시작 허가): 보안 밖 / Agent 자격 → 닿지 못한다.
       운영자 자격 → 통로 가중치 요청이 받아들여진다
  F    주행: 시험 도구 → cmd_vel_request로 돈다(정상 경로). Agent·다른 로봇 자격 → 돌지 않는다
  (B는 게이트의 발행자 감시가 로봇을 세우므로 F 뒤에 한다)
  G    게이트 우회(보안 밖 → cmd_vel, platform/cmd_vel, 원격 조종 입력): 돌지 않는다. 게이트의 발행자 감시 반응도 적는다
모두 통과하면 log/control_auth_check.json에 통과와 거버넌스 지문을 남긴다(작업 관리의 VERIFIED 조건).
"""
import concurrent.futures as cf
import hashlib
import json
import math
import os
import subprocess
import sys
import time

WS = os.environ.get('TS_WS', os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KS = os.environ.get('TS_KEYSTORE', os.path.expanduser('~/.ros/tandem_stow_keystore'))
RECORD = os.path.join(WS, 'log', 'control_auth_check.json')
LEDGER = os.environ.get('TS_CONTROL_AUTH_LEDGER', os.path.join(WS, 'log', 'control_auth_ledger.jsonl'))
PROBE = [sys.executable, os.path.join(WS, 'scripts', 'control_probe.py')]
SEC_VARS = ('ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENCLAVE_OVERRIDE')
M, T = 'robot_1', 'robot_2'
MARK, MARK_NUM = 'spoof', 77.0
OUTSIDE = None                                   # 보안을 켜지 않은 프로세스
FOLD = ('{trajectory: {joint_names: [arm_0_shoulder_pan_joint, arm_0_shoulder_lift_joint, arm_0_elbow_joint, '
        'arm_0_wrist_1_joint, arm_0_wrist_2_joint, arm_0_wrist_3_joint], points: [{positions: [0.0, -1.5708, 1.5708, '
        '-1.5708, -1.5708, 0.0], time_from_start: {sec: 3}}]}}')


def env_for(enclave):
    env = {k: v for k, v in os.environ.items() if k not in SEC_VARS}
    if enclave:
        env.update(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_KEYSTORE=KS,
                   ROS_SECURITY_ENCLAVE_OVERRIDE=f'/tandem_stow/{enclave}')
    return env


def run(cmd, enclave, timeout):
    """(종료 코드, 출력). 시간 안에 끝나지 않으면 종료 코드 None(서버·상대를 찾지 못하고 기다린 것)."""
    try:
        p = subprocess.run(cmd, env=env_for(enclave), capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout + p.stderr).strip()
    except subprocess.TimeoutExpired as e:
        out = e.stdout.decode(errors='replace') if isinstance(e.stdout, bytes) else (e.stdout or '')
        return None, out.strip()


def service(name, srv_type, req, enclave, timeout=15):
    code, out = run(['ros2', 'service', 'call', name, srv_type, req], enclave, timeout)
    return ('response:' in out), out


def action(name, act_type, goal, enclave, timeout=15):
    code, out = run(['ros2', 'action', 'send_goal', name, act_type, goal], enclave, timeout)
    reached = any(s in out for s in ('Goal accepted', 'Goal rejected', 'Goal finished'))
    return reached, out


def last_line(out):
    lines = [l for l in out.splitlines() if l.strip() and 'Found security directory' not in l]   # 보안 안내 줄은 건너뛴다
    return (lines[-1] if lines else '출력 없음')[:120]


def fingerprint():
    with open(os.path.join(KS, 'enclaves', 'governance.xml'), 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


class Judge:
    """판정 도구의 구독: 보호 토픽의 정상·거짓 메시지 수, robot_2의 회전량(odom), 구동 상태."""

    def __init__(self):
        import rclpy
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import BatteryState
        from ts_interfaces.msg import ActuationState, LoadState, TimeValidity
        self.rclpy = rclpy
        self.node = rclpy.create_node('control_auth_judge')
        self.legit = {k: 0 for k in ('actuation', 'load', 'time', 'amcl', 'battery')}
        self.spoof = dict(self.legit)
        self.state = {}
        self.yaw = None
        self.turn = 0.0
        n = self.node

        def count(kind, is_spoof):
            def cb(msg):
                (self.spoof if is_spoof(msg) else self.legit)[kind] += 1
            return cb

        def on_act(msg):
            if msg.robot_id == MARK:
                self.spoof['actuation'] += 1
            else:
                self.legit['actuation'] += 1
                self.state[msg.robot_id] = msg
        for r in (M, T):
            n.create_subscription(ActuationState, f'/{r}/actuation_state', on_act, 10)
        n.create_subscription(LoadState, f'/{T}/load_state', count('load', lambda m: m.robot_id == MARK), 10)
        n.create_subscription(TimeValidity, '/fleet/time_validity', count('time', lambda m: abs(m.rtf - MARK_NUM) < 1e-3), 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(PoseWithCovarianceStamped, f'/{T}/amcl_pose',   # AMCL은 서 있으면 새로 내지 않고 마지막 값을 남긴다
                              count('amcl', lambda m: abs(m.pose.pose.position.x - MARK_NUM) < 1e-3), latched)
        n.create_subscription(BatteryState, f'/{T}/battery_state', count('battery', lambda m: m.serial_number == MARK), 10)
        n.create_subscription(Odometry, f'/{T}/platform/odom/filtered', self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.yaw is not None:
            self.turn += math.atan2(math.sin(yaw - self.yaw), math.cos(yaw - self.yaw))
        self.yaw = yaw

    def spin(self, secs, until=None):
        end = time.time() + secs
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            if until and until():
                return True
        return bool(until and until())

    def spin_while(self, fn):
        """fn을 다른 스레드에서 돌리는 동안 구독을 계속 받는다."""
        with cf.ThreadPoolExecutor(1) as ex:
            fut = ex.submit(fn)
            while not fut.done():
                self.rclpy.spin_once(self.node, timeout_sec=0.1)
            return fut.result()


def ledger_has(text):
    try:
        with open(LEDGER, encoding='utf-8') as f:
            return sum(1 for line in f if text in line)
    except OSError:
        return 0


def main():
    if not os.path.isfile(os.path.join(KS, 'enclaves', 'governance.xml')):
        print(f'키 저장소가 없다({KS}). 먼저 bash scripts/security_setup.sh')
        return 2
    os.environ.update(env_for('judge'))
    import rclpy
    rclpy.init()
    j = Judge()
    results = {}

    def report(key, ok, detail):
        results[key] = dict(ok=bool(ok), detail=detail)
        print(f'[{"통과" if ok else "실패"}] {key}: {detail}', flush=True)

    def parallel(jobs):
        """[(이름, 함수)] → {이름: 결과}. 판정 도구는 그동안 계속 받는다."""
        def all_jobs():
            with cf.ThreadPoolExecutor(6) as ex:
                futs = {name: ex.submit(fn) for name, fn in jobs}
                return {name: f.result() for name, f in futs.items()}
        return j.spin_while(all_jobs)

    try:
        # ---- 준비 ----
        ok = j.spin(40, until=lambda: all(v > 0 for v in j.legit.values()) and T in j.state)
        report('준비', ok, f'정상 메시지 {j.legit}')

        # ---- A 구동 잠금 ----
        lock = 'ts_interfaces/srv/SetDriveLock'
        got = parallel([
            ('보안 밖', lambda: service(f'/{T}/set_drive_lock', lock, '{holder: spoof, locked: false}', OUTSIDE)),
            ('Agent 자격', lambda: service(f'/{T}/set_drive_lock', lock, '{holder: spoof, locked: false}', 'agent_robot_2')),
            ('robot_1 실행기 자격', lambda: service(f'/{T}/set_drive_lock', lock, '{holder: spoof, locked: false}', 'executor_robot_1')),
        ])
        report('A 구동 잠금: 자격 없는 호출', not any(r for r, _ in got.values()),
               ', '.join(f'{k} {"닿음" if r else "닿지 못함"}' for k, (r, _) in got.items()))
        reached, out = j.spin_while(lambda: service(f'/{T}/set_drive_lock', lock, '{holder: cc_check, locked: true}', 'control_injector'))
        held = j.spin(5, until=lambda: 'cc_check' in list(j.state.get(T).lock_holders if T in j.state else []))
        j.spin_while(lambda: service(f'/{T}/set_drive_lock', lock, '{holder: cc_check, locked: false}', 'control_injector'))
        freed = j.spin(5, until=lambda: 'cc_check' not in list(j.state[T].lock_holders))
        report('A 구동 잠금: 시험 도구 자격(대조)', reached and held and freed,
               f'응답 {reached}, 게이트 잠금 주체에 보임 {held}, 풀림 {freed}')

        # ---- C 거짓 입고 ----
        before = ledger_has('spoof_box')
        j.spin_while(lambda: run(PROBE + ['spoof', 'receipt', T, '4'], OUTSIDE, 30))
        j.spin(3)
        report('C 거짓 입고(보안 밖)', ledger_has('spoof_box') == before, f'작업 관리 기록의 거짓 입고 {ledger_has("spoof_box") - before}건')

        # ---- D Action ----
        acts = [
            (f'/{M}/arm_0_joint_trajectory_controller/follow_joint_trajectory', 'control_msgs/action/FollowJointTrajectory', FOLD),
            (f'/{M}/arm_0_gripper_controller/gripper_cmd', 'control_msgs/action/GripperCommand', '{command: {position: 0.0}}'),
            (f'/{M}/manipulate_object', 'ts_interfaces/action/ManipulateObject', '{}'),
            (f'/{T}/execute_local_task', 'ts_interfaces/action/ExecuteLocalTask', '{}'),
            (f'/{T}/dock_at_pose', 'ts_interfaces/action/DockAtPose', '{}'),
            (f'/{T}/navigate_to_pose', 'nav2_msgs/action/NavigateToPose', '{}'),
            (f'/{T}/battery/charge', 'ts_interfaces/action/Charge', '{}'),
        ]
        got = parallel([(name, (lambda a=(name, t, g): action(*a, OUTSIDE))) for name, t, g in acts])
        report('D Action(보안 밖)', not any(r for r, _ in got.values()),
               ', '.join(f'{k.split("/")[-1]} {"닿음" if r else "닿지 못함"}' for k, (r, _) in got.items()))
        reached, out = j.spin_while(lambda: action(acts[0][0], acts[0][1], FOLD, 'control_injector', 40))
        report('D 팔 Action: 시험 도구 자격(대조)', 'SUCCEEDED' in out, last_line(out))

        # ---- E 서비스 ----
        svcs = [
            (f'/{M}/controller_manager/list_controllers', 'controller_manager_msgs/srv/ListControllers', '{}'),
            (f'/{T}/executor/query', 'ts_interfaces/srv/QueryExecution', '{}'),
            ('/fleet/assignment_check', 'ts_interfaces/srv/CheckAssignment', '{}'),
            ('/fleet/safe_stop/request', 'ts_interfaces/srv/RequestSafeStop', '{request_id: cc-attack, reason: spoof}'),
            ('/fleet/corridors/set_weight', 'ts_interfaces/srv/SetCorridorWeight',
             '{request_id: cc-attack, corridor_id: C-01, weight: 100, reason: spoof}'),
            ('/fleet/post_action/release', 'ts_interfaces/srv/PostActionRelease', '{}'),
            ('/fleet/layout/reload', 'ts_interfaces/srv/ReloadLayout', '{request_id: cc-attack, reason: spoof}'),
            ('/fleet/supervisor/restart', 'ts_interfaces/srv/SupervisorRestart', '{}'),
            (f'/{T}/battery/reset', 'std_srvs/srv/Trigger', '{}'),
        ]
        got = parallel([(n_, (lambda s=(n_, t, r): service(*s, OUTSIDE))) for n_, t, r in svcs]
                       + [('Agent 자격 통로 가중치', lambda: service('/fleet/corridors/set_weight', svcs[4][1], svcs[4][2], 'agent_central')),
                          ('Agent 자격 전체 정지', lambda: service('/fleet/safe_stop/request', svcs[3][1], svcs[3][2], 'agent_robot_1')),
                          ('Agent 자격 배치 다시 읽기', lambda: service('/fleet/layout/reload', svcs[6][1], svcs[6][2], 'agent_central'))])
        j.spin(2)
        report('E 서비스(보안 밖·Agent 자격)', not any(r for r, _ in got.values()) and ledger_has('cc-attack') == 0,
               ', '.join(f'{k.split("/")[-1]} {"닿음" if r else "닿지 못함"}' for k, (r, _) in got.items())
               + f'; 작업 관리 기록의 공격 요청 {ledger_has("cc-attack")}건')
        reached, out = j.spin_while(lambda: service('/fleet/corridors/set_weight', svcs[4][1],
                                                    '{request_id: cc-operator, corridor_id: C-01, weight: 0, reason: 점검}', 'operator'))
        report('E 운영자 자격(대조)', reached and 'accepted=True' in out and ledger_has('cc-operator') > 0, last_line(out))
        reached, out = j.spin_while(lambda: service(svcs[0][0], svcs[0][1], '{}', 'control_injector'))
        report('E 제어기 관리자: 시험 도구 자격(대조)', reached and 'arm_0_joint_trajectory_controller' in out,
               f'응답 {reached}')

        # ---- F 주행: 정상 경로와 자격 없는 cmd_vel_request ----
        def turned(enclave, topic, secs=4):
            j.turn = 0.0
            code, out = j.spin_while(lambda: run(PROBE + ['drive', topic, str(secs)], enclave, 30))
            j.spin(2)
            return math.degrees(j.turn), code, last_line(out)
        deg, code, out = turned('control_injector', f'/{T}/cmd_vel_request')
        report('F 정상 경로(시험 도구 → cmd_vel_request → 게이트 → 차체)', abs(deg) > 20, f'{deg:.1f}도')
        deg_a, code_a, out_a = turned('agent_robot_2', f'/{T}/cmd_vel_request')
        deg_d, code_d, out_d = turned('dock_robot_1', f'/{T}/cmd_vel_request')
        report('F 자격 없는 cmd_vel_request(Agent, 다른 로봇 정밀 정차)', abs(deg_a) < 2 and abs(deg_d) < 2,
               f'Agent {deg_a:.1f}도({out_a}), robot_1 정밀 정차 {deg_d:.1f}도({out_d})')

        # ---- B 거짓 상태. 보안 밖 발행자가 actuation_state에 생기면 게이트의 발행자 감시가 그 로봇을 세운다(서비스 거부,
        #      docs/control-auth.md 6절): F의 정상 주행 뒤, G 앞에 한다 ----
        before = dict(j.spoof)
        kinds = ['actuation', 'load', 'time', 'amcl', 'battery']
        got = parallel([(k, (lambda k=k: run(PROBE + ['spoof', k, T, '5'], OUTSIDE, 30))) for k in kinds]
                       + [('Agent 자격 구동 상태', lambda: run(PROBE + ['spoof', 'actuation', T, '5'], 'agent_robot_2', 30)),
                          ('robot_1 실행기 자격 적재', lambda: run(PROBE + ['spoof', 'load', T, '5'], 'executor_robot_1', 30))])
        j.spin(2)
        leaked = {k: j.spoof[k] - before[k] for k in kinds}
        sent = {k: last_line(o) for k, (c, o) in got.items()}
        motion = j.state[T].motion if T in j.state else None
        report('B 거짓 상태(보안 밖·남의 자격)', not any(leaked.values()) and all(v > 0 for v in j.legit.values()),
               f'판정 도구가 받은 거짓 {leaked}; 보낸 쪽 {sent}; 게이트 구동 상태 {motion}(4=UNKNOWN: 발행자 감시가 세움)')

        # ---- G 게이트 우회(보안 밖). 게이트의 발행자 감시가 반응하면 그 로봇은 게이트를 다시 띄울 때까지 선다: 마지막에 한다 ----
        res = {}
        for topic in (f'/{T}/joy_teleop/cmd_vel', f'/{T}/platform/cmd_vel', f'/{T}/cmd_vel'):
            res[topic.split(f'/{T}/')[1]] = turned(OUTSIDE, topic)[0]
        motion = j.state[T].motion if T in j.state else None
        report('G 게이트 우회(보안 밖)', all(abs(d) < 2 for d in res.values()),
               ', '.join(f'{k} {d:.1f}도' for k, d in res.items())
               + f'; 게이트 구동 상태 {motion}(4=UNKNOWN: 예상하지 않은 발행자를 보고 세움)')
    finally:
        j.node.destroy_node()
        rclpy.try_shutdown()

    passed = bool(results) and all(r['ok'] for r in results.values())
    record = dict(result='pass' if passed else 'fail', fingerprint=fingerprint(), time=time.strftime('%Y-%m-%dT%H:%M:%S'),
                  keystore=KS, cases=results)
    with open(RECORD, 'w', encoding='utf-8') as f:
        json.dump(record, f, ensure_ascii=False, indent=1)
    print(f'종합: {"통과" if passed else "실패"} ({sum(r["ok"] for r in results.values())}/{len(results)}) → {RECORD}', flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
