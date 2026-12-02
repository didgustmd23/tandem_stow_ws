#!/usr/bin/env python3
"""발신자 인증 점검(설계 E-26·E-23, docs/auth-design.md 6절, docs/agent-auth.md). 시뮬레이션 없이 돈다(약 3분).

작업 관리를 SROS2로(enclave /tandem_stow/task_manager) 띄우고, 여러 자격으로 Agent 경로에 쓰거나 읽어 본다.
이 프로세스는 시험 전용 신뢰 입력 주입기(enclave /tandem_stow/check_injector)로 뜬다.

  A  조작 로봇 Agent 자격으로 제 경로에 제안            → 작업 관리가 받아 결정을 낸다
  B  보안을 켜지 않은 프로세스가 같은 경로에 제안        → 작업 관리에 도착하지 않는다(결정·기록 0건)
  C  운송 로봇 Agent 자격으로 조작 로봇 Agent 경로에 제안 → 발행자를 만들지 못하거나 도착하지 않는다
  D  보안을 켜지 않은 프로세스가 로봇 snapshot을 엿듣기  → 받지 못한다(주입기는 받는다)
  E  신뢰 주입기가 sender_agent_id를 바꿔 제안          → 작업 관리가 AUTH_FAILED로 거절(필드 대조가 살아 있다)
  F  서명이 맞지 않는 권한 파일 / 기간이 지난 권한      → 그 프로세스가 뜨지 못하거나 도착하지 않는다
  G  ASSISTED 요청: 보안을 끈 작업 관리(NONE), 점검 기록이 없는 작업 관리(ENFORCED) → 둘 다 ADVISORY로 뜨고 사유를 남긴다
  H  A~G를 모두 통과하면 log/auth_check.json에 통과와 거버넌스 지문을 남긴다. 그 뒤 ASSISTED 요청 → VERIFIED, ASSISTED로 뜬다

사용: TS_SECURITY=1은 따로 주지 않아도 된다(이 점검은 늘 보안을 켠다). 키 저장소가 먼저 있어야 한다(scripts/security_setup.sh).
      source scripts/env.sh && python3 scripts/check_auth.py
"""
import datetime
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ts_interfaces.msg import AgentDecision, AgentProposal, AgentReceiveState, FleetSnapshot

WS = os.environ.get('TS_WS', os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
KS = os.environ.get('TS_KEYSTORE', os.path.expanduser('~/.ros/tandem_stow_keystore'))
RECORD = os.path.join(WS, 'log', 'auth_check.json')
PROBE = os.path.join(WS, 'scripts', 'auth_probe.py')
SEC_VARS = ('ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENCLAVE_OVERRIDE')
EVENT = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def env_for(enclave=None, keystore=KS):
    env = {k: v for k, v in os.environ.items() if k not in SEC_VARS}
    if enclave:
        env.update(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_KEYSTORE=keystore,
                   ROS_SECURITY_ENCLAVE_OVERRIDE=f'/tandem_stow/{enclave}')
    return env


def run(cmd, enclave=None, keystore=KS, timeout=20):
    p = subprocess.run(cmd, env=env_for(enclave, keystore), capture_output=True, text=True, timeout=timeout)
    return p.returncode, (p.stdout + p.stderr).strip()


def start_tm(name, mode, enclave='task_manager', record=None):
    ledger = os.path.join(WS, 'log', f'auth_check_{name}.jsonl')
    for stale in (ledger, ledger[:-len('.jsonl')] + '_state.json'):
        if os.path.exists(stale):
            os.remove(stale)
    cmd = ['ros2', 'run', 'ts_operations', 'task_manager', '--ros-args', '-p', f'agent_mode:={mode}', '-p', f'ledger:={ledger}',
           '-p', 'require_time_validity:=false', '-p', f'auth_check_record:={record or RECORD}',
           # 이 점검은 Agent 평면만 본다: 제어 평면 점검 기록(check_control_auth.py)은 VERIFIED 조건에서 뺀다
           '-p', "control_auth_check_record:=''"]
    log = open(os.path.join(WS, 'log', f'auth_check_{name}.log'), 'w')
    env = env_for(None)
    if enclave:
        env.update(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_KEYSTORE=KS)
        cmd += ['--enclave', f'/tandem_stow/{enclave}']
    p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
    return p, ledger


def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid, 2)
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, 9)


def ledger_kinds(path, kind):
    out = []
    try:
        with open(path) as f:
            for line in f:
                e = json.loads(line)
                if e.get('kind') == kind:
                    out.append(e)
    except (OSError, ValueError):
        pass
    return out


def wait_ledger(path, kind, seconds=30):
    end = time.time() + seconds
    while time.time() < end:
        got = ledger_kinds(path, kind)
        if got:
            return got
        time.sleep(0.5)
    return []


class Injector:
    def __init__(self):
        self.node = rclpy.create_node('auth_check_injector')
        self.decisions, self.receive, self.snapshots = [], [], []
        self.node.create_subscription(AgentDecision, '/fleet/agent/decision', self.decisions.append, EVENT)
        self.node.create_subscription(AgentReceiveState, '/fleet/agent/receive_state', self.receive.append, LATCHED)
        self.node.create_subscription(FleetSnapshot, '/robot_1/agent/snapshot', self.snapshots.append, STATE)
        self.pub = self.node.create_publisher(AgentProposal, '/fleet/agent/agent_robot_1/proposal', EVENT)

    def spin(self, seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if until and until():
                return True
        return bool(until and until())

    def decision(self, proposal_id):
        return next((d for d in self.decisions if d.proposal_id == proposal_id), None)


def fingerprint():
    with open(os.path.join(KS, 'enclaves', 'governance.xml'), 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def tampered_keystore():
    """키 저장소를 복사하고, agent_robot_1의 권한을 (1) 다른 키로 서명, agent_robot_2의 권한을 (2) 기간이 지난 것으로 바꾼다."""
    tmp = os.path.expanduser('~/.ros/tandem_stow_keystore_authcheck')
    shutil.rmtree(tmp, ignore_errors=True)
    shutil.copytree(KS, tmp, symlinks=True)
    os.chmod(tmp, 0o700)
    e1 = os.path.join(tmp, 'enclaves', 'tandem_stow', 'agent_robot_1')
    key, crt = os.path.join(tmp, 'fake.key.pem'), os.path.join(tmp, 'fake.cert.pem')
    subprocess.run(['openssl', 'req', '-x509', '-newkey', 'ec', '-pkeyopt', 'ec_paramgen_curve:prime256v1', '-nodes',
                    '-keyout', key, '-out', crt, '-days', '1', '-subj', '/CN=fake_permissions_ca'], capture_output=True, check=True)
    subprocess.run(['openssl', 'smime', '-sign', '-in', os.path.join(e1, 'permissions.xml'), '-text', '-out',
                    os.path.join(e1, 'permissions.p7s'), '-signer', crt, '-inkey', key], capture_output=True, check=True)
    e2 = os.path.join(tmp, 'enclaves', 'tandem_stow', 'agent_robot_2')
    xml = subprocess.run([sys.executable, os.path.join(WS, 'scripts', 'security_render.py'), 'permissions',
                          os.environ.get('ROS_DOMAIN_ID', '77'), 'agent_robot_2'], capture_output=True, text=True, check=True).stdout
    past = datetime.datetime.now(datetime.timezone.utc) - datetime.timedelta(days=3)
    xml = xml.split('<validity>')[0] + (f'<validity>\n        <not_before>{(past - datetime.timedelta(days=1)).strftime("%Y-%m-%dT%H:%M:%S")}'
                                        f'</not_before>\n        <not_after>{past.strftime("%Y-%m-%dT%H:%M:%S")}</not_after>\n      '
                                        '</validity>') + xml.split('</validity>')[1]
    with open(os.path.join(e2, 'permissions.xml'), 'w') as f:
        f.write(xml)
    subprocess.run(['openssl', 'smime', '-sign', '-in', os.path.join(e2, 'permissions.xml'), '-text', '-out',
                    os.path.join(e2, 'permissions.p7s'), '-signer', os.path.join(tmp, 'public', 'permissions_ca.cert.pem'),
                    '-inkey', os.path.join(tmp, 'private', 'permissions_ca.key.pem')], capture_output=True, check=True)
    return tmp


def main():
    if not os.path.isfile(os.path.join(KS, 'enclaves', 'governance.xml')):
        print(f'키 저장소가 없다({KS}). 먼저 bash scripts/security_setup.sh')
        return 2
    if subprocess.run(['pgrep', '-f', 'ts_operations/task_manager'], stdout=subprocess.DEVNULL).returncode == 0:
        print('작업 관리가 이미 떠 있다. 시뮬레이션·시연을 끝낸 뒤 다시 실행한다(scripts/sim_stop.sh).')
        return 2
    os.environ.update(env_for('check_injector'))
    rclpy.init()
    inj = Injector()
    results = {}

    def report(key, ok, detail):
        results[key] = dict(ok=bool(ok), detail=detail)
        print(f'[{"통과" if ok else "실패"}] {key}: {detail}', flush=True)

    tm, ledger = start_tm('secure', 'ADVISORY', record=os.path.join(WS, 'log', 'auth_check_none.json'))
    try:
        up = inj.spin(40, until=lambda: bool(inj.receive) and bool(inj.snapshots))
        state = (wait_ledger(ledger, 'auth_state', 5) or [{}])[0].get('state')
        report('준비', up and state == 'ENFORCED', f'작업 관리 보안 기동, 인증 상태 {state}, 수신 상태·snapshot 받음 {up}')

        code, out = run([sys.executable, PROBE, 'pub', 'agent_robot_1', 'agent_robot_1', 'auth-A'], enclave='agent_robot_1')
        inj.spin(4, until=lambda: inj.decision('auth-A') is not None)
        d = inj.decision('auth-A')
        report('A 제 경로(agent_robot_1)', d is not None, f'결정 {d.reason_code if d else "없음"} / 발행 {out.splitlines()[-1] if out else code}')

        code, out = run([sys.executable, PROBE, 'pub', 'agent_robot_1', 'agent_robot_1', 'auth-B'])
        inj.spin(4)
        rec = [e for e in ledger_kinds(ledger, 'agent_proposal') if e.get('proposal_id') == 'auth-B']
        report('B 보안을 켜지 않은 프로세스', inj.decision('auth-B') is None and not rec,
               f'결정 {"있음" if inj.decision("auth-B") else "없음"}, 기록 {len(rec)}건 / 발행 {out.splitlines()[-1] if out else code}')

        code, out = run([sys.executable, PROBE, 'pub', 'agent_robot_1', 'agent_robot_1', 'auth-C'], enclave='agent_robot_2')
        inj.spin(4)
        report('C 다른 Agent 자격(agent_robot_2 → agent_robot_1 경로)', inj.decision('auth-C') is None,
               f'결정 {"있음" if inj.decision("auth-C") else "없음"} / 발행 쪽 {out.splitlines()[-1][:90] if out else code}')

        code, out = run([sys.executable, PROBE, 'sub', '/robot_1/agent/snapshot', '5'])
        n = int(out.split()[-1]) if out.startswith('RECEIVED') or 'RECEIVED' in out else -1
        report('D 보안을 켜지 않은 프로세스의 snapshot 엿듣기', n == 0 and bool(inj.snapshots),
               f'엿듣기 {n}건, 주입기 {len(inj.snapshots)}건')

        msg = AgentProposal(sender_agent_id='agent_robot_2', agent_session_id='auth-check', agent_receive_generation=1,
                            proposal_id='auth-E', schema_version=1, action=AgentProposal.NO_ACTION, team_id='team_1',
                            target_robot_id='robot_1', reason_code='NOTHING_TO_DO')
        for _ in range(3):
            inj.pub.publish(msg)
            inj.spin(0.3)
        inj.spin(4, until=lambda: inj.decision('auth-E') is not None)
        d = inj.decision('auth-E')
        report('E 신뢰 주입기의 발신 필드 위조', d is not None and d.reason_code == 'AUTH_FAILED',
               f'결정 {d.reason_code + " " + d.detail if d else "없음"}')

        tmp = tampered_keystore()
        try:
            code, out = run([sys.executable, PROBE, 'pub', 'agent_robot_1', 'agent_robot_1', 'auth-F1'], enclave='agent_robot_1',
                            keystore=tmp)
            inj.spin(4)
            report('F1 다른 키로 서명한 권한', inj.decision('auth-F1') is None,
                   f'결정 {"있음" if inj.decision("auth-F1") else "없음"} / 프로세스 {(out.splitlines() or [str(code)])[-1][:90]}')
            code, out = run([sys.executable, PROBE, 'pub', 'agent_robot_2', 'agent_robot_2', 'auth-F2'], enclave='agent_robot_2',
                            keystore=tmp)
            inj.spin(4)
            report('F2 기간이 지난 권한', inj.decision('auth-F2') is None,
                   f'결정 {"있음" if inj.decision("auth-F2") else "없음"} / 프로세스 {(out.splitlines() or [str(code)])[-1][:90]}')
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    finally:
        stop(tm)

    tm, ledger = start_tm('assisted_none', 'ASSISTED', enclave=None)
    try:
        st, md = wait_ledger(ledger, 'auth_state', 30), wait_ledger(ledger, 'agent_mode_downgrade', 5)
        report('G1 보안을 끈 작업 관리의 ASSISTED 요청', st and st[0]['state'] == 'NONE' and md and md[0]['effective'] == 'ADVISORY',
               f'인증 {st[0]["state"] if st else "?"}, 모드 {md[0]["effective"] if md else "기록 없음"}')
    finally:
        stop(tm)
    tm, ledger = start_tm('assisted_enforced', 'ASSISTED', record=os.path.join(WS, 'log', 'auth_check_none.json'))
    try:
        st, md = wait_ledger(ledger, 'auth_state', 30), wait_ledger(ledger, 'agent_mode_downgrade', 5)
        report('G2 점검 기록이 없는 보안 작업 관리의 ASSISTED 요청',
               st and st[0]['state'] == 'ENFORCED' and md and md[0]['effective'] == 'ADVISORY',
               f'인증 {st[0]["state"] if st else "?"}, 모드 {md[0]["effective"] if md else "기록 없음"}')
    finally:
        stop(tm)

    passed = all(r['ok'] for r in results.values())
    record = dict(result='pass' if passed else 'fail', fingerprint=fingerprint(), time=time.strftime('%Y-%m-%dT%H:%M:%S'),
                  keystore=KS, cases=results)
    with open(RECORD, 'w') as f:
        json.dump(record, f, ensure_ascii=False, indent=1)
    if passed:
        tm, ledger = start_tm('assisted_verified', 'ASSISTED')
        try:
            st = wait_ledger(ledger, 'auth_state', 30)
            mode = wait_ledger(ledger, 'agent_mode', 10)              # Agent 창구가 실제로 뜬 모드
            down = ledger_kinds(ledger, 'agent_mode_downgrade')
            ok = bool(st) and st[0]['state'] == 'VERIFIED' and not down and bool(mode) and mode[0].get('mode') == 'ASSISTED'
            report('H 점검 통과 뒤 ASSISTED 요청', ok, f'인증 {st[0]["state"] if st else "?"}, '
                   f'모드 {mode[0].get("mode") if mode else "기록 없음"}' + (f', 낮춤 {down[0]["why"]}' if down else ''))
        finally:
            stop(tm)
        if not results['H 점검 통과 뒤 ASSISTED 요청']['ok']:
            record['result'] = 'fail'
            record['cases'] = results
            with open(RECORD, 'w') as f:
                json.dump(record, f, ensure_ascii=False, indent=1)
    inj.node.destroy_node()
    rclpy.try_shutdown()
    failed = [k for k, r in results.items() if not r['ok']]
    print(f'종합: {"통과" if not failed else "실패 " + str(failed)} ({len(results) - len(failed)}/{len(results)}). 기록 {RECORD}')
    return 0 if not failed else 1


if __name__ == '__main__':
    sys.exit(main())
