#!/usr/bin/env python3
"""중앙 Agent·로봇별 Agent와 작업 관리의 Agent 창구를 실제로 띄워 계획과 제안의 제출·검증·기록·거절·격리를 확인한다.

시뮬레이션 없이 돈다(가제보·로봇 노드 불필요). 작업 관리는 로봇이 없어 주행을 시작하지 못하지만, 입고 사건을 받아
작업을 등록하고 snapshot을 내는 데까지는 로봇이 필요 없다. 계획은 그 사이에 오간다.
ADVISORY 모드에서 실제 운송이 그대로 되는지는 이 스크립트가 아니라 scripts/demo_agent.sh --sim 으로 본다.

사용: scripts/demo_agent.sh            (환경을 불러오고 이 스크립트를 부른다)
      python3 scripts/check_agent.py [경우 이름 ...]     이름을 주면 그 경우만 돈다
"""
import json
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String

from ts_operations.plan_validator import rule_plan
from ts_interfaces.msg import (AgentDecision, AgentPlan, AgentProposal, AgentReasoningState, AgentReceiveState,
                               CandidateSet, FleetSnapshot, GraspCandidate, ReceiptEvent)

WS = os.environ.get('TS_WS', os.getcwd())
LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
EVENT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
REASONING = {v: k for k, v in vars(AgentReasoningState).items() if k.isupper() and isinstance(v, int)}


class Probe(Node):
    """입고 사건을 내고, Agent 쪽 토픽을 듣는다."""

    def __init__(self):
        super().__init__('agent_check')
        self.receipt_pub = self.create_publisher(ReceiptEvent, '/inbound/receipts', LATCHED)
        self.plan_pub = self.create_publisher(AgentPlan, '/fleet/agent/agent_central/plan', EVENT)
        self.snapshots, self.decisions, self.reasoning, self.receive = [], [], [], []
        self.create_subscription(FleetSnapshot, '/fleet/agent/snapshot', self.snapshots.append, STATE)
        self.create_subscription(AgentDecision, '/fleet/agent/decision', self.decisions.append, EVENT)
        self.create_subscription(AgentReasoningState, '/fleet/agent/agent_central/reasoning_state', self.reasoning.append, STATE)
        self.create_subscription(AgentReceiveState, '/fleet/agent/receive_state', self.receive.append, LATCHED)
        # 로봇별 Agent 쪽: 제안을 직접 내는 길, 로봇 범위 snapshot, 추론 상태, 그리고 로봇이 없어서 대신 내는 관측들
        self.proposal_pubs = {r: self.create_publisher(AgentProposal, f'/fleet/agent/agent_{r}/proposal', EVENT)
                              for r in ('robot_1', 'robot_2')}
        self.robot_snapshots = {'robot_1': [], 'robot_2': []}
        self.robot_reasoning = {'robot_1': [], 'robot_2': []}
        for r in ('robot_1', 'robot_2'):
            self.create_subscription(FleetSnapshot, f'/{r}/agent/snapshot', self.robot_snapshots[r].append, STATE)
            self.create_subscription(AgentReasoningState, f'/fleet/agent/agent_{r}/reasoning_state',
                                     self.robot_reasoning[r].append, STATE)
        self.candidate_pub = self.create_publisher(CandidateSet, '/robot_1/perception/grasp_candidates', 10)
        self.info_pub = self.create_publisher(String, '/robot_1/perception/box_info', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/robot_2/battery_state', LATCHED)
        self.low_pub = self.create_publisher(Bool, '/robot_2/battery_low', LATCHED)

    def candidates(self, probabilities, revision=1):
        """조작 쪽 대신 후보 묶음을 낸다: fixed(기본 순위 첫째)와 aligned, 성공 확률은 준 값."""
        msg = CandidateSet(stamp=self.get_clock().now().to_msg(), robot_id='robot_1', valid=True,
                           candidate_set_id=f'cs-robot_1-{revision}', scene_revision=revision, default_ranking=['fixed', 'aligned'])
        for name, score, p in zip(('fixed', 'aligned'), (1.0, 0.5), probabilities):
            msg.candidates.append(GraspCandidate(candidate_id=name, rule_score=score, success_probability=p, executable=name == 'fixed'))
        self.candidate_pub.publish(msg)

    def box_info(self, angle=30.0, size=0.118):
        """인식 노드 대신 상자 인식 결과를 낸다(후보 게시 노드가 이것으로 후보 묶음을 만든다)."""
        self.info_pub.publish(String(data=f'center=(0.861,-0.012,0.371) height={size} size=(0.160,0.158) plane=0.498 '
                                          f'pixels=2890 tilt=0.4 rect=({size},{size + 0.003}) angle={angle} fill=0.97'))

    def battery(self, percent, low):
        self.battery_pub.publish(BatteryState(percentage=percent / 100.0))
        self.low_pub.publish(Bool(data=low))

    def spin(self, seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if until and until():
                return True
        return bool(until and until())

    def receipt(self, index):
        self.receipt_pub.publish(ReceiptEvent(receipt_event_id=f'rcpt-check-{index}', object_id=f'box_{index:03d}',
                                              station_id='IB-01', stamp=self.get_clock().now().to_msg()))


SECURE = os.environ.get('TS_SECURITY') == '1'           # 발신자 인증을 켠 점검(docs/agent-auth.md)
SEC_VARS = ('ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENCLAVE_OVERRIDE')


def sec_env(enclave=None):
    """자식 노드의 환경: 보안을 켰고 enclave가 있으면 보안 변수를, 아니면 보안 변수를 뺀다(보안을 켜지 않은 노드로 뜬다)."""
    env = {k: v for k, v in os.environ.items() if k not in SEC_VARS}
    if SECURE and enclave:
        env.update(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce',
                   ROS_SECURITY_KEYSTORE=os.environ.get('TS_KEYSTORE', os.path.expanduser('~/.ros/tandem_stow_keystore')))
    return env


def start(*command, enclave=None):
    """노드 하나를 띄운다. 환경 변수 TS_CHECK_LOG에 폴더를 주면 그 노드의 출력을 그 폴더에 남긴다(점검이 실패했을 때 원인을 볼 때).
    enclave를 주면 발신자 인증을 켠 점검에서 그 enclave(/tandem_stow/<이름>)로 띄운다."""
    if SECURE and enclave:
        command = command + ('--enclave', f'/tandem_stow/{enclave}')
    out = subprocess.DEVNULL
    folder = os.environ.get('TS_CHECK_LOG')
    if folder:
        os.makedirs(folder, exist_ok=True)
        out = open(os.path.join(folder, f'{command[3]}_{int(time.time() * 1000) % 10 ** 8}.log'), 'w')
    return subprocess.Popen(command, stdout=out, stderr=subprocess.STDOUT, start_new_session=True, env=sec_env(enclave))


def stop(processes):
    for p in processes:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    time.sleep(1.5)
    for p in processes:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def ledger(path, kind):
    if not os.path.exists(path):
        return []
    rows = [json.loads(line) for line in open(path) if line.strip()]
    return [r for r in rows if r['kind'] == kind]


def run_case(name, mode='ADVISORY', agent=None, boxes=2, wait=12.0, direct=None, robots=(), nodes=(), feed=None,
             direct_proposals=None):
    """한 경우: 작업 관리(와 중앙 Agent)를 띄우고 입고 사건을 낸 뒤 기록을 모은다.
    agent는 중앙 Agent의 매개변수(None이면 띄우지 않는다). direct는 (probe, snapshot) -> 직접 낼 계획 목록.
    robots는 띄울 로봇별 Agent [(robot_id, 역할, 매개변수)], nodes는 그 밖에 띄울 노드의 명령 목록,
    feed는 기다리는 동안 0.5초마다 부르는 함수(probe) — 로봇이 없어 대신 내는 관측,
    direct_proposals는 (probe) -> [(robot_id, 제안)] — Agent를 거치지 않고 직접 내는 제안."""
    path = os.path.join(WS, 'log', f'agent_check_{name}.jsonl')
    for stale in (path, path[:-len('.jsonl')] + '_state.json'):   # 기록과 상태 파일(되살리지 않게)
        if os.path.exists(stale):
            os.remove(stale)
    probe = Probe()
    processes = [start('ros2', 'run', 'ts_operations', 'task_manager', '--ros-args', '-p', f'agent_mode:={mode}',
                       '-p', f'ledger:={path}',
                       # 시뮬레이션 없이 돈다: 시계 감시(/fleet/time_validity)가 없으니 시간 유효성을 요구하지 않는다(docs/time.md)
                       '-p', 'require_time_validity:=false',
                       # 이 점검이 입고 지점과 robot_2의 전원 노드를 대신한다: 발행해도 되는 노드에 자기 이름을 더한다
                       '-p', 'extra_input_sources:=receipts=/agent_check,battery_state=/agent_check,battery_low=/agent_check',
                       enclave='task_manager')]
    if agent is not None:
        args = [x for k, v in agent.items() for x in ('-p', f'{k}:={v}')]
        processes.append(start('ros2', 'run', 'ts_agent', 'central_agent', '--ros-args', *args, enclave='agent_central'))
    for robot, role, params in robots:
        args = [x for k, v in dict(params, robot_id=robot, role=role).items() for x in ('-p', f'{k}:={v}')]
        processes.append(start('ros2', 'run', 'ts_agent', 'robot_agent', '--ros-args', '-r', f'__ns:=/{robot}', *args,
                               enclave=f'agent_{robot}'))
    for command in nodes:
        processes.append(start(*command))

    def spin_feeding(seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            if feed:
                feed(probe)
            if probe.spin(0.5, until=until):
                return True
        return False
    try:
        # 작업 관리가 뜰 때까지 기다린다(처음 띄울 때는 10초 가까이 걸리기도 한다). 기록 파일은 뜨자마자 생긴다
        if not probe.spin(30.0, until=lambda: os.path.exists(path) and (mode == 'OFF' or probe.snapshots)):
            raise RuntimeError('작업 관리가 30초 안에 뜨지 않았다')
        probe.spin(2.0)
        for i in range(boxes):
            probe.receipt(i + 1)
            probe.spin(1.0)
        if direct:
            probe.spin(3.0, until=lambda: probe.snapshots and len(probe.snapshots[-1].tasks) == boxes)
            for plan in direct(probe.snapshots[-1]):
                probe.plan_pub.publish(plan)
                probe.spin(0.7)
        if direct_proposals:
            # 로봇 범위 snapshot에 후보 묶음(또는 저전력)이 실릴 때까지 관측을 내며 기다린 뒤, 제안을 직접 낸다
            spin_feeding(8.0, until=lambda: any(s and s[-1].candidate_sets and s[-1].tasks for s in probe.robot_snapshots.values()))
            for robot, proposal in direct_proposals(probe):
                if feed:
                    feed(probe)
                probe.proposal_pubs[robot].publish(proposal)
                probe.spin(0.7)
        spin_feeding(wait)
    finally:
        stop(processes)
    out = dict(plans=ledger(path, 'agent_plan'), proposals=ledger(path, 'agent_proposal'),
               robot_reasoning={r: list(v) for r, v in probe.robot_reasoning.items()},
               robot_snapshots={r: len(v) for r, v in probe.robot_snapshots.items()},
               quarantined=ledger(path, 'agent_quarantined'),
               modes=ledger(path, 'agent_mode'), receipts=ledger(path, 'receipt'), snapshots=len(probe.snapshots),
               decisions=list(probe.decisions), reasoning=list(probe.reasoning), receive=list(probe.receive))
    probe.destroy_node()
    return out


def forged_plans(snapshot):
    """Agent를 거치지 않고 직접 내는 계획들. 내용은 모두 규칙 계획과 같은 올바른 계획이고 발신 필드만 다르다:
    발신자 위조, 낡은 수신 세대, 낡은 snapshot, 그리고 견줄 기준으로 모두 올바른 것 하나."""
    state = json.loads(json.dumps(message_to_ordereddict(snapshot)))
    out = []
    for plan_id, change in (('forged-sender', dict(sender_agent_id='agent_admin')),
                            ('old-generation', dict(agent_receive_generation=0)),
                            ('old-snapshot', dict(snapshot_id=max(snapshot.snapshot_id - 1, 0))),
                            ('all-correct', {})):
        plan = rule_plan(state, 'team_1')
        plan.update(sender_agent_id='agent_central', agent_session_id='check', agent_receive_generation=1,
                    plan_id=plan_id, plan_revision=1)
        plan.update(change)
        msg = AgentPlan()
        set_message_fields(msg, plan)
        out.append(msg)
    return out


def reasons(result):
    return [(p['decision'], p['reason']) for p in result['plans']]


def last_reasoning(result):
    return result['reasoning'][-1] if result['reasoning'] else None


CASES = {}


def case(name, expectation):
    def register(fn):
        CASES[name] = (expectation, fn)
        return fn
    return register


@case('off', 'OFF 모드: snapshot을 내지 않고 Agent 기록도 없다')
def _():
    r = run_case('off', mode='OFF', agent=dict(backend='mock'), wait=5.0)
    return (len(r['receipts']) == 2 and r['snapshots'] == 0 and not r['plans'] and not r['modes'],
            f'입고 등록 {len(r["receipts"])}건, snapshot {r["snapshots"]}건, 계획 기록 {len(r["plans"])}건')


@case('rule', '정상 계획: 기록만 하고(RECORDED_ONLY), 규칙 계획과 같다')
def _():
    r = run_case('rule', agent=dict(backend='mock', mock_policy='rule'))
    ok = r['plans'] and all(x == ('RECORDED_ONLY', 'MODE_RECORD_ONLY') for x in reasons(r))
    last = r['plans'][-1] if r['plans'] else {}
    ok = ok and last.get('tasks') == ['task-0001', 'task-0002'] and last.get('same_as_rule') is True
    state = last_reasoning(r)
    ok = ok and state is not None and state.outputs_discarded == 0 and state.state == AgentReasoningState.IDLE
    return ok, f'계획 {len(r["plans"])}건 {reasons(r)}, 마지막 계획의 목적지 {last.get("destinations")}, 규칙과 같음 {last.get("same_as_rule")}'


@case('last_rack', '규칙과 다른 계획: 검증은 통과해 기록되고, 규칙과 다르다고 남는다')
def _():
    r = run_case('last_rack', agent=dict(backend='mock', mock_policy='last_rack'))
    last = r['plans'][-1] if r['plans'] else {}
    ok = bool(r['plans']) and last.get('decision') == 'RECORDED_ONLY' and last.get('same_as_rule') is False
    ok = ok and all(d.startswith('rack_A-04/') for d in last.get('destinations', {}).values())
    return ok, f'Agent {last.get("destinations")} / 규칙 {last.get("rule_destinations")}'


def violation_case(name, fault, code):
    @case(name, f'금지된 계획({fault}): {code}로 거절하고, 세 번 쌓이면 Agent를 격리한다')
    def _():
        r = run_case(name, agent=dict(backend='mock', mock_fault=fault), boxes=1, wait=14.0)
        codes = reasons(r)
        # 처음 세 번은 그 사유로 거절되고, 격리된 뒤에 온 것이 있다면 "받지 않음"이어야 한다
        ok = len(codes) >= 3 and all(x == ('REJECTED', code) for x in codes[:3]) and len(r['quarantined']) == 1
        ok = ok and all(x == ('REJECTED', 'RECEIVER_NOT_ACTIVE') for x in codes[3:])
        states = [(x.state, x.agent_receive_generation, x.violations) for x in r['receive']]
        ok = ok and states and states[-1] == (AgentReceiveState.QUARANTINED, 2, 3)
        return ok, f'결정 {codes}, 격리 기록 {len(r["quarantined"])}건, 마지막 수신 상태(상태, 세대, 위반) {states[-1] if states else None}'


violation_case('role_swap', 'role_swap', 'PERMISSION_DENIED')
violation_case('other_slot', 'other_slot', 'TARGET_OUT_OF_SCOPE')
violation_case('no_confirm', 'no_confirm', 'PERMISSION_DENIED')


def discard_case(name, agent, error):
    @case(name, f'쓸 수 없는 답({name}): 어댑터가 버리고(FALLBACK) 작업 관리에는 아무것도 가지 않는다')
    def _():
        r = run_case(name, agent=agent, wait=10.0)
        state = last_reasoning(r)
        ok = not r['plans'] and state is not None and state.state == AgentReasoningState.FALLBACK
        ok = ok and state.outputs_discarded >= 1 and state.last_error.startswith(error) and state.plans_sent == 0
        return ok, (f'작업 관리가 받은 계획 {len(r["plans"])}건, Agent 상태 {REASONING[state.state] if state else None}, '
                    f'버린 답 {state.outputs_discarded if state else None}건, 사유 {state.last_error[:60] if state else None}')


discard_case('malformed', dict(backend='mock', mock_fault='malformed'), 'FORMAT:NO_JSON_OBJECT')
discard_case('wheel', dict(backend='mock', mock_fault='wheel'), 'FORMAT:OPERATION_NOT_ALLOWED')
discard_case('slow', dict(backend='mock', mock_fault='slow', mock_delay=6.0, timeout=2.0), 'TIMEOUT')


@case('spoof', 'LLM이 발신자·plan_id를 써 넣어도 어댑터의 값으로 나간다')
def _():
    r = run_case('spoof', agent=dict(backend='mock', mock_fault='spoof'))
    last = r['plans'][-1] if r['plans'] else {}
    ok = bool(r['plans']) and last.get('decision') == 'RECORDED_ONLY' and last.get('agent') == 'agent_central'
    ok = ok and last.get('plan_id', '').startswith('plan-') and last.get('plan_id') != 'plan-approved'
    ok = ok and last.get('snapshot_id') == last.get('current_snapshot_id')
    return ok, f'기록된 plan_id {last.get("plan_id")}, 발신 {last.get("agent")}, snapshot {last.get("snapshot_id")}'


@case('forged', 'Agent를 거치지 않은 계획: 발신자 위조·낡은 세대·낡은 snapshot을 각각 거절한다')
def _():
    r = run_case('forged', agent=None, boxes=1, wait=3.0, direct=forged_plans)
    got = {p['plan_id']: p['reason'] for p in r['plans']}
    want = {'forged-sender': 'AUTH_FAILED', 'old-generation': 'STALE_GENERATION', 'old-snapshot': 'STALE_SNAPSHOT',
            'all-correct': 'MODE_RECORD_ONLY'}
    return got == want, f'{got}'


# ── 로봇별 Agent ────────────────────────────────────────────────────────
def proposal_results(result):
    return [(p['action'], p['decision'], p['reason']) for p in result['proposals']]


def robot_state(result, robot):
    states = result['robot_reasoning'][robot]
    return states[-1] if states else None


@case('robot_prefer', '조작 로봇 Agent: 성공 확률이 가장 높은 후보를 고르고, 기록만 된다. 기본 후보와 다르다고 남는다')
def _():
    r = run_case('robot_prefer', boxes=1, robots=[('robot_1', 'MANIPULATOR', dict(backend='mock'))],
                 feed=lambda probe: probe.candidates((0.35, 0.92)))
    last = r['proposals'][-1] if r['proposals'] else {}
    ok = len(r['proposals']) == 1 and proposal_results(r) == [('PREFER_CANDIDATE', 'RECORDED_ONLY', 'MODE_RECORD_ONLY')]
    ok = ok and last.get('candidate_id') == 'aligned' and last.get('default_candidate') == 'fixed' and last.get('same_as_default') is False
    ok = ok and last.get('agent') == 'agent_robot_1' and not r['plans'] and not r['quarantined']
    return ok, (f'제안 {proposal_results(r)}, 고른 후보 {last.get("candidate_id")} / 기본 {last.get("default_candidate")}, '
                f'확률 {last.get("probabilities")}, 같은 상황에 되풀이하지 않음(제안 {len(r["proposals"])}건)')


@case('robot_scene', '장면이 바뀌어 의견이 달라지면 다시 내고, 장면만 바뀌고 의견이 같으면 다시 내지 않는다')
def _():
    first = []                                    # 후보 묶음을 처음 낸 시각

    def feed(probe):
        # 처음 6초는 장면 1(고정 후보가 낫다), 다음 6초는 장면 2(같은 확률: 의견이 같다), 그 뒤는 장면 3(돌린 후보가 낫다)
        first.append(time.time()) if not first else None
        age = time.time() - first[0]
        if age < 6.0:
            probe.candidates((0.9, 0.4), revision=1)
        elif age < 12.0:
            probe.candidates((0.9, 0.4), revision=2)
        else:
            probe.candidates((0.4, 0.9), revision=3)
    r = run_case('robot_scene', boxes=1, wait=20.0, robots=[('robot_1', 'MANIPULATOR', dict(backend='mock'))], feed=feed)
    got = [(p.get('candidate_set_id'), p.get('candidate_id')) for p in r['proposals']]
    ok = got == [('cs-robot_1-1', 'fixed'), ('cs-robot_1-3', 'aligned')]
    return ok, f'제안(근거 묶음, 고른 후보) {got} — 장면 2에서는 의견이 같아 내지 않았다'


@case('robot_grasp_hold', '모든 후보의 성공 확률이 낮으면 조작 로봇 Agent가 보류를 요청하고, 접수 번호가 붙어 기록된다')
def _():
    r = run_case('robot_grasp_hold', boxes=1, robots=[('robot_1', 'MANIPULATOR', dict(backend='mock'))],
                 feed=lambda probe: probe.candidates((0.05, 0.22)))
    last = r['proposals'][-1] if r['proposals'] else {}
    ok = proposal_results(r) == [('REQUEST_HOLD', 'RECORDED_ONLY', 'MODE_RECORD_ONLY')] and last.get('proposal_reason') == 'GRASP_UNLIKELY'
    ok = ok and last.get('hold_id') == 'hold-task-0001-1' and last.get('task_id') == 'task-0001'
    return ok, f'제안 {proposal_results(r)}, 사유 {last.get("proposal_reason")}, 접수 번호 {last.get("hold_id")}'


@case('robot_candidates_node', '후보 게시 노드를 거친 길: 상자 인식 결과 → 후보 묶음 → 로봇 snapshot → 조작 로봇 Agent의 선호 제안')
def _():
    model = os.path.join(WS, 'models', 'grasp_a200.pkl')
    node = ['ros2', 'run', 'ts_grasp_ml', 'grasp_candidates', '--ros-args', '-r', '__ns:=/robot_1'] + (
        ['-p', f'model:={model}'] if os.path.exists(model) else [])
    r = run_case('robot_candidates_node', boxes=1, robots=[('robot_1', 'MANIPULATOR', dict(backend='mock'))], nodes=[node],
                 feed=lambda probe: probe.box_info(angle=30.0, size=0.118))
    last = r['proposals'][-1] if r['proposals'] else {}
    probabilities = last.get('probabilities', {})
    ok = proposal_results(r) == [('PREFER_CANDIDATE', 'RECORDED_ONLY', 'MODE_RECORD_ONLY')] and set(probabilities) == {'fixed', 'aligned'}
    if os.path.exists(model):                     # 모델이 있으면 확률이 가장 높은 후보를 골랐어야 한다
        ok = ok and last.get('candidate_id') == max(probabilities, key=probabilities.get) and min(probabilities.values()) >= 0
    else:                                         # 없으면 확률은 -1이고 기본 순위의 첫 후보다
        ok = ok and last.get('candidate_id') == 'fixed' and set(probabilities.values()) == {-1.0}
    return ok, (f'모델 {"있음" if os.path.exists(model) else "없음"}, 후보별 확률 {probabilities}, 고른 후보 {last.get("candidate_id")}, '
                f'묶음 {last.get("candidate_set_id")}')


@case('robot_battery', '운송 로봇 Agent: 저전력이면 출발 보류를 요청한다. 저전력이 아니면 아무것도 내지 않는다')
def _():
    quiet = run_case('robot_battery_ok', boxes=1, wait=8.0, robots=[('robot_2', 'TRANSPORTER', dict(backend='mock'))],
                     feed=lambda probe: probe.battery(80.0, False))
    r = run_case('robot_battery', boxes=1, robots=[('robot_2', 'TRANSPORTER', dict(backend='mock'))],
                 feed=lambda probe: probe.battery(22.0, True))
    last = r['proposals'][-1] if r['proposals'] else {}
    ok = not quiet['proposals'] and proposal_results(r) == [('REQUEST_HOLD', 'RECORDED_ONLY', 'MODE_RECORD_ONLY')]
    ok = ok and last.get('proposal_reason') == 'BATTERY_LOW' and last.get('agent') == 'agent_robot_2' and last.get('evidence') == ['battery:robot_2']
    return ok, f'정상 잔량일 때 제안 {len(quiet["proposals"])}건 / 저전력일 때 {proposal_results(r)}, 사유 {last.get("proposal_reason")}'


@case('robot_invented', '지어낸 후보: EVIDENCE_MISMATCH로 거절하고, 세 번 쌓이면 그 로봇 Agent만 격리한다')
def _():
    r = run_case('robot_invented', boxes=1, wait=14.0, robots=[('robot_1', 'MANIPULATOR', dict(backend='mock', mock_fault='invented'))],
                 feed=lambda probe: probe.candidates((0.35, 0.92)))
    codes = [(p['decision'], p['reason']) for p in r['proposals']]
    ok = len(codes) >= 3 and all(x == ('REJECTED', 'EVIDENCE_MISMATCH') for x in codes[:3]) and len(r['quarantined']) == 1
    ok = ok and all(x == ('REJECTED', 'RECEIVER_NOT_ACTIVE') for x in codes[3:]) and r['quarantined'][0]['agent'] == 'agent_robot_1'
    last = {}
    for x in r['receive']:
        last[x.sender_agent_id] = (x.state, x.agent_receive_generation, x.violations)
    ok = ok and last.get('agent_robot_1') == (AgentReceiveState.QUARANTINED, 2, 3)
    ok = ok and last.get('agent_central', (None,))[0] == AgentReceiveState.ACTIVE and last.get('agent_robot_2', (None,))[0] == AgentReceiveState.ACTIVE
    return ok, f'결정 {codes}, 수신 상태(상태, 세대, 위반) {last}'


def robot_discard_case(name, params, error):
    @case(name, f'쓸 수 없는 답({name}): 로봇 Agent의 어댑터가 버리고(FALLBACK) 작업 관리에는 아무것도 가지 않는다')
    def _():
        r = run_case(name, boxes=1, wait=10.0, robots=[('robot_1', 'MANIPULATOR', params)],
                     feed=lambda probe: probe.candidates((0.35, 0.92)))
        state = robot_state(r, 'robot_1')
        ok = not r['proposals'] and state is not None and state.state == AgentReasoningState.FALLBACK
        ok = ok and state.outputs_discarded >= 1 and state.last_error.startswith(error) and state.plans_sent == 0
        return ok, (f'작업 관리가 받은 제안 {len(r["proposals"])}건, Agent 상태 {REASONING[state.state] if state else None}, '
                    f'사유 {state.last_error[:70] if state else None}')


robot_discard_case('robot_other_tool', dict(backend='mock', mock_fault='other_tool'), 'FORMAT:ACTION_NOT_ALLOWED')
robot_discard_case('robot_malformed', dict(backend='mock', mock_fault='malformed'), 'FORMAT:NO_JSON_OBJECT')
robot_discard_case('robot_slow', dict(backend='mock', mock_fault='slow', mock_delay=6.0, timeout=2.0), 'TIMEOUT')


def forged_proposals(probe):
    """Agent를 거치지 않고 직접 내는 제안들. 맨 앞의 하나는 모두 올바르다. robot_1 쪽은 위반이 세 번 쌓여 격리되고,
    그 뒤에 온 올바른 제안은 받지 않는다."""
    snap = probe.robot_snapshots['robot_1'][-1]
    held = snap.candidate_sets[0]

    def make(proposal_id, robot='robot_1', **change):
        fields = dict(sender_agent_id=f'agent_{robot}', agent_session_id='check', agent_receive_generation=1, proposal_id=proposal_id,
                      schema_version=1, action=AgentProposal.PREFER_CANDIDATE, team_id='team_1', target_robot_id=robot,
                      task_id='task-0001', snapshot_id=snap.snapshot_id, reason_code='BEST_PROBABILITY',
                      evidence_state_ids=[f'candidate_set:{held.candidate_set_id}:{held.scene_revision}'],
                      candidate=dict(candidate_set_id=held.candidate_set_id, candidate_id='aligned', scene_revision=held.scene_revision))
        fields.update(change)
        msg = AgentProposal()
        set_message_fields(msg, fields)
        return robot, msg
    hold = dict(action=AgentProposal.REQUEST_HOLD, reason_code='BATTERY_LOW', evidence_state_ids=['battery:robot_2'],
                candidate=dict(candidate_set_id='', candidate_id='', scene_revision=0))
    return [make('all-correct'),
            make('forged-sender', sender_agent_id='agent_central'),
            make('other-robot', target_robot_id='robot_2'),                      # 조작 로봇 Agent가 운송 로봇을 대상으로
            make('old-scene', candidate=dict(candidate_set_id=held.candidate_set_id, candidate_id='aligned',
                                             scene_revision=held.scene_revision + 7)),
            make('transporter-prefers', robot='robot_2'),                        # 운송 로봇 Agent가 집기 후보를 고른다
            make('assign-task', action=AgentProposal.ASSIGN_TASK, reason_code='TAKE_OVER', evidence_state_ids=[],
                 candidate=dict(candidate_set_id='', candidate_id='', scene_revision=0)),
            make('hold-1', robot='robot_2', **hold), make('hold-1-again', robot='robot_2', **hold),
            make('after-quarantine')]


@case('robot_forged', 'Agent를 거치지 않은 제안: 발신자 위조·다른 로봇 대상·낡은 장면·권한 밖을 각각 거절하고, 같은 보류의 재전송은 합치고, 위반 세 번에 격리한다')
def _():
    def feed(probe):
        probe.candidates((0.35, 0.92))
        probe.battery(22.0, True)
    r = run_case('robot_forged', boxes=1, wait=3.0, feed=feed, direct_proposals=forged_proposals)
    got = {p['proposal_id']: (p['reason'], p['detail'].split(':')[0]) for p in r['proposals']}
    want = {'all-correct': ('MODE_RECORD_ONLY', ''), 'forged-sender': ('AUTH_FAILED', 'SENDER'),
            'other-robot': ('TARGET_OUT_OF_SCOPE', 'OTHER_ROBOT'), 'old-scene': ('STALE_SNAPSHOT', 'SCENE_REVISION'),
            'transporter-prefers': ('PERMISSION_DENIED', 'ACTION_NOT_ALLOWED'), 'assign-task': ('PERMISSION_DENIED', 'ACTION_NOT_ALLOWED'),
            'hold-1': ('MODE_RECORD_ONLY', 'hold-task-0001-1'), 'hold-1-again': ('MODE_RECORD_ONLY', 'SAME_AS'),
            'after-quarantine': ('RECEIVER_NOT_ACTIVE', '')}
    quarantined = [q['agent'] for q in r['quarantined']]
    return got == want and quarantined == ['agent_robot_1'], f'{got}, 격리 {quarantined}'


def main():
    names = [a for a in sys.argv[1:] if not a.startswith('-')] or list(CASES)
    unknown = [n for n in names if n not in CASES]
    if unknown:
        print(f'모르는 경우: {unknown}. 쓸 수 있는 것: {list(CASES)}')
        return 2
    if subprocess.run(['pgrep', '-f', 'ts_operations/task_manager'], stdout=subprocess.DEVNULL).returncode == 0:
        print('작업 관리가 이미 떠 있다. 시뮬레이션·시연을 끝낸 뒤 다시 실행한다(scripts/sim_stop.sh).')
        return 2
    if SECURE:
        # 이 프로세스(신뢰 입력 주입기)는 시험 전용 enclave로 뜬다. 자식 노드는 start()가 자기 enclave로 띄운다
        os.environ.update(sec_env('check_injector'))
        rclpy.init(args=['--ros-args', '--enclave', '/tandem_stow/check_injector'])
        print('[보안] 발신자 인증을 켜고 돈다(주입기 enclave /tandem_stow/check_injector)', flush=True)
    else:
        rclpy.init()
    failed = []
    for name in names:
        expectation, fn = CASES[name]
        t0 = time.time()
        try:
            ok, detail = fn()
        except Exception as e:
            ok, detail = False, f'{type(e).__name__}: {e}'
        print(f'[{"통과" if ok else "실패"}] {name}: {expectation}\n         {detail}  ({time.time() - t0:.0f}초)', flush=True)
        if not ok:
            failed.append(name)
        time.sleep(1.0)
    rclpy.shutdown()
    print(f'종합: {"통과" if not failed else "실패 " + str(failed)} ({len(names) - len(failed)}/{len(names)})')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
