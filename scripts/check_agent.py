#!/usr/bin/env python3
"""중앙 Agent와 작업 관리의 Agent 창구를 실제로 띄워 계획의 제출·검증·기록·거절·격리를 확인한다.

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

from ts_operations.plan_validator import rule_plan
from ts_interfaces.msg import (AgentDecision, AgentPlan, AgentReasoningState, AgentReceiveState, FleetSnapshot,
                               ReceiptEvent)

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


def start(*command):
    return subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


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


def run_case(name, mode='ADVISORY', agent=None, boxes=2, wait=12.0, direct=None):
    """한 경우: 작업 관리(와 중앙 Agent)를 띄우고 입고 사건을 낸 뒤 기록을 모은다.
    agent는 중앙 Agent의 매개변수(None이면 띄우지 않는다). direct는 (probe, snapshot) -> 직접 낼 계획 목록."""
    path = os.path.join(WS, 'log', f'agent_check_{name}.jsonl')
    if os.path.exists(path):
        os.remove(path)
    probe = Probe()
    processes = [start('ros2', 'run', 'ts_operations', 'task_manager', '--ros-args', '-p', f'agent_mode:={mode}',
                       '-p', f'ledger:={path}')]
    if agent is not None:
        args = [x for k, v in agent.items() for x in ('-p', f'{k}:={v}')]
        processes.append(start('ros2', 'run', 'ts_agent', 'central_agent', '--ros-args', *args))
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
        probe.spin(wait)
    finally:
        stop(processes)
    out = dict(plans=ledger(path, 'agent_plan'), quarantined=ledger(path, 'agent_quarantined'),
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


def main():
    names = [a for a in sys.argv[1:] if not a.startswith('-')] or list(CASES)
    unknown = [n for n in names if n not in CASES]
    if unknown:
        print(f'모르는 경우: {unknown}. 쓸 수 있는 것: {list(CASES)}')
        return 2
    if subprocess.run(['pgrep', '-f', 'ts_operations/task_manager'], stdout=subprocess.DEVNULL).returncode == 0:
        print('작업 관리가 이미 떠 있다. 시뮬레이션·시연을 끝낸 뒤 다시 실행한다(scripts/sim_stop.sh).')
        return 2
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
