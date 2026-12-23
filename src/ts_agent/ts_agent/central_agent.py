"""중앙 Agent(설계의 E 영역, 5.2절): 상태를 읽고 한 팀의 다음 회차 계획을 만들어 작업 관리에 낸다.

흐름
  1. 작업 관리의 FleetSnapshot(/fleet/agent/snapshot)을 받는다.
  2. 어떤 팀에 대기 작업이 있고 그 팀의 로봇이 모두 가용이면, 추론 백엔드(backend.py)에 계획을 묻는다.
  3. 답의 형식을 검사한다(plan_format.py). 형식이 틀리거나 시간 제한을 넘기면 답을 버린다(FALLBACK).
     버린 답은 작업 관리에 보내지 않는다. 운영은 작업 관리의 규칙대로 계속된다.
  4. 형식이 맞으면 발신 필드를 채워 계획을 낸다(/fleet/agent/agent_central/plan).
     발신자·세션·수신 세대·plan_id·snapshot_id는 이 어댑터가 채운다. LLM의 답에 그런 값이 있어도 쓰지 않는다.
  5. 작업 관리의 결정(/fleet/agent/decision)을 받는다. 거절되면 사유를 붙여 두 번까지 다시 묻는다.
     격리되면(/fleet/agent/receive_state) 더 내지 않는다.

이 노드가 하지 않는 것
  - 로봇에 직접 명령하지 않는다. 낼 수 있는 것은 계획(AgentPlan)뿐이고, 받아들일지는 작업 관리가 정한다.
  - 같은 상황(대기 작업과 빈 자리가 같음)에 계획을 되풀이해 내지 않는다.

매개변수
  backend      추론 백엔드 이름: mock(기본) | ollama
  ollama_url, ollama_model, ollama_structured, ollama_think, ollama_num_ctx  Ollama 백엔드의 설정(backend.py 참고)
  mock_policy  모의 LLM의 정책: rule | last_rack
  mock_fault   모의 LLM이 일부러 낼 잘못(backend.py 참고). 기본은 없음
  mock_delay   모의 LLM의 응답 지연(초)
  mock_busy    그 지연 동안 코어 하나를 바쁘게 돌린다(같은 PC에서 CPU로 추론하는 경우의 부하 흉내)
  timeout      추론 한 번의 시간 제한(벽시계 초, 기본 20)
"""
import json
import threading
import time
import uuid

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from ts_agent.backend import make_backend
from ts_agent.plan_format import FormatError, parse_plan, stamp_revisions
from ts_agent.prompts import SYSTEM, user_prompt
from ts_interfaces.msg import AgentDecision, AgentPlan, AgentReasoningState, AgentReceiveState, FleetSnapshot

AGENT_ID = 'agent_central'
SCHEMA_VERSION = 1
QUEUED, FREE = 1, 1
MAX_RETRIES = 2                               # 거절된 계획을 사유와 함께 다시 묻는 횟수
EVENT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def planning_key(snapshot, team):
    """계획이 달라질 수 있는 입력: 이 팀의 대기 작업과 빈 자리. 같으면 다시 묻지 않는다."""
    queued = tuple(t['task_id'] for t in snapshot['tasks']
                   if t['state'] == QUEUED and t['source_location_id'] == team['station_id'])
    free = tuple(s['location_id'] for s in snapshot['slots'] if s['team_id'] == team['team_id'] and s['state'] == FREE)
    return queued, free


def ready_teams(snapshot):
    """지금 계획을 세울 팀: 대기 작업이 있고, 멈추지 않았고, 두 로봇이 모두 가용."""
    out = []
    for team in snapshot['teams']:
        robots = [r for r in snapshot['robots'] if r['team_id'] == team['team_id']]
        if team['stopped'] or not robots or any(r['availability'] != 'AVAILABLE' for r in robots):
            continue
        if planning_key(snapshot, team)[0]:
            out.append(team)
    return out


class CentralAgent(Node):
    def __init__(self):
        super().__init__('central_agent')
        name = self.declare_parameter('backend', 'mock').value
        options = {}
        if name == 'mock':
            options = dict(policy=self.declare_parameter('mock_policy', 'rule').value,
                           fault=self.declare_parameter('mock_fault', '').value,
                           delay_s=self.declare_parameter('mock_delay', 0.0).value,
                           busy=self.declare_parameter('mock_busy', False).value)
        elif name == 'ollama':
            options = dict(url=self.declare_parameter('ollama_url', '').value,
                           model=self.declare_parameter('ollama_model', 'qwen3.5:9b').value,
                           structured=self.declare_parameter('ollama_structured', 'schema').value,
                           think=self.declare_parameter('ollama_think', False).value,
                           num_ctx=self.declare_parameter('ollama_num_ctx', 8192).value)
        self.backend = make_backend(name, **options)
        self.timeout = float(self.declare_parameter('timeout', 20.0).value)
        self.session = uuid.uuid4().hex[:12]          # 프로세스가 뜰 때마다 새 세션
        self.lock = threading.Lock()
        self.generation, self.receive_state = 0, AgentReceiveState.UNKNOWN
        self.state, self.latency, self.sent, self.discarded, self.last_error = AgentReasoningState.IDLE, 0.0, 0, 0, ''
        self.busy = False
        self.keys, self.retries, self.feedback = {}, {}, {}     # 팀 -> 마지막으로 계획을 낸 입력 / 다시 물은 횟수 / 거절 사유
        self.pending = {}                             # plan_id -> 팀: 결정을 기다리는 계획
        self.count = 0
        self.plan_pub = self.create_publisher(AgentPlan, f'/fleet/agent/{AGENT_ID}/plan', EVENT)
        self.state_pub = self.create_publisher(AgentReasoningState, f'/fleet/agent/{AGENT_ID}/reasoning_state', STATE)
        self.create_subscription(FleetSnapshot, '/fleet/agent/snapshot', self.on_snapshot, STATE)
        self.create_subscription(AgentDecision, '/fleet/agent/decision', self.on_decision, EVENT)
        self.create_subscription(AgentReceiveState, '/fleet/agent/receive_state', self.on_receive_state,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info(f'중앙 Agent 시작: 백엔드 {self.backend.model_id}, 세션 {self.session}, 시간 제한 {self.timeout:.0f}초')

    # ── 상태 발행 ───────────────────────────────────────────────────────
    def publish_state(self):
        self.state_pub.publish(AgentReasoningState(
            stamp=self.get_clock().now().to_msg(), sender_agent_id=AGENT_ID, state=self.state,
            model_id=self.backend.model_id, last_latency_s=float(self.latency), plans_sent=self.sent,
            outputs_discarded=self.discarded, last_error=self.last_error))

    def set_state(self, state, error=None):
        self.state = state
        if error is not None:
            self.last_error = error
        self.publish_state()

    # ── 수신 ────────────────────────────────────────────────────────────
    def on_receive_state(self, msg):
        if msg.sender_agent_id != AGENT_ID:
            return
        if msg.state == AgentReceiveState.QUARANTINED and self.receive_state != AgentReceiveState.QUARANTINED:
            self.get_logger().error(f'작업 관리가 이 Agent를 격리했다({msg.reason_code}). 계획을 더 내지 않는다')
        self.generation, self.receive_state = msg.agent_receive_generation, msg.state

    def on_snapshot(self, msg):
        if self.receive_state != AgentReceiveState.ACTIVE or msg.mode == FleetSnapshot.MODE_OFF:
            return
        snapshot = json.loads(json.dumps(message_to_ordereddict(msg)))
        with self.lock:
            if self.busy:
                return
            for team in ready_teams(snapshot):
                key = planning_key(snapshot, team)
                if self.keys.get(team['team_id']) == key:
                    continue                          # 같은 상황에는 이미 계획을 냈다
                self.busy = True
                threading.Thread(target=self.reason, args=(snapshot, team['team_id'], key), daemon=True).start()
                return

    def on_decision(self, msg):
        if msg.sender_agent_id != AGENT_ID or msg.plan_id not in self.pending:
            return
        team_id = self.pending.pop(msg.plan_id)
        if msg.decision in (AgentDecision.RECORDED_ONLY, AgentDecision.ACCEPTED):
            self.retries.pop(team_id, None), self.feedback.pop(team_id, None)
            self.get_logger().info(f'계획 {msg.plan_id}: 작업 관리가 {"기록했다(ADVISORY)" if msg.decision == AgentDecision.RECORDED_ONLY else "수락했다"}')
            # 계약: RECORDED_ONLY 결정을 받으면 IDLE로 돌아간다
            self.set_state(AgentReasoningState.IDLE if msg.decision == AgentDecision.RECORDED_ONLY else AgentReasoningState.ACCEPTED)
            return
        self.get_logger().warn(f'계획 {msg.plan_id}: 작업 관리가 거절했다 — {msg.reason_code} {msg.detail}')
        self.set_state(AgentReasoningState.REJECTED, f'{msg.reason_code} {msg.detail}'.strip())
        if msg.reason_code == 'RECEIVER_NOT_ACTIVE':
            return
        tried = self.retries.get(team_id, 0)
        if tried < MAX_RETRIES:
            # 사유를 붙여 다시 묻는다: 같은 입력이라도 다시 계획하게 한다. 낡은 snapshot이었다면 새 것으로 다시 세운다
            self.retries[team_id] = tried + 1
            self.feedback[team_id] = f'{msg.reason_code} {msg.detail}'.strip()
            self.keys.pop(team_id, None)

    # ── 추론 ────────────────────────────────────────────────────────────
    def reason(self, snapshot, team_id, key):
        """추론 한 번: 백엔드에 묻고, 형식을 검사하고, 계획을 낸다(작업 스레드에서 돈다)."""
        try:
            self.set_state(AgentReasoningState.REASONING)
            user = user_prompt(snapshot, team_id, self.feedback.get(team_id, ''))
            box, t0 = {}, time.monotonic()

            def ask():
                try:
                    box['text'] = self.backend.complete(SYSTEM, user)
                except Exception as e:                # 백엔드의 어떤 실패도 "답 없음"으로 다룬다
                    box['error'] = f'{type(e).__name__}: {e}'

            worker = threading.Thread(target=ask, daemon=True)
            worker.start()
            worker.join(self.timeout)
            self.latency = time.monotonic() - t0
            self.keys[team_id] = key                  # 이 상황에는 물었다(버렸더라도 같은 입력으로 되풀이하지 않는다)
            if worker.is_alive():
                return self.discard(team_id, f'TIMEOUT:{self.timeout:.0f}s')
            if 'error' in box:
                return self.discard(team_id, f'BACKEND_ERROR:{box["error"][:120]}')
            self.set_state(AgentReasoningState.VALIDATING)
            try:
                plan, dropped = parse_plan(box['text'])
            except FormatError as e:
                return self.discard(team_id, f'FORMAT:{e}')
            if dropped:
                self.get_logger().warn(f'LLM의 답에 있던 필드를 버렸다(어댑터가 채우는 값이다): {dropped}')
            if plan is None:
                self.get_logger().info(f'[{team_id}] LLM: 계획할 것이 없다')
                return self.set_state(AgentReasoningState.IDLE)
            self.count += 1
            plan.update(sender_agent_id=AGENT_ID, agent_session_id=self.session,
                        agent_receive_generation=self.generation, plan_id=f'plan-{self.session[:6]}-{self.count:03d}',
                        plan_revision=1, snapshot_id=snapshot['snapshot_id'], schema_version=SCHEMA_VERSION)
            stamp_revisions(plan, snapshot)
            msg = AgentPlan()
            set_message_fields(msg, plan)
            self.pending[msg.plan_id] = team_id
            self.sent += 1
            self.plan_pub.publish(msg)
            self.get_logger().info(f'[{team_id}] 계획 {msg.plan_id} 제출: 작업 {list(msg.task_ids)}, 단계 {len(msg.steps)}개, '
                                   f'근거 snapshot {msg.snapshot_id}, 추론 {self.latency:.2f}초')
            self.publish_state()
        finally:
            with self.lock:
                self.busy = False

    def discard(self, team_id, error):
        """답을 버린다(FALLBACK). 작업 관리에는 아무것도 보내지 않는다."""
        self.discarded += 1
        self.get_logger().warn(f'[{team_id}] LLM의 답을 버렸다: {error}. 운영은 작업 관리의 규칙대로 진행된다')
        self.set_state(AgentReasoningState.FALLBACK, error)


def main():
    rclpy.init()
    node = CentralAgent()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
