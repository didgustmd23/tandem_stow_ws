"""로봇별 Agent(설계의 E 영역, 5.2·7.13절): 자기 로봇의 상황을 해석해 작업 관리에 의견(제안)을 낸다.

로봇 한 대에 하나씩 띄운다. 발신 ID는 agent_<robot_id>다. 역할에 따라 낼 수 있는 제안이 다르다.
  조작 로봇(MANIPULATOR)  집기 후보 선호(PREFER_CANDIDATE), 집기 어려움에 따른 보류 요청(REQUEST_HOLD)
  운송 로봇(TRANSPORTER)  저전력·적재 미확인에 따른 보류 요청(REQUEST_HOLD)

흐름
  1. 작업 관리가 내는 그 로봇 범위의 snapshot(<robot_id>/agent/snapshot)을 받는다.
  2. 의견을 낼 상황이면(조작: 새 후보 묶음, 운송: 저전력·적재 미확인) 추론 백엔드에 묻는다.
  3. 답의 형식과 도구 허용 목록을 검사한다(proposal_format.py). 틀리거나 시간 제한을 넘기면 버린다(FALLBACK).
  4. 발신 필드, 대상 로봇·팀, snapshot ID, 후보 묶음 ID·장면 revision, 근거 상태 ID를 채워 제안을 낸다.
     이 값들은 이 어댑터가 채운다. LLM의 답에 있어도 쓰지 않는다.
  5. 작업 관리의 결정을 받는다. 거절되면 사유를 붙여 두 번까지 다시 묻는다. 격리되면 더 내지 않는다.

이 노드가 하지 않는 것
  - 로봇에 직접 명령하지 않는다. 다른 로봇 Agent나 중앙 Agent와 직접 주고받지 않는다(설계: 로봇 간 직접 실행 협상 금지).
  - 같은 상황에 제안을 되풀이해 내지 않는다. 상황이 달라져도 의견이 직전과 같으면(같은 작업, 같은 종류, 같은 후보·사유)
    다시 보내지 않는다. 시뮬레이션에 붙였을 때 장면이 바뀔 때마다 같은 의견이 나가 접수 빈도 제한에 걸렸다.
  - ADVISORY에서는 어떤 제안도 실행에 쓰이지 않는다. 작업 관리가 기록만 한다.

매개변수
  robot_id   대상 로봇(기본: namespace)
  role       MANIPULATOR 또는 TRANSPORTER
  backend    mock(기본) | ollama.  mock_policy, mock_fault, mock_delay, mock_busy / ollama_url, ollama_model
  timeout    추론 한 번의 시간 제한(벽시계 초, 기본 20)
  조작 로봇만: 관측 영상을 요청에 붙인다(영상을 읽는 모델이 후보의 숫자에 없는 것을 보게, image_input.py)
  image_topic      컬러 영상 토픽(로봇 namespace 기준, 기본 sensors/camera_2/color/image). 빈 글이면 영상을 쓰지 않는다
  image_max_age    받은 지 이 초가 지난 영상은 붙이지 않는다(기본 2). 영상이 없으면 글로만 묻는다
  image_width      붙이기 전에 줄일 너비(픽셀, 기본 640)
"""
import json
import threading
import time
import uuid

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import Image

from ts_agent.image_input import LatestImage, encode_image
from ts_agent.plan_format import FormatError
from ts_agent.proposal_format import ACTION_IDS, parse_proposal
from ts_agent.robot_backend import make_robot_backend
from ts_agent.robot_prompts import open_task_ids, robot_view, system_prompt, user_prompt
from ts_interfaces.msg import AgentDecision, AgentProposal, AgentReasoningState, AgentReceiveState, FleetSnapshot

SCHEMA_VERSION = 1
MAX_RETRIES = 2
EVENT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def proposal_key(view, snapshot):
    """의견이 달라질 수 있는 입력. 같으면 다시 묻지 않는다. 낼 상황이 아니면 None.
    조작 로봇: 유효한 후보 묶음이 있고 그것이 어느 작업의 상자인지 알 때 — (묶음 ID, 장면 revision, 작업).
    운송 로봇: 끝나지 않은 작업이 있고 저전력이거나 적재가 확인되지 않았을 때 — (저전력, 미확인 자리들, 작업들).
    자기 자리가 건 보류가 있으면(ASSISTED) 그것이 먼저다 — (보류마다 ID와 사유 해소 여부). 보류 중인 로봇은 FAULT로
    보이므로 가용성보다 먼저 본다."""
    if view.get('my_holds'):
        return ('holds',) + tuple((h['hold_id'], h['cleared']) for h in view['my_holds'])
    tasks = tuple(open_task_ids(view))
    if not tasks or view['robot']['availability'] == 'FAULT':
        return None
    if view['robot']['role'] == 'MANIPULATOR':
        held = next((s for s in snapshot.get('candidate_sets', []) if s.get('valid')), None)
        if not held or not view['candidates'] or not view.get('candidate_task_id'):
            return None
        return ('candidates', held['candidate_set_id'], held['scene_revision'], view['candidate_task_id'])
    unconfirmed = () if view.get('handover_locked') else tuple(
        l['slot'] for l in view.get('loads', []) if l['state'] in ('UNKNOWN', 'LOST'))
    if not view['robot']['battery_low'] and not unconfirmed:
        return None
    return ('transport', view['robot']['battery_low'], unconfirmed, tasks)


def same_opinion_key(parsed):
    """의견이 같은지 견줄 때 쓰는 값: (작업, 제안 종류, 사유, 후보). 설명과 근거가 된 장면은 넣지 않는다."""
    return parsed['task_id'], parsed['action'], parsed['reason_code'], parsed['candidate_id']


def build_proposal(parsed, snapshot, robot_id, sender):
    """형식 검사를 통과한 LLM의 제안(parsed)에 어댑터가 채우는 값을 더해 AgentProposal의 사전을 만든다.
    sender = dict(sender_agent_id, agent_session_id, agent_receive_generation, proposal_id)."""
    me = next(r for r in snapshot['robots'] if r['robot_id'] == robot_id)
    out = dict(sender, schema_version=SCHEMA_VERSION, action=ACTION_IDS[parsed['action']], team_id=me['team_id'],
               target_robot_id=robot_id, task_id=parsed['task_id'], snapshot_id=snapshot['snapshot_id'],
               reason_code=parsed['reason_code'], evidence_state_ids=[], explanation=parsed['explanation'])
    held = next((s for s in snapshot.get('candidate_sets', []) if s.get('valid')), None)
    if parsed['action'] == 'PREFER_CANDIDATE' or parsed['reason_code'] == 'GRASP_UNLIKELY':
        if held:
            out['evidence_state_ids'] = [f'candidate_set:{held["candidate_set_id"]}:{held["scene_revision"]}']
    if parsed['action'] == 'PREFER_CANDIDATE':
        # 묶음 ID와 장면 revision은 LLM에 보여 준 그 묶음의 것을 어댑터가 넣는다. LLM은 후보 ID만 고른다
        out['candidate'] = dict(candidate_set_id=held['candidate_set_id'] if held else '', candidate_id=parsed['candidate_id'],
                                scene_revision=held['scene_revision'] if held else 0)
    elif parsed['action'] == 'REQUEST_RESUME_REVIEW':
        # 어느 보류인가는 어댑터가 정한다(LLM은 보류 ID를 쓰지 않는다): 사유가 풀린 자기 보류의 첫째, 없으면 첫 보류
        holds = robot_view(snapshot, robot_id)['my_holds']
        pick = next((h for h in holds if h['cleared']), holds[0] if holds else None)
        if pick:
            out['evidence_state_ids'] = [f'hold:{pick["hold_id"]}']
        out['task_id'] = ''                           # 대상은 보류다. LLM이 적은 작업이 보류와 어긋나 거절되지 않게 비운다
    elif parsed.get('location_id'):
        # 지점 이동·대기(E-32): LLM은 등록 지점 ID만 고른다. 그 지점의 revision과 지도 revision은 어댑터가 넣는다
        known = next((loc for loc in snapshot.get('locations') or [] if loc['location_id'] == parsed['location_id']), None)
        out.update(location_id=parsed['location_id'], location_revision=int(known['revision']) if known else 0,
                   map_revision=int(snapshot.get('map_revision', 0)))
    elif parsed['reason_code'] == 'BATTERY_LOW':
        out['evidence_state_ids'] = [f'battery:{robot_id}']
    elif parsed['reason_code'] == 'LOAD_UNCONFIRMED':
        out['evidence_state_ids'] = [f'load:{robot_id}']
    return out


class RobotAgent(Node):
    def __init__(self):
        super().__init__('robot_agent')
        p = self.declare_parameter
        self.robot_id = p('robot_id', self.get_namespace().strip('/')).value
        self.role = str(p('role', 'MANIPULATOR').value).upper()
        if self.role not in ('MANIPULATOR', 'TRANSPORTER') or not self.robot_id:
            raise ValueError(f'robot_id와 role(MANIPULATOR | TRANSPORTER)이 필요하다: {self.robot_id!r}, {self.role!r}')
        self.agent_id = f'agent_{self.robot_id}'
        name = p('backend', 'mock').value
        if name == 'mock':
            options = dict(policy=p('mock_policy', 'best').value, fault=p('mock_fault', '').value, delay_s=p('mock_delay', 0.0).value,
                           busy=p('mock_busy', False).value)
        else:
            options = dict(url=p('ollama_url', '').value, model=p('ollama_model', 'qwen3.5:9b').value)
        self.backend = make_robot_backend(name, self.role, **options)
        self.system = system_prompt(self.role)
        self.timeout = float(p('timeout', 20.0).value)
        self.session = uuid.uuid4().hex[:12]
        self.lock = threading.Lock()
        self.generation, self.receive_state = 0, AgentReceiveState.UNKNOWN
        self.state, self.latency, self.sent, self.discarded, self.last_error = AgentReasoningState.IDLE, 0.0, 0, 0, ''
        self.busy, self.key, self.retries, self.feedback, self.pending, self.count = False, None, 0, '', set(), 0
        self.last_opinion = None                      # 마지막으로 보낸 의견 (작업, 종류, 사유, 후보)
        self.proposal_pub = self.create_publisher(AgentProposal, f'/fleet/agent/{self.agent_id}/proposal', EVENT)
        self.state_pub = self.create_publisher(AgentReasoningState, f'/fleet/agent/{self.agent_id}/reasoning_state', STATE)
        self.create_subscription(FleetSnapshot, f'/{self.robot_id}/agent/snapshot', self.on_snapshot, STATE)
        self.create_subscription(AgentDecision, '/fleet/agent/decision', self.on_decision, EVENT)
        self.create_subscription(AgentReceiveState, '/fleet/agent/receive_state', self.on_receive_state,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.image, self.image_width, topic = None, int(p('image_width', 640).value), ''
        if self.role == 'MANIPULATOR':
            topic = str(p('image_topic', 'sensors/camera_2/color/image').value).strip('/')
            if topic:
                self.image = LatestImage(max_age=float(p('image_max_age', 2.0).value))
                self.create_subscription(Image, f'/{self.robot_id}/{topic}', self.image.put, qos_profile_sensor_data)
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info(f'로봇 Agent 시작: {self.agent_id}({self.role}), 백엔드 {self.backend.model_id}, 세션 {self.session}'
                               + (f', 영상 /{self.robot_id}/{topic}' if self.image else ''))

    def publish_state(self):
        self.state_pub.publish(AgentReasoningState(
            stamp=self.get_clock().now().to_msg(), sender_agent_id=self.agent_id, state=self.state,
            model_id=self.backend.model_id, last_latency_s=float(self.latency), plans_sent=self.sent,
            outputs_discarded=self.discarded, last_error=self.last_error))

    def set_state(self, state, error=None):
        self.state = state
        if error is not None:
            self.last_error = error
        self.publish_state()

    def on_receive_state(self, msg):
        if msg.sender_agent_id != self.agent_id:
            return
        if msg.state == AgentReceiveState.QUARANTINED and self.receive_state != AgentReceiveState.QUARANTINED:
            self.get_logger().error(f'작업 관리가 이 Agent를 격리했다({msg.reason_code}). 제안을 더 내지 않는다')
        self.generation, self.receive_state = msg.agent_receive_generation, msg.state

    def on_snapshot(self, msg):
        if self.receive_state != AgentReceiveState.ACTIVE or msg.mode == FleetSnapshot.MODE_OFF:
            return
        snapshot = json.loads(json.dumps(message_to_ordereddict(msg)))
        if not any(r['robot_id'] == self.robot_id for r in snapshot['robots']):
            return
        view = robot_view(snapshot, self.robot_id)
        key = proposal_key(view, snapshot)
        with self.lock:
            if self.busy or key is None or key == self.key:
                return
            self.busy = True
        threading.Thread(target=self.reason, args=(snapshot, view, key), daemon=True).start()

    def on_decision(self, msg):
        if msg.sender_agent_id != self.agent_id or msg.proposal_id not in self.pending:
            return
        self.pending.discard(msg.proposal_id)
        if msg.decision in (AgentDecision.RECORDED_ONLY, AgentDecision.ACCEPTED):
            self.retries, self.feedback = 0, ''
            self.get_logger().info(f'제안 {msg.proposal_id}: 작업 관리가 기록했다(ADVISORY) {msg.detail}'.rstrip())
            self.set_state(AgentReasoningState.IDLE if msg.decision == AgentDecision.RECORDED_ONLY else AgentReasoningState.ACCEPTED)
            return
        self.get_logger().warn(f'제안 {msg.proposal_id}: 작업 관리가 거절했다 — {msg.reason_code} {msg.detail}')
        self.set_state(AgentReasoningState.REJECTED, f'{msg.reason_code} {msg.detail}'.strip())
        # 예산 소진과 격리는 다시 물어도 같은 답이 나온다
        if msg.reason_code in ('RECEIVER_NOT_ACTIVE', 'BUDGET_EXHAUSTED') or self.retries >= MAX_RETRIES:
            return
        self.retries += 1
        self.feedback = f'{msg.reason_code} {msg.detail}'.strip()
        self.last_opinion = None                      # 거절된 의견은 "보낸 의견"으로 치지 않는다
        with self.lock:
            self.key = None                           # 같은 상황이라도 사유를 붙여 다시 묻는다

    def reason(self, snapshot, view, key):
        """추론 한 번: 백엔드에 묻고, 형식을 검사하고, 제안을 낸다(작업 스레드에서 돈다)."""
        try:
            self.set_state(AgentReasoningState.REASONING)
            images, seen = self.attach_image()
            user = user_prompt(dict(view, image_attached=bool(images)) if self.image else view, self.feedback)
            box, t0 = {}, time.monotonic()

            def ask():
                try:
                    box['text'] = self.backend.complete(self.system, user, images)
                except Exception as e:
                    box['error'] = f'{type(e).__name__}: {e}'

            worker = threading.Thread(target=ask, daemon=True)
            worker.start()
            worker.join(self.timeout)
            self.latency = time.monotonic() - t0
            with self.lock:
                self.key = key                        # 이 상황에는 물었다(버렸더라도 같은 입력으로 되풀이하지 않는다)
            if worker.is_alive():
                return self.discard(f'TIMEOUT:{self.timeout:.0f}s')
            if 'error' in box:
                return self.discard(f'BACKEND_ERROR:{box["error"][:120]}')
            self.set_state(AgentReasoningState.VALIDATING)
            try:
                parsed, dropped = parse_proposal(box['text'], self.role)
            except FormatError as e:
                return self.discard(f'FORMAT:{e}')
            if dropped:
                self.get_logger().warn(f'LLM의 답에 있던 필드를 버렸다(어댑터가 채우는 값이다): {dropped}')
            if parsed['action'] == 'NO_ACTION':
                # 무조치 의견은 보내지 않는다(작업 관리의 접수 빈도만 쓴다). 추론 상태로만 남긴다
                self.get_logger().info(f'LLM: 낼 의견이 없다({parsed["reason_code"]})')
                return self.set_state(AgentReasoningState.IDLE)
            opinion = same_opinion_key(parsed)
            if opinion == self.last_opinion and not self.feedback:
                self.get_logger().info(f'직전과 같은 의견이라 보내지 않는다: {parsed["action"]} {opinion[2:]}')
                return self.set_state(AgentReasoningState.IDLE)
            self.last_opinion = opinion
            self.count += 1
            proposal = build_proposal(parsed, snapshot, self.robot_id, dict(
                sender_agent_id=self.agent_id, agent_session_id=self.session, agent_receive_generation=self.generation,
                proposal_id=f'prop-{self.session[:6]}-{self.count:03d}'))
            msg = AgentProposal()
            set_message_fields(msg, proposal)
            self.pending.add(msg.proposal_id)
            self.sent += 1
            self.proposal_pub.publish(msg)
            what = parsed['candidate_id'] if parsed['action'] == 'PREFER_CANDIDATE' else parsed['reason_code']
            self.get_logger().info(f'제안 {msg.proposal_id} 제출: {parsed["action"]} {what}, 근거 snapshot {msg.snapshot_id}, '
                                   f'추론 {self.latency:.2f}초' + (f', {seen}' if seen else ''))
            self.publish_state()
        finally:
            with self.lock:
                self.busy = False

    def attach_image(self):
        """요청에 붙일 영상 목록과 기록용 한 줄. 조작 로봇이 아니거나, 영상이 없거나 낡았으면 빈 목록이다.
        이 영상은 근거 상태로 적지 않는다(작업 관리가 다시 확인할 수 없다). 근거는 그대로 후보 묶음이다."""
        if self.image is None:
            return [], ''
        msg, age = self.image.fresh()
        if msg is None:
            return [], ('영상 없음' if age is None else f'영상 낡음({age:.1f}초)')
        data = encode_image(msg, self.image_width)
        if data is None:
            return [], f'영상 형식을 읽지 못함({msg.encoding})'
        return [data], f'영상 {msg.width}x{msg.height}({age:.1f}초 전)'

    def discard(self, error):
        """답을 버린다(FALLBACK). 작업 관리에는 아무것도 보내지 않는다."""
        self.discarded += 1
        self.get_logger().warn(f'LLM의 답을 버렸다: {error}. 운영은 작업 관리의 규칙대로 진행된다')
        self.set_state(AgentReasoningState.FALLBACK, error)


def main():
    rclpy.init()
    node = RobotAgent()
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
