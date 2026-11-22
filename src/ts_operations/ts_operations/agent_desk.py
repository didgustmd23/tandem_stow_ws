"""작업 관리의 Agent 창구(설계 5.1~5.3절에서 D가 맡는 부분).

하는 일
  1. 현재 상태를 FleetSnapshot으로 묶어 Agent에게 낸다(/fleet/agent/snapshot). 계획에 영향을 주는 내용이 바뀔 때만
     snapshot_id를 올린다.
  2. 중앙 Agent의 전체 계획(/fleet/agent/agent_central/plan)을 받아 검증하고 결정을 낸다(/fleet/agent/decision).
       발신자·수신 세대·빈도 확인 → plan_validator.validate() → 결정
  3. 발신자 위반을 Agent별로 세고, 기준을 넘으면 그 Agent를 격리한다(/fleet/agent/receive_state).
  4. 받은 계획, 결정, 규칙 계획과의 차이, 실제 배정과의 차이를 기록 파일에 남긴다.

운영 모드
  OFF       이 창구를 만들지 않는다(snapshot도 내지 않는다).
  ADVISORY  계획을 받아 검증·기록만 한다. 실제 작업과 목적지는 지금까지처럼 작업 관리의 규칙이 정한다.
  ASSISTED  지원하지 않는다. 설계는 실제 발신자 인증(SROS2)이 검증되기 전의 ASSISTED를 금지한다. 요청하면 ADVISORY로 뜬다.

지금의 한계(설계와 다른 점)
  - 발신자 확인은 "그 Agent의 토픽으로 왔고 메시지의 sender_agent_id가 같다"까지다. 실제 인증이 아니다(SROS2 없음).
  - 격리된 Agent를 되돌리는 절차(RECOVERY_SHADOW)가 없다. 작업 관리를 다시 띄워야 ACTIVE로 돌아온다.
  - 로봇별 Agent의 제안(AgentProposal)과 보류 접수 예산은 아직 없다.
  - snapshot에는 지금 구현된 영역만 있다(안전·구동·위치 건전성·조작 후보는 없다).
"""
import hashlib
import json
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from ts_interfaces.msg import AgentDecision, AgentPlan, AgentReceiveState, FleetSnapshot, GroupTask, SlotState
from ts_operations.plan_validator import SCHEMA_VERSION, destinations_of, rule_plan, validate

MODES = {'OFF': FleetSnapshot.MODE_OFF, 'ADVISORY': FleetSnapshot.MODE_ADVISORY, 'ASSISTED': FleetSnapshot.MODE_ASSISTED}
AGENTS = ('agent_central',)                    # 계획을 낼 수 있게 등록된 Agent
# 발신자 위반으로 세는 사유(설계 5.2절: 권한·근거·대상 위반과 빈도 초과). 형식 오류·낡은 snapshot은 품질 문제라 세지 않는다
VIOLATIONS = {'AUTH_FAILED', 'TARGET_OUT_OF_SCOPE', 'PERMISSION_DENIED', 'EVIDENCE_MISMATCH', 'RATE_LIMITED'}
QUARANTINE_AFTER = 3                           # 한 수신 세대에서 위반이 이만큼 쌓이면 격리한다(개발 초깃값)
RATE_WINDOW, RATE_LIMIT = 60.0, 12             # 이 시간(단조 시계 초) 안에 받는 계획 수의 상한(개발 초깃값)
BUSY_STATES = (GroupTask.STATE_ASSIGNED, GroupTask.STATE_RUNNING, GroupTask.STATE_RETRY_PENDING)
EVENT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class AgentDesk:
    def __init__(self, node, mode):
        """node는 TaskManager. mode는 'ADVISORY'(또는 'ASSISTED': ADVISORY로 낮춰 뜬다)."""
        self.node = node
        if mode == 'ASSISTED':
            node.get_logger().error('ASSISTED는 지원하지 않는다(발신자 인증이 검증되지 않았다). ADVISORY로 뜬다')
            mode = 'ADVISORY'
        self.mode = mode
        self.snapshot_id, self.digest, self.snapshot = 0, None, None
        self.receivers = {a: dict(state=AgentReceiveState.ACTIVE, generation=1, violations=0, reason='', session='',
                                  arrivals=[]) for a in AGENTS}
        self.advice = {}                          # 작업 ID -> (계획 ID, 계획이 고른 목적지): 기록된 가장 최근 계획 기준
        self.snapshot_pub = node.create_publisher(FleetSnapshot, '/fleet/agent/snapshot', STATE)
        self.decision_pub = node.create_publisher(AgentDecision, '/fleet/agent/decision', EVENT)
        self.receive_pub = node.create_publisher(AgentReceiveState, '/fleet/agent/receive_state',
                                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for agent in AGENTS:
            node.create_subscription(AgentPlan, f'/fleet/agent/{agent}/plan', lambda m, a=agent: self.on_plan(a, m),
                                     EVENT, callback_group=node.group)
            self.publish_receiver(agent)
        node.record('agent_mode', mode=mode, agents=list(AGENTS))
        node.get_logger().info(f'Agent 창구 시작: 모드 {mode}, 등록된 Agent {list(AGENTS)}')

    # ── snapshot ────────────────────────────────────────────────────────
    def build(self):
        """현재 상태를 사전으로 묶는다(node.lock을 쥔 채로 부른다)."""
        n = self.node
        teams, robots, slots, missing = [], [], [], []
        for team_id in n.team_ids:
            team = n.site.team(team_id)
            m, t = team['manipulator'], team['transport']
            stopped = team_id in n.stopped
            teams.append(dict(team_id=team_id, manipulator_id=m, transport_id=t, station_id=team['dock'],
                              tray_capacity=int(n.tray_capacity), rack_ids=list(team['slots']), stopped=stopped))
            busy = any(task['team'] == team_id and task['state'] in BUSY_STATES for task in n.tasks.values())
            for robot, role in ((m, 'MANIPULATOR'), (t, 'TRANSPORTER')):
                fault = n.halted.get(robot) or (n.stopped.get(team_id) if stopped else '')
                robots.append(dict(robot_id=robot, team_id=team_id, role=role,
                                   availability='FAULT' if fault else ('BUSY' if busy else 'AVAILABLE'),
                                   fault_reason=fault or '', pose_known=robot in n.poses,
                                   battery_percent=float(n.battery.get(robot, -1.0)),
                                   battery_low=bool(n.battery_low.get(robot, False))))
                if robot not in n.poses:
                    missing.append(f'{robot}/amcl_pose')
                if robot not in n.battery:
                    missing.append(f'{robot}/battery_state')
            for slot in n.site.destination_slots(team_id):
                if slot in n.inventory:
                    state, obj, task_id = SlotState.STATE_OCCUPIED, n.inventory[slot], ''
                elif slot in n.reserved:
                    state, obj, task_id = SlotState.STATE_RESERVED, '', n.reserved[slot]
                else:
                    state, obj, task_id = SlotState.STATE_FREE, '', ''
                slots.append(dict(location_id=slot, team_id=team_id, state=state, object_id=obj, task_id=task_id))
        tasks = [dict(task_id=tid, receipt_event_id=t['receipt'], object_id=t['object'], team_id=t['team'],
                      assignment_generation=t['generation'], state=t['state'], step=t['step'],
                      source_location_id=t['source'], destination_location_id=t['destination'], message=t['message'])
                 for tid, t in ((tid, n.tasks[tid]) for tid in n.order)]
        corridors = [dict(corridor_id=cid, state=c['state'], owner_robot_id=c['owner'], active_grant_id=c['grant'],
                          corridor_revision=c['revision']) for cid, c in sorted(n.corridors.items())]
        return dict(schema_version=SCHEMA_VERSION, mode=MODES[self.mode], teams=teams, robots=robots, tasks=tasks,
                    corridors=corridors, slots=slots, missing_sources=sorted(missing))

    @staticmethod
    def relevant(snapshot):
        """계획에 영향을 주는 내용만 추린 것의 지문. 잔량 수치, 단계 이름, 메시지, 통로 revision처럼
        계획을 바꾸지 않는 값은 뺀다(그런 값이 바뀔 때마다 snapshot_id가 올라 계획이 낡은 것이 되지 않도록)."""
        s = json.loads(json.dumps(snapshot))
        for robot in s['robots']:
            robot.pop('battery_percent')
        for task in s['tasks']:
            task.pop('step'), task.pop('message')
        for corridor in s['corridors']:
            corridor.pop('corridor_revision'), corridor.pop('active_grant_id')
        return hashlib.sha256(json.dumps(s, sort_keys=True).encode()).hexdigest()

    def refresh(self):
        """상태를 다시 묶고, 내용이 바뀌었으면 snapshot_id를 올린다. 최신 snapshot(사전)을 돌려준다."""
        with self.node.lock:
            snapshot = self.build()
            digest = self.relevant(snapshot)
            if digest != self.digest:
                self.snapshot_id += 1
                self.digest = digest
            snapshot['snapshot_id'] = self.snapshot_id
            self.snapshot = snapshot
            return snapshot

    def publish(self):
        """작업 관리가 상태를 낼 때마다(1 Hz와 상태가 바뀔 때) 부른다."""
        snapshot = self.refresh()
        msg = FleetSnapshot(stamp=self.node.get_clock().now().to_msg())
        set_message_fields(msg, {k: v for k, v in snapshot.items()})
        self.snapshot_pub.publish(msg)

    # ── 수신 상태 ───────────────────────────────────────────────────────
    def publish_receiver(self, agent):
        r = self.receivers[agent]
        self.receive_pub.publish(AgentReceiveState(sender_agent_id=agent, agent_receive_generation=r['generation'],
                                                   state=r['state'], reason_code=r['reason'], violations=r['violations']))

    def violation(self, agent, reason_code):
        r = self.receivers[agent]
        r['violations'] += 1
        if r['violations'] >= QUARANTINE_AFTER and r['state'] == AgentReceiveState.ACTIVE:
            r.update(state=AgentReceiveState.QUARANTINED, generation=r['generation'] + 1, reason=reason_code)
            self.node.record('agent_quarantined', agent=agent, reason=reason_code, violations=r['violations'],
                             generation=r['generation'])
            self.node.get_logger().error(f'[Agent {agent}] 발신자 위반 {r["violations"]}회({reason_code}) — 격리한다. '
                                         '이 Agent의 계획은 더 받지 않는다')
        self.publish_receiver(agent)

    # ── 계획 접수 ───────────────────────────────────────────────────────
    def on_plan(self, agent, msg):
        plan = json.loads(json.dumps(message_to_ordereddict(msg)))
        r = self.receivers[agent]
        now = time.monotonic()
        snapshot = self.refresh()
        ok, reason, detail = False, '', ''
        if r['state'] != AgentReceiveState.ACTIVE:
            reason = 'RECEIVER_NOT_ACTIVE'
        elif msg.sender_agent_id != agent or not msg.agent_session_id:
            reason, detail = 'AUTH_FAILED', f'SENDER:{msg.sender_agent_id}'
        elif msg.agent_receive_generation != r['generation']:
            reason, detail = 'STALE_GENERATION', f'{msg.agent_receive_generation}!={r["generation"]}'
        else:
            r['arrivals'] = [t for t in r['arrivals'] if now - t < RATE_WINDOW] + [now]
            if len(r['arrivals']) > RATE_LIMIT:
                reason, detail = 'RATE_LIMITED', f'{len(r["arrivals"])}/{RATE_WINDOW:.0f}s'
            else:
                ok, reason, detail = validate(plan, snapshot)
        if ok and msg.agent_session_id != r['session']:
            # 세션이 바뀌었다(Agent가 다시 떴다). 실제 인증이 없어 기록만 한다
            self.node.record('agent_session', agent=agent, session=msg.agent_session_id, previous=r['session'])
            r['session'] = msg.agent_session_id
        decision = AgentDecision.REJECTED
        if ok:
            decision, reason = AgentDecision.RECORDED_ONLY, 'MODE_RECORD_ONLY'       # ADVISORY: 기록만 한다
        self.decision_pub.publish(AgentDecision(
            sender_agent_id=agent, plan_id=msg.plan_id, plan_revision=msg.plan_revision, snapshot_id=msg.snapshot_id,
            decision=decision, reason_code=reason, detail=detail))
        advised = destinations_of(plan)
        fields = dict(agent=agent, plan_id=msg.plan_id, revision=msg.plan_revision, snapshot_id=msg.snapshot_id,
                      current_snapshot_id=snapshot['snapshot_id'], team=msg.team_id, tasks=list(msg.task_ids),
                      steps=len(msg.steps), destinations=advised,
                      decision='RECORDED_ONLY' if ok else 'REJECTED', reason=reason, detail=detail,
                      explanation=msg.explanation[:300])
        if ok:
            # 같은 상태에서 규칙이 세웠을 계획과 견준다
            rule = rule_plan(snapshot, msg.team_id)
            rule_dest = destinations_of(rule) if rule else {}
            fields.update(rule_tasks=rule['task_ids'] if rule else [], rule_destinations=rule_dest,
                          same_as_rule=bool(rule) and rule['task_ids'] == list(msg.task_ids) and rule_dest == advised)
            for task_id, slot in advised.items():
                self.advice[task_id] = (msg.plan_id, slot)
        self.node.record('agent_plan', **fields)
        log = self.node.get_logger()
        if ok:
            log.info(f'[Agent {agent}] 계획 {msg.plan_id} 기록(ADVISORY): 작업 {list(msg.task_ids)} → {advised}'
                     + ('' if fields['same_as_rule'] else f' — 규칙 계획과 다르다: {fields["rule_destinations"]}'))
        else:
            log.warn(f'[Agent {agent}] 계획 {msg.plan_id} 거절: {reason} {detail}')
            if reason in VIOLATIONS:
                self.violation(agent, reason)

    def on_assigned(self, task):
        """작업 관리의 규칙이 실제로 목적지를 정했을 때 부른다: Agent가 권했던 자리와 견주어 기록한다."""
        advised = self.advice.get(task['id'])
        if advised:
            self.node.record('agent_advice_outcome', task_id=task['id'], plan_id=advised[0], advised=advised[1],
                             actual=task['destination'], match=advised[1] == task['destination'])
