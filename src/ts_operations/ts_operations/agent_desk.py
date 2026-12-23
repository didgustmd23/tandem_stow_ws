"""작업 관리의 Agent 창구(설계 5.1~5.3절에서 D가 맡는 부분).

하는 일
  1. 현재 상태를 FleetSnapshot으로 묶어 Agent에게 낸다(/fleet/agent/snapshot). 계획에 영향을 주는 내용이 바뀔 때만
     snapshot_id를 올린다.
  2. 중앙 Agent의 전체 계획(/fleet/agent/agent_central/plan)을 받아 검증하고 결정을 낸다(/fleet/agent/decision).
       발신자·수신 세대·빈도 확인 → plan_validator.validate() → 결정
     로봇별 Agent(agent_<robot_id>)에게는 그 로봇 범위의 snapshot(<robot_id>/agent/snapshot)을 내고, 제안
     (/fleet/agent/agent_<robot_id>/proposal)을 받아 검증한다: proposal_validator.validate_proposal() → 보류 접수 예산 → 결정
  3. 발신자 위반을 Agent별로 세고, 기준을 넘으면 그 Agent를 격리한다(/fleet/agent/receive_state).
  4. 받은 계획, 결정, 규칙 계획과의 차이, 실제 배정과의 차이를 기록 파일에 남긴다.
  5. 로봇별 Agent는 Fleet의 모든 로봇에 등록하고, 팀 자리에 앉은 로봇의 Agent에게만 권한을 준다(결합: 팀·자리·배정 세대).
     예비 재배정으로 자리가 바뀌면 결합을 옮기고 수신 세대를 올린다(sync_bindings, docs/agent.md "4대로 넓히는 조건").

운영 모드
  OFF       이 창구를 만들지 않는다(snapshot도 내지 않는다).
  ADVISORY  계획을 받아 검증·기록만 한다. 실제 작업과 목적지는 지금까지처럼 작업 관리의 규칙이 정한다.
  ASSISTED  발신자 인증 VERIFIED를 작업 관리가 확인했을 때만 준다(auth_state.effective_mode. 아니면 ADVISORY로 뜬다).
            검증을 통과한 조작 로봇 Agent의 후보 선호를 집기 Goal에 싣고, 보류 요청은 실제 보류로 건다(설계 E-24-A):
            팀의 다음 단계를 막고, 같은 자리의 Agent가 낸 재검토 요청(REQUEST_RESUME_REVIEW)이나 운영자 재검토, 또는 시간 예산이
            지났을 때 작업 관리가 사유와 재개 조건을 다시 판정한다. 재검토 요청은 재개 명령이 아니다(설계 E-09).

지금의 한계(설계와 다른 점)
  - 발신자 확인은 "그 Agent의 토픽으로 왔고 메시지의 sender_agent_id가 같다"까지다. 실제 인증이 아니다(SROS2 없음).
  - 격리된 Agent를 되돌리는 절차(RECOVERY_SHADOW)가 없다. 작업 관리를 다시 띄워야 ACTIVE로 돌아온다.
  - ADVISORY에서 로봇별 Agent의 제안은 기록만 한다: 후보 선호를 조작 쪽에 전달하지 않고, 접수한 보류 요청도 단계를 막지 않는다.
    받는 제안 종류는 NO_ACTION, PREFER_CANDIDATE, REQUEST_HOLD, REQUEST_RESUME_REVIEW뿐이다(배정·재시도·등록 지점 이동은 없다).
  - snapshot에는 지금 구현된 영역만 있다(안전·구동·위치 건전성은 없다. 조작 후보와 적재 판정은 로봇별 snapshot에만 있다).
"""
import collections
import copy
import hashlib
import json
import time

from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields

from ts_interfaces.msg import (AgentDecision, AgentPlan, AgentProposal, AgentReceiveState, CandidateSet, FleetSnapshot,
                               GroupTask, LoadState, SlotState)
from ts_operations.plan_validator import SCHEMA_VERSION, destinations_of, rule_plan, validate
from ts_operations import holds as hb
from ts_operations.proposal_validator import (ACTIONS, GRASP_UNLIKELY_BELOW, LOCATION_ACTIONS, HoldBudget, hold_evidence,
                                             validate_proposal)
from ts_operations.time_gate import boottime

MODES = {'OFF': FleetSnapshot.MODE_OFF, 'ADVISORY': FleetSnapshot.MODE_ADVISORY, 'ASSISTED': FleetSnapshot.MODE_ASSISTED}
CENTRAL = 'agent_central'                      # 전체 계획을 낼 수 있는 Agent. 로봇별 Agent는 Fleet의 로봇마다 등록한다(agent_<robot_id>)
CANDIDATE_MAX_AGE = 3.0                        # 이보다 오래된 후보 묶음은 로봇별 snapshot에 넣지 않는다(초, 계약의 STATE 유효 시간)
# 발신자 위반으로 세는 사유(설계 5.2절: 권한·근거·대상 위반과 빈도 초과). 형식 오류·낡은 snapshot은 품질 문제라 세지 않는다
VIOLATIONS = {'AUTH_FAILED', 'TARGET_OUT_OF_SCOPE', 'PERMISSION_DENIED', 'EVIDENCE_MISMATCH', 'RATE_LIMITED'}
QUARANTINE_AFTER = 3                           # 한 수신 세대에서 위반이 이만큼 쌓이면 격리한다(개발 초깃값)
AREA_HISTORY = 256                             # 팀 영역 지문을 남기는 snapshot 수(이보다 오래된 근거는 낡은 것으로 본다)
RATE_WINDOW, RATE_LIMIT = 60.0, 12             # 이 시간(단조 시계 초) 안에 받는 계획 수의 상한(개발 초깃값)
BUSY_STATES = (GroupTask.STATE_ASSIGNED, GroupTask.STATE_RUNNING, GroupTask.STATE_RETRY_PENDING)
OPEN_STATES = (GroupTask.STATE_QUEUED,) + BUSY_STATES
EVENT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
AGENT_HOLD_LIMIT = 120.0                       # Agent 보류의 시간 예산 기본값(초, 작업 관리의 agent_hold_limit)
HOLD_FIELDS = ('hold_id', 'state', 'reason_code', 'source', 'team_id', 'robot_ids', 'task_ids', 'detail')
FLEET_AVAILABILITY = {'AVAILABLE': 'AVAILABLE', 'FAULT': 'FAULT'}   # Fleet 상태 → snapshot의 가용성(자리에 없는 로봇). 그 밖은 BUSY


def seat_bindings(fleet, team_ids):
    """Fleet의 자리 배정에서 로봇별 결합을 만든다: 로봇 ID -> dict(team_id, seat, generation).
    운영하는 팀의 자리에 앉은 로봇만 결합이 있다. 예비와 고장으로 자리에서 내린 로봇은 없다."""
    return {rid: dict(team_id=team, seat=seat, generation=int(fleet.generation[team]))
            for team in team_ids for seat, rid in sorted(fleet.seats.get(team, {}).items())}


class AgentDesk:
    def __init__(self, node, mode):
        """node는 TaskManager. mode는 'ADVISORY' 또는 'ASSISTED'. ASSISTED는 작업 관리가 발신자 인증 VERIFIED를 확인한 뒤에만
        준다(auth_state.effective_mode). ASSISTED에서 실행에 반영하는 것(ACCEPTED)은 조작 로봇 Agent의 집기 후보 선호,
        로봇별 Agent의 보류 요청(팀 보류를 건다)과 그 보류의 재검토 요청이다. 중앙 계획은 ASSISTED에서도 기록만 한다
        (작업 관리의 실행이 계획 형식이 아니다)."""
        self.node = node
        if mode not in ('ADVISORY', 'ASSISTED'):
            mode = 'ADVISORY'
        self.mode = mode
        self.snapshot_id, self.digest, self.snapshot = 0, None, None
        self.areas = collections.OrderedDict()        # snapshot_id -> {팀: 영역 지문}
        # 로봇별 Agent: Fleet의 모든 로봇(예비 포함)에 하나씩 등록한다. 권한은 팀 자리에 앉았을 때만 있다(결합, sync_bindings).
        # 자기 로봇만 대상으로 제안할 수 있다(docs/agent.md "4대로 넓히는 조건" 1)
        self.robot_agents = {f'agent_{rid}': dict(agent_id=f'agent_{rid}', robot_id=rid, role=r['role'])
                             for rid, r in sorted(node.fleet.robots.items())}
        self.bound = {}                           # Agent ID -> 결합 dict(team_id, seat, generation). 자리에 없는 Agent는 없다
        agents = [CENTRAL] + sorted(self.robot_agents)
        self.receivers = {a: dict(state=AgentReceiveState.ACTIVE, generation=1, violations=0, reason='', session='',
                                  arrivals=[]) for a in agents}
        self.advice = {}                          # 작업 ID -> (계획 ID, 계획이 고른 목적지): 기록된 가장 최근 계획 기준
        self.candidates, self.loads = {}, {}      # 로봇 -> 가장 최근의 후보 묶음(사전, 받은 시각) / 적재 판정(사전)
        self.holds = HoldBudget()                 # 보류 접수 예산(설계 5.3절): 작업마다 받는 보류 요청의 상한
        self.placed = {}                          # 예산의 hold_id -> 작업 관리 보류 장부의 hold_id(ASSISTED에서 건 것)
        self.hold_limit = AGENT_HOLD_LIMIT        # Agent 보류의 시간 예산(초). 작업 관리가 매개변수로 덮어쓴다
        self.preferences = {}                     # 작업 ID -> 검증을 통과한 가장 최근의 후보 선호(on_proposal)
        self.snapshot_pub = node.create_publisher(FleetSnapshot, '/fleet/agent/snapshot', STATE)
        self.decision_pub = node.create_publisher(AgentDecision, '/fleet/agent/decision', EVENT)
        self.receive_pub = node.create_publisher(AgentReceiveState, '/fleet/agent/receive_state',
                                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                                            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(AgentPlan, f'/fleet/agent/{CENTRAL}/plan', lambda m: self.on_plan(CENTRAL, m),
                                 EVENT, callback_group=node.group)
        self.robot_pubs = {}
        for agent_id, a in self.robot_agents.items():
            robot = a['robot_id']
            # 그 로봇 범위만 담은 snapshot(계약의 /ax/robot_<n>/agent/snapshot)
            self.robot_pubs[robot] = node.create_publisher(FleetSnapshot, f'/{robot}/agent/snapshot', STATE)
            node.create_subscription(AgentProposal, f'/fleet/agent/{agent_id}/proposal',
                                     lambda m, i=agent_id: self.on_proposal(i, m), EVENT, callback_group=node.group)
            if a['role'] == 'MANIPULATOR':
                node.create_subscription(CandidateSet, f'/{robot}/perception/grasp_candidates',
                                         lambda m, r=robot: self.on_candidates(r, m), 10, callback_group=node.group)
            else:
                node.create_subscription(LoadState, f'/{robot}/load_state', lambda m, r=robot: self.on_load(r, m), 10,
                                         callback_group=node.group)
        self.bound = {f'agent_{rid}': b for rid, b in seat_bindings(node.fleet, node.team_ids).items()}
        for agent in agents:
            self.publish_receiver(agent)
        node.record('agent_mode', mode=mode, agents=agents, bindings=self.bound)
        node.get_logger().info(f'Agent 창구 시작: 모드 {mode}, 등록된 Agent {agents}, 자리에 앉은 Agent {sorted(self.bound)}')

    # ── 결합: Agent ↔ 팀 자리(설계 5.2절 "예비 투입 시 실제 robot_id·배정 세대·Agent 권한을 결합") ──────────
    def scope(self, agent_id):
        """로봇별 Agent의 지금 권한 범위: 등록 정보에 결합(팀·자리·배정 세대)을 더한 것. 자리에 없으면 None."""
        b = self.bound.get(agent_id)
        return dict(self.robot_agents[agent_id], **b) if b else None

    def sync_bindings(self):
        """Fleet의 자리 배정과 결합을 맞춘다. 예비 재배정·사후 조치 복귀 뒤(작업 관리가 바로 부른다)와 snapshot을 낼 때 부른다.
        결합이 바뀐 Agent는 수신 세대를 올린다: 그 전에 보낸 제안은 STALE_GENERATION으로 거절된다(위반이 아니다).
        같은 팀에서 자리를 지킨 Agent도 배정 세대가 올라 결합이 바뀐 것으로 본다(옛 배정을 근거로 한 제안이므로).
        격리는 그대로 둔다(자리가 바뀌었다고 풀리지 않는다). 후보 선호는 자리가 바뀐 로봇의 것만 버린다(그 장면은 이제 이 팀의
        것이 아니다). 자리를 지킨 조작 로봇의 선호는 장면이 그대로라 둔다.
        Agent끼리 기억을 넘기지 않는다: 이어지는 것은 작업 관리가 가진 작업·보류·예산·원장뿐이다."""
        with self.node.lock:
            now = {f'agent_{rid}': b for rid, b in seat_bindings(self.node.fleet, self.node.team_ids).items()}
            changed = [(a, self.bound.get(a), now.get(a)) for a in self.robot_agents if self.bound.get(a) != now.get(a)]
            self.bound = now
        for agent_id, old, new in changed:
            r = self.receivers[agent_id]
            r['generation'] += 1
            robot = self.robot_agents[agent_id]['robot_id']
            moved = [(b or {}).get(k) for b in (old, new) for k in ('team_id', 'seat')]
            moved = moved[:2] != moved[2:]
            dropped = sorted(t for t, p in self.preferences.items() if moved and p['robot'] == robot)
            for task_id in dropped:
                del self.preferences[task_id]
            self.node.record('agent_binding', agent=agent_id, robot=robot, old=old or {}, new=new or {},
                             receive_generation=r['generation'], quarantined=r['state'] == AgentReceiveState.QUARANTINED,
                             dropped_preferences=dropped)
            where = lambda b: f'{b["team_id"]}/{b["seat"]}(세대 {b["generation"]})' if b else '자리 없음'
            self.node.get_logger().warn(f'[Agent {agent_id}] 결합 {where(old)} → {where(new)}, 수신 세대 {r["generation"]}'
                                        + (' — 격리는 그대로' if r['state'] == AgentReceiveState.QUARANTINED else ''))
            self.publish_receiver(agent_id)

    # ── 로봇별 관측 ─────────────────────────────────────────────────────
    def on_candidates(self, robot, msg):
        self.candidates[robot] = (json.loads(json.dumps(message_to_ordereddict(msg))), boottime())

    def on_load(self, robot, msg):
        load = json.loads(json.dumps(message_to_ordereddict(msg)))
        load['slot_range_m'] = [-1.0 if r != r else r for r in load['slot_range_m']]      # NaN은 JSON에 넣을 수 없다
        self.loads[robot] = load

    def candidate_object(self, robot, team, held, received):
        """후보 묶음이 어느 물체의 것인가. 인식만으로는 모르므로 작업 관리의 상태로 정한다. 모르면 빈 글이다.
          1. 묶음에 물체 ID가 이미 있으면 그것(인식 쪽이 물체를 아는 경우)
          2. 그 로봇이 작업대에서 집는 중이고, 묶음이 그 집기를 시작한 뒤에 왔으면 그 집기의 물체
          3. 그 팀에 아직 싣지 않은 작업이 하나뿐이면 그 작업의 물체(작업대에 있을 상자가 하나뿐이다)
        물체 ID가 없으면 조작 로봇 Agent가 어느 작업에 대한 의견인지 몰라, 끝나지 않은 첫 작업을 대상으로 적었다.
        두 번째 상자를 집을 때 첫 작업이 아직 끝나지 않아 '같은 의견'으로 걸러졌다(운송 시나리오)."""
        if held.get('object_id'):
            return held['object_id']
        n = self.node
        with n.lock:
            picking = n.picking.get(robot)
            if picking and received >= picking[1]:
                return picking[0]
            waiting = [t['object'] for t in n.tasks.values() if t['state'] in OPEN_STATES and t['step'] in ('', 'LOAD')
                       and (t['team'] == team['team_id'] or (not t['team'] and t['source'] == team['station_id']))]
        return waiting[0] if len(waiting) == 1 else ''

    def preference_for(self, robot, task_id, since):
        """집기 Goal에 실을 후보 선호. 설계 7.13절: Goal을 보낼 때 이미 도착한 유효한 의견만, 그 Agent가 ACTIVE일 때만.
        결과: (선호 dict 또는 None, 사유). 기다리지 않는다: 없거나 늦었거나 낡았으면 None이고, 조작 쪽은 기본 후보로 집는다.
          since  관측을 시작한 단조 시각. 그 전에 온 의견은 의견의 근거가 된 후보 묶음(묶음 ID와 장면 revision)이 지금도
                 그대로일 때만 쓴다(같은 상자를 다시 집을 때. Agent는 같은 의견을 되풀이해 보내지 않는다).
                 처음에는 since 전의 의견을 모두 버렸는데, 집기를 다시 시도할 때 의견이 매번 버려졌다(비교 시험)."""
        agent_id = f'agent_{robot}'
        if self.receivers.get(agent_id, {}).get('state') != AgentReceiveState.ACTIVE:
            return None, 'AGENT_NOT_ACTIVE'
        if agent_id not in self.bound:
            return None, 'AGENT_NOT_BOUND'
        p = self.preferences.get(task_id)
        if p is None or p['robot'] != robot:
            return None, 'NO_OPINION'
        held = self.candidates.get(robot)
        if not held or not held[0]['valid'] or boottime() - held[1] > CANDIDATE_MAX_AGE:
            return None, 'NO_CURRENT_CANDIDATE_SET'
        if (held[0]['candidate_set_id'], int(held[0]['scene_revision'])) != (p['candidate_set_id'], p['scene_revision']):
            return None, 'CANDIDATE_SET_CHANGED'
        return dict(p), 'OK' if p['received'] >= since else 'OK_SAME_SCENE'

    def robot_snapshot(self, snapshot, agent):
        """전체 snapshot에서 한 로봇의 범위만 남기고, 그 로봇의 후보 묶음과 적재 판정을 더한다. agent는 결합이 있는 범위(scope)."""
        robot, team_id = agent['robot_id'], agent['team_id']
        team = next(t for t in snapshot['teams'] if t['team_id'] == team_id)
        scoped = dict(snapshot_id=snapshot['snapshot_id'], schema_version=snapshot['schema_version'], mode=snapshot['mode'],
                      teams=[team], robots=[r for r in snapshot['robots'] if r['team_id'] == team_id],
                      tasks=[t for t in snapshot['tasks'] if t['team_id'] == team_id
                             or (not t['team_id'] and t['source_location_id'] == team['station_id'])],
                      corridors=[], slots=[], candidate_sets=[], loads=[],
                      missing_sources=[m for m in snapshot['missing_sources'] if m.startswith(f'{robot}/')],
                      map_revision=snapshot['map_revision'], map_ok=snapshot['map_ok'],
                      locations=[loc for loc in snapshot['locations'] if team_id in loc['team_ids']])
        held = self.candidates.get(robot)
        if agent['role'] == 'MANIPULATOR':
            if held and held[0]['valid'] and boottime() - held[1] <= CANDIDATE_MAX_AGE:
                scoped['candidate_sets'] = [dict(held[0], object_id=self.candidate_object(robot, team, held[0], held[1]))]
            else:
                scoped['missing_sources'].append(f'{robot}/grasp_candidates')
        elif robot in self.loads:
            scoped['loads'] = [self.loads[robot]]
        else:
            scoped['missing_sources'].append(f'{robot}/load_state')
        scoped['holds'] = self.seat_holds(f'{team_id}/{agent["seat"]}')
        return scoped

    def seat_holds(self, seat):
        """이 자리의 Agent가 걸어 아직 진행 중인 보류(로봇별 snapshot에 싣는다). Agent는 이것만 재검토 요청할 수 있다."""
        book = getattr(self.node, 'book', None)
        if book is None:
            return []
        with self.node.lock:
            return [{k: copy.deepcopy(h[k]) for k in HOLD_FIELDS} for h in book.active()
                    if h['source'] == 'AGENT' and h.get('agent_seat') == seat]

    def grasp_ok(self, robot):
        """집기 어려움(GRASP_UNLIKELY) 보류가 풀릴 만한가: 지금 후보 묶음에서 가장 좋은 후보의 성공 확률이 기준 이상인가."""
        held = self.candidates.get(robot)
        if not held or not held[0]['valid'] or boottime() - held[1] > CANDIDATE_MAX_AGE:
            return False, '지금 유효한 후보 묶음이 없다'
        known = [c['success_probability'] for c in held[0]['candidates'] if c['success_probability'] >= 0]
        best = max(known) if known else None
        if best is None or best < GRASP_UNLIKELY_BELOW:
            return False, f'가장 좋은 후보의 성공 확률이 아직 낮다({best if best is not None else "모름"})'
        return True, f'가장 좋은 후보의 성공 확률 {best:.2f}'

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
                              tray_capacity=int(n.tray_capacity), rack_ids=list(team['slots']), stopped=stopped,
                              handover_locked=bool(n.in_handover.get(team_id))))
            busy = any(task['team'] == team_id and task['state'] in BUSY_STATES for task in n.tasks.values())
            for robot, role in ((m, 'MANIPULATOR'), (t, 'TRANSPORTER')):
                fault = n.halted.get(robot) or (n.stopped.get(team_id) if stopped else '')
                robots.append(dict(robot_id=robot, team_id=team_id, role=role,
                                   availability='FAULT' if fault else ('BUSY' if busy else 'AVAILABLE'),
                                   fault_reason=fault or '', pose_known=robot in n.poses,
                                   battery_percent=float(n.battery.get(robot, -1.0)),
                                   battery_low=bool(n.battery_low.get(robot, False)),
                                   assignment_generation=int(n.fleet.generation[team_id])))
                if robot not in n.poses:
                    missing.append(f'{robot}/amcl_pose')
                if robot not in n.battery:
                    missing.append(f'{robot}/battery_state')
            for slot in n.site.destination_slots(team_id):
                if slot in n.inventory:
                    state, obj, task_id = SlotState.STATE_OCCUPIED, n.inventory[slot], ''
                elif slot in n.reserved:
                    state, obj, task_id = SlotState.STATE_RESERVED, '', n.reserved[slot]
                elif not n.locations.active(slot):
                    # 비활성 빈 자리(E-32): FREE로 보이면 Agent·규칙 계획이 목적지로 고를 수 있다
                    state, obj, task_id = SlotState.STATE_INACTIVE, '', ''
                else:
                    state, obj, task_id = SlotState.STATE_FREE, '', ''
                slots.append(dict(location_id=slot, team_id=team_id, state=state, object_id=obj, task_id=task_id))
        # 자리에 없는 Fleet의 로봇(예비, 고장으로 자리에서 내린 로봇): 팀 없이 담는다. 중앙 Agent는 보기만 하고 계획에 쓸 수
        # 없다(팀 밖의 로봇은 TARGET_OUT_OF_SCOPE). docs/agent.md "4대로 넓히는 조건" 5
        seated = {r['robot_id'] for r in robots}
        for rid, f in sorted(n.fleet.robots.items()):
            if rid in seated:
                continue
            availability = 'FAULT' if n.halted.get(rid) else FLEET_AVAILABILITY.get(f['state'], 'BUSY')
            robots.append(dict(robot_id=rid, team_id='', role=f['role'], availability=availability,
                               fault_reason=(f.get('fault') or n.halted.get(rid) or '') if availability == 'FAULT' else '',
                               pose_known=rid in n.poses, battery_percent=float(n.battery.get(rid, -1.0)),
                               battery_low=bool(n.battery_low.get(rid, False)), assignment_generation=0))
        tasks = [dict(task_id=tid, receipt_event_id=t['receipt'], object_id=t['object'], team_id=t['team'],
                      assignment_generation=t['generation'], state=t['state'], step=t['step'],
                      source_location_id=t['source'], destination_location_id=t['destination'], message=t['message'],
                      source_location_revision=int(t.get('source_revision', 0)),
                      destination_location_revision=int(t.get('destination_revision', 0)),
                      map_revision=int(t.get('map_revision', 0)))
                 for tid, t in ((tid, n.tasks[tid]) for tid in n.order)]
        # 등록 지점(설계 7.12절, E-32): ID·종류·팀·revision·활성만. 좌표는 Agent에 보이지 않는다
        locations = [dict(location_id=loc, kind=int(e['kind']), team_ids=list(e['teams']), revision=int(e['revision']),
                          active=bool(e['active'])) for loc, e in sorted(n.locations.to_dict().items())]
        corridors = [dict(corridor_id=cid, state=c['state'], owner_robot_id=c['owner'], active_grant_id=c['grant'],
                          corridor_revision=c['revision'], weight=float(c.get('weight', 0.0)),
                          closed=float(c.get('weight', 0.0)) >= 100.0) for cid, c in sorted(n.corridors.items())]
        return dict(schema_version=SCHEMA_VERSION, mode=MODES[self.mode], teams=teams, robots=robots, tasks=tasks,
                    corridors=corridors, slots=slots, missing_sources=sorted(missing),
                    map_revision=int(n.map['map_revision']), map_ok=bool(n.map['ok']), locations=locations)

    @staticmethod
    def relevant(snapshot):
        """계획에 영향을 주는 내용만 추린 것의 지문. 잔량 수치, 단계 이름, 메시지, 통로 revision처럼
        계획을 바꾸지 않는 값은 뺀다(그런 값이 바뀔 때마다 snapshot_id가 올라 계획이 낡은 것이 되지 않도록)."""
        s = json.loads(json.dumps(snapshot))
        for team in s['teams']:
            team.pop('handover_locked', None)     # 싣고 내릴 때마다 바뀐다. 다음 회차의 계획과는 무관하다
        for robot in s['robots']:
            robot.pop('battery_percent')
        for task in s['tasks']:
            task.pop('step'), task.pop('message')
        for corridor in s['corridors']:
            corridor.pop('corridor_revision'), corridor.pop('active_grant_id')
        return hashlib.sha256(json.dumps(s, sort_keys=True).encode()).hexdigest()

    @staticmethod
    def team_digests(snapshot):
        """팀 영역별 지문(설계 "상태 수락은 snapshot_id와 영역별 revision·배정 세대 대조를 주 조건으로 한다").
        그 팀의 계획·제안에 영향을 주는 것만 담는다: 팀(인계 잠금 제외), 팀 로봇(잔량 수치 제외, 배정 세대 포함),
        팀의 작업과 그 팀 입고 지점의 미배정 작업(단계·메시지 제외), 팀의 자리, 팀 로봇의 빠진 입력, 통로 폐쇄 여부, 모드.
        통로의 점유는 넣지 않는다: 다른 팀의 운행으로 늘 바뀌고, 통로는 실행 때 허가를 따로 받는다.
        두 팀 운영에서 다른 팀 입고 도크에 상자가 들어올 때마다 snapshot_id가 올라, 추론 10초 남짓의 중앙 계획이
        모두 낡은 것이 됐다(docs/agent.md "실제 LLM으로 운송 시나리오")."""
        s = json.loads(json.dumps(snapshot))
        closed = sorted(c['corridor_id'] for c in s['corridors'] if c.get('closed'))
        out = {}
        for team in s['teams']:
            tid = team['team_id']
            robots = [{k: v for k, v in r.items() if k != 'battery_percent'} for r in s['robots'] if r['team_id'] == tid]
            mine = tuple(f"{r['robot_id']}/" for r in robots)
            area = dict(mode=s['mode'], closed=closed,
                        team={k: v for k, v in team.items() if k != 'handover_locked'}, robots=robots,
                        tasks=[{k: v for k, v in t.items() if k not in ('step', 'message')} for t in s['tasks']
                               if t['team_id'] == tid or (not t['team_id'] and t['source_location_id'] == team['station_id'])],
                        slots=[x for x in s['slots'] if x['team_id'] == tid],
                        missing=[m for m in s['missing_sources'] if m.startswith(mine)],
                        map=(s.get('map_revision'), s.get('map_ok')),
                        locations=[x for x in s.get('locations', []) if tid in x['team_ids']])
            out[tid] = hashlib.sha256(json.dumps(area, sort_keys=True).encode()).hexdigest()
        return out

    def area_unchanged(self, snapshot_id, team_id):
        """snapshot_id 때와 지금, 그 팀 영역이 같은가. 그때의 기록이 없으면(오래됐거나 모르는 번호) 같지 않은 것으로 본다:
        최신성이 불명확하면 승인하지 않는다."""
        then, now = self.areas.get(snapshot_id), self.areas.get(self.snapshot_id)
        return bool(then and now and team_id and team_id in then and then[team_id] == now.get(team_id))

    def refresh(self):
        """상태를 다시 묶고, 내용이 바뀌었으면 snapshot_id를 올린다. 최신 snapshot(사전)을 돌려준다."""
        with self.node.lock:
            snapshot = self.build()
            digest = self.relevant(snapshot)
            if digest != self.digest:
                self.snapshot_id += 1
                self.digest = digest
                # 팀 영역 지문은 번호마다 남긴다(영역은 relevant에 든 값만 쓰므로 번호가 같으면 영역도 같다)
                self.areas[self.snapshot_id] = self.team_digests(snapshot)
                while len(self.areas) > AREA_HISTORY:
                    self.areas.popitem(last=False)
            snapshot['snapshot_id'] = self.snapshot_id
            self.snapshot = snapshot
            return snapshot

    def publish(self):
        """작업 관리가 상태를 낼 때마다(1 Hz와 상태가 바뀔 때) 부른다."""
        self.sync_bindings()
        snapshot = self.refresh()
        msg = FleetSnapshot(stamp=self.node.get_clock().now().to_msg())
        # set_message_fields는 넘겨받은 사전 안의 목록을 메시지 객체로 바꿔 놓는다. 그래서 로봇별 snapshot을 먼저 만들고,
        # 메시지로 바꿀 때는 복사본을 넘긴다(보관 중인 snapshot과 후보 묶음이 망가지지 않게).
        # 자리에 앉은 Agent에게만 낸다: 자리에 없는 Agent는 snapshot을 받지 않으므로 추론하지 않는다(설계 13.2절 호출 정책)
        scoped = {self.robot_agents[a]['robot_id']: self.robot_snapshot(snapshot, self.scope(a)) for a in sorted(self.bound)}
        set_message_fields(msg, copy.deepcopy(snapshot))
        self.snapshot_pub.publish(msg)
        for robot, content in scoped.items():
            out = FleetSnapshot(stamp=msg.stamp)
            set_message_fields(out, copy.deepcopy(content))
            self.robot_pubs[robot].publish(out)

    # ── 수신 상태 ───────────────────────────────────────────────────────
    def publish_receiver(self, agent):
        r = self.receivers[agent]
        # 자리에 없는 로봇별 Agent는 사유 칸에 UNBOUND를 적는다(격리 사유가 있으면 그것을 앞세운다)
        unbound = agent != CENTRAL and agent not in self.bound
        self.receive_pub.publish(AgentReceiveState(sender_agent_id=agent, agent_receive_generation=r['generation'],
                                                   state=r['state'], reason_code=r['reason'] or ('UNBOUND' if unbound else ''),
                                                   violations=r['violations']))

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

    # ── 접수 공통: 발신자·수신 세대·빈도 ────────────────────────────────
    def gate(self, agent, msg):
        """계획·제안이 내용 검증으로 넘어가도 되는가. 되면 ('', ''), 아니면 (사유 코드, 구체 사유)."""
        r = self.receivers[agent]
        now = boottime()
        if r['state'] != AgentReceiveState.ACTIVE:
            return 'RECEIVER_NOT_ACTIVE', ''
        if agent != CENTRAL and agent not in self.bound:
            # 자리에 없는 로봇별 Agent: 권한이 없다. 자리가 막 바뀐 뒤 도착했을 수 있어 위반으로 세지 않지만,
            # 되풀이하면 빈도 제한이 이 Agent만 격리한다(docs/agent.md "4대로 넓히는 조건" 1)
            r['arrivals'] = [t for t in r['arrivals'] if now - t < RATE_WINDOW] + [now]
            if len(r['arrivals']) > RATE_LIMIT:
                return 'RATE_LIMITED', f'{len(r["arrivals"])}/{RATE_WINDOW:.0f}s'
            return 'RECEIVER_NOT_ACTIVE', 'UNBOUND'
        late = self.node.time_invalid()
        if late:
            # 시간이 무효인 동안 온 계획·제안은 받지 않는다(설계 E-16: 단조 시계 기한·상태 revision으로 거절, 만료 상태의 재개 없음)
            return 'TIME_INVALID', late
        if msg.sender_agent_id != agent or not msg.agent_session_id:
            return 'AUTH_FAILED', f'SENDER:{msg.sender_agent_id}'
        if msg.agent_receive_generation != r['generation']:
            return 'STALE_GENERATION', f'{msg.agent_receive_generation}!={r["generation"]}'
        r['arrivals'] = [t for t in r['arrivals'] if now - t < RATE_WINDOW] + [now]
        if len(r['arrivals']) > RATE_LIMIT:
            return 'RATE_LIMITED', f'{len(r["arrivals"])}/{RATE_WINDOW:.0f}s'
        return '', ''

    def note_session(self, agent, msg):
        r = self.receivers[agent]
        if msg.agent_session_id != r['session']:
            # 세션이 바뀌었다(Agent가 다시 떴다). 실제 인증이 없어 기록만 한다
            self.node.record('agent_session', agent=agent, session=msg.agent_session_id, previous=r['session'])
            r['session'] = msg.agent_session_id

    # ── 제안 접수(로봇별 Agent) ─────────────────────────────────────────
    def on_proposal(self, agent_id, msg):
        agent = self.robot_agents[agent_id]
        proposal = json.loads(json.dumps(message_to_ordereddict(msg)))
        full = self.refresh()
        scope = self.scope(agent_id)
        snapshot = (self.robot_snapshot(full, scope) if scope
                    else dict(snapshot_id=full['snapshot_id'], candidate_sets=[]))   # 자리에 없으면 gate가 거절한다
        action = ACTIONS.get(msg.action, f'UNKNOWN({msg.action})')
        reason, detail = self.gate(agent_id, msg)
        ok = not reason
        if ok:
            ok, reason, detail = validate_proposal(proposal, snapshot, scope, self.area_unchanged)
        hold_id, merged = '', False
        if ok and action == 'REQUEST_HOLD':
            # 예산은 자리마다 센다: 예비 재배정으로 로봇이 바뀌어도 같은 작업의 예산이 새로 생기지 않는다
            ok, hold_id, merged = self.holds.take(agent_id, msg.task_id, msg.reason_code,
                                                  seat=f'{scope["team_id"]}/{scope["seat"]}')
            if not ok:                                 # 예산 소진은 위반이 아니다(설계 5.3절): 거절만 하고 격리로 세지 않는다
                reason, detail, hold_id = 'BUDGET_EXHAUSTED', hold_id, ''
        if ok:
            self.note_session(agent_id, msg)
        decision, budget_id = AgentDecision.REJECTED, hold_id
        if ok and self.mode == 'ASSISTED' and action == 'PREFER_CANDIDATE':
            # ASSISTED(발신자 인증 VERIFIED): 검증을 통과한 후보 선호는 다음 집기 Goal에 실린다(조작 서버가 다시 확인하고 정한다)
            decision, reason, detail = AgentDecision.ACCEPTED, 'OK', ''
        elif ok and self.mode == 'ASSISTED' and action == 'REQUEST_HOLD':
            ok, reason, detail, hold_id = self.place_hold(agent_id, agent, scope, msg, budget_id, merged)
            decision = AgentDecision.ACCEPTED if ok else AgentDecision.REJECTED
        elif ok and self.mode == 'ASSISTED' and action == 'REQUEST_RESUME_REVIEW':
            hold_id = hold_evidence(proposal)[0]
            ok, reason, detail = self.request_review(agent_id, scope, msg, hold_id)
            decision = AgentDecision.ACCEPTED if ok else AgentDecision.REJECTED
        elif ok and action in LOCATION_ACTIONS:
            # 등록 지점 이동·대기(E-32): 어느 모드에서도 검증해 기록만 한다. 이동은 작업 관리의 규칙이 정한다
            decision, reason, detail = AgentDecision.RECORDED_ONLY, 'MODE_RECORD_ONLY', 'NOT_EXECUTED'
        elif ok:
            # ADVISORY: 기록만 한다. 보류 요청은 실제로 단계를 막지 않는다
            decision, reason = AgentDecision.RECORDED_ONLY, 'MODE_RECORD_ONLY'
            detail = f'SAME_AS:{hold_id}' if merged else hold_id
        self.decision_pub.publish(AgentDecision(
            sender_agent_id=agent_id, proposal_id=msg.proposal_id, snapshot_id=msg.snapshot_id, decision=decision,
            reason_code=reason, detail=detail))
        fields = dict(agent=agent_id, robot=agent['robot_id'], role=agent['role'],
                      seat=f'{scope["team_id"]}/{scope["seat"]}' if scope else '', proposal_id=msg.proposal_id,
                      action=action, task_id=msg.task_id, proposal_reason=msg.reason_code, snapshot_id=msg.snapshot_id,
                      current_snapshot_id=snapshot['snapshot_id'], evidence=list(msg.evidence_state_ids),
                      decision=('ACCEPTED' if decision == AgentDecision.ACCEPTED else 'RECORDED_ONLY') if ok else 'REJECTED',
                      reason=reason, detail=detail, hold_id=hold_id, budget_hold_id=budget_id, mode=self.mode,
                      explanation=msg.explanation[:300])
        if action in LOCATION_ACTIONS:
            fields.update(location_id=msg.location_id, location_revision=int(msg.location_revision),
                          map_revision=int(msg.map_revision))
        if action == 'PREFER_CANDIDATE':
            # 조작 쪽이 의견 없이 고를 후보(기본 순위의 첫째)와 견준다
            held = next((s for s in snapshot['candidate_sets'] if s['candidate_set_id'] == msg.candidate.candidate_set_id), None)
            default = held['default_ranking'][0] if held and held['default_ranking'] else ''
            fields.update(candidate_set_id=msg.candidate.candidate_set_id, candidate_id=msg.candidate.candidate_id,
                          default_candidate=default, same_as_default=bool(default) and default == msg.candidate.candidate_id,
                          probabilities={c['candidate_id']: round(c['success_probability'], 3) for c in held['candidates']} if held else {})
        self.node.record('agent_proposal', **fields)
        if ok and action == 'PREFER_CANDIDATE':
            # 검증을 통과한 가장 최근의 후보 선호(작업마다). 시뮬레이션 시험용 모드에서 작업 관리가 집기 Goal에 실을지
            # 정할 때 본다(preference_for). ADVISORY에서는 보관만 하고 쓰지 않는다
            self.preferences[msg.task_id] = dict(
                agent=agent_id, robot=agent['robot_id'], proposal_id=msg.proposal_id,
                candidate_set_id=msg.candidate.candidate_set_id, candidate_id=msg.candidate.candidate_id,
                scene_revision=int(msg.candidate.scene_revision), received=boottime())
        log = self.node.get_logger()
        if ok:
            what = (f'{msg.candidate.candidate_id}' + ('' if fields.get('same_as_default') else f' (기본은 {fields.get("default_candidate")})')
                    if action == 'PREFER_CANDIDATE' else msg.reason_code)
            done = '반영(ASSISTED)' if decision == AgentDecision.ACCEPTED else f'기록({self.mode})'
            what = what if action != 'REQUEST_RESUME_REVIEW' else hold_id
            what = f'{msg.location_id} r{msg.location_revision}' if action in LOCATION_ACTIONS else what
            log.info(f'[Agent {agent_id}] 제안 {msg.proposal_id} {done}: {action} {what} {detail}'.rstrip())
        else:
            log.warn(f'[Agent {agent_id}] 제안 {msg.proposal_id} 거절: {reason} {detail}')
            if reason in VIOLATIONS:
                self.violation(agent_id, reason)

    def place_hold(self, agent_id, agent, scope, msg, budget_id, merged):
        """ASSISTED의 보류 요청을 팀 보류로 건다(설계 E-24-A). 결과: (반영했는가, 사유 코드, 구체 사유, 장부의 hold_id).
        같은 자리가 같은 작업·사유로 다시 보낸 것은 이미 건 보류로 합친다. 그 보류가 이미 끝났으면 예산을 쓴 것이라 거절한다
        (풀린 뒤 같은 사유로 다시 막으려면 운영자 보류를 쓴다)."""
        seat = f'{scope["team_id"]}/{scope["seat"]}'
        if merged:
            placed = self.placed.get(budget_id, '')
            with self.node.lock:
                hold = self.node.book.holds.get(placed)
                active = hold is not None and hold['state'] in hb.ACTIVE
            if active:
                return True, 'OK', f'SAME_AS:{placed}', placed
            return False, 'BUDGET_EXHAUSTED', f'HOLD_ENDED:{placed or budget_id}', placed
        hold = self.node.hold_team(scope['team_id'], msg.reason_code, f'Agent {agent_id}: {msg.explanation[:200]}',
                                   source='AGENT', auto=False, time_limit=self.hold_limit, review_on_timeout=True,
                                   extra=dict(agent=agent_id, agent_robot=agent['robot_id'], agent_seat=seat,
                                              proposal_id=msg.proposal_id, budget_hold_id=budget_id))
        self.placed[budget_id] = hold['hold_id']
        if hold.get('budget_hold_id') != budget_id:
            # 같은 팀·같은 사유의 보류가 이미 진행 중이었다(다른 출처). 그것이 팀을 막고 있으므로 따로 걸지 않는다
            return True, 'OK', f'SAME_AS:{hold["hold_id"]}', hold['hold_id']
        return True, 'OK', hold['hold_id'], hold['hold_id']

    def request_review(self, agent_id, scope, msg, hold_id):
        """ASSISTED의 재검토 요청: 같은 자리가 건 진행 중 보류만 받는다. 받으면 다음 판정에서 사유와 재개 조건을 다시 보고,
        맞지 않으면 보류를 유지한다(설계 E-09). 결과: (받았는가, 사유 코드, 구체 사유)."""
        seat = f'{scope["team_id"]}/{scope["seat"]}'
        n = self.node
        with n.lock:
            hold = n.book.holds.get(hold_id)
            if hold is None or hold['source'] != 'AGENT' or hold.get('agent_seat') != seat:
                # snapshot을 받은 뒤 자리가 바뀌었거나 보류가 바뀌었다. 위반으로 세지 않는다
                accepted, message = False, f'NOT_OWN_HOLD:{hold_id}'
            else:
                accepted, message = n.book.request_review(hold_id)
        n.record('resume_review', hold_id=hold_id, accepted=accepted, message=message, source='AGENT', agent=agent_id,
                 proposal_id=msg.proposal_id)
        if not accepted:
            return False, 'PRECONDITION_FAILED', message if message.startswith('NOT_OWN') else f'HOLD_NOT_ACTIVE:{hold_id}'
        return True, 'OK', hold_id

    # ── 계획 접수(중앙 Agent) ───────────────────────────────────────────
    def on_plan(self, agent, msg):
        plan = json.loads(json.dumps(message_to_ordereddict(msg)))
        snapshot = self.refresh()
        reason, detail = self.gate(agent, msg)
        ok = not reason
        if ok:
            ok, reason, detail = validate(plan, snapshot, self.area_unchanged)
        if ok:
            self.note_session(agent, msg)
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
