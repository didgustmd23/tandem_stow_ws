"""로봇별 Agent의 제안(AgentProposal)을 검증한다(설계 5.2·7.6·7.13절에서 D가 맡는 부분). ROS에 기대지 않는 순수 함수다.

로봇별 Agent는 자기 로봇의 상황을 해석해 의견만 낸다. 전체 계획이나 다른 로봇의 일은 제안할 수 없다.

  역할          받을 수 있는 제안                                             보류 요청에 쓸 수 있는 사유
  MANIPULATOR   NO_ACTION, PREFER_CANDIDATE, REQUEST_HOLD, REQUEST_RESUME_REVIEW   GRASP_UNLIKELY
  TRANSPORTER   NO_ACTION, REQUEST_HOLD, REQUEST_RESUME_REVIEW                     BATTERY_LOW, LOAD_UNCONFIRMED
  두 역할 모두   MOVE_TO_LOCATION, WAIT_AT_LOCATION(등록 지점 ID만. 검증해 기록만 하고 실행하지 않는다, E-32)

지점 이동·대기 제안은 location_id로 팀 범위의 등록 지점 하나를 든다. 어댑터가 그 지점의 revision과 지도 revision을
채운다. 지금 것과 다르면 STALE_SNAPSHOT, 팀 밖이거나 모르는 지점이면 TARGET_OUT_OF_SCOPE, 비활성 지점이거나 지도가
맞지 않으면 PRECONDITION_FAILED다(지점 전용 코드는 D-19에 없어 구체 사유에 담는다). 좌표는 받지 않는다.

재검토 요청(REQUEST_RESUME_REVIEW)은 근거로 보류 하나(hold:<hold_id>)를 든다. 그 로봇 범위의 snapshot에 있는 보류, 곧
같은 자리의 Agent가 걸어 아직 진행 중인 보류만 가리킬 수 있다(남의 보류는 EVIDENCE_MISMATCH). 재개 명령이 아니다:
작업 관리가 사유와 재개 조건을 다시 판정하고, 맞지 않으면 보류를 유지한다(설계 E-09).

검사 순서(계획 검증기와 같다. 하나라도 걸리면 거절한다. 사유 코드는 계약 D-19)
  1 형식    SCHEMA_INVALID        모르는 제안 종류, 빠진 필드, 종류에 맞지 않는 필드
  2 최신성  STALE_SNAPSHOT        근거로 든 snapshot이 지금 것이 아니다
  3 대상    TARGET_OUT_OF_SCOPE   다른 팀, 다른 로봇, 없는 작업
  4 권한    PERMISSION_DENIED     그 역할이 낼 수 없는 제안 종류나 사유
  5 근거    STALE_SNAPSHOT        근거로 든 후보 묶음이 사라졌거나 장면이 바뀌었다(권한이 있는 제안일 때만 여기까지 온다)
            EVIDENCE_MISMATCH     묶음에 없는 후보, 상태가 뒷받침하지 않는 보류 요청, 없는 근거 상태 ID
  6 전제    PRECONDITION_FAILED   끝난 작업에 대한 요청, 대상 작업이 없는 요청

보류 접수 예산(작업마다 받는 보류 요청의 상한)은 상태가 필요해서 여기가 아니라 창구(agent_desk.py)가 센다.
검증 통과가 제안이 옳다는 뜻은 아니다. ADVISORY에서는 어떤 제안도 실행에 쓰이지 않는다.
"""

from ts_operations.plan_validator import check_revisions, location_index, location_problem

SCHEMA_VERSION = 1
ACTIONS = {1: 'NO_ACTION', 2: 'ASSIGN_TASK', 3: 'DEFER_TASK', 4: 'RECOMMEND_RETRY', 5: 'RECOMMEND_REASSIGN',
           6: 'RECOMMEND_PRIORITY_CHANGE', 7: 'REQUEST_HOLD', 8: 'REQUEST_RESUME_REVIEW', 9: 'PREFER_CANDIDATE',
           10: 'MOVE_TO_LOCATION', 11: 'WAIT_AT_LOCATION'}
ACTION_IDS = {name: number for number, name in ACTIONS.items()}
LOCATION_ACTIONS = ('MOVE_TO_LOCATION', 'WAIT_AT_LOCATION')
ROLE_ACTIONS = {'MANIPULATOR': ('NO_ACTION', 'PREFER_CANDIDATE', 'REQUEST_HOLD', 'REQUEST_RESUME_REVIEW') + LOCATION_ACTIONS,
                'TRANSPORTER': ('NO_ACTION', 'REQUEST_HOLD', 'REQUEST_RESUME_REVIEW') + LOCATION_ACTIONS}
HOLD_REASONS = {'MANIPULATOR': ('GRASP_UNLIKELY',), 'TRANSPORTER': ('BATTERY_LOW', 'LOAD_UNCONFIRMED')}
# 가장 좋은 후보의 성공 확률이 이보다 낮아야 "집기 어려움"으로 보류를 요청할 수 있다(개발 초깃값)
GRASP_UNLIKELY_BELOW = 0.30
TASK_OPEN = (1, 2, 3, 7)                          # QUEUED, ASSIGNED, RUNNING, RETRY_PENDING: 아직 끝나지 않은 작업
LOAD_UNKNOWN, LOAD_LOST = 3, 4
MAX_TEXT = 1000


class Rejection(Exception):
    def __init__(self, reason_code, detail):
        super().__init__(f'{reason_code}: {detail}')
        self.reason_code, self.detail = reason_code, detail


def validate_proposal(proposal, snapshot, agent, area_unchanged=None):
    """제안을 검증한다. 통과면 (True, 'OK', ''), 아니면 (False, 사유 코드, 구체 사유).
    proposal: AgentProposal을 사전으로 바꾼 것. snapshot: 그 로봇 범위의 snapshot 사전.
    agent: 등록된 발신자 dict(agent_id, robot_id, role, team_id).
    area_unchanged(snapshot_id, team_id): 그 snapshot 때와 지금 그 팀 영역이 같은가(작업 관리가 준다). 없으면 번호만 본다."""
    try:
        action = check_schema(proposal)
        check_fresh(proposal, snapshot, (agent or {}).get('team_id'), area_unchanged)
        check_scope(proposal, snapshot, agent)
        check_permission(proposal, action, agent)
        check_candidate_set(proposal, snapshot, action)
        check_evidence(proposal, snapshot, action, agent)
        check_preconditions(proposal, snapshot, action, agent)
    except Rejection as r:
        return False, r.reason_code, r.detail
    return True, 'OK', ''


def text(proposal, name, required=False):
    value = proposal.get(name, '')
    if not isinstance(value, str) or len(value) > MAX_TEXT:
        raise Rejection('SCHEMA_INVALID', f'NOT_TEXT:{name}')
    if required and not value:
        raise Rejection('SCHEMA_INVALID', f'MISSING:{name}')
    return value


def preference(proposal):
    c = proposal.get('candidate') or {}
    return c.get('candidate_set_id', ''), c.get('candidate_id', ''), c.get('scene_revision', 0)


# ── 1. 형식 ─────────────────────────────────────────────────────────────
def check_schema(proposal):
    if proposal.get('schema_version') != SCHEMA_VERSION:
        raise Rejection('SCHEMA_INVALID', f'SCHEMA_VERSION:{proposal.get("schema_version")}')
    action = ACTIONS.get(proposal.get('action'))
    if action is None:
        raise Rejection('SCHEMA_INVALID', f'UNKNOWN_ACTION:{proposal.get("action")}')
    for name in ('proposal_id', 'team_id', 'target_robot_id', 'reason_code'):
        text(proposal, name, required=True)
    text(proposal, 'task_id'), text(proposal, 'explanation')
    evidence = proposal.get('evidence_state_ids') or []
    if not isinstance(evidence, list) or not all(isinstance(e, str) and e for e in evidence) or len(evidence) > 16:
        raise Rejection('SCHEMA_INVALID', 'EVIDENCE_LIST')
    set_id, candidate_id, _ = preference(proposal)
    if action == 'PREFER_CANDIDATE':
        if not set_id or not candidate_id:
            raise Rejection('SCHEMA_INVALID', 'MISSING:candidate')
    elif set_id or candidate_id:
        raise Rejection('SCHEMA_INVALID', f'CANDIDATE_WITH_{action}')       # 후보는 선호 제안에만 넣는다
    if action in ('PREFER_CANDIDATE', 'REQUEST_HOLD', 'REQUEST_RESUME_REVIEW') and not evidence:
        raise Rejection('SCHEMA_INVALID', 'MISSING:evidence_state_ids')
    if action == 'REQUEST_RESUME_REVIEW' and len(hold_evidence(proposal)) != 1:
        raise Rejection('SCHEMA_INVALID', 'ONE_HOLD_EVIDENCE')            # 재검토는 보류 하나씩 요청한다
    location = text(proposal, 'location_id')
    if action in LOCATION_ACTIONS and not location:
        raise Rejection('SCHEMA_INVALID', 'MISSING:location_id')
    if action not in LOCATION_ACTIONS and location:
        raise Rejection('SCHEMA_INVALID', f'LOCATION_WITH_{action}')       # 지점은 이동·대기 제안에만 넣는다
    return action


def hold_evidence(proposal):
    return [e.partition(':')[2] for e in proposal.get('evidence_state_ids') or [] if e.startswith('hold:')]


def scoped_hold(snapshot, hold_id):
    return next((h for h in snapshot.get('holds', []) if h['hold_id'] == hold_id), None)


# ── 2. 최신성 ───────────────────────────────────────────────────────────
def candidate_set(snapshot, set_id):
    return next((s for s in snapshot.get('candidate_sets', []) if s['candidate_set_id'] == set_id), None)


def check_fresh(proposal, snapshot, team_id='', area_unchanged=None):
    """근거 snapshot이 지금 것이거나, 번호는 올랐어도 자기 팀 영역이 그대로면 통과(계획과 같은 규칙).
    후보 묶음·장면은 따로 본다(check_candidate_set)."""
    if proposal.get('snapshot_id') != snapshot['snapshot_id'] and not (
            area_unchanged and area_unchanged(proposal.get('snapshot_id'), team_id)):
        raise Rejection('STALE_SNAPSHOT', f'{proposal.get("snapshot_id")}!={snapshot["snapshot_id"]}')
    if ACTIONS.get(proposal.get('action')) in LOCATION_ACTIONS:
        check_revisions(proposal.get('map_revision', 0), snapshot,
                        [(proposal.get('location_id'), proposal.get('location_revision', 0))], Rejection)


def check_candidate_set(proposal, snapshot, action):
    """후보 선호가 근거로 든 묶음이 지금 것인가. 권한 검사 뒤에 본다: 후보를 고를 권한이 없는 Agent의 제안은
    묶음이 있든 없든 권한 위반이다."""
    if action == 'PREFER_CANDIDATE':
        set_id, _, revision = preference(proposal)
        current = candidate_set(snapshot, set_id)
        # 발신 쪽 어댑터가 채우는 값이다. 장면이 바뀐 사이에 온 제안일 수 있으므로 위반으로 세지 않는다
        if current is None:
            raise Rejection('STALE_SNAPSHOT', f'CANDIDATE_SET_GONE:{set_id}')
        if revision != current['scene_revision']:
            raise Rejection('STALE_SNAPSHOT', f'SCENE_REVISION:{revision}!={current["scene_revision"]}')


# ── 3. 대상 ─────────────────────────────────────────────────────────────
def check_scope(proposal, snapshot, agent):
    if proposal['team_id'] != agent['team_id']:
        raise Rejection('TARGET_OUT_OF_SCOPE', f'OTHER_TEAM:{proposal["team_id"]}')
    if proposal['target_robot_id'] != agent['robot_id']:
        raise Rejection('TARGET_OUT_OF_SCOPE', f'OTHER_ROBOT:{proposal["target_robot_id"]}')
    location = proposal.get('location_id', '')
    if location and location not in location_index(snapshot):
        # 로봇별 snapshot에는 그 팀의 등록 지점만 있다: 다른 팀 지점, 지어낸 ID, 좌표 문자열은 모두 여기서 걸린다
        raise Rejection('TARGET_OUT_OF_SCOPE', f'UNKNOWN_LOCATION:{location}')
    task_id = proposal.get('task_id', '')
    if task_id:
        task = next((t for t in snapshot['tasks'] if t['task_id'] == task_id), None)
        if task is None:
            raise Rejection('TARGET_OUT_OF_SCOPE', f'UNKNOWN_TASK:{task_id}')
        if task.get('team_id') and task['team_id'] != agent['team_id']:
            raise Rejection('TARGET_OUT_OF_SCOPE', f'TASK_OF_OTHER_TEAM:{task_id}')


# ── 4. 권한 ─────────────────────────────────────────────────────────────
def check_permission(proposal, action, agent):
    if action not in ROLE_ACTIONS.get(agent['role'], ()):
        raise Rejection('PERMISSION_DENIED', f'ACTION_NOT_ALLOWED:{agent["role"]}:{action}')
    if action == 'REQUEST_HOLD' and proposal['reason_code'] not in HOLD_REASONS[agent['role']]:
        raise Rejection('PERMISSION_DENIED', f'HOLD_REASON_NOT_ALLOWED:{agent["role"]}:{proposal["reason_code"]}')


# ── 5. 근거 ─────────────────────────────────────────────────────────────
def evidence_exists(evidence_id, snapshot, agent):
    """근거 상태 ID가 이 snapshot에 실제로 있는 상태를 가리키는가."""
    kind, _, rest = evidence_id.partition(':')
    if kind == 'candidate_set':
        set_id, _, revision = rest.rpartition(':')
        current = candidate_set(snapshot, set_id)
        return current is not None and str(current['scene_revision']) == revision
    if kind == 'battery':
        return rest == agent['robot_id'] and any(r['robot_id'] == rest and r['battery_percent'] >= 0 for r in snapshot['robots'])
    if kind == 'load':
        return rest == agent['robot_id'] and any(l['robot_id'] == rest for l in snapshot.get('loads', []))
    if kind == 'hold':
        return scoped_hold(snapshot, rest) is not None       # 로봇별 snapshot에는 같은 자리가 건 진행 중 보류만 있다
    return False


def best_probability(snapshot):
    """유효한 후보 묶음들에서 가장 높은 성공 확률. 확률을 아는 후보가 없으면 None."""
    known = [c['success_probability'] for s in snapshot.get('candidate_sets', []) if s.get('valid')
             for c in s['candidates'] if c['success_probability'] >= 0]
    return max(known) if known else None


def check_candidate_object(proposal, snapshot, current):
    """후보 묶음의 물체가 제안이 대상으로 든 작업의 물체인가. 묶음의 물체를 모르면 어느 작업에 대한 의견인지 가릴 수
    없으므로 받지 않는다(Agent 창구가 작업 관리의 상태로 물체를 정한다: agent_desk.candidate_object)."""
    obj = current.get('object_id', '')
    if not obj:
        raise Rejection('EVIDENCE_MISMATCH', f'CANDIDATE_OBJECT_UNKNOWN:{current["candidate_set_id"]}')
    task = next((t for t in snapshot['tasks'] if t['task_id'] == proposal.get('task_id', '')), None)
    if task is None or task['object_id'] != obj:
        raise Rejection('EVIDENCE_MISMATCH', f'CANDIDATE_OF_OTHER_OBJECT:{obj}!={task["object_id"] if task else "?"}')


def check_evidence(proposal, snapshot, action, agent):
    for evidence_id in proposal.get('evidence_state_ids') or []:
        if not evidence_exists(evidence_id, snapshot, agent):
            raise Rejection('EVIDENCE_MISMATCH', f'UNKNOWN_EVIDENCE:{evidence_id}')
    if action == 'PREFER_CANDIDATE':
        set_id, candidate_id, _ = preference(proposal)
        current = candidate_set(snapshot, set_id)
        if not current.get('valid'):
            raise Rejection('EVIDENCE_MISMATCH', f'CANDIDATE_SET_INVALID:{set_id}')
        if candidate_id not in [c['candidate_id'] for c in current['candidates']]:
            raise Rejection('EVIDENCE_MISMATCH', f'UNKNOWN_CANDIDATE:{candidate_id}')     # LLM이 지어낸 후보
        check_candidate_object(proposal, snapshot, current)
    elif action == 'REQUEST_HOLD':
        reason, robot = proposal['reason_code'], agent['robot_id']
        if reason == 'GRASP_UNLIKELY':
            sets = [candidate_set(snapshot, e.partition(':')[2].rpartition(':')[0])
                    for e in proposal.get('evidence_state_ids') or [] if e.startswith('candidate_set:')]
            if not sets:
                raise Rejection('EVIDENCE_MISMATCH', 'NO_CANDIDATE_SET_EVIDENCE')
            check_candidate_object(proposal, snapshot, sets[0])
            best = best_probability(snapshot)
            if best is None:
                raise Rejection('EVIDENCE_MISMATCH', 'NO_PROBABILITY')
            if best >= GRASP_UNLIKELY_BELOW:
                raise Rejection('EVIDENCE_MISMATCH', f'GRASP_NOT_UNLIKELY:{best:.2f}')
        elif reason == 'BATTERY_LOW':
            me = next((r for r in snapshot['robots'] if r['robot_id'] == robot), None)
            if me is None or not me.get('battery_low'):
                raise Rejection('EVIDENCE_MISMATCH', 'BATTERY_NOT_LOW')
        elif reason == 'LOAD_UNCONFIRMED':
            team = next((t for t in snapshot['teams'] if t['team_id'] == agent['team_id']), {})
            if team.get('handover_locked'):
                # 싣거나 내리는 중에는 적재 판정이 UNKNOWN을 거친다. 그것은 확인 절차(CONFIRM_LOAD)가 다룬다.
                # 운송 시나리오에 붙였을 때 운송 로봇 Agent가 싣는 동안마다 보류를 요청했다
                raise Rejection('EVIDENCE_MISMATCH', 'LOAD_CHECK_IN_HANDOVER')
            states = [s for l in snapshot.get('loads', []) if l['robot_id'] == robot for s in l['slot_states']]
            if not any(s in (LOAD_UNKNOWN, LOAD_LOST) for s in states):
                raise Rejection('EVIDENCE_MISMATCH', 'LOAD_NOT_UNCONFIRMED')


# ── 6. 전제 ─────────────────────────────────────────────────────────────
def open_tasks(snapshot, team_id):
    return [t for t in snapshot['tasks'] if t['state'] in TASK_OPEN and (not t.get('team_id') or t['team_id'] == team_id)]


def check_preconditions(proposal, snapshot, action, agent):
    if action == 'NO_ACTION':
        return
    if action in LOCATION_ACTIONS:
        problem = location_problem(snapshot, proposal['location_id'])
        if problem:
            raise Rejection('PRECONDITION_FAILED', problem)
        task_id = proposal.get('task_id', '')
        if task_id and next(t for t in snapshot['tasks'] if t['task_id'] == task_id)['state'] not in TASK_OPEN:
            raise Rejection('PRECONDITION_FAILED', f'TASK_NOT_OPEN:{task_id}')
        return                                         # 작업 없이 낼 수 있다(대기 위치 의견 등)
    task_id = proposal.get('task_id', '')
    if action == 'REQUEST_HOLD' and not task_id:
        raise Rejection('PRECONDITION_FAILED', 'HOLD_WITHOUT_TASK')
    if action == 'REQUEST_RESUME_REVIEW':
        hold = scoped_hold(snapshot, hold_evidence(proposal)[0])
        if task_id and task_id not in hold.get('task_ids', []):
            raise Rejection('PRECONDITION_FAILED', f'TASK_NOT_IN_HOLD:{task_id}')
        return                                         # 보류에 걸린 작업은 열린 작업이 아닐 수도 있다(재검토는 보류를 본다)
    if task_id:
        task = next(t for t in snapshot['tasks'] if t['task_id'] == task_id)
        if task['state'] not in TASK_OPEN:
            raise Rejection('PRECONDITION_FAILED', f'TASK_NOT_OPEN:{task_id}')
    elif not open_tasks(snapshot, agent['team_id']):
        raise Rejection('PRECONDITION_FAILED', 'NO_OPEN_TASK')         # 집을 작업이 없는데 후보를 고른다


# ── 보류 접수 예산(설계 5.3절) ──────────────────────────────────────────
class HoldBudget:
    """작업마다 받는 보류 요청의 상한을 센다. 같은 Agent가 같은 사유로 다시 보낸 것은 기존 hold_id로 합치고 세지 않는다.
    소진되면 새 보류 요청을 거절한다. 소진은 발신자 위반이 아니다(격리로 세지 않는다).
    ADVISORY에서는 접수한 보류도 실제로 단계를 막지 않는다. ASSISTED에서 실제 보류를 거는 것은 창구다(agent_desk.py).
    여기서는 접수와 상한만 다룬다."""

    def __init__(self, per_agent=1, per_task=2):
        self.per_agent, self.per_task = per_agent, per_task      # 개발 초깃값
        self.holds = {}                                           # 작업 ID -> [dict(hold_id, agent, seat, reason)]

    def take(self, agent_id, task_id, reason, seat=''):
        """(접수했는가, hold_id 또는 거절의 구체 사유, 기존 것과 합쳤는가)
        seat  팀 자리('team_1/manipulator'). 주면 Agent가 아니라 자리마다 센다(docs/agent.md "4대로 넓히는 조건" 4):
              예비 재배정으로 자리의 로봇이 바뀌어도 같은 작업에서 예산이 새로 생기지 않는다. 비면 Agent마다 센다."""
        key = seat or agent_id
        holds = self.holds.setdefault(task_id, [])
        same = next((h for h in holds if h['seat'] == key and h['reason'] == reason), None)
        if same:
            return True, same['hold_id'], True
        if len([h for h in holds if h['seat'] == key]) >= self.per_agent:
            return False, f'AGENT_LIMIT:{self.per_agent}', False
        if len(holds) >= self.per_task:
            return False, f'TASK_LIMIT:{self.per_task}', False
        hold_id = f'hold-{task_id}-{len(holds) + 1}'
        holds.append(dict(hold_id=hold_id, agent=agent_id, seat=key, reason=reason))
        return True, hold_id, False
