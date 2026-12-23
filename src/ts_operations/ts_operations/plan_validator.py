"""중앙 계획의 검증(설계 5.2절의 "D 검증기").

Agent가 낸 전체 계획(AgentPlan)을 현재 상태(FleetSnapshot)에 비추어 받아들일 수 있는지 판정한다.
ROS에 기대지 않는 순수 함수다. 계획과 상태는 모두 사전(dict)으로 받는다(메시지 → 사전 변환은 agent_desk.py).

판정 순서와 사유 코드(계약 D-19)
  1. 형식         SCHEMA_INVALID        필드 누락, 모르는 operation·역할, 겹친 단계 이름, 없는 단계 참조, 의존 순환,
                                        실패 분기의 순환(끝없는 반복), 판정 영역·판정식이 없는 전제조건
  2. 최신성       STALE_SNAPSHOT        계획이 근거로 든 snapshot이 지금 것이 아니다. 근거로 든 지도 revision이나 단계의
                                        지점 revision이 지금 것과 다르다(MAP_REVISION·LOCATION_REVISION, 설계 7.12절)
  3. 대상 범위    TARGET_OUT_OF_SCOPE   없는 팀·작업·지점·물품, 팀 밖의 로봇, 다른 팀의 자리
  4. 권한         PERMISSION_DENIED     역할이 다른 로봇에게 시킴(조작을 운송 로봇에게 등), 잠금 중 주행, 적재 미확인 출발
  5. 근거         EVIDENCE_MISMATCH     작업의 물품·입고 지점이 실제와 다르다, 대기 중이 아닌 작업을 계획에 넣었다
  6. 전제         PRECONDITION_FAILED   자리가 비어 있지 않다, 적재함 용량 초과, 인계 잠금 없이 조작, 로봇이 고장 상태,
                                        싣지 않은 물품을 내려놓음, 비활성 지점(LOCATION_INACTIVE), 지도 불일치(MAP_MISMATCH)
지점 전용 사유 코드는 계약 D-19에 없어서 위 코드에 구체 사유로 담는다. 좌표는 계획에 없다(LLM은 등록 지점 ID만 고른다).
어느 하나라도 걸리면 거절한다. 통과는 "이 계획을 실행해도 된다"가 아니라 "기록·실행 검토의 대상이 된다"는 뜻이다.
실제 실행 직전의 재검증과 A의 최종 구동 차단은 이 검사와 별개로 남는다.
"""

SCHEMA_VERSION = 1
MAX_STEPS = 64
DRIVE_OPS = {'NAVIGATE_TO', 'REQUEST_CORRIDOR'}
HANDOFF_OPS = {'LOCK_HANDOFF', 'UNLOCK_HANDOFF'}
MANIPULATION_OPS = {'PICK_AND_STOW', 'UNLOAD_AND_PLACE'}
# operation -> 그 일을 할 수 있는 역할
OPERATION_ROLES = {
    'NAVIGATE_TO': {'MANIPULATOR', 'TRANSPORTER'},
    'REQUEST_CORRIDOR': {'MANIPULATOR', 'TRANSPORTER'},
    'WAIT': {'MANIPULATOR', 'TRANSPORTER'},
    'LOCK_HANDOFF': {'MANIPULATOR', 'TRANSPORTER'},
    'UNLOCK_HANDOFF': {'MANIPULATOR', 'TRANSPORTER'},
    'PICK_AND_STOW': {'MANIPULATOR'},
    'UNLOAD_AND_PLACE': {'MANIPULATOR'},
    'RETRACT_ARM': {'MANIPULATOR'},
    'CONFIRM_LOAD': {'TRANSPORTER'},
}
# 작업 관리에 등록된 전제조건 판정식(영역 -> 이름). 여기 없는 조건을 단 계획은 받지 않는다
PREDICATES = {
    'A': {'DRIVE_LOCKED', 'DRIVE_UNLOCKED', 'ARM_RETRACTED'},
    'B': {'LOCALIZED'},
    'C': {'HOLDING_NOTHING'},
    'D': {'SLOT_FREE', 'CORRIDOR_GRANTED', 'TASK_QUEUED'},
}
FAIL_TERMINATE = 'FAIL_TERMINATE'
SLOT_FREE, SLOT_RESERVED, SLOT_OCCUPIED = 1, 2, 3
TASK_QUEUED = 1


class Rejection(Exception):
    def __init__(self, reason_code, detail):
        super().__init__(f'{reason_code}: {detail}')
        self.reason_code, self.detail = reason_code, detail


def validate(plan, snapshot, area_unchanged=None):
    """계획을 검증한다. 통과면 (True, 'OK', ''), 아니면 (False, 사유 코드, 구체 사유).
    area_unchanged(snapshot_id, team_id): 그 snapshot 때와 지금 그 팀 영역이 같은가(작업 관리가 준다). 없으면 번호만 본다."""
    try:
        steps = check_schema(plan)
        check_fresh(plan, snapshot, area_unchanged)
        team = check_scope(plan, steps, snapshot)
        check_permission(steps, team)
        check_evidence(plan, steps, snapshot, team)
        check_preconditions(plan, steps, snapshot, team)
    except Rejection as r:
        return False, r.reason_code, r.detail
    return True, 'OK', ''


# ── 1. 형식 ─────────────────────────────────────────────────────────────
def check_schema(plan):
    def bad(detail):
        return Rejection('SCHEMA_INVALID', detail)

    if plan.get('schema_version') != SCHEMA_VERSION:
        raise bad(f'SCHEMA_VERSION:{plan.get("schema_version")}')
    for field in ('plan_id', 'team_id'):
        if not plan.get(field):
            raise bad(f'MISSING:{field}')
    if not plan.get('task_ids'):
        raise bad('MISSING:task_ids')
    if len(set(plan['task_ids'])) != len(plan['task_ids']):
        raise bad('DUPLICATE_TASK')
    steps = plan.get('steps') or []
    if not steps:
        raise bad('MISSING:steps')
    if len(steps) > MAX_STEPS:
        raise bad(f'TOO_MANY_STEPS:{len(steps)}')
    by_key = {}
    for step in steps:
        key = step.get('step_key')
        if not key:
            raise bad('MISSING:step_key')
        if key in by_key or key == FAIL_TERMINATE:
            raise bad(f'DUPLICATE_STEP:{key}')
        by_key[key] = step
    for key, step in by_key.items():
        if step.get('operation') not in OPERATION_ROLES:
            raise bad(f'UNKNOWN_OPERATION:{key}:{step.get("operation")}')
        if step.get('robot_role') not in ('MANIPULATOR', 'TRANSPORTER'):
            raise bad(f'UNKNOWN_ROLE:{key}:{step.get("robot_role")}')
        if step.get('task_id') and step['task_id'] not in plan['task_ids']:
            raise bad(f'STEP_TASK_NOT_IN_PLAN:{key}:{step["task_id"]}')
        for dep in step.get('depends_on') or []:
            if dep not in by_key:
                raise bad(f'UNKNOWN_DEPENDENCY:{key}:{dep}')
        failure = step.get('on_failure') or FAIL_TERMINATE
        if failure != FAIL_TERMINATE and failure not in by_key:
            raise bad(f'UNKNOWN_FAILURE_BRANCH:{key}:{failure}')
        for cond in step.get('preconditions') or []:
            owner, predicate = cond.get('condition_owner'), cond.get('predicate')
            if owner not in PREDICATES or predicate not in PREDICATES[owner]:
                raise bad(f'UNKNOWN_PRECONDITION:{key}:{owner}/{predicate}')
            if owner != 'D' and not cond.get('robot_id'):
                raise bad(f'PRECONDITION_WITHOUT_ROBOT:{key}:{predicate}')
    if not any(step.get('terminal') for step in steps):
        raise bad('NO_TERMINAL_STEP')
    cycle = find_cycle({k: list(s.get('depends_on') or []) for k, s in by_key.items()})
    if cycle:
        raise bad(f'DEPENDENCY_CYCLE:{cycle}')
    # 실패 분기를 따라가다 같은 단계로 돌아오면 끝없이 되풀이된다(예산을 우회하는 반복)
    loop = find_cycle({k: [s['on_failure']] if (s.get('on_failure') or FAIL_TERMINATE) != FAIL_TERMINATE else []
                       for k, s in by_key.items()})
    if loop:
        raise bad(f'FAILURE_BRANCH_LOOP:{loop}')
    return by_key


def find_cycle(edges):
    """방향 그래프에 순환이 있으면 그 안의 한 꼭짓점 이름, 없으면 None."""
    state = {}                                # 0 방문 중, 1 끝남

    def visit(node):
        state[node] = 0
        for nxt in edges.get(node, []):
            if state.get(nxt) == 0 or (nxt not in state and visit(nxt)):
                return True
        state[node] = 1
        return False

    for node in edges:
        if node not in state and visit(node):
            return node
    return None


def ancestors(steps, key):
    """이 단계보다 먼저 끝나야 하는 모든 단계의 이름(직접·간접)."""
    seen, stack = set(), list(steps[key].get('depends_on') or [])
    while stack:
        k = stack.pop()
        if k not in seen:
            seen.add(k)
            stack.extend(steps[k].get('depends_on') or [])
    return seen


# ── 2. 최신성 ───────────────────────────────────────────────────────────
def check_fresh(plan, snapshot, area_unchanged=None):
    """근거 snapshot이 지금 것이거나, 번호는 올랐어도 그 팀 영역이 그대로면 통과. 다른 팀의 변화만으로는 낡지 않는다.
    나머지 검사(대상·근거·전제조건)는 언제나 지금 snapshot으로 한다.
    지도 revision과 단계의 지점 revision도 지금 것이어야 한다(설계 7.12절: 바뀐 지점의 낡은 목표는 실행하지 않는다)."""
    if plan.get('snapshot_id') != snapshot['snapshot_id'] and not (
            area_unchanged and area_unchanged(plan.get('snapshot_id'), plan.get('team_id'))):
        raise Rejection('STALE_SNAPSHOT', f'{plan.get("snapshot_id")}!={snapshot["snapshot_id"]}')
    check_revisions(plan.get('map_revision', 0), snapshot,
                    [(s.get('location_id'), s.get('location_revision', 0)) for s in plan.get('steps') or []])


def location_index(snapshot):
    return {loc['location_id']: loc for loc in snapshot.get('locations') or []}


def check_revisions(map_revision, snapshot, located, error=None):
    """근거로 든 지도 revision과 (지점 ID, 지점 revision)들이 지금 것인가. 모르는 지점은 대상 검사가 본다."""
    error = error or Rejection
    if int(map_revision or 0) != int(snapshot.get('map_revision', 0)):
        raise error('STALE_SNAPSHOT', f'MAP_REVISION:{map_revision}!={snapshot.get("map_revision", 0)}')
    known = location_index(snapshot)
    for location, revision in located:
        if location and location in known and int(revision or 0) != int(known[location]['revision']):
            raise error('STALE_SNAPSHOT', f'LOCATION_REVISION:{location}:{revision}!={known[location]["revision"]}')


def location_problem(snapshot, location):
    """지점을 지금 쓸 수 없는 사유('' = 쓸 수 있다): 지도 불일치, 비활성."""
    if snapshot.get('locations') is not None and snapshot.get('map_ok') is False:
        return 'MAP_MISMATCH'
    known = location_index(snapshot)
    if location in known and not known[location]['active']:
        return f'LOCATION_INACTIVE:{location}'
    return ''


# ── 3. 대상 범위 ────────────────────────────────────────────────────────
def check_scope(plan, steps, snapshot):
    def bad(detail):
        return Rejection('TARGET_OUT_OF_SCOPE', detail)

    team = next((t for t in snapshot['teams'] if t['team_id'] == plan['team_id']), None)
    if team is None:
        raise bad(f'UNKNOWN_TEAM:{plan["team_id"]}')
    tasks = {t['task_id']: t for t in snapshot['tasks']}
    for task_id in plan['task_ids']:
        if task_id not in tasks:
            raise bad(f'UNKNOWN_TASK:{task_id}')
        if tasks[task_id]['source_location_id'] != team['station_id']:
            raise bad(f'TASK_OF_OTHER_TEAM:{task_id}')
    slots = {s['location_id']: s for s in snapshot['slots']}
    known = {team['station_id']} | set(team['rack_ids']) | set(slots)
    members = {team['manipulator_id'], team['transport_id']}
    objects = {t['object_id'] for t in tasks.values()}
    for key, step in steps.items():
        if step.get('robot_id') and step['robot_id'] not in members:
            raise bad(f'ROBOT_NOT_IN_TEAM:{key}:{step["robot_id"]}')
        location = step.get('location_id')
        if location:
            if location not in known:
                raise bad(f'UNKNOWN_LOCATION:{key}:{location}')
            if location in slots and slots[location]['team_id'] != team['team_id']:
                raise bad(f'SLOT_OF_OTHER_TEAM:{key}:{location}')
            if location.split('/')[0] not in team['rack_ids'] and location != team['station_id']:
                raise bad(f'LOCATION_OF_OTHER_TEAM:{key}:{location}')
        if step.get('object_id') and step['object_id'] not in objects:
            raise bad(f'UNKNOWN_OBJECT:{key}:{step["object_id"]}')
    return team


# ── 4. 권한 ─────────────────────────────────────────────────────────────
def last_handoff(steps, key):
    """이 단계 직전에 유효한 인계 잠금 상태: 'LOCK', 'UNLOCK', 또는 None(앞에 잠금·해제 단계가 없다).
    앞선 잠금·해제 단계 가운데 다른 것보다 뒤에 오는 것들이 서로 다르면 'MIXED'."""
    before = [k for k in ancestors(steps, key) if steps[k]['operation'] in HANDOFF_OPS]
    latest = [k for k in before if not any(k in ancestors(steps, other) for other in before)]
    kinds = {steps[k]['operation'] for k in latest}
    if not kinds:
        return None
    return 'MIXED' if len(kinds) > 1 else ('LOCK' if kinds == {'LOCK_HANDOFF'} else 'UNLOCK')


def check_permission(steps, team):
    def bad(detail):
        return Rejection('PERMISSION_DENIED', detail)

    roles = {team['manipulator_id']: 'MANIPULATOR', team['transport_id']: 'TRANSPORTER'}
    for key, step in steps.items():
        op, role = step['operation'], step['robot_role']
        if role not in OPERATION_ROLES[op]:
            raise bad(f'ROLE_CANNOT:{key}:{role}:{op}')
        if step.get('robot_id') and roles[step['robot_id']] != role:
            raise bad(f'ROLE_MISMATCH:{key}:{step["robot_id"]}:{role}')
        # 인계 잠금 중에는 어느 로봇도 주행하지 않는다(설계 9.3절)
        if op in DRIVE_OPS and last_handoff(steps, key) in ('LOCK', 'MIXED'):
            raise bad(f'DRIVE_WHILE_LOCKED:{key}')
    # 운송 로봇은 실은 물품의 적재가 확인되기 전에 출발하지 않는다(설계 5.2절의 운송 로봇 금지 행동)
    for key, step in steps.items():
        if step['operation'] not in DRIVE_OPS or step['robot_role'] != 'TRANSPORTER':
            continue
        before = ancestors(steps, key)
        for load in (k for k in before if steps[k]['operation'] == 'PICK_AND_STOW'):
            obj = steps[load].get('object_id')
            confirmed = any(steps[k]['operation'] == 'CONFIRM_LOAD' and steps[k].get('object_id') == obj
                            and load in ancestors(steps, k) for k in before)
            if not confirmed:
                raise bad(f'DEPART_WITHOUT_LOAD_CONFIRM:{key}:{obj}')


# ── 5. 근거 ─────────────────────────────────────────────────────────────
def check_evidence(plan, steps, snapshot, team):
    def bad(detail):
        return Rejection('EVIDENCE_MISMATCH', detail)

    tasks = {t['task_id']: t for t in snapshot['tasks']}
    for task_id in plan['task_ids']:
        if tasks[task_id]['state'] != TASK_QUEUED:
            raise bad(f'TASK_NOT_QUEUED:{task_id}')
    for key, step in steps.items():
        task = tasks.get(step.get('task_id') or '')
        if step['operation'] in MANIPULATION_OPS | {'CONFIRM_LOAD'}:
            if task is None:
                raise bad(f'STEP_WITHOUT_TASK:{key}')
            if step.get('object_id') != task['object_id']:
                raise bad(f'OBJECT_NOT_OF_TASK:{key}:{step.get("object_id")}')
        if step['operation'] == 'PICK_AND_STOW' and step.get('location_id') != task['source_location_id']:
            raise bad(f'PICK_NOT_AT_SOURCE:{key}:{step.get("location_id")}')


# ── 6. 전제 ─────────────────────────────────────────────────────────────
def check_preconditions(plan, steps, snapshot, team):
    def bad(detail):
        return Rejection('PRECONDITION_FAILED', detail)

    if team.get('stopped'):
        raise bad(f'TEAM_STOPPED:{team["team_id"]}')
    for key, step in steps.items():
        problem = location_problem(snapshot, step.get('location_id') or '')
        if problem:
            raise bad(f'{problem}:{key}' if problem == 'MAP_MISMATCH' else problem)
    for robot in snapshot['robots']:
        if robot['robot_id'] in (team['manipulator_id'], team['transport_id']) and robot['availability'] == 'FAULT':
            raise bad(f'ROBOT_FAULT:{robot["robot_id"]}')
    if len(plan['task_ids']) > team['tray_capacity']:
        raise bad(f'CAPACITY_EXCEEDED:{len(plan["task_ids"])}>{team["tray_capacity"]}')
    slots = {s['location_id']: s for s in snapshot['slots']}
    used = {}
    for task_id in plan['task_ids']:
        loads = [k for k, s in steps.items() if s['operation'] == 'PICK_AND_STOW' and s.get('task_id') == task_id]
        unloads = [k for k, s in steps.items() if s['operation'] == 'UNLOAD_AND_PLACE' and s.get('task_id') == task_id]
        if len(loads) != 1 or len(unloads) != 1:
            raise bad(f'TASK_NEEDS_ONE_LOAD_AND_UNLOAD:{task_id}:{len(loads)}/{len(unloads)}')
        load, unload = loads[0], unloads[0]
        if load not in ancestors(steps, unload):
            raise bad(f'UNLOAD_BEFORE_LOAD:{task_id}')
        slot = steps[unload].get('location_id')
        if slot not in slots:
            raise bad(f'UNLOAD_NOT_AT_SLOT:{unload}:{slot}')
        if slots[slot]['state'] != SLOT_FREE:
            raise bad(f'SLOT_NOT_FREE:{slot}')
        if slot in used:
            raise bad(f'SLOT_USED_TWICE:{slot}')
        used[slot] = task_id
    # 조작은 인계 잠금 아래에서만 한다(두 로봇이 선 것이 확인된 뒤)
    for key, step in steps.items():
        if step['operation'] in MANIPULATION_OPS and last_handoff(steps, key) != 'LOCK':
            raise bad(f'HANDOFF_NOT_LOCKED:{key}')


def rule_plan(snapshot, team_id, schema_version=SCHEMA_VERSION):
    """작업 관리의 규칙이 지금 상태에서 세울 계획(설계 5.1절의 "검증된 규칙 계획")을 같은 형식으로 만든다.
    규칙: 이 팀의 대기 작업을 등록 순서대로 적재함 용량만큼, 빈 자리가 있는 첫 선반의 자리에 번호 순서대로.
    세울 것이 없으면 None. Agent 계획과 견주는 기준이고, LLM이 없을 때의 대체 계획이기도 하다."""
    team = next((t for t in snapshot['teams'] if t['team_id'] == team_id), None)
    if team is None:
        return None
    queued = [t for t in snapshot['tasks'] if t['state'] == TASK_QUEUED and t['source_location_id'] == team['station_id']]
    if location_problem(snapshot, team['station_id']):
        return None                           # 입고 지점이 비활성이거나 지도가 맞지 않는다(E-32): 세울 계획이 없다
    free = {}
    for slot in snapshot['slots']:
        if slot['team_id'] == team_id and slot['state'] == SLOT_FREE and not location_problem(snapshot, slot['location_id']):
            free.setdefault(slot['location_id'].split('/')[0], []).append(slot['location_id'])
    rack = next((r for r in team['rack_ids'] if free.get(r) and not location_problem(snapshot, r)), None)
    if not queued or rack is None:
        return None
    count = min(len(queued), team['tray_capacity'], len(free[rack]))
    plan = build_plan(team, queued[:count], dict(zip((t['task_id'] for t in queued[:count]), free[rack])), rack,
                      snapshot['snapshot_id'], schema_version)
    return stamp_revisions(plan, snapshot)


def stamp_revisions(plan, snapshot):
    """계획에 지금 지도 revision과 단계마다 지점 revision을 적는다(어댑터와 규칙 계획이 쓴다. LLM은 정하지 않는다)."""
    known = location_index(snapshot)
    plan['map_revision'] = int(snapshot.get('map_revision', 0))
    for step in plan.get('steps') or []:
        loc = known.get(step.get('location_id') or '')
        step['location_revision'] = int(loc['revision']) if loc else 0
    return plan


def build_plan(team, tasks, destinations, rack, snapshot_id, schema_version=SCHEMA_VERSION):
    """한 회차(입고 도크 → 싣기 → 통로 → 선반 → 내려놓기)의 단계 그래프를 만든다. 발신 필드와 plan_id는 채우지 않는다."""
    m, t, station = team['manipulator_id'], team['transport_id'], team['station_id']
    steps = []

    def add(key, op, role, depends, task_id='', obj='', location='', terminal=False, conditions=()):
        steps.append(dict(task_id=task_id, step_key=key, depends_on=list(depends), operation=op, robot_role=role,
                          robot_id=m if role == 'MANIPULATOR' else t, object_id=obj, location_id=location,
                          preconditions=[dict(c) for c in conditions], on_failure=FAIL_TERMINATE, terminal=terminal))

    add('to_source_m', 'NAVIGATE_TO', 'MANIPULATOR', [], location=station)
    add('to_source_t', 'NAVIGATE_TO', 'TRANSPORTER', [], location=station)
    add('lock_source', 'LOCK_HANDOFF', 'MANIPULATOR', ['to_source_m', 'to_source_t'])
    last = 'lock_source'
    for task in tasks:
        tid, obj = task['task_id'], task['object_id']
        add(f'load_{tid}', 'PICK_AND_STOW', 'MANIPULATOR', [last], tid, obj, station,
            conditions=[dict(precondition_id=f'pre-{tid}-queued', condition_owner='D', robot_id='', predicate='TASK_QUEUED')])
        add(f'confirm_{tid}', 'CONFIRM_LOAD', 'TRANSPORTER', [f'load_{tid}'], tid, obj)
        last = f'confirm_{tid}'
    add('unlock_source', 'UNLOCK_HANDOFF', 'MANIPULATOR', [last])
    add('corridor_m', 'REQUEST_CORRIDOR', 'MANIPULATOR', ['unlock_source'])
    add('corridor_t', 'REQUEST_CORRIDOR', 'TRANSPORTER', ['unlock_source'])
    add('to_rack_m', 'NAVIGATE_TO', 'MANIPULATOR', ['corridor_m'], location=rack)
    add('to_rack_t', 'NAVIGATE_TO', 'TRANSPORTER', ['corridor_t'], location=rack)
    add('lock_rack', 'LOCK_HANDOFF', 'MANIPULATOR', ['to_rack_m', 'to_rack_t'])
    last = 'lock_rack'
    for task in tasks:
        tid, obj = task['task_id'], task['object_id']
        add(f'unload_{tid}', 'UNLOAD_AND_PLACE', 'MANIPULATOR', [last], tid, obj, destinations[tid],
            conditions=[dict(precondition_id=f'pre-{tid}-slot', condition_owner='D', robot_id='', predicate='SLOT_FREE')])
        last = f'unload_{tid}'
    add('unlock_rack', 'UNLOCK_HANDOFF', 'MANIPULATOR', [last], terminal=True)
    return dict(schema_version=schema_version, team_id=team['team_id'], task_ids=[x['task_id'] for x in tasks],
                snapshot_id=snapshot_id, steps=steps, explanation='')


def destinations_of(plan):
    """계획이 작업마다 고른 목적지 자리: 작업 ID -> 자리 ID."""
    return {s['task_id']: s['location_id'] for s in plan.get('steps', []) if s.get('operation') == 'UNLOAD_AND_PLACE'}
