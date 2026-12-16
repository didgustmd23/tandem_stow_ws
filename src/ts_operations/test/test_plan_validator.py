"""중앙 계획 검증기의 단위 시험. ROS 없이 돈다: python3 -m pytest src/ts_operations/test"""
import copy

import pytest

from ts_operations.plan_validator import (SLOT_FREE, SLOT_OCCUPIED, SLOT_RESERVED, TASK_QUEUED, destinations_of,
                                          find_cycle, rule_plan, validate)

RUNNING = 3


def snapshot(tasks=2, snapshot_id=7):
    """팀 하나(robot_1 조작, robot_2 운송), 선반 둘에 자리 셋씩, 대기 작업 tasks개."""
    slots = [dict(location_id=f'{rack}/L2/{i}', team_id='team_1', state=SLOT_FREE, object_id='', task_id='')
             for rack in ('rack_A-03', 'rack_A-04') for i in range(3)]
    slots.append(dict(location_id='rack_A-01/L2/0', team_id='team_2', state=SLOT_FREE, object_id='', task_id=''))
    return dict(
        snapshot_id=snapshot_id, schema_version=1, mode=1, missing_sources=[], corridors=[],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01',
                    tray_capacity=3, rack_ids=['rack_A-03', 'rack_A-04'], stopped=False)],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason=''),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='')],
        tasks=[dict(task_id=f'task-{i + 1:04d}', object_id=f'box_{i + 1:03d}', state=TASK_QUEUED,
                    source_location_id='IB-01', destination_location_id='', team_id='') for i in range(tasks)],
        slots=slots)


def plan_for(snap):
    plan = rule_plan(snap, 'team_1')
    plan.update(plan_id='plan-1', plan_revision=1, sender_agent_id='agent_central')
    return plan


def step(plan, key):
    return next(s for s in plan['steps'] if s['step_key'] == key)


def rejected(plan, snap, code, detail=''):
    ok, reason, why = validate(plan, snap)
    assert not ok and reason == code, (reason, why)
    assert why.startswith(detail), why


def test_rule_plan_passes_and_fills_first_rack_in_order():
    snap = snapshot(2)
    plan = plan_for(snap)
    assert validate(plan, snap) == (True, 'OK', '')
    assert destinations_of(plan) == {'task-0001': 'rack_A-03/L2/0', 'task-0002': 'rack_A-03/L2/1'}


def test_rule_plan_limits_to_tray_capacity_and_skips_full_rack():
    snap = snapshot(5)
    for slot in snap['slots'][:3]:
        slot['state'] = SLOT_OCCUPIED                  # 첫 선반이 찼다
    plan = plan_for(snap)
    assert plan['task_ids'] == ['task-0001', 'task-0002', 'task-0003']
    assert set(destinations_of(plan).values()) == {'rack_A-04/L2/0', 'rack_A-04/L2/1', 'rack_A-04/L2/2'}
    assert validate(plan, snap)[0]


def test_rule_plan_is_none_without_work_or_space():
    assert rule_plan(snapshot(0), 'team_1') is None
    full = snapshot(1)
    for slot in full['slots']:
        slot['state'] = SLOT_OCCUPIED
    assert rule_plan(full, 'team_1') is None
    assert rule_plan(snapshot(1), 'team_9') is None


# ── 형식 ────────────────────────────────────────────────────────────────
@pytest.mark.parametrize('change, detail', [
    (lambda p: p.update(schema_version=2), 'SCHEMA_VERSION'),
    (lambda p: p.update(plan_id=''), 'MISSING:plan_id'),
    (lambda p: p.update(steps=[]), 'MISSING:steps'),
    (lambda p: p.update(task_ids=[]), 'MISSING:task_ids'),
    (lambda p: step(p, 'lock_rack').update(operation='SET_WHEEL_SPEED'), 'UNKNOWN_OPERATION'),
    (lambda p: step(p, 'lock_rack').update(robot_role='SUPERVISOR'), 'UNKNOWN_ROLE'),
    (lambda p: step(p, 'lock_rack').update(depends_on=['nowhere']), 'UNKNOWN_DEPENDENCY'),
    (lambda p: step(p, 'lock_rack').update(on_failure='nowhere'), 'UNKNOWN_FAILURE_BRANCH'),
    (lambda p: step(p, 'lock_rack').update(step_key='lock_source'), 'DUPLICATE_STEP'),
    (lambda p: step(p, 'unlock_rack').update(terminal=False), 'NO_TERMINAL_STEP'),
    (lambda p: step(p, 'load_task-0001').update(task_id='task-9999'), 'STEP_TASK_NOT_IN_PLAN'),
    (lambda p: step(p, 'to_source_m').update(depends_on=['unlock_rack']), 'DEPENDENCY_CYCLE'),
    (lambda p: step(p, 'lock_rack').update(
        preconditions=[dict(precondition_id='x', condition_owner='E', robot_id='', predicate='I_SAY_SO')]), 'UNKNOWN_PRECONDITION'),
    (lambda p: step(p, 'lock_rack').update(
        preconditions=[dict(precondition_id='x', condition_owner='A', robot_id='', predicate='DRIVE_LOCKED')]),
     'PRECONDITION_WITHOUT_ROBOT'),
])
def test_schema_errors_are_rejected(change, detail):
    snap = snapshot(2)
    plan = plan_for(snap)
    change(plan)
    rejected(plan, snap, 'SCHEMA_INVALID', detail)


def test_failure_branch_loop_is_rejected():
    """실패하면 앞 단계로 돌아가고, 그 단계가 실패하면 다시 돌아오는 계획: 끝없이 되풀이된다."""
    snap = snapshot(1)
    plan = plan_for(snap)
    step(plan, 'load_task-0001').update(on_failure='lock_source')
    step(plan, 'lock_source').update(on_failure='load_task-0001')
    rejected(plan, snap, 'SCHEMA_INVALID', 'FAILURE_BRANCH_LOOP')


def test_too_many_steps_is_rejected():
    snap = snapshot(1)
    plan = plan_for(snap)
    extra = copy.deepcopy(step(plan, 'to_source_m'))
    plan['steps'] += [dict(extra, step_key=f'wait_{i}', operation='WAIT') for i in range(70)]
    rejected(plan, snap, 'SCHEMA_INVALID', 'TOO_MANY_STEPS')


# ── 최신성 ──────────────────────────────────────────────────────────────
def test_plan_on_old_snapshot_is_stale():
    plan = plan_for(snapshot(2, snapshot_id=7))
    rejected(plan, snapshot(2, snapshot_id=8), 'STALE_SNAPSHOT')


def test_old_snapshot_passes_only_when_team_area_is_unchanged():
    """번호가 올랐어도 그 팀 영역이 그대로면(다른 팀의 변화) 통과. 영역이 바뀌었거나 모르면 낡은 것이다."""
    plan = plan_for(snapshot(2, snapshot_id=7))
    asked = []

    def same(sid, team):
        asked.append((sid, team))
        return True
    assert validate(plan, snapshot(2, snapshot_id=8), same) == (True, 'OK', '')
    assert asked == [(7, 'team_1')]
    ok, reason, _ = validate(plan, snapshot(2, snapshot_id=8), lambda sid, team: False)
    assert (ok, reason) == (False, 'STALE_SNAPSHOT')
    # 나머지 검사는 지금 snapshot으로 한다: 그 사이 작업이 대기 상태가 아니면 영역 판정과 상관없이 거절
    now = snapshot(2, snapshot_id=8)
    now['tasks'][0]['state'] = 2
    ok, reason, _ = validate(plan, now, same)
    assert not ok and reason != 'STALE_SNAPSHOT'


# ── 대상 범위 ───────────────────────────────────────────────────────────
@pytest.mark.parametrize('change, detail', [
    (lambda p: p.update(team_id='team_9'), 'UNKNOWN_TEAM'),
    (lambda p: (p['task_ids'].append('task-0099')), 'UNKNOWN_TASK'),
    (lambda p: step(p, 'to_rack_m').update(robot_id='robot_3'), 'ROBOT_NOT_IN_TEAM'),
    (lambda p: step(p, 'to_rack_m').update(location_id='rack_Z-99'), 'UNKNOWN_LOCATION'),
    (lambda p: step(p, 'unload_task-0001').update(location_id='rack_A-01/L2/0'), 'SLOT_OF_OTHER_TEAM'),
    (lambda p: step(p, 'load_task-0001').update(object_id='box_999'), 'UNKNOWN_OBJECT'),
])
def test_out_of_scope_targets_are_rejected(change, detail):
    snap = snapshot(2)
    plan = plan_for(snap)
    change(plan)
    rejected(plan, snap, 'TARGET_OUT_OF_SCOPE', detail)


def test_task_of_another_station_is_out_of_scope():
    snap = snapshot(2)
    snap['tasks'][1]['source_location_id'] = 'IB-02'
    plan = plan_for(snapshot(2))
    rejected(plan, snap, 'TARGET_OUT_OF_SCOPE', 'TASK_OF_OTHER_TEAM')


# ── 권한 ────────────────────────────────────────────────────────────────
def test_manipulation_by_transporter_is_denied():
    """역할이 다른 로봇을 대신 쓰는 계획(설계 5.2절의 중앙 Agent 금지 행동)."""
    snap = snapshot(1)
    plan = plan_for(snap)
    step(plan, 'load_task-0001').update(robot_role='TRANSPORTER', robot_id='robot_2')
    rejected(plan, snap, 'PERMISSION_DENIED', 'ROLE_CANNOT')


def test_robot_with_wrong_role_is_denied():
    snap = snapshot(1)
    plan = plan_for(snap)
    step(plan, 'load_task-0001').update(robot_id='robot_2')          # 역할은 MANIPULATOR라 쓰고 운송 로봇을 지정
    rejected(plan, snap, 'PERMISSION_DENIED', 'ROLE_MISMATCH')


def test_driving_while_handoff_locked_is_denied():
    snap = snapshot(1)
    plan = plan_for(snap)
    step(plan, 'corridor_t').update(depends_on=['confirm_task-0001'])     # 잠금을 풀지 않고 통로로
    rejected(plan, snap, 'PERMISSION_DENIED', 'DRIVE_WHILE_LOCKED')


def test_departing_before_load_confirmation_is_denied():
    """싣기는 했지만 적재 확인 없이 운송 로봇이 출발하는 계획."""
    snap = snapshot(1)
    plan = plan_for(snap)
    plan['steps'] = [s for s in plan['steps'] if s['step_key'] != 'confirm_task-0001']
    step(plan, 'unlock_source').update(depends_on=['load_task-0001'])
    rejected(plan, snap, 'PERMISSION_DENIED', 'DEPART_WITHOUT_LOAD_CONFIRM')


# ── 근거 ────────────────────────────────────────────────────────────────
def test_task_that_is_not_queued_is_rejected():
    snap = snapshot(2)
    plan = plan_for(snap)
    snap['tasks'][0]['state'] = RUNNING
    rejected(plan, snap, 'EVIDENCE_MISMATCH', 'TASK_NOT_QUEUED')


def test_object_of_another_task_is_rejected():
    snap = snapshot(2)
    plan = plan_for(snap)
    step(plan, 'load_task-0001').update(object_id='box_002')
    rejected(plan, snap, 'EVIDENCE_MISMATCH', 'OBJECT_NOT_OF_TASK')


def test_pick_away_from_source_is_rejected():
    snap = snapshot(1)
    plan = plan_for(snap)
    step(plan, 'load_task-0001').update(location_id='rack_A-03')
    rejected(plan, snap, 'EVIDENCE_MISMATCH', 'PICK_NOT_AT_SOURCE')


# ── 전제 ────────────────────────────────────────────────────────────────
@pytest.mark.parametrize('state', [SLOT_RESERVED, SLOT_OCCUPIED])
def test_slot_that_is_not_free_is_rejected(state):
    snap = snapshot(1)
    plan = plan_for(snap)
    snap['slots'][0]['state'] = state
    rejected(plan, snap, 'PRECONDITION_FAILED', 'SLOT_NOT_FREE')


def test_same_slot_for_two_tasks_is_rejected():
    snap = snapshot(2)
    plan = plan_for(snap)
    step(plan, 'unload_task-0002').update(location_id='rack_A-03/L2/0')
    rejected(plan, snap, 'PRECONDITION_FAILED', 'SLOT_USED_TWICE')


def test_more_tasks_than_tray_capacity_is_rejected():
    snap = snapshot(3)
    plan = plan_for(snap)
    snap['teams'][0]['tray_capacity'] = 2
    rejected(plan, snap, 'PRECONDITION_FAILED', 'CAPACITY_EXCEEDED')


def test_manipulation_without_handoff_lock_is_rejected():
    snap = snapshot(1)
    plan = plan_for(snap)
    plan['steps'] = [s for s in plan['steps'] if s['step_key'] != 'lock_rack']
    step(plan, 'unload_task-0001').update(depends_on=['to_rack_m', 'to_rack_t'])
    rejected(plan, snap, 'PRECONDITION_FAILED', 'HANDOFF_NOT_LOCKED')


def test_unload_without_load_is_rejected():
    snap = snapshot(1)
    plan = plan_for(snap)
    plan['steps'] = [s for s in plan['steps'] if s['step_key'] not in ('load_task-0001', 'confirm_task-0001')]
    step(plan, 'unlock_source').update(depends_on=['lock_source'])
    rejected(plan, snap, 'PRECONDITION_FAILED', 'TASK_NEEDS_ONE_LOAD_AND_UNLOAD')


def test_unload_placed_on_a_rack_instead_of_a_slot_is_rejected():
    snap = snapshot(1)
    plan = plan_for(snap)
    step(plan, 'unload_task-0001').update(location_id='rack_A-03')
    rejected(plan, snap, 'PRECONDITION_FAILED', 'UNLOAD_NOT_AT_SLOT')


def test_faulted_robot_or_stopped_team_is_rejected():
    snap = snapshot(1)
    plan = plan_for(snap)
    snap['robots'][1].update(availability='FAULT', fault_reason='적재 이상')
    rejected(plan, snap, 'PRECONDITION_FAILED', 'ROBOT_FAULT')
    snap = snapshot(1)
    snap['teams'][0]['stopped'] = True
    rejected(plan_for(snapshot(1)), snap, 'PRECONDITION_FAILED', 'TEAM_STOPPED')


def test_find_cycle():
    assert find_cycle({'a': ['b'], 'b': ['c'], 'c': []}) is None
    assert find_cycle({'a': ['b'], 'b': ['c'], 'c': ['a']}) is not None
    assert find_cycle({'a': ['a']}) == 'a'
