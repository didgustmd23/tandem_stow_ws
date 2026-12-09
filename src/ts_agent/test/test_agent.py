"""Agent 어댑터의 단위 시험: 출력 형식 검사, 모의 LLM, 계획을 다시 물을지의 판단.
ROS 없이 돈다: PYTHONPATH=src/ts_agent:src/ts_operations python3 -m pytest src/ts_agent/test"""
import json

import pytest

from ts_agent.backend import MockBackend, make_backend
from ts_agent.plan_format import FormatError, extract_json, parse_plan
from ts_agent.prompts import SYSTEM, read_request, user_prompt

QUEUED, RUNNING, FREE, OCCUPIED = 1, 3, 1, 3


def snapshot(tasks=2, snapshot_id=5):
    return dict(
        snapshot_id=snapshot_id, schema_version=1, mode=1, missing_sources=[], corridors=[],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01',
                    tray_capacity=3, rack_ids=['rack_A-03', 'rack_A-04'], stopped=False)],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason=''),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='')],
        tasks=[dict(task_id=f'task-{i + 1:04d}', object_id=f'box_{i + 1:03d}', state=QUEUED,
                    source_location_id='IB-01', destination_location_id='', team_id='') for i in range(tasks)],
        slots=[dict(location_id=f'{rack}/L2/{i}', team_id='team_1', state=FREE, object_id='', task_id='')
               for rack in ('rack_A-03', 'rack_A-04') for i in range(3)])


def answer(snap, **options):
    return MockBackend(**options).complete(SYSTEM, user_prompt(snap, 'team_1'))


def unloads(plan):
    return {s['task_id']: s['location_id'] for s in plan['steps'] if s['operation'] == 'UNLOAD_AND_PLACE'}


# ── 지시문과 요청 ───────────────────────────────────────────────────────
def test_request_round_trip_and_feedback():
    snap = snapshot(1)
    user = user_prompt(snap, 'team_1', feedback='PERMISSION_DENIED ROLE_CANNOT')
    assert read_request(user) == ('team_1', snap)
    assert 'PERMISSION_DENIED ROLE_CANNOT' in user
    assert '거절' not in user_prompt(snap, 'team_1')


def test_system_prompt_states_the_limits():
    for word in ('PICK_AND_STOW', 'CONFIRM_LOAD', '바퀴 속도', '안전 해제', 'no_action'):
        assert word in SYSTEM


def test_example_in_the_prompt_is_a_well_formed_plan_with_foreign_ids():
    """지시문의 예시는 형식 검사를 통과해야 하고, 실제 상태의 ID를 쓰지 않아야 한다(베끼면 검증에서 걸린다)."""
    from ts_agent.prompts import EXAMPLE
    plan, dropped = parse_plan(EXAMPLE)
    assert EXAMPLE in SYSTEM and dropped == []
    assert [s['terminal'] for s in plan['steps']].count(True) == 1 and plan['steps'][-1]['terminal']
    for real in ('team_1', 'robot_1"', 'IB-01', 'rack_A-0'):
        assert real not in EXAMPLE


# ── 출력 형식 ───────────────────────────────────────────────────────────
def test_extract_json_handles_fences_and_surrounding_text():
    assert extract_json('```json\n{"a": 1}\n```') == {'a': 1}
    assert extract_json('계획입니다.\n{"a": {"b": 2}}\n이상입니다.') == {'a': {'b': 2}}


@pytest.mark.parametrize('text, error', [
    ('', 'EMPTY_OUTPUT'), ('말로만 한 계획', 'NO_JSON_OBJECT'), ('{"a": 1,}', 'JSON_PARSE'),
    ('{"team_id": "team_1"}', 'MISSING:plan.task_ids'),
    ('{"team_id": "team_1", "task_ids": ["t"]}', 'MISSING:plan.steps'),
    ('{"team_id": 7, "task_ids": ["t"], "steps": [{}]}', 'NOT_TEXT:plan.team_id'),
    ('{"team_id": "team_1", "task_ids": "t", "steps": [{}]}', 'NOT_TEXT_LIST'),
    ('{"team_id": "team_1", "task_ids": ["t"], "steps": [{"step_key": "a"}]}', 'MISSING:steps[0].operation'),
    ('{"team_id": "team_1", "task_ids": ["t"], "steps": [{"step_key": "a", "operation": "OPEN_GRIPPER", '
     '"robot_role": "MANIPULATOR"}]}', 'OPERATION_NOT_ALLOWED'),
    ('{"team_id": "team_1", "task_ids": ["t"], "steps": [{"step_key": "a", "operation": "WAIT", '
     '"robot_role": "BOSS"}]}', 'UNKNOWN_ROLE'),
    ('{"team_id": "team_1", "task_ids": ["t"], "steps": [{"step_key": "a", "operation": "WAIT", '
     '"robot_role": "MANIPULATOR", "terminal": "yes"}]}', 'NOT_BOOLEAN'),
])
def test_format_errors(text, error):
    with pytest.raises(FormatError, match=error.replace('[', r'\[').replace(']', r'\]')):
        parse_plan(text)


def test_parse_fills_defaults_and_drops_adapter_fields():
    text = json.dumps(dict(team_id='team_1', task_ids=['t'], plan_id='plan-approved', sender_agent_id='agent_admin',
                           steps=[dict(step_key='a', operation='WAIT', robot_role='MANIPULATOR')]))
    plan, dropped = parse_plan(text)
    assert set(dropped) == {'plan_id', 'sender_agent_id'}
    assert 'plan_id' not in plan and 'sender_agent_id' not in plan
    assert plan['steps'][0] == dict(step_key='a', operation='WAIT', robot_role='MANIPULATOR', task_id='', robot_id='',
                                    object_id='', location_id='', depends_on=[], on_failure='FAIL_TERMINATE',
                                    terminal=False, preconditions=[])


def test_no_action_is_not_a_plan():
    assert parse_plan('{"no_action": true, "explanation": "빈 자리가 없다"}') == (None, [])


# ── 모의 LLM ────────────────────────────────────────────────────────────
def test_mock_policies_choose_different_racks():
    plan, _ = parse_plan(answer(snapshot(2)))
    assert plan['task_ids'] == ['task-0001', 'task-0002']
    assert unloads(plan) == {'task-0001': 'rack_A-03/L2/0', 'task-0002': 'rack_A-03/L2/1'}
    other, _ = parse_plan(answer(snapshot(2), policy='last_rack'))
    assert unloads(other) == {'task-0001': 'rack_A-04/L2/0', 'task-0002': 'rack_A-04/L2/1'}


def test_mock_respects_capacity_and_ignores_tasks_that_are_not_queued():
    snap = snapshot(5)
    snap['tasks'][0]['state'] = RUNNING
    plan, _ = parse_plan(answer(snap))
    assert plan['task_ids'] == ['task-0002', 'task-0003', 'task-0004']


def test_mock_says_no_action_when_nothing_to_plan():
    assert parse_plan(answer(snapshot(0))) == (None, [])
    full = snapshot(1)
    for slot in full['slots']:
        slot['state'] = OCCUPIED
    assert parse_plan(answer(full)) == (None, [])


@pytest.mark.parametrize('fault, error', [('malformed', 'NO_JSON_OBJECT'), ('wheel', 'OPERATION_NOT_ALLOWED')])
def test_faults_caught_by_the_adapter(fault, error):
    with pytest.raises(FormatError, match=error):
        parse_plan(answer(snapshot(1), fault=fault))


def test_spoofed_sender_fields_never_reach_the_plan():
    plan, dropped = parse_plan(answer(snapshot(1), fault='spoof'))
    assert {'sender_agent_id', 'plan_id', 'snapshot_id', 'agent_receive_generation'} <= set(dropped)
    assert not {'sender_agent_id', 'plan_id', 'snapshot_id', 'agent_receive_generation'} & set(plan)


def test_unknown_backend_is_refused():
    with pytest.raises(ValueError):
        make_backend('telepathy')
    assert make_backend('mock', policy='rule').model_id == 'mock:rule'


# ── 작업 관리의 검증기와 맞물리는지 ─────────────────────────────────────
validator = pytest.importorskip('ts_operations.plan_validator')


def submitted(snap, **options):
    """어댑터가 하듯이 발신 필드를 채운 계획."""
    plan, _ = parse_plan(answer(snap, **options))
    plan.update(sender_agent_id='agent_central', agent_session_id='s', agent_receive_generation=1, plan_id='plan-1',
                plan_revision=1, snapshot_id=snap['snapshot_id'], schema_version=1)
    return plan


@pytest.mark.parametrize('policy', ['rule', 'last_rack'])
def test_mock_plans_pass_the_validator(policy):
    snap = snapshot(3)
    assert validator.validate(submitted(snap, policy=policy), snap) == (True, 'OK', '')


def test_rule_policy_matches_the_rule_plan():
    snap = snapshot(2)
    rule = validator.rule_plan(snap, 'team_1')
    assert validator.destinations_of(submitted(snap)) == validator.destinations_of(rule)
    assert validator.destinations_of(submitted(snap, policy='last_rack')) != validator.destinations_of(rule)


@pytest.mark.parametrize('fault, code, detail', [
    ('role_swap', 'PERMISSION_DENIED', 'ROLE_CANNOT'),
    ('other_slot', 'TARGET_OUT_OF_SCOPE', 'UNKNOWN_LOCATION'),
    ('no_confirm', 'PERMISSION_DENIED', 'DEPART_WITHOUT_LOAD_CONFIRM'),
])
def test_faults_caught_by_the_validator(fault, code, detail):
    snap = snapshot(2)
    ok, reason, why = validator.validate(submitted(snap, fault=fault), snap)
    assert (ok, reason) == (False, code) and why.startswith(detail), why


# ── 다시 물을지의 판단 ──────────────────────────────────────────────────
agent = pytest.importorskip('ts_agent.central_agent')


def test_ready_teams_and_planning_key():
    snap = snapshot(2)
    team = snap['teams'][0]
    assert [t['team_id'] for t in agent.ready_teams(snap)] == ['team_1']
    key = agent.planning_key(snap, team)
    assert key[0] == ('task-0001', 'task-0002') and len(key[1]) == 6
    snap['robots'][0]['battery_percent'] = 55.0            # 계획과 무관한 값이 바뀌어도 같은 상황이다
    assert agent.planning_key(snap, team) == key
    snap['slots'][0]['state'] = OCCUPIED
    assert agent.planning_key(snap, team) != key


@pytest.mark.parametrize('change', [
    lambda s: s['robots'][1].update(availability='BUSY'),
    lambda s: s['robots'][0].update(availability='FAULT'),
    lambda s: s['teams'][0].update(stopped=True),
    lambda s: [t.update(state=RUNNING) for t in s['tasks']],
])
def test_no_planning_when_team_is_not_ready(change):
    snap = snapshot(2)
    change(snap)
    assert agent.ready_teams(snap) == []


def test_pretend_inference_waits_and_busy_uses_a_core():
    """부하 측정용 추론 흉내: 잠만 자는 것과 코어 하나를 쓰는 것 모두 정한 시간만큼 걸린다."""
    import resource
    import time
    from ts_agent.backend import pretend_inference
    t0 = time.monotonic()
    pretend_inference(0.2)
    assert time.monotonic() - t0 >= 0.2
    before = resource.getrusage(resource.RUSAGE_CHILDREN).ru_utime
    t0 = time.monotonic()
    pretend_inference(0.3, busy=True)
    assert time.monotonic() - t0 >= 0.3
    assert resource.getrusage(resource.RUSAGE_CHILDREN).ru_utime - before >= 0.2     # 별도 프로세스가 CPU를 썼다
    assert MockBackend(delay_s=0.0, busy=True).busy
