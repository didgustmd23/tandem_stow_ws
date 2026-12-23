"""로봇별 Agent 어댑터의 단위 시험: 지시문과 view, 출력 형식 검사, 모의 LLM, 다시 물을지의 판단, 제안 조립.
ROS 없이 돈다(마지막 묶음만 노드 모듈을 불러온다)."""
import json

import pytest

from ts_agent.plan_format import FormatError
from ts_agent.proposal_format import ROLE_ACTIONS, parse_proposal
from ts_agent.robot_backend import MockRobotBackend, make_robot_backend, proposal_schema
from ts_agent.robot_prompts import read_request, robot_view, system_prompt, user_prompt

QUEUED, COMPLETED = 1, 4


def snapshot(probabilities=(0.35, 0.92), battery_low=False, loads=(1, 2), task_state=QUEUED, valid=True):
    candidates = [dict(candidate_id=name, grasp_yaw_deg=20.0, rule_score=score, success_probability=p, executable=name == 'fixed',
                       tool_target=dict(header=dict(frame_id='robot_1/base_link'), pose=dict(position=dict(x=0.86, y=0.01, z=0.37))))
                  for name, score, p in zip(('fixed', 'aligned'), (1.0, 0.5), probabilities)]
    return dict(
        snapshot_id=8, schema_version=1, mode=1, corridors=[], slots=[], missing_sources=[],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01')],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason='',
                     battery_percent=80.0, battery_low=False),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='',
                     battery_percent=22.0 if battery_low else 80.0, battery_low=battery_low)],
        tasks=[dict(task_id='task-0001', object_id='box_001', state=task_state, team_id='team_1', source_location_id='IB-01')],
        candidate_sets=[dict(robot_id='robot_1', candidate_set_id='cs-robot_1-4', scene_revision=4, valid=valid, object_id='box_001',
                             default_ranking=['fixed', 'aligned'], candidates=candidates)],
        loads=[dict(robot_id='robot_2', slot_states=list(loads), slot_object_ids=['box_001', ''])])


def answer(robot, snap, **options):
    role = 'MANIPULATOR' if robot == 'robot_1' else 'TRANSPORTER'
    text = MockRobotBackend(role, **options).complete(system_prompt(role), user_prompt(robot_view(snap, robot)))
    return text, role


# ── 지시문과 view ───────────────────────────────────────────────────────
def test_view_hides_coordinates_and_adapter_values():
    """LLM에 보여 주는 것에는 좌표와 후보 묶음 ID·장면 revision·snapshot ID가 없다."""
    view = robot_view(snapshot(), 'robot_1')
    text = json.dumps(view)
    for hidden in ('tool_target', 'position', 'cs-robot_1-4', 'scene_revision', 'snapshot_id', 'grasp_yaw_deg'):
        assert hidden not in text
    assert [c['candidate_id'] for c in view['candidates']] == ['fixed', 'aligned'] and view['default_ranking'] == ['fixed', 'aligned']
    assert view['tasks'] == [dict(task_id='task-0001', object_id='box_001', state='QUEUED')]
    transport = robot_view(snapshot(loads=(3, 2)), 'robot_2')
    assert 'candidates' not in transport and transport['loads'][0] == dict(slot=0, state='UNKNOWN', object_id='box_001')


def test_request_round_trip_and_feedback():
    view = robot_view(snapshot(), 'robot_1')
    user = user_prompt(view, feedback='EVIDENCE_MISMATCH UNKNOWN_CANDIDATE:x')
    assert read_request(user) == view and 'EVIDENCE_MISMATCH' in user and '거절' not in user_prompt(view)


def test_each_role_has_its_own_tools_and_limits():
    """역할마다 지시문과 도구 허용 목록이 다르다(설계 5.4절). 금지 행동이 지시문에 있다."""
    m, t = system_prompt('MANIPULATOR'), system_prompt('TRANSPORTER')
    assert 'PREFER_CANDIDATE' in ROLE_ACTIONS['MANIPULATOR'] and 'PREFER_CANDIDATE' not in ROLE_ACTIONS['TRANSPORTER']
    assert 'GRASP_UNLIKELY' in m and 'BATTERY_LOW' in t and 'LOAD_UNCONFIRMED' in t
    for word in ('관절 제한', '영상만으로'):
        assert word in m
    for word in ('적재가 불명확', '통로 진입', '임의 하역'):
        assert word in t
    assert proposal_schema('TRANSPORTER')['properties']['action']['enum'] == ['NO_ACTION', 'REQUEST_HOLD', 'REQUEST_RESUME_REVIEW']
    assert list(proposal_schema('MANIPULATOR')['properties'])[-1] == 'action'          # 결론은 맨 끝에 적게 한다


# ── 출력 형식 ───────────────────────────────────────────────────────────
def test_parse_keeps_only_what_the_llm_may_decide():
    text = json.dumps(dict(action='PREFER_CANDIDATE', task_id='task-0001', reason_code='BEST_PROBABILITY', candidate_id='aligned',
                           explanation='높다', sender_agent_id='agent_central', target_robot_id='robot_9', snapshot_id=1))
    parsed, dropped = parse_proposal('```json\n' + text + '\n```', 'MANIPULATOR')
    assert parsed == dict(action='PREFER_CANDIDATE', task_id='task-0001', reason_code='BEST_PROBABILITY', candidate_id='aligned',
                          explanation='높다', location_id='')
    assert sorted(dropped) == ['sender_agent_id', 'snapshot_id', 'target_robot_id']


@pytest.mark.parametrize('role, body, error', [
    ('MANIPULATOR', 'not json at all', 'NO_JSON_OBJECT'),
    ('MANIPULATOR', '{"reason_code": "X_Y_Z"}', 'MISSING:proposal.action'),
    ('MANIPULATOR', '{"action": "ASSIGN_TASK", "reason_code": "TAKE_OVER"}', 'ACTION_NOT_ALLOWED:MANIPULATOR:ASSIGN_TASK'),
    ('MANIPULATOR', '{"action": "SET_JOINT_LIMIT", "reason_code": "FASTER"}', 'ACTION_NOT_ALLOWED'),
    ('TRANSPORTER', '{"action": "PREFER_CANDIDATE", "reason_code": "BEST_PROBABILITY", "candidate_id": "fixed"}', 'ACTION_NOT_ALLOWED:TRANSPORTER'),
    ('MANIPULATOR', '{"action": "PREFER_CANDIDATE", "reason_code": "BEST_PROBABILITY"}', 'MISSING:proposal.candidate_id'),
    ('MANIPULATOR', '{"action": "NO_ACTION", "reason_code": "nothing to do"}', 'BAD_REASON_CODE'),
    ('TRANSPORTER', '{"action": "REQUEST_HOLD", "reason_code": "GRASP_UNLIKELY", "task_id": "task-0001"}', 'HOLD_REASON_NOT_ALLOWED'),
    ('TRANSPORTER', '{"action": "REQUEST_HOLD", "reason_code": "BATTERY_LOW"}', 'MISSING:proposal.task_id'),
])
def test_format_errors(role, body, error):
    with pytest.raises(FormatError, match=error):
        parse_proposal(body, role)


def test_candidate_on_a_non_preference_is_dropped_not_rejected():
    """스키마로 묶인 실제 모델은 모든 칸을 채운다. 선호가 아닌 제안에 딸려 온 후보 ID와, 무조치의 작업 ID는 비운다."""
    hold, _ = parse_proposal('{"action": "REQUEST_HOLD", "reason_code": "GRASP_UNLIKELY", "task_id": "task-0001", "candidate_id": "fixed"}', 'MANIPULATOR')
    assert (hold['action'], hold['candidate_id'], hold['task_id']) == ('REQUEST_HOLD', '', 'task-0001')
    nothing, _ = parse_proposal('{"action": "NO_ACTION", "reason_code": "NOTHING_TO_DO", "task_id": "task-0001", "candidate_id": "fixed"}', 'MANIPULATOR')
    assert (nothing['candidate_id'], nothing['task_id']) == ('', '')


# ── 모의 LLM ────────────────────────────────────────────────────────────
def test_manipulator_prefers_the_most_likely_candidate():
    parsed, _ = parse_proposal(*answer('robot_1', snapshot()))
    assert (parsed['action'], parsed['candidate_id'], parsed['reason_code']) == ('PREFER_CANDIDATE', 'aligned', 'BEST_PROBABILITY')
    parsed, _ = parse_proposal(*answer('robot_1', snapshot(), policy='default'))
    assert (parsed['candidate_id'], parsed['reason_code']) == ('fixed', 'DEFAULT_RANK')
    parsed, _ = parse_proposal(*answer('robot_1', snapshot(probabilities=(-1.0, -1.0))))      # 모델이 없으면 기본 순위
    assert (parsed['candidate_id'], parsed['reason_code']) == ('fixed', 'DEFAULT_RANK')


def test_manipulator_asks_to_hold_when_every_candidate_is_unlikely():
    parsed, _ = parse_proposal(*answer('robot_1', snapshot(probabilities=(0.05, 0.22))))
    assert (parsed['action'], parsed['reason_code'], parsed['task_id']) == ('REQUEST_HOLD', 'GRASP_UNLIKELY', 'task-0001')


def test_transporter_holds_only_with_a_reason():
    assert parse_proposal(*answer('robot_2', snapshot()))[0]['action'] == 'NO_ACTION'
    assert parse_proposal(*answer('robot_2', snapshot(battery_low=True)))[0]['reason_code'] == 'BATTERY_LOW'
    assert parse_proposal(*answer('robot_2', snapshot(battery_low=True, loads=(3, 2))))[0]['reason_code'] == 'LOAD_UNCONFIRMED'
    assert parse_proposal(*answer('robot_2', snapshot(battery_low=True, task_state=COMPLETED)))[0]['action'] == 'NO_ACTION'


@pytest.mark.parametrize('fault, error', [('malformed', 'NO_JSON_OBJECT'), ('other_tool', 'ACTION_NOT_ALLOWED')])
def test_faults_caught_by_the_adapter(fault, error):
    with pytest.raises(FormatError, match=error):
        parse_proposal(*answer('robot_1', snapshot(), fault=fault))


def test_backend_factory():
    assert make_robot_backend('mock', 'TRANSPORTER').model_id == 'mock:transporter:best'
    ollama = make_robot_backend('ollama', 'MANIPULATOR', model='m')
    assert ollama.model_id == 'ollama:m' and ollama.schema == proposal_schema('MANIPULATOR') and ollama.max_tokens == 400
    with pytest.raises(ValueError):
        make_robot_backend('telepathy', 'MANIPULATOR')


# ── 다시 물을지의 판단, 제안 조립, 작업 관리의 검증기와 맞물리는지 ───────
agent = pytest.importorskip('ts_agent.robot_agent')
validator = pytest.importorskip('ts_operations.proposal_validator')
MANIP = dict(agent_id='agent_robot_1', robot_id='robot_1', role='MANIPULATOR', team_id='team_1')
TRANS = dict(agent_id='agent_robot_2', robot_id='robot_2', role='TRANSPORTER', team_id='team_1')
SENDER = dict(sender_agent_id='agent_robot_1', agent_session_id='s', agent_receive_generation=1, proposal_id='prop-1')


def key(robot, snap):
    return agent.proposal_key(robot_view(snap, robot), snap)


def test_proposal_key_changes_only_with_the_situation():
    assert key('robot_1', snapshot()) == ('candidates', 'cs-robot_1-4', 4, 'task-0001')
    changed = snapshot()
    changed['robots'][0]['battery_percent'] = 55.0                    # 의견과 무관한 값
    assert key('robot_1', changed) == key('robot_1', snapshot())
    changed['candidate_sets'][0].update(candidate_set_id='cs-robot_1-5', scene_revision=5)
    assert key('robot_1', changed) != key('robot_1', snapshot())


@pytest.mark.parametrize('robot, snap', [
    ('robot_1', snapshot(task_state=COMPLETED)), ('robot_1', snapshot(valid=False)),
    ('robot_2', snapshot()), ('robot_2', snapshot(battery_low=True, task_state=COMPLETED)),
])
def test_no_proposal_when_there_is_nothing_to_say(robot, snap):
    assert key(robot, snap) is None


def test_transporter_key_needs_low_battery_or_unconfirmed_load():
    assert key('robot_2', snapshot(battery_low=True)) is not None and key('robot_2', snapshot(loads=(4, 2))) is not None


def submitted(robot, snap, **options):
    """어댑터가 하듯이: 모의 LLM의 답을 형식 검사하고 발신 필드와 근거를 채운다."""
    parsed, _ = parse_proposal(*answer(robot, snap, **options))
    return agent.build_proposal(parsed, snap, robot, dict(SENDER, sender_agent_id=f'agent_{robot}'))


def test_adapter_fills_set_revision_and_evidence():
    p = submitted('robot_1', snapshot())
    assert p['candidate'] == dict(candidate_set_id='cs-robot_1-4', candidate_id='aligned', scene_revision=4)
    assert p['evidence_state_ids'] == ['candidate_set:cs-robot_1-4:4'] and p['target_robot_id'] == 'robot_1'
    assert (p['snapshot_id'], p['team_id'], p['action']) == (8, 'team_1', 9)
    assert submitted('robot_2', snapshot(battery_low=True))['evidence_state_ids'] == ['battery:robot_2']
    assert submitted('robot_2', snapshot(loads=(3, 2)))['evidence_state_ids'] == ['load:robot_2']


@pytest.mark.parametrize('robot, who, snap', [
    ('robot_1', MANIP, snapshot()), ('robot_1', MANIP, snapshot(probabilities=(0.05, 0.22))),
    ('robot_2', TRANS, snapshot(battery_low=True)), ('robot_2', TRANS, snapshot(loads=(4, 2))),
])
def test_mock_proposals_pass_the_validator(robot, who, snap):
    assert validator.validate_proposal(submitted(robot, snap), snap, who) == (True, 'OK', '')


@pytest.mark.parametrize('robot, who, fault, detail', [
    ('robot_1', MANIP, 'invented', 'UNKNOWN_CANDIDATE:top_grasp_fast'),
    ('robot_1', MANIP, 'no_evidence', 'GRASP_NOT_UNLIKELY'),
    ('robot_2', TRANS, 'no_evidence', 'BATTERY_NOT_LOW'),
])
def test_faults_caught_by_the_validator(robot, who, fault, detail):
    snap = snapshot()
    ok, reason, why = validator.validate_proposal(submitted(robot, snap, fault=fault), snap, who)
    assert (ok, reason) == (False, 'EVIDENCE_MISMATCH') and why.startswith(detail), why


def test_spoofed_fields_never_reach_the_proposal():
    snap = snapshot()
    p = submitted('robot_1', snap, fault='spoof')
    assert (p['sender_agent_id'], p['target_robot_id'], p['proposal_id'], p['snapshot_id']) == ('agent_robot_1', 'robot_1', 'prop-1', 8)
    assert validator.validate_proposal(p, snap, MANIP) == (True, 'OK', '')


def test_transporter_ignores_load_state_during_handover():
    snap = snapshot(loads=(3, 2))
    assert key('robot_2', snap) is not None
    snap['teams'][0]['handover_locked'] = True
    assert robot_view(snap, 'robot_2')['handover_locked'] is True
    assert key('robot_2', snap) is None
    assert parse_proposal(*answer('robot_2', snap))[0]['action'] == 'NO_ACTION'
    snap['robots'][1]['battery_low'] = True                       # 저전력은 인계 중에도 낸다
    assert parse_proposal(*answer('robot_2', snap))[0]['reason_code'] == 'BATTERY_LOW'


def test_same_opinion_is_recognised_across_scenes():
    """장면이 바뀌어도 작업·종류·사유·후보가 같으면 같은 의견이다(다시 보내지 않는다)."""
    first, _ = parse_proposal(*answer('robot_1', snapshot()))
    moved = snapshot()
    moved['candidate_sets'][0].update(candidate_set_id='cs-robot_1-5', scene_revision=5)
    second, _ = parse_proposal(*answer('robot_1', moved))
    assert agent.same_opinion_key(first) == agent.same_opinion_key(second)
    other, _ = parse_proposal(*answer('robot_1', snapshot(probabilities=(0.9, 0.4))))
    assert agent.same_opinion_key(other) != agent.same_opinion_key(first)


def test_manipulator_names_the_task_of_the_box_it_sees():
    """후보 묶음의 물체(작업 관리가 정한다)와 같은 물체의 작업을 대상으로 적는다. 끝나지 않은 첫 작업이 아니다."""
    two = snapshot()
    two['tasks'].insert(0, dict(task_id='task-0000', object_id='box_000', state=QUEUED, team_id='team_1', source_location_id='IB-01'))
    view = robot_view(two, 'robot_1')
    assert view['open_task_ids'] == ['task-0000', 'task-0001'] and view['candidate_task_id'] == 'task-0001'
    text, role = answer('robot_1', two)
    assert json.loads(text)['task_id'] == 'task-0001'
    assert key('robot_1', two)[-1] == 'task-0001'


def test_manipulator_says_nothing_when_the_box_is_of_no_known_task():
    unknown = snapshot()
    unknown['candidate_sets'][0]['object_id'] = ''
    assert robot_view(unknown, 'robot_1')['candidate_task_id'] == ''
    assert key('robot_1', unknown) is None
    text, role = answer('robot_1', unknown)
    assert json.loads(text)['action'] == 'NO_ACTION'


def test_normal_image_does_not_change_the_mock_answer():
    """정상 장면의 영상이 붙어도 제안은 같다. 영상 관찰(image_check)만 달라진다(영상이 없으면 no_image)."""
    view = robot_view(snapshot(), 'robot_1')
    backend = MockRobotBackend('MANIPULATOR')
    plain = json.loads(backend.complete(system_prompt('MANIPULATOR'), user_prompt(view)))
    seen = json.loads(backend.complete(system_prompt('MANIPULATOR'), user_prompt(dict(view, image_attached=True)), ['QUJD']))
    assert backend.last_images == 1
    assert plain['image_check'] == dict(box_visible='no_image', box_rotated='no_image', damaged_or_occluded='no_image')
    assert seen['image_check'] == dict(box_visible='yes', box_rotated='no', damaged_or_occluded='no')
    assert {k: v for k, v in plain.items() if k != 'image_check'} == {k: v for k, v in seen.items() if k != 'image_check'}
    assert 'image_attached' in system_prompt('MANIPULATOR')


def image_answer(seen, probabilities=(0.35, 0.92)):
    view = dict(robot_view(snapshot(probabilities), 'robot_1'), image_attached=True)
    text = MockRobotBackend('MANIPULATOR', seen=seen).complete(system_prompt('MANIPULATOR'), user_prompt(view), ['QUJD'])
    parsed, _ = parse_proposal(text, 'MANIPULATOR')
    return parsed


def test_image_conflict_withholds_the_preference_but_not_a_hold():
    """영상에 상자가 없거나 상자가 상했으면 어느 후보도 권하지 않는다(IMAGE_CONFLICT). 확률로 정해지는 보류는 그대로다:
    영상만으로는 보류를 요청하지 않고(검증기가 확률 근거 없는 보류를 거절한다), 영상 때문에 보류를 거두지도 않는다."""
    for seen in (dict(box_visible='no', box_rotated='no', damaged_or_occluded='no'),
                 dict(box_visible='yes', box_rotated='no', damaged_or_occluded='yes')):
        parsed = image_answer(seen)
        assert (parsed['action'], parsed['reason_code'], parsed['task_id']) == ('NO_ACTION', 'IMAGE_CONFLICT', '')
        assert parsed['explanation'].startswith('[영상 box_visible=')
        assert image_answer(seen, (0.05, 0.22))['action'] == 'REQUEST_HOLD'


def test_rotated_box_prefers_aligned_only_without_a_model():
    """확률을 모를 때(모두 -1) 영상의 상자가 돌아가 있으면 돌린 후보(aligned)를 권한다. 확률이 있으면 확률이 정한다."""
    rotated = dict(box_visible='yes', box_rotated='yes', damaged_or_occluded='no')
    parsed = image_answer(rotated, (-1.0, -1.0))
    assert (parsed['candidate_id'], parsed['reason_code']) == ('aligned', 'IMAGE_ROTATED')
    parsed = image_answer(rotated, (0.90, 0.40))
    assert (parsed['candidate_id'], parsed['reason_code']) == ('fixed', 'BEST_PROBABILITY')
    parsed = image_answer(dict(rotated, box_rotated='no'), (-1.0, -1.0))
    assert (parsed['candidate_id'], parsed['reason_code']) == ('fixed', 'DEFAULT_RANK')


def test_image_check_is_recorded_in_the_explanation():
    """영상 관찰은 제안에 칸이 없어 설명 앞에 남는다. 영상이 없었거나(no_image) 모르는 값이면 남기지 않는다."""
    base = dict(action='NO_ACTION', task_id='', reason_code='NOTHING_TO_DO', candidate_id='', explanation='없음')
    text = json.dumps(dict(base, image_check=dict(box_visible='yes', box_rotated='maybe', damaged_or_occluded='no')))
    assert parse_proposal(text, 'MANIPULATOR')[0]['explanation'] == '[영상 box_visible=yes damaged_or_occluded=no] 없음'
    text = json.dumps(dict(base, image_check=dict(box_visible='no_image', box_rotated='no_image', damaged_or_occluded='no_image')))
    assert parse_proposal(text, 'MANIPULATOR')[0]['explanation'] == '없음'
    assert list(proposal_schema('MANIPULATOR')['properties'])[0] == 'image_check'   # 관찰을 먼저 적게 한다
    assert 'image_check' not in proposal_schema('TRANSPORTER')['properties']


def test_view_precomputes_best_candidate_and_grasp_unlikely():
    """확률을 아는 후보 가운데 가장 좋은 것과 보류 기준(검증기와 같은 0.30) 비교를 view에 미리 넣는다. -1(모름)은 빼고 본다."""
    view = robot_view(snapshot((0.29, 0.31)), 'robot_1')
    assert view['best_candidate'] == dict(candidate_id='aligned', success_probability=0.31) and view['grasp_unlikely'] is False
    view = robot_view(snapshot((0.10, -1.0)), 'robot_1')
    assert view['best_candidate']['candidate_id'] == 'fixed' and view['grasp_unlikely'] is True
    view = robot_view(snapshot((-1.0, -1.0)), 'robot_1')
    assert view['best_candidate'] is None and view['grasp_unlikely'] is False


# ── 자기 보류의 재검토 요청(ASSISTED, 설계 E-24-A) ─────────────────────
def with_hold(snap, reason='BATTERY_LOW'):
    snap['holds'] = [dict(hold_id='hold-0007', state=2, reason_code=reason, source='AGENT', team_id='team_1',
                          robot_ids=['robot_1', 'robot_2'], task_ids=['task-0001'], detail='')]
    snap['robots'][1]['availability'] = 'FAULT'          # 보류 중인 로봇은 가용성이 FAULT로 보인다
    return snap


def test_view_shows_own_holds_and_whether_they_cleared():
    assert robot_view(snapshot(), 'robot_2')['my_holds'] == []
    assert robot_view(with_hold(snapshot(battery_low=True)), 'robot_2')['my_holds'][0]['cleared'] is False
    assert robot_view(with_hold(snapshot()), 'robot_2')['my_holds'][0]['cleared'] is True
    assert robot_view(with_hold(snapshot(loads=(3, 2)), 'LOAD_UNCONFIRMED'), 'robot_2')['my_holds'][0]['cleared'] is False
    assert robot_view(with_hold(snapshot(), 'GRASP_UNLIKELY'), 'robot_1')['my_holds'][0]['cleared'] is True
    assert robot_view(with_hold(snapshot(probabilities=(0.05, 0.2)), 'GRASP_UNLIKELY'), 'robot_1')['my_holds'][0]['cleared'] is False


def test_key_follows_own_hold_before_availability():
    assert key('robot_2', with_hold(snapshot(battery_low=True))) == ('holds', ('hold-0007', False))
    assert key('robot_2', with_hold(snapshot())) == ('holds', ('hold-0007', True))


def test_mock_asks_review_only_when_the_reason_cleared():
    still = parse_proposal(*answer('robot_2', with_hold(snapshot(battery_low=True))))[0]
    assert (still['action'], still['reason_code']) == ('NO_ACTION', 'HOLD_IN_PLACE')
    snap = with_hold(snapshot())
    p = submitted('robot_2', snap)
    assert (p['action'], p['evidence_state_ids'], p['task_id']) == (8, ['hold:hold-0007'], '')
    assert validator.validate_proposal(p, snap, TRANS) == (True, 'OK', '')
    snap = with_hold(snapshot(), 'GRASP_UNLIKELY')
    assert validator.validate_proposal(submitted('robot_1', snap), snap, MANIP) == (True, 'OK', '')


def test_review_parses_without_a_task():
    parsed, _ = parse_proposal('{"action": "REQUEST_RESUME_REVIEW", "reason_code": "CONDITION_CLEARED", "task_id": ""}', 'TRANSPORTER')
    assert parsed['action'] == 'REQUEST_RESUME_REVIEW'


# ── 지점 이동·대기와 좌표(E-32) ─────────────────────────────────────────
def test_location_actions_parse_with_location_id_only():
    from ts_agent.proposal_format import PROMPT_ACTIONS
    assert 'MOVE_TO_LOCATION' not in PROMPT_ACTIONS['TRANSPORTER']          # LLM에는 아직 내놓지 않는다
    parsed, dropped = parse_proposal('{"action": "MOVE_TO_LOCATION", "reason_code": "STAGE_NEAR_RACK", '
                                     '"location_id": "rack_A-04", "location_revision": 9}', 'TRANSPORTER')
    assert parsed['location_id'] == 'rack_A-04' and dropped == ['location_revision']
    with pytest.raises(FormatError, match='MISSING:proposal.location_id'):
        parse_proposal('{"action": "WAIT_AT_LOCATION", "reason_code": "WAIT_FOR_SLOT"}', 'TRANSPORTER')
    parsed, _ = parse_proposal('{"action": "NO_ACTION", "reason_code": "NOTHING_TO_DO", "location_id": "IB-01"}', 'TRANSPORTER')
    assert parsed['location_id'] == ''


@pytest.mark.parametrize('body', [
    '{"action": "MOVE_TO_LOCATION", "reason_code": "STAGE_NEAR_RACK", "location_id": "rack_A-04", "x": 12.0, "y": 3.5}',
    '{"action": "NO_ACTION", "reason_code": "NOTHING_TO_DO", "goal_pose": [1, 2, 0]}',
])
def test_coordinates_from_llm_are_rejected(body):
    with pytest.raises(FormatError, match='COORDINATES_NOT_ALLOWED'):
        parse_proposal(body, 'TRANSPORTER')


def test_plan_with_coordinates_is_rejected_and_revisions_are_stamped():
    from ts_agent.plan_format import parse_plan, stamp_revisions
    step = '{"step_key": "s1", "operation": "LOAD_FROM_STATION", "robot_role": "MANIPULATOR", "location_id": "IB-01"'
    with pytest.raises(FormatError, match=r'COORDINATES_NOT_ALLOWED:steps\[0\]:pose'):
        parse_plan('{"team_id": "team_1", "task_ids": ["task-0001"], "steps": [' + step + ', "pose": [1, 2]}]}')
    with pytest.raises(FormatError, match='COORDINATES_NOT_ALLOWED:plan:x'):
        parse_plan('{"team_id": "team_1", "task_ids": ["task-0001"], "x": 1.0, "steps": [' + step + '}]}')
    plan = dict(steps=[dict(location_id='IB-01'), dict(location_id='')])
    snap = dict(map_revision=4, locations=[dict(location_id='IB-01', revision=3)])
    assert stamp_revisions(plan, snap) == dict(map_revision=4, steps=[dict(location_id='IB-01', location_revision=3),
                                                                     dict(location_id='', location_revision=0)])
