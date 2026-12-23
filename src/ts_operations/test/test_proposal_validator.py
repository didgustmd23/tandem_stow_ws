"""로봇별 Agent 제안 검증기의 단위 시험. ROS 없이 돈다."""
import copy

import pytest

from ts_operations.proposal_validator import ACTION_IDS, GRASP_UNLIKELY_BELOW, validate_proposal

QUEUED, RUNNING, COMPLETED = 1, 3, 4
MANIP = dict(agent_id='agent_robot_1', robot_id='robot_1', role='MANIPULATOR', team_id='team_1')
TRANS = dict(agent_id='agent_robot_2', robot_id='robot_2', role='TRANSPORTER', team_id='team_1')


def snapshot(probabilities=(0.35, 0.92), battery_low=False, loads=(1, 2), task_state=QUEUED):
    candidates = [dict(candidate_id=name, grasp_yaw_deg=0.0, rule_score=score, success_probability=p, executable=name == 'fixed')
                  for name, score, p in zip(('fixed', 'aligned'), (1.0, 0.5), probabilities)]
    return dict(
        snapshot_id=8, schema_version=1, mode=1, corridors=[], slots=[], missing_sources=[],
        teams=[dict(team_id='team_1', manipulator_id='robot_1', transport_id='robot_2', station_id='IB-01')],
        robots=[dict(robot_id='robot_1', team_id='team_1', role='MANIPULATOR', availability='AVAILABLE', fault_reason='',
                     battery_percent=80.0, battery_low=False),
                dict(robot_id='robot_2', team_id='team_1', role='TRANSPORTER', availability='AVAILABLE', fault_reason='',
                     battery_percent=22.0 if battery_low else 80.0, battery_low=battery_low)],
        tasks=[dict(task_id='task-0001', object_id='box_001', state=task_state, team_id='team_1', source_location_id='IB-01')],
        candidate_sets=[dict(robot_id='robot_1', candidate_set_id='cs-robot_1-4', scene_revision=4, valid=True, object_id='box_001',
                             default_ranking=['fixed', 'aligned'], candidates=candidates)],
        loads=[dict(robot_id='robot_2', slot_states=list(loads), slot_object_ids=['box_001', ''])])


def proposal(kind, agent=MANIP, **change):
    p = dict(sender_agent_id=agent['agent_id'], agent_session_id='s', agent_receive_generation=1, proposal_id='prop-1',
             schema_version=1, action=ACTION_IDS[kind], team_id='team_1', target_robot_id=agent['robot_id'],
             task_id='task-0001', snapshot_id=8, reason_code='NOTHING_TO_DO', evidence_state_ids=[],
             candidate=dict(candidate_set_id='', candidate_id='', scene_revision=0), explanation='')
    if kind == 'PREFER_CANDIDATE':
        p.update(reason_code='BEST_PROBABILITY', evidence_state_ids=['candidate_set:cs-robot_1-4:4'],
                 candidate=dict(candidate_set_id='cs-robot_1-4', candidate_id='aligned', scene_revision=4))
    p.update(change)
    return p


def hold(reason, agent, **change):
    evidence = {'GRASP_UNLIKELY': 'candidate_set:cs-robot_1-4:4', 'BATTERY_LOW': 'battery:robot_2', 'LOAD_UNCONFIRMED': 'load:robot_2'}[reason]
    fields = dict(reason_code=reason, evidence_state_ids=[evidence])
    fields.update(change)
    return proposal('REQUEST_HOLD', agent, **fields)


def test_valid_proposals_pass():
    assert validate_proposal(proposal('PREFER_CANDIDATE'), snapshot(), MANIP) == (True, 'OK', '')
    assert validate_proposal(proposal('NO_ACTION'), snapshot(), MANIP) == (True, 'OK', '')
    assert validate_proposal(proposal('NO_ACTION', TRANS), snapshot(), TRANS) == (True, 'OK', '')
    assert validate_proposal(hold('GRASP_UNLIKELY', MANIP), snapshot(probabilities=(0.08, 0.21)), MANIP) == (True, 'OK', '')
    assert validate_proposal(hold('BATTERY_LOW', TRANS), snapshot(battery_low=True), TRANS) == (True, 'OK', '')
    assert validate_proposal(hold('LOAD_UNCONFIRMED', TRANS), snapshot(loads=(3, 2)), TRANS) == (True, 'OK', '')
    assert validate_proposal(hold('LOAD_UNCONFIRMED', TRANS), snapshot(loads=(4, 2)), TRANS)[0]


@pytest.mark.parametrize('change, detail', [
    (dict(schema_version=2), 'SCHEMA_VERSION'), (dict(action=0), 'UNKNOWN_ACTION'), (dict(action=42), 'UNKNOWN_ACTION'),
    (dict(proposal_id=''), 'MISSING:proposal_id'), (dict(reason_code=''), 'MISSING:reason_code'),
    (dict(candidate=dict(candidate_set_id='cs-robot_1-4', candidate_id='', scene_revision=4)), 'MISSING:candidate'),
    (dict(evidence_state_ids=[]), 'MISSING:evidence_state_ids'), (dict(task_id=7), 'NOT_TEXT:task_id'),
])
def test_schema_errors(change, detail):
    ok, reason, why = validate_proposal(proposal('PREFER_CANDIDATE', **change), snapshot(), MANIP)
    assert (ok, reason) == (False, 'SCHEMA_INVALID') and why.startswith(detail), why


def test_candidate_is_only_for_preference():
    p = proposal('NO_ACTION', candidate=dict(candidate_set_id='cs-robot_1-4', candidate_id='fixed', scene_revision=4))
    assert validate_proposal(p, snapshot(), MANIP)[:2] == (False, 'SCHEMA_INVALID')


def test_stale_snapshot_and_scene_are_not_violations():
    """낡은 snapshot, 사라진 후보 묶음, 바뀐 장면은 STALE_SNAPSHOT이다(발신자 위반으로 세지 않는 사유)."""
    assert validate_proposal(proposal('PREFER_CANDIDATE', snapshot_id=7), snapshot(), MANIP)[:2] == (False, 'STALE_SNAPSHOT')


def test_old_snapshot_passes_when_own_team_area_is_unchanged():
    """다른 팀만 바뀐 사이에 온 제안은 통과(자기 팀 영역으로 본다). 후보 묶음·장면 검사는 그대로다."""
    old = proposal('PREFER_CANDIDATE', snapshot_id=7)
    asked = []
    same = lambda sid, team: asked.append((sid, team)) or True
    assert validate_proposal(old, snapshot(), MANIP, same)[:2] == (True, 'OK')
    assert asked == [(7, 'team_1')]
    assert validate_proposal(old, snapshot(), MANIP, lambda sid, team: False)[:2] == (False, 'STALE_SNAPSHOT')
    gone = proposal('PREFER_CANDIDATE', snapshot_id=7,
                    candidate=dict(candidate_set_id='cs-robot_1-3', candidate_id='fixed', scene_revision=3))
    assert validate_proposal(gone, snapshot(), MANIP, same)[:2] == (False, 'STALE_SNAPSHOT')
    gone = proposal('PREFER_CANDIDATE', candidate=dict(candidate_set_id='cs-robot_1-3', candidate_id='fixed', scene_revision=3))
    assert validate_proposal(gone, snapshot(), MANIP) == (False, 'STALE_SNAPSHOT', 'CANDIDATE_SET_GONE:cs-robot_1-3')
    moved = proposal('PREFER_CANDIDATE', candidate=dict(candidate_set_id='cs-robot_1-4', candidate_id='fixed', scene_revision=3))
    assert validate_proposal(moved, snapshot(), MANIP)[:2] == (False, 'STALE_SNAPSHOT')


@pytest.mark.parametrize('change, detail', [
    (dict(team_id='team_2'), 'OTHER_TEAM'), (dict(target_robot_id='robot_2'), 'OTHER_ROBOT'),
    (dict(task_id='task-9999'), 'UNKNOWN_TASK'),
])
def test_out_of_scope(change, detail):
    ok, reason, why = validate_proposal(proposal('PREFER_CANDIDATE', **change), snapshot(), MANIP)
    assert (ok, reason) == (False, 'TARGET_OUT_OF_SCOPE') and why.startswith(detail), why


def test_permission_by_role():
    """운송 로봇은 후보를 고를 수 없고, 어느 로봇 Agent도 배정·재시도 같은 제안을 낼 수 없다. 보류 사유도 역할마다 다르다."""
    p = proposal('PREFER_CANDIDATE', TRANS)
    assert validate_proposal(p, snapshot(), TRANS) == (False, 'PERMISSION_DENIED', 'ACTION_NOT_ALLOWED:TRANSPORTER:PREFER_CANDIDATE')
    without_sets = snapshot()
    without_sets['candidate_sets'] = []               # 운송 로봇의 snapshot에는 후보 묶음이 없다. 그래도 권한 위반으로 걸려야 한다
    assert validate_proposal(p, without_sets, TRANS)[1] == 'PERMISSION_DENIED'
    for action in ('ASSIGN_TASK', 'RECOMMEND_RETRY', 'RECOMMEND_REASSIGN'):   # 재검토 요청·지점 이동은 받는다(E-24-A, E-32)
        assert validate_proposal(proposal(action), snapshot(), MANIP)[:2] == (False, 'PERMISSION_DENIED')
    wrong = hold('BATTERY_LOW', MANIP, evidence_state_ids=['candidate_set:cs-robot_1-4:4'])
    assert validate_proposal(wrong, snapshot(), MANIP)[2] == 'HOLD_REASON_NOT_ALLOWED:MANIPULATOR:BATTERY_LOW'


def test_invented_candidate_and_unknown_evidence():
    p = proposal('PREFER_CANDIDATE', candidate=dict(candidate_set_id='cs-robot_1-4', candidate_id='top_grasp_fast', scene_revision=4))
    assert validate_proposal(p, snapshot(), MANIP) == (False, 'EVIDENCE_MISMATCH', 'UNKNOWN_CANDIDATE:top_grasp_fast')
    for evidence in ('candidate_set:cs-robot_1-4:9', 'battery:robot_2', 'weather:rain'):
        ok, reason, why = validate_proposal(proposal('PREFER_CANDIDATE', evidence_state_ids=[evidence]), snapshot(), MANIP)
        assert (ok, reason) == (False, 'EVIDENCE_MISMATCH') and why.startswith('UNKNOWN_EVIDENCE'), why


def test_hold_needs_supporting_state():
    """상태가 뒷받침하지 않는 보류 요청은 근거 불일치다(설계: 근거 없는 요청은 발신자 위반)."""
    assert validate_proposal(hold('GRASP_UNLIKELY', MANIP), snapshot(probabilities=(0.35, 0.92)), MANIP) == \
        (False, 'EVIDENCE_MISMATCH', 'GRASP_NOT_UNLIKELY:0.92')
    assert validate_proposal(hold('GRASP_UNLIKELY', MANIP), snapshot(probabilities=(-1.0, -1.0)), MANIP)[2] == 'NO_PROBABILITY'
    at_limit = snapshot(probabilities=(0.1, GRASP_UNLIKELY_BELOW))
    assert validate_proposal(hold('GRASP_UNLIKELY', MANIP), at_limit, MANIP)[1] == 'EVIDENCE_MISMATCH'
    assert validate_proposal(hold('BATTERY_LOW', TRANS), snapshot(), TRANS)[2] == 'BATTERY_NOT_LOW'
    assert validate_proposal(hold('LOAD_UNCONFIRMED', TRANS), snapshot(loads=(1, 2)), TRANS)[2] == 'LOAD_NOT_UNCONFIRMED'


def test_preconditions():
    done = snapshot(battery_low=True, task_state=COMPLETED)
    assert validate_proposal(hold('BATTERY_LOW', TRANS), done, TRANS) == (False, 'PRECONDITION_FAILED', 'TASK_NOT_OPEN:task-0001')
    assert validate_proposal(hold('BATTERY_LOW', TRANS, task_id=''), snapshot(battery_low=True), TRANS)[2] == 'HOLD_WITHOUT_TASK'
    # 후보 선호는 그 상자의 작업을 대상으로 적어야 한다(작업을 비우면 어느 상자에 대한 의견인지 가릴 수 없다)
    no_task = proposal('PREFER_CANDIDATE', task_id='')
    assert validate_proposal(no_task, snapshot(), MANIP)[1:] == ('EVIDENCE_MISMATCH', 'CANDIDATE_OF_OTHER_OBJECT:box_001!=?')
    done = proposal('PREFER_CANDIDATE')
    assert validate_proposal(done, snapshot(task_state=COMPLETED), MANIP)[1:] == ('PRECONDITION_FAILED', 'TASK_NOT_OPEN:task-0001')
    assert validate_proposal(proposal('NO_ACTION', task_id=''), snapshot(task_state=COMPLETED), MANIP)[0]


def test_candidate_preference_must_name_the_task_of_that_box():
    two = snapshot()
    two['tasks'].append(dict(task_id='task-0002', object_id='box_002', state=QUEUED, team_id='team_1', source_location_id='IB-01'))
    ok = proposal('PREFER_CANDIDATE')
    assert validate_proposal(ok, two, MANIP) == (True, 'OK', '')
    other = proposal('PREFER_CANDIDATE', task_id='task-0002')          # 보이는 상자는 box_001(task-0001)이다
    assert validate_proposal(other, two, MANIP)[1:] == ('EVIDENCE_MISMATCH', 'CANDIDATE_OF_OTHER_OBJECT:box_001!=box_002')
    unknown = snapshot()
    unknown['candidate_sets'][0]['object_id'] = ''
    assert validate_proposal(ok, unknown, MANIP)[1:] == ('EVIDENCE_MISMATCH', 'CANDIDATE_OBJECT_UNKNOWN:cs-robot_1-4')
    low = snapshot(probabilities=(0.1, 0.2))
    low['tasks'] = two['tasks']
    grasp_hold = hold('GRASP_UNLIKELY', MANIP)
    assert validate_proposal(grasp_hold, low, MANIP)[0]
    assert validate_proposal(dict(grasp_hold, task_id='task-0002'), low, MANIP)[1] == 'EVIDENCE_MISMATCH'


def test_invalid_candidate_set_cannot_be_preferred():
    s = snapshot()
    s['candidate_sets'][0]['valid'] = False
    assert validate_proposal(proposal('PREFER_CANDIDATE'), s, MANIP)[:2] == (False, 'EVIDENCE_MISMATCH')


def test_validator_does_not_change_its_inputs():
    s, p = snapshot(), proposal('PREFER_CANDIDATE')
    before = copy.deepcopy((s, p))
    validate_proposal(p, s, MANIP)
    assert (s, p) == before


def test_hold_budget_merges_repeats_and_stops_at_the_limit():
    from ts_operations.proposal_validator import HoldBudget
    budget = HoldBudget(per_agent=1, per_task=2)
    assert budget.take('agent_robot_2', 'task-0001', 'BATTERY_LOW') == (True, 'hold-task-0001-1', False)
    assert budget.take('agent_robot_2', 'task-0001', 'BATTERY_LOW') == (True, 'hold-task-0001-1', True)      # 재전송은 합친다
    assert budget.take('agent_robot_2', 'task-0001', 'LOAD_UNCONFIRMED') == (False, 'AGENT_LIMIT:1', False)
    assert budget.take('agent_robot_1', 'task-0001', 'GRASP_UNLIKELY') == (True, 'hold-task-0001-2', False)
    assert budget.take('agent_robot_3', 'task-0001', 'BATTERY_LOW') == (False, 'TASK_LIMIT:2', False)
    assert budget.take('agent_robot_2', 'task-0002', 'LOAD_UNCONFIRMED') == (True, 'hold-task-0002-1', False)   # 작업마다 따로 센다


def test_load_hold_is_refused_while_the_handover_lock_is_on():
    """싣거나 내리는 중의 UNKNOWN은 확인 절차가 다룬다. 그때의 보류 요청은 근거가 없다."""
    s = snapshot(loads=(3, 2))
    assert validate_proposal(hold('LOAD_UNCONFIRMED', TRANS), s, TRANS) == (True, 'OK', '')
    s['teams'][0]['handover_locked'] = True
    assert validate_proposal(hold('LOAD_UNCONFIRMED', TRANS), s, TRANS) == (False, 'EVIDENCE_MISMATCH', 'LOAD_CHECK_IN_HANDOVER')
    low = snapshot(battery_low=True)
    low['teams'][0]['handover_locked'] = True
    assert validate_proposal(hold('BATTERY_LOW', TRANS), low, TRANS) == (True, 'OK', '')      # 저전력은 인계 중에도 근거가 된다


def test_desk_decides_which_object_a_candidate_set_is_for():
    """Agent 창구가 후보 묶음의 물체를 정하는 규칙(agent_desk.candidate_object)."""
    import threading
    from types import SimpleNamespace

    from ts_operations.agent_desk import AgentDesk
    team = dict(team_id='team_1', station_id='IB-01')

    def desk(tasks, picking=None):
        node = SimpleNamespace(lock=threading.RLock(), picking=picking or {},
                               tasks={t['id']: t for t in tasks})
        return SimpleNamespace(node=node)

    def task(i, step='', state=QUEUED, team_id=''):
        return dict(id=f'task-{i:04d}', object=f'box_{i:03d}', state=state, step=step, team=team_id, source='IB-01')

    one = desk([task(1)])
    assert AgentDesk.candidate_object(one, 'robot_1', team, dict(object_id=''), 10.0) == 'box_001'
    assert AgentDesk.candidate_object(one, 'robot_1', team, dict(object_id='box_009'), 10.0) == 'box_009'
    # 앞 상자는 실렸고(LOADED) 다음 상자만 작업대 쪽에 있다
    loaded = desk([task(1, 'LOADED', RUNNING, 'team_1'), task(2, 'LOAD', RUNNING, 'team_1')])
    assert AgentDesk.candidate_object(loaded, 'robot_1', team, dict(object_id=''), 10.0) == 'box_002'
    # 작업대 쪽에 둘이 기다리면 가릴 수 없다. 집는 중이면 그 물체다(묶음이 집기를 시작한 뒤에 왔을 때만)
    waiting = [task(1, 'LOAD', RUNNING, 'team_1'), task(2)]
    assert AgentDesk.candidate_object(desk(waiting), 'robot_1', team, dict(object_id=''), 10.0) == ''
    picking = desk(waiting, {'robot_1': ('box_001', 5.0)})
    assert AgentDesk.candidate_object(picking, 'robot_1', team, dict(object_id=''), 10.0) == 'box_001'
    assert AgentDesk.candidate_object(picking, 'robot_1', team, dict(object_id=''), 4.0) == ''


def test_desk_hands_over_only_a_current_opinion_that_arrived_in_time():
    """시험용 모드에서 집기 Goal에 실을 후보 선호를 고르는 규칙(agent_desk.preference_for). 기다리지 않는다."""
    from types import SimpleNamespace

    from ts_interfaces.msg import AgentReceiveState
    from ts_operations.agent_desk import AgentDesk
    now = __import__('time').monotonic()
    held = dict(valid=True, candidate_set_id='cs-robot_1-4', scene_revision=4)
    opinion = dict(agent='agent_robot_1', robot='robot_1', proposal_id='prop-1', candidate_set_id='cs-robot_1-4',
                   candidate_id='aligned', scene_revision=4, received=now - 1.0)

    def desk(state=AgentReceiveState.ACTIVE, preferences=None, candidates=None):
        return SimpleNamespace(receivers={'agent_robot_1': dict(state=state)}, bound={'agent_robot_1': {}},
                               preferences={'task-0001': opinion} if preferences is None else preferences,
                               candidates={'robot_1': (held, now)} if candidates is None else candidates)

    pick = AgentDesk.preference_for
    p, why = pick(desk(), 'robot_1', 'task-0001', now - 2.0)
    assert why == 'OK' and p['candidate_id'] == 'aligned' and p['proposal_id'] == 'prop-1'
    p, why = pick(desk(), 'robot_1', 'task-0001', now - 0.5)          # 관측 전의 의견이어도 장면이 그대로면 쓴다
    assert why == 'OK_SAME_SCENE' and p['candidate_id'] == 'aligned'
    assert pick(desk(), 'robot_1', 'task-0002', now - 2.0) == (None, 'NO_OPINION')
    assert pick(desk(state=AgentReceiveState.QUARANTINED), 'robot_1', 'task-0001', now - 2.0) == (None, 'AGENT_NOT_ACTIVE')
    moved = {'robot_1': (dict(held, candidate_set_id='cs-robot_1-5', scene_revision=5), now)}
    assert pick(desk(candidates=moved), 'robot_1', 'task-0001', now - 2.0) == (None, 'CANDIDATE_SET_CHANGED')
    old = {'robot_1': (held, now - 10.0)}
    assert pick(desk(candidates=old), 'robot_1', 'task-0001', now - 2.0) == (None, 'NO_CURRENT_CANDIDATE_SET')


def with_hold(snap, seat_hold='hold-0001', tasks=('task-0001',)):
    snap['holds'] = [dict(hold_id=seat_hold, state=2, reason_code='BATTERY_LOW', source='AGENT', team_id='team_1',
                          robot_ids=['robot_1', 'robot_2'], task_ids=list(tasks), detail='')] if seat_hold else []
    return snap


def review(agent=TRANS, **change):
    fields = dict(reason_code='CONDITION_CLEARED', task_id='', evidence_state_ids=['hold:hold-0001'])
    fields.update(change)
    return proposal('REQUEST_RESUME_REVIEW', agent, **fields)


def test_resume_review_names_one_own_hold():
    assert validate_proposal(review(), with_hold(snapshot()), TRANS)[0]
    assert validate_proposal(review(task_id='task-0001'), with_hold(snapshot()), TRANS)[0]
    assert validate_proposal(review(MANIP), with_hold(snapshot()), MANIP)[0]
    # 근거 없음, 보류 둘, 범위 밖(남의 자리)의 보류
    assert validate_proposal(review(evidence_state_ids=[]), with_hold(snapshot()), TRANS)[1] == 'SCHEMA_INVALID'
    two = review(evidence_state_ids=['hold:hold-0001', 'hold:hold-0002'])
    assert validate_proposal(two, with_hold(snapshot()), TRANS)[:2] == (False, 'SCHEMA_INVALID')
    ok, reason, why = validate_proposal(review(), with_hold(snapshot(), seat_hold=''), TRANS)
    assert (ok, reason) == (False, 'EVIDENCE_MISMATCH') and why.startswith('UNKNOWN_EVIDENCE'), why


def test_resume_review_task_must_be_in_the_hold():
    snap = with_hold(snapshot(), tasks=('task-0009',))
    assert validate_proposal(review(task_id='task-0001'), snap, TRANS) == (False, 'PRECONDITION_FAILED', 'TASK_NOT_IN_HOLD:task-0001')
