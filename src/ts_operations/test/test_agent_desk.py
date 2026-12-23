"""Agent 창구의 결합(4대로 넓히는 조건, docs/agent.md) 단위 시험. ROS 통신 없이 가짜 노드로 돈다."""
import threading
import types

import pytest

from builtin_interfaces.msg import Time
from ts_interfaces.msg import AgentProposal, AgentReceiveState

from ts_operations import agent_desk as desk_mod
from ts_operations import fleet as fleet_mod
from ts_operations import holds as hb
from ts_operations.agent_desk import AgentDesk, seat_bindings
from ts_operations.proposal_validator import ACTION_IDS, HoldBudget

CONFIG = {'robots': {'robot_1': dict(role='MANIPULATOR', tool='t', home='team_1'),
                     'robot_2': dict(role='TRANSPORTER', payload=3, home='team_1'),
                     'robot_3': dict(role='MANIPULATOR', tool='t', home='team_2'),
                     'robot_4': dict(role='TRANSPORTER', payload=3, home='team_2')}}
LAYOUT = {'team_1': dict(manipulator='robot_1', transport='robot_2', dock='IB-01', slots=['A-01/L2/0']),
          'team_2': dict(manipulator='robot_3', transport='robot_4', dock='IB-02', slots=['A-02/L2/0'])}


class Pub:
    def __init__(self, topic):
        self.topic, self.sent = topic, []

    def publish(self, msg):
        self.sent.append(msg)


class FakeNode:
    """AgentDesk가 쓰는 TaskManager의 부분만."""

    def __init__(self, team_ids=('team_1',)):
        self.team_ids = list(team_ids)
        self.fleet = fleet_mod.Fleet(CONFIG, LAYOUT, sorted(CONFIG['robots']), self.team_ids)
        self.site = types.SimpleNamespace(
            team=lambda t: dict(manipulator=self.fleet.seats[t]['manipulator'], transport=self.fleet.seats[t]['transport'],
                                dock=LAYOUT[t]['dock'], slots=LAYOUT[t]['slots']),
            destination_slots=lambda t: LAYOUT[t]['slots'])
        self.lock, self.group = threading.RLock(), None
        self.stopped, self.in_handover, self.halted, self.picking = {}, {}, {}, {}
        self.poses = {r: (0.0, 0.0) for r in CONFIG['robots']}
        self.battery = {r: 80.0 for r in CONFIG['robots']}
        self.battery_low, self.inventory, self.reserved, self.corridors = {}, {}, {}, {}
        self.tasks = {'task-0001': dict(receipt='r1', object='box_001', team='team_1', generation=1, state=1, step='',
                                        source='IB-01', destination='', message='')}
        self.order = ['task-0001']
        self.tray_capacity = 3
        self.pubs, self.records = {}, []
        self.book = hb.HoldBook()
        # 등록 지점·지도(E-32): 이 시험들은 모든 자리가 활성이고 지도 확인을 쓰지 않는 경우다
        self.locations = types.SimpleNamespace(active=lambda _loc: True, to_dict=lambda: {})
        self.map = dict(ok=True, map_id='', map_revision=0, detail='')

    def hold_team(self, team_id, reason_code, detail, source='D_RULE', time_limit=0.0, auto=True,
                  review_on_timeout=False, extra=None, **_kw):
        """TaskManager.hold_team과 같은 규칙: 같은 팀·같은 사유의 보류가 진행 중이면 그것을 돌려준다."""
        with self.lock:
            same = self.book.find_active(reason_code=reason_code, team_id=team_id)
            if same:
                return same[0]
            hold = self.book.create(reason_code, source, 0.0, team_id=team_id,
                                    robots=(self.fleet.seats[team_id]['manipulator'], self.fleet.seats[team_id]['transport']),
                                    tasks=['task-0001'], detail=detail, time_limit=time_limit, auto=auto,
                                    review_on_timeout=review_on_timeout)
            hold.update(extra or {})
        return hold

    def create_publisher(self, _type, topic, _qos):
        self.pubs[topic] = Pub(topic)
        return self.pubs[topic]

    def create_subscription(self, *_args, **_kwargs):
        return None

    def record(self, kind, **fields):
        self.records.append(dict(kind=kind, **fields))

    def get_logger(self):
        quiet = lambda *_a, **_k: None
        return types.SimpleNamespace(info=quiet, warn=quiet, error=quiet)

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=Time))

    def time_invalid(self):
        return ''

    def kinds(self, kind):
        return [r for r in self.records if r['kind'] == kind]


def proposal(agent_id, generation, action='REQUEST_HOLD', reason='BATTERY_LOW', task='task-0001', evidence=(), pid=''):
    m = AgentProposal()
    m.sender_agent_id, m.agent_session_id, m.agent_receive_generation = agent_id, 's1', generation
    m.proposal_id, m.action, m.task_id, m.reason_code = pid or f'p-{agent_id}-{generation}', ACTION_IDS[action], task, reason
    m.evidence_state_ids = list(evidence)
    return m


def last_decision(node):
    return node.pubs['/fleet/agent/decision'].sent[-1]


@pytest.fixture
def node():
    return FakeNode()


@pytest.fixture
def desk(node):
    return AgentDesk(node, 'ADVISORY')


def test_seat_bindings_only_seated_robots(node):
    assert seat_bindings(node.fleet, ['team_1']) == {
        'robot_1': dict(team_id='team_1', seat='manipulator', generation=1),
        'robot_2': dict(team_id='team_1', seat='transport', generation=1)}


def test_registers_every_fleet_robot_but_binds_only_seats(node, desk):
    assert sorted(desk.robot_agents) == ['agent_robot_1', 'agent_robot_2', 'agent_robot_3', 'agent_robot_4']
    assert sorted(desk.bound) == ['agent_robot_1', 'agent_robot_2']
    assert desk.scope('agent_robot_3') is None
    states = {m.sender_agent_id: m.reason_code for m in node.pubs['/fleet/agent/receive_state'].sent}
    assert states['agent_robot_3'] == 'UNBOUND' and states['agent_robot_1'] == ''


def test_snapshot_shows_spares_without_team_and_seat_generation(node, desk):
    desk.publish()
    robots = {r['robot_id']: r for r in desk.snapshot['robots']}
    assert robots['robot_1']['team_id'] == 'team_1' and robots['robot_1']['assignment_generation'] == 1
    assert robots['robot_3']['team_id'] == '' and robots['robot_3']['availability'] == 'AVAILABLE'
    assert robots['robot_3']['assignment_generation'] == 0
    # 로봇별 snapshot은 자리에 앉은 Agent에게만 간다(자리에 없는 Agent는 추론하지 않는다)
    assert len(node.pubs['/robot_1/agent/snapshot'].sent) == 1 and len(node.pubs['/robot_2/agent/snapshot'].sent) == 1
    assert node.pubs['/robot_3/agent/snapshot'].sent == [] and node.pubs['/robot_4/agent/snapshot'].sent == []


def test_substitution_moves_binding_and_raises_generations(node, desk):
    desk.publish()
    before = desk.snapshot_id
    desk.preferences['task-0001'] = dict(robot='robot_1', candidate_set_id='cs', candidate_id='fixed', scene_revision=1)
    node.fleet.substitute('team_1', 'manipulator', 'robot_3', '응답 없음')
    desk.sync_bindings()
    assert desk.scope('agent_robot_3') == dict(agent_id='agent_robot_3', robot_id='robot_3', role='MANIPULATOR',
                                               team_id='team_1', seat='manipulator', generation=2)
    assert desk.scope('agent_robot_1') is None
    assert desk.receivers['agent_robot_1']['generation'] == 2 and desk.receivers['agent_robot_3']['generation'] == 2
    # 자리를 지킨 같은 팀 Agent도 배정 세대가 올라 수신 세대가 오른다(옛 배정을 근거로 한 제안은 낡은 것)
    assert desk.receivers['agent_robot_2']['generation'] == 2 and desk.scope('agent_robot_2')['generation'] == 2
    assert 'task-0001' not in desk.preferences                         # 옛 로봇이 본 장면의 선호는 버린다
    changed = {r['agent']: r for r in node.kinds('agent_binding')}
    assert set(changed) == {'agent_robot_1', 'agent_robot_2', 'agent_robot_3'}
    assert changed['agent_robot_1']['new'] == {} and changed['agent_robot_1']['dropped_preferences'] == ['task-0001']
    desk.publish()
    assert desk.snapshot_id > before                                   # 자리 배정이 바뀌면 계획의 근거도 바뀐다
    robots = {r['robot_id']: r for r in desk.snapshot['robots']}
    assert robots['robot_1']['availability'] == 'FAULT' and robots['robot_1']['team_id'] == ''
    assert robots['robot_3']['team_id'] == 'team_1' and robots['robot_3']['assignment_generation'] == 2
    assert len(node.pubs['/robot_3/agent/snapshot'].sent) == 1
    desk.sync_bindings()
    assert len(node.kinds('agent_binding')) == 3                       # 바뀐 것이 없으면 다시 기록하지 않는다


def test_seated_manipulator_keeps_its_preference_when_transport_is_substituted(node, desk):
    desk.preferences['task-0001'] = dict(robot='robot_1', candidate_set_id='cs', candidate_id='fixed', scene_revision=1)
    node.fleet.substitute('team_1', 'transport', 'robot_4', '응답 없음')
    desk.sync_bindings()
    assert desk.preferences['task-0001']['robot'] == 'robot_1'         # 조작 로봇의 장면은 그대로다
    assert desk.receivers['agent_robot_1']['generation'] == 2          # 세대는 오른다


def test_unbound_agent_is_rejected_without_violation_until_rate_limit(node, desk):
    node.fleet.substitute('team_1', 'manipulator', 'robot_3', '응답 없음')
    desk.sync_bindings()
    for _ in range(desk_mod.RATE_LIMIT):
        desk.on_proposal('agent_robot_1', proposal('agent_robot_1', 2, reason='GRASP_UNLIKELY'))
        d = last_decision(node)
        assert (d.reason_code, d.detail) == ('RECEIVER_NOT_ACTIVE', 'UNBOUND')
    assert desk.receivers['agent_robot_1']['violations'] == 0
    desk.on_proposal('agent_robot_1', proposal('agent_robot_1', 2, reason='GRASP_UNLIKELY'))
    assert last_decision(node).reason_code == 'RATE_LIMITED'
    assert desk.receivers['agent_robot_1']['violations'] == 1


def test_proposal_sent_before_substitution_is_stale(node, desk, monkeypatch):
    monkeypatch.setattr(desk_mod, 'validate_proposal', lambda *_a: (True, '', ''))
    node.fleet.substitute('team_1', 'manipulator', 'robot_3', '응답 없음')
    desk.sync_bindings()
    desk.on_proposal('agent_robot_3', proposal('agent_robot_3', 1, reason='GRASP_UNLIKELY'))   # 결합 전 세대
    assert last_decision(node).reason_code == 'STALE_GENERATION'
    assert desk.receivers['agent_robot_3']['violations'] == 0


def test_hold_budget_follows_the_seat_not_the_robot(node, desk, monkeypatch):
    monkeypatch.setattr(desk_mod, 'validate_proposal', lambda *_a: (True, '', ''))
    desk.on_proposal('agent_robot_2', proposal('agent_robot_2', 1, reason='BATTERY_LOW'))
    assert last_decision(node).detail == 'hold-task-0001-1'
    node.fleet.substitute('team_1', 'transport', 'robot_4', '응답 없음')
    desk.sync_bindings()
    # 같은 자리(team_1/transport)의 새 로봇: 같은 작업에서 예산이 새로 생기지 않는다
    desk.on_proposal('agent_robot_4', proposal('agent_robot_4', 2, reason='LOAD_UNCONFIRMED'))
    d = last_decision(node)
    assert (d.reason_code, d.detail) == ('BUDGET_EXHAUSTED', 'AGENT_LIMIT:1')
    assert node.kinds('agent_proposal')[-1]['seat'] == 'team_1/transport'


def test_quarantine_survives_taking_a_seat(node, desk):
    desk.receivers['agent_robot_3'].update(state=AgentReceiveState.QUARANTINED, reason='PERMISSION_DENIED')
    node.fleet.substitute('team_1', 'manipulator', 'robot_3', '응답 없음')
    desk.sync_bindings()
    assert desk.receivers['agent_robot_3']['state'] == AgentReceiveState.QUARANTINED
    assert any(r['agent'] == 'agent_robot_3' and r['quarantined'] for r in node.kinds('agent_binding'))
    pref, why = desk.preference_for('robot_3', 'task-0001', 0.0)
    assert pref is None and why == 'AGENT_NOT_ACTIVE'


def test_reinstated_robot_stays_unbound(node, desk):
    node.fleet.substitute('team_1', 'manipulator', 'robot_3', '응답 없음')
    desk.sync_bindings()
    n = len(node.kinds('agent_binding'))
    node.fleet.reinstate('robot_1')                                   # 사후 조치: 예비로 돌아온다(자리로는 아니다)
    desk.sync_bindings()
    assert desk.scope('agent_robot_1') is None and len(node.kinds('agent_binding')) == n
    desk.publish()
    robots = {r['robot_id']: r for r in desk.snapshot['robots']}
    assert robots['robot_1']['availability'] == 'AVAILABLE' and robots['robot_1']['team_id'] == ''


def test_two_teams_bind_four_agents():
    node = FakeNode(team_ids=('team_1', 'team_2'))
    node.tasks, node.order = {}, []
    desk = AgentDesk(node, 'ADVISORY')
    assert sorted(desk.bound) == ['agent_robot_1', 'agent_robot_2', 'agent_robot_3', 'agent_robot_4']
    assert desk.scope('agent_robot_4')['team_id'] == 'team_2'


def test_hold_budget_seat_key():
    budget = HoldBudget(per_agent=1, per_task=2)
    assert budget.take('agent_robot_1', 'task-0001', 'GRASP_UNLIKELY', seat='team_1/manipulator') == (True, 'hold-task-0001-1', False)
    assert budget.take('agent_robot_3', 'task-0001', 'GRASP_UNLIKELY', seat='team_1/manipulator') == (True, 'hold-task-0001-1', True)
    assert budget.take('agent_robot_3', 'task-0001', 'BATTERY_LOW', seat='team_1/manipulator') == (False, 'AGENT_LIMIT:1', False)
    assert budget.take('agent_robot_2', 'task-0001', 'BATTERY_LOW', seat='team_1/transport') == (True, 'hold-task-0001-2', False)


def test_team_area_ignores_other_teams_and_corridor_traffic():
    """두 팀 운영: 다른 팀 입고 도크의 새 작업·통로 점유는 snapshot_id를 올려도 team_1 영역을 바꾸지 않는다.
    자기 팀 작업의 상태가 바뀌거나 통로가 폐쇄되면 바뀐다. 기록이 없는 번호는 같지 않은 것으로 본다."""
    node = FakeNode(('team_1', 'team_2'))
    node.corridors = {'C-01': dict(state='FREE', owner='', grant='', revision=1, weight=0.0)}
    desk = AgentDesk(node, 'ADVISORY')
    first = desk.refresh()['snapshot_id']
    node.tasks['task-0002'] = dict(receipt='r2', object='box_002', team='', generation=0, state=1, step='',
                                   source='IB-02', destination='', message='')
    node.order.append('task-0002')
    node.corridors['C-01'].update(state='OCCUPIED', owner='robot_3', grant='g1', revision=2)
    second = desk.refresh()['snapshot_id']
    assert second > first
    assert desk.area_unchanged(first, 'team_1') and not desk.area_unchanged(first, 'team_2')
    node.tasks['task-0001']['state'] = 2
    third = desk.refresh()['snapshot_id']
    assert not desk.area_unchanged(first, 'team_1') and desk.area_unchanged(second, 'team_2')
    node.corridors['C-01']['weight'] = 100.0
    desk.refresh()
    assert not desk.area_unchanged(third, 'team_2')
    assert not desk.area_unchanged(999, 'team_1') and not desk.area_unchanged(first, '')


@pytest.fixture
def assisted(node, monkeypatch):
    monkeypatch.setattr(desk_mod, 'validate_proposal', lambda *_a: (True, '', ''))
    return AgentDesk(node, 'ASSISTED')


def test_advisory_hold_request_places_no_hold(node, desk, monkeypatch):
    monkeypatch.setattr(desk_mod, 'validate_proposal', lambda *_a: (True, '', ''))
    desk.on_proposal('agent_robot_2', proposal('agent_robot_2', 1))
    assert last_decision(node).reason_code == 'MODE_RECORD_ONLY'
    assert not node.book.holds


def test_assisted_hold_request_places_a_team_hold(node, assisted):
    assisted.on_proposal('agent_robot_2', proposal('agent_robot_2', 1))
    d = last_decision(node)
    hold = node.book.holds[d.detail]
    assert (d.decision, d.reason_code) == (desk_mod.AgentDecision.ACCEPTED, 'OK')
    assert (hold['source'], hold['reason_code'], hold['agent_seat'], hold['agent_robot']) == \
        ('AGENT', 'BATTERY_LOW', 'team_1/transport', 'robot_2')
    assert hold['robot_ids'] == ['robot_1', 'robot_2'] and not hold['auto'] and hold['review_on_timeout']
    assert hold['time_limit'] == assisted.hold_limit
    # 그 자리의 로봇별 snapshot에만 보인다
    full = assisted.refresh()
    assert [h['hold_id'] for h in assisted.robot_snapshot(full, assisted.scope('agent_robot_2'))['holds']] == [hold['hold_id']]
    assert assisted.robot_snapshot(full, assisted.scope('agent_robot_1'))['holds'] == []


def test_assisted_repeat_merges_and_ended_hold_spends_the_budget(node, assisted):
    assisted.on_proposal('agent_robot_2', proposal('agent_robot_2', 1, pid='p1'))
    hold_id = last_decision(node).detail
    assisted.on_proposal('agent_robot_2', proposal('agent_robot_2', 1, pid='p2'))
    assert last_decision(node).detail == f'SAME_AS:{hold_id}' and len(node.book.holds) == 1
    node.book.holds[hold_id]['state'] = hb.RELEASED
    assisted.on_proposal('agent_robot_2', proposal('agent_robot_2', 1, pid='p3'))
    d = last_decision(node)
    assert (d.reason_code, d.detail) == ('BUDGET_EXHAUSTED', f'HOLD_ENDED:{hold_id}')
    assert assisted.receivers['agent_robot_2']['violations'] == 0


def test_assisted_review_only_for_own_seat(node, assisted):
    assisted.on_proposal('agent_robot_2', proposal('agent_robot_2', 1, pid='p1'))
    hold_id = last_decision(node).detail
    # 남의 자리(조작 로봇)가 운송 로봇 자리의 보류를 재검토해 달라고 한다: 받지 않지만 위반으로 세지 않는다
    assisted.on_proposal('agent_robot_1', proposal('agent_robot_1', 1, 'REQUEST_RESUME_REVIEW', 'CONDITION_CLEARED', '',
                                                   evidence=[f'hold:{hold_id}'], pid='p2'))
    d = last_decision(node)
    assert (d.reason_code, d.detail) == ('PRECONDITION_FAILED', f'NOT_OWN_HOLD:{hold_id}')
    assert not node.book.holds[hold_id]['review_requested'] and assisted.receivers['agent_robot_1']['violations'] == 0
    assisted.on_proposal('agent_robot_2', proposal('agent_robot_2', 1, 'REQUEST_RESUME_REVIEW', 'CONDITION_CLEARED', '',
                                                   evidence=[f'hold:{hold_id}'], pid='p3'))
    d = last_decision(node)
    assert (d.decision, d.detail) == (desk_mod.AgentDecision.ACCEPTED, hold_id)
    assert node.book.holds[hold_id]['review_requested'] and node.book.holds[hold_id]['state'] in hb.ACTIVE   # 바로 풀지 않는다
    assert node.kinds('resume_review')[-1]['accepted']
