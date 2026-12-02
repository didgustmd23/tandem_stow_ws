"""Fleet 모델과 역할별 예비 재배정의 판정(설계 9.10절, E-33)."""
import os

import pytest
import yaml

from ts_operations import fleet as fl
from ts_operations.site import Site

WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
LAYOUT = os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')
CONFIG = yaml.safe_load(open(os.path.join(WS, 'config', 'fleet.yaml')))


def make(active=('robot_1', 'robot_2', 'robot_3', 'robot_4')):
    site = Site(LAYOUT)
    return site, fl.Fleet(CONFIG, site.layout['teams'], list(active), ['team_1'])


def clear_facts(**over):
    f = dict(stopped=True, locked=True, carrying=0, in_handover=False, arm_busy=False, in_corridor='',
             corridor_owner=[], pose=(-6.0, -3.3), parks=[(-8.68, -2.38), (8.45, -0.72)])
    f.update(over)
    return f


def test_initial_seats_and_spares():
    _, f = make()
    assert f.seats['team_1'] == {'manipulator': 'robot_1', 'transport': 'robot_2'}
    assert f.robots['robot_3']['state'] == fl.AVAILABLE and f.robots['robot_4']['state'] == fl.AVAILABLE
    # 같은 역할만 대신한다(역할은 ID가 아니라 설정에서)
    assert f.spares('team_1', 'transport') == ['robot_4']
    assert f.spares('team_1', 'manipulator') == ['robot_3']


def test_two_robot_fleet_has_no_spare():
    _, f = make(('robot_1', 'robot_2'))
    assert f.spares('team_1', 'transport') == []


def test_unknown_robot_or_wrong_role_rejected():
    site = Site(LAYOUT)
    with pytest.raises(fl.FleetError):
        fl.Fleet(CONFIG, site.layout['teams'], ['robot_1', 'robot_2', 'robot_9'], ['team_1'])
    bad = {'robots': dict(CONFIG['robots'], robot_2={'role': 'MANIPULATOR', 'tool': 'x', 'home': 'team_1'})}
    with pytest.raises(fl.FleetError):
        fl.Fleet(bad, site.layout['teams'], ['robot_1', 'robot_2'], ['team_1'])


def test_capability_must_match():
    cfg = {'robots': dict(CONFIG['robots'], robot_4={'role': 'TRANSPORTER', 'payload': 2, 'home': 'team_2'},
                          robot_3={'role': 'MANIPULATOR', 'tool': 'other_gripper', 'home': 'team_2'})}
    site = Site(LAYOUT)
    f = fl.Fleet(cfg, site.layout['teams'], ['robot_1', 'robot_2', 'robot_3', 'robot_4'], ['team_1'])
    assert f.spares('team_1', 'transport') == []         # 적재함이 작다
    assert f.spares('team_1', 'manipulator') == []       # 공구가 다르다


def test_substitute_raises_generation_and_faults_old():
    _, f = make()
    assert f.generation['team_1'] == 1
    gen = f.substitute('team_1', 'transport', 'robot_4', '실행기 응답 없음')
    assert gen == 2 and f.seats['team_1']['transport'] == 'robot_4'
    assert f.robots['robot_2']['state'] == fl.FAULT and f.team_of('robot_2') is None
    assert f.robots['robot_4']['generation'] == 2 and f.team_of('robot_4') == 'team_1'
    # 고장 로봇은 저절로 예비가 되지 않는다: 다시 바꿀 예비가 없다
    assert f.spares('team_1', 'transport') == []
    with pytest.raises(fl.FleetError):
        f.substitute('team_1', 'transport', 'robot_2', '되돌리기')


def test_round_trip_keeps_fault():
    _, f = make()
    f.substitute('team_1', 'transport', 'robot_4', '고장')
    _, g = make()
    g.restore(f.to_dict())
    assert g.seats['team_1']['transport'] == 'robot_4' and g.robots['robot_2']['state'] == fl.FAULT
    assert g.generation['team_1'] == 2


def test_site_seat_moves_parks_with_seat_and_keeps_own_home():
    site, f = make()
    f.substitute('team_1', 'transport', 'robot_4', '고장')
    homes = {r: site.home_of(r, f.robots[r]['home_team']) for r in f.seats['team_1'].values()}
    site.seat('team_1', f.seats['team_1'], f.seat_key['team_1'], homes)
    team = site.team('team_1')
    assert team['transport'] == 'robot_4'
    # 정차 자세는 자리(앞 로봇 robot_2의 자리)를 따라간다
    assert site.source_dock('team_1', 'robot_4')[0] == tuple(site.layout['teams']['team_1']['source_park']['robot_2'])
    assert site.dest_dock('team_1', 'robot_4', 'rack_A-03')[0] == tuple(
        site.layout['teams']['team_1']['dest']['rack_A-03']['park']['robot_2'])
    # 대기 자세는 로봇 자기 것(team_2의 robot_4 자리)
    assert site.home('team_1', 'robot_4') == tuple(site.layout['teams']['team_2']['home']['robot_4'])
    assert 'robot_2' not in team['source_park']


def test_substitution_blockers():
    assert fl.substitution_blockers(clear_facts()) == []
    assert any('실제 정지' in w for w in fl.substitution_blockers(clear_facts(stopped=None)))
    assert any('물품' in w for w in fl.substitution_blockers(clear_facts(carrying=2)))
    assert any('인계' in w for w in fl.substitution_blockers(clear_facts(in_handover=True)))
    assert any('조작' in w for w in fl.substitution_blockers(clear_facts(arm_busy=True)))
    assert any('통로 C-01 안' in w for w in fl.substitution_blockers(clear_facts(in_corridor='C-01')))
    assert any('쥐고' in w for w in fl.substitution_blockers(clear_facts(corridor_owner=['C-03'])))
    assert any('위치를 모른다' in w for w in fl.substitution_blockers(clear_facts(pose=None)))
    assert any('정차 자세' in w for w in fl.substitution_blockers(clear_facts(pose=(-8.5, -2.4))))
    assert any('잠금' in w for w in fl.substitution_blockers(clear_facts(locked=False)))


def test_spare_blockers():
    ok = dict(localized=True, stopped=True, executor=True, navigation=True, battery_low=False, halted=None)
    assert fl.spare_blockers(ok) == []
    assert fl.spare_blockers(dict(ok, executor=False)) == ['실행기가 응답하지 않는다']
    assert fl.spare_blockers(dict(ok, battery_low=True)) == ['저전력']
    assert len(fl.spare_blockers(dict(ok, localized=False, stopped=None))) == 2


def test_spare_blockers_manipulator():
    """조작 자리의 예비는 조작 서버 응답·팔 접힘·빈 집게도 맞아야 쓴다."""
    ok = dict(localized=True, stopped=True, executor=True, navigation=True, battery_low=False, halted=None,
              manipulator=True, manipulation=True, arm_stowed=True, in_hand=False)
    assert fl.spare_blockers(ok) == []
    assert fl.spare_blockers(dict(ok, manipulation=False)) == ['조작 서버가 응답하지 않는다']
    assert fl.spare_blockers(dict(ok, arm_stowed=False)) == ['팔이 접혀 있지 않다']
    assert fl.spare_blockers(dict(ok, in_hand=True)) == ['집게에 물체가 있다']
    assert fl.spare_blockers(dict(ok, in_hand=None)) == ['집게가 비었는지 확인하지 못했다']
    # 운송 자리는 조작 능력을 보지 않는다
    assert fl.spare_blockers(dict(ok, manipulator=False, manipulation=False, in_hand=None)) == []


def test_substitution_blocked_on_dock_approach_lane():
    # 정차 자세(-8.53, -1.6)에서 1.4 m 떨어진 진입로 가운데(접근 시작점 -7.33 근처)에 선 고장 로봇도 막는다
    lane = [(-8.53, -1.6, -7.33, -1.6)]
    assert fl.park_distance((-7.11, -1.53), lane[0]) < fl.PARK_CLEARANCE
    assert any('진입로' in w for w in fl.substitution_blockers(clear_facts(pose=(-7.11, -1.53), parks=lane)))
    # 집(-5.5, -1.6)에 멈춘 고장 로봇은 진입로를 막지 않는다
    assert fl.substitution_blockers(clear_facts(pose=(-5.5, -1.6), parks=lane)) == []
