"""사후 조치 판정(설계 9.5·9.6·9.10절, TC-18)과 보류 장부의 부분 해제, 고장 로봇의 예비 복귀."""
import os

import pytest
import yaml

from ts_operations import fleet as fl
from ts_operations import holds as hb
from ts_operations import post_action as pa
from ts_operations.site import Site

WS = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
LAYOUT = os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')
CONFIG = yaml.safe_load(open(os.path.join(WS, 'config', 'fleet.yaml')))


def ok_robot(**over):
    f = dict(robot='robot_2', role='transport', stopped=True, executor=True, pose=(-5.5, -3.3), in_corridor='',
             cargo=[], in_hand=None)
    f.update(over)
    return f


def test_robot_clear():
    assert pa.robot_blockers(ok_robot()) == []
    assert pa.robot_blockers(ok_robot(robot='robot_1', role='manipulator', cargo=None, in_hand=False)) == []


@pytest.mark.parametrize('over, word', [
    (dict(stopped=None), '실제 정지'), (dict(stopped=False), '움직이고'), (dict(executor=False), '실행기'),
    (dict(pose=None), '위치를 모른다'), (dict(in_corridor='C-02'), 'C-02 안'),
    (dict(cargo=None), '적재 판정'), (dict(cargo=['box_002']), '적재함에 물품'),
])
def test_robot_blockers(over, word):
    out = pa.robot_blockers(ok_robot(**over))
    assert len(out) == 1 and word in out[0]


def test_manipulator_hand():
    m = dict(robot='robot_1', role='manipulator', cargo=None)
    assert '보유 판정' in pa.robot_blockers(ok_robot(**m, in_hand=None))[0]
    assert '집게에 물체' in pa.robot_blockers(ok_robot(**m, in_hand=True))[0]


def test_fault_needs_health():
    assert pa.fault_blockers(ok_robot(healthy=True)) == []
    assert any('건전성' in w for w in pa.fault_blockers(ok_robot(healthy=False)))


def test_object_station_corridor_safe_stop():
    assert pa.object_blockers('box_001', '') == []
    assert pa.object_blockers('box_001', 'team_1')
    assert pa.station_blockers('IB-01', False) == []
    assert '센서 값이 없다' in pa.station_blockers('IB-01', None)[0]
    assert '남아 있다' in pa.station_blockers('IB-01', True)[0]
    assert pa.corridor_blockers('C-01', {'robot_1': 'outside', 'robot_2': 'outside'}) == []
    out = pa.corridor_blockers('C-01', {'robot_1': 'inside', 'robot_2': None})
    assert len(out) == 2 and any('위치를 몰라' in w for w in out)
    assert pa.safe_stop_blockers({'robot_1': True, 'robot_2': True}) == []
    assert len(pa.safe_stop_blockers({'robot_1': None, 'robot_2': False})) == 2


def failed_book():
    book = hb.HoldBook()
    hold = book.create('LOAD_LOST', 'D_RULE', 0.0, team_id='team_1', robots=['robot_1', 'robot_2'], tasks=['task-0001'],
                       objects=['box_001', 'box_002'], station='IB-01', detail='운송 중 적재 이탈',
                       terminal_cause='RECOVERY_UNSUPPORTED')
    hold['state'] = hb.FAILED
    book.failure_event(hold, 'RECOVERY_UNSUPPORTED', 0.0)
    return book, hold


def test_partial_release_keeps_failure():
    book, hold = failed_book()
    assert book.isolated() == ({'robot_1', 'robot_2'}, {'IB-01'}, {'box_001', 'box_002'})
    left = book.release(hold, 1.0, 'post-1', '적재함 비움 확인', robots=['robot_1', 'robot_2'], objects=['box_002'])
    assert left == dict(robots=[], objects=['box_001'], station='IB-01')
    assert book.isolated() == (set(), {'IB-01'}, {'box_001'})
    assert hold['state'] == hb.FAILED                          # 실패는 지우지 않는다
    event = book.failures[0]
    assert 'post-1' in event['post_action'] and 'robot_2' in event['post_action']
    assert book.by_failure(event['failure_event_id']) is hold
    left = book.release(hold, 2.0, 'post-2', '작업대 비움', objects=['box_001'], station=True)
    assert left == dict(robots=[], objects=[], station='') and book.isolated() == (set(), set(), set())
    assert len(hold['released']['log']) == 2


def test_released_scope_survives_restore():
    book, hold = failed_book()
    book.release(hold, 1.0, 'post-1', '확인', robots=['robot_2'])
    again = hb.HoldBook.from_dict(book.to_dict(), now=5.0)
    assert again.isolated()[0] == {'robot_1'}


def test_follow_up_after_release():
    book, hold = failed_book()
    assert hb.follow_up_block(book, ['robot_1', 'robot_2'], 'IB-01', 'box_003')
    book.release(hold, 1.0, 'p', '확인', robots=['robot_1', 'robot_2'], station=True)
    assert hb.follow_up_block(book, ['robot_1', 'robot_2'], 'IB-01', 'box_003') == ''
    assert '물품 box_001' in hb.follow_up_block(book, ['robot_1', 'robot_2'], 'IB-01', 'box_001')


def test_fleet_reinstate():
    site = Site(LAYOUT)
    f = fl.Fleet(CONFIG, site.layout['teams'], ['robot_1', 'robot_2', 'robot_3', 'robot_4'], ['team_1'])
    with pytest.raises(fl.FleetError):
        f.reinstate('robot_4')                                 # 예비는 고장이 아니다
    f.substitute('team_1', 'transport', 'robot_4', '고장')
    f.reinstate('robot_2')
    assert f.robots['robot_2']['state'] == fl.AVAILABLE and f.team_of('robot_2') is None
    assert f.seats['team_1']['transport'] == 'robot_4'         # 자리로 바로 돌아가지 않는다
    assert f.spares('team_1', 'transport') == ['robot_2']      # 다음 재배정의 예비가 된다
