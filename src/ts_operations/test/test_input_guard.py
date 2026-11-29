"""작업 관리 입력의 상식 검사(input_guard.py)."""
import os

import pytest

from ts_operations import input_guard as g

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
SOURCES = os.path.join(WS, 'config', 'input_sources.yaml')


def test_workspace_sources_load():
    s = g.load_sources(SOURCES)
    assert set(s) == set(g.KEYS)
    assert '/{robot}/task_executor' in s['load_state']


def test_extra_sources_and_bad_format(tmp_path):
    s = g.load_sources(SOURCES, ['receipts=/agent_check'])
    assert '/agent_check' in s['receipts']
    with pytest.raises(ValueError):
        g.load_sources(SOURCES, ['receipts:/agent_check'])
    with pytest.raises(ValueError):
        g.load_sources(SOURCES, ['unknown=/x'])
    bad = tmp_path / 'bad.yaml'
    bad.write_text('receipts: inbound_scanner\n')
    with pytest.raises(ValueError):
        g.load_sources(str(bad))


def test_full_name():
    assert g.full_name('/', 'inbound_scanner') == '/inbound_scanner'
    assert g.full_name('/robot_2', 'task_executor') == '/robot_2/task_executor'
    assert g.full_name('', 'x') == '/x'


def test_unexpected_publishers():
    s = g.load_sources(SOURCES)
    assert g.unexpected_publishers(s, 'load_state', 'robot_2', [('/robot_2', 'task_executor')]) == []
    assert g.unexpected_publishers(s, 'load_state', 'robot_2', []) == []           # 아직 안 보이는 것은 문제가 아니다
    assert g.unexpected_publishers(s, 'load_state', 'robot_2', [('/robot_2', 'task_executor'), ('/', '_ros2cli_123')]) == ['/_ros2cli_123']
    # 다른 로봇의 실행기는 이 로봇의 적재를 내면 안 된다
    assert g.unexpected_publishers(s, 'load_state', 'robot_2', [('/robot_4', 'task_executor')]) == ['/robot_4/task_executor']
    # 같은 이름이 둘: 이름을 사칭한 것일 수 있다
    dup = g.unexpected_publishers(s, 'amcl_pose', 'robot_1', [('/robot_1', 'amcl'), ('/robot_1', 'amcl')])
    assert dup == ['/robot_1/amcl(같은 이름 2개)']


def test_receipt_problem():
    assert g.receipt_problem('r1', 'box_1', set()) == ''
    assert '비어' in g.receipt_problem(' ', 'box_1', set())
    assert '비어' in g.receipt_problem('r1', '', set())
    assert 'box_1' in g.receipt_problem('r2', 'box_1', {'box_1'})


def test_pose_jump():
    assert g.pose_jump(None, (5.0, 5.0, 0.0)) == ''
    assert g.pose_jump((0.0, 0.0, 0.0), (1.4, 0.0, 0.5)) == ''               # 1.5 m/s * 0.5 s + 1.0 m = 1.75 m 이내
    assert g.pose_jump((0.0, 0.0, 0.0), (3.0, 0.0, 0.5)) != ''               # 순간 이동
    assert g.pose_jump((0.0, 0.0, 0.0), (3.0, 0.0, 10.0)) == ''              # 오래 걸렸으면 갈 수 있는 거리
    assert g.pose_jump((0.0, 0.0, 0.0), (float('nan'), 0.0, 1.0)) != ''


def test_load_mismatch():
    S, E = 1, 2
    assert g.load_mismatch('robot_2', 'robot_2', ['', '', ''], [E, E, E], {}) == ''
    assert g.load_mismatch('robot_2', 'robot_2', ['box_1', '', ''], [S, E, E], {0: 'box_1'}) == ''
    # 싣지 않은 물품을 실었다고 낸다
    assert '작업 관리가 실은 것' in g.load_mismatch('robot_2', 'robot_2', ['box_9', '', ''], [S, E, E], {})
    # 실은 물품이 빠졌다고 낸다(사라졌다면 실행기는 LOST로 두고 ID를 지우지 않는다)
    assert g.load_mismatch('robot_2', 'robot_2', ['', '', ''], [E, E, E], {0: 'box_1'}) != ''
    assert 'robot_2' in g.load_mismatch('robot_4', 'robot_2', ['', '', ''], [E, E, E], {})
    assert '자리 수' in g.load_mismatch('robot_2', 'robot_2', ['', ''], [E, E, E], {})


def test_unknown_name_is_not_counted_as_unexpected():
    s = g.load_sources(SOURCES)
    eps = [('/robot_1', 'amcl'), ('_NODE_NAMESPACE_UNKNOWN_', g.UNKNOWN_NAME)]
    assert g.unexpected_publishers(s, 'amcl_pose', 'robot_1', eps) == []
    assert g.unknown_publishers(eps) == 1
    assert g.unknown_publishers([('/robot_1', 'amcl')]) == 0
