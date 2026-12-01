"""통로 고르기(corridor_policy) 시험."""
import pytest

from ts_operations import corridor_policy as cp

Y = {'C-01': 0.0, 'C-02': 4.45, 'C-03': -4.45}
ALL = ['C-01', 'C-02', 'C-03']


def test_without_weights_nearest_corridors():
    # 입고 쪽 두 로봇(y -1.7, -3.3): 남쪽 로봇이 남쪽 통로
    assert cp.choose([('robot_1', -1.7), ('robot_2', -3.3)], ALL, Y, {}) == [('C-03', 'robot_2'), ('C-01', 'robot_1')]


def test_weight_pushes_robot_to_other_corridor():
    # C-03에 가중치 50(10 m): 두 로봇은 C-01·C-02를 쓴다
    got = dict((r, c) for c, r in cp.choose([('robot_1', -1.7), ('robot_2', -3.3)], ALL, Y, {'C-03': 50}))
    assert set(got.values()) == {'C-01', 'C-02'}


def test_small_weight_does_not_override_distance():
    # 가중치 5(1 m)는 C-01까지의 차이(2.15 m)를 뒤집지 못한다
    assert cp.choose([('robot_2', -3.3)], ALL, Y, {'C-03': 5}) == [('C-03', 'robot_2')]


def test_closed_corridor_never_chosen():
    got = cp.choose([('robot_2', -4.4)], ALL, Y, {'C-03': cp.WEIGHT_MAX})
    assert got == [('C-01', 'robot_2')]


def test_all_closed_gives_nothing():
    assert cp.choose([('robot_1', 0.0)], ALL, Y, {c: 100 for c in ALL}) == []


def test_fewer_usable_than_requests():
    got = cp.choose([('robot_1', -1.7), ('robot_2', -3.3)], ['C-01', 'C-03'], Y, {'C-03': 100})
    assert got == [('C-01', 'robot_1')]


def test_clamp_weight():
    assert cp.clamp_weight(-3) == 0.0
    assert cp.clamp_weight(250) == cp.WEIGHT_MAX
    assert cp.clamp_weight('12.5') == 12.5
    with pytest.raises(ValueError):
        cp.clamp_weight(float('nan'))
    assert cp.is_closed(100) and not cp.is_closed(99.9)
