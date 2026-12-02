"""받는 쪽의 시간 유효성 판정(time_gate.Freshness) 단위 시험."""
from ts_operations.time_gate import Freshness

VALID, PAUSED = 1, 2


def test_nothing_received_is_invalid():
    f = Freshness()
    assert not f.ok(10.0) and '받지 못했다' in f.why(10.0)


def test_valid_while_fresh_then_expires():
    f = Freshness(max_age=3.0)
    f.update(VALID, 'RTF 1.00', 10.0)
    assert f.ok(12.9) and f.why(12.9) == ''
    assert not f.ok(13.5) and '끊겼다' in f.why(13.5)    # 감시가 끊기면 정상으로 추정하지 않는다


def test_invalid_state_reason():
    f = Freshness()
    f.update(PAUSED, '/clock이 4.0초 진행하지 않았다', 10.0)
    assert not f.ok(10.5) and 'PAUSED' in f.why(10.5)


def test_valid_since_restarts_after_invalid_or_gap():
    f = Freshness(max_age=3.0)
    f.update(VALID, '', 10.0)
    f.update(VALID, '', 11.0)
    assert f.valid_since == 10.0
    f.update(PAUSED, '', 12.0)
    assert f.valid_since is None
    f.update(VALID, '', 20.0)
    assert f.valid_since == 20.0
    f.update(VALID, '', 30.0)                            # 끊겼다가(10초) 다시 왔다: 새로 센다
    assert f.valid_since == 30.0
