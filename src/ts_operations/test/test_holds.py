"""보류 수명주기와 실패 종료(holds.py)."""
from ts_operations import holds as hb

R = ('robot_1', 'robot_2')
STOPPED = {r: True for r in R}
MOVING = {'robot_1': True, 'robot_2': False}
IDLE = {r: False for r in R}


def make(book, **kw):
    kw.setdefault('team_id', 'team_1')
    kw.setdefault('robots', R)
    return book.create(kw.pop('reason', 'LOAD_UNKNOWN'), kw.pop('source', 'D_RULE'), kw.pop('now', 0.0), **kw)


def test_pending_waits_for_arm_and_stop():
    book = hb.HoldBook()
    h = make(book)
    assert book.blocking('robot_1') == [h]
    assert book.step(h, 1.0, STOPPED, {'robot_1': True}) is None      # 팔 동작 중: 끊지 않고 기다린다
    assert book.step(h, 2.0, MOVING, IDLE) is None                    # 아직 움직인다
    state, _, _ = book.step(h, 3.0, STOPPED, IDLE)
    assert state == hb.HELD and h['stop_state'] == hb.STOP_CONFIRMED


def test_boundary_timeout_goes_to_recheck_not_failed():
    book = hb.HoldBook()
    h = make(book, terminal_cause='RECOVERY_UNSUPPORTED')
    state, _, _ = book.step(h, hb.BOUNDARY_TIMEOUT + 1, MOVING, IDLE)
    assert state == hb.RECHECK and h['stop_state'] == hb.STOP_NOT_CONFIRMED   # 바로 FAILED로 가지 않는다
    state, _, cause = book.step(h, hb.BOUNDARY_TIMEOUT + 2, MOVING, IDLE)
    assert state == hb.FAILED and cause == 'RECOVERY_UNSUPPORTED'
    assert h['stop_state'] == hb.STOP_NOT_CONFIRMED                           # 정지했다고 보고하지 않는다


def test_terminal_cause_fails_after_boundary_and_isolates():
    book = hb.HoldBook()
    h = make(book, reason='LOAD_LOST', terminal_cause='RECOVERY_UNSUPPORTED', objects=['box_1'])
    book.step(h, 1.0, STOPPED, IDLE)
    assert book.step(h, 2.0, STOPPED, IDLE)[0] == hb.RECHECK
    state, _, cause = book.step(h, 3.0, STOPPED, IDLE)
    assert state == hb.FAILED and cause == 'RECOVERY_UNSUPPORTED'
    robots, stations, objects = book.isolated()
    assert robots == set(R) and objects == {'box_1'} and not stations
    assert not book.blocking('robot_1')                                       # 진행 중 보류는 아니지만 격리돼 있다
    event = book.failure_event(h, cause, 10.0, task_ids=['task-0001'])
    assert event['classification'] == 'POST_REVIEW_REQUIRED' and h['failure_event_id'] == event['failure_event_id']


def test_auto_recheck_releases_when_resolved():
    book = hb.HoldBook()
    h = make(book, recheck_limit=3)
    book.step(h, 1.0, STOPPED, IDLE)
    assert book.step(h, 2.0, STOPPED, IDLE) is None                           # 간격 전
    assert book.step(h, 1.0 + hb.RECHECK_INTERVAL, STOPPED, IDLE)[0] == hb.RECHECK
    state, _, _ = book.step(h, 7.0, STOPPED, IDLE, resolved=(False, '아직 UNKNOWN'))
    assert state == hb.HELD and h['recheck_count'] == 1
    book.step(h, 7.0 + hb.RECHECK_INTERVAL, STOPPED, IDLE)
    state, _, _ = book.step(h, 13.0, STOPPED, IDLE, resolved=(True, 'STOWED'), release_ok=(True, ''))
    assert state == hb.RELEASED and not book.blocking('robot_1') and not book.isolated()[0]


def test_resolved_but_release_conditions_fail_spends_budget():
    book = hb.HoldBook()
    h = make(book, recheck_limit=2)
    book.step(h, 1.0, STOPPED, IDLE)
    book.step(h, 1.0 + hb.RECHECK_INTERVAL, STOPPED, IDLE)
    state, note, _ = book.step(h, 7.0, STOPPED, IDLE, resolved=(True, ''), release_ok=(False, 'robot_2 정지 미확인'))
    assert state == hb.HELD and '재개 조건' in note
    book.step(h, 7.0 + hb.RECHECK_INTERVAL, STOPPED, IDLE)
    state, _, cause = book.step(h, 13.0, STOPPED, IDLE, resolved=(False, ''))
    assert state == hb.FAILED and cause == 'RECHECK_BUDGET_EXHAUSTED'


def test_operator_hold_needs_review_request():
    book = hb.HoldBook()
    h = make(book, reason='OPERATOR_HOLD', source='OPERATOR', auto=False, time_limit=100.0)
    book.step(h, 1.0, STOPPED, IDLE)
    assert book.step(h, 50.0, STOPPED, IDLE) is None                          # 요청 없이는 재판정하지 않는다
    ok, _ = book.request_review(h['hold_id'])
    assert ok
    assert book.step(h, 51.0, STOPPED, IDLE)[0] == hb.RECHECK
    state, _, _ = book.step(h, 52.0, STOPPED, IDLE, resolved=(True, ''), release_ok=(True, ''))
    assert state == hb.RELEASED
    assert not book.request_review(h['hold_id'])[0]                           # 끝난 보류는 받지 않는다
    assert not book.request_review('hold-9999')[0]


def test_operator_hold_time_limit():
    book = hb.HoldBook()
    h = make(book, reason='OPERATOR_HOLD', auto=False, time_limit=100.0)
    book.step(h, 1.0, STOPPED, IDLE)
    assert book.step(h, 101.0, STOPPED, IDLE)[0] == hb.RECHECK
    state, _, cause = book.step(h, 102.0, STOPPED, IDLE, resolved=(True, ''))
    assert state == hb.FAILED and cause == 'RECHECK_BUDGET_EXHAUSTED'          # 요청이 없어 해소로 보지 않는다


def test_station_hold_without_robots():
    book = hb.HoldBook()
    h = make(book, reason='STATION_BLOCKED', robots=(), station='IB-01', terminal_cause='RECOVERY_UNSUPPORTED')
    assert book.step(h, 0.5, {}, {})[0] == hb.HELD
    book.step(h, 1.0, {}, {})
    assert book.step(h, 1.5, {}, {})[0] == hb.FAILED
    assert book.isolated() == (set(), {'IB-01'}, set())


def test_follow_up_block():
    book = hb.HoldBook()
    assert hb.follow_up_block(book, R, 'IB-01', 'box_1') == ''
    assert 'SAFE_STOP' in hb.follow_up_block(book, R, 'IB-01', 'box_1', safe_stop='수동')
    h = make(book)
    assert '진행 중인 보류' in hb.follow_up_block(book, R, 'IB-01', 'box_1')
    assert hb.follow_up_block(book, (), 'IB-01', 'box_1') == ''                # 로봇을 따지지 않는 확인
    s = make(book, reason='STATION_BLOCKED', robots=(), station='IB-01', objects=['box_9'], terminal_cause='X')
    for t in (0.5, 1.0, 1.5):
        book.step(s, t, {}, {})
    assert '입고 지점' in hb.follow_up_block(book, (), 'IB-01', 'box_1')
    assert '물품' in hb.follow_up_block(book, (), 'IB-02', 'box_9')
    assert hb.follow_up_block(book, (), 'IB-02', 'box_2') == ''
    assert h in book.active()


def test_agent_hold_rejudges_once_at_time_limit_and_releases_when_resolved():
    """Agent 보류(설계 E-24-A): 건 Agent가 재검토를 요청하지 않아도 기한에 한 번 다시 판정한다. 사유가 풀렸으면 푼다."""
    book = hb.HoldBook()
    h = make(book, reason='BATTERY_LOW', source='AGENT', auto=False, time_limit=100.0, review_on_timeout=True)
    book.step(h, 1.0, STOPPED, IDLE)
    assert book.step(h, 50.0, STOPPED, IDLE) is None                          # 기한 전에는 요청을 기다린다
    assert book.step(h, 101.0, STOPPED, IDLE)[0] == hb.RECHECK
    state, _, _ = book.step(h, 102.0, STOPPED, IDLE, resolved=(True, ''), release_ok=(True, ''))
    assert state == hb.RELEASED


def test_agent_hold_fails_at_time_limit_when_not_resolved():
    book = hb.HoldBook()
    h = make(book, reason='BATTERY_LOW', source='AGENT', auto=False, time_limit=100.0, review_on_timeout=True)
    book.step(h, 1.0, STOPPED, IDLE)
    book.step(h, 101.0, STOPPED, IDLE)
    state, _, cause = book.step(h, 102.0, STOPPED, IDLE, resolved=(False, '아직 저전력'))
    assert state == hb.FAILED and cause == 'RECHECK_BUDGET_EXHAUSTED'


def test_agent_hold_review_keeps_hold_when_release_conditions_fail():
    """재검토 요청은 재개 명령이 아니다(설계 E-09): 사유가 풀려도 재개 조건이 맞지 않으면 보류가 남는다."""
    book = hb.HoldBook()
    h = make(book, reason='LOAD_UNCONFIRMED', source='AGENT', auto=False, time_limit=100.0, review_on_timeout=True)
    book.step(h, 1.0, STOPPED, IDLE)
    assert book.request_review(h['hold_id'])[0]
    assert book.step(h, 2.0, STOPPED, IDLE)[0] == hb.RECHECK
    book.step(h, 3.0, STOPPED, IDLE, resolved=(True, ''), release_ok=(False, '팔 동작 중'))
    assert h['state'] in hb.ACTIVE
