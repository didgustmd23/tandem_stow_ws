"""시간 유효성 판정(time_validity.ClockJudge) 단위 시험: 계약 D-09(측정 창 5초, RTF 0.5~1.5, 3초 정지면 PAUSED)."""
from ts_supervisor.time_validity import PAUSED, REVERSED, RTF_OUT_OF_RANGE, UNKNOWN, VALID, ClockJudge


def feed(judge, boot0, sim0, seconds, rtf, hz=50):
    """boot0부터 seconds초 동안 hz로 /clock을 넣는다(sim은 rtf 배로 진행). 끝 시각 (boot, sim)."""
    n = int(seconds * hz)
    for i in range(1, n + 1):
        judge.on_clock(boot0 + i / hz, sim0 + rtf * i / hz)
    return boot0 + n / hz, sim0 + rtf * n / hz


def test_unknown_until_first_clock_and_full_window():
    j = ClockJudge()
    assert j.judge(100.0)[0] == UNKNOWN
    b, _ = feed(j, 100.0, 0.0, 2.0, 1.0)
    assert j.judge(b)[0] == UNKNOWN                 # 창(5초)을 아직 덮지 못했다


def test_valid_at_normal_rate():
    j = ClockJudge()
    b, _ = feed(j, 100.0, 0.0, 6.0, 1.0)
    state, rtf, since, _ = j.judge(b)
    assert state == VALID and abs(rtf - 1.0) < 0.02 and since < 0.1


def test_low_rtf_still_valid_inside_range():
    j = ClockJudge()
    b, _ = feed(j, 100.0, 0.0, 6.0, 0.78)            # 같은 PC에서 4대를 돌릴 때의 RTF
    assert j.judge(b)[0] == VALID


def test_rtf_out_of_range_low_and_high():
    j = ClockJudge()
    b, _ = feed(j, 100.0, 0.0, 6.0, 0.3)
    state, rtf, _, _ = j.judge(b)
    assert state == RTF_OUT_OF_RANGE and abs(rtf - 0.3) < 0.02
    j = ClockJudge()
    b, _ = feed(j, 100.0, 0.0, 6.0, 2.0)
    assert j.judge(b)[0] == RTF_OUT_OF_RANGE


def test_pause_then_resync_needs_full_window():
    j = ClockJudge()
    b, s = feed(j, 100.0, 0.0, 6.0, 1.0)
    assert j.judge(b)[0] == VALID
    assert j.judge(b + 2.0)[0] == VALID              # 3초까지는 정지로 보지 않는다
    state, _, since, _ = j.judge(b + 3.5)
    assert state == PAUSED and since > 3.0
    b2, _ = feed(j, b + 30.0, s, 2.0, 1.0)           # 다시 진행: 시간 경과만으로 VALID로 돌아가지 않는다
    assert j.judge(b2)[0] == UNKNOWN
    b3, _ = feed(j, b2, s + 2.0, 4.0, 1.0)
    assert j.judge(b3)[0] == VALID


def test_clock_never_arrives_again_is_paused():
    j = ClockJudge()
    b, _ = feed(j, 100.0, 0.0, 6.0, 1.0)
    assert j.judge(b + 60.0)[0] == PAUSED


def test_same_stamp_repeated_counts_as_no_progress():
    j = ClockJudge()
    b, s = feed(j, 100.0, 0.0, 6.0, 1.0)
    for i in range(1, 200):                          # 같은 시각만 계속 온다(멈춘 시뮬레이션이 같은 값을 낼 때)
        j.on_clock(b + i * 0.02, s)
    assert j.judge(b + 200 * 0.02)[0] == PAUSED


def test_reverse_holds_for_window_then_recovers():
    j = ClockJudge()
    b, s = feed(j, 100.0, 50.0, 6.0, 1.0)
    j.on_clock(b + 0.02, 1.0)                        # 월드 재시작: 시각이 되돌아갔다
    assert j.judge(b + 0.05)[0] == REVERSED
    b2, _ = feed(j, b + 0.02, 1.0, 4.0, 1.0)
    assert j.judge(b2)[0] == REVERSED                # 측정 창(5초)이 다시 찰 때까지
    b3, _ = feed(j, b2, 5.0, 2.0, 1.0)
    assert j.judge(b3)[0] == VALID
