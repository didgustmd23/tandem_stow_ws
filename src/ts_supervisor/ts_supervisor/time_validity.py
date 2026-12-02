"""시간 유효성 판정(설계 6·7.6절, 계약 D-09). 판정만 한다(ROS 없음).

/clock(sim time)을 받을 때마다 감시 쪽 단조 시계(CLOCK_BOOTTIME) 시각과 함께 넣고, 1초마다 판정한다.
  PAUSED            /clock이 pause_s(3초) 넘게 진행하지 않았다(받지 못하는 것 포함)
  REVERSED          sim time이 역행했다. 역행 뒤 측정 창(5초)이 다시 찰 때까지 유지한다
  RTF_OUT_OF_RANGE  측정 창의 RTF가 rtf_min~rtf_max(0.5~1.5) 밖
  UNKNOWN           판정할 표본이 모자란다(시작 직후, 정지·역행 뒤 측정 창을 다시 채우는 중)
  VALID             측정 창 동안 RTF가 허용 범위 안
정지·역행 뒤에는 표본을 버리고 측정 창을 처음부터 다시 채운다: 시간 경과만으로 VALID로 돌아가지 않는다(설계 7.6절
"sim time 정지·역행 시 상태 캐시를 무효화하고 재동기화하며 시간 경과만으로 재개하지 않는다").
"""
import collections
import time

UNKNOWN, VALID, PAUSED, REVERSED, RTF_OUT_OF_RANGE = 0, 1, 2, 3, 4   # ts_interfaces/TimeValidity의 STATE_*와 같다
NAMES = {UNKNOWN: 'UNKNOWN', VALID: 'VALID', PAUSED: 'PAUSED', REVERSED: 'REVERSED', RTF_OUT_OF_RANGE: 'RTF_OUT_OF_RANGE'}
MIN_SPAN = 0.8               # 측정 창의 이 비율 이상을 덮는 표본이 있어야 RTF를 잰다


def boottime():
    """감독용 단조 시계(CLOCK_BOOTTIME, 절전 시간 포함). 설계 6절."""
    return time.clock_gettime(time.CLOCK_BOOTTIME)


class ClockJudge:
    def __init__(self, window=5.0, pause_s=3.0, rtf_min=0.5, rtf_max=1.5):
        self.window, self.pause_s, self.rtf_min, self.rtf_max = window, pause_s, rtf_min, rtf_max
        self.samples = collections.deque()           # (BOOTTIME 초, sim 초)
        self.last_sim = None
        self.last_progress = None                     # sim time이 마지막으로 앞으로 간 BOOTTIME
        self.reversed_at = None
        self.reversed_from = None

    def on_clock(self, boot, sim):
        """/clock 표본 하나. boot: 받은 BOOTTIME 초, sim: sim time 초."""
        if self.last_sim is not None and sim < self.last_sim:
            self.reversed_at, self.reversed_from = boot, self.last_sim
            self.samples.clear()
            self.last_sim, self.last_progress = sim, boot
            self.samples.append((boot, sim))
            return
        if self.last_sim is not None and sim == self.last_sim:
            return                                    # 멈춘 시뮬레이션도 같은 시각을 계속 낸다: 진행으로도 표본으로도 세지 않는다
        self.last_progress = boot
        self.last_sim = sim
        self.samples.append((boot, sim))
        while self.samples and self.samples[0][0] < boot - self.window - 1.0:
            self.samples.popleft()

    def rtf(self, boot):
        """마지막 표본에서 끝나는 측정 창의 RTF. 창을 충분히 덮는 표본이 없으면 None.
        창을 마지막 표본에 맞춘다: pause_s보다 짧게 끊긴 동안(부하로 /clock이 잠깐 늦을 때)에는 직전 판정을 이어 간다."""
        if not self.samples:
            return None
        end = self.samples[-1]
        start = next(((b, s) for b, s in self.samples if b >= end[0] - self.window), None)
        span = end[0] - start[0]
        if span < self.window * MIN_SPAN:
            return None
        return (end[1] - start[1]) / span

    def judge(self, boot):
        """(상태, RTF 또는 -1, /clock이 진행하지 않은 초, 설명)."""
        if self.last_sim is None:
            return UNKNOWN, -1.0, -1.0, '/clock을 아직 받지 못했다'
        since = boot - self.last_progress
        if since > self.pause_s:
            self.samples.clear()                      # 다시 진행하면 측정 창을 처음부터 채운다(재동기화)
            return PAUSED, -1.0, since, f'/clock이 {since:.1f}초 진행하지 않았다'
        if self.reversed_at is not None and boot - self.reversed_at < self.window:
            return (REVERSED, -1.0, since,
                    f'sim time 역행({self.reversed_from:.3f} → 그 뒤), 측정 창을 다시 채운다')
        rtf = self.rtf(boot)
        if rtf is None:
            return UNKNOWN, -1.0, since, f'측정 창({self.window:.0f}초)을 채우는 중'
        if not self.rtf_min <= rtf <= self.rtf_max:
            return RTF_OUT_OF_RANGE, rtf, since, f'RTF {rtf:.2f}가 허용 범위 {self.rtf_min}~{self.rtf_max} 밖'
        return VALID, rtf, since, f'RTF {rtf:.2f}'

