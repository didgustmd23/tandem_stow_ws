"""시간 유효성을 받는 쪽의 판정(설계 7.6절 "감독기 상태 자체가 만료되어도 시간 유효성을 정상으로 추정하지 않는다").
판정만 한다(ROS 없음). 생산자는 ts_supervisor/time_monitor(/fleet/time_validity)다."""
import time

UNKNOWN, VALID = 0, 1                         # ts_interfaces/TimeValidity의 STATE_*와 같다
NAMES = {0: 'UNKNOWN', 1: 'VALID', 2: 'PAUSED', 3: 'REVERSED', 4: 'RTF_OUT_OF_RANGE'}


def boottime():
    """감독용 단조 시계(CLOCK_BOOTTIME, 절전 시간 포함). 설계 6절."""
    return time.clock_gettime(time.CLOCK_BOOTTIME)


class Freshness:
    """받는 쪽(작업 관리 등)의 판정: 마지막으로 받은 시간 유효성이 VALID이고, 받은 지 max_age(3초) 안인가.
    감독기가 없거나 끊기면 무효다(정상으로 추정하지 않는다). valid_since: 이번 VALID가 이어진 첫 BOOTTIME(재동기화 기준)."""

    def __init__(self, max_age=3.0):
        self.max_age = max_age
        self.state, self.detail, self.received, self.valid_since = UNKNOWN, '시간 유효성을 받지 못했다', None, None

    def update(self, state, detail, boot):
        if state == VALID and (self.valid_since is None or not self.ok(boot)):
            self.valid_since = boot
        elif state != VALID:
            self.valid_since = None
        self.state, self.detail, self.received = state, detail, boot

    def ok(self, boot):
        return self.state == VALID and self.received is not None and boot - self.received <= self.max_age

    def why(self, boot):
        """무효의 이유(유효하면 '')."""
        if self.received is None:
            return '시간 유효성을 받지 못했다(감시 노드 없음)'
        if boot - self.received > self.max_age:
            return f'시간 유효성이 {boot - self.received:.1f}초 끊겼다'
        if self.state != VALID:
            return f'{NAMES.get(self.state, self.state)}: {self.detail}'
        return ''
