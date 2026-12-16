"""보류 수명주기와 실패 종료(설계 9.5·9.6절). 판정만 한다(ROS 없음). 무엇을 멈추고 어떤 사실을 모을지는 작업 관리가 정한다.

  HOLD_PENDING  다음 단계를 막았다. 진행 중인 팔 동작이 끝나고 영향 로봇의 실제 정지가 확인되기를 기다린다
                (기한을 넘기면 정지 미확인으로 RECHECK에 간다. FAILED_ISOLATED로 바로 가지 않는다)
  HELD          안전 경계 확인됨. 자동 판정 사유는 정해진 간격마다, 운영자 보류는 재검토 요청이 올 때 RECHECK로 간다
  RECHECK       사유를 다시 판정한다. 해소 + 재개 조건 → RELEASED. 아니면 예산을 하나 쓰고 HELD로 돌아간다.
                복구 미지원(terminal_cause) 또는 예산 소진 → FAILED_ISOLATED
  RELEASED / FAILED_ISOLATED  끝. 어느 쪽도 구동·인계·통로 잠금을 푸는 명령이 아니다

FAILED_ISOLATED의 영향 범위(로봇, 입고 지점, 물체)는 격리된 채 남는다. 자동으로 풀리지 않는다(운영자 사후 조치로만, post_action.py).
"""
PENDING, HELD, RECHECK, RELEASED, FAILED = 1, 2, 3, 4, 5        # ts_interfaces/HoldStatus의 STATE_*와 같다
STOP_UNKNOWN, STOP_CONFIRMED, STOP_NOT_CONFIRMED = 0, 1, 2
ACTIVE = (PENDING, HELD, RECHECK)
NAMES = {PENDING: 'HOLD_PENDING', HELD: 'HELD', RECHECK: 'RECHECK', RELEASED: 'RELEASED', FAILED: 'FAILED_ISOLATED'}
BOUNDARY_TIMEOUT = 30.0      # 안전 경계(실제 정지) 확인 기한(단조 초)
RECHECK_INTERVAL = 5.0       # 자동 판정 사유의 재판정 간격(단조 초)


class HoldBook:
    def __init__(self, prefix=''):
        self.holds = {}                               # hold_id -> 보류(dict). 끝난 것도 남긴다
        self.failures = []                            # 실패 사건(dict), 오래된 것부터
        self.prefix = prefix
        self.next_hold, self.next_fail = 1, 1

    def create(self, reason_code, source, now, team_id='', robots=(), tasks=(), objects=(), station='', detail='',
               recheck_limit=0, time_limit=0.0, terminal_cause='', auto=True, review_on_timeout=False):
        """보류를 만든다. terminal_cause를 주면 복구가 없는 사유다: 안전 경계를 확인한 뒤 첫 재판정에서 그 원인으로 실패 종료한다.
        auto가 False면(운영자·Agent 보류) 재검토 요청이 와야 재판정한다. review_on_timeout이면 time_limit이 지났을 때
        요청이 없어도 한 번 재판정한다(Agent 보류: 건 Agent가 사라져도 사유가 해소됐으면 풀린다. 아니면 예산 소진으로 끝난다)."""
        hold = dict(hold_id=f'hold-{self.prefix}{self.next_hold:04d}', state=PENDING, reason_code=reason_code,
                    source=source, team_id=team_id, robot_ids=list(robots), task_ids=list(tasks), object_ids=list(objects),
                    station_id=station, detail=detail, stop_state=STOP_UNKNOWN, recheck_count=0,
                    recheck_limit=recheck_limit, time_limit=time_limit, terminal_cause=terminal_cause, auto=auto,
                    review_on_timeout=review_on_timeout,
                    created=now, updated=now, last_check=now, review_requested=False, failure_event_id='', note='')
        self.next_hold += 1
        self.holds[hold['hold_id']] = hold
        return hold

    def active(self):
        return [h for h in self.holds.values() if h['state'] in ACTIVE]

    def find_active(self, reason_code=None, team_id=None, robot=None):
        return [h for h in self.active() if (reason_code is None or h['reason_code'] == reason_code)
                and (team_id is None or h['team_id'] == team_id) and (robot is None or robot in h['robot_ids'])]

    def blocking(self, robot):
        """이 로봇의 다음 단계를 막고 있는 보류들(진행 중)."""
        return [h for h in self.active() if robot in h['robot_ids']]

    def isolated(self):
        """실패로 끝난 보류가 격리한 범위: (로봇, 입고 지점, 물체) 집합. 사후 조치로 푼 것(released)은 뺀다."""
        robots, stations, objects = set(), set(), set()
        for h in self.holds.values():
            if h['state'] == FAILED:
                rel = h.get('released', {})
                robots.update(set(h['robot_ids']) - set(rel.get('robots', [])))
                objects.update(set(h['object_ids']) - set(rel.get('objects', [])))
                if h['station_id'] and not rel.get('station'):
                    stations.add(h['station_id'])
        return robots, stations, objects

    def release(self, hold, now, request_id, reason, robots=(), objects=(), station=False):
        """사후 조치로 실패 사건의 격리 일부를 푼다(post_action.py가 판정한 것만). 보류 상태는 FAILED_ISOLATED 그대로다:
        실패를 지우지 않고(설계 9.5절 "사후 수동 복구 후 재실행은 별도 회차이며 이전 실패를 지우지 않는다") 푼 범위만 남긴다.
        실패 사건의 post_action에 누가 무엇을 풀었는지 덧붙인다. 남은 격리 범위를 돌려준다."""
        rel = hold.setdefault('released', dict(robots=[], objects=[], station=False, log=[]))
        rel['robots'] = sorted(set(rel['robots']) | set(robots))
        rel['objects'] = sorted(set(rel['objects']) | set(objects))
        rel['station'] = rel['station'] or bool(station)
        what = list(robots) + list(objects) + ([hold['station_id']] if station else [])
        rel['log'].append(dict(time=now, request_id=request_id, reason=reason, released=what))
        event = next((e for e in self.failures if e['failure_event_id'] == hold.get('failure_event_id')), None)
        if event is not None and what:
            note = f'사후 조치({request_id or "요청 ID 없음"}): {", ".join(what)} 격리 해제 — {reason}'
            event['post_action'] = (event['post_action'] + ' / ' if event['post_action'] else '') + note
        return dict(robots=sorted(set(hold['robot_ids']) - set(rel['robots'])),
                    objects=sorted(set(hold['object_ids']) - set(rel['objects'])),
                    station=hold['station_id'] if hold['station_id'] and not rel['station'] else '')

    def by_failure(self, failure_event_id):
        """실패 사건 ID로 그 사건을 만든 보류를 찾는다(없으면 None)."""
        return next((h for h in self.holds.values() if h.get('failure_event_id') == failure_event_id), None)

    def request_review(self, hold_id):
        """재검토 요청(REQUEST_RESUME_REVIEW). 재개 명령이 아니다. 결과: (받았는가, 설명)."""
        hold = self.holds.get(hold_id)
        if hold is None:
            return False, f'보류 {hold_id!r}가 없다'
        if hold['state'] not in ACTIVE:
            return False, f'보류 {hold_id}는 이미 {NAMES[hold["state"]]}로 끝났다'
        hold['review_requested'] = True
        return True, f'보류 {hold_id}({NAMES[hold["state"]]})의 재검토를 받았다'

    def step(self, hold, now, stopped, arm_busy, resolved=(False, ''), release_ok=(True, '')):
        """보류 하나를 한 단계 판정한다. 바뀌면 (새 상태, 설명, 실패 원인)을, 그대로면 None을 돌려준다(상태는 이 함수가 바꾼다).
        stopped: {로봇: True(실제 정지)/False/None(모름)}, arm_busy: {로봇: 팔 동작 진행 중},
        resolved: 보류 사유가 해소됐는가, release_ok: 재개 조건(이전 동작 종료·정지·물체 상태·다른 잠금)이 맞는가."""
        robots = hold['robot_ids']
        all_stopped = all(stopped.get(r) is True for r in robots)
        state = hold['state']
        if state == PENDING:
            if any(arm_busy.get(r) for r in robots):
                return None                            # 진행 중 팔 동작은 끊지 않는다: 끝나기를 기다린다
            if all_stopped:
                hold['stop_state'] = STOP_CONFIRMED if robots else STOP_UNKNOWN
                return self._move(hold, HELD, now, '안전 경계 확인(실제 정지)' if robots else '막을 로봇이 없다')
            if now - hold['created'] > BOUNDARY_TIMEOUT:
                hold['stop_state'] = STOP_NOT_CONFIRMED
                return self._move(hold, RECHECK, now, f'{BOUNDARY_TIMEOUT:.0f}초 안에 실제 정지를 확인하지 못했다')
            return None
        if state == HELD:
            due = hold['review_requested'] or hold['terminal_cause'] or (
                hold['auto'] and now - hold['last_check'] >= RECHECK_INTERVAL)
            over_time = hold['time_limit'] and now - hold['created'] > hold['time_limit']
            if due or over_time:
                return self._move(hold, RECHECK, now, '재검토 요청' if hold['review_requested'] else '재판정')
            return None
        if state != RECHECK:
            return None
        requested, hold['review_requested'], hold['last_check'] = hold['review_requested'], False, now
        if hold['stop_state'] != STOP_CONFIRMED and robots:
            if all_stopped:
                hold['stop_state'] = STOP_CONFIRMED   # 늦게라도 확인됐다
            elif hold['terminal_cause']:
                return self._fail(hold, now, hold['terminal_cause'], '실제 정지도 확인하지 못했다')
            else:
                return self._spend(hold, now, '실제 정지 미확인: 복구 이동·일반 실행을 막은 채 다시 본다', stay=RECHECK)
        if hold['terminal_cause']:
            return self._fail(hold, now, hold['terminal_cause'], hold['detail'])
        ok, why = resolved
        timed_out = hold.get('review_on_timeout') and hold['time_limit'] and now - hold['created'] > hold['time_limit']
        if not hold['auto'] and not requested and not timed_out:
            ok, why = False, '재검토 요청을 기다린다'
        if ok:
            fine, blocker = release_ok
            if fine:
                return self._move(hold, RELEASED, now, why or '사유 해소, 재개 조건 확인')
            why = f'사유는 해소됐지만 재개 조건이 맞지 않는다: {blocker}'
        return self._spend(hold, now, why or '사유가 해소되지 않았다')

    def _spend(self, hold, now, why, stay=HELD):
        hold['recheck_count'] += 1
        limit_hit = hold['recheck_limit'] and hold['recheck_count'] >= hold['recheck_limit']
        time_hit = hold['time_limit'] and now - hold['created'] > hold['time_limit']
        if limit_hit or time_hit:
            used = (f'재판정 {hold["recheck_count"]}/{hold["recheck_limit"]}회' if limit_hit
                    else f'{hold["time_limit"]:.0f}초 넘음')
            return self._fail(hold, now, 'RECHECK_BUDGET_EXHAUSTED', f'{why} — 재판정 예산 소진({used})')
        if stay == hold['state']:
            hold['note'], hold['updated'] = why, now
            return (stay, why, '')
        return self._move(hold, stay, now, why)

    def _move(self, hold, state, now, note):
        hold['state'], hold['updated'], hold['note'] = state, now, note
        return (state, note, '')

    def _fail(self, hold, now, cause, note):
        hold['state'], hold['updated'], hold['note'] = FAILED, now, note
        return (FAILED, note, cause)

    def failure_event(self, hold, cause, now, **fields):
        """실패 종료한 보류의 사건(POST_REVIEW_REQUIRED). fields: task_ids, attempts, object_states, follow_up 등."""
        event = dict(failure_event_id=f'fail-{self.prefix}{self.next_fail:04d}', time=now,
                     classification='POST_REVIEW_REQUIRED', cause_code=cause, hold_id=hold['hold_id'], team_id=hold['team_id'],
                     task_ids=list(fields.get('task_ids', hold['task_ids'])), robot_ids=list(hold['robot_ids']),
                     object_ids=list(fields.get('object_ids', hold['object_ids'])), station_id=hold['station_id'],
                     corridor_ids=list(fields.get('corridor_ids', [])), attempts=fields.get('attempts', ''),
                     object_states=fields.get('object_states', ''), stop_state=hold['stop_state'],
                     follow_up=fields.get('follow_up', ''), post_action=fields.get('post_action', ''),
                     detail=fields.get('detail', hold['detail']))
        self.next_fail += 1
        hold['failure_event_id'] = event['failure_event_id']
        self.failures.append(event)
        return event

    def to_dict(self):
        return dict(holds=self.holds, failures=self.failures, next_hold=self.next_hold, next_fail=self.next_fail)

    @classmethod
    def from_dict(cls, data, now, prefix=''):
        """원장에서 되살린다. 진행 중이던 보류는 실제 정지를 다시 확인하도록 HOLD_PENDING으로 돌린다(시각은 단조 시계라
        재시작 뒤에는 의미가 없어 지금으로 맞춘다). 끝난 보류와 격리는 그대로 둔다(자동으로 풀지 않는다)."""
        book = cls(prefix)
        book.next_hold, book.next_fail = int(data.get('next_hold', 1)), int(data.get('next_fail', 1))
        book.failures = list(data.get('failures', []))
        for hold_id, hold in data.get('holds', {}).items():
            hold = dict(hold, created=now, updated=now, last_check=now)
            if hold['state'] in ACTIVE:
                hold.update(state=PENDING, stop_state=STOP_UNKNOWN, review_requested=False, note='재시작 뒤 다시 확인한다')
            book.holds[hold_id] = hold
        return book


def follow_up_block(book, robots, station, obj, safe_stop=''):
    """후속 작업을 시작해도 되는가(설계 9.5절 "후속 작업 승인"). 막히면 그 사유, 되면 ''.
    필요한 로봇·입고 지점·물체가 격리됐거나 진행 중인 보류에 걸려 있으면 독립적이지 않다."""
    if safe_stop:
        return f'전체 정지(SAFE_STOP) 중: {safe_stop}'
    bad_robots, bad_stations, bad_objects = book.isolated()
    for robot in robots:
        if robot in bad_robots:
            return f'{robot}가 실패 사건으로 격리됐다'
        if book.blocking(robot):
            return f'{robot}에 진행 중인 보류가 있다({", ".join(h["hold_id"] for h in book.blocking(robot))})'
    if station in bad_stations:
        return f'입고 지점 {station}이 격리됐다'
    if obj in bad_objects:
        return f'물품 {obj}가 실패 사건에 걸려 있다'
    return ''
