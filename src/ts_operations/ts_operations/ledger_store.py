"""작업 관리의 영속 원장(설계 7.9절). 판정·저장만 한다(ROS 없음).

  실행 ID   작업을 배정할 때 최상위 실행 ID(root)를 발급하고, 하위 호출마다
            derive(root, 단계 키, 동작, 시도 번호)로 하위 실행 ID를 만든다. 같은 단계의 같은 시도는 같은 ID다.
            단계 키는 반복문의 순번이 아니라 단계 이름(LOAD/PICK 등)이다. ROS Action의 goal UUID는 이 ID에 연결해 기록한다
  상태 파일 작업·예약·재고·통로·인계·보류·실패 사건·예산·실행 기록을 바뀔 때마다 통째로 쓴다(임시 파일에 쓰고
            fsync한 뒤 이름을 바꿔 원자적으로 바꾼다). 다음 명령을 보내기 전에 쓴다. 다시 뜨면 이것을 읽어 되살린다
  기록 파일 ops_ledger.jsonl은 지금처럼 사건을 한 줄씩 쌓는 이력이다(되살리는 데 쓰지 않는다)
"""
import hashlib
import json
import os

DERIVE_VERSION = 'd03-v1'      # 하위 실행 ID 규칙의 버전. 바꾸면 이전 원장과 ID가 달라진다
STATE_VERSION = 1


def derive(root, step_key, operation, attempt):
    """하위 실행 ID. 정규화한 JSON의 SHA-256 앞 20자리(결정적)."""
    canon = json.dumps([DERIVE_VERSION, root, step_key, operation, int(attempt)], ensure_ascii=False, separators=(',', ':'))
    return 'ex-' + hashlib.sha256(canon.encode('utf-8')).hexdigest()[:20]


def save(path, state):
    """상태를 원자적으로 쓴다: 같은 디렉터리의 임시 파일에 쓰고 fsync한 뒤 이름을 바꾼다."""
    state = dict(state, version=STATE_VERSION)
    tmp = f'{path}.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(state, f, ensure_ascii=False, separators=(',', ':'))
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def load(path):
    """상태 파일을 읽는다. 없으면 None. 읽을 수 없거나 버전이 다르면 ValueError(추측해서 되살리지 않는다)."""
    if not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as f:
        try:
            state = json.load(f)
        except json.JSONDecodeError as e:
            raise ValueError(f'상태 파일 {path}을 읽을 수 없다: {e}') from e
    if state.get('version') != STATE_VERSION:
        raise ValueError(f'상태 파일 {path}의 버전이 {state.get("version")!r}다({STATE_VERSION}이어야 한다)')
    return state


class Executions:
    """하위 실행 기록: 보내기 전에 SENT, 받아들여지면 goal UUID, 끝나면 결과."""

    def __init__(self, records=None, attempts=None):
        self.records = dict(records or {})            # 실행 ID -> 기록
        self.attempts = dict(attempts or {})          # 'root|단계 키|동작' -> 지금까지 보낸 시도 수

    def begin(self, root, step_key, operation, robot, task_id, wall):
        """새 물리 시도를 하나 연다(시도 번호가 1 늘어난다). 결과: 기록(dict)."""
        key = f'{root}|{step_key}|{operation}'
        attempt = self.attempts.get(key, 0) + 1
        self.attempts[key] = attempt
        exec_id = derive(root, step_key, operation, attempt)
        rec = dict(execution_id=exec_id, root=root, step_key=step_key, operation=operation, attempt=attempt, robot=robot,
                   task_id=task_id, state='SENT', goal_uuid='', result='', sent=wall, ended=None)
        self.records[exec_id] = rec
        return rec

    def accepted(self, exec_id, goal_uuid):
        rec = self.records.get(exec_id)
        if rec is not None:
            rec['goal_uuid'], rec['state'] = goal_uuid, 'ACCEPTED'

    def finish(self, exec_id, state, result, wall):
        """state: DONE(결과를 받았다) / NOT_SENT(보내지 못했다) / UNCERTAIN(결과를 모른다)."""
        rec = self.records.get(exec_id)
        if rec is not None:
            rec['state'], rec['result'], rec['ended'] = state, result, wall

    def open(self):
        """보냈지만 결과가 확정되지 않은 실행(재시작 뒤에는 결과를 알 수 없다)."""
        return [r for r in self.records.values() if r['state'] in ('SENT', 'ACCEPTED')]

    def to_dict(self):
        return dict(records=self.records, attempts=self.attempts)


def in_flight(team, carrying, in_handover, open_execs, robots_home):
    """재시작 때 이 팀이 일을 하던 중이었는가: (그렇다, 근거 목록). 하나라도 맞으면 실제 상태를 확정할 수 없다.
    robots_home: {로봇: True(입고 쪽에 있음)/False/None(위치 모름)}."""
    why = []
    if carrying:
        why.append(f'적재함에 실은 물품 {sorted(carrying.values())}')
    if in_handover:
        why.append('인계 잠금 중이었다')
    for rec in open_execs:
        why.append(f'결과를 모르는 실행 {rec["step_key"]}({rec["robot"]}, {rec["execution_id"]})')
    for robot, home in sorted(robots_home.items()):
        if home is None:
            why.append(f'{robot}의 위치를 모른다')
        elif not home:
            why.append(f'{robot}가 입고 쪽 밖에 있다')
    return bool(why), why
