"""재시작 원장(설계 9.8절). 공용 감독기와 서비스 관리자 시험 하네스가 같은 규칙으로 쓴다. ROS 없음.

  - 재시작 예산은 이 파일에 남는다(프로세스 메모리나 systemd의 StartLimit 같은 내장 카운터가 아니다). 감독기·하네스가
    다시 떠도, 누가 "카운터를 초기화"하려고 다시 띄워도 예산은 그대로다.
  - 띄우기 전에 예약을 먼저 기록한다(reserve → 저장 → 띄움). 기록하지 못하면 띄우지 않는다.
  - 파일은 임시 파일에 쓰고 fsync한 뒤 이름을 바꿔 원자적으로 바꾼다. 내용의 SHA-256을 함께 적어, 읽을 때 맞지 않거나
    형식이 다르면 시작을 거절한다(추측해서 이어 쓰지 않는다).
  - 파일이 없으면 시작을 거절한다. 처음 쓸 때만 명시적으로 만든다(init). 그래서 파일을 지워 예산을 되돌릴 수 없다.
  - 창(window) 안의 재시작 수를 센다. 같은 부팅이면 단조 시계로, 다른 부팅의 기록은 벽시계로 잰다.
  - 주인(감독기·하네스 자신)과 자식의 신원(PID, 시작 틱, boot_id)과 세대를 남긴다. 다시 뜬 주인은 이것과 대조한 뒤에만
    새 프로세스를 띄운다(procs.py).
"""
import hashlib
import json
import os
import time

FORMAT = 'ts-restart-ledger-v1'
MAX_ENTRIES = 50              # 이름마다 남기는 재시작 기록 수(창보다 넉넉하게)


class LedgerError(Exception):
    """원장이 없거나 망가졌다: 시작을 거절한다."""


def _digest(body):
    canon = json.dumps(body, ensure_ascii=False, sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(canon.encode('utf-8')).hexdigest()


def now_clock(boot):
    return dict(boot=boot, mono=time.monotonic(), wall=time.time())


class Ledger:
    def __init__(self, path, body):
        self.path = path
        self.body = body

    @classmethod
    def open(cls, path, init=False, wall=None):
        """원장을 연다. 없으면 init일 때만 새로 만든다(있으면 init이어도 그대로 쓴다). 망가졌으면 LedgerError."""
        if not os.path.exists(path):
            if not init:
                raise LedgerError(f'재시작 원장 {path}가 없다(처음이면 --init으로 만든다. 지워서 예산을 되돌릴 수는 없다)')
            led = cls(path, dict(format=FORMAT, created_wall=wall if wall is not None else time.time(), generation=0,
                                 owner={}, children={}, restarts={}, blocked={}))
            led.save()
            return led
        try:
            with open(path, encoding='utf-8') as f:
                raw = json.load(f)
        except (OSError, json.JSONDecodeError) as e:
            raise LedgerError(f'재시작 원장 {path}를 읽을 수 없다: {e}') from e
        if not isinstance(raw, dict) or raw.get('format') != FORMAT:
            raise LedgerError(f'재시작 원장 {path}의 형식이 {FORMAT}가 아니다')
        body = {k: v for k, v in raw.items() if k != 'digest'}
        if raw.get('digest') != _digest(body):
            raise LedgerError(f'재시작 원장 {path}의 검사값이 맞지 않는다(손으로 고쳤거나 쓰다 끊겼다)')
        for key in ('owner', 'children', 'restarts', 'blocked'):
            if not isinstance(body.get(key), dict):
                raise LedgerError(f'재시작 원장 {path}에 {key}가 없다')
        return cls(path, body)

    def save(self):
        """원자적으로 쓴다. 실패하면 예외(부른 쪽은 띄우지 않는다)."""
        data = dict(self.body, digest=_digest(self.body))
        tmp = f'{self.path}.tmp'
        os.makedirs(os.path.dirname(os.path.abspath(self.path)), exist_ok=True)
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False, separators=(',', ':'))
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.path)

    # ── 예산 ────────────────────────────────────────────────────────────
    @staticmethod
    def _within(entry, clock, window):
        if entry.get('boot') == clock['boot']:
            return clock['mono'] - entry.get('mono', 0.0) < window
        return clock['wall'] - entry.get('wall', 0.0) < window

    def used(self, name, clock, window):
        """창 안에서 쓴 재시작 수."""
        return sum(1 for e in self.body['restarts'].get(name, []) if self._within(e, clock, window))

    def reserve(self, name, clock, limit, window, detail=''):
        """재시작 하나를 예약해 기록한다. 예산이 남았으면 (True, 쓴 수), 소진이면 (False, 쓴 수). 기록한 뒤에 띄운다."""
        n = self.used(name, clock, window)
        if n >= limit:
            return False, n
        entries = self.body['restarts'].setdefault(name, [])
        entries.append(dict(boot=clock['boot'], mono=round(clock['mono'], 3), wall=round(clock['wall'], 3),
                            detail=detail[:200]))
        del entries[:-MAX_ENTRIES]
        self.save()
        return True, n + 1

    def block(self, name, reason):
        """다시 띄우지 않기로 한다(사후 조치 전까지). 원장에 남아 다시 떠도 유지된다."""
        self.body['blocked'][name] = reason
        self.save()

    def blocked(self, name):
        return self.body['blocked'].get(name)

    # ── 주인과 자식의 신원 ───────────────────────────────────────────────
    def owner(self):
        return self.body['owner']

    def take_ownership(self, ident):
        """새 세대로 주인이 된다(앞 주인이 살아 있지 않음을 부른 쪽이 확인한 뒤). 결과: 새 세대 번호."""
        self.body['generation'] = int(self.body.get('generation', 0)) + 1
        self.body['owner'] = dict(ident, generation=self.body['generation'], wall=round(time.time(), 3))
        self.save()
        return self.body['generation']

    def release_ownership(self):
        self.body['owner'] = {}
        self.save()

    def children(self):
        return self.body['children']

    def set_child(self, name, ident, pgid):
        self.body['children'][name] = dict(ident, pgid=int(pgid), generation=self.body.get('generation', 0),
                                           wall=round(time.time(), 3))
        self.save()

    def drop_child(self, name):
        if self.body['children'].pop(name, None) is not None:
            self.save()


def init_main(argv=None):
    """원장을 처음 만든다(배치를 새로 시작할 때 한 번, 사람이나 배치 스크립트가). 감독기·하네스는 원장을 만들지 않는다:
    그래서 원장을 지우고 다시 띄워 예산을 되돌릴 수 없다(없으면 시작을 거절한다).
    사용: ros2 run ts_supervisor init_ledger 경로... (이미 있으면 그대로 두고 알린다)"""
    import sys
    paths = sys.argv[1:] if argv is None else argv
    if not paths:
        print('사용: init_ledger 원장경로...')
        return 2
    for path in paths:
        if os.path.exists(path):
            print(f'{path}: 이미 있다(그대로 둔다)')
            continue
        Ledger.open(path, init=True)
        print(f'{path}: 새로 만들었다')
    return 0
