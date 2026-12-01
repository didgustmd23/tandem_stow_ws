"""호스트 서비스 관리자 역할의 시험 하네스(설계 9.8절). ROS 없음.

작업 관리(D)와 공용 감독기를 띄우고, 죽으면 정해 둔 횟수까지만 다시 띄운다. 작업 관리의 승인을 요구하지 않는다.
  - 재시작 예산은 별도 영속 원장(restart_ledger.py)에 둔다. 띄우기 전에 예약을 먼저 기록한다. 원장이 없거나 망가졌으면
    시작을 거절한다. 하네스를 다시 띄워도(카운터 초기화 시도) 예산은 그대로다.
  - 하네스 자신도 원장에 신원(PID·시작 틱·boot_id)을 남긴다. 앞 하네스가 살아 있으면 시작을 거절한다(둘이 같은 서비스를
    띄우지 않게). 앞 하네스가 죽으며 남긴 서비스가 살아 있으면(신원 대조) 새로 띄우지 않고 이어서 지켜본다.
  - 시험 프로세스만 다룬다(인자로 받은 것). 실제 systemd 서비스의 검증으로 보지 않는다.

원장은 init_ledger로 미리 만든다(하네스는 만들지 않는다).
사용: service_wrapper --ledger log/service_ledger.json [--limit 3] [--window 600] \
        --service task_manager log/task_manager.log "ros2 run ts_operations task_manager ..." \
        --service supervisor log/supervisor.log "ros2 run ts_supervisor supervisor ..."
"""
import argparse
import os
import signal
import sys
import time

from ts_supervisor import procs
from ts_supervisor.restart_ledger import Ledger, LedgerError, now_clock

RESTART_DELAY = 2.0


def log(text):
    print(f'[{time.strftime("%H:%M:%S")}] [서비스 하네스] {text}', flush=True)


class Service:
    def __init__(self, name, log_path, command):
        self.name, self.log_path, self.command = name, log_path, command
        self.popen = None          # 이 하네스가 띄운 것
        self.ident = None          # 지켜보는 프로세스의 신원(띄운 것이든 이어받은 것이든)
        self.pgid = None
        self.down_since = None
        self.blocked = False

    def alive(self):
        if self.popen is not None:
            return self.popen.poll() is None
        return bool(self.ident) and procs.alive(self.ident['pid'], self.ident['ticks'])


def main(argv=None):
    p = argparse.ArgumentParser(description='호스트 서비스 관리자 역할의 시험 하네스')
    p.add_argument('--ledger', required=True)
    p.add_argument('--limit', type=int, default=3, help='창 안의 서비스별 재시작 한도')
    p.add_argument('--window', type=float, default=600.0, help='재시작 수를 세는 창(초)')
    p.add_argument('--service', nargs=3, action='append', metavar=('NAME', 'LOG', 'COMMAND'), required=True)
    args = p.parse_args(argv)

    try:
        ledger = Ledger.open(args.ledger)
    except LedgerError as e:
        log(f'시작을 거절한다: {e}')
        return 2
    me = procs.identity(os.getpid())
    prev = ledger.owner()
    if prev and prev.get('pid') != me['pid'] and procs.same_boot_alive(prev):
        log(f'시작을 거절한다: 앞 하네스(PID {prev["pid"]}, 세대 {prev.get("generation")})가 아직 살아 있다')
        return 3
    gen = ledger.take_ownership(me)
    boot = me['boot']
    log(f'세대 {gen} 시작(PID {me["pid"]}). 서비스별 재시작 한도 {args.limit}회/{args.window:.0f}초')

    services = [Service(*s) for s in args.service]
    stopping = []

    def on_signal(signum, _frame):
        stopping.append(signum)
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    def start(svc, restart, why=''):
        if restart:
            ok, used = ledger.reserve(svc.name, now_clock(boot), args.limit, args.window, why)
            if not ok:
                ledger.block(svc.name, f'재시작 예산 소진({used}/{args.limit}회, {args.window:.0f}초): {why}')
                svc.blocked = True
                log(f'{svc.name}: 재시작 예산 소진({used}/{args.limit}회) — 다시 띄우지 않는다')
                return
            log(f'{svc.name}: 다시 띄운다({used}/{args.limit}회째, {why})')
        svc.popen = procs.spawn(svc.command, svc.log_path)
        svc.pgid = svc.popen.pid
        svc.ident = procs.identity(svc.popen.pid)
        ledger.set_child(svc.name, svc.ident, svc.pgid)
        svc.down_since = None
        if not restart:
            log(f'{svc.name}: 띄웠다(PID {svc.popen.pid})')

    for svc in services:
        if ledger.blocked(svc.name):
            svc.blocked = True
            log(f'{svc.name}: 원장에 막혀 있다({ledger.blocked(svc.name)}) — 띄우지 않는다')
            continue
        old = ledger.children().get(svc.name)
        if old and procs.same_boot_alive(old):
            svc.ident, svc.pgid = old, old.get('pgid', old['pid'])
            log(f'{svc.name}: 앞 세대가 띄운 프로세스(PID {old["pid"]})가 살아 있다 — 새로 띄우지 않고 이어서 지켜본다')
            continue
        # 원장에 자식 기록이 남아 있으면 한 번 띄웠던 것이다: 다시 띄우는 것도 재시작으로 센다(하네스 재시작으로 예산을 피하지 못한다)
        start(svc, restart=bool(old), why='하네스가 다시 떴을 때 서비스가 없었다' if old else '')

    while not stopping:
        for svc in services:
            if svc.blocked or svc.alive():
                continue
            if svc.down_since is None:
                code = svc.popen.returncode if svc.popen is not None else '알 수 없음(이어받은 프로세스)'
                svc.down_since = time.monotonic()
                log(f'{svc.name}: 끝났다(종료 코드 {code})')
                continue
            if time.monotonic() - svc.down_since >= RESTART_DELAY:
                start(svc, restart=True, why='프로세스가 끝났다')
        time.sleep(0.5)

    log('끝내라는 신호를 받았다: 서비스를 내린다')
    for svc in reversed(services):
        if svc.pgid and (svc.popen is not None and svc.popen.poll() is None or svc.alive()):
            procs.stop_group(svc.pgid)
        ledger.drop_child(svc.name)
    ledger.release_ownership()
    return 0


if __name__ == '__main__':
    sys.exit(main())
