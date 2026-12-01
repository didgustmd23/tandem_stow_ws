"""서비스 관리자 시험 하네스(설계 9.8절, E-20 일부): 원장 없으면 거절, 예산 소진 뒤 멈춤, 재시작해도 예산 유지,
앞 하네스가 살아 있으면 거절, 앞 하네스가 남긴 서비스는 다시 띄우지 않고 이어받음."""
import os
import signal
import subprocess
import sys
import time

from ts_supervisor import procs
from ts_supervisor.restart_ledger import Ledger

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def run_wrapper(ledger, *services, limit=2, window=600):
    argv = [sys.executable, '-m', 'ts_supervisor.service_wrapper', '--ledger', ledger, '--limit', str(limit),
            '--window', str(window)]
    for name, log, cmd in services:
        argv += ['--service', name, log, cmd]
    env = dict(os.environ, PYTHONPATH=PKG_ROOT + os.pathsep + os.environ.get('PYTHONPATH', ''))
    return subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env, start_new_session=True)


def wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.2)
    return False


def stop(p):
    os.killpg(p.pid, signal.SIGTERM)
    try:
        return p.communicate(timeout=15)[0].decode()
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        return p.communicate()[0].decode()


def test_refuses_without_ledger(tmp_path):
    p = run_wrapper(str(tmp_path / 'none.json'), ('a', str(tmp_path / 'a.log'), 'sleep 5'))
    out = p.communicate(timeout=20)[0].decode()
    assert p.returncode == 2 and '거절' in out


def test_budget_exhausts_and_survives_wrapper_restart(tmp_path):
    ledger = str(tmp_path / 'svc.json')
    Ledger.open(ledger, init=True)
    crash = ('crash', str(tmp_path / 'crash.log'), f'{sys.executable} -c "import sys; sys.exit(3)"')
    p = run_wrapper(ledger, crash, limit=2)
    # 처음 띄움 + 재시작 2회 = 3번 끝나면 막힌다(재시작 간격 2초)
    assert wait_until(lambda: Ledger.open(ledger).blocked('crash'), 20), '예산 소진으로 막히지 않았다'
    out = stop(p)
    assert '예산 소진' in out
    assert Ledger.open(ledger).used('crash', dict(boot=procs.boot_id(), mono=time.monotonic(), wall=time.time()), 600) == 2
    # 하네스를 다시 띄워도(카운터 초기화 시도) 원장의 막힘·예산이 남는다: 띄우지 않는다
    p2 = run_wrapper(ledger, crash, limit=2)
    time.sleep(3)
    out2 = stop(p2)
    assert '막혀 있다' in out2 and '띄웠다' not in out2


def test_second_wrapper_refused_and_children_adopted(tmp_path):
    ledger = str(tmp_path / 'svc.json')
    Ledger.open(ledger, init=True)
    svc = ('long', str(tmp_path / 'long.log'), 'sleep 60')
    p1 = run_wrapper(ledger, svc)
    assert wait_until(lambda: 'long' in Ledger.open(ledger).children(), 10)
    child = Ledger.open(ledger).children()['long']
    # 앞 하네스가 살아 있으면 두 번째는 거절한다(같은 서비스를 둘이 띄우지 않는다)
    p2 = run_wrapper(ledger, svc)
    out2 = p2.communicate(timeout=20)[0].decode()
    assert p2.returncode == 3, out2
    # 앞 하네스가 SIGKILL로 죽으면 서비스는 남는다. 새 하네스는 신원을 대조해 이어받고 새로 띄우지 않는다
    os.kill(p1.pid, signal.SIGKILL)
    p1.wait()
    assert procs.alive(child['pid'], child['ticks'])
    p3 = run_wrapper(ledger, svc)
    time.sleep(3)
    led = Ledger.open(ledger)
    assert led.children()['long']['pid'] == child['pid']           # 같은 프로세스(중복 없음)
    assert led.used('long', dict(boot=procs.boot_id(), mono=time.monotonic(), wall=time.time()), 600) == 0
    out3 = stop(p3)
    assert '이어서 지켜본다' in out3
    assert not procs.alive(child['pid'], child['ticks'])            # 정상 종료하면 서비스도 내린다
