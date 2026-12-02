"""프로세스 신원(PID + 시작 틱 + boot_id)과 묶음 내리기."""
import os
import sys
import time

from ts_supervisor import procs


def test_identity_matches_only_same_process(tmp_path):
    p = procs.spawn([sys.executable, '-c', 'import time; time.sleep(30)'], str(tmp_path / 'out.log'))
    try:
        ident = procs.identity(p.pid)
        assert procs.alive(ident['pid'], ident['ticks'])
        assert procs.same_boot_alive(ident)
        # 같은 PID라도 시작 시각이 다르면 다른 프로세스다(PID 재사용)
        assert not procs.alive(ident['pid'], ident['ticks'] + 1)
        assert not procs.same_boot_alive(dict(ident, boot='other-boot'))
    finally:
        assert procs.stop_group(p.pid, timeout=2.0)
        p.wait()
    assert not procs.alive(ident['pid'], ident['ticks'])


def test_stop_group_takes_children(tmp_path):
    # 묶음의 맨 위가 자식을 띄우고 기다린다(ros2 launch처럼): 묶음째 내려야 자식도 내려간다
    code = 'import subprocess, sys, time; subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"]); time.sleep(30)'
    p = procs.spawn([sys.executable, '-c', code], str(tmp_path / 'out.log'))
    time.sleep(0.5)
    assert procs.group_alive(p.pid)
    assert procs.stop_group(p.pid, timeout=2.0)
    p.wait()
    assert not procs.group_alive(p.pid)


def test_expand_missing_variable_is_empty(monkeypatch):
    monkeypatch.setenv('TS_X', 'a b')
    monkeypatch.delenv('TS_MISSING', raising=False)
    assert procs.expand('run ${TS_X} ${TS_MISSING} end') == 'run a b  end'


def test_ignores_sigint_then_term(tmp_path):
    # SIGINT를 무시하는 프로세스도 SIGTERM에서 내려간다
    code = 'import signal, time; signal.signal(signal.SIGINT, signal.SIG_IGN); time.sleep(30)'
    p = procs.spawn([sys.executable, '-c', code], str(tmp_path / 'out.log'))
    time.sleep(0.3)
    assert procs.stop_group(p.pid, timeout=1.0)
    p.wait()


def test_dead_pid_is_not_alive():
    assert not procs.alive(0, 0)
    assert procs.start_ticks(os.getpid()) is not None


def test_child_does_not_inherit_security_credentials(tmp_path, monkeypatch):
    """감독기의 SROS2 자격(enclave)이 자식에게 새지 않는다. 자식은 명령 앞의 env로 제 자격을 받는다."""
    monkeypatch.setenv('ROS_SECURITY_ENABLE', 'true')
    monkeypatch.setenv('ROS_SECURITY_ENCLAVE_OVERRIDE', '/tandem_stow/supervisor')
    monkeypatch.setenv('TS_KEEP_ME', 'yes')
    show = 'import os; print(os.environ.get("ROS_SECURITY_ENCLAVE_OVERRIDE"), os.environ.get("ROS_SECURITY_ENABLE"), os.environ.get("TS_KEEP_ME"))'
    log = tmp_path / 'out.log'
    procs.spawn([sys.executable, '-c', show], str(log)).wait()
    assert log.read_text().split() == ['None', 'None', 'yes']
    log2 = tmp_path / 'out2.log'
    procs.spawn(['env', 'ROS_SECURITY_ENCLAVE_OVERRIDE=/tandem_stow/dashboard', sys.executable, '-c', show], str(log2)).wait()
    assert log2.read_text().split() == ['/tandem_stow/dashboard', 'None', 'yes']
