"""프로세스 신원과 띄우기·내리기(리눅스 /proc 기준). ROS 없음.

PID는 다시 쓰일 수 있다. 그래서 프로세스 하나는 (PID, 부팅 이후 시작 시각 틱, boot_id)로 알아본다. 원장에 남은 PID가
지금 살아 있어도 시작 시각이 다르면 다른 프로세스다(손대지 않는다).
띄운 프로세스는 새 세션(프로세스 묶음)으로 띄워, 내릴 때 그 아래 자식(ros2 launch가 띄운 노드 등)까지 함께 내린다.
"""
import os
import re
import shlex
import signal
import subprocess
import time


def boot_id():
    """이번 부팅의 ID. 재부팅하면 바뀐다(단조 시계와 PID는 부팅마다 새로 시작한다)."""
    try:
        with open('/proc/sys/kernel/random/boot_id') as f:
            return f.read().strip()
    except OSError:
        return 'unknown-boot'


def _stat(pid):
    try:
        with open(f'/proc/{int(pid)}/stat') as f:
            raw = f.read()
    except (OSError, ValueError):
        return None
    # 둘째 칸(이름)에는 공백·괄호가 들어갈 수 있다: 마지막 ')' 뒤부터 나눈다. 셋째 칸이 상태, 22번째 칸이 시작 틱
    rest = raw[raw.rfind(')') + 2:].split()
    return rest


def start_ticks(pid):
    """부팅 이후 프로세스가 시작한 시각(틱). 없으면 None."""
    rest = _stat(pid)
    return int(rest[19]) if rest and len(rest) > 19 else None


def alive(pid, ticks):
    """PID와 시작 틱이 같은 프로세스가 살아 있는가(좀비·끝난 것은 죽은 것으로 본다)."""
    if not pid:
        return False
    rest = _stat(pid)
    if not rest or len(rest) <= 19:
        return False
    return rest[0] not in ('Z', 'X') and int(rest[19]) == int(ticks)


def identity(pid):
    """원장에 남길 신원: dict(pid, ticks, boot)."""
    return dict(pid=int(pid), ticks=start_ticks(pid), boot=boot_id())


def same_boot_alive(ident):
    """원장의 신원이 이번 부팅의 살아 있는 그 프로세스인가."""
    return bool(ident) and ident.get('boot') == boot_id() and alive(ident.get('pid'), ident.get('ticks'))


def expand(command):
    """${이름}을 환경 변수로 바꾼다. 없는 변수는 빈 문자열(선택 인자를 변수 하나로 넘길 수 있게)."""
    return re.sub(r'\$\{(\w+)\}', lambda m: os.environ.get(m.group(1), ''), command)


SECURITY_VARS = ('ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENCLAVE_OVERRIDE')


def child_env(env=None):
    """띄우는 프로세스의 환경. 띄우는 쪽(감독기 등)의 SROS2 자격은 물려주지 않는다: 보안이 필요한 자식은 명령 앞의
    ${TS_SEC_ENV}·${TS_SEC_*}와 --enclave로 제 자격을 받는다(docs/control-auth.md). 물려주면 자식이 감독기 자격으로 뜬다."""
    base = dict(os.environ if env is None else env)
    for k in SECURITY_VARS:
        base.pop(k, None)
    return base


def spawn(command, log_path, cwd=None, env=None):
    """명령(문자열이면 환경 변수를 펼친 뒤 나눈다)을 새 세션으로 띄운다. 출력은 log_path에 이어 쓴다. 결과: Popen.
    띄우는 쪽의 SROS2 자격은 물려주지 않는다(child_env)."""
    env = child_env(env)
    argv = shlex.split(expand(command)) if isinstance(command, str) else list(command)
    if log_path:
        os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
    out = open(log_path, 'ab') if log_path else subprocess.DEVNULL
    try:
        return subprocess.Popen(argv, stdout=out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=cwd, env=env,
                                start_new_session=True)
    finally:
        if log_path:
            out.close()


def group_alive(pgid):
    """이 프로세스 묶음에 살아 있는(좀비가 아닌) 프로세스가 있는가. 신호 0은 좀비에도 성공하므로 /proc을 본다."""
    try:
        pgid = int(pgid)
    except (TypeError, ValueError):
        return False
    for entry in os.listdir('/proc'):
        if not entry.isdigit():
            continue
        rest = _stat(entry)
        if rest and len(rest) > 2 and rest[0] not in ('Z', 'X') and int(rest[2]) == pgid:
            return True
    return False


def stop_group(pgid, timeout=8.0):
    """프로세스 묶음을 내린다: SIGINT(ROS 노드가 정리하며 끝남) → SIGTERM → SIGKILL. 다 내려갔으면 True."""
    for sig, wait in ((signal.SIGINT, timeout / 2), (signal.SIGTERM, timeout / 2), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(int(pgid), sig)
        except (ProcessLookupError, PermissionError, ValueError, TypeError):
            return True
        end = time.monotonic() + wait
        while time.monotonic() < end:
            if not group_alive(pgid):
                return True
            time.sleep(0.1)
    return not group_alive(pgid)
