"""발신자 인증 상태(설계 5.1·7.6절, 계약 D-18, docs/auth-design.md 5.6절). 판정만 한다(ROS 없음).

작업 관리가 시작할 때 정한다:
  ENFORCED  자기 프로세스가 SROS2를 켰고(ROS_SECURITY_ENABLE=true, STRATEGY=Enforce) enclave가 /tandem_stow/task_manager이고,
            키 저장소의 거버넌스가 저장소의 원본(config/security/governance.xml)으로 만든 것과 같으며(SHA-256),
            키 저장소의 비밀 키·enclave가 이 사용자만 읽을 수 있다
  VERIFIED  ENFORCED이고, 같은 거버넌스 지문으로 인증 점검(scripts/check_auth.py)을 통과한 기록(log/auth_check.json)이 있다
  NONE      그 밖
ASSISTED는 VERIFIED일 때만 받는다. 아니면 ADVISORY로 낮춰 뜨고 사유를 남긴다.

DDS는 받은 메시지를 쓴 쪽의 인증서를 응용에 알려 주지 않는다. 그래서 발신자 확인은 "그 토픽에 쓸 권한이 그 enclave에만
있다"(권한 파일)로 하고, 그 위에 지금의 필드 대조(경로의 Agent = sender_agent_id, 세션, 세대, 대상, 허용 행동)를 그대로 한다.
"""
import hashlib
import json
import os
import stat

NONE, ENFORCED, VERIFIED = 'NONE', 'ENFORCED', 'VERIFIED'
ENCLAVE = '/tandem_stow/task_manager'


def repo_fingerprint(workspace, domain):
    """저장소의 원본 거버넌스를 도메인으로 채운 것의 SHA-256(scripts/security_render.py fingerprint와 같다). 없으면 ''."""
    path = os.path.join(workspace, 'config', 'security', 'governance.xml')
    try:
        with open(path, encoding='utf-8') as f:
            text = f.read().replace('@DOMAIN@', str(int(domain)))
    except (OSError, ValueError):
        return ''
    return hashlib.sha256(text.encode('utf-8')).hexdigest()


def file_fingerprint(path):
    try:
        with open(path, 'rb') as f:
            return hashlib.sha256(f.read()).hexdigest()
    except OSError:
        return ''


def loose(path):
    """그룹·다른 사용자가 읽거나 쓸 수 있는가(심볼릭 링크는 따라가지 않는다). 없으면 None."""
    try:
        mode = os.lstat(path).st_mode
    except OSError:
        return None
    if stat.S_ISLNK(mode):
        return False
    return bool(mode & (stat.S_IRWXG | stat.S_IRWXO))


def enclave_of(argv, env):
    """이 프로세스의 enclave: ROS_SECURITY_ENCLAVE_OVERRIDE가 있으면 그것, 아니면 명령줄의 --enclave(또는 -e) 값."""
    if env.get('ROS_SECURITY_ENCLAVE_OVERRIDE'):
        return env['ROS_SECURITY_ENCLAVE_OVERRIDE']
    for i, a in enumerate(argv):
        if a in ('--enclave', '-e') and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith('--enclave='):
            return a.split('=', 1)[1]
    return ''


def record_problem(path, tool, fingerprint):
    """점검 기록이 지금 거버넌스로 통과한 것이 아니면 그 이유, 맞으면 ''."""
    try:
        with open(path, encoding='utf-8') as f:
            record = json.load(f)
    except (OSError, ValueError):
        return f'{tool}을 통과한 기록이 없다'
    if record.get('result') != 'pass':
        return f'{tool} 기록이 통과가 아니다({record.get("result")})'
    if record.get('fingerprint') != fingerprint:
        return f'{tool}을 지금 거버넌스로 한 것이 아니다(지문이 다르다)'
    return ''


def evaluate(env, argv, workspace, check_record, control_record=None):
    """(상태, 이유 목록, 거버넌스 지문). env: 환경 변수, argv: 명령줄, check_record: Agent 평면 인증 점검 기록,
    control_record: 제어 평면 인증 점검 기록(주면 VERIFIED에 둘 다 필요하다)."""
    why = []
    if env.get('ROS_SECURITY_ENABLE', '').lower() != 'true':
        why.append('ROS_SECURITY_ENABLE이 true가 아니다(보안을 켜지 않았다)')
    if env.get('ROS_SECURITY_STRATEGY', '') != 'Enforce':
        why.append('ROS_SECURITY_STRATEGY가 Enforce가 아니다')
    enclave = enclave_of(argv, env)
    if enclave != ENCLAVE:
        why.append(f'enclave가 {ENCLAVE}가 아니다({enclave or "없음"})')
    keystore = env.get('ROS_SECURITY_KEYSTORE', '')
    fingerprint = ''
    if not keystore:
        why.append('키 저장소(ROS_SECURITY_KEYSTORE)가 없다')
    else:
        fingerprint = file_fingerprint(os.path.join(keystore, 'enclaves', 'governance.xml'))
        want = repo_fingerprint(workspace, env.get('ROS_DOMAIN_ID', '0'))
        if not fingerprint:
            why.append('키 저장소에 거버넌스가 없다')
        elif fingerprint != want:
            why.append('키 저장소의 거버넌스가 저장소의 원본과 다르다(security_setup.sh로 다시 만든다)')
        checks = [keystore, os.path.join(keystore, 'private'), os.path.join(keystore, 'enclaves')]
        if enclave:
            base = os.path.join(keystore, 'enclaves', enclave.strip('/'))
            checks += [base, os.path.join(base, 'key.pem')]
        for path in checks:
            if loose(path):
                why.append(f'{path}를 다른 사용자가 읽을 수 있다(chmod -R go-rwx)')
    if why:
        return NONE, why, fingerprint
    why = [record_problem(check_record, 'Agent 평면 인증 점검(scripts/check_auth.py)', fingerprint)]
    if control_record:
        why.append(record_problem(control_record, '제어 평면 인증 점검(scripts/check_control_auth.py)', fingerprint))
    why = [w for w in why if w]
    if why:
        return ENFORCED, why, fingerprint
    return VERIFIED, [], fingerprint


def effective_mode(requested, state):
    """요청한 Agent 모드와 인증 상태로 실제로 뜰 모드와 사유. ASSISTED는 VERIFIED일 때만."""
    if requested == 'ASSISTED' and state != VERIFIED:
        return 'ADVISORY', f'ASSISTED는 발신자 인증이 VERIFIED일 때만 받는다(지금 {state}): ADVISORY로 뜬다'
    return requested, ''
