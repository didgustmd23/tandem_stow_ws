"""발신자 인증 상태(auth_state) 단위 시험: NONE / ENFORCED / VERIFIED와 ASSISTED 관문."""
import json
import os

from ts_operations import auth_state as a

GOV = '<dds><domains><id>@DOMAIN@</id></domains></dds>\n'


def make(tmp_path, domain=77, mode=0o700, key_mode=0o600, governance=None):
    ws = tmp_path / 'ws'
    (ws / 'config' / 'security').mkdir(parents=True)
    (ws / 'config' / 'security' / 'governance.xml').write_text(GOV)
    ks = tmp_path / 'ks'
    enc = ks / 'enclaves' / 'tandem_stow' / 'task_manager'
    enc.mkdir(parents=True)
    (ks / 'private').mkdir()
    (ks / 'enclaves' / 'governance.xml').write_text(governance or GOV.replace('@DOMAIN@', str(domain)))
    (enc / 'key.pem').write_text('k')
    for p in (ks, ks / 'private', ks / 'enclaves', ks / 'enclaves' / 'tandem_stow', enc):
        os.chmod(p, mode)
    os.chmod(enc / 'key.pem', key_mode)
    env = dict(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_KEYSTORE=str(ks),
               ROS_DOMAIN_ID=str(domain))
    argv = ['task_manager', '--ros-args', '--enclave', '/tandem_stow/task_manager']
    return str(ws), env, argv, str(tmp_path / 'auth_check.json')


def test_none_without_security(tmp_path):
    ws, env, argv, rec = make(tmp_path)
    state, why, _ = a.evaluate({}, argv, ws, rec)
    assert state == a.NONE and any('ROS_SECURITY_ENABLE' in w for w in why)


def test_none_wrong_enclave_or_override(tmp_path):
    ws, env, argv, rec = make(tmp_path)
    state, why, _ = a.evaluate(env, ['x', '--ros-args', '--enclave', '/tandem_stow/agent_central'], ws, rec)
    assert state == a.NONE
    env2 = dict(env, ROS_SECURITY_ENCLAVE_OVERRIDE='/tandem_stow/task_manager')
    assert a.evaluate(env2, ['x'], ws, rec)[0] == a.ENFORCED


def test_none_governance_mismatch(tmp_path):
    ws, env, argv, rec = make(tmp_path, governance='<other/>')
    state, why, _ = a.evaluate(env, argv, ws, rec)
    assert state == a.NONE and any('원본과 다르다' in w for w in why)


def test_none_loose_permissions(tmp_path):
    ws, env, argv, rec = make(tmp_path, key_mode=0o644)
    state, why, _ = a.evaluate(env, argv, ws, rec)
    assert state == a.NONE and any('다른 사용자가 읽을 수 있다' in w for w in why)


def test_enforced_then_verified_with_matching_check_record(tmp_path):
    ws, env, argv, rec = make(tmp_path)
    state, why, fp = a.evaluate(env, argv, ws, rec)
    assert state == a.ENFORCED and fp == a.repo_fingerprint(ws, 77)
    with open(rec, 'w') as f:
        json.dump(dict(result='pass', fingerprint='other'), f)
    assert a.evaluate(env, argv, ws, rec)[0] == a.ENFORCED          # 다른 거버넌스로 한 점검
    with open(rec, 'w') as f:
        json.dump(dict(result='fail', fingerprint=fp), f)
    assert a.evaluate(env, argv, ws, rec)[0] == a.ENFORCED
    with open(rec, 'w') as f:
        json.dump(dict(result='pass', fingerprint=fp), f)
    assert a.evaluate(env, argv, ws, rec) == (a.VERIFIED, [], fp)


def test_verified_needs_control_plane_record_too(tmp_path):
    ws, env, argv, rec = make(tmp_path)
    fp = a.evaluate(env, argv, ws, rec)[2]
    with open(rec, 'w') as f:
        json.dump(dict(result='pass', fingerprint=fp), f)
    ctl = os.path.join(str(tmp_path), 'control.json')
    state, why = a.evaluate(env, argv, ws, rec, ctl)[:2]
    assert state == a.ENFORCED and any('제어 평면' in w for w in why)    # 제어 평면 점검 기록 없음
    with open(ctl, 'w') as f:
        json.dump(dict(result='pass', fingerprint='other'), f)
    assert a.evaluate(env, argv, ws, rec, ctl)[0] == a.ENFORCED
    with open(ctl, 'w') as f:
        json.dump(dict(result='pass', fingerprint=fp), f)
    assert a.evaluate(env, argv, ws, rec, ctl) == (a.VERIFIED, [], fp)


def test_assisted_gate():
    assert a.effective_mode('ASSISTED', a.VERIFIED) == ('ASSISTED', '')
    for state in (a.NONE, a.ENFORCED):
        mode, why = a.effective_mode('ASSISTED', state)
        assert mode == 'ADVISORY' and state in why
    assert a.effective_mode('ADVISORY', a.NONE) == ('ADVISORY', '')
