#!/usr/bin/env python3
"""발신자 인증 원본(config/security)으로 거버넌스·권한 XML을 만든다. 서명은 scripts/security_setup.sh가 한다.

  python3 scripts/security_render.py governance <도메인>                 # 표준 출력으로 governance.xml
  python3 scripts/security_render.py permissions <도메인> <enclave 이름>  # 표준 출력으로 그 enclave의 permissions.xml
  python3 scripts/security_render.py enclaves                            # enclave 이름 목록
  python3 scripts/security_render.py fingerprint <도메인>                # 원본으로 만든 거버넌스의 SHA-256

작업 관리는 fingerprint와 같은 방법으로 원본의 지문을 계산해 키 저장소의 거버넌스와 견준다(ts_operations/auth_state.py).
"""
import datetime
import hashlib
import os
import sys
from xml.sax.saxutils import escape

import yaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# 원본 폴더. TS_SECURITY_SRC로 바꿀 수 있다(시험용 키 저장소를 따로 만들 때)
SRC = os.environ.get('TS_SECURITY_SRC') or os.path.join(WS, 'config', 'security')
PREFIX = '/tandem_stow/'


def governance(domain):
    with open(os.path.join(SRC, 'governance.xml'), encoding='utf-8') as f:
        return f.read().replace('@DOMAIN@', str(int(domain)))


ROBOT = '@R@'


def table():
    """원본 권한 표. 이름에 @R@이 있는 enclave는 robots의 로봇마다 펼친다."""
    with open(os.path.join(SRC, 'permissions.yaml'), encoding='utf-8') as f:
        t = yaml.safe_load(f)
    expanded = {}
    for name, e in t['enclaves'].items():
        e = e or {}
        if ROBOT not in name:
            expanded[name] = e
            continue
        for r in t.get('robots', []):
            expanded[name.replace(ROBOT, r)] = {
                k: [s.replace(ROBOT, r) for s in v] for k, v in e.items()}
    t['enclaves'] = expanded
    return t


def dds_names(e):
    """enclave 항목 → (쓰기, 읽기) DDS 이름. 서비스·Action은 부르는 쪽·받는 쪽 모두 양방향을 허용한다."""
    pub, sub = list(e.get('publish') or []), list(e.get('subscribe') or [])
    both = []
    for s in e.get('services') or []:
        both += [f'rq/{s}Request', f'rr/{s}Reply']
    for a in e.get('actions') or []:
        both += [f'rq/{a}/_action/*', f'rr/{a}/_action/*', f'rt/{a}/_action/*']
    return pub + both, sub + both


def topics(items):
    return ''.join(f'            <topic>{escape(t)}</topic>\n' for t in items)


def permissions(domain, name, now=None):
    t = table()
    pub, sub = dds_names(t['enclaves'][name])
    now = now or datetime.datetime.now(datetime.timezone.utc).replace(microsecond=0)
    end = now + datetime.timedelta(days=int(t.get('validity_days', 365)))
    fmt = '%Y-%m-%dT%H:%M:%S'
    rule = ''
    if pub or sub:
        rule = (f'      <allow_rule>\n        <domains>\n          <id>{int(domain)}</id>\n        </domains>\n'
                + (f'        <publish>\n          <topics>\n{topics(pub)}          </topics>\n        </publish>\n'
                   if pub else '')
                + (f'        <subscribe>\n          <topics>\n{topics(sub)}          </topics>\n        </subscribe>\n'
                   if sub else '')
                + '      </allow_rule>\n')
    return ('<dds xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
            'xsi:noNamespaceSchemaLocation="http://www.omg.org/spec/DDS-SECURITY/20170901/omg_shared_ca_permissions.xsd">\n'
            '  <permissions>\n'
            f'    <grant name="{PREFIX}{name}">\n'
            f'      <subject_name>CN={PREFIX}{name}</subject_name>\n'
            f'      <validity>\n        <not_before>{now.strftime(fmt)}</not_before>\n'
            f'        <not_after>{end.strftime(fmt)}</not_after>\n      </validity>\n'
            f'{rule}      <default>DENY</default>\n    </grant>\n  </permissions>\n</dds>\n')


def fingerprint(domain):
    return hashlib.sha256(governance(domain).encode('utf-8')).hexdigest()


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    cmd = argv[0]
    if cmd == 'governance':
        sys.stdout.write(governance(argv[1]))
    elif cmd == 'permissions':
        sys.stdout.write(permissions(argv[1], argv[2]))
    elif cmd == 'enclaves':
        print('\n'.join(table()['enclaves']))
    elif cmd == 'fingerprint':
        print(fingerprint(argv[1]))
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
