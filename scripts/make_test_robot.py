#!/usr/bin/env python3
"""robot_2의 설정을 바탕으로 센서 일부만 남긴 시험용 로봇(robots/robot_t)을 만든다.

어느 센서가 문제를 일으키는지 좁힐 때 쓴다(예: 가제보 서버의 메모리가 어느 센서 때문에 느는가).
사용: scripts/make_test_robot.py [camera] [lidar] [imu] [beams] [tray]     — 적은 것만 남긴다. 아무것도 안 적으면 센서 없는 로봇.
      scripts/make_test_robot.py --remove                                 — 시험용 로봇을 지운다.
만든 로봇은 배치 파일에 시작 위치가 없으므로 띄울 때 위치를 준다:
      TS_POSE_robot_t="-5.5 -3.3 3.1416" scripts/measure_gz_memory.sh 이름표 robot_t
"""
import os
import re
import shutil
import sys

import yaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
src, dst = f'{WS}/robots/robot_2', f'{WS}/robots/robot_t'
shutil.rmtree(dst, ignore_errors=True)
if '--remove' in sys.argv:
    print('robot_t를 지웠다')
    sys.exit(0)
keep = set(sys.argv[1:])
os.makedirs(dst)
cfg = yaml.safe_load(open(f'{src}/robot.yaml'))
cfg['serial_number'] = 'a200-0009'
cfg['system']['ros2']['namespace'] = 'robot_t'
for kind, name in (('camera', 'camera'), ('lidar2d', 'lidar'), ('imu', 'imu')):
    if name not in keep:
        cfg['sensors'].pop(kind, None)
extras = cfg['platform'].get('extras', {})
if 'tray' in keep or 'beams' in keep:                # 적재함(과 자리별 감지 광선)
    t = open(f'{src}/tray.urdf.xacro', encoding='utf-8').read()
    if 'beams' not in keep:
        t = re.sub(r'\s*<xacro:load_beam index="\d" x="[^"]*"/>', '', t)
    t = t.replace('robot_2/sensors/load_beam', 'robot_t/sensors/load_beam')
    open(f'{dst}/tray.urdf.xacro', 'w', encoding='utf-8').write(t)
    extras['urdf'] = {'path': f'{dst}/tray.urdf.xacro'}
else:
    extras.pop('urdf', None)
    if not extras:
        cfg['platform'].pop('extras', None)
yaml.safe_dump(cfg, open(f'{dst}/robot.yaml', 'w'), sort_keys=False, allow_unicode=True)
print('robot_t:', ' '.join(sorted(keep)) or '센서 없음')
