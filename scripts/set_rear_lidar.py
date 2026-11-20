#!/usr/bin/env python3
"""로봇들의 후방 2D 라이다를 켜거나 끈다(robots/<id>/robot.yaml의 두 번째 lidar2d 항목).

사용: python3 scripts/set_rear_lidar.py on|off|status [robot_1 robot_2 ...]     (로봇을 안 주면 robot_1 robot_2)

끄면 로봇당 라이다가 전방 1개만 남는다(두 대 합쳐 2개). 로봇 모델에서도 빠지므로 가제보가 그리지 않는다.
Nav2 설정은 따로 고칠 필요가 없다: launch/nav2.launch.py가 robot.yaml을 보고 후방 관측원을 빼고 띄운다.
끄는 이유: WSL의 GPU 렌더링 드라이버가 라이다를 그릴 때마다 메모리를 흘린다(scripts/sim_fleet.sh의 라이다 주기 설명 참고).
주석을 보존하려고 YAML을 다시 쓰지 않고 해당 두 줄만 고친다.
"""
import os
import re
import sys

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
action = sys.argv[1] if len(sys.argv) > 1 else 'status'
robots = sys.argv[2:] or ['robot_1', 'robot_2']
if action not in ('on', 'off', 'status'):
    sys.exit(__doc__)
for robot in robots:
    path = os.path.join(WS, 'robots', robot, 'robot.yaml')
    lines = open(path, encoding='utf-8').read().split('\n')
    starts = [i for i, line in enumerate(lines) if re.match(r'\s*- model: hokuyo_ust', line)]
    if len(starts) < 2:
        print(f'{robot}: 2D 라이다 항목이 {len(starts)}개뿐이라 후방 라이다가 없다')
        continue
    state = None
    for i in range(starts[1] + 1, min(starts[1] + 6, len(lines))):
        m = re.match(r'(\s*)(urdf_enabled|launch_enabled): (true|false)', lines[i])
        if m:
            if action != 'status':
                lines[i] = f'{m.group(1)}{m.group(2)}: {"true" if action == "on" else "false"}'
            if m.group(2) == 'urdf_enabled':
                state = lines[i].strip().endswith('true')
    if action != 'status':
        open(path, 'w', encoding='utf-8').write('\n'.join(lines))
    print(f'{robot}: 후방 라이다 {"켜짐" if state else "꺼짐"} (라이다 {2 if state else 1}개)')
