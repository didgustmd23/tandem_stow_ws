#!/usr/bin/env python3
"""가제보 창 설정 파일을 만든다: 창을 화면 가운데에 두고, 창고 전체가 보이는 시점으로 시작한다.

사용: make_gui_config.py <Clearpath 기본 gui.config> <출력 파일>
환경 변수 TS_SCREEN=가로x세로 로 화면 크기를 바꿀 수 있다(기본 2560x1392: 작업 표시줄을 뺀 영역).
"""
import os
import re
import sys

src, dst = sys.argv[1], sys.argv[2]
sw, sh = (int(v) for v in os.environ.get('TS_SCREEN', '2560x1392').split('x'))
width, height = min(1800, sw - 160), min(1000, sh - 120)
x, y = (sw - width) // 2, (sh - height) // 2
# 남서쪽 위에서 창고 중심을 내려다보는 시점(x y z roll pitch yaw)
CAMERA = '-15 -19 17 0 0.56 0.93'

text = open(src).read()
for tag, value in (('position_x', x), ('position_y', y), ('width', width), ('height', height)):
    text, n = re.subn(rf'<{tag}>[^<]*</{tag}>', f'<{tag}>{value}</{tag}>', text, count=1)
    if not n:
        sys.exit(f'{src}에 <{tag}> 항목이 없다')
if '<camera_pose>' in text:
    text = re.sub(r'<camera_pose>[^<]*</camera_pose>', f'<camera_pose>{CAMERA}</camera_pose>', text, count=1)
else:   # 3D View 플러그인에 시점 항목을 추가한다
    text = text.replace('<engine>ogre2</engine>', f'<engine>ogre2</engine>\n    <camera_pose>{CAMERA}</camera_pose>', 1)
open(dst, 'w').write(text)
print(f'[gui] 창 {width}x{height} 위치 ({x}, {y}), 시점 {CAMERA}')
