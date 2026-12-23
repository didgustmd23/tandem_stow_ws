#!/usr/bin/env python3
"""TandemStow 창고 월드와 임시 지도를 생성한다.

배치는 관제 화면 프로토타입의 창고를 실제 치수(m)로 옮긴 것이다.
  서쪽: 그룹별 입고 도크 2곳(컨베이어 + 작업대)   가운데: 보관 랙 블록, 그 사이가 통로 C-01
  동쪽: 목적지 보관 랙 A-01~A-04                   북쪽: 고층 보관 구역   남쪽: 출고 컨베이어

출력
  worlds/tandem_warehouse.sdf        가제보 월드
  maps/tandem_warehouse.{pgm,yaml}   월드 기하에서 직접 그린 임시 점유 지도(SLAM으로 만든 지도가 아님)
  worlds/tandem_warehouse.layout.yaml  등록 지점·정차 위치(다른 스크립트가 읽는다)

좌표: x 동쪽, y 북쪽, 원점은 통로 C-01 중앙. 모든 구조물은 축에 정렬된 상자다.
사용: python3 scripts/make_world.py
"""
import os
import random

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAME = 'tandem_warehouse'
LIDAR_Z = 0.45          # Husky 상판 위 2D 라이다의 대략적인 높이(지도 생성용)
rng = random.Random(7)

CARD = ['0.79 0.64 0.42', '0.85 0.73 0.54', '0.73 0.56 0.37', '0.88 0.79 0.63', '0.81 0.68 0.49', '0.91 0.89 0.86']
TOTE = ['0.18 0.44 0.82', '0.18 0.44 0.82', '0.23 0.56 0.88', '0.12 0.34 0.69']
C = dict(floor='0.93 0.93 0.92', wall='0.97 0.97 0.96', curb='0.82 0.84 0.86', teal='0.07 0.62 0.55',
         post='0.25 0.40 0.63', beam='0.88 0.54 0.16', deck='0.85 0.84 0.81', table='0.90 0.89 0.87',
         steel='0.55 0.57 0.60', dark='0.23 0.24 0.27', yellow='0.95 0.76 0.19', pink='0.98 0.85 0.87',
         green='0.18 0.65 0.44', gray='0.74 0.73 0.70', wood='0.71 0.54 0.33', orange='0.94 0.63 0.13',
         blue='0.23 0.49 0.88')

models = {}     # 모델 이름 -> [(종류, 크기, 중심, 색)]
occupied = []   # 지도용: (xmin, xmax, ymin, ymax)
visuals = {}    # 색 -> [(크기, 중심)]. 보이는 상자는 전부 메시 파일 하나로 합친다.
rack_specs = []  # 팔레트 랙 배치(Isaac 창고 생성기가 같은 자리에 실감 나는 랙을 다시 짓는다)


def box(model, size, pos, color, collide=True, visual=True):
    """축 정렬 상자 하나를 정적 모델에 추가한다. pos는 상자 중심."""
    models.setdefault(model, []).append((size, pos, color, collide, visual))
    if visual:
        key = color + (' 0.45' if model == 'markings' and color == C['green'] else ' 1')
        visuals.setdefault(key, []).append((size, pos))
    if collide and pos[2] - size[2] / 2 <= LIDAR_Z <= pos[2] + size[2] / 2:
        occupied.append((pos[0] - size[0] / 2, pos[0] + size[0] / 2, pos[1] - size[1] / 2, pos[1] + size[1] / 2))


def flat(model, sx, sy, x, y, color, z=0.003):
    box(model, (sx, sy, 0.004), (x, y, z), color, collide=False)


def outline(model, x, y, sx, sy, color):
    for dx, dy, w, h in ((0, -sy / 2, sx, .06), (0, sy / 2, sx, .06), (-sx / 2, 0, .06, sy), (sx / 2, 0, .06, sy)):
        flat(model, w, h, x + dx, y + dy, color)


def rack(model, cx, cy, length, levels, along_y=False, fill=0.85):
    """팔레트 랙. 충돌은 랙 전체 부피 상자 하나, 보이는 것은 기둥·빔·선반·상자.
    맨 아래 단은 빈틈없이 채워 라이다가 랙 면을 벽처럼 보게 한다."""
    depth, lh = 0.9, 0.78
    height = levels * lh + 0.12
    rack_specs.append(dict(model=model, center=[cx, cy], length=length, depth=depth, levels=levels,
                           along_y=along_y, height=round(height, 3)))

    def put(size, local, color, collide=False, visual=True):
        (sx, sy, sz), (lx, ly, lz) = size, local
        if along_y:
            sx, sy, lx, ly = sy, sx, ly, lx
        box(model, (sx, sy, sz), (cx + lx, cy + ly, lz), color, collide, visual)

    put((length, depth, height), (0, 0, height / 2), C['post'], collide=True, visual=False)
    n = max(1, round(length / 1.9))
    for i in range(n + 1):
        for d in (-depth / 2, depth / 2):
            put((.07, .07, height), (-length / 2 + i * length / n, d, height / 2), C['post'])
    for lv in range(levels + 1):
        z = 0.1 + lv * lh
        for d in (-depth / 2, depth / 2):
            put((length, .05, .07), (0, d, z), C['beam'])
        if lv:
            put((length, depth, .03), (0, 0, z + .03), C['deck'])
        if lv == levels and levels > 2:
            continue
        x = -length / 2 + 0.38
        while x < length / 2 - 0.3:
            if lv == 0 or rng.random() < fill:
                tote = rng.random() < 0.35
                s = 0.58 if lv == 0 else 0.42 + rng.random() * 0.16
                h = 0.5 if lv == 0 else 0.32 + rng.random() * 0.26
                base = 0.0 if lv == 0 else z + 0.05
                put((s, depth - 0.12 if lv == 0 else s + .1, h), (x, 0, base + h / 2),
                    rng.choice(TOTE if tote else CARD))
            x += 0.62 if lv == 0 else 0.68


# ── 건물 ─────────────────────────────────────────────────────────────
XW, XE, YS, YN = -12.7, 12.7, -7.7, 13.8
box('building', (XE - XW, YN - YS, 0.02), (0, (YS + YN) / 2, -0.012), C['floor'], collide=False)
box('building', (XE - XW, .2, 4.4), (0, YN - .1, 2.2), C['wall'])                 # 북벽(높음)
box('building', (.2, YN - YS, 4.4), (XE - .1, (YS + YN) / 2, 2.2), C['wall'])     # 동벽(높음)
box('building', (XE - XW, .2, 0.8), (0, YS + .1, 0.4), C['curb'])                 # 남벽(낮음: 안이 보이게)
# 서벽(낮음): 유입 컨베이어 지선이 들어오는 도크 2곳은 뚫어 둔다
DOCK_Y = {'team_1': -1.6, 'team_2': 3.3}
TABLE_Z = 0.50                                     # 작업대·벨트 윗면 높이(개발 초깃값)
FEED_START_Y = -7.0                                # 유입 벨트가 시작하는 남서쪽 끝
gaps = sorted((y - .55, y + .55) for y in DOCK_Y.values())
y0 = YS
for g0, g1 in gaps + [(YN, YN)]:
    if g0 - y0 > 0.01:
        box('building', (.2, g0 - y0, 0.8), (XW + .1, (y0 + g0) / 2, 0.4), C['curb'])
    y0 = g1
box('building', (XE - XW, .04, .4), (0, YN - .22, .2), C['teal'], collide=False)
box('building', (.04, YN - YS, .4), (XE - .22, (YS + YN) / 2, .2), C['teal'], collide=False)
for x in (-10, -5, 0, 5, 10):
    box('building', (.35, .3, 4.4), (x, YN - .35, 2.2), C['gray'])

# ── 가운데 보관 랙 블록과 통로 3개(각 폭 2.6 m) ───────────────────────
# 랙 두 묶음(y = ±1.75, ±2.70) 사이가 C-01, 그 북쪽 바깥이 C-02, 남쪽 바깥이 C-03이다.
# (처음에는 바깥에 랙 묶음이 하나씩 더 있어 통로가 C-01 하나뿐이었다. 그 묶음을 빼서 통로를 3개로 늘렸다.)
CORRIDOR_HALF = 1.3
CORRIDORS = {'C-01': 0.0, 'C-02': 4.45, 'C-03': -4.45}      # 통로 중심선의 y. 길이 방향은 x(-1.9 ~ 1.9)
for s in (1, -1):
    for y in (1.75, 2.70):
        rack('racks_center', 0, s * y, 3.8, 2, fill=0.8)
for cy in CORRIDORS.values():
    flat('markings', 3.8, 2 * CORRIDOR_HALF, 0, cy, C['green'])
    for s in (-1, 1):                                # 통로 입구 경고 줄무늬
        for k in range(8):
            flat('markings', .12, .28, s * 2.12, cy - 1.05 + k * .3, C['dark'] if k % 2 else C['yellow'])
for s in (-1, 1):
    x = 2.5
    while x < 8.3:                                   # 주행 차선 점선
        for y in (-CORRIDOR_HALF, CORRIDOR_HALF):
            flat('markings', .5, .07, s * x, y, C['yellow'])
        x += .9

# ── 북쪽 고층 보관 구역과 벽면 랙 ─────────────────────────────────────
for y in (11.9, 12.85):                              # 안쪽 줄(y = 8.9, 9.85)은 빼서 넓은 동서 통행로로 둔다
    for x in (-7.7, 0, 7.7):
        rack('racks_storage', x, y, 7.0, 4, fill=0.88)
rack('racks_storage', 11.75, 3.0, 19.6, 4, along_y=True, fill=0.88)
rack('racks_storage', 6.9, 6.85, 7.4, 4, fill=0.88)
rack('racks_storage', -5.2, 6.85, 6.6, 4, fill=0.85)

# ── 목적지 보관 랙 A-01~A-04(실제 배치 대상): 선반면에 충돌이 있다 ──────
SLOTS = {'rack_A-01': 4.5, 'rack_A-02': 1.5, 'rack_A-03': -1.5, 'rack_A-04': -4.2}
# 선반 윗면 높이. 2단은 조작 로봇이 정차 자세에서 위에서 내려놓을 수 있는 높이여야 한다. 처음 값 0.75에서는
# 선반 가운데 한 자리만 겨우 닿고 좌우 자리(팔 받침에서 0.64 m)는 닿지 않았다. 그래서 0.60으로 낮췄다.
SHELF_Z = (0.30, 0.60)
RACK_X = 9.45
DEST_PANEL_DX = 0.34            # 선반 중심에서 뒷판 중심까지
# 목적지 정차 자세(로봇은 동쪽 +x를 본다). 조작 로봇은 선반 정면에, 운송 로봇은 그 왼쪽(+y) 0.78 m 옆에
# 0.15 m 앞서서 선다(입고 도크와 같은 상대 배치). 조작 로봇의 팔 받침(차체 중심 + 0.20)에서 선반 앞쪽
# 0.10 m 안까지가 0.65 m로, 선반 2단에 위에서 놓을 수 있는 거리다. 운송 로봇 앞 범퍼와 선반 사이는 0.10 m.
DEST_PARK_X = {'manip': 8.30, 'transport': 8.45}
DEST_PARK_DY = 0.78
for name, y in SLOTS.items():
    for z in SHELF_Z:
        box('racks_dest', (.8, 1.1, .04), (RACK_X, y, z - .02), C['beam'])
    box('racks_dest', (.8, 1.1, .04), (RACK_X, y, 1.4), C['beam'])
    for dx in (-.375, .375):
        for dy in (-.525, .525):
            box('racks_dest', (.05, .05, 1.42), (RACK_X + dx, y + dy, .71), C['post'])
    # 뒷판: 라이다에 곧은 면으로 보이게 하고, 목적지 정밀 정차의 기준면으로 쓴다.
    # 뒤 기둥보다 앞(x = RACK_X + 0.34)에 둔다. 처음에는 기둥 뒤(+0.42)에 뒀는데, 그러면 뒷판의 양 끝이
    # 기둥에 가려 라이다가 끝(모서리)을 볼 수 없다.
    box('racks_dest', (.04, 1.1, 1.42), (RACK_X + DEST_PANEL_DX, y, .71), C['deck'])
y = -6.0
while y <= 6.2:
    flat('markings', .07, .45, 8.45, y, C['yellow'])
    y += .8

# ── 그룹별 입고 도크: 문틀 + 컨베이어 + 작업대 ─────────────────────────
# 정차 위치는 UR5e의 도달 범위(위에서 잡는 자세로 팔 받침에서 0.80 m 안)에 맞춘 값이다.
#   조작 로봇: 앞 범퍼가 작업대에서 0.10 m 떨어지게(차체 중심이 작업대 가장자리에서 0.62 m).
#   운송 로봇: 조작 로봇 바로 옆에 0.78 m 간격으로 나란히 선다(적재함이 팔에 닿도록).
TEAMS = {
    'team_1': dict(dock='IB-01', station='station_src_1', y=DOCK_Y['team_1'], color=C['orange'],
                   manip='robot_1', transport='robot_2', home_m=(-5.5, -1.6), home_t=(-5.5, -3.3),
                   park_m=(-8.53, -1.6), park_t=(-8.68, -2.38), slots=['rack_A-03', 'rack_A-04']),
    'team_2': dict(dock='IB-02', station='station_src_2', y=DOCK_Y['team_2'], color=C['blue'],
                   manip='robot_3', transport='robot_4', home_m=(-5.5, 3.3), home_t=(-5.5, 1.6),
                   park_m=(-8.53, 3.3), park_t=(-8.68, 2.52), slots=['rack_A-01', 'rack_A-02']),
}
TABLE_X, TABLE_LEN = -9.9, 1.2
for t in TEAMS.values():
    y = t['y']
    flat('markings', 3.2, 3.0, -9.2, y, C['pink'])
    box('docks', (TABLE_LEN, 2.2, TABLE_Z), (TABLE_X, y, TABLE_Z / 2), C['table'])
    box('docks', (2.0, .95, TABLE_Z), (-11.5, y, TABLE_Z / 2), C['steel'])            # 컨베이어 몸체
    x = -12.35
    while x < -10.6:
        box('docks', (.1, .86, .03), (x, y, TABLE_Z + .015), C['gray'], collide=False)  # 롤러
        x += .22
    for d in (-1.35, 1.35):
        box('docks', (.18, .18, 2.7), (-12.4, y + d, 1.35), t['color'])
    box('docks', (.18, 2.88, .22), (-12.4, y, 2.7), t['color'], collide=False)
    for px, py in (t['home_m'], t['home_t']):
        outline('markings', px, py, 1.5, 1.1, t['color'])
    for px, py in (t['park_m'], t['park_t']):
        outline('markings', px, py, 1.4, 1.0, C['gray'])

# ── 남쪽 출고 컨베이어, 팔레트, 충전소, 격리 구역 ─────────────────────
# 유입 컨베이어: 건물 밖 서쪽 벨트의 남쪽 끝에서 출발해 북쪽으로 → 도크별 지선으로 진입.
# (처음에는 남쪽 벽을 따라 긴 벨트를 두었으나 경로가 너무 길어 뺐다.)
# 벨트 윗면은 작업대와 같은 높이(TABLE_Z)다. 상자는 scripts/inbound_feeder.py가 이 경로로 옮긴다.
FEED_X = -13.6                                     # 건물 밖 서쪽 벨트 중심선
BELT_W = 0.7


def guard(x0, x1, y0, y1):
    """벨트 옆 파란 가드 한 토막(축 정렬 사각형, 보이기만 한다)."""
    box('conveyor', (abs(x1 - x0), abs(y1 - y0), .12), ((x0 + x1) / 2, (y0 + y1) / 2, TABLE_Z + .02), C['blue'],
        collide=False)


def belt(x0, x1, y0, y1, guards=True):
    """벨트 한 구간(축 정렬 사각형). 몸체는 충돌 상자, 윗면은 어두운 벨트, 양옆은 파란 가드.
    guards=False면 가드를 달지 않는다(지선이 붙는 벨트처럼 가드를 따로 그릴 때)."""
    cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, abs(x1 - x0), abs(y1 - y0)
    box('conveyor', (sx, sy, TABLE_Z - .04), (cx, cy, (TABLE_Z - .04) / 2), C['steel'])
    box('conveyor', (sx, sy, .04), (cx, cy, TABLE_Z - .02), C['dark'])
    if not guards:
        return
    if sx >= sy:
        for d in (-sy / 2 - .025, sy / 2 + .025):
            box('conveyor', (sx, .05, .12), (cx, cy + d, TABLE_Z + .02), C['blue'], collide=False)
    else:
        for d in (-sx / 2 - .025, sx / 2 + .025):
            box('conveyor', (.05, sy, .12), (cx + d, cy, TABLE_Z + .02), C['blue'], collide=False)


FEED_END_Y = max(DOCK_Y.values()) + BELT_W / 2
box('building', (1.9, FEED_END_Y - FEED_START_Y + 1.4, 0.02), (FEED_X + .05, (FEED_START_Y + FEED_END_Y) / 2, -0.012),
    C['floor'], collide=False)                                                               # 건물 밖 바닥
WX0, WX1, WY0, WY1 = FEED_X - BELT_W / 2, FEED_X + BELT_W / 2, FEED_START_Y - BELT_W / 2, FEED_END_Y
belt(WX0, WX1, WY0, WY1, guards=False)                                                       # 서쪽 벨트
for y in DOCK_Y.values():                                                                    # 도크 지선
    belt(WX1, -12.5, y - BELT_W / 2, y + BELT_W / 2)
# 서쪽 벨트의 가드: 바깥쪽(서)은 통으로, 안쪽(동)은 지선이 붙는 입구를 비워 벨트가 이어져 보이게 한다.
# 양 끝에는 막음 가드를 단다. (처음에는 안쪽 가드가 지선 입구를 가로질러 벨트가 끊겨 보였다.)
guard(WX0 - .05, WX0, WY0 - .05, WY1 + .05)
y0 = WY0 - .05
for y in sorted(DOCK_Y.values()):
    if y - BELT_W / 2 - y0 > 0.01:
        guard(WX1, WX1 + .05, y0, y - BELT_W / 2 - .05)      # 지선의 옆 가드(폭 0.05)가 닿는 곳까지
    y0 = y + BELT_W / 2 + .05
if WY1 + .05 - y0 > 0.01:
    guard(WX1, WX1 + .05, y0, WY1 + .05)
guard(WX0, WX1, WY0 - .05, WY0)                                                               # 남쪽 끝 막음
guard(WX0, WX1, WY1, WY1 + .05)                                                               # 북쪽 끝 막음
# 팔레트 더미: 통로 C-02의 동쪽 입구를 막지 않도록 벽면 랙 끝 옆에 둔다
box('decor', (1.1, .9, .12), (2.5, 6.85, .06), C['wood'])
for i in range(6):
    box('decor', (.46, .6, .44), (2.24 + (i % 2) * .52, 6.85, .34 + (i // 2) * .45), rng.choice(CARD), collide=i < 2)
flat('markings', 2.6, 1.0, -4.4, -5.9, C['gray'])                                   # 격리 구역
for y in (-5.6, 5.6):
    box('decor', (.3, .6, .9), (-11.9, y, .45), C['dark'])
    box('decor', (.06, .3, .12), (-11.73, y, .75), C['green'], collide=False)
    outline('markings', -10.6, y, 1.6, 1.2, C['green'])


# ── SDF 출력 ─────────────────────────────────────────────────────────
def geom(size):
    return f'<geometry><box><size>{size[0]:.3f} {size[1]:.3f} {size[2]:.3f}</size></box></geometry>'


def static_model(name, items):
    """충돌 상자만 담은 정적 모델. 보이는 형상은 합친 메시(warehouse_visual)가 맡는다."""
    out = [f'    <model name="{name}">\n      <static>true</static>\n      <link name="link">']
    for i, (size, pos, color, collide, visual) in enumerate(items):
        if collide:
            out.append(f'        <collision name="c{i}"><pose>{pos[0]:.3f} {pos[1]:.3f} {pos[2]:.3f} 0 0 0</pose>'
                       f'{geom(size)}</collision>')
    out.append('      </link>\n    </model>')
    return '\n'.join(out)


def write_mesh(path_obj):
    """보이는 상자 전부를 OBJ 하나로 쓴다(색마다 재질 1개).
    상자를 낱개 visual로 두면 1,400개가 넘어, 라이다 4개가 매 프레임 그리는 비용 때문에
    실시간 배율이 0.07까지 떨어졌다. 메시 하나로 합치면 그리기 호출이 색 개수만큼으로 준다."""
    quads = ((0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5))
    mtl, obj, base = [], [f'mtllib {NAME}.mtl', 'vn 0 0 -1', 'vn 0 0 1', 'vn 0 -1 0', 'vn 0 1 0', 'vn -1 0 0', 'vn 1 0 0'], 0
    for k, (key, boxes) in enumerate(visuals.items()):
        r, g, b, a = key.split()
        mtl.append(f'newmtl m{k}\nKa {r} {g} {b}\nKd {r} {g} {b}\nKs 0.05 0.05 0.05\nNs 10\nd {a}\n')
        obj.append(f'o part{k}\nusemtl m{k}')
        for size, pos in boxes:
            for i in range(8):
                obj.append('v ' + ' '.join(f'{pos[d] + (size[d] / 2 if i >> d & 1 else -size[d] / 2):.4f}' for d in range(3)))
            for n, q in enumerate(quads):
                a0, b0, c0, d0 = (base + v + 1 for v in q)
                obj.append(f'f {a0}//{n + 1} {b0}//{n + 1} {c0}//{n + 1}\nf {a0}//{n + 1} {c0}//{n + 1} {d0}//{n + 1}')
            base += 8
    os.makedirs(os.path.dirname(path_obj), exist_ok=True)
    open(path_obj, 'w').write('\n'.join(obj) + '\n')
    open(path_obj[:-4] + '.mtl', 'w').write('\n'.join(mtl))


PICK_X = TABLE_X + TABLE_LEN / 2 - 0.08     # 작업대 동쪽 가장자리에서 0.08 m 안쪽(팔 도달 범위 안)
sdf = f'''<?xml version="1.0"?>
<!-- scripts/make_world.py가 생성한 파일이다. 직접 고치지 말고 생성기를 고쳐 다시 만든다. -->
<sdf version="1.9">
  <world name="{NAME}">
    <physics type="ode">
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin name="gz::sim::systems::Physics" filename="libgz-sim-physics-system.so"/>
    <plugin name="gz::sim::systems::UserCommands" filename="libgz-sim-user-commands-system.so"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="libgz-sim-scene-broadcaster-system.so"/>
    <plugin name="gz::sim::systems::Sensors" filename="libgz-sim-sensors-system.so">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin name="gz::sim::systems::Imu" filename="libgz-sim-imu-system.so"/>
    <scene>
      <ambient>0.75 0.75 0.75 1</ambient>
      <background>0.91 0.93 0.94 1</background>
      <shadows>0</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>0</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>0.55 0.55 0.55 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>0.35 0.5 -1</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry></collision>
      </link>
    </model>
    <model name="warehouse_visual">
      <static>true</static>
      <link name="link">
        <visual name="visual"><geometry><mesh><uri>file://{WS}/worlds/meshes/{NAME}.obj</uri></mesh></geometry></visual>
      </link>
    </model>
{chr(10).join(static_model(n, items) for n, items in models.items() if any(it[3] for it in items))}
  </world>
</sdf>
'''
os.makedirs(os.path.join(WS, 'worlds'), exist_ok=True)
os.makedirs(os.path.join(WS, 'maps'), exist_ok=True)
with open(os.path.join(WS, 'worlds', NAME + '.sdf'), 'w') as f:
    f.write(sdf)
write_mesh(os.path.join(WS, 'worlds', 'meshes', NAME + '.obj'))

# ── 관제 화면용 형상: 가제보에 보이는 상자 전부를 색별로 묶어 JSON으로 낸다 ──
# 관제 화면(dashboard/index.html)이 이 파일로 창고를 그리므로 화면과 시뮬레이션의 모양이 항상 같다.
import json  # noqa: E402
with open(os.path.join(WS, 'worlds', NAME + '.scene.json'), 'w') as f:
    json.dump({'groups': [{'color': [float(v) for v in key.split()[:3]], 'opacity': float(key.split()[3]),
                           'boxes': [[round(v, 4) for v in (*size, *pos)] for size, pos in boxes]}
                          for key, boxes in visuals.items()]}, f, separators=(',', ':'))

# ── 부품 목록: Isaac 창고 생성기(isaac/build_warehouse.py)가 같은 좌표·충돌 형상으로 장면을 짓는다 ──
# 모델별 상자(크기, 중심, 색, 충돌 여부)와 랙 배치를 낸다. 건물 테두리도 함께 둔다.
with open(os.path.join(WS, 'worlds', NAME + '.parts.json'), 'w') as f:
    json.dump({'bounds': {'x': [XW, XE], 'y': [YS, YN]}, 'table_z': TABLE_Z, 'lidar_z': LIDAR_Z,
               'docks': {t['dock']: {'y': t['y'], 'team': n, 'color': [float(v) for v in t['color'].split()]}
                         for n, t in TEAMS.items()},
               'slots': SLOTS, 'rack_x': RACK_X, 'feed_x': FEED_X, 'corridors': CORRIDORS,
               'racks': rack_specs,
               'models': {m: [{'size': [round(v, 4) for v in s], 'pos': [round(v, 4) for v in p],
                               'color': [float(v) for v in c.split()], 'collide': col, 'visual': vis}
                              for s, p, c, col, vis in items] for m, items in models.items()}},
              f, separators=(',', ':'))

# ── 임시 지도: 라이다 높이에서 충돌 상자의 단면을 그린다 ───────────────
RES, MARGIN = 0.05, 0.5
ox, oy = XW - MARGIN, YS - MARGIN
w, h = int((XE - XW + 2 * MARGIN) / RES), int((YN - YS + 2 * MARGIN) / RES)
grid = bytearray([205]) * (w * h)                       # 건물 밖: 미확인
for j in range(h):
    yy = oy + (j + .5) * RES
    if YS <= yy <= YN:
        a, b = int((XW - ox) / RES), int((XE - ox) / RES)
        grid[(h - 1 - j) * w + a:(h - 1 - j) * w + b] = bytes([254]) * (b - a)
for x0, x1, y0, y1 in occupied:
    for j in range(max(0, int((y0 - oy) / RES)), min(h, int((y1 - oy) / RES) + 1)):
        a, b = max(0, int((x0 - ox) / RES)), min(w, int((x1 - ox) / RES) + 1)
        grid[(h - 1 - j) * w + a:(h - 1 - j) * w + b] = bytes(b - a)
with open(os.path.join(WS, 'maps', NAME + '.pgm'), 'wb') as f:
    f.write(f'P5\n{w} {h}\n255\n'.encode() + bytes(grid))
with open(os.path.join(WS, 'maps', NAME + '.yaml'), 'w') as f:
    f.write(f'# 월드 기하에서 직접 그린 임시 지도다. SLAM으로 작성·검증한 지도가 아니다.\n'
            f'image: {NAME}.pgm\nmode: trinary\nresolution: {RES}\norigin: [{ox:.3f}, {oy:.3f}, 0]\n'
            f'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')

# ── 배치 정보: 실행 스크립트와 이후 노드가 읽는다 ──────────────────────
lines = [f'# scripts/make_world.py가 생성. 좌표는 map 기준 m, 값은 개발 초깃값이다.',
         f'world: {NAME}', 'corridors:'] + [
             f'  {cid}: {{x_min: -1.9, x_max: 1.9, y: {cy}, half_width: {CORRIDOR_HALF}}}' for cid, cy in CORRIDORS.items()] + [
         f'table_top_z: {TABLE_Z}', f'pick_x: {PICK_X:.3f}', f'shelf_top_z: [{SHELF_Z[0]}, {SHELF_Z[1]}]',
         f'rack_x: {RACK_X}',
         f'inbound: {{start: [{FEED_X}, {FEED_START_Y}], feed_x: {FEED_X}, belt_top_z: {TABLE_Z}, box_size: 0.10, box_mass: 0.3}}',
         'slots:'] + [f'  {k}: {{y: {v}}}' for k, v in SLOTS.items()] + [
         # 등록 지점 관리(설계 7.12절, E-32). 다시 만들면 비활성 목록은 비고, 지도 확인 revision은 1로 돌아간다
         '# 등록 지점 관리(설계 7.12절, E-32). 지점 ID는 지우지 않는다: 쓰지 않을 지점은 inactive_locations에 넣는다(선반을 넣으면 그 자리 전부).',
         '# surveyed_maps: 이 좌표를 어느 지도의 몇 번째 revision에서 확인했나(maps/<이름>.info.yaml의 map_revision)',
         'inactive_locations: []', 'surveyed_maps: {tandem_warehouse_slam: 1, tandem_warehouse_isaac: 1}', 'teams:']
for name, t in TEAMS.items():
    lines += [f'  {name}:', f'    dock: {t["dock"]}', f'    station: {t["station"]}', f'    dock_y: {t["y"]}',
              f'    manipulator: {t["manip"]}', f'    transport: {t["transport"]}',
              f'    home: {{{t["manip"]}: [{t["home_m"][0]}, {t["home_m"][1]}, 3.1416], {t["transport"]}: [{t["home_t"][0]}, {t["home_t"][1]}, 3.1416]}}',
              f'    source_park: {{{t["manip"]}: [{t["park_m"][0]}, {t["park_m"][1]}, 3.1416], {t["transport"]}: [{t["park_t"][0]}, {t["park_t"][1]}, 3.1416]}}',
              # 정밀 정차의 기준선: 작업대의 로봇 쪽 수직면 양 끝점(전방 라이다에 직선으로 보인다)
              f'    dock_edge: [[{TABLE_X + TABLE_LEN / 2:.3f}, {t["y"] + 1.1:.3f}], [{TABLE_X + TABLE_LEN / 2:.3f}, {t["y"] - 1.1:.3f}]]',
              f'    slots: [{", ".join(t["slots"])}]',
              # 목적지: 슬롯별 정차 자세와 정밀 정차 기준선(선반 뒷판의 로봇 쪽 면 양 끝점)
              '    dest:'] + [
                  f'      {s}: {{park: {{{t["manip"]}: [{DEST_PARK_X["manip"]}, {SLOTS[s]}, 0.0], '
                  f'{t["transport"]}: [{DEST_PARK_X["transport"]}, {SLOTS[s] + DEST_PARK_DY:.2f}, 0.0]}}, '
                  f'edge: [[{RACK_X + DEST_PANEL_DX - .02:.3f}, {SLOTS[s] - .55:.3f}], [{RACK_X + DEST_PANEL_DX - .02:.3f}, {SLOTS[s] + .55:.3f}]]}}'
                  for s in t['slots']]
with open(os.path.join(WS, 'worlds', NAME + '.layout.yaml'), 'w') as f:
    f.write('\n'.join(lines) + '\n')

nvis = sum(1 for items in models.values() for it in items if it[4])
ncol = sum(1 for items in models.values() for it in items if it[3])
print(f'{NAME}: 정적 모델 {len(models)}개, 보이는 상자 {nvis}개, 충돌 상자 {ncol}개, 지도 {w}x{h} 칸')
