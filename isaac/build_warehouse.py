"""TandemStow 창고를 Isaac Sim USD 장면으로 짓는다(사진 속 일반 물류센터 스타일).

작업 구역(입고 도크 IB-01·IB-02, 통로 C-01~03, 목적지 랙 A-01~A-04)은 가제보 월드와 좌표·충돌 형상이 같다.
scripts/make_world.py가 내는 worlds/tandem_warehouse.parts.json을 읽어
  - 충돌 상자는 그대로 보이지 않는 충돌체로 두고(Nav2 지도·정차 자세가 그대로 맞는다),
  - 보이는 모습만 실제 창고처럼 다시 짓는다(파란 트러스 천장, LED 조명 줄, 덕트, 대형 실링팬, 기둥 보호대,
    도크 셔터, 주황 빔 팔레트 랙, 에폭시 바닥과 테이프, 랩 감은 팔레트, 빨간 플라스틱 팔레트, 상자, 토트, 롤테이너,
    포장대, 컨베이어, 복층(메자닌)과 노란 난간·계단).
작업 구역 밖으로 건물을 넓혀 서쪽에 입고장(도크 셔터), 남쪽에 포장·출고장과 복층을 둔다.
상표·로고는 넣지 않는다. 형상은 모두 절차적으로 만들어 인터넷 에셋 없이도 지어진다.

사용(Windows, Isaac Sim 내장 파이썬):
  C:\\isaacsim\\python.bat isaac\\build_warehouse.py --parts <parts.json> --out <폴더\\tandem_warehouse.usd> [--render <폴더>]
--render를 주면 미리 정한 시점에서 RTX로 그린 PNG를 남긴다.
"""
import argparse
import json
import math
import os
import random

ap = argparse.ArgumentParser()
ap.add_argument('--parts', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--render', default='')
ap.add_argument('--views', default='', help='쉼표로 고른 시점 이름(비우면 모두)')
ap.add_argument('--res', default='1600x900')
ap.add_argument('--no-assets', action='store_true', help='NVIDIA 에셋 메시 대신 절차적 상자만 쓴다(인터넷 없이)')
ap.add_argument('--pt', type=int, default=0, help='미리보기를 경로 추적으로(값은 누적 표본 수, 0이면 RTX 실시간)')
ap.add_argument('--scene-out', default='', help='관제 화면용 장면 JSON을 이 경로에 쓴다(worlds/<world>.isaac_scene.json)')
ap.add_argument('--glb-out', default='',
                help='관제 화면용 메시·재질 장면(GLB)을 이 경로에 쓴다(worlds/<world>.isaac_scene.glb, isaac/scene_glb.py)')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

W, H = (int(v) for v in args.res.split('x'))
app = SimulationApp({'headless': True, 'width': W, 'height': H})

import carb  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

P = json.load(open(args.parts, encoding='utf-8'))
OUT = os.path.abspath(args.out).replace('\\', '/')
OUT_DIR = os.path.dirname(OUT)
TEX_DIR = os.path.join(OUT_DIR, 'textures')
os.makedirs(TEX_DIR, exist_ok=True)
rng = random.Random(11)

# ── 건물 치수 ─────────────────────────────────────────────────────────
OXW, OXE = P['bounds']['x']          # 작업 구역(가제보 월드의 건물)
OYS, OYN = P['bounds']['y']
BXW, BXE, BYS, BYN = -19.0, OXE, -15.0, OYN    # 실제 건물: 서쪽 입고장·남쪽 포장장을 붙인다
WALL_H, TRUSS_Z0, TRUSS_Z1, ROOF_Z = 10.4, 8.9, 10.1, 10.4
TABLE_Z = P['table_z']

# ── 장면 준비 ─────────────────────────────────────────────────────────
s0 = Usd.Stage.CreateNew(OUT)
UsdGeom.SetStageUpAxis(s0, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(s0, 1.0)
s0.SetDefaultPrim(s0.DefinePrim('/World', 'Xform'))
s0.GetRootLayer().Save()
del s0
omni.usd.get_context().open_stage(OUT)
for _ in range(5):
    app.update()
stage = omni.usd.get_context().get_stage()
for p in ('Looks', 'Proto', 'Building', 'Ceiling', 'Lights', 'Floor', 'Racks', 'Work', 'Props', 'Signs', 'Collision'):
    stage.DefinePrim(f'/World/{p}', 'Xform')

# ── 재질 ─────────────────────────────────────────────────────────────
MATS = {}


def mat(name, rgb, rough=0.6, metal=0.0, opacity=1.0, emit=None, tex=None):
    if name in MATS:
        return MATS[name]
    path = f'/World/Looks/{name}'
    m = UsdShade.Material.Define(stage, path)
    s = UsdShade.Shader.Define(stage, path + '/S')
    s.CreateIdAttr('UsdPreviewSurface')
    s.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
    s.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metal)
    if opacity < 1:
        s.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(opacity)
    if emit:
        s.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emit))
    if tex:
        st = UsdShade.Shader.Define(stage, path + '/st')
        st.CreateIdAttr('UsdPrimvarReader_float2')
        st.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        st.CreateOutput('result', Sdf.ValueTypeNames.Float2)
        t = UsdShade.Shader.Define(stage, path + '/T')
        t.CreateIdAttr('UsdUVTexture')
        t.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex)
        t.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), 'result')
        t.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
        s.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(t.ConnectableAPI(), 'rgb')
    else:
        s.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), 'surface')
    MATS[name] = m
    return m


M = dict(
    epoxy=mat('epoxy', (0.70, 0.71, 0.70), rough=0.22),
    concrete=mat('concrete', (0.55, 0.55, 0.53), rough=0.9),
    panel=mat('wall_panel', (0.86, 0.87, 0.88), rough=0.5, metal=0.2),
    rib=mat('wall_rib', (0.74, 0.75, 0.77), rough=0.5, metal=0.3),
    clere=mat('clerestory', (0.85, 0.9, 0.95), rough=0.3, emit=(0.55, 0.6, 0.65)),
    roof=mat('roof_deck', (0.80, 0.81, 0.82), rough=0.6, metal=0.3),
    truss=mat('truss_blue', (0.10, 0.30, 0.66), rough=0.45, metal=0.4),
    purlin=mat('purlin', (0.20, 0.42, 0.72), rough=0.45, metal=0.4),
    led=mat('led', (1, 1, 1), rough=0.3, emit=(9, 9, 8.6)),
    led_body=mat('led_body', (0.85, 0.86, 0.87), rough=0.4, metal=0.5),
    duct=mat('duct', (0.93, 0.93, 0.93), rough=0.35, metal=0.25),
    sprinkler=mat('sprinkler', (0.72, 0.08, 0.07), rough=0.5),
    fan=mat('fan_blade', (0.95, 0.72, 0.05), rough=0.4, metal=0.3),
    dark=mat('dark_metal', (0.12, 0.12, 0.13), rough=0.5, metal=0.6),
    column=mat('column', (0.62, 0.64, 0.67), rough=0.5, metal=0.4),
    guard=mat('column_guard', (0.96, 0.45, 0.05), rough=0.45),
    yellow=mat('safety_yellow', (0.97, 0.75, 0.04), rough=0.45),
    black=mat('safety_black', (0.05, 0.05, 0.05), rough=0.6),
    upright=mat('rack_upright', (0.13, 0.20, 0.34), rough=0.45, metal=0.4),
    beam=mat('rack_beam', (0.95, 0.42, 0.05), rough=0.4, metal=0.3),
    deck=mat('rack_deck', (0.60, 0.62, 0.64), rough=0.5, metal=0.6),
    shelf=mat('shelf_board', (0.78, 0.79, 0.80), rough=0.5, metal=0.4),
    wood=mat('pallet_wood', (0.66, 0.50, 0.32), rough=0.85),
    red_pallet=mat('pallet_red', (0.70, 0.07, 0.06), rough=0.55),
    blue_pallet=mat('pallet_blue', (0.07, 0.25, 0.60), rough=0.55),
    wrap=mat('stretch_wrap', (0.95, 0.96, 0.97), rough=0.12, opacity=0.38),
    tape=mat('box_tape', (0.80, 0.68, 0.48), rough=0.3),
    shutter=mat('shutter', (0.62, 0.66, 0.70), rough=0.45, metal=0.5),
    groove=mat('shutter_groove', (0.40, 0.43, 0.47), rough=0.5, metal=0.5),
    daylight=mat('daylight', (1, 1, 1), emit=(6, 6.3, 7)),
    belt=mat('belt_rubber', (0.07, 0.07, 0.08), rough=0.85),
    conv_blue=mat('conveyor_blue', (0.06, 0.30, 0.70), rough=0.35, metal=0.3),
    conv_frame=mat('conveyor_frame', (0.55, 0.58, 0.62), rough=0.4, metal=0.6),
    roller=mat('roller', (0.78, 0.80, 0.82), rough=0.25, metal=0.9),
    steel=mat('steel_table', (0.74, 0.75, 0.77), rough=0.3, metal=0.8),
    laminate=mat('laminate', (0.90, 0.89, 0.86), rough=0.4),
    grating=mat('grating', (0.35, 0.36, 0.38), rough=0.6, metal=0.6),
    screen=mat('screen', (0.15, 0.35, 0.55), rough=0.2, emit=(0.4, 0.8, 1.2)),
    charger_led=mat('charger_led', (0.2, 0.9, 0.4), emit=(0.6, 3, 1.2)),
    cage=mat('roll_cage', (0.70, 0.72, 0.74), rough=0.35, metal=0.85),
    jack=mat('pallet_jack', (0.85, 0.12, 0.08), rough=0.45, metal=0.3),
    cabinet=mat('cabinet_door', (0.30, 0.38, 0.50), rough=0.4, metal=0.3),
    motor=mat('motor_grey', (0.25, 0.32, 0.36), rough=0.4, metal=0.6),
    label_printer=mat('label_printer', (0.20, 0.21, 0.23), rough=0.5),
    mesh=mat('fence_mesh', (0.20, 0.21, 0.23), rough=0.5, metal=0.5),
    kick=mat('kick_plate', (0.48, 0.50, 0.53), rough=0.35, metal=0.7),
    zone_fill=mat('zone_fill', (0.60, 0.62, 0.64), rough=0.3),
    led_red=mat('led_red', (0.8, 0.05, 0.05), emit=(2.5, .1, .1)),
    led_amber=mat('led_amber', (0.9, 0.55, 0.05), rough=0.3),
    led_green=mat('led_green', (0.1, 0.7, 0.2), emit=(.2, 2.5, .5)),
)
CARTONS = [mat(f'carton{i}', c, rough=0.85) for i, c in enumerate(
    [(0.66, 0.49, 0.30), (0.72, 0.56, 0.36), (0.60, 0.44, 0.27), (0.76, 0.62, 0.43), (0.88, 0.86, 0.82)])]
TOTES = [mat('tote_blue', (0.08, 0.30, 0.70), rough=0.45), mat('tote_green', (0.10, 0.50, 0.25), rough=0.45),
         mat('tote_grey', (0.45, 0.47, 0.50), rough=0.45), mat('tote_yellow', (0.95, 0.70, 0.05), rough=0.45)]
TAPE = {'yellow': mat('tape_yellow', (0.98, 0.78, 0.05), rough=0.35), 'white': mat('tape_white', (0.92, 0.92, 0.9), rough=0.35),
        'green': mat('tape_green', (0.10, 0.55, 0.28), rough=0.35), 'blue': mat('tape_blue', (0.05, 0.32, 0.72), rough=0.35),
        'red': mat('tape_red', (0.80, 0.12, 0.10), rough=0.35), 'orange': mat('tape_orange', (0.96, 0.50, 0.05), rough=0.35),
        'walk': mat('walkway_green', (0.32, 0.58, 0.40), rough=0.3), 'zone': mat('zone_blue', (0.55, 0.66, 0.78), rough=0.3),
        'black': mat('tape_black', (0.06, 0.06, 0.06), rough=0.4), 'quarantine': mat('zone_red', (0.80, 0.42, 0.38), rough=0.3)}

# ── 형상 도우미 ───────────────────────────────────────────────────────
_n = [0]


def _name(prefix):
    _n[0] += 1
    return f'{prefix}{_n[0]}'


def bind(prim, m):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(m)


def xform(prim, pos, rot=None, scale=None):
    x = UsdGeom.Xformable(prim)
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if rot is not None:
        x.AddRotateXYZOp().Set(Gf.Vec3f(*rot))
    if scale is not None:
        x.AddScaleOp().Set(Gf.Vec3f(*scale))


def cube(parent, size, pos, m, rot=None, name='b'):
    """축 정렬 상자(pos는 중심). rot는 도(XYZ)."""
    c = UsdGeom.Cube.Define(stage, f'{parent}/{_name(name)}')
    c.CreateSizeAttr(1.0)
    c.CreateExtentAttr([(-.5, -.5, -.5), (.5, .5, .5)])
    xform(c.GetPrim(), pos, rot, size)
    bind(c.GetPrim(), m)
    return c


def cyl(parent, r, h, pos, m, axis='Z', rot=None, name='c'):
    c = UsdGeom.Cylinder.Define(stage, f'{parent}/{_name(name)}')
    c.CreateRadiusAttr(r)
    c.CreateHeightAttr(h)
    c.CreateAxisAttr(axis)
    c.CreateExtentAttr([(-r, -r, -h / 2), (r, r, h / 2)] if axis == 'Z' else
                       [(-h / 2, -r, -r), (h / 2, r, r)] if axis == 'X' else [(-r, -h / 2, -r), (r, h / 2, r)])
    xform(c.GetPrim(), pos, rot)
    bind(c.GetPrim(), m)
    return c


def flat(parent, sx, sy, x, y, m, z=0.003, rot=0):
    return cube(parent, (sx, sy, .004), (x, y, z), m, rot=(0, 0, rot) if rot else None, name='f')


def group(path):
    return stage.DefinePrim(path, 'Xform').GetPath().pathString


def collider(size, pos):
    """보이지 않는 충돌 상자(가제보 월드의 충돌 형상 그대로)."""
    c = UsdGeom.Cube.Define(stage, f'/World/Collision/{_name("k")}')
    c.CreateSizeAttr(1.0)
    c.CreateExtentAttr([(-.5, -.5, -.5), (.5, .5, .5)])
    xform(c.GetPrim(), pos, None, size)
    c.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())


# 프로토타입: 같은 물건을 여러 번 쓸 때 내부 참조 + 인스턴스로 놓는다(단위 크기, 바닥 중심이 원점)
def proto(name):
    p = stage.CreateClassPrim(f'/World/Proto/{name}')
    p.SetTypeName('Xform')
    return p.GetPath().pathString


# ── NVIDIA 에셋(Simple_Warehouse 조립 부품). 예제 창고와 같은 메시·PBR 텍스처를 우리 배치에 놓는다 ─────
USE_ASSETS = not args.no_assets
ASSET_BASE = ('https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/6.1/Isaac/'
              'Environments/Simple_Warehouse/Props/')
BBOX = {}


def asset_bbox(name):
    """에셋의 경계 상자(최소점, 크기). 처음 쓸 때 한 번 재 둔다."""
    if name not in BBOX:
        pr = stage.DefinePrim('/World/_probe', 'Xform')
        a = stage.DefinePrim('/World/_probe/a', 'Xform')
        a.GetReferences().AddReference(ASSET_BASE + name + '.usd')
        r = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]) \
            .ComputeWorldBound(pr).ComputeAlignedRange()
        BBOX[name] = (r.GetMin(), r.GetSize())
        stage.RemovePrim('/World/_probe')
        print(f'[asset] {name}: 크기 {tuple(round(v, 3) for v in r.GetSize())}', flush=True)
    return BBOX[name]


def asset(name, pos, size=None, yaw=0.0, parent='/World/Props', scale=None):
    """에셋 하나를 놓는다. pos는 바닥 중심, size를 주면 (회전 전) 그 크기에 맞게 늘린다(0이나 None인 축은 그대로)."""
    mn, sz = asset_bbox(name)
    if scale is None:
        scale = [size[i] / sz[i] if size and size[i] and sz[i] > 1e-6 else 1.0 for i in range(3)]
    o = stage.DefinePrim(f'{parent}/{_name(name)}', 'Xform')
    xform(o, pos, (0, 0, yaw) if yaw else None, scale)
    m = stage.DefinePrim(f'{o.GetPath()}/m', 'Xform')                  # 에셋 자체 변환은 건드리지 않고 한 층 위에서 옮긴다
    xform(m, (-(mn[0] + sz[0] / 2), -(mn[1] + sz[1] / 2), -mn[2]))
    a = stage.DefinePrim(f'{m.GetPath()}/a', 'Xform')
    a.GetReferences().AddReference(ASSET_BASE + name + '.usd')
    a.SetInstanceable(True)
    return o


BOXES = ['SM_CardBoxA_01', 'SM_CardBoxB_01', 'SM_CardBoxC_01', 'SM_CardBoxC_02', 'SM_CardBoxD_01', 'SM_CardBoxD_03',
         'SM_CardBoxD_04', 'SM_CardBoxD_05', 'SM_CardBoxA_02', 'SM_CardBoxB_02']


def inst(name, pos, scale=(1, 1, 1), yaw=0.0, parent='/World/Props'):
    if USE_ASSETS and name == 'pallet_wood':                          # 나무 팔레트는 에셋 메시로
        return asset('SM_PaletteA_01', pos, (1.1 * scale[0], 1.1 * scale[1], .15 * scale[2]), yaw, parent)
    p = stage.DefinePrim(f'{parent}/{_name(name)}', 'Xform')
    p.GetReferences().AddInternalReference(f'/World/Proto/{name}')
    p.SetInstanceable(True)
    xform(p, pos, (0, 0, yaw) if yaw else None, scale)
    return p


# 나무 팔레트 1.1 x 1.1 x 0.144(한국 표준 T11)
g = proto('pallet_wood')
for i in range(7):
    cube(g, (1.1, .1, .022), (0, -.5 + i * (1.0 / 6), .133), M['wood'])
for y in (-.5, 0, .5):
    cube(g, (1.1, .1, .1), (0, y, .072), M['wood'])
for x in (-.48, .48):
    cube(g, (.12, 1.1, .022), (x, 0, .011), M['wood'])
for name, m in (('pallet_red', M['red_pallet']), ('pallet_blue', M['blue_pallet'])):
    g = proto(name)                                   # 플라스틱 팔레트 1.1 x 1.1 x 0.15
    cube(g, (1.1, 1.1, .035), (0, 0, .1325), m)
    for x in (-.47, 0, .47):
        for y in (-.47, 0, .47):
            cube(g, (.16, .16, .1), (x, y, .065), m)
    for x in (-.47, 0, .47):
        cube(g, (.16, 1.1, .02), (x, 0, .01), m)
for i, m in enumerate(CARTONS):                        # 골판지 상자(단위 크기) + 위 테이프
    g = proto(f'carton{i}')
    cube(g, (1, 1, 1), (0, 0, .5), m)
    cube(g, (1.002, .12, .004), (0, 0, 1.0), M['tape'])
    cube(g, (.004, .12, .3), (.5, 0, .85), M['tape'])
    cube(g, (.004, .12, .3), (-.5, 0, .85), M['tape'])
# 랩 감은 적재물(단위 크기). RTX 실시간 렌더에서 UsdPreviewSurface 반투명이 불투명 회색으로 나와,
# 광택 있는 상자색 면 + 상자 이음선 + 위쪽 흰 필름으로 랩의 느낌을 낸다.
for i, base in enumerate([(0.70, 0.56, 0.38), (0.76, 0.64, 0.46), (0.86, 0.84, 0.80)]):
    g = proto(f'wrapped{i}')
    cube(g, (1.0, 1.0, 1.0), (0, 0, .5), mat(f'wrapped_load{i}', base, rough=0.14))
    for k in range(1, 4):
        cube(g, (1.004, 1.004, .006), (0, 0, k * .25), M['groove'])
    cube(g, (1.004, .006, 1.0), (0, 0, .5), M['groove'])
    cube(g, (.006, 1.004, 1.0), (0, 0, .5), M['groove'])
    cube(g, (1.01, 1.01, .02), (0, 0, 1.0), mat('wrap_film', (0.93, 0.94, 0.95), rough=0.08))
    cube(g, (1.01, 1.01, .25), (0, 0, .87), mat('wrap_film_band', (0.84, 0.85, 0.86), rough=0.06))
for i, m in enumerate(TOTES):                          # 토트(0.6 x 0.4 x 0.3, 위가 열린 통)
    g = proto(f'tote{i}')
    cube(g, (.6, .4, .02), (0, 0, .01), m)
    for d in (-1, 1):
        cube(g, (.6, .02, .3), (0, d * .19, .15), m)
        cube(g, (.02, .4, .3), (d * .29, 0, .15), m)
    cube(g, (.62, .42, .025), (0, 0, .29), m)          # 테두리 립
g = proto('roll_cage')                                 # 롤테이너 0.8 x 0.7 x 1.7
cube(g, (.8, .7, .05), (0, 0, .14), M['cage'])
for x, y in ((-.38, -.33), (.38, -.33), (-.38, .33), (.38, .33)):
    cyl(g, .045, .1, (x, y, .05), M['black'])
for x in (-.39, .39):
    for y in (-.34, .34):
        cube(g, (.025, .025, 1.55), (x, y, .92), M['cage'])
for k in range(1, 9):
    z = .16 + k * .18
    cube(g, (.8, .012, .012), (0, -.34, z), M['cage'])
    cube(g, (.8, .012, .012), (0, .34, z), M['cage'])
    cube(g, (.012, .7, .012), (-.39, 0, z), M['cage'])
for k in range(-4, 5):
    cube(g, (.008, .008, 1.55), (k * .09, -.34, .92), M['cage'])
    cube(g, (.008, .008, 1.55), (k * .09, .34, .92), M['cage'])


def carton(pos, size, yaw=0.0, parent='/World/Props'):
    if USE_ASSETS:                                                   # 골판지 상자는 에셋 10종 중에서 골라 크기를 맞춘다
        return asset(rng.choice(BOXES), pos, size, yaw, parent)
    return inst(f'carton{rng.randrange(len(CARTONS) - 1) if rng.random() < .88 else len(CARTONS) - 1}',
                pos, size, yaw, parent)


def carton_stack(cx, cy, z0, sx, sy, h, parent='/World/Props', layers=None):
    """팔레트 위 상자 쌓기(위에서 보면 2 x 2, 층마다 조금씩 어긋나게)."""
    layers = layers or max(1, int(h / .32))
    lh = h / layers
    for k in range(layers):
        for i in (-1, 1):
            for j in (-1, 1):
                if k == layers - 1 and rng.random() < .25:
                    continue
                bw, bd = sx / 2 - .02, sy / 2 - .02
                carton((cx + i * sx / 4 + rng.uniform(-.01, .01), cy + j * sy / 4 + rng.uniform(-.01, .01), z0 + k * lh),
                       (bw, bd, lh - .01), rng.uniform(-2, 2), parent)


def tote(pos, yaw=0.0, kind=None, parent='/World/Props'):
    return inst(f'tote{kind if kind is not None else rng.choice([0, 0, 0, 1, 2, 2])}', pos, (1, 1, 1), yaw, parent)


def pallet_load(cx, cy, z0, sx, sy, h, style=None, yaw=0.0, parent='/World/Props'):
    """팔레트 하나와 그 위 적재물. style: wrapped / cartons / totes / empty"""
    style = style or rng.choices(['wrapped', 'cartons', 'totes'], [3, 6, 1] if USE_ASSETS else [5, 4, 1])[0]
    inst('pallet_wood', (cx, cy, z0), (sx / 1.1, sy / 1.1, 1), yaw, parent)
    z = z0 + .144
    if style == 'wrapped':
        inst(f'wrapped{rng.choice([0, 0, 1, 1, 2])}', (cx, cy, z), (sx - .02, sy - .02, h), yaw, parent)
    elif style == 'cartons':
        carton_stack(cx, cy, z, sx - .04, sy - .04, h, parent)
    elif style == 'totes':
        for k in range(max(1, int(h / .3))):
            for i in (-1, 1):
                for j in (-1, 1):
                    tote((cx + i * .3 * (sx / 1.2), cy + j * .21 * (sy / .9), z + k * .3), 0, None, parent)


# ── 건물: 외벽(아래 콘크리트, 위 샌드위치 패널, 위쪽 채광창), 도크 셔터 ─────────
B = group('/World/Building')
DOOR_YS = [-12.5, -7.0, -1.5, 4.0, 9.5]       # 서쪽 외벽 도크 셔터 위치(도크 D-01~D-05)
OPEN_DOOR = -7.0                               # 열려 있는 문: 밖에서 유입 벨트가 들어온다
DOOR_W, DOOR_H = 3.0, 3.4


def wall_run(axis, c, a0, a1, inward, z0=0.0, z1=WALL_H):
    """axis 'x'면 x = c에 놓인 벽(y 방향으로 a0..a1), 'y'면 y = c(x 방향 a0..a1). inward는 실내 쪽 부호."""
    L, mid = a1 - a0, (a0 + a1) / 2

    def put(t, span, z_lo, z_hi, m, off=0.0):
        size = (t, span, z_hi - z_lo) if axis == 'x' else (span, t, z_hi - z_lo)
        pos = (c + off, mid, (z_lo + z_hi) / 2) if axis == 'x' else (mid, c + off, (z_lo + z_hi) / 2)
        cube(B, size, pos, m)

    if L <= 0.01:
        return
    # 벽은 절차 형상으로 둔다. 에셋 벽(SM_WallA/B)은 주황 페인트라 사진 속 흰 패널벽과 달랐다.
    bands = [(0, 1.2, M['concrete']), (1.2, 8.3, M['panel']), (8.3, 9.4, M['clere']), (9.4, WALL_H, M['panel'])]
    for lo, hi, m in bands:
        lo, hi = max(lo, z0), min(hi, z1)
        if hi > lo:
            put(.2, L, lo, hi, m)
    a = a0 + .5
    while a < a1 - .2 and z0 == 0:                 # 패널 세로 골
        size = (.03, .06, 7.0) if axis == 'x' else (.06, .03, 7.0)
        pos = (c + inward * .115, a, 4.75) if axis == 'x' else (a, c + inward * .115, 4.75)
        cube(B, size, pos, M['rib'])
        a += 1.0


wall_run('y', BYN - .1, BXW, BXE, -1)              # 북벽(가제보 북벽과 같은 자리)
wall_run('x', BXE - .1, BYS, BYN, -1)              # 동벽(가제보 동벽과 같은 자리)
wall_run('y', BYS + .1, BXW, BXE, 1)               # 남벽(포장장 바깥)
y0 = BYS
for dy in DOOR_YS:                                 # 서벽: 셔터 자리를 비우고, 문 위는 인방
    wall_run('x', BXW + .1, y0, dy - DOOR_W / 2, 1)
    wall_run('x', BXW + .1, dy - DOOR_W / 2, dy + DOOR_W / 2, 1, z0=DOOR_H)
    y0 = dy + DOOR_W / 2
wall_run('x', BXW + .1, y0, BYN, 1)

D = group('/World/Building/Docks')
for k, dy in enumerate(DOOR_YS):
    x = BXW + .2
    for d in (-1, 1):                              # 노란 문틀과 검정 도크 범퍼
        cube(D, (.18, .16, DOOR_H + .1), (x + .09, dy + d * (DOOR_W / 2 + .08), (DOOR_H + .1) / 2), M['yellow'])
        cube(D, (.14, .28, .38), (x + .07, dy + d * (DOOR_W / 2 - .3), .95), M['black'])
    cube(D, (.18, DOOR_W + .32, .16), (x + .09, dy, DOOR_H + .08), M['yellow'])
    if dy == OPEN_DOOR:                            # 열린 셔터: 위로 말린 통 + 밖의 밝은 하늘
        cyl(D, .28, DOOR_W, (x + .25, dy, DOOR_H - .2), M['shutter'], axis='Y')
        cube(D, (.05, DOOR_W + 2, DOOR_H + 2), (BXW - 3.0, dy, DOOR_H / 2), M['daylight'])
        cube(D, (3.0, DOOR_W + .4, .05), (BXW - 1.5, dy, -.02), M['concrete'])
    else:
        cube(D, (.06, DOOR_W, DOOR_H), (x - .05, dy, DOOR_H / 2), M['shutter'])
        z = .25
        while z < DOOR_H:
            cube(D, (.02, DOOR_W, .025), (x - .01, dy, z), M['groove'])
            z += .25
        cube(D, (.08, DOOR_W, .12), (x - .02, dy, .06), M['black'])       # 하단 고무
    cube(D, (1.8, DOOR_W - .2, .03), (x + .9, dy, .015), M['deck'])          # 도크 레벨러
    for j in range(10):                                                       # 레벨러 가장자리 경고 줄무늬
        cube(D, (.12, .3, .006), (x + 1.86, dy - DOOR_W / 2 + .25 + j * .3, .032), M['yellow'] if j % 2 else M['black'])

# 기둥(작업 구역 경계 바깥과 벽면)과 아래쪽 주황 보호대
COLUMNS = [(x, OYN - .35) for x in (-15.5, -10, -5, 0, 5, 10)] + \
          [(OXW - .2, y) for y in (-13.0, -9.6, 7.0, 10.5)] + [(x, OYS - .25) for x in (-9.0, -3.0, 3.0, 9.0)] + \
          [(-16.0, y) for y in (-5.5, 7.0)]
for cx, cy in COLUMNS:
    if USE_ASSETS:
        asset('SM_PillarA_9M', (cx, cy, 0), (.4, .4, TRUSS_Z1), 0.0, B)
        if cy < 13 and rng.random() < .5:                            # 기둥 옆 소화기(북벽 랙 쪽 기둥은 빼고)
            asset('SM_FireExtinguisher_02', (cx + .35, cy + .35, 0), None, 0.0, B)
    else:
        cube(B, (.35, .3, TRUSS_Z1), (cx, cy, TRUSS_Z1 / 2), M['column'])
    cube(B, (.55, .5, 1.1), (cx, cy, .55), M['guard'])
    for k in range(3):
        cube(B, (.56, .51, .08), (cx, cy, .25 + k * .35), M['black'])

# 작업 구역 서쪽·남쪽 경계: 가제보의 낮은 벽(0.8 m) 자리에 강철 하부판 + 노란 안전 난간
for it in P['models']['building']:
    sx, sy, sz = it['size']
    x, y, z = it['pos']
    if it['collide'] and abs(sz - 0.8) < 1e-3:
        # 하부 강판(0.45 m, 라이다 높이를 막음) + 위 철망 + 노란 기둥·손잡이 난간
        along_x = sx > sy
        L, th = (sx, sy) if along_x else (sy, sx)
        cube(B, (sx, sy, .45), (x, y, .225), M['kick'])
        cube(B, (sx + .01, sy + .01, .03), (x, y, .465), M['yellow'])
        k = -L / 2 + .05
        while k < L / 2:                                               # 철망(세로 철선)
            cube(B, (.008, th * .4, .62) if along_x else (th * .4, .008, .62),
                 (x + k, y, .79) if along_x else (x, y + k, .79), M['mesh'])
            k += .1
        for zz in (.62, .86, 1.08):                                    # 철망(가로 철선)
            cube(B, (sx, th * .4, .008) if along_x else (th * .4, sy, .008), (x, y, zz), M['mesh'])
        cube(B, (sx + .02, sy + .02, .05), (x, y, 1.13), M['yellow'])
        n = max(1, int(L / 1.5))
        for i in range(n + 1):
            t = -0.5 + i / n
            px, py = (x + t * sx, y) if along_x else (x, y + t * sy)
            cube(B, (.07, .07, 1.16), (px, py, .58), M['yellow'])
            cube(B, (.16, .16, .01), (px, py, .005), M['dark'])

# ── 천장: 파란 트러스, 도리, 지붕판, 덕트, 스프링클러, 대형 실링팬, LED 조명 줄 ─────
Cg = group('/World/Ceiling')
LX0, LX1 = BXW + .2, BXE - .2
cube(Cg, (BXE - BXW, BYN - BYS, .1), ((BXW + BXE) / 2, (BYS + BYN) / 2, ROOF_Z + .05), M['roof'])
for ty in (-12.5, -6.5, -0.5, 5.5, 11.5):
    cube(Cg, (LX1 - LX0, .16, .16), ((LX0 + LX1) / 2, ty, TRUSS_Z0), M['truss'])
    cube(Cg, (LX1 - LX0, .16, .16), ((LX0 + LX1) / 2, ty, TRUSS_Z1), M['truss'])
    step, h = 1.5, TRUSS_Z1 - TRUSS_Z0
    ang = math.degrees(math.atan2(h, step))
    x, k = LX0, 0
    while x < LX1 - .1:
        cube(Cg, (.08, .1, h), (x, ty, (TRUSS_Z0 + TRUSS_Z1) / 2), M['truss'])
        cube(Cg, (math.hypot(h, step), .07, .07), (x + step / 2, ty, (TRUSS_Z0 + TRUSS_Z1) / 2), M['truss'],
             rot=(0, -ang if k % 2 == 0 else ang, 0))
        x += step
        k += 1
x = LX0
while x < LX1:
    cube(Cg, (.1, BYN - BYS - .4, .14), (x, (BYS + BYN) / 2, TRUSS_Z1 + .15), M['purlin'])
    x += 2.0
for dy in (-9.5, 8.5):                                         # 원형 덕트
    cyl(Cg, .42, LX1 - LX0 - 1, ((LX0 + LX1) / 2, dy, 7.9), M['duct'], axis='X')
    x = LX0 + 2
    while x < LX1 - 1:
        cube(Cg, (.06, .06, TRUSS_Z0 - 8.3), (x, dy, (TRUSS_Z0 + 8.3) / 2), M['dark'])      # 행거
        cyl(Cg, .44, .06, (x, dy, 7.9), M['dark'], axis='X')                                # 이음 밴드
        x += 3.0
for dy in range(int(BYS) + 2, int(BYN), 3):                    # 스프링클러 배관
    cyl(Cg, .05, LX1 - LX0, ((LX0 + LX1) / 2, dy + .7, 9.6), M['sprinkler'], axis='X')
for fx, fy in ((-4.0, 8.5), (4.5, -3.0), (-15.8, -2.5), (-7.0, -11.5), (6.5, -11.0)):   # 대형 실링팬
    cyl(Cg, .05, TRUSS_Z0 - 7.6, (fx, fy, (TRUSS_Z0 + 7.6) / 2), M['dark'])
    cyl(Cg, .38, .35, (fx, fy, 7.5), M['dark'])
    a0 = rng.uniform(0, 60)
    for k in range(6):
        a = math.radians(a0 + k * 60)
        cube(Cg, (2.9, .26, .03), (fx + 1.75 * math.cos(a), fy + 1.75 * math.sin(a), 7.42), M['fan'],
             rot=(4, 0, math.degrees(a)))
Lg = group('/World/Lights')
for dy in [y + .5 for y in range(int(BYS) + 1, int(BYN), 3)]:   # LED 조명 줄(동서 방향)
    L = LX1 - LX0 - .6
    cube(Lg, (L, .16, .07), ((LX0 + LX1) / 2, dy, 8.55), M['led_body'])
    cube(Lg, (L, .1, .01), ((LX0 + LX1) / 2, dy, 8.51), M['led'])
    x = LX0 + 1.0
    while x < LX1:
        cube(Lg, (.01, .01, TRUSS_Z0 - 8.55), (x, dy, (TRUSS_Z0 + 8.55) / 2), M['dark'])
        x += 4.0
    lt = UsdLux.RectLight.Define(stage, f'{Lg}/{_name("rl")}')
    lt.CreateWidthAttr(L)
    lt.CreateHeightAttr(.25)
    lt.CreateIntensityAttr(9000)
    lt.CreateColorAttr(Gf.Vec3f(1.0, .98, .95))
    xform(lt.GetPrim(), ((LX0 + LX1) / 2, dy, 8.49))
dome = UsdLux.DomeLight.Define(stage, f'{Lg}/fill')
dome.CreateIntensityAttr(250)
dome.CreateColorAttr(Gf.Vec3f(.95, .97, 1.0))

# ── 바닥: 에폭시 + 테이프(가제보 표시를 실제 테이프 색으로 옮긴다) + 보행로 + 화살표 ──────
F = group('/World/Floor')
cube(F, (BXE - BXW, BYN - BYS, .1), ((BXE + BXW) / 2, (BYS + BYN) / 2, -.053), M['epoxy'])
collider((BXE - BXW + 4, BYN - BYS + 4, .1), ((BXE + BXW) / 2, (BYS + BYN) / 2, -.05))
try:                                                                 # 밝은 회색 에폭시 바닥 질감(얼룩·바퀴 자국·줄눈)을 만들어 깐다
    import numpy as np
    from PIL import Image, ImageFilter
    TILE = 4.0                                                       # 질감 한 장이 덮는 크기(m)
    N = 1024
    r = np.random.default_rng(3)
    base = np.full((N, N), 178.0)
    for s, a in ((256, 7.0), (64, 4.0), (16, 2.5)):                  # 큰 얼룩부터 잔무늬까지
        n = r.normal(0, 1, (N // s + 2, N // s + 2))
        im = Image.fromarray(((n - n.min()) / (n.max() - n.min()) * 255).astype(np.uint8)).resize((N, N), Image.BICUBIC)
        base += (np.asarray(im, float) / 255 - .5) * 2 * a
    for _ in range(40):                                              # 바퀴 자국(가는 어두운 줄)
        y0, x0, L = r.integers(0, N, 3)
        ang = r.uniform(0, math.pi)
        for t in range(int(L)):
            yy, xx = int(y0 + t * math.sin(ang)) % N, int(x0 + t * math.cos(ang)) % N
            base[yy, xx:xx + 3] -= r.uniform(3, 9)
    base[:, :3] -= 22                                                # 4 m마다 줄눈
    base[:3, :] -= 22
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(.8)).convert('RGB')
    img.save(os.path.join(TEX_DIR, 'floor_epoxy.png'))
    fm = mat('floor_epoxy_tex', (1, 1, 1), rough=0.28, tex='textures/floor_epoxy.png')
    UsdShade.Shader.Get(stage, '/World/Looks/floor_epoxy_tex/T').CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
    UsdShade.Shader.Get(stage, '/World/Looks/floor_epoxy_tex/T').CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
    mesh = UsdGeom.Mesh.Define(stage, f'{F}/epoxy_surface')
    pts = [(BXW, BYS, 0), (BXE, BYS, 0), (BXE, BYN, 0), (BXW, BYN, 0)]
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateExtentAttr([(BXW, BYS, 0), (BXE, BYN, 0)])
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(
        [(p[0] / TILE, p[1] / TILE) for p in pts])
    bind(mesh.GetPrim(), fm)
except Exception as e:  # noqa: BLE001
    print('[build] 바닥 질감 생략:', e)


def tape_for(rgb, size):
    r, g_, b = rgb
    if abs(r - .18) < .02 and abs(g_ - .65) < .02:              # 통로 바탕(초록)
        return TAPE['walk']
    if abs(r - .95) < .02 and abs(g_ - .76) < .02:
        return TAPE['yellow']
    if abs(r - .23) < .02 and abs(g_ - .24) < .02:
        return TAPE['black']
    if abs(r - .98) < .02:                                     # 도크 작업 구역(분홍) → 파란 구역
        return TAPE['zone']
    if abs(r - .74) < .02:                                     # 회색 → 흰 테이프 / 격리 구역은 붉은 바탕
        return TAPE['quarantine'] if size[0] > 2 else TAPE['white']
    if abs(r - .94) < .02:
        return TAPE['orange']
    if abs(r - .23) < .02 and abs(b - .88) < .02:
        return TAPE['blue']
    return TAPE['white']


for it in P['models']['markings']:
    sx, sy, _ = it['size']
    m = tape_for(it['color'], it['size'])
    if m is TAPE['zone']:                                          # 도크 작업 구역: 옅은 회색 바탕 + 노란 테두리 + 빗금
        x, y = it['pos'][0], it['pos'][1]
        cube(F, (sx, sy, .002), (x, y, .001), M['zone_fill'])
        for dx, dy, w, h in ((0, -sy / 2, sx, .08), (0, sy / 2, sx, .08), (-sx / 2, 0, .08, sy), (sx / 2, 0, .08, sy)):
            cube(F, (w, h, .002), (x + dx, y + dy, .003), TAPE['yellow'])
        for j in range(7):                                         # 동쪽(로봇 진입) 쪽 띠에 빗금
            cube(F, (.07, .45, .002), (x + sx / 2 - .25, y - sy / 2 + .3 + j * (sy - .6) / 6, .003), TAPE['yellow'],
                 rot=(0, 0, 45))
        continue
    z = .001 if m in (TAPE['walk'], TAPE['zone'], TAPE['quarantine']) else .003
    cube(F, (sx, sy, .002), (it['pos'][0], it['pos'][1], z), m)
for x0, x1, y0_, y1_ in ((-18.6, 12.3, -8.55, -7.95), (-12.4, -12.0, -7.4, 13.2)):     # 보행로(초록) + 흰 테두리
    cube(F, (x1 - x0, y1_ - y0_, .002), ((x0 + x1) / 2, (y0_ + y1_) / 2, .002), TAPE['green'])


def arrow(x, y, yaw, m=TAPE['white'], s=1.0):
    a = math.radians(yaw)
    cube(F, (1.0 * s, .16 * s, .002), (x - .25 * s * math.cos(a), y - .25 * s * math.sin(a), .004), m, rot=(0, 0, yaw))
    for d in (-1, 1):
        b = a + d * math.radians(140)
        cube(F, (.45 * s, .14 * s, .002), (x + .2 * s * math.cos(a) + .15 * s * math.cos(b),
                                          y + .2 * s * math.sin(a) + .15 * s * math.sin(b), .004), m,
             rot=(0, 0, math.degrees(b)))


for x in (-6.0, 5.0):
    arrow(x, -.65, 0)
    arrow(x, .65, 180)
arrow(-15.8, 0.0, 90, TAPE['yellow'])
for y in (-12.0, -10.0, 5.0, 9.0):                              # 입고장 적치 구획(노란 테이프)
    for x0, x1 in ((-17.8, -14.6),):
        for dx, dy, w, h in ((0, -.6, x1 - x0, .07), (0, .6, x1 - x0, .07), (-(x1 - x0) / 2, 0, .07, 1.2)):
            cube(F, (w, h, .002), ((x0 + x1) / 2 + dx, y + dy, .003), TAPE['yellow'])

# ── 충돌 형상: 가제보 월드의 충돌 상자 전부(보이지 않음) ─────────────────────
for model, items in P['models'].items():
    for it in items:
        if it['collide']:
            collider(it['size'], it['pos'])

# ── 팔레트 랙(가제보 랙과 같은 바닥 자리, 높이는 실제 창고처럼) ───────────────
R = group('/World/Racks')
AISLE = iter([f'B-{i:02d}' for i in range(1, 40)])
SIGNS = []        # (글자, 너비, 높이, 중심, 바라보는 방향, 바탕색, 글자색)


def pallet_rack(spec):
    cx, cy = spec['center']
    L, Dp, along = spec['length'], spec['depth'], spec['along_y']
    storage = spec['model'] == 'racks_storage'
    if storage:
        levels, pitch, bay = 5, 1.38, 2.7
    else:
        levels, pitch, bay = 4, 0.58, 1.9
    top = levels * pitch + (0.3 if storage else 0.2)
    gp = group(f'{R}/{_name("rack")}')

    def put(size, local, m, rot=None):
        (sx, sy, sz), (lx, ly, lz) = size, local
        if along:
            sx, sy, lx, ly = sy, sx, ly, lx
            if rot:
                rot = (rot[1], rot[0], rot[2])
        return cube(gp, (sx, sy, sz), (cx + lx, cy + ly, lz), m, rot)

    n = max(1, round(L / bay))
    for i in range(n + 1):                                            # 기둥 프레임(앞뒤 기둥 + 가새)
        lx = -L / 2 + i * L / n
        if USE_ASSETS:                                                # 에셋 랙 프레임(구멍 뚫린 기둥 + 가새), 깊이·높이에 맞춘다
            px, py = (cx + lx, cy) if not along else (cx, cy + lx)
            asset('SM_RackFrame_03', (px, py, 0), (.13, Dp + .04, top), 90.0 if along else 0.0, gp)
            continue
        for d in (-Dp / 2, Dp / 2):
            put((.08, .07, top), (lx, d, top / 2), M['upright'])
            put((.1, .12, .02), (lx, d, .01), M['dark'])
        z = .3
        while z < top - .3:
            put((.04, Dp, .04), (lx, 0, z), M['upright'])
            put((.03, math.hypot(Dp, .9), .03), (lx, 0, z + .45), M['upright'], rot=(math.degrees(math.atan2(.9, Dp)), 0, 0))
            z += .9
    # 랙 하단 보호판: 가제보 랙 충돌체(통짜 상자)의 바깥면과 같은 자리에 0.05~0.62 m 강판을 두른다.
    # 라이다(높이 약 0.41 m)가 랙 안쪽 짐까지 들여다보면 가제보로 만든 지도와 모양이 달라져 위치 추정이 틀어졌다.
    for d in (-1, 1):
        put((L, .02, .57), (0, d * (Dp / 2 - .01), .335), M['kick'])
        put((L + .01, .025, .06), (0, d * (Dp / 2 - .01), .65), M['yellow'])
        put((.02, Dp, .57), (d * (L / 2 - .01), 0, .335), M['kick'])
        put((.025, Dp + .01, .06), (d * (L / 2 - .01), 0, .65), M['yellow'])
    for lv in range(levels + 1):
        z = lv * pitch + (.08 if not storage else 0)
        if lv or not storage:
            for d in (-Dp / 2 + .02, Dp / 2 - .02):                   # 주황 빔
                put((L, .05, .12 if storage else .06), (0, d, z - .06), M['beam'])
            put((L - .02, Dp - .04, .015), (0, 0, z + .0075), M['deck'] if storage else M['shelf'])
        if storage and lv == levels:
            continue
        z0 = z + (.016 if lv or not storage else 0)
        if storage:
            for i in range(n):                                        # 칸마다 팔레트 2개
                for j in (-1, 1):
                    lx = -L / 2 + (i + .5) * L / n + j * L / n / 4
                    w = min(1.1, L / n / 2 - .12)
                    if lv and rng.random() < .12:
                        continue
                    h = (pitch - .35) * rng.uniform(.75, 1.0) if lv else rng.uniform(.85, 1.05)
                    px, py = (cx + lx, cy) if not along else (cx, cy + lx)
                    pallet_load(px, py, z0, *((w, Dp - .05) if not along else (Dp - .05, w)), h,
                                style=None if lv else rng.choice(['wrapped', 'cartons', 'wrapped']), parent=gp)
        else:                                                         # 중량 선반: 상자·토트(맨 아래는 빈틈없이)
            lx = -L / 2 + .3
            while lx < L / 2 - .25:
                if lv == 0 or rng.random() < .8:
                    px, py = (cx + lx, cy) if not along else (cx, cy + lx)
                    if lv and rng.random() < .4:
                        # 토트(0.6 x 0.4)는 90도 돌려 긴 쪽을 선반 깊이 쪽으로 둔다(칸 간격 0.55 m에 폭 0.4 m가 들어간다).
                        # 예전에는 한 칸에 두 개를 깊이 쪽으로 ±0.2 m 떨어뜨려 놓아 서로 0.2 m씩 파고들었고, 같은 높이의
                        # 테두리 윗면이 겹쳐 관제 화면에서 깜빡였다(2026-12-03). 한 칸에 하나만 가운데 둔다
                        tote((px, py, z0), 90, None, gp)
                        rng.choice([0, 0, 0, 1, 2, 2])                # 두 번째 토트 몫의 난수를 그대로 써서 이후 배치가 예전과 같게 한다
                    else:
                        h = .5 if lv == 0 else rng.uniform(.25, pitch - .15)
                        s = .56 if lv == 0 else rng.uniform(.35, .5)
                        carton((px, py, z0), (s, Dp - .1, h) if not along else (Dp - .1, s, h), rng.uniform(-3, 3), gp)
                lx += .6 if lv == 0 else .55
    label = next(AISLE)                                               # 통로 번호판(랙 끝, 위쪽)
    ex = -L / 2 - .06
    hz = min(top - .4, 3.2) if storage else top + .25
    if along:
        SIGNS.append((label, .9, .45, (cx, cy + ex, hz), '-y', (0.95, 0.42, 0.05), (1, 1, 1)))
    else:
        SIGNS.append((label, .9, .45, (cx + ex, cy, hz), '-x', (0.95, 0.42, 0.05), (1, 1, 1)))
        SIGNS.append((label, .9, .45, (cx - ex, cy, hz), '+x', (0.95, 0.42, 0.05), (1, 1, 1)))


for spec in P['racks']:
    pallet_rack(spec)

# ── 작업 구역 설비: 목적지 랙, 도크 작업대·컨베이어, 유입 벨트, 충전소 (형상은 가제보와 같은 상자) ──
Wk = group('/World/Work')


def color_mat(model, rgb):
    r, g_, b = rgb
    key = (round(r, 2), round(g_, 2), round(b, 2))
    table = {
        (0.25, 0.40, 0.63): M['upright'], (0.88, 0.54, 0.16): M['beam'], (0.85, 0.84, 0.81): M['grating'],
        (0.90, 0.89, 0.87): M['steel'], (0.55, 0.57, 0.60): M['conv_frame'], (0.74, 0.73, 0.70): M['roller'],
        (0.94, 0.63, 0.13): M['guard'], (0.23, 0.49, 0.88): M['conv_blue'], (0.23, 0.24, 0.27): M['belt'],
        (0.71, 0.54, 0.33): M['wood'], (0.18, 0.65, 0.44): M['charger_led'],
    }
    return table.get(key, M['laminate'])


for model in ('racks_dest', 'docks', 'conveyor'):
    gp = group(f'{Wk}/{model}')
    for it in P['models'][model]:
        m = color_mat(model, it['color'])
        if model == 'docks' and it['size'][2] >= 2.6:                # 입고 스캔 게이트 기둥: 팀 색 + 황흑 줄무늬 보호대
            (sx, sy, sz), (x, y, z) = it['size'], it['pos']
            cube(gp, it['size'], it['pos'], m)
            for k in range(7):
                cube(gp, (sx + .07, sy + .07, .15), (x, y, .075 + k * .15), M['yellow'] if k % 2 == 0 else M['black'])
            cube(gp, (sx + .2, sy + .2, .015), (x, y, .008), M['dark'])          # 앵커 바닥판
            continue
        if model == 'docks' and it['size'][2] < .3 and it['size'][1] > 2.5:  # 게이트 윗보: 스캐너 카메라·경광등
            (sx, sy, sz), (x, y, z) = it['size'], it['pos']
            cube(gp, it['size'], it['pos'], m)
            cube(gp, (.30, .55, .16), (x + .25, y, z - .2), M['dark'])            # 상부 바코드 스캐너 몸체
            cube(gp, (.22, .40, .01), (x + .25, y, z - .285), M['screen'])        # 스캐너 창
            cube(gp, (.05, .05, .2), (x + .1, y, z - .1), M['dark'])
            for k, cm in enumerate((M['led_red'], M['led_amber'], M['led_green'])):   # 경광등
                cyl(gp, .045, .08, (x, y + sy / 2 - .09, z + sz / 2 + .05 + .045 + (2 - k) * .085), cm)
            cyl(gp, .03, .05, (x, y + sy / 2 - .09, z + sz / 2 + .025), M['dark'])
            continue
        if model == 'docks' and abs(it['color'][0] - .90) < .01:   # 작업대: 아래 수납장(라이다 높이를 막음) + 위 조명 프레임
            (sx, sy, sz), (x, y, z) = it['size'], it['pos']
            fx = x + sx / 2                                        # 앞면(로봇 쪽)
            H0 = .56 if sz > .9 else sz - .04                      # 낮은 작업대(0.5 m)는 통째로 수납장
            open_bay = sz - H0 > .3
            cube(gp, (sx - .06, sy - .06, .07), (x, y, .035), M['black'])                 # 걸레받이
            cube(gp, (sx - .02, sy - .02, H0 - .07), (x, y, .07 + (H0 - .07) / 2), M['steel'])
            for d in (-1, 1):                                                         # 여닫이문 두 짝 + 손잡이
                cube(gp, (.01, sy / 2 - .05, H0 - .13), (fx - .005, y + d * sy / 4, .07 + (H0 - .07) / 2), M['cabinet'])
                cube(gp, (.025, .02, .16), (fx + .008, y + d * .07, H0 - .15), M['dark'])
            if open_bay:
                cube(gp, (sx - .02, sy - .02, .02), (x, y, H0 + .01), M['grating'])       # 아래 선반
                for lx in (-1, 1):                                                    # 다리
                    for ly in (-1, 1):
                        cube(gp, (.05, .05, sz - H0 - .04), (x + lx * (sx / 2 - .035), y + ly * (sy / 2 - .035),
                                                             H0 + (sz - H0 - .04) / 2), M['steel'])
                cube(gp, (.015, sy - .1, sz - H0 - .06), (x - sx / 2 + .02, y, H0 + (sz - H0) / 2), M['steel'])
                for oy, s_ in ((-.7, (.40, .30, .25)), (-.25, (.35, .30, .2)), (.55, (.45, .35, .25))):
                    carton((x + .1, y + oy, H0 + .02), s_, rng.uniform(-6, 6), gp)        # 선반 위 빈 상자·자재
            cube(gp, (sx, sy, .04), (x, y, sz - .02), M['laminate'])                      # 상판 + 테두리
            cube(gp, (sx + .012, sy + .012, .02), (x, y, sz - .05), M['steel'])
            # 모서리 노란 범퍼: 작업대 상자 안쪽 모서리에 앞면·옆면과 같은 면으로 단다. 앞면보다 3 cm 튀어나오게 달았을 때는
            # 정밀 정차가 라이다로 앞면 끝(모서리)을 재는데 범퍼가 그 끝을 가려, 기준선을 못 찾거나 옆 위치가 몇 cm 치우쳤다
            # (운송 로봇이 입고 도크에 서지 못함, 2026-12-03). 가제보 작업대는 범퍼 없는 상자다
            for d in (-1, 1):
                cube(gp, (.05, .05, sz - .1), (fx - .025, y + d * (sy / 2 - .025), (sz - .1) / 2 + .05), M['yellow'])
            bx = x - sx / 2 + .04                                                       # 위 조명 프레임(뒤쪽 모서리)
            for d in (-1, 1):
                cube(gp, (.04, .04, 1.05), (bx, y + d * (sy / 2 - .05), sz + .525), M['steel'])
            cube(gp, (.06, sy - .06, .05), (bx, y, sz + 1.05), M['steel'])
            cube(gp, (.05, sy - .3, .012), (bx + .03, y, sz + 1.02), M['led'])                # LED 작업등
            cube(gp, (.03, sy - .1, .015), (bx, y, sz + .55), M['steel'])                     # 공구 걸이 바
            ay = y + sy / 2 - .35                                                       # 모니터 팔 + 모니터 + 스캐너
            cube(gp, (.25, .03, .03), (bx + .12, ay, sz + .70), M['dark'])
            cube(gp, (.02, .42, .27), (bx + .26, ay, sz + .70), M['black'])
            cube(gp, (.004, .38, .23), (bx + .272, ay, sz + .70), M['screen'])
            cube(gp, (.06, .045, .14), (bx + .06, y - sy / 2 + .3, sz + .50), M['black'])
            cube(gp, (.24, .2, .18), (x - .25, y - sy / 2 + .2, sz + .09), M['label_printer'])  # 라벨 프린터
            cube(gp, (.12, .08, .01), (x - .13, y - sy / 2 + .2, sz + .13), M['laminate'])
            continue
        if model == 'docks' and abs(it['color'][0] - .55) < .01:   # 도크 롤러 컨베이어: 파란 채널 옆판 + 다리
            (sx, sy, sz), (x, y, z) = it['size'], it['pos']
            top = sz
            for d in (-1, 1):
                cube(gp, (sx, .05, .14), (x, y + d * (sy / 2 - .025), top - .04), M['conv_blue'])
            lx = x - sx / 2 + .12
            while lx < x + sx / 2:
                for d in (-1, 1):
                    cube(gp, (.05, .05, top - .11), (lx, y + d * (sy / 2 - .06), (top - .11) / 2), M['conv_frame'])
                    cube(gp, (.12, .1, .012), (lx, y + d * (sy / 2 - .06), .006), M['dark'])
                cube(gp, (.04, sy - .12, .04), (lx, y, .18), M['conv_frame'])
                cube(gp, (.04, sy - .12, .04), (lx, y, top - .16), M['conv_frame'])
                lx += .88
            cube(gp, (.28, .18, .18), (x + .2, y - sy / 2 - .1, top - .22), M['motor'])        # 구동 모터
            cyl(gp, .07, .16, (x + .2 + .18, y - sy / 2 - .1, top - .22), M['dark'], axis='X')
            for k in range(2):                                                         # 대기 중인 상자
                carton((x - sx / 2 + .35 + k * .55, y + rng.uniform(-.1, .1), top), (.42, .32, .26), rng.uniform(-6, 6), gp)
            continue
        if model == 'docks' and it['size'][0] < .15 and it['size'][2] < .05:   # 롤러: 원통 두 개씩(촘촘하게)
            x, y, z = it['pos']
            for dx in (0, .11):
                cyl(gp, .03, it['size'][1], (x + dx, y, z - .01), M['roller'], axis='Y')
            continue
        cube(gp, it['size'], it['pos'], m)
gp = group(f'{Wk}/feed_rollers')
for it in P['models']['conveyor']:                                 # 벨트 위 가로 줄(움직이는 벨트 느낌)
    sx, sy, sz = it['size']
    if abs(it['color'][0] - .23) < .02 and abs(it['color'][2] - .27) < .02:
        along_y = sy > sx
        L = sy if along_y else sx
        k = 0.0
        while k < L - .1:
            t = -L / 2 + .05 + k
            pos = (it['pos'][0], it['pos'][1] + t, it['pos'][2] + sz / 2 + .001) if along_y else \
                  (it['pos'][0] + t, it['pos'][1], it['pos'][2] + sz / 2 + .001)
            cube(gp, (sx - .04, .012, .002) if along_y else (.012, sy - .04, .002), pos, M['dark'])
            k += .4
for it in P['models']['decor']:
    sx, sy, sz = it['size']
    x, y, z = it['pos']
    if abs(it['color'][0] - .71) < .02:                            # 팔레트
        inst('pallet_wood', (x, y, 0), (sx / 1.1, sy / 1.1, 1))
    elif sz > .4 and sx < .5 and sy > .5 and abs(it['color'][0] - .23) < .02:   # 충전기 몸체
        cube(Wk, (sx, sy, sz), (x, y, z), M['laminate'])
        cube(Wk, (.02, sy - .08, .25), (x + sx / 2 + .005, y, z + .15), M['screen'])
        cube(Wk, (.06, .5, .05), (x + sx / 2 + .03, y, .05), M['black'])
    elif abs(it['color'][0] - .18) < .02:
        cube(Wk, (sx, sy, sz), (x, y, z), M['charger_led'])
    else:
        carton((x, y, z - sz / 2), (sx, sy, sz), rng.uniform(-3, 3))
for name, y in P['slots'].items():                                 # 목적지 랙 번호판
    SIGNS.append((name.replace('rack_', ''), .7, .32, (P['rack_x'] + .30, y, 1.62), '-x', (1, 1, 1), (0.1, 0.25, 0.6)))
for dock, d in P['docks'].items():                                 # 입고 도크 머리 간판
    c = tuple(d['color'])
    SIGNS.append((f'{dock} 입고', 1.6, .45, (-12.28, d['y'], 3.05), '+x', c, (1, 1, 1)))
for cid, cy in P['corridors'].items():                             # 통로 매달린 간판
    for sx_, face in ((-2.45, '-x'), (2.45, '+x')):
        SIGNS.append((cid, .9, .4, (sx_, cy, 3.3), face, (0.06, 0.45, 0.25), (1, 1, 1)))
        cyl(Wk, .01, TRUSS_Z0 - 3.5, (sx_, cy - .35, (TRUSS_Z0 + 3.5) / 2), M['dark'])
        cyl(Wk, .01, TRUSS_Z0 - 3.5, (sx_, cy + .35, (TRUSS_Z0 + 3.5) / 2), M['dark'])
for k, dy in enumerate(DOOR_YS):
    SIGNS.append((f'D-{k + 1:02d}', .9, .42, (BXW + .32, dy, DOOR_H + .45), '+x', (0.1, 0.1, 0.1), (0.98, 0.78, 0.05)))
SIGNS += [('입고장  INBOUND', 4.5, .9, (BXW + .32, 1.25, 6.4), '+x', (0.06, 0.30, 0.65), (1, 1, 1)),
          ('보관  STORAGE', 4.5, .9, (-3.0, BYN - .32, 7.4), '-y', (0.06, 0.30, 0.65), (1, 1, 1)),
          ('포장 · 출고  PACKING', 5.0, .9, (-8.0, BYS + .32, 6.4), '+y', (0.06, 0.30, 0.65), (1, 1, 1)),
          ('안전제일', 3.2, .8, (BXE - .32, -8.5, 5.0), '-x', (0.1, 0.5, 0.25), (1, 1, 1))]

# ── 서쪽 입고장: 밖에서 들어오는 유입 벨트, 적치 팔레트, 빨간 플라스틱 팔레트 더미, 핸드 파렛트 트럭 ─────
Pz = group('/World/Props/inbound')


def conveyor_run(gp, x0, x1, y0_, y1_, z0, z1=None, legs=True):
    """다리 달린 벨트 컨베이어(x 방향). z1을 주면 경사."""
    z1 = z0 if z1 is None else z1
    L = math.hypot(x1 - x0, z1 - z0)
    ang = -math.degrees(math.atan2(z1 - z0, x1 - x0))
    cx, cy, cz = (x0 + x1) / 2, (y0_ + y1_) / 2, (z0 + z1) / 2
    w = y1_ - y0_
    cube(gp, (L, w, .04), (cx, cy, cz - .02), M['belt'], rot=(0, ang, 0))
    cube(gp, (L, w - .06, .12), (cx, cy, cz - .1), M['conv_frame'], rot=(0, ang, 0))
    for d in (-1, 1):
        cube(gp, (L, .05, .16), (cx, cy + d * (w / 2 + .025), cz + .02), M['conv_blue'], rot=(0, ang, 0))
    if legs:
        k = .4
        while k < (x1 - x0) - .2:
            x = x0 + k
            z = z0 + (z1 - z0) * k / (x1 - x0)
            for d in (-1, 1):
                cube(gp, (.06, .06, z - .16), (x, cy + d * (w / 2 - .05), (z - .16) / 2), M['conv_frame'])
            k += 1.6


conveyor_run(Pz, BXW + 1.0, P['feed_x'] - .36, OPEN_DOOR - .35, OPEN_DOOR + .35, TABLE_Z)      # 열린 문 → 유입 벨트
for k in range(5):
    carton((BXW + 1.6 + k * .8, OPEN_DOOR + rng.uniform(-.08, .08), TABLE_Z), (.42, .34, .28), rng.uniform(-8, 8), Pz)
for y in (-12.0, -10.0, 5.0, 9.0):                                  # 적치 구획마다 팔레트 2~3개
    for x in (-17.2, -16.0, -14.9):
        if rng.random() < .85:
            pallet_load(x, y, 0, 1.0, 1.0, rng.uniform(1.0, 1.5), rng.choice(['wrapped', 'wrapped', 'cartons']), 90, Pz)
for x, y, n, kind in ((-17.6, -4.0, 12, 'pallet_red'), (-16.4, -4.0, 9, 'pallet_red'), (-17.6, 1.2, 7, 'pallet_blue'),
                      (-15.2, 11.6, 14, 'pallet_red'), (-14.0, 11.6, 10, 'pallet_wood')):
    for k in range(n):                                              # 빈 팔레트 더미
        inst(kind, (x, y, k * (.15 if kind != 'pallet_wood' else .144)), (1, 1, 1), rng.uniform(-2, 2), Pz)


def pallet_jack(x, y, yaw):
    gp = group(f'{Pz}/{_name("jack")}')
    a = math.radians(yaw)
    ca, sa = math.cos(a), math.sin(a)

    def P2(lx, ly):
        return x + lx * ca - ly * sa, y + lx * sa + ly * ca
    for ly in (-.27, .27):
        px, py = P2(.55, ly)
        cube(gp, (1.15, .16, .07), (px, py, .06), M['jack'], rot=(0, 0, yaw))
    px, py = P2(-.15, 0)
    cube(gp, (.3, .68, .35), (px, py, .25), M['jack'], rot=(0, 0, yaw))
    px, py = P2(-.42, 0)
    cube(gp, (.05, .05, 1.1), (px, py, .75), M['dark'], rot=(0, -18, yaw))
    px, py = P2(-.58, 0)
    cube(gp, (.05, .32, .05), (px, py, 1.28), M['black'], rot=(0, 0, yaw))


if USE_ASSETS:                                                       # 입고장 소품: 고깔, 드럼통, 플라스틱 상자
    for x, y in ((-14.6, -2.6), (-14.6, -0.4), (-14.6, 7.6)):
        asset('S_TrafficCone', (x, y, 0), None, 0.0, Pz)
    for k, (x, y) in enumerate(((-18.2, 12.9), (-17.5, 12.9), (-18.2, 12.2), (-16.8, 12.9))):
        asset('SM_BarelPlastic_A_01' if k % 2 else 'SM_BarelPlastic_C_01', (x, y, 0), None, rng.uniform(0, 90), Pz)
    for k in range(6):
        asset('SM_CratePlastic_A_04', (-17.9 + (k % 3) * .45, -5.4, (k // 3) * .23), None, 0.0, Pz)
pallet_jack(-16.3, -1.4, 0)
pallet_jack(-15.0, 7.0, 75)
for k in range(4):                                                  # 롤테이너 줄
    inst('roll_cage', (-17.9, 2.4 + k * .78, 0), (1, 1, 1), 90, Pz)

# ── 남쪽 포장·출고장: 컨베이어(바닥 + 경사), 포장대, 롤테이너, 출고 대기 팔레트, 복층(메자닌) ─────
Sz = group('/World/Props/packing')
LINE_Y = -12.3
conveyor_run(Sz, -17.5, -5.0, LINE_Y - .35, LINE_Y + .35, .85)
conveyor_run(Sz, -5.0, 2.2, LINE_Y - .35, LINE_Y + .35, .85, 3.65)
conveyor_run(Sz, 2.2, 5.5, LINE_Y - .35, LINE_Y + .35, 3.65, legs=False)
for k in range(9):
    x = -17.0 + k * 1.4
    carton((x, LINE_Y + rng.uniform(-.1, .1), .85), (rng.uniform(.3, .45), rng.uniform(.25, .35), rng.uniform(.18, .3)),
           rng.uniform(-10, 10), Sz)
for k in range(5):                                                  # 포장대(작업대 + 모니터 + 조명 + 상자)
    x = -16.5 + k * 2.4
    y = -11.15
    gp = group(f'{Sz}/{_name("pack")}')
    cube(gp, (1.8, .8, .04), (x, y, .86), M['laminate'])
    for dx in (-.85, .85):
        for dy in (-.35, .35):
            cube(gp, (.05, .05, .84), (x + dx, y + dy, .42), M['conv_frame'])
    cube(gp, (1.7, .7, .03), (x, y, .2), M['conv_frame'])
    for dx in (-.85, .85):
        cube(gp, (.05, .05, 1.2), (x + dx, y + .37, 1.48), M['conv_frame'])
    cube(gp, (1.8, .3, .03), (x, y + .25, 1.55), M['shelf'])
    cube(gp, (1.75, .06, .05), (x, y + .2, 2.05), M['led_body'])
    cube(gp, (1.6, .04, .01), (x, y + .2, 2.02), M['led'])
    cube(gp, (.5, .03, .32), (x - .45, y + .3, 1.2), M['dark'])
    cube(gp, (.46, .005, .28), (x - .45, y + .284, 1.2), M['screen'])
    for j in range(3):
        carton((x + .2 + j * .25, y + .25, 1.57), (.22, .2, .15), rng.uniform(-5, 5), gp)
    carton((x + .3, y - .1, .88), (.4, .3, .22), rng.uniform(-10, 10), gp)
    for j in range(2):
        tote((x - .4 + j * .7, y - .75, 0), 0, j, gp)
for k in range(9):                                                  # 롤테이너 줄(상자 적재)
    x = -17.5 + k * 1.0
    inst('roll_cage', (x, -9.4, 0), (1, 1, 1), 0, Sz)
    if k % 3 != 2:
        for j in range(rng.randint(2, 6)):
            carton((x + rng.uniform(-.15, .15), -9.4 + rng.uniform(-.12, .12), .17 + j * .26),
                   (rng.uniform(.4, .6), rng.uniform(.35, .5), .25), rng.uniform(-6, 6), Sz)
for x in (-6.5, -5.2, -3.9, -2.6):                                  # 출고 대기 팔레트(노란 구획)
    pallet_load(x, -9.3, 0, 1.1, 1.1, rng.uniform(1.1, 1.6), 'wrapped', 0, Sz)
    for dx, dy, w, h in ((0, -.65, 1.3, .07), (0, .65, 1.3, .07), (-.65, 0, .07, 1.3), (.65, 0, .07, 1.3)):
        cube(F, (w, h, .002), (x + dx, -9.3 + dy, .003), TAPE['yellow'])

MZ = group('/World/Props/mezzanine')                                 # 복층: x 2.5~12.4, y -14.8~-10.8, 바닥 3.5 m
MX0, MX1, MY0, MY1, MZH = 2.5, 12.4, -14.8, -10.8, 3.5
cube(MZ, (MX1 - MX0, MY1 - MY0, .2), ((MX0 + MX1) / 2, (MY0 + MY1) / 2, MZH - .1), M['grating'])
cube(MZ, (MX1 - MX0, .2, .35), ((MX0 + MX1) / 2, MY1 - .1, MZH - .3), M['truss'])
for x in (MX0 + .15, 5.8, 9.1, MX1 - .15):
    for y in (MY0 + .15, MY1 - .15):
        cube(MZ, (.2, .2, MZH - .2), (x, y, (MZH - .2) / 2), M['truss'])
        cube(MZ, (.4, .4, .8), (x, y, .4), M['guard'])
x = MX0 + 1.4                                                       # 북쪽 난간(경사 컨베이어 들어오는 자리 비움)
while x < MX1:
    cube(MZ, (.05, .05, 1.1), (x, MY1 - .05, MZH + .55), M['yellow'])
    x += 1.5
for z in (MZH + .55, MZH + 1.1):
    cube(MZ, (MX1 - MX0 - 1.4, .05, .05), ((MX0 + 1.4 + MX1) / 2, MY1 - .05, z), M['yellow'])
cube(MZ, (MX1 - MX0 - 1.4, .02, .15), ((MX0 + 1.4 + MX1) / 2, MY1 - .05, MZH + .075), M['yellow'])
# 서쪽 난간(경사 컨베이어 양옆)
for z in (MZH + .55, MZH + 1.1):
    cube(MZ, (.05, 1.2, .05), (MX0 + .03, MY1 - .7 - 1.5, z), M['yellow'])
    cube(MZ, (.05, 1.6, .05), (MX0 + .03, MY0 + .8, z), M['yellow'])
STEP_N, STEP_RUN = 18, .27                                          # 계단: 복층 북쪽 가장자리를 따라 동쪽으로 오른다
SX0 = MX1 - .9 - STEP_N * STEP_RUN
for k in range(STEP_N):
    cube(MZ, (STEP_RUN + .02, 1.0, .04), (SX0 + (k + .5) * STEP_RUN, MY1 + .55, (k + 1) * MZH / (STEP_N + 1)), M['grating'])
cube(MZ, (.9, 1.0, .2), (MX1 - .45, MY1 + .55, MZH - .1), M['grating'])
ang = math.degrees(math.atan2(MZH, STEP_N * STEP_RUN))
for d in (.05, 1.05):
    cube(MZ, (math.hypot(MZH, STEP_N * STEP_RUN), .05, .2), (SX0 + STEP_N * STEP_RUN / 2, MY1 + d, MZH / 2), M['yellow'],
         rot=(0, -ang, 0))
    cube(MZ, (math.hypot(MZH, STEP_N * STEP_RUN), .05, .05), (SX0 + STEP_N * STEP_RUN / 2, MY1 + d, MZH / 2 + 1.0),
         M['yellow'], rot=(0, -ang, 0))
for row_y in (-14.3, -13.1):                                        # 복층 위 토트 선반 줄
    for k in range(4):
        x = 6.0 + k * 1.6
        for lv in range(4):
            z = MZH + .05 + lv * .5
            cube(MZ, (1.5, .55, .03), (x, row_y, z), M['shelf'])
            if lv < 3:
                for j in (-.45, .2):
                    if rng.random() < .85:
                        tote((x + j + .12, row_y, z + .015), 0, rng.choice([0, 1, 2, 3]), MZ)
        for dx in (-.75, .75):
            for dy in (-.27, .27):
                cube(MZ, (.04, .04, 1.65), (x + dx, row_y + dy, MZH + .82), M['upright'])
for x in (4.0, 5.6):                                                # 복층 아래: 플라스틱 팔레트 더미
    for k in range(8):
        inst('pallet_red' if x < 5 else 'pallet_blue', (x, -13.6, k * .15), (1, 1, 1), 0, Sz)

# ── 간판(글자 그림을 만들어 붙인다) ───────────────────────────────────────
try:
    from PIL import Image, ImageDraw, ImageFont
    FONT = 'C:/Windows/Fonts/malgunbd.ttf'
    HAVE_PIL = True
except Exception as e:  # noqa: BLE001
    print('[build] PIL 없음, 간판 글자 생략:', e)
    HAVE_PIL = False


def sign_texture(text, w, h, bg, fg):
    fn = f'sign_{len(SIGN_FILES):03d}.png'
    SIGN_FILES.append(fn)
    path = os.path.join(TEX_DIR, fn)
    px = 128
    im = Image.new('RGB', (int(w * px * 2), int(h * px * 2)), tuple(int(c * 255) for c in bg))
    d = ImageDraw.Draw(im)
    size = int(im.size[1] * .62)
    font = ImageFont.truetype(FONT, size)
    while d.textlength(text, font=font) > im.size[0] * .9 and size > 8:
        size -= 4
        font = ImageFont.truetype(FONT, size)
    d.text((im.size[0] / 2, im.size[1] / 2), text, font=font, fill=tuple(int(c * 255) for c in fg), anchor='mm')
    d.rectangle([2, 2, im.size[0] - 3, im.size[1] - 3], outline=tuple(int(c * 255) for c in fg), width=4)
    im.save(path)
    return 'textures/' + fn


SIGN_FILES = []
YAW = {'-y': 0, '+x': 90, '+y': 180, '-x': -90}
Sg = group('/World/Signs')
for text, w, h, (x, y, z), face, bg, fg in SIGNS:
    path = f'{Sg}/{_name("sign")}'
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([(-w / 2, 0, -h / 2), (w / 2, 0, -h / 2), (w / 2, 0, h / 2), (-w / 2, 0, h / 2)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateExtentAttr([(-w / 2, 0, -h / 2), (w / 2, 0, h / 2)])
    mesh.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    a = math.radians(YAW[face])
    off = (-.012 * -math.sin(a), -.012 * math.cos(a))               # 판 앞쪽으로 살짝
    xform(mesh.GetPrim(), (x + off[0], y + off[1], z), (0, 0, YAW[face]))
    if HAVE_PIL:
        tex = sign_texture(text, w, h, bg, fg)
        bind(mesh.GetPrim(), mat(f'sign_{_n[0]}', bg, rough=.5, tex=tex))
    else:
        bind(mesh.GetPrim(), mat(f'sign_{_n[0]}', bg, rough=.5))
    nx, ny = -math.sin(a), math.cos(a)                              # 간판 뒤판
    cube(Sg, (w + .06, .03, h + .06) if face in ('-y', '+y') else (.03, w + .06, h + .06),
         (x + nx * .01, y + ny * .01, z), M['dark'])

# ── 물리 장면 ────────────────────────────────────────────────────────
scene = UsdPhysics.Scene.Define(stage, '/World/physicsScene')
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
# 바닥 충돌(가제보의 ground_plane 자리). 윗면이 z=0이 되게 두꺼운 상자로 둔다. 에폭시 바닥에 맞는 마찰(고무 바퀴 기준)
ground = UsdGeom.Cube.Define(stage, '/World/Collision/ground')
ground.CreateSizeAttr(1.0)
xform(ground.GetPrim(), ((BXW + BXE) / 2, (BYS + BYN) / 2, -.25), None, (BXE - BXW + 20, BYN - BYS + 20, .5))
ground.CreatePurposeAttr(UsdGeom.Tokens.guide)
UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
gmat = UsdShade.Material.Define(stage, '/World/Looks/ground_physics')
gm = UsdPhysics.MaterialAPI.Apply(gmat.GetPrim())
gm.CreateStaticFrictionAttr(0.9)
gm.CreateDynamicFrictionAttr(0.8)
gm.CreateRestitutionAttr(0.0)
UsdShade.MaterialBindingAPI.Apply(ground.GetPrim()).Bind(gmat, UsdShade.Tokens.weakerThanDescendants, 'physics')

stage.GetRootLayer().Save()


# ── 관제 화면용 장면(JSON) ────────────────────────────────────────────
# 관제 화면(dashboard/index.html)은 가제보 월드와 같은 형식(색별 상자 묶음, worlds/<world>.scene.json)을 그린다.
# 이 장면의 보이는 부품을 상자로 내보내 관제 화면도 Isaac 창고와 같은 모습이 되게 한다. 천장·조명·간판·충돌체는 빼고,
# 위에서 내려다보는 화면이 가리지 않도록 높이를 SCENE_ZMAX에서 자른다. 기울어진 부재(가새 등)는 뺀다.
SCENE_ZMAX = 4.0
INST_RGB = {'SM_CardBox': (0.66, 0.50, 0.32), 'SM_Palette': (0.13, 0.17, 0.26), 'SM_RackFrame': (0.42, 0.44, 0.47),
            'SM_Pillar': (0.62, 0.64, 0.67), 'SM_FireExt': (0.80, 0.08, 0.06), 'S_TrafficCone': (0.95, 0.45, 0.05),
            'SM_Barel': (0.10, 0.30, 0.70), 'SM_CratePlastic': (0.10, 0.32, 0.72), 'pallet_red': (0.70, 0.07, 0.06),
            'pallet_blue': (0.07, 0.25, 0.60), 'pallet_wood': (0.66, 0.50, 0.32), 'roll_cage': (0.70, 0.72, 0.74),
            'carton': (0.68, 0.52, 0.34), 'wrapped': (0.76, 0.66, 0.50), 'tote': (0.10, 0.32, 0.70)}
FRAME_KEYS = ('SM_RackFrame', 'roll_cage')                 # 속이 빈 틀 에셋: 기둥과 테두리로만 그린다


def prim_rgb(p):
    """묶인 재질의 바탕색(텍스처 재질은 평균에 가까운 값)."""
    m, _ = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
    if not m:
        return None
    if m.GetPath().name.startswith('floor_epoxy'):
        return (0.72, 0.72, 0.71)
    s = UsdShade.Shader.Get(stage, m.GetPath().AppendChild('S'))
    v = s.GetInput('diffuseColor').Get() if s and s.GetInput('diffuseColor') else None
    return tuple(float(c) for c in v) if v is not None else None


def export_scene(path):
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    groups = {}
    skip = ('/World/Ceiling', '/World/Lights', '/World/Signs', '/World/Collision', '/World/Proto', '/World/Looks',
            '/World/ROSGraph', '/World/Render')
    it = iter(Usd.PrimRange(stage.GetPrimAtPath('/World'), Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)
                            if False else Usd.PrimDefaultPredicate))
    for p in it:
        ps = p.GetPath().pathString
        if ps.startswith(skip):
            it.PruneChildren()
            continue
        rgb = None
        frame = False
        if p.IsInstance():                                          # 에셋·프로토 인스턴스: 통째로 상자 하나
            src = p.GetParent().GetParent().GetName() if p.GetName() == 'a' else p.GetName()
            rgb = next((c for k, c in INST_RGB.items() if src.startswith(k) or
                        (p.GetPrototype() and p.GetPrototype().GetName().startswith(k))), None)
            if rgb is None:
                for spec in p.GetPrimStack():
                    for r in spec.referenceList.prependedItems:
                        key = (r.primPath.name if r.primPath else '') or r.assetPath.rsplit('/', 1)[-1]
                        rgb = rgb or next((c for k, c in INST_RGB.items() if key.startswith(k)), None)
                        frame = frame or key.startswith(FRAME_KEYS)
            frame = frame or src.startswith(FRAME_KEYS)
            it.PruneChildren()
        elif p.IsA(UsdGeom.Cube):            # 에폭시 바닥면(epoxy_surface)은 관제 화면 바닥과 겹쳐 얼룩처럼 보여 뺀다
            if UsdGeom.Imageable(p).ComputePurpose() == UsdGeom.Tokens.guide:
                continue
            tilted = False
            for op in UsdGeom.Xformable(p).GetOrderedXformOps():
                if op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
                    r = op.Get()
                    tilted = abs(r[0]) > 1 or abs(r[1]) > 1
            if tilted:
                continue
            rgb = prim_rgb(p)
        else:
            continue
        if rgb is None:
            continue
        r = bc.ComputeWorldBound(p).ComputeAlignedRange()
        if r.IsEmpty():
            continue
        lo, hi = r.GetMin(), r.GetMax()
        if lo[2] >= SCENE_ZMAX:
            continue
        top = min(hi[2], SCENE_ZMAX)
        sx, sy, sz = hi[0] - lo[0], hi[1] - lo[1], max(top - lo[2], .004)
        if sx < .02 and sy < .02:
            continue
        if not (BXW - .4 <= (lo[0] + hi[0]) / 2 <= BXE + .4 and BYS - .4 <= (lo[1] + hi[1]) / 2 <= BYN + .4):
            continue                         # 건물 밖(바깥 바닥판·배경판)은 관제 화면에서 떠 보이기만 해서 뺀다
        key = tuple(round(c, 2) for c in rgb)
        cx, cy, cz = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + top) / 2
        if frame:
            # 랙 프레임·롤 케이지는 테두리 상자 하나로 그리면 꽉 찬 벽이 된다. 모서리 기둥 넷과 위·아래 테두리로 그린다
            t = .07
            boxes = [[t, t, sz, cx + dx * (sx - t) / 2, cy + dy * (sy - t) / 2, cz] for dx in (-1, 1) for dy in (-1, 1)]
            for z in (lo[2] + .06, top - t / 2):
                boxes += [[sx, t, t, cx, cy + d * (sy - t) / 2, z] for d in (-1, 1)]
                boxes += [[t, sy, t, cx + d * (sx - t) / 2, cy, z] for d in (-1, 1)]
        else:
            boxes = [[sx, sy, sz, cx, cy, cz]]
        groups.setdefault(key, []).extend([round(v, 3) for v in b] for b in boxes)
    data = {'source': 'isaac/build_warehouse.py', 'groups': [{'color': list(k), 'opacity': 1.0, 'boxes': v}
                                                             for k, v in sorted(groups.items())]}
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(data, f, separators=(',', ':'))
    print(f'[build] 관제 화면 장면 {path}: 색 {len(groups)}가지, 상자 {sum(len(v) for v in groups.values())}개', flush=True)


if args.scene_out:
    export_scene(args.scene_out)
if args.glb_out:
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from scene_glb import SceneGLB

    def inst_rgb(p):
        """텍스처뿐인 에셋 재질의 대표 색: 조상 이름(에셋·프로토 이름)으로 INST_RGB에서 찾는다."""
        q = p
        while q and q.GetPath().pathString != '/World':
            nm = q.GetName()
            c = next((c for k, c in INST_RGB.items() if nm.startswith(k)), None)
            if c:
                return c
            q = q.GetParent()
        return None

    glb = SceneGLB(stage, skip=('/World/Ceiling', '/World/Lights', '/World/Collision', '/World/Proto', '/World/Looks',
                                '/World/ROSGraph', '/World/Render'),
                   z_max=SCENE_ZMAX, fallback_rgb=inst_rgb, tex_root=OUT_DIR)
    glb.add_stage('/World')
    info = glb.write(args.glb_out)
    print(f'[build] 관제 화면 메시 {args.glb_out}: 프림 {info["prims"]}개, 재질 {info["materials"]}가지, '
          f'삼각형 {info["triangles"]}개, 이미지 {info["images"]}장, {info["bytes"] / 1e6:.1f} MB', flush=True)
nprims = sum(1 for _ in stage.Traverse())
print(f'[build] 저장 {OUT}: 프림 {nprims}개, 간판 {len(SIGNS)}개', flush=True)

# ── 미리보기 렌더 ────────────────────────────────────────────────────
VIEWS = {
    'overview': ((10.3, -7.2, 6.4), (-8.0, 3.5, 0.0)),
    'dock_ib01': ((-5.2, -4.6, 1.7), (-12.0, -0.6, 0.9)),
    'dock_close': ((-7.6, -3.8, 1.55), (-11.2, -1.3, 0.75)),
    'corridor_c01': ((-5.0, 0.0, 1.3), (9.5, 0.0, 1.0)),
    'dest_racks': ((5.0, -6.2, 2.0), (9.6, 1.0, 0.7)),
    'storage_north': ((-11.5, 9.6, 1.8), (8.0, 11.2, 3.0)),
    'packing_south': ((-17.8, -8.3, 3.2), (4.0, -13.0, 1.6)),
    'inbound_west': ((-13.2, 12.6, 2.6), (-17.0, -9.0, 0.8)),
}
if args.render:
    import omni.replicator.core as rep
    st = carb.settings.get_settings()
    st.set('/rtx/post/histogram/enabled', True)
    st.set('/rtx/directLighting/sampledLighting/enabled', True)
    st.set('/rtx/ambientOcclusion/enabled', True)
    st.set('/omni/replicator/RTSubframes', 1)
    if args.pt:                                                      # 보여주기용: 경로 추적(예제 썸네일과 같은 방식)
        st.set('/rtx/rendermode', 'PathTracing')
        st.set('/rtx/pathtracing/spp', 1)
        st.set('/rtx/pathtracing/totalSpp', args.pt)
        st.set('/rtx/pathtracing/optixDenoiser/enabled', True)
    want = [v for v in args.views.split(',') if v] or list(VIEWS)
    for _ in range(300 if USE_ASSETS else 60):                       # 원격 에셋 텍스처가 다 올라올 때까지
        app.update()
    for name in want:
        pos, look = VIEWS[name]
        cam = rep.create.camera(position=pos, look_at=look, focal_length=14.0, clipping_range=(0.05, 200))
        rp = rep.create.render_product(cam, (W, H))
        wr = rep.WriterRegistry.get('BasicWriter')
        wr.initialize(output_dir=os.path.join(args.render, name), rgb=True)
        wr.attach([rp])
        for _ in range(3):
            rep.orchestrator.step(rt_subframes=args.pt or 24)
        rep.orchestrator.wait_until_complete()
        wr.detach()
        rp.destroy()
        print(f'[render] {name}', flush=True)
app.close()
