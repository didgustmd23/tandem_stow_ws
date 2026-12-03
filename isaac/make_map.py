"""Isaac 창고 장면(GLB)을 라이다 높이에서 잘라 Nav2 점유 지도(pgm + yaml)를 만든다.

가제보 SLAM 지도(maps/tandem_warehouse_slam.*)에는 Isaac 장면에만 있는 소품(카트·고깔·팔레트·열린 랙 안쪽)이 없어
AMCL이 주행 중 1 m 넘게 어긋났다. 라이다가 실제로 보는 렌더 형상(isaac/build_warehouse.py --glb-out이 내보낸 GLB)을
라이다 높이 근처 몇 단면에서 잘라 벽으로 칠한다.

사용: python3 isaac/make_map.py [GLB] [출력 이름(maps/<이름>.yaml)] [--heights 0.36 0.41 0.46]
"""
import argparse
import json
import os
import struct

import numpy as np
from PIL import Image, ImageDraw

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser()
ap.add_argument('glb', nargs='?', default=os.path.join(WS, 'worlds', 'tandem_warehouse.isaac_scene.glb'))
ap.add_argument('name', nargs='?', default='tandem_warehouse_isaac')
ap.add_argument('--heights', type=float, nargs='+', default=[0.36, 0.41, 0.46],
                help='자르는 높이(m). 라이다는 바닥 위 약 0.41 m(차체 0.13 + 장착 0.278)')
ap.add_argument('--res', type=float, default=0.05)
args = ap.parse_args()


def read_glb(path):
    """GLB의 모든 삼각형을 ROS 좌표(z 위)로 (N, 3, 3) 배열로 읽는다(scene_glb.py가 쓴 색인 없는 삼각형)."""
    data = open(path, 'rb').read()
    jl, _ = struct.unpack_from('<II', data, 12)
    js = json.loads(data[20:20 + jl])
    bl, _ = struct.unpack_from('<II', data, 20 + jl)
    blob = data[28 + jl:28 + jl + bl]
    tris = []
    for mesh in js['meshes']:
        for prim in mesh['primitives']:
            a = js['accessors'][prim['attributes']['POSITION']]
            v = js['bufferViews'][a['bufferView']]
            p = np.frombuffer(blob, np.float32, a['count'] * 3, v.get('byteOffset', 0) + a.get('byteOffset', 0)).reshape(-1, 3)
            if 'indices' in prim:
                ia = js['accessors'][prim['indices']]
                iv = js['bufferViews'][ia['bufferView']]
                dt = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32}[ia['componentType']]
                p = p[np.frombuffer(blob, dt, ia['count'], iv.get('byteOffset', 0) + ia.get('byteOffset', 0))]
            ros = np.stack([p[:, 0], -p[:, 2], p[:, 1]], 1)            # glTF(y 위) → ROS(z 위)
            tris.append(ros.reshape(-1, 3, 3))
    return np.concatenate(tris)


def slice_segments(T, h):
    """높이 h 평면과 삼각형들의 교선(선분 양 끝, (M, 2, 2))."""
    z = T[:, :, 2] - h
    hit = (z.min(1) < 0) & (z.max(1) > 0)
    T, z = T[hit], z[hit]
    segs = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        cross = (z[:, i] < 0) != (z[:, j] < 0)
        t = np.where(cross, z[:, i] / np.where(z[:, i] - z[:, j] == 0, 1, z[:, i] - z[:, j]), np.nan)
        segs.append(T[:, i, :2] + t[:, None] * (T[:, j, :2] - T[:, i, :2]))
    P = np.stack(segs, 1)                                         # 변마다 교점(없으면 nan), 정확히 둘이 있다
    ok = ~np.isnan(P[:, :, 0])
    out = [P[k][ok[k]][:2] for k in range(len(P)) if ok[k].sum() >= 2]
    return np.array(out) if out else np.zeros((0, 2, 2))


T = read_glb(args.glb)
segs = np.concatenate([slice_segments(T, h) for h in args.heights])
lo, hi = segs.reshape(-1, 2).min(0) - 1.0, segs.reshape(-1, 2).max(0) + 1.0
W, H = int(np.ceil((hi[0] - lo[0]) / args.res)), int(np.ceil((hi[1] - lo[1]) / args.res))
img = Image.new('L', (W, H), 254)                                  # 254: 빈 칸
d = ImageDraw.Draw(img)
for (x0, y0), (x1, y1) in segs:
    d.line([((x0 - lo[0]) / args.res, H - 1 - (y0 - lo[1]) / args.res),
            ((x1 - lo[0]) / args.res, H - 1 - (y1 - lo[1]) / args.res)], fill=0, width=1)
os.makedirs(os.path.join(WS, 'maps'), exist_ok=True)
pgm = os.path.join(WS, 'maps', args.name + '.pgm')
img.save(pgm)
with open(os.path.join(WS, 'maps', args.name + '.yaml'), 'w') as f:
    f.write(f'# Isaac 창고 장면(GLB)을 라이다 높이 {args.heights} m에서 잘라 만든 지도. isaac/make_map.py가 만든다.\n'
            f'image: {args.name}.pgm\nmode: trinary\nresolution: {args.res:.3f}\n'
            f'origin: [{lo[0]:.3f}, {lo[1]:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print(f'삼각형 {len(T)}개, 단면 선분 {len(segs)}개 → {pgm} ({W}×{H}, 원점 {lo.round(3).tolist()})')
