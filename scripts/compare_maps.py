#!/usr/bin/env python3
"""두 점유 지도(yaml)를 같은 좌표에서 비교한다.

사용: python3 scripts/compare_maps.py <기준 지도 yaml> <비교 지도 yaml> [허용 거리 m=0.15]
출력: 비교 지도의 점유 칸 중 기준 지도의 점유 칸에서 허용 거리 안에 있는 비율, 그 반대 비율,
      그리고 비교 지도가 관측한 영역의 넓이.
"""
import os
import sys

import numpy as np
import yaml


def load(path):
    meta = yaml.safe_load(open(path))
    with open(os.path.join(os.path.dirname(path), meta['image']), 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape(h, w)
    occ = img < 255 * (1 - meta.get('occupied_thresh', 0.65))
    free = img > 255 * (1 - meta.get('free_thresh', 0.25))
    return dict(occ=occ, free=free, res=meta['resolution'], ox=meta['origin'][0], oy=meta['origin'][1], w=w, h=h)


def cells_xy(m, mask):
    rows, cols = np.nonzero(mask)
    return m['ox'] + (cols + .5) * m['res'], m['oy'] + (m['h'] - 1 - rows + .5) * m['res']


def dilate(mask, r):
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= np.roll(np.roll(mask, dy, 0), dx, 1)
    return out


def near_ratio(a, b, tol):
    """a의 점유 칸 중 b의 점유 칸에서 tol 안에 있는 비율. b가 관측하지 못한 곳(미확인)의 칸은 뺀다."""
    grown = dilate(b['occ'], int(round(tol / b['res'])))
    x, y = cells_xy(a, a['occ'])
    c = ((x - b['ox']) / b['res']).astype(int)
    r = b['h'] - 1 - ((y - b['oy']) / b['res']).astype(int)
    inside = (c >= 0) & (c < b['w']) & (r >= 0) & (r < b['h'])
    known = np.zeros(len(x), bool)
    known[inside] = (b['occ'] | b['free'])[r[inside], c[inside]] | grown[r[inside], c[inside]]
    hit = np.zeros(len(x), bool)
    hit[inside] = grown[r[inside], c[inside]]
    return hit[known].mean() if known.any() else float('nan'), int(known.sum()), len(x)


ref, cmp_ = load(sys.argv[1]), load(sys.argv[2])
tol = float(sys.argv[3]) if len(sys.argv) > 3 else 0.15
r1, k1, n1 = near_ratio(cmp_, ref, tol)
r2, k2, n2 = near_ratio(ref, cmp_, tol)
print(f'비교 지도 점유 칸 {n1}개 중 판정 가능 {k1}개: 기준 지도 점유에서 {tol} m 안 {r1 * 100:.1f}%')
print(f'기준 지도 점유 칸 {n2}개 중 비교 지도가 관측한 {k2}개: 비교 지도 점유에서 {tol} m 안 {r2 * 100:.1f}%')
print(f'비교 지도 관측 넓이(빈 칸+점유 칸): {(cmp_["free"] | cmp_["occ"]).sum() * cmp_["res"] ** 2:.0f} m², '
      f'기준 지도: {(ref["free"] | ref["occ"]).sum() * ref["res"] ** 2:.0f} m²')
