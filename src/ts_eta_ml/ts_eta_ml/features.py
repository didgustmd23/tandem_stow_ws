"""주행 구간 하나의 특징: 출발 전에 알 수 있는 것만 쓴다(설계 4.4절의 입력: 경로 길이, 회전 수 등).

구간 = 로봇이 지금 자세에서 목표 자세까지 Nav2로 가는 주행 한 번.
경로(Nav2 계획기가 낸 점들)를 받으면 그것으로, 못 받으면 직선으로 가정해 계산한다(has_path로 구분한다).
"""
import math

import numpy as np

FEATURES = ['path_length', 'straight_dist', 'detour', 'turn_sum', 'start_turn', 'end_turn',
            'crosses_corridor', 'is_manipulator', 'has_path']
STEP = 0.25                                   # 경로의 방향을 재는 간격(m). 계획기의 점 간격(0.05 m)은 방향이 들쭉날쭉하다


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def resample(path, step=STEP):
    """경로(점의 목록)를 step 간격으로 다시 찍는다. 첫 점과 끝 점은 남긴다."""
    pts = np.asarray(path, dtype=float)
    if len(pts) < 2:
        return pts
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-6:
        return pts[:1]
    at = np.append(np.arange(0.0, s[-1], step), s[-1])
    return np.column_stack([np.interp(at, s, pts[:, 0]), np.interp(at, s, pts[:, 1])])


def leg_features(start, goal, path=None, is_manipulator=False, corridor_x=(-1.9, 1.9)):
    """start, goal은 (x, y, yaw). path는 [(x, y), ...] 또는 None. FEATURES 순서의 값 목록을 돌려준다.
    corridor_x는 통로 구간의 x 범위: 출발과 목표가 그 양쪽에 있으면 통로를 건너는 구간이다."""
    straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
    has_path = path is not None and len(path) >= 2
    pts = resample(path) if has_path else np.array([start[:2], goal[:2]], dtype=float)
    if len(pts) < 2:                              # 제자리 회전만 하는 구간
        length, turn_sum, first, last = 0.0, 0.0, start[2], goal[2]
    else:
        d = np.diff(pts, axis=0)
        length = float(np.hypot(d[:, 0], d[:, 1]).sum())
        heading = np.arctan2(d[:, 1], d[:, 0])
        turn_sum = float(np.abs([wrap(b - a) for a, b in zip(heading, heading[1:])]).sum())
        first, last = float(heading[0]), float(heading[-1])
    west, east = corridor_x
    crosses = (start[0] < west and goal[0] > east) or (start[0] > east and goal[0] < west)
    return [length, straight, length / straight if straight > 0.05 else 1.0, turn_sum,
            abs(wrap(first - start[2])), abs(wrap(goal[2] - last)), float(crosses), float(is_manipulator), float(has_path)]
