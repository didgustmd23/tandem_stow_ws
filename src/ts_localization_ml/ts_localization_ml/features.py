"""위치 이상 탐지의 특징(설계 4.2절의 입력: 위치 분산, 센서·odometry 불일치, TF 지연).

위치 추정 자체는 AMCL이 한다. 여기서는 그 추정이 믿을 만한지를 보는 신호를 만든다.

  cov_xy          AMCL이 보고한 위치 분산의 크기(m): sqrt(σxx + σyy)
  cov_yaw         AMCL이 보고한 방향 분산의 크기(rad): sqrt(σyaw)
  corr_jump_xy    구간 안에서 map→odom 보정이 한 번에 가장 크게 뛴 거리(m). AMCL이 추정을 크게 고쳤다는 뜻이다.
                  바퀴 odometry와 라이다 정합이 어긋날 때(미끄러짐, 잘못된 정합) 커진다
  corr_jump_yaw   같은 것의 방향(rad)
  scan_dist       라이다 끝점을 추정 자세로 지도에 올렸을 때, 가장 가까운 장애물까지의 평균 거리(m).
                  추정이 맞으면 끝점이 벽 위에 떨어져 작다. 추정이 틀리면 커진다
  scan_far        그 거리가 0.3 m를 넘는 끝점의 비율
  pose_age        마지막 AMCL 추정이 나온 뒤 지난 시간(초, 시뮬레이션 시각). 움직이는데 추정이 안 나오면 커진다

한 구간(3초)의 값은 그 안의 표본(0.5초마다)들의 평균(분산·정합)과 최댓값(보정 뜀, 추정 나이)이다.
"""
import math
import os

import numpy as np
import yaml

FEATURES = ['cov_xy', 'cov_yaw', 'corr_jump_xy', 'corr_jump_yaw', 'scan_dist', 'scan_far', 'pose_age']
FAR = 0.30                                    # 이보다 멀면 "지도와 맞지 않는 끝점"으로 센다(m)
CAP = 2.0                                     # 거리의 상한(m): 지도 밖이나 넓은 빈 곳의 끝점이 평균을 끌고 가지 않게


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """2차원 자세의 합성: a 다음에 b. 자세는 (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def correction(map_base, odom_base):
    """map→odom 보정 = (map→base) ∘ (odom→base)⁻¹"""
    return compose(map_base, inverse(odom_base))


def correction_jump(previous, current, odom_base):
    """보정이 previous에서 current로 바뀌면서 로봇의 추정 위치가 얼마나 뛰었나: (거리 m, 방향 rad)."""
    before, after = compose(previous, odom_base), compose(current, odom_base)
    return math.hypot(after[0] - before[0], after[1] - before[1]), abs(wrap(after[2] - before[2]))


def read_pgm(path):
    """P5(이진) PGM 지도를 읽는다: (높이 × 너비) 배열, 값 0~255."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:                        # 매직, 너비, 높이, 최댓값 (주석 줄은 건너뛴다)
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    if tokens[0] != b'P5':
        raise ValueError(f'P5 PGM이 아니다: {path}')
    width, height = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data, dtype=np.uint8, count=width * height, offset=pos + 1).reshape(height, width)


class MapField:
    """지도의 각 칸에서 가장 가까운 장애물까지의 거리(m). 라이다 끝점이 지도와 맞는지 보는 데 쓴다."""

    def __init__(self, yaml_path):
        info = yaml.safe_load(open(yaml_path))
        image = read_pgm(os.path.join(os.path.dirname(yaml_path), info['image']))
        self.resolution = float(info['resolution'])
        self.origin = (float(info['origin'][0]), float(info['origin'][1]))
        value = image.astype(float) / 255.0
        occupancy = value if info.get('negate', 0) else 1.0 - value
        self.occupied = np.flipud(occupancy > float(info.get('occupied_thresh', 0.65)))   # 행 0이 지도의 아래쪽이 되게
        self.free = np.flipud(occupancy < float(info.get('free_thresh', 0.196)))
        from scipy.ndimage import distance_transform_edt
        self.distance = np.minimum(distance_transform_edt(~self.occupied) * self.resolution, CAP)
        self.height, self.width = self.occupied.shape

    def cells(self, x, y):
        col = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int)
        return row, col

    def distance_at(self, x, y):
        """점들에서 가장 가까운 장애물까지의 거리. 지도 밖은 CAP."""
        row, col = self.cells(x, y)
        inside = (row >= 0) & (row < self.height) & (col >= 0) & (col < self.width)
        out = np.full(np.shape(row), CAP)
        out[inside] = self.distance[row[inside], col[inside]]
        return out

    def scan_match(self, laser_pose, ranges, angle_min, angle_increment, range_max):
        """라이다 한 번을 추정 자세(지도에서 본 라이다의 x, y, yaw)로 지도에 올려 본다.
        (끝점에서 장애물까지의 평균 거리 m, FAR를 넘는 끝점의 비율, 쓴 끝점 수). 쓸 끝점이 10개 미만이면 None."""
        r = np.asarray(ranges, dtype=float)
        angles = laser_pose[2] + angle_min + angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.15) & (r < min(range_max, 12.0) - 0.05)       # 최대 거리로 돌아온 것(아무것도 못 맞힘)은 뺀다
        if ok.sum() < 10:
            return None
        d = self.distance_at(laser_pose[0] + r[ok] * np.cos(angles[ok]), laser_pose[1] + r[ok] * np.sin(angles[ok]))
        return float(d.mean()), float((d > FAR).mean()), int(ok.sum())

    def clearance_cells(self, clearance):
        """빈 칸 가운데 장애물에서 clearance(m) 넘게 떨어진 칸의 (x, y) 좌표들. 주행 목표를 고를 때 쓴다."""
        rows, cols = np.nonzero(self.free & (self.distance >= min(clearance, CAP)))
        return (self.origin[0] + (cols + 0.5) * self.resolution, self.origin[1] + (rows + 0.5) * self.resolution)


def window_features(samples):
    """한 구간의 표본들 → FEATURES 순서의 값. 표본은 사전:
    cov_xy, cov_yaw, jump_xy, jump_yaw, scan_dist, scan_far(없으면 None), pose_age."""
    def mean(key):
        values = [s[key] for s in samples if s.get(key) is not None]
        return float(np.mean(values)) if values else float('nan')

    def peak(key):
        values = [s[key] for s in samples if s.get(key) is not None]
        return float(np.max(values)) if values else float('nan')

    return [mean('cov_xy'), mean('cov_yaw'), peak('jump_xy'), peak('jump_yaw'), mean('scan_dist'), mean('scan_far'),
            peak('pose_age')]
