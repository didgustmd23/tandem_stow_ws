"""위치 이상 탐지의 단위 시험. 실행: source scripts/env.sh && python3 -m pytest src/ts_localization_ml/test"""
import math

import numpy as np
import pytest

from ts_localization_ml.features import (CAP, FEATURES, MapField, compose, correction, correction_jump, inverse,
                                         window_features, wrap)
from ts_localization_ml.model import LocalizationModel


def write_map(tmp_path, size=200, resolution=0.05):
    """한 변 10 m의 빈 방: 가장자리 한 칸이 벽이다. 원점은 방의 왼쪽 아래 구석."""
    image = np.full((size, size), 254, dtype=np.uint8)
    image[0, :] = image[-1, :] = image[:, 0] = image[:, -1] = 0
    with open(tmp_path / 'room.pgm', 'wb') as f:
        f.write(b'P5\n# test\n%d %d\n255\n' % (size, size) + image.tobytes())
    (tmp_path / 'room.yaml').write_text(f'image: room.pgm\nresolution: {resolution}\norigin: [0.0, 0.0, 0]\n'
                                        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return MapField(str(tmp_path / 'room.yaml'))


def scan_in_room(pose, low=0.025, high=9.975, beams=360):
    """그 방 안의 자세에서 본 라이다(벽까지의 거리). 벽은 가장자리 한 칸(0.05 m)의 가운데에 있다고 본다."""
    angles = pose[2] + np.linspace(-math.pi, math.pi, beams, endpoint=False)
    r = np.full(beams, np.inf)
    for i, a in enumerate(angles):
        c, s = math.cos(a), math.sin(a)
        hits = [(high - pose[0]) / c if c > 1e-9 else np.inf, (low - pose[0]) / c if c < -1e-9 else np.inf,
                (high - pose[1]) / s if s > 1e-9 else np.inf, (low - pose[1]) / s if s < -1e-9 else np.inf]
        r[i] = min(h for h in hits if h > 0)
    return r, -math.pi, 2 * math.pi / beams


# ── 자세 계산 ───────────────────────────────────────────────────────────
def test_compose_and_inverse():
    a = (1.0, 2.0, math.pi / 2)
    assert compose(a, inverse(a)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert compose(a, (1.0, 0.0, 0.0)) == pytest.approx((1.0, 3.0, math.pi / 2))
    assert wrap(3 * math.pi) == pytest.approx(-math.pi) or wrap(3 * math.pi) == pytest.approx(math.pi)


def test_correction_is_constant_when_odometry_and_estimate_agree():
    corr = (0.4, -0.2, 0.1)
    before = correction(compose(corr, (1.0, 0.0, 0.0)), (1.0, 0.0, 0.0))
    after = correction(compose(corr, (3.0, 1.0, 0.5)), (3.0, 1.0, 0.5))
    assert before == pytest.approx(corr) and after == pytest.approx(corr)
    assert correction_jump(before, after, (3.0, 1.0, 0.5)) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_correction_jump_measures_how_far_the_estimate_moved():
    odom = (2.0, 0.0, 0.0)
    before = (0.0, 0.0, 0.0)
    after = correction(compose(before, (2.0, 1.0, math.radians(20))), odom)     # 추정이 옆으로 1 m, 20도 뛰었다
    jump = correction_jump(before, after, odom)
    assert jump[0] == pytest.approx(1.0, abs=1e-6) and jump[1] == pytest.approx(math.radians(20), abs=1e-6)


# ── 지도와 라이다 ───────────────────────────────────────────────────────
def test_map_field_distances(tmp_path):
    field = write_map(tmp_path)
    assert field.distance_at(5.0, 5.0) == pytest.approx(CAP)                    # 한가운데: 상한
    assert field.distance_at(0.3, 5.0) == pytest.approx(0.25, abs=0.06)         # 왼쪽 벽에서 0.3 m
    assert field.distance_at(-3.0, 5.0) == pytest.approx(CAP)                   # 지도 밖
    xs, ys = field.clearance_cells(1.0)
    assert len(xs) > 0 and xs.min() > 1.0 and xs.max() < 9.0 and ys.min() > 1.0


def test_scan_matches_the_map_at_the_true_pose(tmp_path):
    field = write_map(tmp_path)
    pose = (4.0, 6.0, 0.7)
    ranges, angle_min, step = scan_in_room(pose)
    dist, far, used = field.scan_match(pose, ranges, angle_min, step, 30.0)
    assert dist < 0.06 and far == 0.0 and used > 300


@pytest.mark.parametrize('shift, turn', [(1.0, 0.0), (0.5, 0.0), (0.0, math.radians(20))])
def test_scan_disagrees_with_the_map_at_a_wrong_pose(tmp_path, shift, turn):
    field = write_map(tmp_path)
    true = (4.0, 6.0, 0.7)
    ranges, angle_min, step = scan_in_room(true)
    right = field.scan_match(true, ranges, angle_min, step, 30.0)
    wrong = field.scan_match((true[0], true[1] + shift, true[2] + turn), ranges, angle_min, step, 30.0)
    assert wrong[0] > right[0] + 0.15 and wrong[1] > 0.2


def test_scan_match_needs_enough_returns(tmp_path):
    field = write_map(tmp_path)
    assert field.scan_match((5, 5, 0), [float('inf')] * 360, -math.pi, 2 * math.pi / 360, 30.0) is None
    assert field.scan_match((5, 5, 0), [30.0] * 360, -math.pi, 2 * math.pi / 360, 30.0) is None     # 모두 최대 거리


# ── 구간 특징과 모델 ────────────────────────────────────────────────────
def sample(**over):
    s = dict(cov_xy=0.05, cov_yaw=0.03, jump_xy=0.01, jump_yaw=0.005, scan_dist=0.04, scan_far=0.02, pose_age=0.3)
    s.update(over)
    return s


def test_window_features_take_mean_and_peak():
    x = dict(zip(FEATURES, window_features([sample(), sample(jump_xy=0.8, scan_dist=0.10, pose_age=2.0), sample(scan_dist=None)])))
    assert x['corr_jump_xy'] == pytest.approx(0.8) and x['pose_age'] == pytest.approx(2.0)      # 최댓값
    assert x['scan_dist'] == pytest.approx(0.07) and x['cov_xy'] == pytest.approx(0.05)          # 평균(없는 표본은 뺀다)


def test_window_without_scan_is_not_finite():
    x = window_features([sample(scan_dist=None, scan_far=None)] * 3)
    assert not np.all(np.isfinite(x))


def normal_windows(n=600, seed=0):
    rng = np.random.default_rng(seed)
    return np.column_stack([rng.normal(0.06, 0.01, n), rng.normal(0.04, 0.008, n), np.abs(rng.normal(0.02, 0.01, n)),
                            np.abs(rng.normal(0.01, 0.005, n)), rng.normal(0.05, 0.01, n), np.abs(rng.normal(0.03, 0.015, n)),
                            rng.uniform(0.1, 1.2, n)])


def test_model_flags_wrong_pose_but_not_normal_driving(tmp_path):
    model = LocalizationModel().fit(normal_windows())
    assert model.anomalous(normal_windows(400, seed=1)).mean() < 0.05
    wrong = normal_windows(50, seed=2)
    wrong[:, FEATURES.index('scan_dist')] = 0.45                  # 라이다가 지도와 맞지 않는다
    wrong[:, FEATURES.index('scan_far')] = 0.6
    assert model.anomalous(wrong).all()
    name, how_far = model.furthest(wrong[0])
    assert name in ('scan_dist', 'scan_far') and how_far > 5
    jump = normal_windows(1, seed=3)
    jump[0, FEATURES.index('corr_jump_xy')] = 0.9                 # 특징 하나만 크게 벗어난 구간(정상 범위 검사가 잡는다)
    assert model.anomalous(jump)[0]
    model.save(tmp_path / 'm.pkl')
    again = LocalizationModel.load(tmp_path / 'm.pkl')
    assert again.threshold == pytest.approx(model.threshold) and again.anomalous(wrong).all()
