"""이동시간 예측의 단위 시험. 실행: source scripts/env.sh && python3 -m pytest src/ts_eta_ml/test"""
import math

import numpy as np
import pytest

from ts_eta_ml.features import FEATURES, leg_features, resample
from ts_eta_ml.model import EtaModel, errors, xgboost

F = {name: i for i, name in enumerate(FEATURES)}


def test_straight_leg_without_path():
    x = leg_features((0.0, 0.0, 0.0), (4.0, 0.0, 0.0))
    assert x[F['path_length']] == pytest.approx(4.0) and x[F['straight_dist']] == pytest.approx(4.0)
    assert x[F['detour']] == pytest.approx(1.0) and x[F['turn_sum']] == 0.0
    assert x[F['start_turn']] == 0.0 and x[F['end_turn']] == 0.0 and x[F['has_path']] == 0.0


def test_turns_at_start_and_end():
    """뒤를 보고 서 있다가 출발하고, 도착해서 왼쪽으로 90도 돈다."""
    x = leg_features((0.0, 0.0, math.pi), (4.0, 0.0, math.pi / 2))
    assert x[F['start_turn']] == pytest.approx(math.pi) and x[F['end_turn']] == pytest.approx(math.pi / 2)


def test_path_with_a_corner():
    x = leg_features((0.0, 0.0, 0.0), (3.0, 3.0, math.pi / 2), [(0, 0), (3, 0), (3, 3)], is_manipulator=True)
    assert x[F['path_length']] == pytest.approx(6.0, abs=0.05)
    assert x[F['straight_dist']] == pytest.approx(math.hypot(3, 3))
    assert x[F['detour']] == pytest.approx(6.0 / math.hypot(3, 3), abs=0.02)
    assert x[F['turn_sum']] == pytest.approx(math.pi / 2, abs=0.05)
    assert x[F['has_path']] == 1.0 and x[F['is_manipulator']] == 1.0


def test_dense_noisy_path_does_not_inflate_turns():
    """계획기의 촘촘한 점들이 조금씩 흔들려도 회전량이 부풀지 않는다."""
    rng = np.random.default_rng(0)
    xs = np.arange(0.0, 6.0, 0.05)
    path = np.column_stack([xs, rng.normal(0.0, 0.004, len(xs))])
    assert leg_features((0, 0, 0), (6, 0, 0), path)[F['turn_sum']] < 0.5
    assert len(resample(path)) < len(path) / 3


def test_corridor_crossing_flag():
    assert leg_features((-5, 0, 0), (5, 0, 0))[F['crosses_corridor']] == 1.0
    assert leg_features((5, 0, 0), (-5, 2, 0))[F['crosses_corridor']] == 1.0
    assert leg_features((-5, 0, 0), (-3, 2, 0))[F['crosses_corridor']] == 0.0
    assert leg_features((-5, 0, 0), (0, 0, 0))[F['crosses_corridor']] == 0.0      # 통로 안에서 끝난다


def test_rotation_only_leg():
    x = leg_features((1.0, 1.0, 0.0), (1.0, 1.0, 1.0))
    assert x[F['path_length']] == 0.0 and x[F['detour']] == 1.0 and np.all(np.isfinite(x))


def synthetic(n=300, seed=0):
    """걸린 시간 = 길이/0.5 + 회전 3초/rad + 통로를 건너면 8초 더(선형식이 모르는 항) + 잡음."""
    rng = np.random.default_rng(seed)
    X, y = [], []
    for _ in range(n):
        length, turn = rng.uniform(1.5, 14.0), rng.uniform(0.0, 4.0)
        cross = float(length > 8.0 and rng.random() < 0.7)
        X.append([length, length * 0.97, 1.03, turn * 0.4, turn * 0.3, turn * 0.3, cross, float(rng.random() < 0.5), 1.0])
        y.append(length / 0.5 + 3.0 * turn + 8.0 * cross + rng.normal(0.0, 0.8))
    return np.array(X), np.array(y)


def test_baseline_fits_a_linear_relation():
    X, y = synthetic()
    model = EtaModel().fit(X, y)
    assert 1.8 < model.coef[0] < 3.5                             # 길이 1 m당 2초에, 긴 구간에 붙는 통로 항이 섞여 든다


def test_baseline_is_not_dragged_by_a_few_stalled_legs():
    """열에 하나가 40초씩 더 걸려도(주행 중 멈칫함) 나머지 구간의 예측은 그대로다."""
    rng = np.random.default_rng(1)
    length = rng.uniform(2.0, 12.0, 200)
    X = np.column_stack([length, length, np.ones(200), np.zeros(200), np.zeros(200), np.zeros(200), np.zeros(200), np.zeros(200), np.ones(200)])
    y = 2.0 * length + 1.0 + rng.normal(0.0, 0.3, 200)
    y[::10] += 40.0
    model = EtaModel().fit(X, y)
    clean = np.ones(200, dtype=bool)
    clean[::10] = False
    assert model.coef[0] == pytest.approx(2.0, abs=0.1)
    assert errors(y[clean], model.baseline(X[clean]))[0] < 0.6
    assert errors(y, model.baseline(X))[0] < 5.0


@pytest.mark.skipif(xgboost is None, reason='xgboost가 없다(scripts/setup_venv.sh)')
def test_xgboost_learns_what_the_baseline_cannot():
    X, y = synthetic(400)
    train, test = slice(0, 300), slice(300, 400)
    model = EtaModel().fit(X[train], y[train])
    base, boost = errors(y[test], model.baseline(X[test])), errors(y[test], model.predict_many(X[test]))
    assert boost[0] < base[0]
    assert model.predict(X[300])[1] == 'xgboost'


def test_falls_back_to_baseline():
    X, y = synthetic()
    model = EtaModel().fit(X, y)
    far = X[0].copy()
    far[F['path_length']] = 80.0                                   # 학습 때 본 적 없는 긴 구간
    assert model.predict(far)[1] == 'baseline'
    broken = X[0].copy()
    broken[F['turn_sum']] = float('nan')                           # 입력이 빠졌다
    assert model.predict(broken)[1] == 'baseline'
    model.booster = None                                           # 모델이 없다
    value, source = model.predict(X[0])
    assert source == 'baseline' and value > 0.0


def test_save_and_load(tmp_path):
    X, y = synthetic(120)
    model = EtaModel().fit(X, y)
    path = tmp_path / 'eta.pkl'
    model.save(path)
    again = EtaModel.load(path)
    assert again.predict(X[5])[0] == pytest.approx(model.predict(X[5])[0])
    assert again.train_count == 120


def test_errors():
    mae, rmse, pct = errors([10.0, 20.0], [12.0, 16.0])
    assert mae == pytest.approx(3.0) and rmse == pytest.approx(math.sqrt(10.0)) and pct == pytest.approx(20.0)
