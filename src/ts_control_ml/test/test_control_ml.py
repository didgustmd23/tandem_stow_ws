import numpy as np
import pytest

from ts_control_ml.features import FEATURES, window_features
from ts_control_ml.iforest import IsolationForest, average_path
from ts_control_ml.model import ControlModel

DT = 0.05


def signals(delay=0, gain=1.0, n=60):
    """명령을 그대로(또는 늦게·약하게) 따라가는 로봇의 한 구간."""
    t = np.arange(n + delay) * DT
    cmd = 0.3 + 0.2 * np.sin(2 * np.pi * 0.5 * t)
    actual = gain * cmd[:n]
    cmd = cmd[delay:]
    zero = np.zeros(n)
    return cmd, zero, actual, zero, actual, zero, np.gradient(actual, DT)


def feature(name, x):
    return x[FEATURES.index(name)]


def test_following_robot_has_unit_gain_and_no_lag():
    x, evaluated = window_features(*signals(), DT)
    assert evaluated
    assert feature('v_gain', x) == pytest.approx(1.0)
    assert feature('lag_s', x) == 0.0
    assert feature('v_err_mean', x) == pytest.approx(0.0)


def test_delay_shows_up_as_lag():
    x, _ = window_features(*signals(delay=8), DT)
    assert feature('lag_s', x) == pytest.approx(0.4)


def test_weak_drive_shows_up_as_gain():
    x, _ = window_features(*signals(gain=0.5), DT)
    assert feature('v_gain', x) == pytest.approx(0.5)
    assert feature('v_err_mean', x) > 0.1


def test_idle_window_is_not_evaluated():
    zero = np.zeros(60)
    _, evaluated = window_features(zero, zero, zero, zero, zero, zero, zero, DT)
    assert not evaluated


def test_wheel_spin_shows_up_as_mismatch():
    cmd, zero, actual, _, _, _, accel = signals()
    x, _ = window_features(cmd, zero, actual, zero, actual + 0.3, zero, accel, DT)
    assert feature('wheel_v_mismatch', x) == pytest.approx(0.3)


def test_average_path():
    assert average_path(1) == 0.0 and average_path(2) == 1.0
    assert average_path(256) == pytest.approx(10.24, abs=0.01)


def test_forest_scores_outlier_higher():
    rng = np.random.default_rng(1)
    normal = rng.normal(0.0, 1.0, size=(500, 4))
    forest = IsolationForest(n_estimators=100, random_state=0).fit(normal)
    inside, outside = forest.anomaly_score([[0.0, 0.0, 0.0, 0.0]])[0], forest.anomaly_score([[8.0, 8.0, 8.0, 8.0]])[0]
    assert outside > 0.65 > inside


def test_model_roundtrip_and_threshold(tmp_path):
    rng = np.random.default_rng(2)
    X = rng.normal(0.0, 1.0, size=(400, len(FEATURES)))
    model = ControlModel().fit(X, quantile=0.99, backend='numpy')
    assert np.mean(model.score(X) > model.threshold) == pytest.approx(0.01, abs=0.005)
    path = tmp_path / 'm.pkl'
    model.save(path)
    loaded = ControlModel.load(path)
    # 여러 특징이 함께 벗어난 점(고장은 보통 여러 특징을 같이 움직인다).
    # 특징 하나만 벗어난 점은 Isolation Forest가 잘 가려내지 못한다: 그 특징이 뽑히지 않은 나무에서는 보통 점과 같다.
    far = np.zeros(len(FEATURES))
    for name in ('v_gain', 'w_gain', 'lag_s', 'accel_mismatch'):
        far[FEATURES.index(name)] = 8.0
    far[FEATURES.index('v_gain')] = 20.0
    assert loaded.score(far)[0] > loaded.threshold
    assert loaded.furthest(far) == 'v_gain'
    # 모델이 보지 않는 특징은 아무리 벗어나도 점수를 바꾸지 않는다
    ignored = np.zeros(len(FEATURES)); ignored[FEATURES.index('cmd_v_abs')] = 100.0
    assert loaded.score(ignored)[0] == loaded.score(np.zeros(len(FEATURES)))[0]


def test_pool_accumulates_without_duplicates_and_keeps_recent(tmp_path):
    """정상 주행 모음: 덧붙이면 늘고, 같은 구간을 다시 넣어도 늘지 않고, 한도를 넘으면 오래된 것부터 버린다."""
    from ts_control_ml.features import FEATURES
    from ts_control_ml.train import add_to_pool, read_windows
    path = str(tmp_path / 'pool.csv')
    rng = np.random.default_rng(0)
    t1, x1 = np.arange(100, 150, 0.5), rng.normal(size=(100, len(FEATURES)))
    t2, x2 = np.arange(200, 230, 0.5), rng.normal(size=(60, len(FEATURES)))
    X, fresh = add_to_pool(path, t1, x1, keep_max=1000)
    assert (len(X), fresh) == (100, 100)
    X, fresh = add_to_pool(path, t1, x1, keep_max=1000)              # 같은 실행을 다시 넣는다
    assert (len(X), fresh) == (100, 0)
    X, fresh = add_to_pool(path, t2, x2, keep_max=1000)
    assert (len(X), fresh) == (160, 60)
    X, fresh = add_to_pool(path, t2, x2, keep_max=120)               # 한도: 최근 120개만
    times, stored = read_windows([path])
    assert len(stored) == 120 and times.min() == 120.0 and times.max() == 229.5
    assert np.allclose(stored[-60:], x2, atol=1e-5)


def test_single_feature_fault_is_flagged_by_the_range_check():
    """특징 하나만 크게 벗어난 구간(구동력이 절반: v_gain 0.5)은 숲 점수가 기준에 못 미쳐도 정상 범위 검사로 잡힌다."""
    rng = np.random.default_rng(1)
    X = rng.normal(0.0, 0.01, size=(800, len(FEATURES)))
    X[:, FEATURES.index('v_gain')] = rng.normal(1.0, 0.04, size=800)
    model = ControlModel().fit(X, backend='numpy')
    normal = X[:50]
    fault = normal.copy()
    fault[:, FEATURES.index('v_gain')] = 0.5
    assert model.anomalous(normal).mean() < 0.2
    assert model.outside(fault).all() and model.anomalous(fault).all()
    assert model.furthest(fault[0]) == 'v_gain'


def test_old_model_without_range_is_rejected(tmp_path):
    rng = np.random.default_rng(2)
    model = ControlModel().fit(rng.normal(size=(300, len(FEATURES))), backend='numpy')
    model.low = None
    path = str(tmp_path / 'old.pkl')
    model.save(path)
    with pytest.raises(ValueError):
        ControlModel.load(path)
