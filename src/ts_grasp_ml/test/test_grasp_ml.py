"""집기 성공 확률: 특징 만들기, 모델, 평가 지표의 단위 시험(시뮬레이션 없이 돈다)."""
import math

import numpy as np
import pytest

from ts_grasp_ml.features import DEFAULT_APPROACH, FEATURES, grasp_features, parse_info
from ts_grasp_ml.model import GraspModel, brier, calibration, calibration_error, fit_logistic, roc_auc, sigmoid, xgboost

INFO = ('center=(0.861,-0.012,0.371) height=0.101 size=(0.104,0.099) plane=0.498 pixels=2890 tilt=0.4 '
        'rect=(0.099,0.103) angle=3.5 fill=0.97')


def test_parse_info_reads_numbers_and_tuples():
    info = parse_info(INFO)
    assert info['center'] == (0.861, -0.012, 0.371)
    assert info['height'] == pytest.approx(0.101)
    assert info['rect'] == (0.099, 0.103)
    assert info['angle'] == pytest.approx(3.5)
    assert parse_info('') == {} and parse_info(None) == {}


def test_features_follow_declared_order():
    row = grasp_features(parse_info(INFO), (0.85, 0.0))
    values = dict(zip(FEATURES, row))
    assert len(row) == len(FEATURES)
    assert values['reach'] == pytest.approx(math.hypot(0.661, 0.012), abs=1e-6)
    assert values['deviation'] == pytest.approx(math.hypot(0.011, 0.012), abs=1e-6)
    assert values['bearing'] == pytest.approx(math.atan2(0.012, 0.661), abs=1e-6)
    assert values['approach_height'] == DEFAULT_APPROACH
    assert grasp_features(parse_info(INFO), (0.85, 0.0), 0.15)[FEATURES.index('approach_height')] == 0.15


def test_features_missing_shape_gives_none():
    old = 'center=(0.861,-0.012,0.371) height=0.101 size=(0.104,0.099) plane=0.498 pixels=2890 tilt=0.4'
    assert grasp_features(parse_info(old), (0.85, 0.0)) is None
    assert grasp_features({}, (0.85, 0.0)) is None


def make_data(n, seed):
    """각도가 크거나 멀리 있으면 실패하기 쉬운 가짜 자료."""
    rng = np.random.default_rng(seed)
    X = np.zeros((n, len(FEATURES)))
    X[:, FEATURES.index('height')] = rng.uniform(0.085, 0.125, n)
    X[:, FEATURES.index('rect_short')] = X[:, 0]
    X[:, FEATURES.index('rect_long')] = X[:, 0] + rng.uniform(0, 0.01, n)
    angle = X[:, FEATURES.index('angle')] = rng.uniform(0, 45, n)
    X[:, FEATURES.index('fill')] = rng.uniform(0.8, 1.0, n)
    X[:, FEATURES.index('size_u')] = X[:, FEATURES.index('size_v')] = X[:, 0]
    reach = X[:, FEATURES.index('reach')] = rng.uniform(0.55, 0.75, n)
    X[:, FEATURES.index('bearing')] = rng.uniform(0, 0.15, n)
    X[:, FEATURES.index('deviation')] = rng.uniform(0, 0.08, n)
    X[:, FEATURES.index('approach_height')] = rng.choice([0.10, 0.12, 0.15], n)
    p = sigmoid(3.0 - 0.12 * angle - 25.0 * (reach - 0.65))
    return X, (rng.uniform(0, 1, n) < p).astype(float)


def test_logistic_recovers_direction():
    rng = np.random.default_rng(0)
    X = rng.normal(size=(600, 2))
    y = (rng.uniform(size=600) < sigmoid(2.0 * X[:, 0] - 1.0 * X[:, 1])).astype(float)
    w = fit_logistic(X, y, l2=0.01)
    assert w[0] > 1.0 and w[1] < -0.4


def test_model_ranks_better_than_chance_on_unseen_data():
    X, y = make_data(500, 0)
    Xt, yt = make_data(300, 1)
    model = GraspModel().fit(X, y)
    assert roc_auc(yt, model.baseline(Xt)) > 0.7
    assert roc_auc(yt, model.predict_many(Xt)) > 0.7
    assert brier(yt, model.predict_many(Xt)) < brier(yt, np.full(len(yt), y.mean()))


def test_predict_returns_probability_and_source():
    X, y = make_data(300, 2)
    model = GraspModel().fit(X, y)
    p, source = model.predict(X[0])
    assert 0.0 <= p <= 1.0
    assert source == ('xgboost' if xgboost else 'baseline')
    far = X[0].copy()
    far[FEATURES.index('reach')] = 3.0                  # 학습 범위를 한참 벗어난 입력은 기준선으로
    assert model.predict(far)[1] == 'baseline'
    bad = X[0].copy()
    bad[0] = float('nan')
    assert model.predict(bad) == (pytest.approx(y.mean()), 'baseline')


def test_single_class_trains_baseline_only():
    X, _ = make_data(60, 3)
    model = GraspModel().fit(X, np.ones(60))
    assert model.booster is None
    assert model.predict(X[0])[0] > 0.9


def test_save_and_load_round_trip(tmp_path):
    X, y = make_data(200, 4)
    model = GraspModel().fit(X, y)
    path = tmp_path / 'grasp.pkl'
    model.save(path)
    loaded = GraspModel.load(path)
    assert loaded.predict(X[5])[0] == pytest.approx(model.predict(X[5])[0])


def test_roc_auc_known_values():
    assert roc_auc([0, 0, 1, 1], [0.1, 0.2, 0.8, 0.9]) == 1.0
    assert roc_auc([1, 1, 0, 0], [0.1, 0.2, 0.8, 0.9]) == 0.0
    assert roc_auc([0, 1, 0, 1], [0.5, 0.5, 0.5, 0.5]) == 0.5
    assert math.isnan(roc_auc([1, 1], [0.2, 0.3]))


def test_brier_and_calibration():
    assert brier([1, 0], [1.0, 0.0]) == 0.0
    assert brier([1, 0], [0.5, 0.5]) == 0.25
    y = np.array([1, 1, 1, 0] * 25)
    rows = calibration(y, np.full(100, 0.75))
    assert len(rows) == 1 and rows[0][2] == 100 and rows[0][4] == 0.75
    assert calibration_error(y, np.full(100, 0.75)) == pytest.approx(0.0)
    assert calibration_error(y, np.full(100, 0.25)) == pytest.approx(0.5)


def test_turned_features_describe_the_box_as_the_turned_gripper_sees_it():
    from ts_grasp_ml.features import turned_features
    row = grasp_features(parse_info(INFO.replace('angle=3.5', 'angle=30.0')), (0.85, 0.0))
    fixed, turned = dict(zip(FEATURES, row)), dict(zip(FEATURES, turned_features(row, -30.0)))
    assert fixed['turn'] == 0.0 and fixed['angle'] == 30.0
    assert turned['turn'] == 30.0 and turned['angle'] == 0.0
    assert (turned['size_u'], turned['size_v']) == (fixed['rect_long'], fixed['rect_short'])
    assert turned['reach'] == fixed['reach'] and turned['height'] == fixed['height']


def test_read_grasps_turns_rows_grasped_as_aligned(tmp_path):
    import csv

    from ts_grasp_ml.features import OBSERVED
    from ts_grasp_ml.train import read_grasps
    row = dict(zip(OBSERVED, grasp_features(parse_info(INFO.replace('angle=3.5', 'angle=30.0')), (0.85, 0.0))))
    paths = []
    for name, extra in (('old.csv', {}), ('new.csv', dict(candidate_used='aligned', grasp_yaw_deg='-30.0'))):
        paths.append(str(tmp_path / name))
        with open(paths[-1], 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=['has_features', 'success'] + OBSERVED + list(extra))
            writer.writeheader()
            writer.writerow(dict(row, has_features=1, success=1, **extra))
            writer.writerow(dict(row, has_features=0, success=0, **extra))
    X, y = read_grasps(','.join(paths))
    assert X.shape == (2, len(FEATURES)) and list(y) == [1.0, 1.0]
    turn, angle = FEATURES.index('turn'), FEATURES.index('angle')
    assert (X[0][turn], X[0][angle]) == (0.0, 30.0)          # 후보 기록이 없는 옛 자료는 고정 방향
    assert (X[1][turn], X[1][angle]) == (30.0, 0.0)
