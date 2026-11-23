"""이동시간 예측 모델(설계 4.4절): 기존 방식(선형식) + XGBoost.

예측은 배정 판단의 참고값이다. 설계의 요구대로, 모델이 없거나 입력이 빠졌거나 예측이 이상하면 기존 방식으로 돌아간다.
  기존 방식   소요 시간 = a × 경로 길이 + b × 회전량 + c   (절대 오차가 가장 작게 맞춘 선형식)
  XGBoost     기존 방식이 남긴 오차를 features.FEATURES 전체로 배운다. 예측 = 기존 방식 + XGBoost가 본 오차

둘 다 절대 오차를 줄이도록 학습한다. 첫 수집(2026-11-23, 144구간)에서 구간의 11%가 주행 중 멈칫해 30~60초 더 걸렸다.
그것은 출발 전에 알 수 없고, 제곱 오차로 학습하면 그 몇 구간에 끌려가 나머지 구간의 예측이 모두 나빠진다
(5묶음 교차 평가의 MAE: 최소제곱 선형식 8.5초, 제곱 오차 XGBoost 9.4초 / 절대 오차 선형식 6.9초, 그 위에 XGBoost 6.3초).

predict()는 (예측 초, 출처)를 돌려준다. 출처는 'xgboost' 또는 'baseline'이다.
"""
import pickle

import numpy as np

from ts_eta_ml.features import FEATURES

try:                                               # 전용 가상환경(.venv)에 있다. 없으면 기존 방식만 쓴다
    import xgboost
except ImportError:
    xgboost = None

LENGTH, TURNS = FEATURES.index('path_length'), [FEATURES.index(n) for n in ('turn_sum', 'start_turn', 'end_turn')]


def least_absolute(A, y, iterations=50):
    """절대 오차가 가장 작은 선형식의 계수(가중을 고쳐 가며 최소제곱을 되풀이한다)."""
    w = np.linalg.lstsq(A, y, rcond=None)[0]
    for _ in range(iterations):
        r = np.maximum(np.abs(y - A @ w), 1e-3) ** 0.5
        w = np.linalg.lstsq(A / r[:, None], y / r, rcond=None)[0]
    return w


def baseline_inputs(X):
    X = np.atleast_2d(np.asarray(X, dtype=float))
    return np.column_stack([X[:, LENGTH], X[:, TURNS].sum(axis=1), np.ones(len(X))])


class EtaModel:
    def __init__(self):
        self.coef = None                           # 기존 방식의 계수 (길이당 초, 라디안당 초, 상수)
        self.booster = None
        self.features = list(FEATURES)
        self.train_count = 0
        self.low, self.high = None, None           # 학습 자료의 특징 범위: 벗어난 입력에는 XGBoost를 쓰지 않는다
        self.max_seen = 0.0

    def fit(self, X, y, rounds=150):
        X, y = np.asarray(X, dtype=float), np.asarray(y, dtype=float)
        self.coef = least_absolute(baseline_inputs(X), y)
        self.low, self.high, self.max_seen, self.train_count = X.min(axis=0), X.max(axis=0), float(y.max()), len(y)
        if xgboost is not None:
            # xgboost의 자체 학습 함수를 쓴다(XGBRegressor는 scikit-learn이 있어야 한다)
            # 자료가 수백 개라 얕게, 천천히 배우게 둔다. 배우는 것은 기존 방식이 남긴 오차다
            params = dict(max_depth=2, eta=0.05, subsample=0.8, min_child_weight=5, objective='reg:absoluteerror',
                          seed=0, nthread=2, verbosity=0)
            residual = y - baseline_inputs(X) @ self.coef
            self.booster = xgboost.train(params, xgboost.DMatrix(X, label=residual), num_boost_round=rounds)
        return self

    def importance(self):
        """특징별로 XGBoost가 얻은 이득의 비율(합 1). 모델이 없으면 빈 사전."""
        if self.booster is None:
            return {}
        gain = self.booster.get_score(importance_type='total_gain')
        total = sum(gain.values()) or 1.0
        return {name: gain.get(f'f{i}', 0.0) / total for i, name in enumerate(self.features)}

    def baseline(self, X):
        return np.maximum(baseline_inputs(X) @ self.coef, 0.0)

    def predict(self, x):
        """구간 하나의 특징 → (예측 초, 출처). 모델이 없거나 입력이 학습 범위 밖이면 기존 방식."""
        x = np.asarray(x, dtype=float).reshape(1, -1)
        base = float(self.baseline(x)[0])
        if self.booster is None or xgboost is None or not np.all(np.isfinite(x)):
            return base, 'baseline'
        span = np.maximum(self.high - self.low, 1e-6)
        if np.any(x[0] < self.low - 0.25 * span) or np.any(x[0] > self.high + 0.25 * span):
            return base, 'baseline'                # 본 적 없는 종류의 구간
        value = base + float(self.booster.predict(xgboost.DMatrix(x))[0])
        if not np.isfinite(value) or value <= 0.0 or value > 3.0 * self.max_seen:
            return base, 'baseline'                # 말이 안 되는 예측
        return value, 'xgboost'

    def predict_many(self, X):
        return np.array([self.predict(x)[0] for x in np.asarray(X, dtype=float)])

    def save(self, path):
        with open(path, 'wb') as f:
            pickle.dump(self.__dict__, f)

    @classmethod
    def load(cls, path):
        m = cls()
        with open(path, 'rb') as f:
            m.__dict__.update(pickle.load(f))
        if m.features != list(FEATURES):
            raise ValueError('모델의 특징 목록이 지금 코드와 다르다. 다시 학습해야 한다')
        return m


def errors(y, predicted):
    """(MAE, RMSE, 평균 절대 백분율 오차)"""
    y, predicted = np.asarray(y, dtype=float), np.asarray(predicted, dtype=float)
    e = predicted - y
    return float(np.abs(e).mean()), float(np.sqrt((e ** 2).mean())), float((np.abs(e) / np.maximum(y, 1.0)).mean() * 100)
