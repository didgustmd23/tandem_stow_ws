"""집기 성공 확률 모델: 기준선(로지스틱 회귀) + XGBoost 분류.

기준선은 특징의 선형 결합으로 확률을 낸다. XGBoost가 없거나 입력이 학습 범위를 벗어나면 기준선의 값을 쓴다.
출력은 0~1의 확률과 그 출처('xgboost' 또는 'baseline')다. 이 값은 참고용이다: 집을지 말지는 조작 서버와
작업 관리가 정하고, 실패는 조작 서버의 보유 확인이 가려낸다.
"""
import pickle

import numpy as np

from ts_grasp_ml.features import FEATURES

try:
    import xgboost
except ImportError:          # 가상환경을 만들지 않았다(scripts/setup_venv.sh). 기준선만 쓴다
    xgboost = None


def sigmoid(z):
    return 1.0 / (1.0 + np.exp(-np.clip(z, -30.0, 30.0)))


def fit_logistic(X, y, l2=1.0, steps=60):
    """표준화한 입력에 대한 로지스틱 회귀(뉴턴법, L2 규제). 계수(절편이 끝에 온다)를 돌려준다."""
    A = np.hstack([X, np.ones((len(X), 1))])
    w = np.zeros(A.shape[1])
    penalty = np.eye(A.shape[1]) * l2
    penalty[-1, -1] = 0.0                      # 절편은 규제하지 않는다
    for _ in range(steps):
        p = sigmoid(A @ w)
        gradient = A.T @ (p - y) + penalty @ w
        hessian = (A * (p * (1 - p))[:, None]).T @ A + penalty + np.eye(A.shape[1]) * 1e-6
        step = np.linalg.solve(hessian, gradient)
        w -= step
        if np.abs(step).max() < 1e-6:
            break
    return w


class GraspModel:
    def __init__(self):
        self.features = list(FEATURES)
        self.mean = self.scale = self.coef = None
        self.low = self.high = None
        self.booster = None
        self.base_rate = 0.5

    def fit(self, X, y, rounds=200, depth=3, seed=0):
        X, y = np.asarray(X, dtype=float), np.asarray(y, dtype=float)
        self.mean, self.scale = X.mean(axis=0), np.maximum(X.std(axis=0), 1e-6)
        self.low, self.high = X.min(axis=0), X.max(axis=0)
        self.base_rate = float(y.mean())
        self.coef = fit_logistic((X - self.mean) / self.scale, y)
        self.booster = None
        if xgboost is not None and 0 < y.sum() < len(y):
            # 얕은 나무와 낮은 학습률, 큰 잎 크기: 자료가 수백 건이라 과적합하기 쉽다
            params = dict(objective='binary:logistic', max_depth=depth, eta=0.05, subsample=0.8, colsample_bytree=0.8,
                          min_child_weight=3.0, reg_lambda=2.0, seed=seed, verbosity=0, nthread=2)
            self.booster = xgboost.train(params, xgboost.DMatrix(X, label=y), num_boost_round=rounds)
        return self

    def baseline(self, X):
        X = np.asarray(X, dtype=float).reshape(-1, len(self.features))
        return sigmoid(np.hstack([(X - self.mean) / self.scale, np.ones((len(X), 1))]) @ self.coef)

    def predict(self, x):
        """집기 하나의 특징 → (성공 확률, 출처)."""
        x = np.asarray(x, dtype=float).reshape(1, -1)
        if not np.all(np.isfinite(x)):
            return self.base_rate, 'baseline'
        base = float(self.baseline(x)[0])
        if self.booster is None or xgboost is None:
            return base, 'baseline'
        span = np.maximum(self.high - self.low, 1e-6)
        if np.any(x[0] < self.low - 0.25 * span) or np.any(x[0] > self.high + 0.25 * span):
            return base, 'baseline'                # 본 적 없는 종류의 집기
        return float(self.booster.predict(xgboost.DMatrix(x))[0]), 'xgboost'

    def predict_many(self, X):
        return np.array([self.predict(x)[0] for x in np.asarray(X, dtype=float)])

    def importance(self):
        if self.booster is None:
            return {}
        gain = self.booster.get_score(importance_type='total_gain')
        total = sum(gain.values()) or 1.0
        return {name: gain.get(f'f{i}', 0.0) / total for i, name in enumerate(self.features)}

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


def roc_auc(y, score):
    """ROC 곡선 아래 넓이. 성공 하나와 실패 하나를 뽑았을 때 성공 쪽 점수가 더 높을 확률이다(같으면 반).
    한쪽만 있으면 정의되지 않아 nan."""
    y, score = np.asarray(y, dtype=float), np.asarray(score, dtype=float)
    pos, neg = score[y > 0.5], score[y <= 0.5]
    if len(pos) == 0 or len(neg) == 0:
        return float('nan')
    order = np.argsort(score, kind='mergesort')
    ranks = np.empty(len(score))
    ranks[order] = np.arange(1, len(score) + 1)
    for value in np.unique(score):                 # 같은 점수는 평균 순위로
        same = score == value
        if same.sum() > 1:
            ranks[same] = ranks[same].mean()
    return float((ranks[y > 0.5].sum() - len(pos) * (len(pos) + 1) / 2) / (len(pos) * len(neg)))


def brier(y, probability):
    """확률 예측의 평균 제곱 오차. 0이 가장 좋고, 늘 0.5라고 답하면 0.25다."""
    y, probability = np.asarray(y, dtype=float), np.asarray(probability, dtype=float)
    return float(((probability - y) ** 2).mean())


def calibration(y, probability, bins=5):
    """확률 구간별 (구간 아래, 구간 위, 건수, 예측 평균, 실제 성공률). 보정 상태를 본다: 둘이 가까울수록 좋다."""
    y, probability = np.asarray(y, dtype=float), np.asarray(probability, dtype=float)
    rows = []
    for k in range(bins):
        low, high = k / bins, (k + 1) / bins
        inside = (probability >= low) & ((probability < high) | (k == bins - 1))
        if inside.any():
            rows.append((low, high, int(inside.sum()), float(probability[inside].mean()), float(y[inside].mean())))
    return rows


def calibration_error(y, probability, bins=5):
    """구간별 |예측 평균 - 실제 성공률|의 건수 가중 평균(ECE)."""
    rows = calibration(y, probability, bins)
    total = sum(r[2] for r in rows) or 1
    return float(sum(r[2] * abs(r[3] - r[4]) for r in rows) / total)
