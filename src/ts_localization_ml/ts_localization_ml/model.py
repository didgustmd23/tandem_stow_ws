"""위치 이상 탐지 모델: Isolation Forest + 판정 기준값 + 특징별 정상 범위.

제어 이상 탐지(ts_control_ml)와 같은 구성이다. 한 구간은 다음 둘 중 하나면 이상이다.
  1) 숲 점수가 기준값(학습 자료 점수의 분위수)을 넘는다 — 여러 특징이 함께 어긋난 것
  2) 어느 특징 하나가 학습 자료의 정상 범위를 벗어난다 — 특징 하나만 크게 어긋난 것
숲은 ts_control_ml의 직접 구현(numpy)을 그대로 쓴다.
"""
import pickle

import numpy as np

from ts_control_ml.iforest import IsolationForest
from ts_localization_ml.features import FEATURES


class LocalizationModel:
    def __init__(self):
        self.forest = None
        self.threshold = 1.0
        self.low, self.high = None, None
        self.median, self.spread = None, None
        self.train_count = 0
        self.features = list(FEATURES)

    def fit(self, X, quantile=0.99, range_quantile=0.001, margin=0.25):
        """정상 자료 X(구간 × 특징)로 학습한다. 정상 범위는 학습 자료의 양 끝 분위수에서 흩어짐의 margin배만큼 넓힌다
        (학습 때 본 최댓값을 간신히 넘는 정상 구간까지 이상으로 잡지 않도록)."""
        X = np.asarray(X, dtype=float)
        self.forest = IsolationForest(n_estimators=200, max_samples=256, random_state=0).fit(X)
        self.threshold = float(np.quantile(self.score(X), quantile))
        self.median = np.median(X, axis=0)
        self.spread = np.maximum(1.4826 * np.median(np.abs(X - self.median), axis=0), 1e-3)
        low, high = np.quantile(X, range_quantile, axis=0), np.quantile(X, 1.0 - range_quantile, axis=0)
        width = np.maximum(high - low, self.spread)
        self.low, self.high = low - margin * width, high + margin * width
        self.train_count = len(X)
        return self

    def score(self, X):
        """0~1의 이상 점수(클수록 이상)."""
        return self.forest.anomaly_score(np.atleast_2d(np.asarray(X, dtype=float)))

    def outside(self, X):
        X = np.atleast_2d(np.asarray(X, dtype=float))
        return (X < self.low) | (X > self.high)

    def anomalous(self, X):
        return (self.score(X) > self.threshold) | self.outside(X).any(axis=1)

    def furthest(self, x):
        """정상에서 가장 멀리 벗어난 특징의 이름과 그 정도(흩어짐의 몇 배인가)."""
        z = np.abs((np.asarray(x, dtype=float) - self.median) / self.spread)
        i = int(np.argmax(z))
        return self.features[i], float(z[i])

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
