"""제어 이상 탐지 모델: Isolation Forest + 판정 기준값 + 진단용 기준 통계. 학습·저장·불러오기·점수 계산.

입력은 언제나 전체 특징 벡터(features.FEATURES 순서)이고, 모델은 그 가운데 features.MODEL_FEATURES만 본다.
"""
import pickle

import numpy as np

from ts_control_ml.features import FEATURES, MODEL_FEATURES

try:                                               # scikit-learn이 있으면 그것을, 없으면 같은 알고리즘의 직접 구현을 쓴다
    from sklearn.ensemble import IsolationForest as SkForest
except ImportError:
    SkForest = None
from ts_control_ml.iforest import IsolationForest as OwnForest


class ControlModel:
    def __init__(self):
        self.forest, self.backend = None, ''
        self.threshold = 1.0
        self.median, self.spread = None, None      # 학습 자료의 특징별 중앙값과 흩어짐(진단용)
        self.train_count = 0
        self.all_features, self.features = list(FEATURES), list(MODEL_FEATURES)
        self.columns = [FEATURES.index(name) for name in MODEL_FEATURES]

    def pick(self, X):
        return np.atleast_2d(np.asarray(X, dtype=float))[:, self.columns]

    def fit(self, X, quantile=0.97, backend='auto'):
        """정상 자료 X(구간 × 전체 특징)로 학습한다. 기준값은 학습 자료 점수의 quantile 분위수다
        (학습 자료의 (1 − quantile)만큼만 그 위에 있다)."""
        Z = self.pick(X)
        if backend == 'auto':
            backend = 'sklearn' if SkForest is not None else 'numpy'
        self.backend = backend
        self.forest = (SkForest(n_estimators=200, max_samples=min(256, len(Z)), random_state=0) if backend == 'sklearn'
                       else OwnForest(n_estimators=200, max_samples=256, random_state=0)).fit(Z)
        self.threshold = float(np.quantile(self.score(X), quantile))
        self.median = np.median(Z, axis=0)
        self.spread = np.maximum(1.4826 * np.median(np.abs(Z - self.median), axis=0), 1e-3)
        self.train_count = len(Z)
        return self

    def score(self, X):
        """0~1의 이상 점수(클수록 이상)."""
        Z = self.pick(X)
        return -self.forest.score_samples(Z) if self.backend == 'sklearn' else self.forest.anomaly_score(Z)

    def furthest(self, x):
        """학습 자료의 보통 값에서 가장 멀리 벗어난 특징의 이름(진단용. 판정에는 쓰지 않는다)."""
        return self.features[int(np.argmax(np.abs((self.pick(x)[0] - self.median) / self.spread)))]

    def save(self, path):
        with open(path, 'wb') as f:
            pickle.dump(self, f)

    @staticmethod
    def load(path):
        with open(path, 'rb') as f:
            model = pickle.load(f)
        if getattr(model, 'all_features', None) != list(FEATURES) or model.features != list(MODEL_FEATURES):
            raise ValueError('모델의 특징 구성이 지금 코드와 다르다 — 다시 학습해야 한다')
        return model
