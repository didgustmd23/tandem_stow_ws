"""제어 이상 탐지 모델: Isolation Forest + 판정 기준값 + 특징별 정상 범위 + 진단용 기준 통계. 학습·저장·불러오기·판정.

한 구간은 다음 둘 중 하나면 이상이다(anomalous).
  1) 숲 점수가 기준값을 넘는다 — 여러 특징이 함께 어긋난 것을 잡는다.
  2) 어느 특징 하나가 학습 자료의 정상 범위를 벗어난다 — 특징 하나만 크게 어긋난 것을 잡는다.
2)를 둔 이유: Isolation Forest는 특징 하나만 벗어난 점에 높은 점수를 주지 못한다. 구동력이 절반이 된 고장(v_gain이 내내 0.5,
정상은 0.9~1.1)의 점수가 기준값 바로 근처(0.61~0.62 대 0.62)에 걸려, 학습 자료가 조금 달라지면 통째로 놓쳤다(2026-11-20).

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
        self.low, self.high = None, None           # 특징별 정상 범위(학습 자료의 양 끝 분위수)
        self.median, self.spread = None, None      # 학습 자료의 특징별 중앙값과 흩어짐(진단용)
        self.train_count = 0
        self.all_features, self.features = list(FEATURES), list(MODEL_FEATURES)
        self.columns = [FEATURES.index(name) for name in MODEL_FEATURES]

    def pick(self, X):
        return np.atleast_2d(np.asarray(X, dtype=float))[:, self.columns]

    def fit(self, X, quantile=0.99, backend='auto', range_quantile=0.001):
        """정상 자료 X(구간 × 전체 특징)로 학습한다. 기준값은 학습 자료 점수의 quantile 분위수다
        (학습 자료의 (1 − quantile)만큼만 그 위에 있다).

        분위 0.99는 2026-11-20 기록 세 벌(정상 주행 100초·300초·300초, 고장 주입 한 벌)로 골랐다. 0.97에서는 학습 4분이
        다 덮지 못한 드문 정상 기동(큰 선회, 출발 직후)이 정상 구간의 2~8%를 이상으로 만들어 경보까지 갔다.
        0.99에서는 0.7~2.5%로 줄고, 고장 구간에서 이상으로 보는 비율은 조금만 준다(구동력 저하 99% → 95%, 응답 지연 50% → 41%)."""
        Z = self.pick(X)
        if backend == 'auto':
            backend = 'sklearn' if SkForest is not None else 'numpy'
        self.backend = backend
        self.forest = (SkForest(n_estimators=200, max_samples=min(256, len(Z)), random_state=0) if backend == 'sklearn'
                       else OwnForest(n_estimators=200, max_samples=256, random_state=0)).fit(Z)
        self.threshold = float(np.quantile(self.score(X), quantile))
        # 정상 범위: 학습 자료의 아래 0.1% ~ 위 0.1% 사이. 자료가 천 개 미만이면 사실상 최솟값~최댓값이다.
        # 0.2%로 잡았을 때는 새 실행의 정상 구간 6~9%가 범위 밖으로 나와 너무 민감했다(2026-11-20).
        self.low, self.high = np.quantile(Z, range_quantile, axis=0), np.quantile(Z, 1.0 - range_quantile, axis=0)
        self.median = np.median(Z, axis=0)
        self.spread = np.maximum(1.4826 * np.median(np.abs(Z - self.median), axis=0), 1e-3)
        self.train_count = len(Z)
        return self

    def score(self, X):
        """0~1의 이상 점수(클수록 이상)."""
        Z = self.pick(X)
        return -self.forest.score_samples(Z) if self.backend == 'sklearn' else self.forest.anomaly_score(Z)

    def outside(self, X):
        """구간마다: 어느 특징이든 정상 범위를 벗어났는가."""
        Z = self.pick(X)
        return ((Z < self.low) | (Z > self.high)).any(axis=1)

    def anomalous(self, X):
        """구간마다의 판정: 숲 점수가 기준값을 넘거나 특징 하나가 정상 범위를 벗어났다."""
        return (self.score(X) > self.threshold) | self.outside(X)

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
        if getattr(model, 'low', None) is None:
            raise ValueError('특징별 정상 범위가 없는 옛 모델이다 — 다시 학습해야 한다')
        return model
