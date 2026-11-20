"""Isolation Forest (Liu, Ting, Zhou 2008)의 numpy 구현.

scikit-learn이 설치돼 있지 않은 환경에서도 돌도록 직접 넣었다. scikit-learn이 있으면 model.py가 그쪽을 쓴다.
원리: 무작위로 고른 특징을 무작위 값으로 가르기를 반복하면, 드문 점일수록 적은 횟수로 혼자 떨어져 나온다.
여러 나무에서 그 깊이의 평균이 얕을수록 이상에 가깝다.
"""
import math

import numpy as np

EULER = 0.5772156649


def average_path(n):
    """n개 점으로 만든 이진 탐색 나무에서 탐색이 실패할 때까지의 평균 깊이(논문의 c(n))."""
    if n <= 1:
        return 0.0
    if n == 2:
        return 1.0
    return 2.0 * (math.log(n - 1) + EULER) - 2.0 * (n - 1) / n


class IsolationForest:
    def __init__(self, n_estimators=200, max_samples=256, random_state=0):
        self.n_estimators, self.max_samples, self.random_state = n_estimators, max_samples, random_state
        self.trees, self.sample_size = [], 0

    def fit(self, X):
        X = np.asarray(X, dtype=float)
        rng = np.random.default_rng(self.random_state)
        self.sample_size = min(self.max_samples, len(X))
        limit = math.ceil(math.log2(max(self.sample_size, 2)))
        self.trees = [self._grow(X[rng.choice(len(X), self.sample_size, replace=False)], 0, limit, rng)
                      for _ in range(self.n_estimators)]
        return self

    def _grow(self, X, depth, limit, rng):
        """나무 한 그루. 잎은 ('leaf', 점 수), 가지는 (특징 번호, 가르는 값, 왼쪽, 오른쪽)."""
        if depth >= limit or len(X) <= 1:
            return ('leaf', len(X))
        low, high = X.min(axis=0), X.max(axis=0)
        usable = np.flatnonzero(high > low)
        if len(usable) == 0:                       # 남은 점이 모두 같다
            return ('leaf', len(X))
        feature = int(rng.choice(usable))
        split = float(rng.uniform(low[feature], high[feature]))
        left = X[:, feature] < split
        return (feature, split, self._grow(X[left], depth + 1, limit, rng), self._grow(X[~left], depth + 1, limit, rng))

    @staticmethod
    def _depth(tree, x):
        depth = 0
        while tree[0] != 'leaf':
            tree = tree[2] if x[tree[0]] < tree[1] else tree[3]
            depth += 1
        return depth + average_path(tree[1])       # 잎에 남은 점 수만큼 더 내려갔을 깊이를 보탠다

    def anomaly_score(self, X):
        """점마다 0~1의 이상 점수. 1에 가까울수록 이상, 0.5 근처면 보통."""
        X = np.atleast_2d(np.asarray(X, dtype=float))
        c = average_path(self.sample_size)
        mean_depth = np.array([np.mean([self._depth(t, x) for t in self.trees]) for x in X])
        return np.power(2.0, -mean_depth / c)
