"""위치 이상 탐지 모델을 정상 주행 기록으로 학습한다.

사용: ros2 run ts_localization_ml train --csv log/localization_features_robot_1.csv [다른 csv ...]
                                        [--model models/localization_iforest_a200.pkl] [--quantile 0.99]
  csv는 localization_monitor가 남긴 구간별 특징이다. 판정한 구간(evaluated=1)만 쓴다.
  --until 을 주면 그 시뮬레이션 시각까지의 구간만 쓴다(뒤쪽에 고장을 주입한 기록에서 정상 부분만 쓸 때).
"""
import argparse
import csv
import sys

import numpy as np

from ts_localization_ml.features import FEATURES
from ts_localization_ml.model import LocalizationModel


def read_features(path, until=None):
    rows = []
    with open(path) as f:
        for row in csv.DictReader(f):
            if row['evaluated'] != '1' or (until is not None and float(row['sim_time']) > until):
                continue
            x = [float(row[name]) for name in FEATURES]
            if np.all(np.isfinite(x)):
                rows.append(x)
    return np.array(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', nargs='+', required=True)
    ap.add_argument('--model', default='models/localization_iforest_a200.pkl')
    ap.add_argument('--quantile', type=float, default=0.99)
    ap.add_argument('--until', type=float)
    args = ap.parse_args()
    parts = [read_features(p, args.until) for p in args.csv]
    X = np.vstack([p for p in parts if len(p)])
    if len(X) < 200:
        print(f'판정 구간이 {len(X)}개뿐이다. 200개는 있어야 학습한다')
        return 1
    model = LocalizationModel().fit(X, quantile=args.quantile)
    model.save(args.model)
    flagged = model.anomalous(X).mean()
    print(f'학습 구간 {len(X)}개 ({", ".join(str(len(p)) for p in parts)}), 기준값 {model.threshold:.3f}, '
          f'학습 자료에서 이상으로 본 비율 {flagged:.1%} → {args.model}')
    print(f'  {"특징":<16}{"중앙값":>9}{"정상 범위":>22}')
    for name, med, low, high in zip(FEATURES, model.median, model.low, model.high):
        print(f'  {name:<16}{med:>9.3f}{low:>11.3f} ~ {high:<9.3f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
