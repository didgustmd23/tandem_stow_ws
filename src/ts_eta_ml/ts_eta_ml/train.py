"""이동시간 예측 모델을 학습하고 평가한다.

사용: ros2 run ts_eta_ml train --legs log/legs.csv [--model models/eta_a200.pkl] [--folds 5]
  legs.csv는 scripts/collect_legs.py가 만든다: 구간마다 특징(features.FEATURES), 걸린 시간(duration_s, 시뮬레이션 시각),
  성공 여부(success).
평가(설계 4.4절: MAE, RMSE)
  성공한 구간만 쓴다. 오차의 기준은 절대 오차다(MAE). 자료를 folds 묶음으로 나눠, 한 묶음을 빼고 학습한 모델로 그 묶음을 예측하기를 돌아가며 한다
  (모든 구간이 한 번씩 "처음 보는 구간"으로 평가된다). 기존 방식(선형식)과 XGBoost를 같은 묶음으로 견준다.
  끝으로 전체 자료로 학습한 모델을 저장한다.
"""
import argparse
import csv
import sys

import numpy as np

from ts_eta_ml.features import FEATURES
from ts_eta_ml.model import EtaModel, errors, xgboost


def read_legs(path):
    """(특징 행렬, 걸린 시간, 로봇 이름 목록). 성공한 구간만."""
    X, y, robots = [], [], []
    with open(path) as f:
        for row in csv.DictReader(f):
            if row.get('success') != '1':
                continue
            X.append([float(row[name]) for name in FEATURES])
            y.append(float(row['duration_s']))
            robots.append(row.get('robot', ''))
    return np.array(X), np.array(y), robots


def cross_validate(X, y, folds, seed=0):
    """묶음별로 빼고 학습해 예측한 값: (기존 방식의 예측, XGBoost의 예측, XGBoost를 실제로 쓴 비율)."""
    order = np.random.default_rng(seed).permutation(len(y))
    base, boost, used = np.zeros(len(y)), np.zeros(len(y)), 0
    for k in range(folds):
        test = order[k::folds]
        train = np.setdiff1d(order, test)
        model = EtaModel().fit(X[train], y[train])
        base[test] = model.baseline(X[test])
        for i in test:
            boost[i], source = model.predict(X[i])
            used += source == 'xgboost'
    return base, boost, used / len(y)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--legs', required=True)
    ap.add_argument('--model', default='models/eta_a200.pkl')
    ap.add_argument('--folds', type=int, default=5)
    args = ap.parse_args()
    X, y, robots = read_legs(args.legs)
    if len(y) < 30:
        print(f'성공한 구간이 {len(y)}개뿐이다. 30개는 있어야 학습한다')
        return 1
    print(f'구간 {len(y)}개 (걸린 시간 {y.min():.1f}~{y.max():.1f}초, 평균 {y.mean():.1f}초, 경로 길이 평균 {X[:, 0].mean():.1f} m), '
          f'XGBoost {"있음 " + xgboost.__version__ if xgboost else "없음: 기존 방식만 학습한다"}')
    base, boost, used = cross_validate(X, y, args.folds)
    naive = errors(y, np.full(len(y), y.mean()))
    b, x = errors(y, base), errors(y, boost)
    print(f'{args.folds}묶음 교차 평가 (처음 보는 구간에 대한 오차)')
    print(f'  {"":<24}{"MAE(초)":>9}{"RMSE(초)":>10}{"평균 오차율":>10}{"오차 중앙값":>10}')
    for name, e, p in (('평균값으로만 예측', naive, np.full(len(y), y.mean())), ('기존 방식(선형식)', b, base),
                       ('기존 방식 + XGBoost', x, boost)):
        print(f'  {name:<24}{e[0]:>9.2f}{e[1]:>10.2f}{e[2]:>9.1f}%{np.median(np.abs(p - y)):>9.2f}초')
    slow = y - base > 15.0
    print(f'  기존 방식보다 15초 넘게 더 걸린 구간 {int(slow.sum())}개({slow.mean():.0%}): 주행 중 멈칫한 구간으로, 출발 전 특징으로는 '
          f'예측되지 않는다. 그 구간을 뺀 MAE는 기존 방식 {errors(y[~slow], base[~slow])[0]:.2f}초, '
          f'XGBoost {errors(y[~slow], boost[~slow])[0]:.2f}초')
    print(f'  XGBoost를 실제로 쓴 구간 {used:.0%} (나머지는 학습 범위 밖이라 기존 방식으로 돌아감)')
    for kind, mask in (('통로를 건너는 구간', X[:, FEATURES.index('crosses_corridor')] > 0.5),
                       ('건너지 않는 구간', X[:, FEATURES.index('crosses_corridor')] < 0.5)):
        if mask.sum() >= 5:
            print(f'  {kind} {int(mask.sum())}개: 기존 방식 MAE {errors(y[mask], base[mask])[0]:.2f}초, '
                  f'XGBoost MAE {errors(y[mask], boost[mask])[0]:.2f}초')
    model = EtaModel().fit(X, y)
    model.save(args.model)
    print(f'전체 {len(y)}개로 학습해 저장: {args.model} (기존 방식: 길이 1 m당 {model.coef[0]:.2f}초, 회전 1 rad당 {model.coef[1]:.2f}초, '
          f'상수 {model.coef[2]:.2f}초)')
    if model.booster is not None:
        top = sorted(model.importance().items(), key=lambda p: -p[1])[:5]
        print('  XGBoost가 많이 쓴 특징: ' + ', '.join(f'{n} {g:.2f}' for n, g in top))
    better = x[0] < b[0]
    print(f'결론: XGBoost의 MAE가 기존 방식보다 {"작다" if better else "작지 않다"} ({x[0]:.2f}초 대 {b[0]:.2f}초)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
