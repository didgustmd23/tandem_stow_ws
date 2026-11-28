"""집기 성공 확률 모델을 학습하고 평가한다.

사용: ros2 run ts_grasp_ml train --grasps log/grasps.csv[,다른.csv,...] [--model models/grasp_a200.pkl] [--folds 5] [--test log/grasps_test.csv]
  grasps.csv는 scripts/collect_grasps.py가 만든다: 집기마다 특징(features.FEATURES)과 결과(success).
평가(설계 4.3절과 10절: ROC-AUC, 성공률, 예측 확률의 보정 상태)
  자료를 folds 묶음으로 나눠, 한 묶음을 빼고 학습한 모델로 그 묶음을 예측하기를 돌아가며 한다. 기준선(로지스틱 회귀)과
  XGBoost를 같은 묶음으로 견준다. --test를 주면 학습에 쓰지 않은 그 자료로도 잰다. 끝으로 전체 자료로 학습한 모델을 저장한다.
"""
import argparse
import csv

import numpy as np

from ts_grasp_ml.features import FEATURES, OBSERVED, turned_features
from ts_grasp_ml.model import GraspModel, brier, calibration, calibration_error, roc_auc, xgboost


def read_grasps(paths):
    """(특징 행렬, 성공 여부). 인식 결과가 있어 특징을 만들 수 있었던 집기만. paths는 쉼표로 이은 파일들.
    서버가 상자에 맞춰 돌려 집은 줄(candidate_used = aligned)은 돌린 집기의 특징으로 바꿔 읽는다."""
    X, y = [], []
    for path in filter(None, paths.split(',')):
        with open(path) as f:
            for row in csv.DictReader(f):
                if row.get('has_features') != '1':
                    continue
                values = dict.fromkeys(FEATURES, 0.0)
                values.update({name: float(row[name]) for name in OBSERVED})
                x = [values[name] for name in FEATURES]
                if row.get('candidate_used') == 'aligned':
                    x = turned_features(x, float(row['grasp_yaw_deg']))
                X.append(x)
                y.append(float(row['success']))
    return np.array(X).reshape(-1, len(FEATURES)), np.array(y)


def cross_validate(X, y, folds, seed=0):
    """묶음별로 빼고 학습해 예측한 확률: (기준선, XGBoost)."""
    order = np.random.default_rng(seed).permutation(len(y))
    base, boost = np.zeros(len(y)), np.zeros(len(y))
    for k in range(folds):
        test = order[k::folds]
        train = np.setdiff1d(order, test)
        model = GraspModel().fit(X[train], y[train])
        base[test] = model.baseline(X[test])
        boost[test] = model.predict_many(X[test])
    return base, boost


def report(title, y, base, boost):
    print(f'{title} ({len(y)}건, 성공률 {y.mean() * 100:.0f}%)')
    print(f'  {"":12s} {"ROC-AUC":>8s} {"Brier":>7s} {"보정 오차":>8s}')
    always = np.full(len(y), y.mean())
    for name, p in (('성공률만', always), ('기준선', base), ('XGBoost', boost)):
        print(f'  {name:12s} {roc_auc(y, p):8.3f} {brier(y, p):7.3f} {calibration_error(y, p):8.3f}')
    print('  XGBoost의 확률 구간별 실제 성공률')
    for low, high, n, predicted, actual in calibration(y, boost):
        print(f'    {low:.1f}~{high:.1f}: {n:4d}건, 예측 평균 {predicted:.2f}, 실제 {actual:.2f}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--grasps', required=True)
    ap.add_argument('--model', default='models/grasp_a200.pkl')
    ap.add_argument('--folds', type=int, default=5)
    ap.add_argument('--test', default='')
    args = ap.parse_args()
    X, y = read_grasps(args.grasps)
    if len(y) < 40 or y.sum() < 8 or (1 - y).sum() < 8:
        print(f'집기 {len(y)}건(성공 {int(y.sum())}, 실패 {int((1 - y).sum())}). 40건 이상, 성공과 실패가 각각 8건 이상이어야 학습한다')
        return 1
    turn = X[:, FEATURES.index('turn')] > 0
    print(f'고정 방향 {int((~turn).sum())}건(성공률 {y[~turn].mean() * 100:.0f}%)'
          + (f', 돌린 집기 {int(turn.sum())}건(성공률 {y[turn].mean() * 100:.0f}%)' if turn.any() else ''))
    print(f'XGBoost {"있음 " + xgboost.__version__ if xgboost else "없음: 기준선만 학습한다"}')
    base, boost = cross_validate(X, y, args.folds)
    report(f'{args.folds}겹 교차 검증', y, base, boost)
    model = GraspModel().fit(X, y)
    if args.test:
        Xt, yt = read_grasps(args.test)
        if len(yt):
            report('학습에 쓰지 않은 자료', yt, model.baseline(Xt), model.predict_many(Xt))
    importance = sorted(model.importance().items(), key=lambda kv: -kv[1])
    if importance:
        print('특징별 기여(이득 비율): ' + ', '.join(f'{k} {v * 100:.0f}%' for k, v in importance if v >= 0.01))
    model.save(args.model)
    print(f'저장: {args.model}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
