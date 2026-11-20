"""제어 이상 탐지 모델을 학습한다. 입력은 control_monitor가 남긴 특징 기록(CSV), 그 가운데 정상 주행 구간만 쓴다.

사용: ros2 run ts_control_ml train --csv log/control_features_robot_2.csv [--csv ...] --out models/control_iforest_a200.pkl
                                   [--from 벽시계초] [--until 벽시계초] [--quantile 0.97] [--backend auto|numpy|sklearn]
판정하지 않는 구간(가만히 있던 구간)은 학습에서 뺀다.
"""
import argparse
import csv
import os
import sys

import numpy as np

from ts_control_ml.features import FEATURES
from ts_control_ml.model import ControlModel


def read_windows(paths, start=None, end=None):
    """기록에서 판정 대상 구간의 (벽시계 시각, 특징 벡터)들을 읽는다."""
    times, rows = [], []
    for path in paths:
        with open(path, newline='') as f:
            for row in csv.DictReader(f):
                t = float(row['wall_time'])
                if row['evaluated'] != '1' or (start is not None and t < start) or (end is not None and t > end):
                    continue
                times.append(t)
                rows.append([float(row[name]) for name in FEATURES])
    return np.array(times), np.array(rows)


def main():
    parser = argparse.ArgumentParser(description='제어 이상 탐지 모델 학습')
    parser.add_argument('--csv', action='append', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--from', dest='start', type=float)
    parser.add_argument('--until', dest='end', type=float)
    parser.add_argument('--quantile', type=float, default=0.97)
    parser.add_argument('--backend', default='auto')
    args = parser.parse_args()
    _, X = read_windows(args.csv, args.start, args.end)
    if len(X) < 100:
        sys.exit(f'학습할 구간이 {len(X)}개뿐이다(100개 이상 필요)')
    model = ControlModel().fit(X, args.quantile, args.backend)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    tmp = args.out + '.tmp'
    model.save(tmp)
    os.replace(tmp, args.out)                      # 읽는 쪽이 반쯤 쓰인 파일을 보지 않게 한 번에 바꾼다
    print(f'학습 끝: 구간 {len(X)}개, 특징 {len(model.features)}개(기록은 {len(FEATURES)}개), 구현 {model.backend}, 기준값 {model.threshold:.3f} → {args.out}')


if __name__ == '__main__':
    main()
