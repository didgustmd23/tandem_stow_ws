"""제어 이상 탐지 모델을 학습한다. 입력은 control_monitor가 남긴 특징 기록(CSV), 그 가운데 정상 주행 구간만 쓴다.

사용: ros2 run ts_control_ml train --csv log/control_features_robot_2.csv [--csv ...] --out models/control_iforest_a200.pkl
                                   [--from 벽시계초] [--until 벽시계초] [--quantile 0.99] [--backend auto|numpy|sklearn]
                                   [--keep models/control_normal_a200.csv] [--keep-max 6000]
판정하지 않는 구간(가만히 있던 구간)은 학습에서 뺀다.

--keep 을 주면 이번에 읽은 정상 구간을 그 파일(정상 주행 모음)에 덧붙이고, 모음 전체로 학습한다.
한 번의 실행(4분)만으로 학습하면 드문 정상 기동(큰 선회, 출발 직후)을 다 보지 못해, 평가 때 그런 기동이 이상으로 잡혀
경보가 울렸다. 2026-11-20 기록으로 비교: 그 실행의 4분만으로 학습한 모델은 정상 주행 3분에 경보 1번·구동력 저하 경보까지
4~28초였고, 앞선 세 실행 19분을 모아 학습한 모델은 경보 0번·5초였다(둘 다 학습에 쓰지 않은 실행으로 평가).
로봇이나 주행 제어 설정을 바꿨으면 모음 파일을 지우고 다시 쌓는다(옛 자료가 지금의 정상과 다르다).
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


def add_to_pool(path, times, X, keep_max):
    """정상 주행 모음(path)에 이번 구간들을 덧붙이고, 최근 keep_max개만 남긴 모음 전체를 돌려준다.
    모음은 특징 기록과 같은 형식이라 read_windows로 읽는다. 이미 들어 있는 구간(같은 시각)은 다시 넣지 않는다."""
    old_t, old_X = read_windows([path]) if os.path.exists(path) else (np.array([]), np.empty((0, len(FEATURES))))
    if len(old_X) and old_X.shape[1] != X.shape[1]:
        old_t, old_X = np.array([]), np.empty((0, len(FEATURES)))        # 특징 구성이 바뀌었다: 옛 모음은 쓸 수 없다
    new = ~np.isin(np.round(times, 3), np.round(old_t, 3))
    all_t, all_X = np.concatenate([old_t, times[new]]), np.vstack([old_X, X[new]])
    order = np.argsort(all_t)[-keep_max:]
    all_t, all_X = all_t[order], all_X[order]
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['wall_time', 'evaluated'] + FEATURES)
        for t, x in zip(all_t, all_X):
            writer.writerow([round(float(t), 3), 1] + [round(float(v), 5) for v in x])
    os.replace(tmp, path)
    return all_X, int(new.sum())


def main():
    parser = argparse.ArgumentParser(description='제어 이상 탐지 모델 학습')
    parser.add_argument('--csv', action='append', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--from', dest='start', type=float)
    parser.add_argument('--until', dest='end', type=float)
    parser.add_argument('--quantile', type=float, default=0.99)
    parser.add_argument('--backend', default='auto')
    parser.add_argument('--keep', help='정상 주행 모음 파일. 이번 구간을 덧붙이고 모음 전체로 학습한다')
    parser.add_argument('--keep-max', type=int, default=6000, help='모음에 남길 구간 수(6000개 = 주행 약 50분)')
    args = parser.parse_args()
    times, X = read_windows(args.csv, args.start, args.end)
    if args.keep and len(X):
        added = len(X)
        X, fresh = add_to_pool(args.keep, times, X, args.keep_max)
        print(f'정상 주행 모음 {args.keep}: 이번 실행 {added}개 중 {fresh}개를 더해 모두 {len(X)}개')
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
