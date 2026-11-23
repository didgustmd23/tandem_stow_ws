#!/usr/bin/env python3
"""내보낸 ONNX 모델을 로봇이 쓰는 경로 그대로 잰다: onnxruntime(CPU) + ts_perception.yolo_decode.

학습 도구의 평가(scripts/train_yolo.py 가 출력)와 따로 두는 이유: 노드가 실제로 쓰는 것은 ONNX 파일과 이 앞뒤 처리다.
변환이나 앞뒤 처리에 잘못이 있으면 학습 도구의 수치는 좋아도 여기서 드러난다.

  source scripts/env.sh
  python3 scripts/eval_yolo.py                          # models/yolo_warehouse.onnx, 시험용 영상(test)
  python3 scripts/eval_yolo.py --split val --conf 0.5

재는 것
  정밀도·재현율  점수 conf 이상인 검출을 정답과 겹침(IoU) 0.5로 짝지었을 때
  mAP50         겹침 0.5 기준의 평균 정밀도(클래스별 AP의 평균)
  mAP50-95      겹침 0.5~0.95(0.05 간격) 기준의 평균
  처리 시간      영상 한 장의 앞 처리 + 추론 + 뒤 처리(이 PC의 CPU)
"""
import argparse
import json
import os
import statistics
import sys

import cv2
import numpy as np

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, 'src', 'ts_perception'))
from ts_perception.yolo_decode import CLASSES, Detector, average_precision, match      # noqa: E402

THRESHOLDS = [0.5 + 0.05 * i for i in range(10)]


def read_labels(path, width, height):
    out = {c: [] for c in range(len(CLASSES))}
    if os.path.isfile(path):
        for line in open(path):
            parts = line.split()
            if len(parts) == 5:
                c, x, y, w, h = int(parts[0]), *(float(v) for v in parts[1:])
                out[c].append(((x - w / 2) * width, (y - h / 2) * height, (x + w / 2) * width, (y + h / 2) * height))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--model', default=os.path.join(WS, 'models', 'yolo_warehouse.onnx'))
    p.add_argument('--data', default=os.path.join(WS, 'datasets', 'warehouse'))
    p.add_argument('--split', default='test')
    p.add_argument('--conf', type=float, default=0.35, help='정밀도·재현율을 재는 점수 기준(노드의 기본값과 같다)')
    p.add_argument('--threads', type=int, default=2)
    p.add_argument('--out', default='')
    a = p.parse_args()
    detector = Detector(a.model, conf=0.001, iou=0.5, threads=a.threads)
    folder = os.path.join(a.data, 'images', a.split)
    names = sorted(os.listdir(folder))
    scored = {t: {c: [] for c in range(len(CLASSES))} for t in THRESHOLDS}
    at_conf = {c: [0, 0] for c in range(len(CLASSES))}             # 클래스 -> [맞은 검출, 전체 검출]
    positives = {c: 0 for c in range(len(CLASSES))}
    seconds = []
    for n, name in enumerate(names):
        image = cv2.cvtColor(cv2.imread(os.path.join(folder, name)), cv2.COLOR_BGR2RGB)
        h, w = image.shape[:2]
        truth = read_labels(os.path.join(a.data, 'labels', a.split, os.path.splitext(name)[0] + '.txt'), w, h)
        found = detector.detect(image)
        if n >= 5:                                                  # 처음 몇 장은 준비 시간이 섞인다
            seconds.append(detector.last_seconds)
        for c in range(len(CLASSES)):
            mine = [(f[1], f[2:]) for f in found if f[0] == c]
            positives[c] += len(truth[c])
            for t in THRESHOLDS:
                scored[t][c] += match(mine, truth[c], t)
            sure = match([m for m in mine if m[0] >= a.conf], truth[c], 0.5)
            at_conf[c][0] += sum(ok for _, ok in sure)
            at_conf[c][1] += len(sure)
    rows = {}
    for c, label in enumerate(CLASSES):
        hits, total = at_conf[c]
        aps = [average_precision(scored[t][c], positives[c]) for t in THRESHOLDS]
        rows[label] = dict(truth=positives[c], precision=hits / total if total else float('nan'),
                           recall=hits / positives[c] if positives[c] else float('nan'),
                           map50=aps[0], map50_95=float(np.mean(aps)),
                           hits=hits, detections=total, missed=positives[c] - hits, false=total - hits)
        # 정밀도-재현율과 F1을 점수 기준 0.02 간격으로(겹침 0.5): 보고서의 곡선 그림에 쓴다
        curve = []
        for conf in [0.02 * i for i in range(1, 50)]:
            kept = [ok for s, ok in scored[0.5][c] if s >= conf]
            tp = sum(kept)
            pr = tp / len(kept) if kept else 1.0
            rc = tp / positives[c] if positives[c] else 0.0
            curve.append((round(conf, 2), round(pr, 4), round(rc, 4), round(2 * pr * rc / (pr + rc), 4) if pr + rc else 0.0))
        rows[label]['curve'] = curve
    rows['all'] = {k: float(np.nanmean([rows[c][k] for c in CLASSES])) for k in ('precision', 'recall', 'map50', 'map50_95')}
    rows['all']['truth'] = sum(positives.values())
    ms = sorted(s * 1000 for s in seconds)
    timing = dict(median_ms=statistics.median(ms), p90_ms=ms[int(0.9 * (len(ms) - 1))], max_ms=ms[-1], threads=a.threads)
    print(f'{os.path.basename(a.model)}, {a.split} {len(names)}장, 입력 {detector.size[1]}×{detector.size[0]}')
    print(f'  {"":8}{"정답":>7}{"정밀도":>8}{"재현율":>8}{"mAP50":>8}{"mAP50-95":>10}   (정밀도·재현율은 점수 {a.conf} 이상)')
    for label, r in rows.items():
        print(f'  {label:8}{r["truth"]:>8}{r["precision"]:>10.3f}{r["recall"]:>10.3f}{r["map50"]:>9.3f}{r["map50_95"]:>10.3f}')
    print(f'  처리 시간(CPU {a.threads}스레드): 중앙값 {timing["median_ms"]:.1f} ms, 90% {timing["p90_ms"]:.1f} ms, '
          f'최대 {timing["max_ms"]:.1f} ms → 초당 약 {1000 / timing["median_ms"]:.0f}장')
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(dict(model=a.model, split=a.split, images=len(names), conf=a.conf, classes=rows, timing=timing), f, indent=1)


if __name__ == '__main__':
    main()
