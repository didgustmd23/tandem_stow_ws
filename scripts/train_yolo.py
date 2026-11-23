#!/usr/bin/env python3
"""YOLO11n을 창고 영상으로 학습하고 ONNX로 내보낸다. 학습용 가상환경(.venv-train)에서 돈다: scripts/train_yolo.sh 로 부른다.

전이 학습: COCO(실제 사진)로 미리 학습된 yolo11n.pt에서 시작한다. 처음 한 번 Ultralytics 배포처에서 내려받는다(약 5 MB).
  --weights yolo11n.yaml 을 주면 미리 학습된 값 없이 처음부터 학습한다(전이 학습의 효과를 견줄 때).

시뮬레이션 영상에만 맞춰지는 것을 줄이려고 하는 것(없애지는 못한다. 실제 영상으로 확인한 적이 없다):
  - 학습 영상의 일부(기본 40%)를 흐리게·거칠게·압축해서 한 벌 더 넣는다(가제보의 영상은 잡음 없이 깨끗하다).
  - 학습 중 색·밝기·크기·좌우 뒤집기·모자이크 변형.
  - 영상을 만들 때 이미 상자 색·크기, 조명, 카메라 자리를 바꿔 가며 찍었다(scripts/make_yolo_dataset.py).

실제 사진을 더하려면 datasets/warehouse/images/train 과 labels/train 에 같은 형식으로 넣고 다시 학습하면 된다.
ultralytics의 사용권은 AGPL-3.0이다. 학습 도구로만 쓰고, 실행(ROS 노드)은 ONNX 파일과 onnxruntime만 쓴다.
"""
import argparse
import json
import os
import random
import shutil
import sys

import cv2
import numpy as np

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLASSES = ['box', 'robot', 'person']


def degrade(image, rng):
    """깨끗한 시뮬레이션 영상을 실제 카메라 영상처럼 거칠게 만든다: 밝기·대비, 흐림, 잡음, 압축 가운데 몇 가지."""
    out = image.astype(np.float32)
    if rng.random() < 0.6:
        out = out * rng.uniform(0.7, 1.25) + rng.uniform(-25, 25)
    if rng.random() < 0.5:
        k = rng.choice([3, 5])
        out = cv2.GaussianBlur(out, (k, k), 0)
    if rng.random() < 0.6:
        out = out + np.random.default_rng(rng.randrange(1 << 30)).normal(0, rng.uniform(4, 14), out.shape)
    out = np.clip(out, 0, 255).astype(np.uint8)
    if rng.random() < 0.5:
        ok, data = cv2.imencode('.jpg', out, [cv2.IMWRITE_JPEG_QUALITY, rng.randint(25, 60)])
        out = cv2.imdecode(data, cv2.IMREAD_COLOR)
    return out


def prepare(data, fraction, seed):
    """거칠게 만든 학습 영상 한 벌(images/train_aug)과 학습용 data yaml을 만든다. yaml 경로를 돌려준다."""
    rng = random.Random(seed)
    for kind in ('images', 'labels'):
        shutil.rmtree(os.path.join(data, kind, 'train_aug'), ignore_errors=True)
        os.makedirs(os.path.join(data, kind, 'train_aug'))
    names = sorted(os.listdir(os.path.join(data, 'images', 'train')))
    chosen = rng.sample(names, int(len(names) * fraction))
    for name in chosen:
        image = cv2.imread(os.path.join(data, 'images', 'train', name))
        cv2.imwrite(os.path.join(data, 'images', 'train_aug', 'aug_' + name), degrade(image, rng))
        stem = os.path.splitext(name)[0]
        shutil.copy(os.path.join(data, 'labels', 'train', stem + '.txt'),
                    os.path.join(data, 'labels', 'train_aug', 'aug_' + stem + '.txt'))
    path = os.path.join(data, 'data_train.yaml')
    train = ['images/train'] + (['images/train_aug'] if chosen else [])
    with open(path, 'w') as f:
        f.write(f'path: {os.path.abspath(data)}\ntrain: {json.dumps(train)}\nval: images/val\ntest: images/test\nnames:\n'
                + ''.join(f'  {i}: {c}\n' for i, c in enumerate(CLASSES)))
    print(f'학습 영상 {len(names)}장 + 거칠게 만든 것 {len(chosen)}장')
    return path


def main():
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--data', default=os.path.join(WS, 'datasets', 'warehouse'))
    p.add_argument('--weights', default='yolo11n.pt', help='yolo11n.pt(전이 학습) 또는 yolo11n.yaml(처음부터)')
    p.add_argument('--epochs', type=int, default=80)
    p.add_argument('--imgsz', type=int, default=320)
    p.add_argument('--batch', type=int, default=64)
    p.add_argument('--degrade', type=float, default=0.4, help='거칠게 만들어 더 넣는 학습 영상의 비율')
    p.add_argument('--name', default='warehouse')
    p.add_argument('--device', default='0')
    p.add_argument('--out', default=os.path.join(WS, 'models', 'yolo_warehouse.onnx'), help='비우면 ONNX를 내보내지 않는다')
    p.add_argument('--seed', type=int, default=0)
    a = p.parse_args()

    os.environ.setdefault('YOLO_AUTOINSTALL', 'false')
    from ultralytics import YOLO, settings
    settings.update({'sync': False})                  # 사용 통계를 밖으로 보내지 않는다
    runs = os.path.join(WS, 'runs')
    os.makedirs(runs, exist_ok=True)
    os.chdir(runs)                                    # 내려받는 가중치 파일이 여기에 놓인다
    data_yaml = prepare(a.data, a.degrade, a.seed)
    model = YOLO(a.weights)
    model.train(data=data_yaml, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=a.device, project=runs, name=a.name,
                exist_ok=True, seed=a.seed, workers=4, patience=25, plots=False, pretrained=a.weights.endswith('.pt'),
                hsv_h=0.03, hsv_s=0.7, hsv_v=0.5, degrees=5.0, translate=0.1, scale=0.5, fliplr=0.5, mosaic=1.0,
                close_mosaic=10)
    best = YOLO(os.path.join(runs, a.name, 'weights', 'best.pt'))
    summary = dict(weights=a.weights, epochs=a.epochs, imgsz=a.imgsz)
    for split in ('val', 'test'):
        if not os.path.isdir(os.path.join(a.data, 'images', split)):
            continue
        m = best.val(data=data_yaml, split=split, imgsz=a.imgsz, batch=a.batch, device=a.device, plots=False,
                     project=runs, name=f'{a.name}_{split}', exist_ok=True, verbose=False)
        rows = {}
        for i, c in enumerate(m.ap_class_index):
            rows[CLASSES[int(c)]] = dict(precision=float(m.box.p[i]), recall=float(m.box.r[i]),
                                         map50=float(m.box.ap50[i]), map50_95=float(m.box.ap[i]))
        rows['all'] = dict(precision=float(m.box.mp), recall=float(m.box.mr), map50=float(m.box.map50),
                           map50_95=float(m.box.map))
        summary[split] = rows
        print(f'[{split}] ' + ', '.join(f'{k}: P {v["precision"]:.3f} R {v["recall"]:.3f} mAP50 {v["map50"]:.3f} '
                                        f'mAP50-95 {v["map50_95"]:.3f}' for k, v in rows.items()))
    if a.out:
        height = (a.imgsz * 3 // 4 + 31) // 32 * 32   # 4:3 영상에 맞춘 입력 높이(32의 배수)
        exported = best.export(format='onnx', imgsz=[height, a.imgsz], opset=12, simplify=True, dynamic=False)
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        shutil.copy(exported, a.out)
        summary['onnx'] = dict(path=a.out, input=[height, a.imgsz], bytes=os.path.getsize(a.out))
        print(f'ONNX: {a.out} ({os.path.getsize(a.out) / 1e6:.1f} MB, 입력 {a.imgsz}×{height})')
    with open(os.path.join(runs, a.name, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
