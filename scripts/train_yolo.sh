#!/bin/bash
# YOLO 학습: 학습용 가상환경(.venv-train)으로 scripts/train_yolo.py 를 돌린다. 시뮬레이션은 필요 없다.
# 사용: scripts/train_yolo.sh [train_yolo.py 의 인자...]
#   scripts/train_yolo.sh                                   # 전이 학습, 80회, models/yolo_warehouse.onnx 로 내보냄
#   scripts/train_yolo.sh --weights yolo11n.yaml --name scratch --out ""    # 처음부터 학습(견주기용, 내보내지 않음)
# 먼저: scripts/setup_venv.sh --train, scripts/demo_yolo_dataset.sh (영상 만들기)
WS="$(cd "$(dirname "$0")/.." && pwd)"
PY="$WS/.venv-train/bin/python"
[ -x "$PY" ] || { echo "학습용 가상환경이 없다. scripts/setup_venv.sh --train 을 먼저 돌린다"; exit 1; }
[ -d "$WS/datasets/warehouse/images/train" ] || { echo "학습 영상이 없다. scripts/demo_yolo_dataset.sh 를 먼저 돌린다"; exit 1; }
# ROS의 파이썬 경로가 섞이지 않게 한다(시스템의 numpy 1.26과 학습용 numpy 2가 어긋난다)
env -u PYTHONPATH "$PY" "$WS/scripts/train_yolo.py" "$@"
