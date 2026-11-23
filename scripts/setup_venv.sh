#!/bin/bash
# 프로젝트 전용 가상환경을 만들고 ML 라이브러리를 넣는다. sudo를 쓰지 않고 시스템 파이썬은 건드리지 않는다.
# 사용: scripts/setup_venv.sh            실행용 가상환경(.venv)
#       scripts/setup_venv.sh --train    YOLO 학습용 가상환경(.venv-train)도 만든다(내려받는 양이 수 GB다)
#
# .venv (실행용): ROS 노드가 쓴다. 시스템의 numpy·scipy는 그대로 쓰고(--system-site-packages) 없는 것만 더한다.
#   scripts/env.sh가 이 가상환경의 패키지 경로를 PYTHONPATH에 넣어 ROS 노드가 찾게 한다.
#   xgboost-cpu  이동시간 예측(ts_eta_ml), 집기 성공 확률(ts_grasp_ml). GPU용은 수백 MB의 추가 라이브러리를 끌어와 쓰지 않는다.
#   onnxruntime  물체 인식(ts_perception/object_detector)의 YOLO 추론. CPU용이다.
# .venv-train (학습용): YOLO 학습과 ONNX 내보내기에만 쓴다(scripts/train_yolo.sh). ROS와 섞지 않는다:
#   torch와 ultralytics가 numpy 2와 pip의 OpenCV를 끌어오는데, 이것이 ROS 노드의 경로에 들어가면 시스템의
#   numpy 1.26으로 빌드된 ROS 패키지와 어긋난다. 그래서 따로 두고 PYTHONPATH에 넣지 않는다.
#   ultralytics의 사용권은 AGPL-3.0이다. 학습 도구로만 쓰고 이 저장소에 그 코드를 넣지 않는다.
# 내려받는 곳은 PyPI다.
set -e
WS="$(cd "$(dirname "$0")/.." && pwd)"
V="$WS/.venv"
[ -x "$V/bin/python" ] || python3 -m venv --system-site-packages "$V"
"$V/bin/pip" install -q --disable-pip-version-check xgboost-cpu onnxruntime "numpy<2"
"$V/bin/python" -c "import numpy, scipy, xgboost, onnxruntime; print('numpy', numpy.__version__, '| scipy', scipy.__version__, '| xgboost', xgboost.__version__, '| onnxruntime', onnxruntime.__version__)"
echo "가상환경: $V ($(du -sh "$V" | cut -f1))"
if [ "$1" = --train ]; then
  T="$WS/.venv-train"
  [ -x "$T/bin/python" ] || python3 -m venv "$T"
  "$T/bin/pip" install -q --disable-pip-version-check ultralytics onnx onnxslim onnxruntime
  "$T/bin/python" -c "import torch, ultralytics; print('torch', torch.__version__, '| CUDA', torch.cuda.is_available(), '| ultralytics', ultralytics.__version__)"
  echo "학습용 가상환경: $T ($(du -sh "$T" | cut -f1))"
fi
