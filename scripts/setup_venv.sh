#!/bin/bash
# 프로젝트 전용 가상환경(.venv)을 만들고 ML 라이브러리를 넣는다. sudo를 쓰지 않고 시스템 파이썬은 건드리지 않는다.
# 사용: scripts/setup_venv.sh
#   시스템의 numpy·scipy는 그대로 쓰고(--system-site-packages) 없는 것만 더한다. 내려받는 곳은 PyPI다.
#   scripts/env.sh가 이 가상환경의 패키지 경로를 PYTHONPATH에 넣어 ROS 노드가 찾게 한다.
# 넣는 것: xgboost-cpu (이동시간 예측 ts_eta_ml). GPU용 xgboost는 수백 MB의 추가 라이브러리를 끌어와 쓰지 않는다.
set -e
V="$(cd "$(dirname "$0")/.." && pwd)/.venv"
[ -x "$V/bin/python" ] || python3 -m venv --system-site-packages "$V"
"$V/bin/pip" install -q --disable-pip-version-check xgboost-cpu
"$V/bin/python" -c "import numpy, scipy, xgboost; print('numpy', numpy.__version__, '| scipy', scipy.__version__, '| xgboost', xgboost.__version__)"
echo "가상환경: $V ($(du -sh "$V" | cut -f1))"
