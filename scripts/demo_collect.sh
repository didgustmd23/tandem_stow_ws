#!/bin/bash
# ML 학습 자료 수집: 두 로봇을 무작위 목표로 계속 주행시키며 자료를 모은다(화면 없음).
#   - 주행 구간의 특징과 걸린 시간 → log/legs.csv              (이동시간 예측 ts_eta_ml)
#   - 정상 주행의 위치 특징        → log/localization_features_<로봇>.csv  (위치 이상 탐지 ts_localization_ml)
# 사용: scripts/demo_collect.sh [분=40] [collect_legs.py의 옵션...]
#   예: scripts/demo_collect.sh 15 --model models/eta_a200.pkl --out log/legs_eval.csv --seed 1
# 끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
MINUTES=${1:-40}; shift 2>/dev/null
EXTRA=("$@")
source "$(dirname "$0")/pick_setup.sh" --headless --drive 1 || exit 1
trap 'echo; echo "[수집] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
pkill -f inbound_feeder 2>/dev/null
TAG=${TS_COLLECT_TAG:-}
for r in robot_1 robot_2; do
  $(ts_sec judge) ros2 run ts_localization_ml localization_monitor --ros-args -r __ns:=/$r -r /tf:=tf -r /tf_static:=tf_static \
    -p use_sim_time:=true -p csv:="$TS_WS/log/localization_features_$r$TAG.csv" > log/localization_monitor_$r.log 2>&1 &
done
sleep 3
echo "[수집] $MINUTES분 동안 주행 구간을 모은다"
$(ts_sec control_injector) python3 scripts/collect_legs.py --minutes "$MINUTES" "${EXTRA[@]}"
RESULT=$?
echo "[수집] 끝. 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
