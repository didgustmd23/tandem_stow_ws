#!/bin/bash
# 위치 이상 탐지 시연·평가: 운송 로봇이 서쪽 빈 구역을 오가는 동안, 정상 주행의 오탐과
# 위치 추정을 일부러 틀리게 했을 때(1.0 m·0.5 m 어긋남, 20도 틀어짐, 미끄러운 바닥)의 탐지 여부·지연을 잰다. 약 9분.
# 사용: scripts/demo_localization.sh
# 모델(models/localization_iforest_a200.pkl)이 있어야 한다. 없으면 먼저 자료를 모아 학습한다:
#   scripts/demo_collect.sh 40
#   ros2 run ts_localization_ml train --csv log/localization_features_robot_1.csv log/localization_features_robot_2.csv
# 끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
source "$(dirname "$0")/env.sh"
[ -f "$TS_WS/models/localization_iforest_a200.pkl" ] || { echo "모델이 없다: models/localization_iforest_a200.pkl (이 파일의 머리말 참고)"; exit 1; }
source "$(dirname "$0")/pick_setup.sh" --headless --drive 1 || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
pkill -f inbound_feeder 2>/dev/null
$(ts_sec judge) ros2 run ts_localization_ml localization_monitor --ros-args -r __ns:=/robot_2 -r /tf:=tf -r /tf_static:=tf_static \
  -p use_sim_time:=true -p csv:="$TS_WS/log/localization_eval_robot_2.csv" > log/localization_monitor_robot_2.log 2>&1 &
sleep 3
$(ts_sec control_injector) python3 scripts/check_localization.py $TS_LOCALIZATION_ARGS
RESULT=$?
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
