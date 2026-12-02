#!/bin/bash
# 제어 이상 탐지 시연·평가: 운송 로봇이 통로를 왕복하는 동안 정상 주행으로 모델을 학습하고,
# 고장 세 가지(응답 지연, 구동력 저하, 바퀴 미끄러짐)를 차례로 넣어 탐지 여부·오탐률·지연을 잰다. 약 15분.
# 사용: scripts/demo_anomaly.sh [--headless]
# 학습한 모델은 models/control_iforest_a200.pkl, 구간별 특징 기록은 log/control_features_robot_2.csv 에 남는다.
# 끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
# 고장(지연·구동력 저하)을 구동 게이트의 시험용 매개변수로 넣으므로, 게이트가 그것을 받게 띄운다
export TS_ALLOW_FAULT_INJECTION=true
source "$(dirname "$0")/pick_setup.sh" "$@" --drive 1 || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
pkill -f inbound_feeder 2>/dev/null
mkdir -p models; rm -f models/control_iforest_a200.pkl      # 이번 실행에서 새로 학습한다
$(ts_sec judge) ros2 run ts_control_ml control_monitor --ros-args -r __ns:=/robot_2 -p use_sim_time:=true \
  -p csv:="$TS_WS/log/control_features_robot_2.csv" > log/control_monitor_robot_2.log 2>&1 &
sleep 3
$(ts_sec control_injector) python3 scripts/check_anomaly.py $TS_ANOMALY_ARGS      # 구간 길이 등을 바꿀 때: TS_ANOMALY_ARGS="--normal 300 --fault 5"
RESULT=$?
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
