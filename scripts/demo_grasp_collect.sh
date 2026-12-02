#!/bin/bash
# 집기 자료 수집: 조작 로봇을 입고 도크에 세워 두고, 작업대에 상자를 조건을 바꿔 가며 놓아 집게 한다.
# 사용: scripts/demo_grasp_collect.sh [분=30] [--gui] [--append] [--seed N] [--out 파일] [--count N]
#        [--candidate fixed|aligned|both] [--min-size m] [--max-size m] [--min-yaw 도] [--max-yaw 도]
#   --candidate both 는 같은 조건의 상자를 고정 방향(fixed)과 상자에 맞춰 돌린 집기(aligned)로 한 번씩 집어 견준다.
#   결과는 log/grasps.csv (집기마다 특징과 성공 여부). 학습은 ros2 run ts_grasp_ml train --grasps log/grasps.csv
#   models/grasp_a200.pkl 이 있으면 성공 확률 추정 노드도 함께 띄워, 집기마다 추정값을 같이 적는다(끄려면 TS_GRASP=0).
#   끝나면 시뮬레이션을 스스로 종료한다.
MINUTES=30; MODE=(--headless); PASS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --gui) MODE=() ;;
    --append) PASS+=(--append) ;;
    --seed|--out|--count|--hold-s|--candidate|--min-size|--max-size|--min-yaw|--max-yaw) PASS+=("$1" "$2"); shift ;;
    *) MINUTES=$1 ;;
  esac
  shift
done
# 이 시연은 조작 서버를 실행기 없이 직접 부른다(시험 하네스): lease 확인을 끈다(운용에서는 켠다)
export TS_REQUIRE_LEASE=false
source "$(dirname "$0")/pick_setup.sh" "${MODE[@]}" --no-feed 1 || exit 1
trap 'echo; echo "[수집] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
ros2 run ts_perception box_detector --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
  -p use_sim_time:=true > log/box_detector.log 2>&1 &
if [ -f "$TS_WS/models/grasp_a200.pkl" ] && [ "${TS_GRASP:-1}" != 0 ]; then
  ros2 run ts_grasp_ml grasp_estimator --ros-args -r __ns:=/robot_1 -p use_sim_time:=true \
    -p model:="$TS_WS/models/grasp_a200.pkl" > log/grasp_estimator.log 2>&1 &
  echo "[수집] 성공 확률 추정 노드를 함께 띄웠다"
fi
echo "[수집] $MINUTES분 동안 집기를 되풀이한다"
$(ts_sec control_injector) python3 scripts/collect_grasps.py --minutes "$MINUTES" "${PASS[@]}"
RESULT=$?
echo "[수집] 끝. 시뮬레이션을 종료한다."
bash scripts/sim_stop.sh | tail -1
exit $RESULT
