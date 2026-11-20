#!/bin/bash
# 작업 관리 시연: 상자가 입고되면 작업 관리(ts_operations)가 작업을 등록하고, 두 로봇을 움직여
# 입고 도크에서 싣고 → 통로를 건너 → 목적지 선반에 넣고 → 돌아오게 한다. 사람이나 스크립트가 순서를 정하지 않는다.
# 사용: scripts/demo_ops.sh [--headless] [상자 수=2]
#   상자 수가 적재함 용량(3)보다 많으면 여러 번 왕복한다(선반 자리는 팀당 6곳).
#   관제 화면은 브라우저에서 http://localhost:8765/ 로 본다.
#   진행 상황(작업·통로 상태)은 이 창에도 한 줄씩 나온다. 기록은 log/ops_ledger.jsonl, 관리 노드 로그는 log/task_manager.log.
#   끝난 뒤에도 시뮬레이션은 떠 있다. Ctrl-C로 종료한다.
ARGS=(); COUNT=2
for a in "$@"; do
  case "$a" in
    --headless) ARGS+=(--headless) ;;
    *) COUNT=$a ;;
  esac
done
[ "$COUNT" -gt 6 ] && { echo "목적지 선반 자리가 6곳이라 상자 수는 6 이하여야 한다"; exit 1; }
source "$(dirname "$0")/pick_setup.sh" "${ARGS[@]}" --drive "$COUNT" || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
for d in box_detector tray_detector; do
  ros2 run ts_perception $d --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
    -p use_sim_time:=true > log/$d.log 2>&1 &
done
: > log/ops_ledger.jsonl
ros2 run ts_operations task_manager --ros-args -p use_sim_time:=true > log/task_manager.log 2>&1 &
# 관제 화면: 작업·통로·로봇 상태를 브라우저로 본다(읽기 전용)
ros2 run ts_operations dashboard_bridge --ros-args -p use_sim_time:=true > log/dashboard_bridge.log 2>&1 &
echo "[시연] 작업 관리를 띄웠다. 입고 상자 $COUNT개를 기다린다"
echo "[시연] 관제 화면: http://localhost:8765/"
python3 scripts/check_ops.py "$COUNT" --timeout $((600 + 500 * ((COUNT + 2) / 3)))
RESULT=$?
pkill -f inbound_feeder 2>/dev/null
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션은 계속 떠 있다 — Ctrl-C로 종료."
wait $SIM
exit $RESULT
