#!/bin/bash
# 실행 계층(A) 시연: 최종 구동 게이트와 로컬 작업 실행기의 잠금·확인·중단 동작을 아홉 가지로 확인한다.
# 주행은 하지 않는다(두 로봇을 입고 도크 정차 자세에 놓고 시작한다). 약 6분.
# 사용: scripts/demo_executor.sh [--headless]
# 끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
# 이 시연은 작업 관리 없이 실행기를 직접 부른다(시험 하네스): 배정 확인과 lease 확인을 끈다(운용에서는 켠다)
export TS_REQUIRE_ASSIGNMENT=false TS_REQUIRE_LEASE=false
source "$(dirname "$0")/pick_setup.sh" "$@" 2 || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
for d in box_detector tray_detector; do
  ros2 run ts_perception $d --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
    -p use_sim_time:=true > log/$d.log 2>&1 &
done
wait_box box_001 || { echo "[시연] 상자가 작업대에 오지 않았다"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 1; }
sleep 10
$(ts_sec control_injector) python3 scripts/check_executor.py
RESULT=$?
pkill -f inbound_feeder 2>/dev/null
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
