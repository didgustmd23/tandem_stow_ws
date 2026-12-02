#!/bin/bash
# 조작 중 lease 철회 시험: 상자를 들어 올리는 도중 실행기가 lease를 철회하면 조작 서버가 팔을 멈추고, 다시 움직이지
# 않고, 쥔 상자를 놓지 않는지 본다(scripts/check_lease_revoke.py). 주행은 하지 않는다. 약 5분.
# 사용: scripts/demo_lease_revoke.sh [--headless]
# 끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
# 작업 관리 없이 실행기를 직접 부른다(시험 하네스): 배정 확인만 끈다. lease는 켠다(이 시험의 대상)
export TS_REQUIRE_ASSIGNMENT=false TS_REQUIRE_LEASE=true
source "$(dirname "$0")/pick_setup.sh" "$@" 1 || exit 1
trap 'echo; echo "[시험] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
for d in box_detector tray_detector; do
  ros2 run ts_perception $d --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
    -p use_sim_time:=true > log/$d.log 2>&1 &
done
wait_box box_001 || { echo "[시험] 상자가 작업대에 오지 않았다"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 1; }
sleep 10
$(ts_sec control_injector) python3 scripts/check_lease_revoke.py
RESULT=$?
pkill -f inbound_feeder 2>/dev/null
echo "[시험] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
