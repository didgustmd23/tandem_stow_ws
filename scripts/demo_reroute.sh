#!/bin/bash
# 통로 우회 시연: 운송 로봇(robot_2)이 가운데 통로 C-01로 동쪽에 갔다가, C-01이 막힌 뒤 돌아올 때
# 다른 통로(C-02 또는 C-03)로 우회하는지 본다(scripts/check_reroute.py).
# 사용: scripts/demo_reroute.sh [--headless]
#   끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
source "$(dirname "$0")/env.sh"
cd "$TS_WS"; mkdir -p log
ROBOT=robot_2
bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
export TS_POSE_robot_2="-3.5 0 0"
bash scripts/sim_fleet.sh --no-feed "$@" $ROBOT > log/reroute_sim.log 2>&1 &
SIM=$!
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
echo "[준비] 시뮬레이션 시작 대기 (약 1분)"
for i in $(seq 1 60); do
  [ "$(grep -a -c "$ROBOT\..*Configured and activated" log/reroute_sim.log)" -ge 2 ] && break
  sleep 3
done
sleep 5
NAV_OK=0
for TRY in 1 2 3; do
  bash scripts/nav.sh $ROBOT > log/nav_$ROBOT.log 2>&1 &
  NAV=$!
  for i in $(seq 1 30); do
    grep -a -q "lifecycle_manager_localization.*Managed nodes are active" log/nav_$ROBOT.log && { NAV_OK=1; break; }
    sleep 2
  done
  [ $NAV_OK = 1 ] && break
  echo "[준비] 위치 추정이 켜지지 않았다 — 다시 띄운다 ($TRY/3)"
  kill -TERM $NAV 2>/dev/null; sleep 6
  pgrep -af "__ns:=/$ROBOT( |$)" | grep -E "nav2_|opennav_|localization_container" | awk '{print $1}' | xargs -r kill -9 2>/dev/null
  sleep 2
done
[ $NAV_OK = 1 ] || { echo "[준비] 위치 추정 시작 실패 — log/nav_$ROBOT.log 확인"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 1; }
# 위치 추정을 출발점으로 초기화하고 Nav2가 켜진 것을 확인한다(안 켜졌으면 다시 띄운다)
$(ts_sec control_injector) python3 scripts/check_dock.py $ROBOT -3.5 0 0 --init -3.5 0 0 --init-only && bash scripts/nav_ensure.sh $ROBOT \
  || { echo "[준비] 주행 준비 실패"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 1; }
$(ts_sec control_injector) python3 scripts/check_reroute.py $ROBOT
RESULT=$?
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
