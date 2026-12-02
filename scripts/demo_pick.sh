#!/bin/bash
# 집어 옮기기 시연: 조작 로봇(robot_1)이 입고 작업대의 상자를 집게 카메라로 찾아 집고,
# 운송 로봇(robot_2)의 적재함을 같은 카메라로 찾아 그 안에 놓는다.
# 사용: scripts/demo_pick.sh [--headless] [--truth] [--shift] [--tray-shift] [상자 수=1, 최대 3]
#   --truth       카메라 대신 가제보의 실제 위치를 쓴다(상자·적재함 모두. 인식 없이 조작만 볼 때)
#   --shift       두 번째 상자부터 예상 위치에서 몇 cm 어긋나게 놓는다(상자를 카메라로 찾는지 확인용)
#   --tray-shift  운송 로봇을 정차 자세에서 몇 cm·몇 도 어긋나게 세운다(적재함을 카메라로 찾는지 확인용)
#   끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
#
# 이 시연은 주행·정차를 건너뛰고 두 로봇을 도크 정차 위치에 직접 배치한다(scripts/pick_setup.sh).
# 주행부터 이어서 보려면 scripts/demo_dock.sh --pick 을 쓴다.
ARGS=(); CAMERA="--camera --tray-camera"; SHIFT=0; COUNT=1
for a in "$@"; do
  case "$a" in
    --headless) ARGS+=(--headless) ;;
    --tray-shift) ARGS+=(--tray-shift) ;;
    --truth) CAMERA= ;;
    --shift) SHIFT=1 ;;
    *) COUNT=$a ;;
  esac
done
[ "$COUNT" -gt 3 ] && { echo "적재함에 놓을 자리가 3곳뿐이라 상자 수는 3 이하여야 한다"; exit 1; }
# 이 시연은 조작 서버를 실행기 없이 직접 부른다(시험 하네스): lease 확인을 끈다(운용에서는 켠다)
export TS_REQUIRE_LEASE=false
source "$(dirname "$0")/pick_setup.sh" "${ARGS[@]}" "$COUNT" || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
if [ -n "$CAMERA" ]; then
  for d in box_detector tray_detector; do
    ros2 run ts_perception $d --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
      -p use_sim_time:=true > log/$d.log 2>&1 &
  done
fi
# 어긋나게 둘 때의 위치(월드): 예상 위치 (-9.38, -1.60)에서 벗어난 값들
SHIFT_POS=("" "x: -9.35, y: -1.64" "x: -9.41, y: -1.57")
RESULT=0
for n in $(seq 1 "$COUNT"); do
  BOX=$(printf "box_%03d" "$n")
  echo "[시연] $n/$COUNT: 상자 $BOX 가 유입 벨트로 들어온다"
  wait_box "$BOX" || { echo "[시연] $BOX 가 작업대에 도착하지 않았다"; RESULT=1; break; }
  if [ "$SHIFT" = 1 ] && [ -n "${SHIFT_POS[$((n - 1))]}" ]; then
    gz service -s /world/tandem_warehouse/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
      --req "name: \"$BOX\", position: {${SHIFT_POS[$((n - 1))]}, z: 0.553}" >/dev/null
    echo "[시연] $BOX 를 예상 위치에서 어긋나게 옮겼다 (${SHIFT_POS[$((n - 1))]})"; sleep 2
  fi
  $(ts_sec control_injector) python3 scripts/check_pick.py robot_1 robot_2 "$BOX" $CAMERA --slot $((n - 1)) || RESULT=1
done
echo "[시연] 마지막 확인: 모든 상자가 놓은 자리에 그대로 있는지"
for n in $(seq 1 "$COUNT"); do
  $(ts_sec control_injector) python3 scripts/check_pick.py robot_1 robot_2 "$(printf "box_%03d" "$n")" --slot $((n - 1)) --verify | grep -E "^\[결과\] 상자|종합"
  [ "${PIPESTATUS[0]}" = 0 ] || RESULT=1
done
pkill -f inbound_feeder 2>/dev/null
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 전부 통과 || echo 실패 있음)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
