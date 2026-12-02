#!/bin/bash
# 주행 → 정밀 정차 시연: 두 로봇이 대기 위치에서 출발해 Nav2로 입고 도크 앞까지 간 뒤,
# 정밀 정차 액션으로 작업대 앞 정차 자세에 선다. 조작 로봇(robot_1)이 먼저, 운송 로봇(robot_2)이 그 옆에 선다.
# 정밀 정차는 작업대 앞면을 라이다로 보고 맞춘다(배치 파일의 dock_edge).
# 사용: scripts/demo_dock.sh [--headless] [--no-edge] [--pick [상자 수=1, 최대 3]] [--deliver] [--unload]
#   --deliver  이어서 두 로봇이 도크에서 물러나 통로를 지나 목적지 선반 앞에 정밀 정차한다(상자를 실은 채).
#   --unload   --deliver에 이어서, 조작 로봇이 적재함의 상자를 집어 선반 2단에 놓는다(scripts/check_unload.py).
#   --no-edge  작업대를 보지 않고 위치 추정(AMCL)만으로 정차한다(비교용)
#   --pick  정차한 뒤 이어서 카메라로 상자를 찾아 집고, 카메라로 적재함을 찾아 그 안에 놓는다(scripts/check_pick.py).
#   끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
ARGS=(); PICK=0; COUNT=1; NO_EDGE=0; DELIVER=0; UNLOAD=0
for a in "$@"; do
  case "$a" in
    --headless) ARGS+=(--headless) ;;
    --no-edge) NO_EDGE=1 ;;
    --pick) PICK=1 ;;
    --deliver) DELIVER=1 ;;
    --unload) DELIVER=1; UNLOAD=1 ;;
    *) COUNT=$a ;;
  esac
done
[ "$COUNT" -gt 3 ] && { echo "적재함에 놓을 자리가 3곳뿐이라 상자 수는 3 이하여야 한다"; exit 1; }
[ $PICK = 1 ] || COUNT=0
# 이 시연은 조작 서버를 실행기 없이 직접 부른다(시험 하네스): lease 확인을 끈다(운용에서는 켠다)
export TS_REQUIRE_LEASE=false
source "$(dirname "$0")/pick_setup.sh" "${ARGS[@]}" --drive "$COUNT" || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM

# 대기 위치와 정차 자세를 배치 파일에서 읽는다: "home_x home_y home_yaw park_x park_y park_yaw"
poses_of() {
  python3 - "$TS_WS/worlds/tandem_warehouse.layout.yaml" "$1" <<'EOF'
import sys, yaml
team = yaml.safe_load(open(sys.argv[1]))['teams']['team_1']
print(*team['home'][sys.argv[2]], *team['source_park'][sys.argv[2]], *team['dock_edge'][0], *team['dock_edge'][1])
EOF
}
RESULT=0
# 위치 추정 초기화와 Nav2 기동 확인은 준비 단계(pick_setup.sh --drive)에서 끝나 있다.
for r in robot_1 robot_2; do
  [ $RESULT = 0 ] || break
  read -r HX HY HYAW PX PY PYAW AX AY BX BY <<<"$(poses_of $r)"
  echo "[시연] $r: 대기 위치 ($HX, $HY) → 정차 자세 ($PX, $PY, $PYAW)"
  EDGE=(--edge "$AX" "$AY" "$BX" "$BY"); [ $NO_EDGE = 1 ] && EDGE=()
  $(ts_sec control_injector) python3 scripts/check_dock.py "$r" "$PX" "$PY" "$PYAW" "${EDGE[@]}" || { RESULT=1; break; }
done
if [ $PICK = 1 ] && [ $RESULT = 0 ]; then
  for d in box_detector tray_detector; do
    ros2 run ts_perception $d --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
      -p use_sim_time:=true > log/$d.log 2>&1 &
  done
  for n in $(seq 1 "$COUNT"); do
    BOX=$(printf "box_%03d" "$n")
    echo "[시연] 집기 $n/$COUNT: 상자 $BOX"
    wait_box "$BOX" || { echo "[시연] $BOX 가 작업대에 도착하지 않았다"; RESULT=1; break; }
    $(ts_sec control_injector) python3 scripts/check_pick.py robot_1 robot_2 "$BOX" --camera --tray-camera --slot $((n - 1)) || RESULT=1
  done
  echo "[시연] 마지막 확인: 모든 상자가 놓은 자리에 그대로 있는지"
  for n in $(seq 1 "$COUNT"); do
    $(ts_sec control_injector) python3 scripts/check_pick.py robot_1 robot_2 "$(printf "box_%03d" "$n")" --slot $((n - 1)) --verify | grep -E "^\[결과\] 상자|종합"
    [ "${PIPESTATUS[0]}" = 0 ] || RESULT=1
  done
fi
if [ $DELIVER = 1 ] && [ $RESULT = 0 ]; then
  # 목적지(그룹의 첫 번째 슬롯)의 정차 자세와 기준선: "park_x park_y park_yaw ax ay bx by"
  dest_of() {
    python3 - "$TS_WS/worlds/tandem_warehouse.layout.yaml" "$1" <<'EOF'
import sys, yaml
team = yaml.safe_load(open(sys.argv[1]))['teams']['team_1']
d = team['dest'][team['slots'][0]]
print(*d['park'][sys.argv[2]], *d['edge'][0], *d['edge'][1], team['slots'][0])
EOF
  }
  # 1) 도크에서 물러난다: 정차 자세의 1.2 m 뒤를 목표로 주면 정밀 정차 서버가 접근선을 따라 곧게 후진한다.
  #    두 로봇이 0.1 m 간격으로 나란히 서 있어서, Nav2에 맡기지 않고 들어온 길로 그대로 나온다.
  for r in robot_1 robot_2; do
    [ $RESULT = 0 ] || break
    read -r HX HY HYAW PX PY PYAW AX AY BX BY <<<"$(poses_of $r)"
    read -r SX SY <<<"$(python3 -c "import math; print(round($PX - 1.2 * math.cos($PYAW), 3), round($PY - 1.2 * math.sin($PYAW), 3))")"
    echo "[시연] $r: 도크에서 물러난다 → ($SX, $SY)"
    $(ts_sec control_injector) python3 scripts/check_dock.py "$r" "$SX" "$SY" "$PYAW" --no-nav --edge "$AX" "$AY" "$BX" "$BY" \
      --tolerance 0.05 --pass-error 0.10 || RESULT=1
  done
  # 2) 통로를 지나 목적지 선반 앞으로 가서 정밀 정차한다(기준선은 선반 뒷판). 조작 로봇 먼저, 운송 로봇이 그 옆에.
  for r in robot_1 robot_2; do
    [ $RESULT = 0 ] || break
    read -r DX DY DYAW AX AY BX BY SLOT <<<"$(dest_of $r)"
    echo "[시연] $r: 목적지 $SLOT 앞 정차 자세 ($DX, $DY, $DYAW)로 이동"
    $(ts_sec control_injector) python3 scripts/check_dock.py "$r" "$DX" "$DY" "$DYAW" --edge "$AX" "$AY" "$BX" "$BY" || RESULT=1
  done
  # 3) 싣고 온 상자가 적재함 안 제자리에 그대로 있는지
  if [ $RESULT = 0 ] && [ "$COUNT" -gt 0 ]; then
    echo "[시연] 운송 뒤 확인: 상자가 적재함의 놓은 자리에 그대로 있는지"
    for n in $(seq 1 "$COUNT"); do
      $(ts_sec control_injector) python3 scripts/check_pick.py robot_1 robot_2 "$(printf "box_%03d" "$n")" --slot $((n - 1)) --verify | grep -E "^\[결과\] 상자|종합"
      [ "${PIPESTATUS[0]}" = 0 ] || RESULT=1
    done
  fi
  # 4) 조작 로봇이 적재함의 상자를 집어 선반 2단에 놓는다
  if [ $UNLOAD = 1 ] && [ $RESULT = 0 ] && [ "$COUNT" -gt 0 ]; then
    for n in $(seq 1 "$COUNT"); do
      BOX=$(printf "box_%03d" "$n")
      echo "[시연] 내려놓기 $n/$COUNT: $BOX 를 적재함에서 선반으로"
      $(ts_sec control_injector) python3 scripts/check_unload.py robot_1 robot_2 "$BOX" --slot $((n - 1)) --shelf $((n - 1)) || RESULT=1
    done
    echo "[시연] 마지막 확인: 모든 상자가 선반의 놓은 자리에 그대로 있는지"
    for n in $(seq 1 "$COUNT"); do
      $(ts_sec control_injector) python3 scripts/check_unload.py robot_1 robot_2 "$(printf "box_%03d" "$n")" --slot $((n - 1)) --shelf $((n - 1)) --verify
      [ $? = 0 ] || RESULT=1
    done
  fi
fi
pkill -f inbound_feeder 2>/dev/null
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 전부 통과 || echo 실패 있음)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
