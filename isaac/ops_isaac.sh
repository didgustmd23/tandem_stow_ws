#!/bin/bash
# Isaac Sim에서 운송 시나리오 전체를 돌린다: 상자가 입고되면 작업 관리(ts_operations)가 작업을 등록하고,
# 조작 로봇(robot_1)과 운송 로봇(robot_2)을 움직여 입고 도크에서 싣고 → 통로를 건너 → 목적지 선반에 넣고 → 돌아오게 한다.
# 가제보의 scripts/demo_ops.sh(+ pick_setup.sh --drive)와 같은 노드·설정이고, Isaac이 차체·센서·관절을 맡는 것만 다르다.
#   로봇마다: 로봇 기술·EKF(isaac_platform.launch.py) → 구동 게이트 → 위치 추정 + Nav2 → 정밀 정차 → 전원 → 로컬 작업 실행기
#   조작 로봇: 팔·집게 중계(arm_bridge.py) → 보유 감시·상자·적재함 인식 → MoveIt → 조작 서버(lease 필요)
#   공통: 시계 감시, 입고 장치(isaac/inbound_isaac.py), 작업 관리, 관제 중계, 판정(scripts/check_ops.py, 실제 값은 Isaac에서)
# 먼저 Windows에서 두 대와 입고 장치를 띄운다(isaac/windows/README.md):
#   set TS_ROBOTS=robot_1 robot_2  →  run_robot.bat --no-odom-tf --feeder 6 --duration 3600
#   두 팀(4대)이면 set TS_ROBOTS=robot_1 robot_2 robot_3 robot_4, 여기서는 TS_TEAMS="team_1 team_2"
# 사용: isaac/ops_isaac.sh [상자 수=2]      관제 화면은 http://localhost:8765/
#   끝나면 이 스크립트가 띄운 WSL 쪽 노드를 모두 끈다(Isaac은 그대로 둔다). 기록은 log/isaac_ops_*.log, log/ops_ledger.jsonl
#   TS_ISAAC_RELAY(0, 1이면 중계로 잇는다) TS_TEAMS(team_1) TS_ARM_SPEED(0.5) TS_GRIPPER_GRASP(0.26) TS_BATTERY_<로봇>(100): demo_ops.sh와 같다
#   팀이 여럿이면 상자는 팀 도크에 번갈아 들어오고(상자 수는 전체), 팀마다 조작 로봇이 하나씩 조작 계층을 띄운다
COUNT=${1:-2}
TEAMS=(${TS_TEAMS:-team_1})
source "$(dirname "$0")/isaac_env.sh"
cd "$TS_WS"; mkdir -p log
# 팀 구성(조작·운송 로봇)은 창고 배치에서 읽는다
read -r -a FLEET <<<"$(python3 -c "
import yaml; t = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']
print(*[r for k in '${TEAMS[*]}'.split() for r in (t[k]['manipulator'], t[k]['transport'])])")"
read -r -a MANIPS <<<"$(python3 -c "
import yaml; t = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']
print(*[t[k]['manipulator'] for k in '${TEAMS[*]}'.split()])")"
[ "$COUNT" -gt $((6 * ${#TEAMS[@]})) ] && { echo "[운송] 목적지 선반 자리가 팀당 6곳이라 상자 수는 $((6 * ${#TEAMS[@]})) 이하여야 한다"; exit 1; }
# 조작 로봇별 기록 이름: robot_1은 예전 이름(isaac_ops_moveit.log 등)을 그대로 쓴다
suffix() { [ "$1" = robot_1 ] || echo "_$1"; }
# Nav2를 노드별 프로세스로 띄운다(묶으면 Isaac 쪽 TF가 늦게 닿아 주행이 끊겼다, isaac/nav_isaac.sh 참고). 묶어서 시험하려면 TS_NAV_COMPOSITION=1
export TS_NAV_COMPOSITION=${TS_NAV_COMPOSITION:-0}
export TS_FLEET="${FLEET[*]}" TS_TEAMS="${TEAMS[*]}" TS_TRUTH=isaac
MAP=$TS_WS/maps/tandem_warehouse_isaac.yaml

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo "[운송] WSL 쪽 노드를 끈다"
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 4
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  # launch가 남긴 자식 노드(로봇 namespace 아래)도 정리한다. 이 스크립트가 띄운 것만 고른다
  for r in "${FLEET[@]}"; do pgrep -f "__ns:=/$r( |$)|namespace:=$r( |$)" | xargs -r kill -9 2>/dev/null; done
  pkill -f "isaac/isaac_relay.py|ts_operations task_manager|ts_operations dashboard_bridge|isaac/inbound_isaac.py|ts_supervisor time_monitor" 2>/dev/null
}
trap 'cleanup; exit 130' INT TERM
trap cleanup EXIT
run() { local LOG=$1; shift; "$@" > "log/isaac_ops_$LOG.log" 2>&1 & PIDS+=($!); }

# 중계(TS_ISAAC_RELAY=1): WSL 노드는 도메인 $ROS_DOMAIN_ID에서 서로만 통신하고, Isaac과는 중계 하나가 잇는다(isaac/isaac_relay.py)
[ "${TS_ISAAC_RELAY:-0}" = 1 ] && run relay python3 "$TS_WS/isaac/isaac_relay.py" --isaac-domain "$TS_ISAAC_DOMAIN" --wsl-domain "$ROS_DOMAIN_ID"
echo "[운송] Isaac 시계를 기다린다"
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q "^/clock$" && break; sleep 2; done
ros2 topic list 2>/dev/null | grep -q "^/clock$" || { echo "[운송] Isaac의 /clock이 보이지 않는다(run_robot.bat을 먼저 띄운다)"; exit 1; }
for r in "${FLEET[@]}"; do
  ros2 topic list 2>/dev/null | grep -q "^/$r/sensors/lidar2d_0/scan$" || { echo "[운송] Isaac에 $r가 없다(TS_ROBOTS=\"${FLEET[*]}\")"; exit 1; }
done

# 시계 감시: 두 대를 띄운 Isaac은 실시간 비율이 0.45~0.50이라 가제보 하한(0.5)에서는 시간 무효 보류가 되풀이됐다
# (2026-12-03). Isaac은 느리게 돌 뿐 시계는 고르게 흐르므로 하한을 0.3으로 둔다. 바꾸려면 TS_RTF_MIN
run time_monitor ros2 run ts_supervisor time_monitor --ros-args -p rtf_min:="${TS_RTF_MIN:-0.3}" -p rtf_max:="${TS_RTF_MAX:-1.5}"
for r in "${FLEET[@]}"; do
  run "platform_$r" ros2 launch "$TS_WS/isaac/isaac_platform.launch.py" namespace:="$r"
  run "gate_$r" ros2 run ts_executor drive_gate --ros-args -r __ns:=/"$r"
done
for m in "${MANIPS[@]}"; do
  run "arm_bridge$(suffix $m)" python3 "$TS_WS/isaac/arm_bridge.py" --ros-args -r __ns:=/$m -p use_sim_time:=true
done
sleep 4

# 로봇마다 위치 추정 → home으로 초기화 → Nav2 확인 → 정밀 정차·전원. 한 대씩(pick_setup.sh와 같은 까닭)
for r in "${FLEET[@]}"; do
  echo "[운송] $r 위치 추정·Nav2를 띄운다"
  bash scripts/nav.sh "$r" "$MAP" > "log/nav_$r.log" 2>&1 &
  PIDS+=($!)
  for i in $(seq 1 45); do
    grep -a -q "lifecycle_manager_localization.*Managed nodes are active" "log/nav_$r.log" && break; sleep 2
  done
  grep -a -q "lifecycle_manager_localization.*Managed nodes are active" "log/nav_$r.log" \
    || { echo "[운송] $r 위치 추정이 켜지지 않았다 — log/nav_$r.log"; exit 1; }
  read -r HX HY HYAW <<<"$(python3 -c "
import yaml; t = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']
print(*next(v['home']['$r'] for v in t.values() if '$r' in v['home']))")"
  python3 scripts/check_dock.py "$r" "$HX" "$HY" "$HYAW" --init "$HX" "$HY" "$HYAW" --init-only \
    && bash scripts/nav_ensure.sh "$r" || { echo "[운송] $r 주행 준비 실패"; exit 1; }
  run "docking_$r" ros2 launch ts_docking docking.launch.py namespace:="$r"
  BAT="TS_BATTERY_$r"
  run "power_$r" ros2 launch ts_power power.launch.py namespace:="$r" initial_percent:="${!BAT:-100.0}" charger_x:="$HX" charger_y:="$HY"
done

# 실행기: 작업 관리의 배정을 확인한 뒤에만 움직인다. 실행 원장은 새로 시작한다
for r in "${FLEET[@]}"; do
  rm -f "log/executor_${r}_ledger.json"
  ROLE=transport; [[ " ${MANIPS[*]} " == *" $r "* ]] && ROLE=manipulator
  run "executor_$r" ros2 launch ts_executor executor.launch.py namespace:="$r" role:=$ROLE require_assignment:=true
done

# 조작 계층(isaac/manip_isaac.sh와 같은 구성, 조작 서버는 실행기의 lease를 요구한다)
for MANIP in "${MANIPS[@]}"; do
  X=$(suffix $MANIP)
  echo "[운송] $MANIP 조작 계층을 띄운다"
  for i in 1 2 3; do
    timeout 30 ros2 action send_goal /$MANIP/arm_0_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [arm_0_shoulder_pan_joint, arm_0_shoulder_lift_joint, arm_0_elbow_joint, arm_0_wrist_1_joint, arm_0_wrist_2_joint, arm_0_wrist_3_joint], points: [{positions: [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0], time_from_start: {sec: 4}}]}}" >/dev/null 2>&1 && break
  done
  for i in 1 2 3; do
    timeout 20 ros2 action send_goal /$MANIP/arm_0_gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0, max_effort: 50.0}}" >/dev/null 2>&1 && break
  done
  run "hand_monitor$X" ros2 run ts_perception hand_monitor --ros-args -r __ns:=/$MANIP -p use_sim_time:=true
  for det in box_detector tray_detector; do
    run "$det$X" ros2 run ts_perception $det --ros-args -r __ns:=/$MANIP -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true
  done
  run "moveit$X" ros2 launch clearpath_manipulators moveit.launch.py setup_path:="$TS_WS/robots/$MANIP/" use_sim_time:=true
  run "manipulation$X" ros2 launch ts_manipulation manipulation.launch.py setup_path:="$TS_WS/robots/$MANIP/" \
    velocity_scale:="${TS_ARM_SPEED:-0.5}" gripper_grasp:="${TS_GRIPPER_GRASP:-0.26}" verify_holding:=true require_lease:=true
  for i in $(seq 1 60); do ros2 action list 2>/dev/null | grep -q "^/$MANIP/manipulate_object$" && break; sleep 2; done
done

# 작업 관리·관제 중계·입고 장치
: > log/ops_ledger.jsonl
rm -f log/ops_ledger_state.json
run task_manager ros2 run ts_operations task_manager --ros-args -p use_sim_time:=true -p "agent_mode:='OFF'" \
  -p fleet_robots:="$(IFS=,; echo "${FLEET[*]}")" -p "teams:=[$(IFS=,; echo "${TEAMS[*]}")]" -p map:="$MAP"
# 관제 화면은 Isaac 창고 장면(worlds/<world>.isaac_scene.json·.glb, isaac/build_warehouse.py가 만듦)으로 그린다
run dashboard_bridge ros2 run ts_operations dashboard_bridge --ros-args -p use_sim_time:=true -p scene:=isaac
sleep 5
run inbound python3 "$TS_WS/isaac/inbound_isaac.py" --max "$COUNT" $([ ${#TEAMS[@]} = 1 ] && echo --only ${TEAMS[0]})
echo "[운송] 작업 관리를 띄웠다. 입고 상자 $COUNT개를 기다린다. 관제 화면: http://localhost:8765/"
python3 scripts/check_ops.py "$COUNT" --timeout $((900 + 600 * ((COUNT + 2) / 3)))
RESULT=$?
echo "[운송] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패))"
exit $RESULT
