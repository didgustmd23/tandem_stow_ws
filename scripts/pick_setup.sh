#!/bin/bash
# 작업 시험 환경을 준비한다: 로봇 2대 생성, 팔 접기, 상자 N개 투입 시작, MoveIt·조작 액션 서버 실행.
# 다른 스크립트가 source 해서 쓴다(변수 SIM에 시뮬레이션 PID가 남는다).
# 사용: source scripts/pick_setup.sh [--headless] [--drive] [상자 수=1]
#
#   기본      두 로봇을 도크 정차 위치에 직접 배치한다(주행·정차 없이 집기만 시험할 때).
#             robot_1은 팔을 편 채 생성되므로 작업대에서 떨어진 곳에 만든 뒤, 팔을 접고 정차 위치로 순간 이동시킨다.
#   --tray-shift  (기본 배치에서만) 운송 로봇을 정차 자세에서 몇 cm·몇 도 어긋나게 세운다.
#   --dest    (기본 배치에서만) 입고 도크 대신 목적지 선반 앞 정차 자세에 배치하고, 상자 유입 장치를 띄우지 않는다.
#   --no-feed 상자 유입 장치를 띄우지 않는다(상자는 부르는 쪽이 직접 만든다: scripts/collect_grasps.py).
#   --drive   두 로봇을 대기 위치(home)에 두고, 로봇마다 위치 추정 + Nav2 + 정밀 정차 액션 서버를 띄운다.
#             도크까지 가는 것은 부르는 쪽이 한다(scripts/check_dock.py).
#   환경 변수 TS_FLEET="robot_1 robot_2 robot_3 robot_4": 띄울 로봇(기본 robot_1 robot_2). 팀 자리에 앉지 않은 로봇은
#             예비로 함께 띄운다(같은 센서·제어기·위치 추정·Nav2·정밀 정차·전원·실행기, 설계 13.2절 "활성"). 역할은
#             robot.yaml에 팔(manipulators)이 있는지로 본다.
#   환경 변수 TS_TEAMS="team_1 team_2": 운영할 팀(기본 team_1, 설계 13.2절 P6). 상자 유입 장치는 그 팀들의 입고 도크에
#             번갈아 보낸다. 팀의 로봇은 TS_FLEET에 있어야 한다.
#   MoveIt·조작 서버·보유 감시는 TS_FLEET의 조작 로봇 모두에 띄운다(운영하는 팀의 것과 조작 예비). 예비도 조작할 수 있어야
#   조작 자리를 이어받는다(docs/fleet.md). 예비 하나에 메모리 약 1 GB가 더 든다
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
cd "$TS_WS"; mkdir -p log
read -r -a PS_FLEET <<<"${TS_FLEET:-robot_1 robot_2}"
read -r -a PS_TEAMS <<<"${TS_TEAMS:-team_1}"
ps_role() { grep -q "^manipulators:" "robots/$1/robot.yaml" && echo manipulator || echo transport; }
# 조작 스택을 띄울 로봇: 운영할 팀의 조작 로봇(배치 파일의 팀 자리)을 앞에, TS_FLEET의 나머지 조작 로봇(예비)을 뒤에
read -r -a PS_MANIPS <<<"$(python3 -c "
import yaml; teams = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']
print(*[teams[t]['manipulator'] for t in '${PS_TEAMS[*]}'.split()])")"
for PS_R in "${PS_FLEET[@]}"; do
  [ "$(ps_role "$PS_R")" = manipulator ] && [[ " ${PS_MANIPS[*]} " != *" $PS_R "* ]] && PS_MANIPS+=("$PS_R")
done
for PS_T in "${PS_TEAMS[@]}"; do
  for PS_R in $(python3 -c "
import yaml; t = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']['$PS_T']
print(t['manipulator'], t['transport'])"); do
    [[ " ${PS_FLEET[*]} " == *" $PS_R "* ]] || { echo "[준비] $PS_T의 로봇 $PS_R가 TS_FLEET에 없다"; return 1 2>/dev/null || exit 1; }
  done
done
PS_MODE=(); PS_COUNT=1; PS_DRIVE=0; PS_TRAY_SHIFT=0; PS_DEST=0; PS_FEED=1
for a in "$@"; do case "$a" in --headless) PS_MODE=(--headless) ;; --drive) PS_DRIVE=1 ;; --tray-shift) PS_TRAY_SHIFT=1 ;; --dest) PS_DEST=1 ;; --no-feed) PS_FEED=0 ;; *) PS_COUNT=$a ;; esac; done

if [ $PS_DRIVE = 1 ]; then
  unset TS_POSE_robot_1 TS_POSE_robot_2          # 배치 파일의 home 위치에 생성
else
  export TS_POSE_robot_1="-7.6 -1.6 3.1416" TS_POSE_robot_2="-8.68 -2.38 3.1416"
  # --tray-shift: 운송 로봇을 정차 자세에서 앞으로 3 cm, 조작 로봇 쪽으로 3 cm, 왼쪽으로 약 3도 어긋나게 세운다
  [ $PS_TRAY_SHIFT = 1 ] && export TS_POSE_robot_2="-8.71 -2.35 3.19"
  if [ $PS_DEST = 1 ]; then
    # --dest: 목적지 선반(rack_A-03) 앞 정차 자세에 배치한다. --tray-shift는 뒤로 3 cm, 조작 로봇 쪽으로 3 cm, 약 3도.
    export TS_POSE_robot_1="6.9 -1.5 0.0" TS_POSE_robot_2="8.45 -0.72 0.0"
    [ $PS_TRAY_SHIFT = 1 ] && export TS_POSE_robot_2="8.42 -0.75 0.05"
  fi
fi
# Clearpath는 로봇마다 제어기 시작 프로세스(spawner) 여러 개를 동시에 띄우는데, 이들이 잠금을 다투다
# 하나가 죽는 일이 가끔 있다(세 번에 한 번꼴로 관찰). 죽은 것을 로그에서 감지하면 처음부터 다시 띄운다.
PS_OK=0
for PS_TRY in 1 2 3; do
  bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
  bash scripts/sim_fleet.sh "${PS_MODE[@]}" --no-feed "${PS_FLEET[@]}" > log/pick_sim.log 2>&1 &
  SIM=$!
  echo "[준비] 시뮬레이션 시작 대기 (약 1분, 시도 $PS_TRY/3)"
  for i in $(seq 1 50); do
    # 로봇마다 제어기(조작: 집게·팔·관절 상태·주행 4개, 운송: 관절 상태·주행 2개)가 켜졌는지 실행 로그로 확인한다.
    # ros2 control 명령으로 묻는 방식은 부하가 클 때 응답을 못 받아 준비된 것을 놓친 적이 있다.
    PS_READY=1
    for r in "${PS_FLEET[@]}"; do
      want=2; [ "$(ps_role "$r")" = manipulator ] && want=4
      [ "$(grep -a -c "$r\..*Configured and activated" log/pick_sim.log)" -ge $want ] || PS_READY=0
    done
    [ $PS_READY = 1 ] && { PS_OK=1; break; }
    grep -a -q "spawner.*process has died" log/pick_sim.log && { echo "[준비] 제어기 시작 프로세스가 죽었다 — 다시 띄운다"; break; }
    sleep 3
  done
  [ $PS_OK = 1 ] && break
done
if [ $PS_OK != 1 ]; then
  echo "[준비] 시뮬레이션 시작 실패 — log/pick_sim.log 확인"; bash scripts/sim_stop.sh >/dev/null 2>&1; return 1 2>/dev/null || exit 1
fi
# 메모리 감시: 남은 메모리가 한계 아래로 떨어지면 시뮬레이션을 끝낸다(WSL 전체가 멈추는 것을 막는다)
bash scripts/mem_guard.sh &
sleep 6
# 목표 응답이 유실되면(Fast DDS에서 가끔 "Failed to send goal response (timeout)") send_goal이 끝없이 기다린다.
# 시간 제한을 걸고 다시 보낸다(같은 자세라 여러 번 보내도 해가 없다).
for PS_ARM in "${PS_FLEET[@]}"; do
[ "$(ps_role "$PS_ARM")" = manipulator ] || continue
echo "[준비] $PS_ARM의 팔을 접는다"
for PS_FOLD in 1 2 3; do
  timeout 30 $(ts_sec control_injector) ros2 action send_goal /$PS_ARM/arm_0_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [arm_0_shoulder_pan_joint, arm_0_shoulder_lift_joint, arm_0_elbow_joint, arm_0_wrist_1_joint, arm_0_wrist_2_joint, arm_0_wrist_3_joint], points: [{positions: [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0], time_from_start: {sec: 4}}]}}" >/dev/null 2>&1 && break
  echo "[준비] 팔 접기 응답이 없어 다시 보낸다 ($PS_FOLD/3)"
done
# 집게는 닫힌 채(관절 0.695) 생성된다. 완전히 닫힌 빈 집게는 손가락이 물체 감지 광선을 가려 약 3 cm가 나오고,
# 보유 감시가 "물체 있음"으로 읽는다(예비 조작 로봇이 "집게에 물체가 있다"로 재배정에서 빠졌다). 벌려 둔다
for PS_FOLD in 1 2 3; do
  timeout 20 $(ts_sec control_injector) ros2 action send_goal /$PS_ARM/arm_0_gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0, max_effort: 50.0}}" >/dev/null 2>&1 && break
  echo "[준비] 집게 벌리기 응답이 없어 다시 보낸다 ($PS_FOLD/3)"
done
done
if [ $PS_DRIVE = 1 ]; then
  echo "[준비] 로봇마다 위치 추정·Nav2·정밀 정차 서버를 띄운다"
  # 한 대씩 띄우고 위치 추정(지도 서버 + AMCL)이 켜진 것을 로그로 확인한 뒤 다음으로 넘어간다.
  # 두 대를 동시에 띄웠을 때 지도 서버의 상태 전환 응답이 유실되어 위치 추정이 켜지지 않은 적이 있다.
  for r in "${PS_FLEET[@]}"; do
    PS_NAV=0
    for PS_TRY in 1 2 3; do
      bash scripts/nav.sh "$r" > "log/nav_$r.log" 2>&1 &
      PS_NAV_PID=$!
      for i in $(seq 1 30); do
        grep -a -q "lifecycle_manager_localization.*Managed nodes are active" "log/nav_$r.log" && { PS_NAV=1; break; }
        sleep 2
      done
      [ $PS_NAV = 1 ] && break
      echo "[준비] $r의 위치 추정이 켜지지 않았다 — 다시 띄운다 ($PS_TRY/3)"
      # 앞서 띄운 것을 확실히 없앤 뒤 다시 띄운다. 남아 있으면 같은 이름의 노드가 둘이 되어 Nav2가 켜지지 않는다
      # (실제로 겪었다: 백그라운드로 띄운 스크립트는 INT 신호를 무시해서 종료되지 않았다).
      kill -TERM $PS_NAV_PID 2>/dev/null; sleep 6
      pgrep -af "__ns:=/$r( |$)" | grep -E "nav2_|opennav_|localization_container" | awk '{print $1}' | xargs -r kill -9 2>/dev/null
      sleep 2
    done
    if [ $PS_NAV != 1 ]; then
      echo "[준비] $r의 위치 추정 시작 실패 — log/nav_$r.log 확인"; bash scripts/sim_stop.sh >/dev/null 2>&1; return 1 2>/dev/null || exit 1
    fi
    # 위치 추정을 대기 위치(home)로 초기화한다. Nav2는 위치 추정이 시작돼야 켜지므로, 이어서 Nav2가 켜진 것까지
    # 확인하고(안 켜졌으면 다시 띄우고) 다음 로봇으로 넘어간다.
    read -r PS_HX PS_HY PS_HYAW <<<"$(python3 -c "
import yaml; teams = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']
print(*next(t['home']['$r'] for t in teams.values() if '$r' in t['home']))")"
    $(ts_sec control_injector) python3 scripts/check_dock.py "$r" "$PS_HX" "$PS_HY" "$PS_HYAW" --init "$PS_HX" "$PS_HY" "$PS_HYAW" --init-only \
      && bash scripts/nav_ensure.sh "$r" \
      || { echo "[준비] $r의 주행 준비 실패"; bash scripts/sim_stop.sh >/dev/null 2>&1; return 1 2>/dev/null || exit 1; }
    $(ts_sec dock_$r) ros2 launch ts_docking docking.launch.py namespace:="$r" > "log/docking_$r.log" 2>&1 &
    # 전원(모의 배터리 + 저전력 감시). 충전 자리는 대기 위치다. 시작 잔량은 환경 변수 TS_BATTERY_<robot_id>로 바꾼다(기본 100).
    PS_BAT="TS_BATTERY_$r"
    $(ts_sec power_$r) ros2 launch ts_power power.launch.py namespace:="$r" initial_percent:="${!PS_BAT:-100.0}" \
      charger_x:="$PS_HX" charger_y:="$PS_HY" > "log/power_$r.log" 2>&1 &
  done
else
  echo "[준비] robot_1을 정차 위치로 옮긴다"
  PS_MANIP_POSE='position: {x: -8.53, y: -1.6, z: 0.14}, orientation: {z: 1.0, w: 0.0}'
  [ $PS_DEST = 1 ] && PS_MANIP_POSE='position: {x: 8.30, y: -1.5, z: 0.14}, orientation: {z: 0.0, w: 1.0}'
  gz service -s /world/tandem_warehouse/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
    --req "name: \"robot_1/robot\", $PS_MANIP_POSE" >/dev/null
fi
# 실행 계층(A)의 로컬 작업 실행기: 작업 관리(D)는 조작 서버를 직접 부르지 않고 이것을 거친다.
# (최종 구동 게이트는 sim_fleet.sh가 로봇마다 띄운다.)
# 실행기는 물리 동작 전에 작업 관리에 배정 유효성을 묻는다(TS_REQUIRE_ASSIGNMENT=false는 작업 관리 없이 실행기를
# 직접 부르는 시험 하네스만). 실행 원장은 시연마다 새로 시작한다(같은 실행 ID를 다시 하지 않게 남는 기록이다)
for r in "${PS_FLEET[@]}"; do
  rm -f "log/executor_${r}_ledger.json"
  $(ts_sec executor_$r) ros2 launch ts_executor executor.launch.py namespace:="$r" role:="$(ps_role "$r")"     require_assignment:="${TS_REQUIRE_ASSIGNMENT:-true}" > "log/executor_$r.log" 2>&1 &
done
sleep 3
# 조작 액션 서버(/<로봇>/manipulate_object). move_group이 뜰 때까지 스스로 기다렸다가 연결한다.
# 환경 변수 TS_INJECT_GRASP_FAILURES=N 을 주면 처음 N번의 집기를 헛집기로 만든다(복구 시험용 고장 주입).
# TS_ARM_SPEED: 팔 속도·가속도 배율(기본 0.5)
# 공용 감독기가 맡는 시연(demo_ops.sh, TS_MANIP_SUPERVISED=1)에서는 여기서 띄우지 않는다(config/supervision.yaml의 같은 명령)
export TS_ARM_SPEED="${TS_ARM_SPEED:-0.5}" TS_INJECT_GRASP_FAILURES="${TS_INJECT_GRASP_FAILURES:-0}" \
  TS_VERIFY_HOLDING="${TS_VERIFY_HOLDING:-true}" TS_GRIPPER_GRASP="${TS_GRIPPER_GRASP:-0.26}" TS_REQUIRE_LEASE="${TS_REQUIRE_LEASE:-true}"
for PS_M in "${PS_MANIPS[@]}"; do
  $(ts_sec moveit_$PS_M) ros2 launch clearpath_manipulators moveit.launch.py setup_path:="$TS_WS/robots/$PS_M/" use_sim_time:=true > "log/moveit_$PS_M.log" 2>&1 &
  [ "${TS_MANIP_SUPERVISED:-0}" = 1 ] || \
  $(ts_sec manip_$PS_M) ros2 launch ts_manipulation manipulation.launch.py setup_path:="$TS_WS/robots/$PS_M/" \
    velocity_scale:="$TS_ARM_SPEED" \
    inject_grasp_failures:="$TS_INJECT_GRASP_FAILURES" verify_holding:="$TS_VERIFY_HOLDING" \
    gripper_grasp:="$TS_GRIPPER_GRASP" require_lease:="$TS_REQUIRE_LEASE" > "log/manipulation_$PS_M.log" 2>&1 &
  # 보유 감시: 집게의 물체 감지 센서로 "손바닥 앞에 물체가 있는가"를 낸다. 조작 서버가 집은 뒤 확인하는 데 쓴다.
  # 기록 파일은 robot_1이 예전 이름(log/hand_monitor.log)을 쓴다
  PS_HM_LOG=log/hand_monitor.log; [ "$PS_M" = robot_1 ] || PS_HM_LOG="log/hand_monitor_$PS_M.log"
  ros2 run ts_perception hand_monitor --ros-args -r __ns:=/$PS_M -p use_sim_time:=true > "$PS_HM_LOG" 2>&1 &
done
# 상자 유입 장치(목적지 배치와 --no-feed 에서는 띄우지 않는다)
# TS_FEED_YAW="최소 최대"(도)를 주면 작업대에 놓을 때 상자를 그 범위에서 돌려 놓는다(TS_FEED_SEED로 순서 고정). 집기 후보 비교 시험용
PS_FEED_OPTS=()
[ -n "$TS_FEED_YAW" ] && PS_FEED_OPTS+=(--yaw $TS_FEED_YAW)
[ -n "$TS_FEED_SEED" ] && PS_FEED_OPTS+=(--seed "$TS_FEED_SEED")
# 팀이 하나면 그 팀 도크로만, 여럿이면 배치 파일의 모든 도크에 번갈아 보낸다(--max는 전체 상자 수)
[ ${#PS_TEAMS[@]} = 1 ] && PS_FEED_OPTS+=(--only "${PS_TEAMS[0]}")
[ $PS_DEST = 1 ] || [ $PS_FEED = 0 ] || $(ts_sec inbound) python3 scripts/inbound_feeder.py --max "$PS_COUNT" --speed 1.0 --interval 3 \
  "${PS_FEED_OPTS[@]}" > log/feeder_test.log 2>&1 &
sleep 15
# n번째 상자가 작업대에 도착할 때까지 기다리는 함수
wait_box() { for i in $(seq 1 60); do grep -q "$1 → IB-01 작업대 도착" log/feeder_test.log && { sleep 2; return 0; }; sleep 2; done; return 1; }
