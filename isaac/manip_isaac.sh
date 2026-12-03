#!/bin/bash
# Isaac Sim에 띄운 조작 로봇(isaac/run_robot.py)에 WSL에서 조작 계층을 붙인다.
#   팔·집게 중계(isaac/arm_bridge.py) → 보유 감시·상자·적재함 인식 → MoveIt → 조작 서버(manipulate_object)
# 가제보 시나리오(scripts/pick_setup.sh)와 같은 노드·설정이다. 가제보에서 ros2_control이 내던 팔 궤적·집게 Action만
# arm_bridge가 대신 낸다. 주행 계층(isaac/nav_isaac.sh)과 함께 쓰거나, 정차한 채 조작만 시험할 때는 혼자 쓴다
# (로봇 기술(robot_state_publisher)이 없으면 isaac/isaac_platform.launch.py를 함께 띄운다).
# 사용: isaac/manip_isaac.sh [robot_id=robot_1]
#   TS_ARM_SPEED(0.5) TS_GRIPPER_GRASP(0.26) TS_VERIFY_HOLDING(true): pick_setup.sh와 같다
#   TS_REQUIRE_LEASE: 기본 false. 실행기(ts_executor)를 함께 띄울 때만 true로 한다(lease를 줄 곳이 없으면 모든 동작이 거절된다)
# 확인(2026-12-03): 입고 작업대 앞에서 카메라 인식 → 집기 → 보유 확인 → 옆에 놓기 → 접기 성공, 물리 발산 0회(docs/experiments.md 5절)
ROBOT=${1:-robot_1}
source "$(dirname "$0")/isaac_env.sh"
cd "$TS_WS"
SETUP="$TS_WS/robots/$ROBOT/"
mkdir -p log

PIDS=()
cleanup() { trap - INT TERM EXIT; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3
            for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM EXIT

for i in $(seq 1 60); do                 # Isaac 쪽 시계가 보일 때까지 기다린다
  ros2 topic list 2>/dev/null | grep -q "^/clock$" && break
  sleep 2
done
if ! ros2 node list 2>/dev/null | grep -q "^/$ROBOT/robot_state_publisher$"; then
  echo "[manip_isaac] 로봇 기술이 없어 플랫폼(robot_state_publisher·EKF)을 함께 띄운다"
  ros2 launch "$TS_WS/isaac/isaac_platform.launch.py" namespace:="$ROBOT" > "log/isaac_platform_$ROBOT.log" 2>&1 &
  PIDS+=($!)
fi
python3 "$TS_WS/isaac/arm_bridge.py" --ros-args -r __ns:=/"$ROBOT" -p use_sim_time:=true > "log/isaac_arm_bridge_$ROBOT.log" 2>&1 &
PIDS+=($!)
ros2 run ts_perception hand_monitor --ros-args -r __ns:=/"$ROBOT" -p use_sim_time:=true > "log/isaac_hand_monitor_$ROBOT.log" 2>&1 &
PIDS+=($!)
for det in box_detector tray_detector; do
  ros2 run ts_perception $det --ros-args -r __ns:=/"$ROBOT" -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true \
    > "log/isaac_${det}_$ROBOT.log" 2>&1 &
  PIDS+=($!)
done
sleep 3
ros2 launch clearpath_manipulators moveit.launch.py setup_path:="$SETUP" use_sim_time:=true > "log/isaac_moveit_$ROBOT.log" 2>&1 &
PIDS+=($!)
ros2 launch ts_manipulation manipulation.launch.py setup_path:="$SETUP" velocity_scale:="${TS_ARM_SPEED:-0.5}" \
  gripper_grasp:="${TS_GRIPPER_GRASP:-0.26}" verify_holding:="${TS_VERIFY_HOLDING:-true}" \
  require_lease:="${TS_REQUIRE_LEASE:-false}" > "log/isaac_manipulation_$ROBOT.log" 2>&1 &
PIDS+=($!)
echo "[manip_isaac] $ROBOT 조작 계층 기동. 기록은 log/isaac_*_$ROBOT.log"
wait
