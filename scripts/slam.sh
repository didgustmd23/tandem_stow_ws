#!/bin/bash
# 로봇 한 대로 SLAM(slam_toolbox, 지도 작성 모드)과 Nav2를 띄운다. 시뮬레이션이 떠 있어야 한다.
# 사용: scripts/slam.sh <robot_id>
# SLAM 지도의 원점은 로봇이 처음 선 자리다. 월드 좌표와 맞추려면 로봇을 월드 원점에 두고 시작한다
# (scripts/make_map.sh 참고). 기존 지도는 읽지 않고 새로 작성한다.
source "$(dirname "$0")/env.sh"
ROBOT=${1:?robot_id가 필요하다 (예: robot_2)}
SETUP="$TS_WS/robots/$ROBOT/"

PIDS=()
cleanup() { trap - INT TERM EXIT; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3
            for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM EXIT

$(ts_sec nav_$ROBOT) ros2 launch clearpath_nav2_demos slam.launch.py setup_path:="$SETUP" use_sim_time:=true mode:=mapping &
PIDS+=($!)
sleep 5
$(ts_sec nav_$ROBOT) ros2 launch "$TS_WS/launch/nav2.launch.py" namespace:="$ROBOT" slam:=true &
PIDS+=($!)
wait
