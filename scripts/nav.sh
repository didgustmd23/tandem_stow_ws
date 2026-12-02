#!/bin/bash
# 로봇 한 대의 위치 추정(지도 서버 + AMCL)과 Nav2를 띄운다. 시뮬레이션이 떠 있어야 한다.
# 사용: scripts/nav.sh <robot_id> [지도 yaml]
# 위치 추정은 Clearpath의 Husky용 구성을, Nav2는 프로젝트 설정(config/nav2_a200.yaml)을 쓴다.
source "$(dirname "$0")/env.sh"
ROBOT=${1:?robot_id가 필요하다 (예: robot_2)}
MAP=${2:-$TS_WS/maps/tandem_warehouse_slam.yaml}   # SLAM으로 작성한 지도가 기본
[ -f "$MAP" ] || { echo "지도 파일이 없다: $MAP"; exit 1; }
SETUP="$TS_WS/robots/$ROBOT/"

PIDS=()
cleanup() { trap - INT TERM EXIT; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3
            for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM EXIT

$(ts_sec nav_$ROBOT) ros2 launch clearpath_nav2_demos localization.launch.py setup_path:="$SETUP" use_sim_time:=true map:="$MAP" &
PIDS+=($!)
sleep 4
$(ts_sec nav_$ROBOT) ros2 launch "$TS_WS/launch/nav2.launch.py" namespace:="$ROBOT" &
PIDS+=($!)
wait
