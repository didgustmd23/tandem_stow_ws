#!/bin/bash
# 로봇 한 대의 위치 추정(지도 서버 + AMCL)과 Nav2를 띄운다. 시뮬레이션이 떠 있어야 한다.
# 사용: scripts/nav.sh <robot_id> [지도 yaml]
# 위치 추정은 프로젝트 설정(config/localization_a200.yaml, Clearpath Husky 설정에서 AMCL 센서 모형만 바꿈)을,
# Nav2는 프로젝트 설정(config/nav2_a200.yaml)을 쓴다. 가제보·Isaac·실제 로봇이 같은 설정이다.
source "$(dirname "$0")/env.sh"
ROBOT=${1:?robot_id가 필요하다 (예: robot_2)}
MAP=${2:-$TS_WS/maps/tandem_warehouse_slam.yaml}   # SLAM으로 작성한 지도가 기본
[ -f "$MAP" ] || { echo "지도 파일이 없다: $MAP"; exit 1; }
SETUP="$TS_WS/robots/$ROBOT/"

PIDS=()
cleanup() { trap - INT TERM EXIT; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3
            for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM EXIT

# 위치 추정(지도 서버·AMCL·수명 관리)과 Nav2는 로봇마다 노드 컨테이너 하나씩에 넣는다(노드마다 프로세스를 띄우면 4대에서
# 약 4 GB였다, docs/fleet.md 2절). TS_NAV_COMPOSITION=0이면 예전처럼 노드마다 프로세스로 띄운다
COMP=$([ "${TS_NAV_COMPOSITION:-1}" = 1 ] && echo true || echo false)
$(ts_sec nav_$ROBOT) ros2 launch "$TS_WS/launch/localization.launch.py" setup_path:="$SETUP" use_sim_time:=true map:="$MAP" \
  use_composition:=$COMP &
PIDS+=($!)
sleep 4
$(ts_sec nav_$ROBOT) ros2 launch "$TS_WS/launch/nav2.launch.py" namespace:="$ROBOT" use_composition:=$COMP &
PIDS+=($!)
wait
