#!/bin/bash
# RViz2로 로봇 한 대의 주행 상태를 본다: 지도, 라이다, 위치 추정, 경로, costmap, 로봇 모델.
# 시뮬레이션을 화면 없이 띄우고(두 로봇 + 위치 추정 + Nav2) Clearpath의 주행용 RViz 설정으로 RViz2를 연다.
# 사용: scripts/view_rviz.sh [robot_1|robot_2]     (기본 robot_1)
#   RViz의 "2D Goal Pose"로 목표를 찍으면 그 로봇이 Nav2로 간다(작업 관리는 띄우지 않는다).
#   RViz 창을 닫으면 시뮬레이션도 함께 끝난다. 준비에 약 3분 걸린다.
#   가제보 메모리가 실행 내내 조금씩 늘므로 오래 띄워 두지 않는다(남은 메모리가 1.5 GB 아래로 가면 스스로 끝난다).
ROBOT=${1:-robot_1}
source "$(dirname "$0")/pick_setup.sh" --headless --drive 1 || exit 1
trap 'echo; echo "[RViz] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
echo "[RViz] $ROBOT 의 주행 화면을 연다. 창을 닫으면 시뮬레이션도 끝난다."
ros2 launch clearpath_viz view_navigation.launch.py namespace:="$ROBOT" use_sim_time:=true > log/rviz.log 2>&1
echo "[RViz] 창이 닫혔다. 시뮬레이션을 종료한다."
bash scripts/sim_stop.sh | tail -1
