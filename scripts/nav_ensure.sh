#!/bin/bash
# 로봇 한 대의 Nav2(주행 계획·제어 노드들)가 켜졌는지 확인하고, 안 켜졌으면 Nav2만 다시 띄운다.
# 사용: scripts/nav_ensure.sh <robot_id>        (scripts/nav.sh 로 띄운 뒤, 위치 추정을 초기화한 다음에 부른다)
# 반환: 켜졌으면 0, 세 번 다시 띄워도 안 켜지면 1.
#
# Nav2는 노드 13개를 차례로 설정·활성화하는데, 그 도중 한 노드의 상태 전환 응답이 유실되면
# 기동이 그 자리에서 영영 멈춘다(관찰: "Configuring controller_server"에서 정지, 여러 프로그램이 한꺼번에
# 뜰 때 발생). 저절로 풀리지 않으므로 Nav2 노드만 지우고 다시 띄운다. 위치 추정(지도 서버·AMCL)은 그대로 둔다.
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
ROBOT=${1:?robot_id가 필요하다 (예: robot_2)}
LOG="log/nav_$ROBOT.log"
active() { grep -a -q "lifecycle_manager_navigation.*Managed nodes are active" "$1" 2>/dev/null; }

for TRY in 0 1 2 3; do
  for i in $(seq 1 30); do
    active "$LOG" && exit 0
    sleep 2
  done
  [ $TRY = 3 ] && break
  echo "[준비] $ROBOT의 Nav2가 켜지지 않았다 — Nav2만 다시 띄운다 ($((TRY + 1))/3)"
  pkill -f "nav2.launch.py namespace:=$ROBOT( |$)" 2>/dev/null
  sleep 3
  pgrep -af "__ns:=/$ROBOT( |$)" | grep -E "nav2_|opennav_" | grep -v -E "nav2_amcl|nav2_map_server|lifecycle_manager_localization" \
    | awk '{print $1}' | xargs -r kill -9 2>/dev/null
  sleep 2
  LOG="log/nav2_retry_$ROBOT.log"
  # 처음 띄울 때(scripts/nav.sh)와 같은 묶음 여부로 띄운다(Isaac은 TS_NAV_COMPOSITION=0, isaac/nav_isaac.sh 참고)
  $(ts_sec nav_$ROBOT) ros2 launch "$TS_WS/launch/nav2.launch.py" namespace:="$ROBOT"     use_composition:=$([ "${TS_NAV_COMPOSITION:-1}" = 1 ] && echo true || echo false) > "$LOG" 2>&1 &
  disown
done
echo "[준비] $ROBOT의 Nav2 시작 실패 — $LOG 확인"
exit 1
