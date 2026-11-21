#!/bin/bash
# 가제보 서버를 GDB 아래에서 띄우고, 메모리를 새로 받아 오는 순간의 호출 경로를 모은다(scripts/trace_gz_gdb.py).
# 화면 없이 서버만 띄우고 로봇 한 대를 올린 뒤, 안정된 다음부터 일정 시간만 모은다. 결과는 log/heaptrack/growth.txt.
#
# 사용: scripts/trace_gz_gdb.sh <로봇 설정 폴더 이름> [모으는 시간(초)=40]
# gz는 "#!/usr/bin/env ruby" 스크립트라 gdb --args gz ... 로는 서버를 잡지 못한다. ruby를 직접 띄운다.
# ~/.cache/ts_debug 에 디버그 기호(.build-id/xx/....debug)를 두면 Mesa 드라이버 안의 함수 이름까지 나온다.
# (우분투 디버그 패키지 mesa-libgallium-dbgsym 에서 꺼낸다. 없으면 드라이버 안은 ?? 로 나온다.)
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
ROBOT=${1:?로봇 설정 폴더 이름이 필요하다 (예: robot_2)}
COLLECT=${2:-40}
WORLD=tandem_warehouse
bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
mkdir -p log/heaptrack; rm -f log/heaptrack/growth.txt log/heaptrack/gdb.log
CP_GZ=$(ros2 pkg prefix clearpath_gz)/share/clearpath_gz
export GZ_SIM_RESOURCE_PATH="$TS_WS/worlds:$CP_GZ/meshes:$(echo "$AMENT_PREFIX_PATH" | sed 's#:#/share:#g')/share"
cat > log/heaptrack/gdb.cmd <<EOF
set pagination off
set confirm off
set print thread-events off
set debuginfod enabled off
$([ -d "$HOME/.cache/ts_debug" ] && echo "set debug-file-directory /usr/lib/debug:$HOME/.cache/ts_debug")
handle SIGINT stop nopass
handle SIGSEGV stop print
source $TS_WS/scripts/trace_gz_gdb.py
run
echo [gdb] ===== 할당기 통계 1 (추적 시작) =====\n
call (void)malloc_stats()
python install()
continue
echo [gdb] ===== 할당기 통계 2 (추적 끝) =====\n
call (void)malloc_stats()
python report('$TS_WS/log/heaptrack/growth.txt')
kill
quit
EOF
gdb -q -batch -x log/heaptrack/gdb.cmd --args ruby "$(command -v gz)" sim "$TS_WS/worlds/$WORLD.sdf" -r -s > log/heaptrack/gdb.log 2>&1 &
GDB=$!
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' --ros-args -r __node:=clock_bridge > /dev/null 2>&1 &
server() { ps -eo pid,rss,args --sort=-rss | awk '/gz sim/ && /tandem_warehouse.sdf/ && !/gdb/ && !/awk/ {print $1; exit}'; }   # 서버는 뜬 뒤 프로세스 이름을 "gz sim ..."으로 바꾼다
rss() { ps -o rss= -p "$1" 2>/dev/null | awk '{printf "%d", $1 / 1024}'; }
for i in $(seq 1 40); do [ -n "$(server)" ] && [ "$(rss "$(server)")" -gt 150 ] && break; sleep 2; done
ov="TS_POSE_$ROBOT"; read -r X Y YAW <<<"${!ov:--5.5 -3.3 3.1416}"
ros2 launch clearpath_gz robot_spawn.launch.py setup_path:="$TS_WS/robots/$ROBOT/" world:=$WORLD use_sim_time:=true x:=$X y:=$Y yaw:=$YAW > log/heaptrack/spawn.log 2>&1 &
sleep 70
P=$(server); A=$(rss "$P"); sleep 30; B=$(rss "$P")
echo "[추적] 서버 PID $P, 추적 전 30초 동안 ${A} → ${B} MB"
kill -INT "$P"                                   # 1차 정지: gdb가 추적 지점을 걸고 다시 돌린다
sleep 5; T0=$(date +%s); C=$(rss "$P")
sleep "$COLLECT"
D=$(rss "$P")
echo "[추적] 모으는 동안 ${C} → ${D} MB ($(( $(date +%s) - T0 ))초)"
kill -INT "$P"                                   # 2차 정지: gdb가 결과를 쓰고 끝낸다
for i in $(seq 1 60); do kill -0 "$GDB" 2>/dev/null || break; sleep 1; done
bash scripts/sim_stop.sh > /dev/null 2>&1
grep -a "^\[gdb\]\|Program received\|Segmentation" log/heaptrack/gdb.log | head -8
