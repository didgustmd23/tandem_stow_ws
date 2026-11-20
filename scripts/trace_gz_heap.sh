#!/bin/bash
# 가제보 서버에 힙 추적 도구(heaptrack)를 붙여, 풀리지 않는 메모리를 어느 함수가 할당하는지 기록한다.
# 화면 없이 서버만 띄우고 로봇 한 대를 올린 뒤 일정 시간 돌리고 끝낸다. 기록은 log/heaptrack/ 에 남는다.
#
# 사용: scripts/trace_gz_heap.sh <로봇 설정 폴더 이름> [돌릴 시간(초)=150]
#   예: scripts/trace_gz_heap.sh robot_2 150
# 분석: heaptrack_print -f log/heaptrack/gz.*.zst ...   (scripts/trace_gz_heap.sh 끝에 요약을 낸다)
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
ROBOT=${1:?로봇 설정 폴더 이름이 필요하다 (예: robot_2)}
RUN=${2:-150}
WORLD=tandem_warehouse
bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
rm -rf log/heaptrack; mkdir -p log/heaptrack
CP_GZ=$(ros2 pkg prefix clearpath_gz)/share/clearpath_gz
export GZ_SIM_RESOURCE_PATH="$TS_WS/worlds:$CP_GZ/meshes:$(echo "$AMENT_PREFIX_PATH" | sed 's#:#/share:#g')/share"

# gz는 "#!/usr/bin/env ruby"로 시작하는 스크립트다. heaptrack gz ... 로 부르면 추적 설정(LD_PRELOAD)이 env 프로세스에서
# 소모되고(heaptrack은 자식으로 번지지 않게 그 설정을 지운다) 실제 서버인 ruby 프로세스에는 붙지 않아 기록이 빈다.
# 그래서 ruby를 직접 부른다.
heaptrack -o "$TS_WS/log/heaptrack/gz" ruby "$(command -v gz)" sim "$TS_WS/worlds/$WORLD.sdf" -r -s > log/heaptrack/gz_server.log 2>&1 &
HT=$!
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' --ros-args -r __node:=clock_bridge > /dev/null 2>&1 &
sleep 12
ov="TS_POSE_$ROBOT"; read -r X Y YAW <<<"${!ov:--5.5 -3.3 3.1416}"
ros2 launch clearpath_gz robot_spawn.launch.py setup_path:="$TS_WS/robots/$ROBOT/" world:=$WORLD use_sim_time:=true x:=$X y:=$Y yaw:=$YAW > log/heaptrack/spawn.log 2>&1 &
rss() { ps -eo rss,args | awk '/gz sim/ && /tandem_warehouse.sdf/ && !/heaptrack/ && !/awk/ {if ($1 > m) m = $1} END {printf "%d", m / 1024}'; }
sleep 60
A=$(rss); T0=$(date +%s)
echo "[추적] 로봇 $ROBOT 을 올렸다. ${RUN}초 동안 돌린다 (지금 가제보 ${A} MB)"
sleep "$RUN"
B=$(rss)
echo "[추적] 가제보 메모리 ${A} → ${B} MB: 분당 $(( (B - A) * 60 / ($(date +%s) - T0) )) MB 증가 (추적 도구가 붙어 있어 평소보다 느리게 돈다)"
# 가제보 서버를 먼저 끝내야 추적 기록이 온전히 닫힌다. 그 뒤에 나머지를 정리한다.
GZ=$(ps -eo pid,rss,args --sort=-rss | awk '/gz sim/ && /tandem_warehouse.sdf/ && !/heaptrack/ && !/awk/ {print $1; exit}')
kill -INT "$GZ" 2>/dev/null
for i in $(seq 1 30); do kill -0 "$GZ" 2>/dev/null || break; sleep 1; done
kill -0 "$GZ" 2>/dev/null && { echo "[추적] 가제보가 끝나지 않아 강제로 끝낸다(기록이 잘릴 수 있다)"; kill -9 "$GZ"; }
for i in $(seq 1 60); do kill -0 "$HT" 2>/dev/null || break; sleep 1; done
bash scripts/sim_stop.sh > /dev/null 2>&1
ls -la log/heaptrack/
