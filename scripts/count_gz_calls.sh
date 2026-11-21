#!/bin/bash
# 가제보 서버를 GDB 아래에서 띄우고, 지정한 함수들이 일정 시간 동안 몇 번 불리는지 센다.
# "만드는 함수와 지우는 함수의 횟수가 맞는가", "캐시가 맞는가(조회 횟수와 생성 횟수)"를 가릴 때 쓴다.
# Mesa 드라이버 안의 함수를 세려면 먼저 scripts/get_mesa_symbols.sh 로 기호를 받아 둔다.
#
# 사용: scripts/count_gz_calls.sh <로봇 설정 폴더 이름> [세는 시간(초)=30] [함수 ...]
#   함수를 주지 않으면 Mesa D3D12 드라이버의 생성·삭제·캐시 함수들을 센다.
#   환경 변수는 그대로 가제보 서버에 전해진다(예: MESA_EXTENSION_OVERRIDE, MESA_D3D12_DEFAULT_ADAPTER_NAME).
#   TS_GZ_ARGS 에 가제보 서버 인자를 더 줄 수 있다(예: TS_GZ_ARGS=--headless-rendering 이면 X 화면(GLX) 대신 EGL로 그린다).
#   결과는 화면과 log/heaptrack/count.log.
# 중단점마다 서버가 잠깐 멈추므로 시뮬레이션이 느려진다. 횟수의 비율만 보고, 속도나 메모리 증가율은 measure_gz_memory.sh 로 잰다.
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
ROBOT=${1:?로봇 설정 폴더 이름이 필요하다 (예: robot_2)}
COLLECT=${2:-30}
shift; shift 2>/dev/null
FUNCS=("$@")
[ ${#FUNCS[@]} -eq 0 ] && FUNCS=(d3d12_get_cmd_signature create_cmd_signature d3d12_draw_vbo d3d12_end_batch d3d12_flush_cmdlist
                                  d3d12_resource_create d3d12_resource_destroy d3d12_create_fence
                                  gz::sensors::v8::GpuLidarSensor::Update)
WORLD=tandem_warehouse
bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
mkdir -p log/heaptrack; rm -f log/heaptrack/count.log
CP_GZ=$(ros2 pkg prefix clearpath_gz)/share/clearpath_gz
export GZ_SIM_RESOURCE_PATH="$TS_WS/worlds:$CP_GZ/meshes:$(echo "$AMENT_PREFIX_PATH" | sed 's#:#/share:#g')/share"
{
  echo "set pagination off"; echo "set confirm off"; echo "set print thread-events off"; echo "set debuginfod enabled off"
  echo "set breakpoint pending on"
  [ -d "$HOME/.cache/ts_debug" ] && echo "set debug-file-directory /usr/lib/debug:$HOME/.cache/ts_debug"
  echo "handle SIGINT stop nopass"
  echo "run"
  for f in "${FUNCS[@]}"; do echo "break $f"; done
  echo "python"
  echo "import gdb"
  echo "for b in gdb.breakpoints(): b.ignore_count = 2000000000      # 멈추지 않고 횟수만 센다"
  echo "print('[gdb] 세는 지점', len(gdb.breakpoints()), '개', flush=True)"
  echo "end"
  echo "continue"
  echo "python"
  echo "for b in gdb.breakpoints(): print(f'[횟수] {b.location}: {b.hit_count}' + ('' if not b.pending else '  (함수를 찾지 못함)'), flush=True)"
  echo "end"
  echo "kill"; echo "quit"
} > log/heaptrack/count.cmd
# gz는 ruby 스크립트라 ruby를 직접 띄워야 서버가 gdb 아래에 잡힌다
gdb -q -batch -x log/heaptrack/count.cmd --args ruby "$(command -v gz)" sim "$TS_WS/worlds/$WORLD.sdf" -r -s $TS_GZ_ARGS > log/heaptrack/count.log 2>&1 &
GDB=$!
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' --ros-args -r __node:=clock_bridge > /dev/null 2>&1 &
server() { ps -eo pid,rss,args --sort=-rss | awk '/gz sim/ && /tandem_warehouse.sdf/ && !/gdb/ && !/awk/ {print $1; exit}'; }
rss() { ps -o rss= -p "$1" 2>/dev/null | awk '{printf "%d", $1 / 1024}'; }
for i in $(seq 1 40); do [ -n "$(server)" ] && [ "$(rss "$(server)")" -gt 150 ] && break; sleep 2; done
ov="TS_POSE_$ROBOT"; read -r X Y YAW <<<"${!ov:--5.5 -3.3 3.1416}"
ros2 launch clearpath_gz robot_spawn.launch.py setup_path:="$TS_WS/robots/$ROBOT/" world:=$WORLD use_sim_time:=true x:=$X y:=$Y yaw:=$YAW > log/heaptrack/spawn.log 2>&1 &
sleep 100
P=$(server)
kill -INT "$P"                                   # 1차 정지: 세는 지점을 걸고 다시 돌린다
sleep 8; T0=$(date +%s); C=$(rss "$P")
sleep "$COLLECT"
D=$(rss "$P"); DT=$(( $(date +%s) - T0 ))
kill -INT "$P"                                   # 2차 정지: 횟수를 적고 끝낸다
for i in $(seq 1 60); do kill -0 "$GDB" 2>/dev/null || break; sleep 1; done
bash scripts/sim_stop.sh > /dev/null 2>&1
echo "[세기] ${DT}초 동안 서버 메모리 ${C} → ${D} MB"
grep -a "^\[gdb\]\|^\[횟수\]\|Program received signal SIG[^I]" log/heaptrack/count.log | cut -c1-150
