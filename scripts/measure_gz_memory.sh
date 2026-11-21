#!/bin/bash
# 가제보 서버(gz sim)의 메모리가 얼마나 빨리 느는지 잰다. 화면 없이 띄우고, 일정 시간 뒤부터 15초마다 재서
# 분당 증가량을 낸다. 구성을 바꿔 가며 불러 어느 요소가 메모리를 늘리는지 좁히는 데 쓴다.
#
# 사용: scripts/measure_gz_memory.sh <이름표> [--warm 초] [--samples 개수] [--kill-bridge 패턴]... [--] [로봇 ...]
#   로봇을 하나도 주지 않으면 월드만 띄운다.
#   --kill-bridge 패턴   로봇이 뜬 뒤, 명령줄에 패턴이 들어 있는 중계 프로세스를 끝낸다(여러 번 줄 수 있다).
#                        가제보의 카메라·라이다는 구독자가 없으면 그리지 않으므로, 중계를 끊으면 그 센서의 그리기가 멈춘다.
#   환경 변수는 그대로 물려받는다(예: GALLIUM_DRIVER=llvmpipe 로 렌더링 드라이버를 바꿔 잰다).
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
LABEL=$1; shift
WARM=60; SAMPLES=7; KILLS=(); ROBOTS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --warm) WARM=$2; shift ;;
    --samples) SAMPLES=$2; shift ;;
    --kill-bridge) KILLS+=("$2"); shift ;;
    --) ;;
    *) ROBOTS+=("$1") ;;
  esac
  shift
done
bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
if [ ${#ROBOTS[@]} -eq 0 ]; then
  CP_GZ=$(ros2 pkg prefix clearpath_gz)/share/clearpath_gz
  export GZ_SIM_RESOURCE_PATH="$TS_WS/worlds:$CP_GZ/meshes"
  gz sim "$TS_WS/worlds/tandem_warehouse.sdf" -r -s > log/measure_gz.log 2>&1 &
else
  bash scripts/sim_fleet.sh --headless --no-feed "${ROBOTS[@]}" > log/measure_gz.log 2>&1 &
fi
rss() { ps -eo rss,args | awk '/gz sim/ && /tandem_warehouse.sdf/ && !/awk/ {if ($1 > m) m = $1} END {printf "%d", m / 1024}'; }
sleep "$WARM"
for k in "${KILLS[@]}"; do
  # 중계 실행 파일만 끝낸다. 패턴만으로 고르면 이 스크립트 자신(인자에 패턴이 들어 있다)까지 걸린다.
  n=0
  for pid in $(pgrep -f "$k"); do
    case "$(cat /proc/$pid/comm 2>/dev/null)" in
      parameter_bridg*|image_bridge) kill "$pid" 2>/dev/null && n=$((n + 1)) ;;
    esac
  done
  echo "[$LABEL] 중계 종료: '$k' ($n개)"
done
[ ${#KILLS[@]} -gt 0 ] && sleep 10
# 배속은 시뮬레이션 시각이 벽시계 대비 얼마나 나아갔는지로 잰다. 통계 토픽의 real_time_factor는 순간값이라
# 0.03~1.4로 튀어 믿을 수 없다(같은 실행에서 0.08로 찍혔는데 실제 진행은 1.0이었다).
simtime() { timeout 6 gz topic -e -n 1 -t /world/tandem_warehouse/stats 2>/dev/null | python3 -c "
import re, sys
m = re.search(r'sim_time\s*\{([^}]*)\}', sys.stdin.read())
s = re.search(r'(?<!n)sec:\s*(\d+)', m.group(1)) if m else None
n = re.search(r'nsec:\s*(\d+)', m.group(1)) if m else None
print((int(s.group(1)) if s else 0) + (int(n.group(1)) if n else 0) / 1e9 if m else '')"; }
s0=$(simtime); w0=$(date +%s.%N)
first=$(rss); t0=$(date +%s); line="$first"
for i in $(seq 2 "$SAMPLES"); do sleep 15; last=$(rss); line="$line $last"; done
dt=$(( $(date +%s) - t0 ))
s1=$(simtime); w1=$(date +%s.%N)
rtf=$([ -n "$s0" ] && [ -n "$s1" ] && python3 -c "print(f'{($s1 - $s0) / ($w1 - $w0):.2f}')")
avail=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
echo "[$LABEL] gz sim 메모리(MB): $line → 분당 $(( (last - first) * 60 / dt )) MB 증가 (배속 ${rtf:-?}, 남은 메모리 ${avail} MB)"
bash scripts/sim_stop.sh >/dev/null 2>&1
pkill -9 -f "gz sim.*tandem_warehouse.sdf" 2>/dev/null
sleep 2
