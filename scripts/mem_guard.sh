#!/bin/bash
# 메모리 감시: 시뮬레이션이 도는 동안 20초마다 남은 메모리를 log/memory.log에 적고,
# 남은 메모리(available)가 한계 아래로 떨어지면 시뮬레이션을 종료한다.
#
# 왜 있나: WSL은 메모리 한도(이 PC에서는 약 16 GB)를 다른 작업(편집기 서버, 다른 실행)과 나눠 쓴다.
# 한도를 다 쓰면 WSL 전체가 멈춰 간단한 명령도 응답하지 않게 된다(실제로 겪었다. 그때는 WSL을 재시작해야 했다).
# scripts/pick_setup.sh가 띄운다. scripts/sim_stop.sh가 시뮬레이션과 함께 이것도 끝낸다.
# 한계는 환경 변수 TS_MEM_MIN_MB(기본 1500)로 바꾼다.
cd "$(dirname "$0")/.." || exit 1
LIMIT=${TS_MEM_MIN_MB:-1500}
mkdir -p log; : > log/memory.log
n=0
while true; do
  avail=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
  echo "$(date +%H:%M:%S) 남은 메모리 ${avail} MB" >> log/memory.log
  if [ $((n % 6)) = 0 ]; then                    # 2분마다 많이 쓰는 프로세스 다섯 개를 적는다(원인을 찾을 때 쓴다)
    ps -eo rss,args --sort=-rss | sed -n 2,6p | awk '{printf "    %5d MB  %s %s %s\n", $1 / 1024, $2, $3, $4}' | cut -c1-140 >> log/memory.log
  fi
  if [ "$avail" -lt "$LIMIT" ]; then
    echo "$(date +%H:%M:%S) 남은 메모리가 ${LIMIT} MB 아래다 — 시뮬레이션을 종료한다" | tee -a log/memory.log
    bash scripts/sim_stop.sh >> log/memory.log 2>&1
    exit 0
  fi
  n=$((n + 1)); sleep 20
done
