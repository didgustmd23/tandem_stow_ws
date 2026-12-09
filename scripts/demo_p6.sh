#!/bin/bash
# 두 팀 동시 운영의 장애·반복·장시간 시험(설계 13.2절 P6의 나머지). 4대가 모두 자리에 앉는다(예비 없음).
#   D  두 팀이 일하는 중 team_1의 운송 로봇 robot_2가 상자를 싣고 통로를 지날 때 로봇 컴퓨터가 멎는다(실행기·Nav2 SIGKILL)
#      → 예비가 없고 물품·통로 때문에 바꾸지 않는다. team_1만 격리되고, robot_2가 쥔 통로는 풀리지 않은 채 남는다.
#      team_2는 남은 통로로 끝까지 일하고 돌아와야 한다(그 통로를 받지 않는다)
#   E  상자 12개(팀당 6개, 팀마다 두 회차)를 한 번에 운영한다. 1분마다 메모리·부하를 기록해 누적되는지 본다
#   F  설정 비교용: 두 팀 상자 4개 운송을 RTF를 기록하며 돌린다(scripts/rtf_probe.py, TS_P6_TAG로 기록 이름을 나눈다)
# 사용: scripts/demo_p6.sh [D] [E] [F]   (고르지 않으면 D E. D 약 20분, E 약 50분, F 약 15분. 남은 메모리 6 GB 이상 필요)
# 기록은 log/fleet_p6.log, 자원 기록은 log/p6_resources_<시험>.log
cd "$(dirname "$0")/.."
WANT=" ${*:-D E} "
want() { [[ "$WANT" == *" $1 "* ]]; }
R() { ( source scripts/env.sh >/dev/null 2>&1; source install/setup.bash; "$@" ); }
O=log/fleet_p6.log; : > $O
L=log/ops_ledger.jsonl
note() { echo "$(date +%H:%M:%S) == $*" | tee -a $O; }
res() { note "자원: 남은 메모리 $(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo) MB, 부하 $(cut -d' ' -f1-3 /proc/loadavg)"; }
stop_all() {
  [ -n "$SAMPLER" ] && kill $SAMPLER 2>/dev/null; SAMPLER=
  pkill -f "[d]emo_ops.sh"; pkill -f "[i]nbound_feeder"; pkill -f "[c]heck_ops.py"
  R bash scripts/sim_stop.sh 2>&1 | tail -1
  for i in $(seq 1 30); do [ "$(pgrep -fc '[g]z sim|[s]im_stop.sh|[m]ove_group|[c]ontroller_manager')" = 0 ] && break; sleep 3; done
}
# 1분마다: 벽시계 초, 남은 메모리(MB), 1분 부하, 기록 파일 줄 수, 끝난 작업 수
sample() {
  local f=log/p6_resources_$1.log t0=$(date +%s)
  echo "# 초 남은메모리MB 부하1분 기록줄수 완료작업" > $f
  while true; do
    echo "$(( $(date +%s) - t0 )) $(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo) $(cut -d' ' -f1 /proc/loadavg)" \
         "$(wc -l < $L 2>/dev/null || echo 0) $(grep -a -c '"state": "COMPLETED"' $L 2>/dev/null)" >> $f
    sleep 60
  done
}
start_demo() {   # $1 상자 수
  TS_TEAMS="team_1 team_2" TS_EXPECT="$EXPECT" TS_KEEP_SIM=1 setsid nohup bash scripts/demo_ops.sh --headless "$1" > log/live_demo.log 2>&1 < /dev/null &
  for i in $(seq 1 150); do grep -q "작업 관리를 띄웠다" log/live_demo.log && return 0; grep -q "시작 실패\|준비 실패" log/live_demo.log && return 1; sleep 5; done
  return 1
}
finish_demo() {
  for i in $(seq 1 900); do grep -q "종합" log/live_demo.log && break; sleep 4; done
  note "$1 시연 결과: $(grep -a '종합' log/live_demo.log)"
  grep -a "\[결과\]\|--- 판정" log/live_demo.log | tee -a $O
  res
}

if want D; then
EXPECT="--expect-stop-team team_1 --expect-lock robot_2=fault --expect-event robot_fault,substitution_refused,failure_event"
stop_all
note "D 시작: 두 팀(team_1: robot_1·robot_2, team_2: robot_3·robot_4), 상자 4개"
start_demo 4 || { note "D 기동 실패"; tail -5 log/live_demo.log | tee -a $O; stop_all; exit 1; }
sample D & SAMPLER=$!
res
for i in $(seq 1 600); do grep -q "OCCUPIED (robot_2)" log/live_demo.log && break; sleep 1; done
sleep 2
note "D robot_2 실행기·Nav2 SIGKILL(상자를 싣고 통로 통과 중, 로봇 컴퓨터가 멎은 것처럼)"
grep -a "OCCUPIED (robot_2)" log/live_demo.log | tail -1 | tee -a $O
pkill -9 -f "[c]omponent_container_isolated.*__node:=nav2_container.*__ns:=/robot_2( |$)"
pkill -9 -f "lib/ts_executor/[t]ask_executor.*__ns:=/robot_2"
for i in $(seq 1 60); do grep -q '"kind": "failure_event"' $L && break; sleep 3; done
grep -a '"kind": "robot_fault"\|"kind": "substitution\|"kind": "failure_event"\|"kind": "team_stopped"' $L | cut -c1-500 | tee -a $O
res
finish_demo D
# team_2가 robot_2가 쥔 통로를 받은 적이 있는가(고장 뒤의 통로 기록)
note "D 고장 뒤 통로 기록:"
awk '/"kind": "robot_fault"/ {f=1} f && /"kind": "corridor"/' $L | cut -c1-200 | tee -a $O
stop_all
fi

if want F; then
# ── F. 설정 비교용: 두 팀 상자 4개 운송을 RTF를 기록하며 돌린다(TS_P6_TAG로 기록 이름을 나눈다) ──
EXPECT=""
TAG=${TS_P6_TAG:-F}
stop_all
note "F($TAG) 시작: 두 팀, 상자 4개, RTF 기록 (Agent ${TS_AGENT_MODE:-OFF}, 추론 지연 중앙 ${TS_AGENT_DELAY:-0}초·로봇별 ${TS_AGENT_DELAY_ROBOT:-${TS_AGENT_DELAY:-0}}초, CPU 사용 ${TS_AGENT_BUSY:-0})"
start_demo 4 || { note "F 기동 실패"; tail -5 log/live_demo.log | tee -a $O; stop_all; exit 1; }
sample "F_$TAG" & SAMPLER=$!
R python3 scripts/rtf_probe.py "log/p6_rtf_$TAG.log" &
# Agent 동시 추론·센서 수신(scripts/agent_load_probe.py). Agent를 끈 실행에서도 센서는 잰다(비교 기준)
R python3 scripts/agent_load_probe.py "log/p6_agent_load_$TAG.json" &
finish_demo "F($TAG)"
pkill -TERM -f "[r]tf_probe.py"; pkill -TERM -f "[a]gent_load_probe.py"; sleep 2
note "F($TAG) $(tail -1 log/p6_rtf_$TAG.log)"
# 제어 주기 초과: Nav2 제어기가 20 Hz를 지키지 못했다고 남긴 경고 수(로봇별)
note "F($TAG) Nav2 제어 주기 초과 경고: $(for r in robot_1 robot_2 robot_3 robot_4; do echo -n "$r $(grep -a -c 'Control loop missed its desired rate' log/nav_$r.log 2>/dev/null) "; done)"
note "F($TAG) Agent·센서: $(python3 -c "import json; print(json.dumps(json.load(open('log/p6_agent_load_$TAG.json')), ensure_ascii=False))" 2>/dev/null | cut -c1-1500)"
stop_all
fi

if want E; then
EXPECT=""
stop_all
note "E 시작: 두 팀, 상자 12개(팀당 6개)"
start_demo 12 || { note "E 기동 실패"; tail -5 log/live_demo.log | tee -a $O; stop_all; exit 1; }
sample E & SAMPLER=$!
res
finish_demo E
note "E 자원 기록(log/p6_resources_E.log):"
cat log/p6_resources_E.log | tee -a $O
stop_all
fi
note "끝"
