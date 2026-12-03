#!/bin/bash
# Fleet 예비 재배정 시험(설계 9.10절, 13.2절 P3·P4, E-33). 4대(team_1: robot_1·robot_2, 예비: robot_3·robot_4)를 띄워
#   A  운송 로봇 robot_2가 빈 채로 입고 도크에 가는 중 실행기를 죽인다 → 고장 판정, 정지·잠금 확인, robot_4로 바꿔 같은 회차를 잇는다
#   A2 robot_2의 실행기를 다시 띄운다 → 저절로 돌아오지 않고(FAULT 유지), 옛 실행 ID의 배정 확인은 거절된다
#   B  robot_2가 상자를 싣고 통로를 지나는 중 실행기를 죽인다 → 바꾸지 않고(SUBSTITUTION_REFUSED) 팀을 격리한다
#   C  조작 로봇 robot_1이 빈 손으로 입고 도크에 가는 중 실행기를 죽인다 → robot_3(조작 예비)으로 바꿔 집기부터 끝까지 잇는다
# 모두 4대로 띄운다(C는 TS_FLEET_C로 로봇을 고를 수 있다).
# 사용: scripts/demo_fleet.sh [A] [B] [C]   (고르지 않으면 모두. A는 A2까지. 모두 약 50분, 남은 메모리 6 GB 이상 필요)
# 기록은 log/fleet_e33.log
cd "$(dirname "$0")/.."
WANT=" ${*:-A B C} "
want() { [[ "$WANT" == *" $1 "* ]]; }
R() { ( source scripts/env.sh >/dev/null 2>&1; source install/setup.bash; "$@" ); }
O=log/fleet_e33.log; : > $O
note() { echo "$(date +%H:%M:%S) == $*" | tee -a $O; }
res() { note "자원: 남은 메모리 $(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo) MB, 부하 $(cut -d' ' -f1-3 /proc/loadavg)"; }
stop_all() {
  pkill -f "[d]emo_ops.sh"; pkill -f "[i]nbound_feeder"; pkill -f "[c]heck_ops.py"
  R bash scripts/sim_stop.sh 2>&1 | tail -1
  for i in $(seq 1 30); do [ "$(pgrep -fc '[g]z sim|[s]im_stop.sh|[m]ove_group|[c]ontroller_manager')" = 0 ] && break; sleep 3; done
}
start_demo() {
  TS_EXPECT="$EXPECT" TS_FLEET="${FLEET:-robot_1 robot_2 robot_3 robot_4}" TS_KEEP_SIM=1 setsid nohup bash scripts/demo_ops.sh --headless 2 > log/live_demo.log 2>&1 < /dev/null &
  for i in $(seq 1 150); do grep -q "작업 관리를 띄웠다" log/live_demo.log && return 0; grep -q "시작 실패\|준비 실패" log/live_demo.log && return 1; sleep 5; done
  return 1
}
# 끝까지 돌린 시연의 판정을 기록에 남긴다
finish_demo() {
  for i in $(seq 1 300); do grep -q "종합" log/live_demo.log && break; sleep 4; done
  note "$1 시연 결과: $(grep -a '종합' log/live_demo.log)"
  grep -a "\[결과\]" log/live_demo.log | tee -a $O
  res
  grep -a '"kind": "trip_resume"\|"kind": "hold"' $L | grep -a "ROBOT_FAULT\|trip_resume" | cut -c1-260 | tee -a $O
}
kill_exec() { pkill -9 -f "lib/ts_executor/[t]ask_executor.*__ns:=/$1"; }
L=log/ops_ledger.jsonl

if want A; then
# A의 판정 조건: robot_2는 고장 잠금으로 남고, 고장·재배정·회차 이어 감이 기록된다
EXPECT="--expect-lock robot_2=fault --expect-event robot_fault,substitution,trip_resume"

# ── A. P3 + 예비 투입(E-33 ①) ──
stop_all
note "A 시작: 4대(robot_1·robot_2 team_1, robot_3·robot_4 예비)"
start_demo || { note "A 기동 실패"; tail -5 log/live_demo.log | tee -a $O; stop_all; exit 1; }
res
for i in $(seq 1 120); do grep -q '"kind": "trip_start"' $L && break; sleep 2; done
sleep 1
note "A robot_2 실행기 SIGKILL(입고 도크로 가는 중, 실은 것 없음)"
kill_exec robot_2
for i in $(seq 1 30); do grep -q '"kind": "substitution' $L && break; sleep 2; done
grep -a '"kind": "robot_fault"\|"kind": "substitution' $L | cut -c1-400 | tee -a $O
res
finish_demo A

# ── A2. 고장 로봇 복귀(E-33 ③): 실행기를 다시 띄워도 자동으로 돌아오지 않고, 과거 명령은 배정 확인에서 막힌다 ──
note "A2 robot_2 실행기 다시 띄움"
R setsid nohup $(ts_sec executor_robot_2) ros2 launch ts_executor executor.launch.py namespace:=robot_2 role:=transport > log/executor_robot_2_restart.log 2>&1 < /dev/null &
sleep 20
R timeout 10 ros2 topic echo --once /fleet/robots 2>/dev/null | grep -a -A3 "robot_id: robot_2\|robot_id: robot_4" | grep -a "robot_id\|availability\|assignment_generation\|team_id" | tee -a $O
OLD=$(grep -a '"kind": "exec"' $L | grep -a '"robot": "robot_2"' | tail -1 | python3 -c "import sys, json; print(json.loads(sys.stdin.read())['execution_id'])" 2>/dev/null)
note "A2 robot_2의 과거 실행 $OLD 로 배정 확인 요청"
R timeout 15 $(ts_sec control_injector) ros2 service call /fleet/assignment_check ts_interfaces/srv/CheckAssignment "{request_id: e33, robot_id: robot_2, execution_id: '$OLD'}" 2>&1 | grep -a "valid\|reason" | tee -a $O
sleep 5
note "A2 뒤 robot_2 고장 판정 유지? $(grep -a -c '"kind": "substitution"' $L)번 재배정, Fleet 상태는 위"
stop_all
fi

if want B; then
# ── B. 물품을 실은 운송 로봇 고장(E-33 ②): 바꾸지 않고 격리 ──
note "B 시작"
EXPECT=""   # B는 시연 판정 전에 끝낸다(재배정 거절과 격리까지 본다)
stop_all
start_demo || { note "B 기동 실패"; stop_all; exit 1; }
for i in $(seq 1 200); do grep -q "OCCUPIED (robot_2)" log/live_demo.log && break; sleep 2; done
sleep 2
note "B robot_2 실행기 SIGKILL(통로 통과 중, 상자 실음)"
kill_exec robot_2
for i in $(seq 1 60); do grep -q '"kind": "failure_event"' $L && break; sleep 3; done
grep -a '"kind": "robot_fault"\|"kind": "substitution\|"kind": "failure_event"' $L | cut -c1-420 | tee -a $O
res
stop_all
fi

if want C; then
# ── C. 조작 로봇 예비 투입(E-33 ①, 조작 자리): robot_1이 빈 손으로 입고 도크에 가는 중 고장 → robot_3이 집기부터 잇는다 ──
EXPECT="--expect-lock robot_1=fault --expect-event robot_fault,substitution,trip_resume"
stop_all
# 4대로 띄운다. 예전에는 4대에 MoveIt 2벌·robot_3 인식까지 얹으면 실시간 비율(RTF)이 0.5 아래로 떨어져 3대로 줄였으나,
# 가제보 속도 조정 2단계 뒤 4대에서 RTF 0.985로 통과했다(docs/fleet.md 4·7절). 로봇을 고르려면 TS_FLEET_C
FLEET="${TS_FLEET_C:-robot_1 robot_2 robot_3 robot_4}"
C_T0=$(date +%s)
note "C 시작: $FLEET (team_1: robot_1·robot_2, 조작 예비 robot_3 — MoveIt·조작 서버·인식까지)"
start_demo || { note "C 기동 실패"; tail -5 log/live_demo.log | tee -a $O; stop_all; exit 1; }
res
for i in $(seq 1 480); do grep -q '"kind": "trip_start"' $L && break; sleep 0.5; done
# 로봇 컴퓨터가 멎은 것처럼 실행기와 Nav2를 함께 죽인다. 실행기만 죽이면 Nav2가 고장 판정(약 7초) 전까지 계속 몰아
# robot_1이 도크 진입로에 멈추고, 그러면 진입로를 막은 것으로 보고 교체를 거부하는 것이 맞다(fleet.substitution_blockers)
note "C robot_1 실행기·Nav2 SIGKILL(입고 도크로 막 출발, 집게 빔)"
pkill -9 -f "[c]omponent_container_isolated.*__node:=nav2_container.*__ns:=/robot_1( |$)"
kill_exec robot_1
for i in $(seq 1 30); do grep -q '"kind": "substitution' $L && break; sleep 2; done
grep -a '"kind": "robot_fault"\|"kind": "substitution' $L | cut -c1-500 | tee -a $O
res
finish_demo C
# robot_3이 실제로 조작했는가: 조작 서버가 받은 goal
# 조작 서버 기록은 실행마다 이어 쌓이므로 이번 C를 시작한 뒤의 것만 센다(줄의 [초] 시각)
goals_since() { awk -v t="$2" -F"[][]" '/Goal 완료/ { for (i = 1; i <= NF; i++) if ($i ~ /^[0-9]+\.[0-9]+$/) { if ($i + 0 >= t) n++; break } } END { print n + 0 }' "log/manipulation_$1.log" 2>/dev/null; }
note "C 이번 실행에서 조작 서버가 끝낸 goal: robot_3 $(goals_since robot_3 $C_T0)건, robot_1 $(goals_since robot_1 $C_T0)건"
stop_all
fi
note "끝"
