#!/bin/bash
# Fleet 예비 재배정 시험(설계 9.10절, 13.2절 P3·P4, E-33). 4대(team_1: robot_1·robot_2, 예비: robot_3·robot_4)를 띄워
#   A  운송 로봇 robot_2가 빈 채로 입고 도크에 가는 중 실행기를 죽인다 → 고장 판정, 정지·잠금 확인, robot_4로 바꿔 같은 회차를 잇는다
#   A2 robot_2의 실행기를 다시 띄운다 → 저절로 돌아오지 않고(FAULT 유지), 옛 실행 ID의 배정 확인은 거절된다
#   B  robot_2가 상자를 싣고 통로를 지나는 중 실행기를 죽인다 → 바꾸지 않고(SUBSTITUTION_REFUSED) 팀을 격리한다
# 사용: scripts/demo_fleet.sh   (약 35분, 남은 메모리 6 GB 이상 필요). 기록은 log/fleet_e33.log
cd "$(dirname "$0")/.."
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
  TS_EXPECT="$EXPECT" TS_FLEET="robot_1 robot_2 robot_3 robot_4" TS_KEEP_SIM=1 setsid nohup bash scripts/demo_ops.sh --headless 2 > log/live_demo.log 2>&1 < /dev/null &
  for i in $(seq 1 150); do grep -q "작업 관리를 띄웠다" log/live_demo.log && return 0; grep -q "시작 실패\|준비 실패" log/live_demo.log && return 1; sleep 5; done
  return 1
}
kill_exec() { pkill -9 -f "lib/ts_executor/[t]ask_executor.*__ns:=/$1"; }
L=log/ops_ledger.jsonl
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
for i in $(seq 1 260); do grep -q "종합" log/live_demo.log && break; sleep 4; done
note "A 시연 결과: $(grep -a '종합' log/live_demo.log)"
grep -a "\[결과\]" log/live_demo.log | tee -a $O
res
grep -a '"kind": "trip_resume"\|"kind": "hold"' $L | grep -a "ROBOT_FAULT\|trip_resume" | cut -c1-260 | tee -a $O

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

# ── B. 물품을 실은 운송 로봇 고장(E-33 ②): 바꾸지 않고 격리 ──
note "B 시작"
EXPECT=""   # B는 시연 판정 전에 끝낸다(재배정 거절과 격리까지 본다)
start_demo || { note "B 기동 실패"; stop_all; exit 1; }
for i in $(seq 1 200); do grep -q "OCCUPIED (robot_2)" log/live_demo.log && break; sleep 2; done
sleep 2
note "B robot_2 실행기 SIGKILL(통로 통과 중, 상자 실음)"
kill_exec robot_2
for i in $(seq 1 60); do grep -q '"kind": "failure_event"' $L && break; sleep 3; done
grep -a '"kind": "robot_fault"\|"kind": "substitution\|"kind": "failure_event"' $L | cut -c1-420 | tee -a $O
res
stop_all
note "끝"
