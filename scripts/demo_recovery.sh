#!/bin/bash
# 실패 복구 시연: 고장 상황을 일부러 만들고, 작업 관리가 정해진 예산 안에서 복구하거나 깨끗하게 실패 처리하는지 본다.
# 사용: scripts/demo_recovery.sh [--headless] <시나리오>
#
#   retry    복구되는 고장 두 가지(상자 2개).
#            - 첫 집기를 헛집기로 만든다(조작 서버의 시험용 주입). 기대: 집게에 물체가 없는 것을 알아채고,
#              팔을 접고 다시 관측해서 집는다.
#            - 가운데 통로 C-01을 장애물로 막는다. 기대: 그 통로를 받은 로봇이 지나지 못하고, 통로를
#              BLOCKED_UNKNOWN으로 둔 뒤 다른 통로를 받아 건넌다.
#            끝: 두 상자 모두 선반에 놓이고 로봇은 대기 위치로 돌아온다. C-01은 BLOCKED_UNKNOWN으로 남는다.
#
#   exhaust  복구할 수 없는 고장(상자 2개).
#            - 두 번째 상자를 집으려고 내려가는 순간에 그 상자를 없앤다. 기대: 헛집기를 알아채고 다시 찾지만
#              상자가 없어 재관측 예산(3회)을 다 쓴다.
#            끝: 두 번째 작업만 FAILED. 이미 실은 첫 상자는 선반까지 배달하고, 로봇은 대기 위치로 돌아와
#            그 입고 지점을 보류한다.
#
#   load-lost  운송 중 적재 이탈. 상자 둘을 싣고 통로를 지나는 도중에 첫 상자가 적재함에서 사라진다.
#            끝: 운송 로봇의 실행 계층이 LOST로 판정해 스스로 구동을 잠그고, 작업 관리가 팀의 주행을 세운다.
#            두 작업은 FAILED. 로봇은 그 자리에 선다(사람이 확인해야 한다).
#
#   Agent: TS_AGENT_MODE=ADVISORY(와 TS_AGENT_BACKEND=ollama 등, scripts/agents.sh)를 주면 중앙·로봇별 Agent도 띄운다(기록만).
#   관제 화면은 http://localhost:8765/ 로 본다. 끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
ARGS=(); SCENARIO=
for a in "$@"; do
  case "$a" in
    --headless) ARGS+=(--headless) ;;
    *) SCENARIO=$a ;;
  esac
done
case "$SCENARIO" in
  retry) export TS_INJECT_GRASP_FAILURES=1
         EXPECT=(--expect-corridor C-01=BLOCKED_UNKNOWN --expect-retry grasp,reroute) ;;
  exhaust) EXPECT=(--expect task-0002=FAILED --expect-retry grasp,reobserve) ;;
  load-lost) EXPECT=(--expect task-0001=FAILED,task-0002=FAILED --expect-stop --expect-event load_alarm
                     --expect-lock robot_2=protection:load --any-corridor) ;;
  *) echo "시나리오를 고른다: retry, exhaust 또는 load-lost"; exit 1 ;;
esac
source "$(dirname "$0")/pick_setup.sh" "${ARGS[@]}" --drive 2 || exit 1
source "$(dirname "$0")/agents.sh" || { bash scripts/sim_stop.sh >/dev/null 2>&1; exit 1; }
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
for d in box_detector tray_detector; do
  ros2 run ts_perception $d --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
    -p use_sim_time:=true > log/$d.log 2>&1 &
done
: > log/ops_ledger.jsonl
rm -f log/ops_ledger_state.json   # 시연은 빈 상태에서 시작한다(작업 관리는 상태 파일이 있으면 되살린다)
$(ts_sec task_manager) ros2 run ts_operations task_manager --ros-args -p use_sim_time:=true -p "agent_mode:='$AGENT_MODE'" > log/task_manager.log 2>&1 &
start_agents
announce_agents
$(ts_sec dashboard) ros2 run ts_operations dashboard_bridge --ros-args -p use_sim_time:=true > log/dashboard_bridge.log 2>&1 &
echo "[시연] 시나리오 '$SCENARIO'. 관제 화면: http://localhost:8765/"
if [ "$SCENARIO" = retry ]; then
  $(ts_sec judge) python3 scripts/inject_fault.py block-corridor C-01
  echo "[고장 주입] 첫 집기는 헛집기가 된다(조작 서버의 시험용 주입 1회)"
elif [ "$SCENARIO" = load-lost ]; then
  $(ts_sec judge) python3 scripts/inject_fault.py remove-in-transit box_001 &
else
  $(ts_sec judge) python3 scripts/inject_fault.py remove-on-descend box_002 &
fi
$(ts_sec judge) python3 scripts/check_ops.py 2 --timeout 1500 "${EXPECT[@]}"
RESULT=$?
pkill -f inbound_feeder 2>/dev/null; pkill -f inject_fault 2>/dev/null
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
