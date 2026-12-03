#!/bin/bash
# 작업 관리 시연: 상자가 입고되면 작업 관리(ts_operations)가 작업을 등록하고, 두 로봇을 움직여
# 입고 도크에서 싣고 → 통로를 건너 → 목적지 선반에 넣고 → 돌아오게 한다. 사람이나 스크립트가 순서를 정하지 않는다.
# 사용: scripts/demo_ops.sh [--headless] [상자 수=2]
#   상자 수가 적재함 용량(3)보다 많으면 여러 번 왕복한다(선반 자리는 팀당 6곳).
#   관제 화면은 브라우저에서 http://localhost:8765/ 로 본다.
#   진행 상황(작업·통로 상태)은 이 창에도 한 줄씩 나온다. 기록은 log/ops_ledger.jsonl, 관리 노드 로그는 log/task_manager.log.
#   끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
#   환경 변수 TS_BATTERY_robot_1 / TS_BATTERY_robot_2 로 시작 잔량(%)을 준다(기본 100). 30 미만이면 싣기 전에 충전부터 한다.
#   환경 변수 TS_AGENT_MODE=ADVISORY 로 중앙 Agent와 로봇별 Agent를 함께 띄운다(기본 OFF). scripts/demo_agent.sh --sim 이 이것을 쓴다.
#   로봇별 Agent를 빼려면 TS_ROBOT_AGENTS=0. 어느 Agent의 계획·제안도 실행에 쓰이지 않는다(기록만).
#   환경 변수 TS_EXPECT 에 판정 조건을 더 줄 수 있다(예: TS_EXPECT="--expect-event charge").
#   프로세스 감독(설계 9.8절, 기본 켬): 작업 관리와 공용 감독기는 서비스 관리자 역할의 시험 하네스(service_wrapper)가 띄우고,
#   인식·조작 서버·Agent·관제 중계는 공용 감독기가 띄운다(config/supervision.yaml). 죽으면 작업 관리가 그 팀을 보류한 뒤
#   다시 띄운다. 끄려면 TS_SUPERVISE=0(예전처럼 이 스크립트가 직접 띄운다). 재시작 원장은 log/service_ledger.json,
#   log/supervisor_ledger.json. 하네스의 재시작 한도는 TS_SERVICE_RESTART_LIMIT(기본 3)·TS_SERVICE_RESTART_WINDOW(초, 600)
ARGS=(); COUNT=2
for a in "$@"; do
  case "$a" in
    --headless) ARGS+=(--headless) ;;
    *) COUNT=$a ;;
  esac
done
# 운영할 팀(설계 13.2절 P6): TS_TEAMS="team_1 team_2"면 두 팀이 각자의 입고 도크(IB-01·IB-02)에서 받아 동시에 일한다.
# 상자는 두 도크에 번갈아 들어온다(상자 수는 전체). TS_FLEET을 주지 않으면 운영할 팀의 로봇만 띄운다
TEAMS=(${TS_TEAMS:-team_1})
export TS_TEAMS="${TEAMS[*]}"
if [ -z "$TS_FLEET" ]; then
  export TS_FLEET="$(cd "$(dirname "$0")/.." && python3 -c "
import yaml; t = yaml.safe_load(open('worlds/tandem_warehouse.layout.yaml'))['teams']
print(*[r for k in '${TEAMS[*]}'.split() for r in (t[k]['manipulator'], t[k]['transport'])])")"
fi
[ "$COUNT" -gt $((6 * ${#TEAMS[@]})) ] && { echo "목적지 선반 자리가 팀당 6곳이라 상자 수는 $((6 * ${#TEAMS[@]})) 이하여야 한다"; exit 1; }
SUPERVISE=${TS_SUPERVISE:-1}
[ "$SUPERVISE" = 1 ] && export TS_MANIP_SUPERVISED=1     # 조작 서버는 pick_setup이 아니라 공용 감독기가 띄운다
source "$(dirname "$0")/pick_setup.sh" "${ARGS[@]}" --drive "$COUNT" || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
[ "$SUPERVISE" = 1 ] || for m in "${PS_MANIPS[@]}"; do for d in box_detector tray_detector; do
  L=log/$d.log; [ "$m" = robot_1 ] || L=log/${d}_$m.log
  ros2 run ts_perception $d --ros-args -r __ns:=/$m -r /tf:=tf -r /tf_static:=tf_static \
    -p use_sim_time:=true > $L 2>&1 &
done; done
: > log/ops_ledger.jsonl
rm -f log/ops_ledger_state.json   # 시연은 빈 상태에서 시작한다(작업 관리는 상태 파일이 있으면 되살린다)
# TS_AGENT_MODE=ADVISORY 를 주면 중앙 Agent(모의 LLM)가 계획을 내고 작업 관리가 검증·기록한다. 실제 운송은 그대로 규칙이 정한다
AGENT_MODE=${TS_AGENT_MODE:-OFF}
# 학습된 이동시간 예측 모델이 있으면 주행 구간마다 예측과 실제 시간을 기록한다(참고값, 운영에는 쓰지 않는다). 끄려면 TS_ETA=0
ETA=()
[ "${TS_ETA:-1}" != 0 ] && [ -f "$TS_WS/models/eta_a200.pkl" ] && ETA=(-p "eta_model:=$TS_WS/models/eta_a200.pkl")
# TS_SIM_APPLY_CANDIDATES=1: 조작 로봇 Agent의 후보 선호를 집기에 반영한다(시뮬레이션 시험 전용, 발신자 인증 없음).
# TS_AGENT_MODE=ADVISORY일 때만 켜진다(작업 관리가 확인한다)
SIM_APPLY=()
[ "${TS_SIM_APPLY_CANDIDATES:-0}" = 1 ] && SIM_APPLY=(-p sim_apply_candidates:=true)
# TS_SIM_APPLY_CANDIDATES=observe: 비교 시험의 대조군. 관측 단계와 의견 선택은 같게 하고 집기에는 싣지 않는다
[ "${TS_SIM_APPLY_CANDIDATES:-0}" = observe ] && SIM_APPLY=(-p sim_apply_candidates:=true -p sim_observe_only:=true)
# TS_INJECT_DOCK_SHORT=m: 시험용. 첫 회차에 조작 로봇이 입고 도크에서 m만큼 덜 들어가 선다(음수면 더 들어간다, docs/reobserve.md).
# TS_INJECT_LOST_RESPONSES=N: 시험용. 작업 관리가 처음 N번의 로컬 작업 수락 응답을 잃은 것으로 친다(응답 유실 E-04).
# 실행 ID로 실행기에 결과를 묻고 이어 가야 한다(같은 동작을 두 번 하지 않는다)
# 집기 후보 게시(조작 쪽, Agent를 켤 때): 성공 확률 모델이 있으면 후보마다 확률이 붙는다
GRASP=()
[ -f "$TS_WS/models/grasp_a200.pkl" ] && GRASP=(-p "model:=$TS_WS/models/grasp_a200.pkl")
# Fleet(설계 9.10절): TS_FLEET에 적은 로봇 가운데 팀 자리에 앉지 않은 것은 같은 역할의 예비다(config/fleet.yaml)
FLEET_CSV=$(echo ${TS_FLEET:-robot_1 robot_2} | tr ' ' ',')
TEAMS_ARG="[$(IFS=,; echo "${TEAMS[*]}")]"
if [ "$SUPERVISE" = 1 ]; then
  # 공용 감독기가 맡을 것: 허용 목록(config/supervision.yaml) 가운데 이번 시연에 쓰는 것
  # 조작 로봇마다(운영하는 팀의 것과 조작 예비, pick_setup.sh의 PS_MANIPS) 인식 두 개와 조작 서버. robot_1은 예전 이름을 쓴다
  SUP=(dashboard_bridge)
  for m in "${PS_MANIPS[@]}"; do
    S=""; [ "$m" = robot_1 ] || S="_$m"
    SUP+=(box_detector$S tray_detector$S manipulation_server$S)
  done
  if [ "$AGENT_MODE" != OFF ]; then
    SUP+=(central_agent)
    if [ "${TS_ROBOT_AGENTS:-1}" != 0 ]; then
      # TS_FLEET의 로봇마다 Agent 하나(예비 포함), 조작 로봇마다 집기 후보 게시. 자리에 앉은 Agent만 추론한다(docs/agent.md)
      for r in "${PS_MANIPS[@]}"; do S=""; [ "$r" = robot_1 ] || S="_$r"; SUP+=(grasp_candidates$S); done
      for r in "${PS_FLEET[@]}"; do SUP+=(robot_agent_$r); done
    fi
  fi
  # 감독기가 띄우는 조작 서버의 enclave(보안을 끄면 빈 값)
  export TS_SEC_MANIP_robot_1="$(ts_sec manip_robot_1)" TS_SEC_MANIP_robot_3="$(ts_sec manip_robot_3)"
  export TS_GRASP_ARGS="${GRASP[*]}" TS_AGENT_POLICY="${TS_AGENT_POLICY:-rule}"
  TM_CMD="${TS_SEC_ENV} ros2 run ts_operations task_manager --ros-args --enclave /tandem_stow/task_manager -p use_sim_time:=true -p \"agent_mode:='$AGENT_MODE'\" ${ETA[*]} ${SIM_APPLY[*]} -p inject_lost_responses:=${TS_INJECT_LOST_RESPONSES:-0} -p inject_dock_short:=${TS_INJECT_DOCK_SHORT:-0.0} -p fleet_robots:=$FLEET_CSV -p \"teams:=$TEAMS_ARG\""
  SUP_CMD="$(ts_sec supervisor) ros2 run ts_supervisor supervisor --config config/supervision.yaml --ledger log/supervisor_ledger.json --only $(IFS=,; echo "${SUP[*]}") --ros-args -p use_sim_time:=true"
  # 재시작 원장: 시연은 새 배치로 시작한다. 원장은 여기서만 만든다(감독기·하네스는 원장이 없으면 뜨지 않는다)
  rm -f log/service_ledger.json log/supervisor_ledger.json
  ros2 run ts_supervisor init_ledger log/service_ledger.json log/supervisor_ledger.json > /dev/null
  ros2 run ts_supervisor service_wrapper --ledger log/service_ledger.json \
    --limit "${TS_SERVICE_RESTART_LIMIT:-3}" --window "${TS_SERVICE_RESTART_WINDOW:-600}" \
    --service task_manager log/task_manager.log "$TM_CMD" \
    --service supervisor log/supervisor.log "$SUP_CMD" > log/service_wrapper.log 2>&1 &
  echo "[시연] 프로세스 감독: 작업 관리·감독기는 시험 하네스가, ${SUP[*]}는 공용 감독기가 띄운다"
else
  $TS_SEC_ENV ros2 run ts_operations task_manager --ros-args --enclave /tandem_stow/task_manager -p use_sim_time:=true -p "agent_mode:='$AGENT_MODE'" "${ETA[@]}" "${SIM_APPLY[@]}" \
    -p inject_lost_responses:="${TS_INJECT_LOST_RESPONSES:-0}" -p inject_dock_short:="${TS_INJECT_DOCK_SHORT:-0.0}" -p fleet_robots:="$FLEET_CSV" -p "teams:=$TEAMS_ARG" \
    > log/task_manager.log 2>&1 &
  if [ "$AGENT_MODE" != OFF ]; then
    $TS_SEC_ENV ros2 run ts_agent central_agent --ros-args --enclave /tandem_stow/agent_central -p use_sim_time:=true -p backend:=mock \
      -p mock_policy:="${TS_AGENT_POLICY:-rule}" > log/central_agent.log 2>&1 &
    if [ "${TS_ROBOT_AGENTS:-1}" != 0 ]; then
      for r in "${PS_MANIPS[@]}"; do
        S=""; [ "$r" = robot_1 ] || S="_$r"
        ros2 run ts_grasp_ml grasp_candidates --ros-args -r __ns:=/$r -p use_sim_time:=true "${GRASP[@]}" \
          > log/grasp_candidates$S.log 2>&1 &
      done
      # 로봇별 Agent(TS_FLEET의 로봇마다, 예비 포함): 조작 로봇은 집기 후보 선호·보류 요청, 운송 로봇은 적재 미확인·저전력에
      # 따른 보류 요청을 낸다. 자리에 앉지 않은 Agent에게는 snapshot이 가지 않는다
      for r in "${PS_FLEET[@]}"; do
        ROLE=TRANSPORTER; [ "$(ps_role "$r")" = manipulator ] && ROLE=MANIPULATOR
        $TS_SEC_ENV ros2 run ts_agent robot_agent --ros-args --enclave /tandem_stow/agent_$r -r __ns:=/$r -p use_sim_time:=true -p role:=$ROLE -p backend:=mock \
          > log/robot_agent_$r.log 2>&1 &
      done
    fi
  fi
  # 관제 화면: 작업·통로·로봇 상태를 브라우저로 본다(읽기 전용)
  $(ts_sec dashboard) ros2 run ts_operations dashboard_bridge --ros-args -p use_sim_time:=true > log/dashboard_bridge.log 2>&1 &
fi
if [ "$AGENT_MODE" != OFF ]; then
  echo "[시연] 중앙 Agent (모드 $AGENT_MODE, 모의 LLM 정책 ${TS_AGENT_POLICY:-rule})"
  [ "${TS_ROBOT_AGENTS:-1}" != 0 ] && echo "[시연] 로봇별 Agent(${PS_FLEET[*]}, 자리에 앉은 것만 추론)와 집기 후보 게시(${PS_MANIPS[*]},성공 확률 모델 $([ ${#GRASP[@]} -gt 0 ] && echo 있음 || echo 없음))"
fi
echo "[시연] 작업 관리를 띄웠다. 입고 상자 $COUNT개를 기다린다"
echo "[시연] 관제 화면: http://localhost:8765/"
$(ts_sec judge) python3 scripts/check_ops.py "$COUNT" --timeout $((600 + 500 * ((COUNT + 2) / 3))) $TS_EXPECT
RESULT=$?
pkill -f inbound_feeder 2>/dev/null
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
