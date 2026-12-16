# Agent(중앙·로봇별)의 기동 설정과 기동. 시연 스크립트가 source로 쓴다(scripts/demo_ops.sh, scripts/demo_recovery.sh).
# pick_setup.sh를 먼저 source해 둬야 한다(PS_FLEET, PS_MANIPS, ps_role).
#
# TS_AGENT_MODE=ADVISORY 를 주면 중앙 Agent가 계획을, 로봇별 Agent가 제안을 내고 작업 관리가 검증·기록한다(기본 OFF).
# 실제 운송은 그대로 규칙이 정한다. 로봇별 Agent를 빼려면 TS_ROBOT_AGENTS=0
AGENT_MODE=${TS_AGENT_MODE:-OFF}
# 부하 측정용(docs/agent.md "4대로 넓히는 조건"): 모의 LLM이 정한 초만큼 늦게 답한다. TS_AGENT_DELAY는 중앙 Agent,
# TS_AGENT_DELAY_ROBOT은 로봇별 Agent(주지 않으면 TS_AGENT_DELAY와 같다). 로컬 LLM 실측은 중앙 계획 약 10초, 로봇별 제안
# 약 1~3.5초다. TS_AGENT_BUSY=1이면 그동안 코어 하나를 바쁘게 돌린다(같은 PC에서 CPU로 추론하는 경우의 흉내). 기본은 모두 없음
mock_args() {   # $1 지연(초). 매개변수가 실수형이라 10처럼 정수로 주면 노드가 뜨지 않는다: 소수로 적는다
  local a=""
  [ -n "$1" ] && a="-p mock_delay:=$(awk -v d="$1" 'BEGIN {printf "%.3f", d}')"
  [ "${TS_AGENT_BUSY:-0}" = 1 ] && a="$a -p mock_busy:=true"
  echo "$a"
}
# 추론 백엔드: TS_AGENT_BACKEND=mock(기본) | ollama. 로봇별 Agent만 따로 고르려면 TS_ROBOT_AGENT_BACKEND(주지 않으면 같다).
# ollama는 TS_OLLAMA_URL(scripts/env.sh가 정한다)의 로컬 LLM(TS_OLLAMA_MODEL, 기본 qwen3.5:9b)을 쓴다.
# TS_AGENT_TIMEOUT·TS_ROBOT_AGENT_TIMEOUT: 답을 기다리는 초(기본 노드 값 20초). 넘으면 버리고 FALLBACK
agent_args() {   # $1 백엔드 $2 지연(모의) $3 제한 시간 $4 중앙이면 central
  local a
  if [ "$1" = ollama ]; then a="-p backend:=ollama -p ollama_model:=${TS_OLLAMA_MODEL:-qwen3.5:9b}"
  else a="-p backend:=mock $(mock_args "$2")"; [ "$4" = central ] && a="$a -p mock_policy:=${TS_AGENT_POLICY:-rule}"; fi
  [ -n "$3" ] && a="$a -p timeout:=$(awk -v d="$3" 'BEGIN {printf "%.1f", d}')"
  echo "$a"
}
AGENT_BACKEND=${TS_AGENT_BACKEND:-mock}; ROBOT_AGENT_BACKEND=${TS_ROBOT_AGENT_BACKEND:-$AGENT_BACKEND}
TS_AGENT_ARGS="$(agent_args "$AGENT_BACKEND" "$TS_AGENT_DELAY" "$TS_AGENT_TIMEOUT" central)"
TS_ROBOT_AGENT_ARGS="$(agent_args "$ROBOT_AGENT_BACKEND" "${TS_AGENT_DELAY_ROBOT:-$TS_AGENT_DELAY}" "$TS_ROBOT_AGENT_TIMEOUT")"
if [ "$AGENT_MODE" != OFF ] && [ "$AGENT_BACKEND$ROBOT_AGENT_BACKEND" != mockmock ]; then
  # 로컬 LLM이 닿는지 먼저 본다(닿지 않으면 Agent가 모두 FALLBACK이 되어 시험이 뜻이 없다)
  curl -s -m 5 "$TS_OLLAMA_URL/api/version" > /dev/null || { echo "[시연] 로컬 LLM에 닿지 않는다: $TS_OLLAMA_URL"; return 1; }
fi
# 집기 후보 게시(조작 쪽, Agent를 켤 때): 성공 확률 모델이 있으면 후보마다 확률이 붙는다
GRASP=()
[ -f "$TS_WS/models/grasp_a200.pkl" ] && GRASP=(-p "model:=$TS_WS/models/grasp_a200.pkl")

# 감독기 없이 Agent를 띄운다(감독기를 쓰는 시연은 config/supervision.yaml로 띄운다). AGENT_MODE가 OFF면 아무것도 하지 않는다
start_agents() {
  [ "$AGENT_MODE" = OFF ] && return 0
  $TS_SEC_ENV ros2 run ts_agent central_agent --ros-args --enclave /tandem_stow/agent_central -p use_sim_time:=true $TS_AGENT_ARGS \
    > log/central_agent.log 2>&1 &
  [ "${TS_ROBOT_AGENTS:-1}" = 0 ] && return 0
  local r S ROLE
  for r in "${PS_MANIPS[@]}"; do
    S=""; [ "$r" = robot_1 ] || S="_$r"
    ros2 run ts_grasp_ml grasp_candidates --ros-args -r __ns:=/$r -p use_sim_time:=true "${GRASP[@]}" \
      > log/grasp_candidates$S.log 2>&1 &
  done
  # 로봇별 Agent(TS_FLEET의 로봇마다, 예비 포함): 조작 로봇은 집기 후보 선호·보류 요청, 운송 로봇은 적재 미확인·저전력에
  # 따른 보류 요청을 낸다. 자리에 앉지 않은 Agent에게는 snapshot이 가지 않는다
  for r in "${PS_FLEET[@]}"; do
    ROLE=TRANSPORTER; [ "$(ps_role "$r")" = manipulator ] && ROLE=MANIPULATOR
    $TS_SEC_ENV ros2 run ts_agent robot_agent --ros-args --enclave /tandem_stow/agent_$r -r __ns:=/$r -p use_sim_time:=true -p role:=$ROLE $TS_ROBOT_AGENT_ARGS \
      > log/robot_agent_$r.log 2>&1 &
  done
}

announce_agents() {
  [ "$AGENT_MODE" = OFF ] && return 0
  echo "[시연] 중앙 Agent (모드 $AGENT_MODE, 백엔드 $AGENT_BACKEND, 로봇별 Agent 백엔드 $ROBOT_AGENT_BACKEND$([ "$AGENT_BACKEND" = mock ] && echo ", 모의 LLM 정책 ${TS_AGENT_POLICY:-rule}"))"
  [ "${TS_ROBOT_AGENTS:-1}" != 0 ] && echo "[시연] 로봇별 Agent(${PS_FLEET[*]}, 자리에 앉은 것만 추론)와 집기 후보 게시(${PS_MANIPS[*]}, 성공 확률 모델 $([ ${#GRASP[@]} -gt 0 ] && echo 있음 || echo 없음))"
  return 0
}
