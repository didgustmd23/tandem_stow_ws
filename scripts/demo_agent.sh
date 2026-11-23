#!/bin/bash
# 중앙 Agent와 로봇별 Agent(설계의 E 영역) 시연·점검.
#
# 사용: scripts/demo_agent.sh [경우 이름 ...]      시뮬레이션 없이 계획·제안의 제출·검증·기록·거절·격리를 확인한다(21가지, 약 7분)
#       scripts/demo_agent.sh --sim [상자 수=2]    전체 운송 시나리오를 ADVISORY 모드로 돌린다(화면 없음, 약 10분).
#                                                 중앙 Agent가 계획을, 로봇별 Agent가 제안을 내고 작업 관리가 기록하되,
#                                                 실제 운송은 규칙대로 된다. 로봇별 Agent를 빼려면 TS_ROBOT_AGENTS=0
#   --sim 에서 환경 변수 TS_AGENT_POLICY(rule | last_rack, 기본 rule)로 모의 LLM의 정책을 고른다.
#
# 추론은 모의 LLM(mock)이 한다. 로컬 LLM(Ollama)은 scripts/eval_agent_llm.py, scripts/eval_robot_agent_llm.py 로 따로 잰다.
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
if [ "$1" = "--sim" ]; then
  export TS_AGENT_MODE=ADVISORY
  bash scripts/demo_ops.sh --headless "${2:-2}"
  RESULT=$?
  ROBOTS=(); [ "${TS_ROBOT_AGENTS:-1}" != 0 ] && ROBOTS=(--robots)
  python3 scripts/check_agent_run.py log/ops_ledger.jsonl "${ROBOTS[@]}" || RESULT=1
  exit $RESULT
fi
python3 scripts/check_agent.py "$@"
RESULT=$?
# 띄웠다 내린 노드가 남긴 공유 메모리 파일을 치운다(주인 없는 것만)
[ -x /opt/ros/jazzy/bin/fastdds ] && /opt/ros/jazzy/bin/fastdds shm clean >/dev/null 2>&1
exit $RESULT
