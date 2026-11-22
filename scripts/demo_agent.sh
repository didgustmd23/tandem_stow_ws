#!/bin/bash
# 중앙 Agent(설계의 E 영역) 시연·점검.
#
# 사용: scripts/demo_agent.sh [경우 이름 ...]      시뮬레이션 없이 계획의 제출·검증·기록·거절·격리를 확인한다(약 3분)
#       scripts/demo_agent.sh --sim [상자 수=2]    전체 운송 시나리오를 ADVISORY 모드로 돌린다(화면 없음, 약 10분).
#                                                 중앙 Agent가 계획을 내고 작업 관리가 기록하되, 실제 운송은 규칙대로 된다
#   --sim 에서 환경 변수 TS_AGENT_POLICY(rule | last_rack, 기본 rule)로 모의 LLM의 정책을 고른다.
#
# 추론은 모의 LLM(mock)이 한다. 실제 모델은 아직 연결하지 않았다(src/ts_agent/ts_agent/backend.py).
source "$(dirname "$0")/env.sh"
cd "$TS_WS"
if [ "$1" = "--sim" ]; then
  export TS_AGENT_MODE=ADVISORY
  bash scripts/demo_ops.sh --headless "${2:-2}"
  RESULT=$?
  python3 scripts/check_agent_run.py log/ops_ledger.jsonl || RESULT=1
  exit $RESULT
fi
python3 scripts/check_agent.py "$@"
RESULT=$?
# 띄웠다 내린 노드가 남긴 공유 메모리 파일을 치운다(주인 없는 것만)
[ -x /opt/ros/jazzy/bin/fastdds ] && /opt/ros/jazzy/bin/fastdds shm clean >/dev/null 2>&1
exit $RESULT
