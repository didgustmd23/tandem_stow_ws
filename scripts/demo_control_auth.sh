#!/bin/bash
# 제어 평면 인증 점검(인증 2단계, docs/control-auth.md): 보안을 켜고 로봇 2대와 위치 추정·Nav2·정밀 정차·실행기·MoveIt·
# 조작 서버·작업 관리를 띄운 뒤 scripts/check_control_auth.py로 제어 경로를 자격별로 건드려 본다. 상자는 흘려보내지 않는다.
# 통과하면 log/control_auth_check.json을 남긴다(Agent 평면의 log/auth_check.json과 함께 작업 관리의 VERIFIED 조건). 약 10분.
# 사용: scripts/demo_control_auth.sh [--headless]
# 키 저장소가 먼저 있어야 한다(bash scripts/security_setup.sh). 끝나면 시뮬레이션을 스스로 종료한다(띄워 두려면 TS_KEEP_SIM=1).
export TS_SECURITY=1
TS_CONTROL_AUTH_START=$(mktemp); trap 'rm -f "$TS_CONTROL_AUTH_START"' EXIT
source "$(dirname "$0")/pick_setup.sh" "$@" --drive --no-feed 1 || exit 1
trap 'echo; echo "[점검] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
export TS_CONTROL_AUTH_LEDGER="$TS_WS/log/control_auth_ledger.jsonl"
rm -f "$TS_CONTROL_AUTH_LEDGER" "${TS_CONTROL_AUTH_LEDGER%.jsonl}_state.json"
$(ts_sec task_manager) ros2 run ts_operations task_manager --ros-args --enclave /tandem_stow/task_manager \
  -p use_sim_time:=true -p ledger:="$TS_CONTROL_AUTH_LEDGER" > log/task_manager_control_auth.log 2>&1 &
sleep 15
python3 scripts/check_control_auth.py
RESULT=$?
# 권한이 모자라 노드가 토픽·서비스·Action을 만들지 못하면(예: Nav2·MoveIt이 새로 여는 Action) 그 노드가 죽는데, 점검 사례가
# 그 노드를 건드리지 않으면 드러나지 않는다. 이번 실행이 쓴 기록에서 찾아 실패로 친다. 이 점검의 출력(control_auth_demo*.log)은
# 일부러 막힌 시도를 적으므로 뺀다.
DENIED=$(find log -maxdepth 1 -name '*.log' ! -name 'control_auth_demo*' -newer "$TS_CONTROL_AUTH_START" -exec grep -a -l "failed to create" {} + 2>/dev/null)
if [ -n "$DENIED" ]; then
  echo "[실패] 권한 부족으로 만들지 못한 이름이 있다(permissions.yaml에 더한다):"
  for f in $DENIED; do grep -a -o "failed to create [a-z]* \[[^]]*\]" "$f" | sort -u | sed "s|^|  $f: |"; done
  RESULT=1
  python3 - <<'EOF'   # 점검 기록도 실패로 고친다(작업 관리가 VERIFIED로 보지 않게)
import json
p = 'log/control_auth_check.json'
try:
    r = json.load(open(p, encoding='utf-8'))
except OSError:
    raise SystemExit
r['result'] = 'fail'
r['cases']['권한 부족으로 죽은 노드'] = dict(ok=False, detail='log/*.log의 failed to create')
json.dump(r, open(p, 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
EOF
else
  echo "[통과] 권한 부족으로 죽은 노드 없음"
fi
echo "[점검] 끝 ($([ $RESULT = 0 ] && echo 통과 || echo 실패)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
