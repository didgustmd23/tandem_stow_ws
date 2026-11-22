#!/usr/bin/env python3
"""ADVISORY 모드로 돌린 운송 시나리오의 기록 파일에서 Agent 쪽 결과를 판정한다.

사용: python3 scripts/check_agent_run.py log/ops_ledger.jsonl
확인하는 것
  - Agent 창구가 ADVISORY로 떴다
  - 중앙 Agent의 계획이 하나 이상 기록됐고(RECORDED_ONLY), 거절·격리가 없다
  - 계획에 든 작업이 완료됐으면, Agent가 권한 자리와 규칙이 실제로 정한 자리를 견준 기록이 있다
  - 계획이 실행에 반영되지 않았다: 실제 목적지는 같은 상태의 규칙 계획과 같다
운송 자체의 성공 여부는 scripts/check_ops.py가 따로 판정한다.
"""
import json
import sys

path = sys.argv[1] if len(sys.argv) > 1 else 'log/ops_ledger.jsonl'
rows = [json.loads(line) for line in open(path) if line.strip()]
of = lambda kind: [r for r in rows if r['kind'] == kind]
ok = True


def check(passed, text):
    global ok
    ok = ok and passed
    print(f'[Agent 결과] {"통과" if passed else "실패"}: {text}')


modes = of('agent_mode')
check(bool(modes) and modes[-1]['mode'] == 'ADVISORY', f'Agent 창구 모드 {modes[-1]["mode"] if modes else "없음"}')
plans = of('agent_plan')
recorded = [p for p in plans if p['decision'] == 'RECORDED_ONLY']
rejected = [p for p in plans if p['decision'] != 'RECORDED_ONLY']
check(bool(recorded), f'기록된 계획 {len(recorded)}건, 거절 {len(rejected)}건'
      + (f' {[(p["plan_id"], p["reason"], p["detail"]) for p in rejected]}' if rejected else ''))
check(not of('agent_quarantined'), f'격리 {len(of("agent_quarantined"))}건')
for p in recorded:
    print(f'             {p["plan_id"]}: 작업 {p["tasks"]} → {p["destinations"]}'
          + ('' if p['same_as_rule'] else f'  (규칙은 {p["rule_destinations"]})'))
outcomes = {o['task_id']: o for o in of('agent_advice_outcome')}
done = {r['task_id'] for r in of('task') if r['state'] == 'COMPLETED'}
planned = {t for p in recorded for t in p['tasks']}
check(bool(planned & done) and (planned & done) <= set(outcomes),
      f'계획에 든 작업 가운데 완료된 것 {sorted(planned & done)} 모두에 권고와 견준 기록이 있다')
if done - planned:
    # 중앙 Agent는 팀이 쉬고 있을 때만 다음 회차를 계획한다. 싣는 도중에 도착한 물품은 계획 없이 규칙이 같은 회차에 싣는다
    print(f'[Agent 결과] 참고: 계획 없이 규칙만으로 처리된 작업 {sorted(done - planned)} (회차 도중에 도착)')
# 실행에 반영되지 않았는지: 실제 목적지는 마지막으로 기록된 계획 시점의 규칙 계획과 같아야 한다
last = {}
for p in recorded:
    for task_id, slot in p['rule_destinations'].items():
        last[task_id] = slot
actual = {o['task_id']: o['actual'] for o in outcomes.values()}
check(all(last.get(t) == actual[t] for t in actual), f'실제 목적지 {actual} 는 규칙이 정한 것이다(Agent 계획은 실행에 쓰이지 않았다)')
match = sum(1 for o in outcomes.values() if o['match'])
print(f'[Agent 결과] 참고: Agent의 권고와 실제 배정이 같은 작업 {match}/{len(outcomes)}')
print(f'[Agent 결과] 종합: {"통과" if ok else "실패"}')
sys.exit(0 if ok else 1)
