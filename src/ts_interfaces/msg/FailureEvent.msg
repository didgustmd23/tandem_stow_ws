# 실패 사건 하나(설계 9.5절 "알림·사후 처리"). 발행: 작업 관리. 토픽 /fleet/failures(사건마다), 최근 100건은
# /fleet/failures/history(FailureEventList). 기록 파일(ops_ledger.jsonl)이 기준이다.
# 수신자의 응답·읽음은 작업 종료나 잠금 해제의 조건이 아니다.

string failure_event_id          # fail-…
builtin_interfaces/Time stamp
string classification            # POST_REVIEW_REQUIRED(사후 검토 필요)
string cause_code                # 실제 원인: RECOVERY_UNSUPPORTED, RECHECK_BUDGET_EXHAUSTED, BUDGET_EXHAUSTED, LOAD_LOST 등
string hold_id
string team_id
string[] task_ids                # 이 사건으로 FAILED가 된 작업
string[] robot_ids               # 격리된 로봇
string[] object_ids
string station_id                # 격리된 입고 지점(있으면)
string[] corridor_ids            # 점유가 불명확해 막아 둔 통로(있으면)
string attempts                  # 시도·예산 사용(사람이 읽는 요약)
string object_states             # 물체 상태(사람이 읽는 요약). UNKNOWN·LOST는 그대로 둔다
uint8 stop_state                 # HoldStatus.STOP_*
string follow_up                 # 후속 작업 판정(어떤 작업이 왜 막혔거나 계속되는지)
string post_action               # 필요한 사후 조치
string detail
