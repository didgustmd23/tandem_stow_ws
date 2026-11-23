# 작업 관리 → Agent·기록. 계획·제안 검증 결과(계약 4.4절). 토픽 /fleet/agent/decision.
uint8 UNSPECIFIED = 0           # 채우지 않은 결정. 수락으로 해석하지 않는다
uint8 ACCEPTED = 1              # 검증 통과, 실행에 반영(실행 성공은 아니다). ASSISTED에서만 쓴다(아직 구현 없음)
uint8 REJECTED = 2              # 검증 실패로 거절
uint8 RECORDED_ONLY = 3         # ADVISORY: 검증을 통과했고 기록만 했다
string sender_agent_id
string proposal_id              # 대상 제안 ID. 계획 결정이면 빈 문자열
string plan_id                  # 대상 계획 ID. 제안 결정이면 빈 문자열
uint64 plan_revision
uint64 snapshot_id              # 검증에 쓴(계획이 근거로 든) snapshot ID
uint8 decision
string reason_code              # OK, MODE_RECORD_ONLY, RECEIVER_NOT_ACTIVE, AUTH_FAILED, SCHEMA_INVALID, STALE_SNAPSHOT,
                                # STALE_GENERATION, TARGET_OUT_OF_SCOPE, PERMISSION_DENIED, EVIDENCE_MISMATCH,
                                # PRECONDITION_FAILED, RATE_LIMITED (계약 D-19)
string detail                   # 거절의 구체 사유(사람이 읽는 짧은 코드, 예: SLOT_NOT_FREE:rack_A-03/L2/0). 계약에는 없는 필드
