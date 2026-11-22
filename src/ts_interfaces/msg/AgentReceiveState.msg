# 작업 관리 → 관제·Agent. Agent 하나의 수신 상태(설계 5.3절).
uint8 UNKNOWN = 0               # ACTIVE로 간주하지 않는다
uint8 ACTIVE = 1                # 제안·계획을 받아 검증한다
uint8 QUARANTINED = 2           # 격리됨. 받지 않는다
uint8 RECOVERY_SHADOW = 3       # 복귀 시험 중(아직 구현 없음)
string sender_agent_id
uint64 agent_receive_generation # 작업 관리가 발급한 수신 세대. 격리에 들어갈 때 1 늘고, 이전 세대의 계획은 거절한다
uint8 state
string reason_code              # 격리 사유
uint32 violations               # 이 세대에서 센 발신자 위반 수
