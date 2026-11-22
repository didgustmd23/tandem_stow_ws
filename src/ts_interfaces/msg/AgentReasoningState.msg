# Agent 어댑터 → 작업 관리·관제. Agent의 추론 처리 상태(설계 8절). 토픽 /fleet/agent/<agent_id>/reasoning_state.
uint8 DISABLED = 0              # 비활성
uint8 IDLE = 1                  # 대기 중
uint8 REASONING = 2             # 추론 중
uint8 VALIDATING = 3            # 어댑터가 출력 형식을 검사하거나 작업 관리의 결정을 기다리는 중
uint8 ACCEPTED = 4              # 작업 관리가 수락함
uint8 REJECTED = 5              # 작업 관리가 거절함
uint8 FALLBACK = 6              # 형식 오류·지연으로 출력을 버렸다. 운영은 규칙대로 진행된다
builtin_interfaces/Time stamp
string sender_agent_id
uint8 state
string model_id                 # 추론 모델 식별자(모의 LLM이면 mock:<정책>)
float32 last_latency_s          # 마지막 추론 한 번에 걸린 시간(벽시계 초)
uint32 plans_sent               # 이 세션에서 제출한 계획 수
uint32 outputs_discarded        # 이 세션에서 형식 오류·지연으로 버린 출력 수
string last_error               # 마지막으로 출력을 버린 사유(없으면 빈 문자열)
