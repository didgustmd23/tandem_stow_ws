# 운영 모드와 시스템 상태(설계 5.1·9.5절). 발행: 작업 관리, 토픽 /fleet/mode(transient local, 바뀔 때와 1초마다).
uint8 SYSTEM_NORMAL = 1
uint8 SYSTEM_SAFE_STOP = 2       # 새 작업·재배정·Agent 계획 반영 금지. 정지·감시·기록은 계속. 작업 성공이 아니다

builtin_interfaces/Time stamp
string agent_mode                # OFF / ADVISORY / ASSISTED
uint8 system_state
string safe_stop_reason
