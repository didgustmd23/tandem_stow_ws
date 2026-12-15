# 보류 하나의 상태(설계 9.6절의 보류 수명주기). 소유: 작업 관리(ts_operations). 목록은 /fleet/holds(HoldStatusList).
# 보류는 "다음 단계 시작 차단"이다. 보류를 풀거나(RELEASED) 실패로 끝내는 것(FAILED_ISOLATED) 자체는 구동·인계·통로
# 잠금을 푸는 명령이 아니다. 각 잠금은 그 소유 조건으로 따로 처리한다.
# enum의 0은 "값이 채워지지 않음"으로 남겨 두고 쓰지 않는다(계약은 HOLD_PENDING을 0으로 둔다. 이 저장소의 규칙을 따른다).

uint8 STATE_HOLD_PENDING = 1     # 다음 단계를 막았고 안전 경계(진행 중 팔 동작의 끝, 두 로봇의 실제 정지)를 기다린다
uint8 STATE_HELD = 2             # 안전 경계가 확인됐다. 다음 확인을 기다린다
uint8 STATE_RECHECK = 3          # 보류 사유를 다시 판정하는 중
uint8 STATE_RELEASED = 4         # 사유가 해소되고 재개 조건이 모두 확인됐다(이 보류만 끝난다)
uint8 STATE_FAILED_ISOLATED = 5  # 이 보류의 자동 복구가 실패로 끝났다. 영향 범위를 격리하고 사후 검토 알림을 남겼다

uint8 STOP_UNKNOWN = 0
uint8 STOP_CONFIRMED = 1         # 영향 로봇의 실제 정지를 구동 게이트의 상태로 확인했다
uint8 STOP_NOT_CONFIRMED = 2     # 기한 안에 실제 정지를 확인하지 못했다(정지했다고 보고하지 않는다)

string hold_id                   # hold-…
uint8 state
string reason_code               # 예: LOAD_UNKNOWN, LOAD_LOST, INPUT_UNTRUSTED, OPERATOR_HOLD, SAFE_STOP, RECOVERY_EXHAUSTED
string source                    # D_RULE(작업 관리의 규칙) / OPERATOR(운영자·시험 하네스) / SAFE_STOP / AGENT(ASSISTED의 보류 요청)
string team_id
string[] robot_ids               # 다음 단계가 막힌 로봇
string[] task_ids
string[] object_ids
string station_id                # 입고 지점을 막은 보류면 그 지점
string detail                    # 사람이 읽는 사유
uint8 stop_state
uint32 recheck_count             # 재판정 횟수(이 보류의 예산)
uint32 recheck_limit             # 0이면 횟수 예산 없음(시간 예산만)
string failure_event_id          # FAILED_ISOLATED면 그 실패 사건
builtin_interfaces/Time created
builtin_interfaces/Time updated
