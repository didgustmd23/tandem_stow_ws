# 그룹 작업 하나의 상태: 물품 하나를 입고 지점에서 목적지 자리로 옮기는 일. 소유: 작업 관리(ts_operations).
# 설계 8절의 그룹 작업 상태 머신. 보류는 작업 상태가 아니라 따로 관리한다(/fleet/holds, HoldStatus). 보류 중에도 작업은 RUNNING일 수 있다.
# enum의 0은 "값이 채워지지 않음"으로 남겨 두고 쓰지 않는다.

uint8 STATE_QUEUED = 1           # 등록됨, 아직 팀이 맡지 않음
uint8 STATE_ASSIGNED = 2         # 팀과 목적지 자리가 정해짐(자리 예약됨)
uint8 STATE_RUNNING = 3          # 물리 동작이 시작됨
uint8 STATE_COMPLETED = 4        # 목적지 자리에 놓인 것이 확인됨
uint8 STATE_FAILED = 5
uint8 STATE_CANCELED = 6
uint8 STATE_RETRY_PENDING = 7    # 한 단계가 실패해 복구 절차(팔 접기 등)를 밟고 다시 시도하려는 중. message에 원인과 예산 사용량

string task_id
string receipt_event_id          # 이 작업을 만든 입고 사건
string object_id
string team_id                   # 배정된 팀(없으면 빈 문자열)
uint32 assignment_generation     # 배정 세대: 배정이 바뀔 때마다 1씩 는다(지금은 재배정이 없어 0 또는 1)
uint8 state
string step                      # 진행 중인 단계(LOAD, TRANSPORT, UNLOAD 등 사람이 읽는 이름)
string source_location_id        # 입고 지점
string destination_location_id   # 목적지 자리(예: rack_A-03/L2/0). 정해지기 전에는 빈 문자열
string message                   # 실패 사유 등
# 배정 때 확인한 등록 지점·지도의 revision(설계 7.12절). 목적지를 옮기면 그때 값으로 고친다. 0은 아직 정하지 않음
uint32 source_location_revision
uint32 destination_location_revision
uint32 map_revision
