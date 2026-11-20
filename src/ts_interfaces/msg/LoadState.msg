# 운송 로봇 적재함의 자리별 적재 판정. 발행: 그 로봇의 로컬 작업 실행기(ts_executor/task_executor), 로봇 namespace 아래 load_state.
# 설계 7.8절의 "robot_2 적재 판정 (A)". 자리마다 가로지르는 감지 광선의 거리로 판정한다.
# enum의 0은 "값이 채워지지 않음"으로 남겨 두고 쓰지 않는다.

uint8 SLOT_STOWED = 1        # 확인 절차(CONFIRM_LOAD)를 거친 물품이 허용 영역 안에 있다
uint8 SLOT_EMPTY = 2         # 유효한 관측으로 비어 있음이 확인됐다
uint8 SLOT_UNKNOWN = 3       # 센서 만료·관측 모순(확인하지 않은 물체, 영역을 벗어난 물체, 인계 중 변화). "비었다"로 해석하면 안 된다
uint8 SLOT_LOST = 4          # 싣고 이동하던 중 물품이 자리에서 사라진 것이 일정 시간 유지됐다. 다시 확인하기 전에는 풀리지 않는다

builtin_interfaces/Time stamp
string robot_id
uint8[] slot_states
string[] slot_object_ids         # 확인 절차로 등록한 물품 ID. 없으면 빈 문자열
float32[] slot_range_m           # 자리별 감지 광선의 최근 거리(m). 받지 못했으면 NaN
