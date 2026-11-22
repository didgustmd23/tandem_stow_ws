# 목적지 자리 하나의 상태. 예: rack_A-03/L2/0
uint8 STATE_FREE = 1
uint8 STATE_RESERVED = 2        # 작업이 예약함(아직 놓이지 않음)
uint8 STATE_OCCUPIED = 3        # 물품이 놓임
string location_id
string team_id                  # 이 자리를 쓸 수 있는 팀
uint8 state
string object_id                # 놓인 물품(OCCUPIED일 때)
string task_id                  # 예약한 작업(RESERVED일 때)
