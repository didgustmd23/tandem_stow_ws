# 등록 지점 하나의 상태(설계 7.12절, 시나리오 E-32). 소유: 작업 관리(ts_operations/locations.py).
# 지점 ID는 의미가 같으면 지도·배치가 바뀌어도 그대로다. 좌표가 바뀌거나 쓰지 않게 되면 revision이 오른다.
# 좌표는 담지 않는다: Agent는 지점 ID와 revision만 보고 고른다.
uint8 KIND_STATION = 1           # 입고 지점
uint8 KIND_RACK = 2              # 목적지 선반
uint8 KIND_SLOT = 3              # 선반 위 자리
string location_id
uint8 kind
string[] team_ids                # 이 지점을 쓰는 팀
uint32 revision                  # 1부터. 좌표·유효성이 바뀔 때마다 1 는다
bool active                      # 비활성 지점은 새 예약·주행 목표로 쓰지 않는다(지우지 않는다)
