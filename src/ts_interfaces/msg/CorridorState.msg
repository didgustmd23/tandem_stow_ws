# 통로 하나의 점유 상태. 소유: 작업 관리(ts_operations). 설계 7.3·9.4절.
# 불변조건: 통로마다 유효한 허가는 하나 이하. OCCUPIED·BLOCKED_UNKNOWN에서는 새 허가를 내지 않는다.
# enum의 0은 "값이 채워지지 않음"으로 남겨 두고 쓰지 않는다(설계 문서의 번호보다 1씩 크다).

uint8 STATE_FREE = 1
uint8 STATE_RESERVED = 2         # 허가를 받은 로봇이 아직 들어가지 않음
uint8 STATE_OCCUPIED = 3         # 허가를 받은 로봇이 안에 있음
uint8 STATE_BLOCKED_UNKNOWN = 4  # 막혔거나 점유 여부를 알 수 없음. 저절로 FREE가 되지 않는다

string corridor_id
uint8 state
string owner_robot_id            # 허가를 가진 로봇(없으면 빈 문자열)
string active_grant_id           # 유효한 허가의 ID(없으면 빈 문자열)
uint32 corridor_revision         # 상태가 바뀔 때마다 1씩 는다
float32 weight                   # 운영자가 정한 가중치 0~100(SetCorridorWeight). 높을수록 덜 쓴다
bool closed                      # 가중치가 100이면 폐쇄: 새 허가를 내지 않는다(state와 별개)
