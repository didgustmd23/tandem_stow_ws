# 팀 하나의 구성. 중앙 계획이 참조할 수 있는 ID의 범위를 정한다.
string team_id
string manipulator_id
string transport_id
string station_id               # 이 팀이 맡는 입고 지점
uint32 tray_capacity            # 적재함에 한 번에 실을 수 있는 물품 수
string[] rack_ids               # 이 팀이 쓰는 선반(규칙 계획의 채우는 순서)
bool stopped                    # 팀이 멈췄다(사람이 확인해야 한다)
bool handover_locked            # 인계 잠금 중이다(싣거나 내리는 중). 이때의 적재 판정은 확정 전이다: 확인 절차가 끝나야 믿을 수 있다
