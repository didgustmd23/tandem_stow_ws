# FleetSnapshot에 넣는 로봇 한 대의 요약. 모르는 값은 정상으로 채우지 않고 UNKNOWN·음수로 둔다.
string robot_id
string team_id
string role                     # MANIPULATOR 또는 TRANSPORTER
string availability             # AVAILABLE, BUSY, FAULT 중 하나. 빈 문자열은 가용으로 보지 않는다
string fault_reason             # FAULT일 때의 사유
bool pose_known                 # 위치 추정을 받았는지
float32 battery_percent         # 잔량(%). 모르면 -1
bool battery_low                # 저전력 여부(모르면 false이고 battery_percent가 -1)
uint32 assignment_generation     # 이 로봇이 지금 앉은 팀 자리의 배정 세대(예비 재배정마다 오른다). 0이면 앉은 적 없음
