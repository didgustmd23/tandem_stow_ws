# 작업 관리 → Agent. 계획의 근거가 되는 현재 상태 묶음(설계 5.2절, 계약 4.4절). 토픽 /fleet/agent/snapshot.
# 계약의 FleetSnapshot에서 지금 구현된 영역만 담았다(안전·구동·위치 건전성·조작 후보·보류 목록은 아직 없다).
uint8 MODE_OFF = 0
uint8 MODE_ADVISORY = 1
uint8 MODE_ASSISTED = 2
builtin_interfaces/Time stamp
uint64 snapshot_id              # 계획에 영향을 주는 내용이 바뀔 때마다 1 는다. 내용이 같은 재발행은 같은 ID
uint32 schema_version
uint8 mode
TeamSummary[] teams
RobotSummary[] robots
GroupTask[] tasks
CorridorState[] corridors
SlotState[] slots
string[] missing_sources        # 받지 못한 관측의 출처(예: robot_1/amcl_pose, robot_2/battery_state)
