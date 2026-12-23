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
# 아래 둘은 로봇별 snapshot(로봇 namespace 아래 agent/snapshot)에만 채운다. 전체 snapshot에서는 비어 있다
CandidateSet[] candidate_sets   # 그 로봇이 게시 중인 집기 후보 묶음(유효하고 낡지 않은 것만)
LoadState[] loads               # 그 로봇의 적재 판정(운송 로봇)
HoldStatus[] holds              # 그 로봇의 자리가 걸어 아직 진행 중인 Agent 보류(ASSISTED, 설계 E-24-A). 재검토 요청의 근거
# 등록 지점과 지도 버전(설계 7.12절, E-32). 계획·제안은 지점 ID와 이 revision만 쓴다(좌표 없음)
uint32 map_revision            # 지금 지도 revision(지도를 지정하지 않은 실행은 0)
bool map_ok                    # 배치 좌표가 지금 지도에서 확인된 것인가(아니면 새 작업을 시작하지 않는다)
LocationState[] locations      # 팀의 등록 지점(입고 지점·선반·자리)
