# Agent → 작업 관리. 제안 1건(설계 5.2·7.6절, 계약 4.4절). 토픽 /fleet/agent/<sender_agent_id>/proposal.
# 계약의 AgentProposal에서 지금 구현된 영역의 필드만 담았다(배정 세대, 통로, 인계는 아직 없다. 등록 지점 이동·대기는 검증해 기록만 한다).
# 숫자는 계약의 enum과 같다. 전체 계획은 제안이 아니라 AgentPlan으로 낸다.
uint8 UNSPECIFIED = 0             # 채우지 않은 제안은 형식 오류다
uint8 NO_ACTION = 1               # 근거 있는 무조치 의견
uint8 ASSIGN_TASK = 2             # (받지 않는다)
uint8 DEFER_TASK = 3              # (받지 않는다)
uint8 RECOMMEND_RETRY = 4         # (받지 않는다)
uint8 RECOMMEND_REASSIGN = 5      # (받지 않는다)
uint8 RECOMMEND_PRIORITY_CHANGE = 6   # (받지 않는다)
uint8 REQUEST_HOLD = 7            # 다음 단계 시작을 막아 달라는 요청(진행 중인 동작의 취소가 아니다)
uint8 REQUEST_RESUME_REVIEW = 8   # 자기 자리가 건 Agent 보류의 재검토 요청(ASSISTED). 근거는 hold:<hold_id> 하나
uint8 PREFER_CANDIDATE = 9        # 집기 후보 선호 의견(조작 로봇 Agent)
uint8 MOVE_TO_LOCATION = 10       # 등록 지점으로 옮기자는 의견. 검증해 기록만 한다(실행하지 않는다)
uint8 WAIT_AT_LOCATION = 11       # 등록 지점에서 기다리자는 의견. 검증해 기록만 한다(실행하지 않는다)
# 발신 필드는 Agent 어댑터가 채운다. LLM이 만들지 않는다.
string sender_agent_id          # 발신 Agent ID(예: agent_robot_1)
string agent_session_id         # Agent 프로세스의 세션 ID. 재시작마다 새로 발급
uint64 agent_receive_generation # 어댑터가 알고 있는 수신 세대. 작업 관리가 현재 세대와 대조한다
string proposal_id              # 제안 ID. 같은 제안의 재전송은 같은 ID
uint32 schema_version
uint8 action                    # 위 상수 중 제안 종류
string team_id                  # 대상 팀
string target_robot_id          # 제안 대상 로봇. 로봇별 Agent는 자기 로봇만 대상으로 할 수 있다
string task_id                  # 대상 그룹 작업(없으면 빈 문자열)
uint64 snapshot_id              # 판단 근거로 쓴 snapshot ID
string reason_code              # 제안 사유 코드(예: BEST_PROBABILITY, GRASP_UNLIKELY, BATTERY_LOW, LOAD_UNCONFIRMED, NOTHING_TO_DO)
string[] evidence_state_ids     # 근거 상태 ID. 형식은 "candidate_set:<묶음 ID>:<장면 revision>", "battery:<로봇>", "load:<로봇>"
CandidatePreference candidate   # 후보 선호 내용(PREFER_CANDIDATE일 때)
# 등록 지점(MOVE_TO_LOCATION·WAIT_AT_LOCATION일 때). 지점 ID만 고른다: 좌표는 받지 않는다(설계 7.12절)
string location_id
uint32 location_revision        # 그 지점의 revision. 어댑터가 snapshot에서 채운다
uint32 map_revision             # 지도 revision. 어댑터가 snapshot에서 채운다
string explanation              # 기록용. 검증 근거로 쓰지 않는다
