# 중앙 계획의 단계 하나(설계 5.2절). 등록 지점·물품·역할의 ID만 참조하고 좌표를 넣지 않는다.
string task_id                  # 이 단계가 속한 작업(AgentPlan.task_ids 중 하나). 팀 전체의 단계(주행·인계 잠금)는 빈 문자열
string step_key                 # 단계 식별자. 계획 안에서 겹치지 않는다
string[] depends_on             # 먼저 끝나야 하는 step_key 목록
string operation                # 허용 operation 중 하나: NAVIGATE_TO, REQUEST_CORRIDOR, WAIT, LOCK_HANDOFF, UNLOCK_HANDOFF,
                                # PICK_AND_STOW, UNLOAD_AND_PLACE, CONFIRM_LOAD, RETRACT_ARM
string robot_role               # 수행 역할: MANIPULATOR 또는 TRANSPORTER
string robot_id                 # 비어 있으면 작업 관리가 배정한다
string object_id                # 대상 물품 ID(물품을 다루는 단계)
string location_id              # 대상 등록 지점 ID(입고 지점, 선반, 선반 자리)
uint32 location_revision        # 그 지점의 revision(snapshot의 locations). 어댑터가 채운다. 0은 지점 없음
PlanCondition[] preconditions   # 이 단계의 전제조건
string on_failure               # 실패하면 이동할 step_key, 또는 FAIL_TERMINATE(후속 분기 없음)
bool terminal                   # 계획의 마지막 단계인지
