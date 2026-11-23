# 집기 후보 1개(설계 7.13절). 좌표는 조작 쪽(C)이 실제 관측으로 계산한다. LLM이 만들지 않는다.
# 계약의 GraspCandidate에서 지금 구현된 것만 담았다(도달·충돌 검사 결과는 아직 없다).
string candidate_id             # 후보 ID(후보 묶음 안에서 유일)
geometry_msgs/PoseStamped tool_target   # 집게 끝이 도달할 목표 자세. 기준 프레임은 header.frame_id
float32 grasp_yaw_deg           # 집게를 기본 방향에서 돌린 각(도). 0이면 조작 서버의 지금 방식 그대로
float32 rule_score              # 규칙 점수(클수록 우선). 기본 순위는 이 값으로 정한다
float32 success_probability     # 성공 확률 0~1(ts_grasp_ml). 모델을 쓸 수 없으면 -1이고 rule_score로만 순위를 정한다
bool executable                 # 조작 서버가 지금 이 후보를 실행할 수 있는가. false면 의견으로만 쓰인다
