# 계획 단계의 전제조건 하나. 판정 영역과 판정식 이름이 없는 조건은 작업 관리가 계획을 거절한다(설계 9.6절).
string precondition_id          # 조건 ID
string condition_owner          # 판정 영역: A, B, C, D 중 하나
string robot_id                 # A·B·C 조건의 대상 로봇. D 조건이면 빈 문자열
string predicate                # 작업 관리에 등록된 판정식 이름
