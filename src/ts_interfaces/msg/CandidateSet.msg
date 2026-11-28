# 조작 쪽(C) → 작업 관리(D). 인식한 물체 하나의 집기 후보 묶음(설계 7.13절). 읽기 전용 게시이며 집기 실행이 아니다.
# 토픽: 로봇 namespace 아래 perception/grasp_candidates. 발행: ts_grasp_ml/grasp_candidates.
builtin_interfaces/Time stamp   # 이 묶음을 만든 관측의 시각
string robot_id                 # 후보를 계산한 로봇
string object_id                # 대상 물체 ID. 인식만으로는 모르므로 발행 쪽은 비워 둔다. 작업 관리(Agent 창구)가 로봇별
                                # snapshot에 넣을 때 그 로봇이 집는 중인 작업 등으로 정해 채운다(모르면 빈 글)
string candidate_set_id         # 후보 묶음 ID. 장면이 바뀌면 새로 발급한다
uint64 scene_revision           # 장면 revision. 인식된 물체의 자리·모양이 달라질 때마다 1 는다
bool valid                      # 유효한 관측으로 만든 묶음인가. false면 후보를 쓰면 안 된다
string[] default_ranking        # candidate_id의 기본 순위(의견이 없을 때 조작 쪽이 쓰는 순서)
GraspCandidate[] candidates
