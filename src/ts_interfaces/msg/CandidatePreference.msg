# 집기 후보 선호(설계 7.13절). 후보 묶음 안의 ID만 가리킨다. 좌표나 새 후보를 담지 않는다.
string candidate_set_id         # 근거로 쓴 후보 묶음
string candidate_id             # 선호하는 후보
uint64 scene_revision           # 근거로 쓴 장면 revision. 지금 것과 다르면 거절된다
