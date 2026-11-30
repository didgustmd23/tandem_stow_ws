# lease 철회. 발행: 로봇의 실행기(A), /<robot>/executor/lease/revoke. 구독: 조작 서버(C).
# 실행기는 철회와 ManipulateObject 취소를 함께 보낸다. 조작 서버는 세 값이 모두 지금 것과 같을 때만 처리한다.
# 둘 다 오지 않아도 lease가 만료되면 같은 차단을 한다.
string execution_id
string goal_id
uint32 lease_generation
string reason
