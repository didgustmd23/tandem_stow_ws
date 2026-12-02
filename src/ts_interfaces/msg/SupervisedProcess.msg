# 감독 대상 프로세스 하나의 상태(설계 9.8절). 발행: 공용 감독기(SupervisorStatus 안).
uint8 STATE_WAITING_D = 1      # 작업 관리가 없어 띄우지 않는다
uint8 STATE_STARTING = 2       # 띄웠고 준비를 기다린다
uint8 STATE_READY = 3          # 준비됨(노드·토픽·Action이 보임)
uint8 STATE_DOWN = 4           # 죽었거나 멈췄다. 작업 관리의 허가를 기다린다
uint8 STATE_BLOCKED = 5        # 예산 소진·거절로 다시 띄우지 않는다(사후 조치 필요)
uint8 STATE_STOPPED = 6        # 감독기가 끝나며 내렸다

string name
string team_id
string robot_id                # 로봇에 딸린 노드면 그 로봇(영향 팀은 작업 관리가 지금 그 로봇의 팀으로 정한다)
uint8 state
int32 pid                      # 0이면 없음
uint32 restarts                # 이 감독 원장에서 쓴 재시작 수(창 안)
uint32 restart_limit
float32 window_s
string detail
