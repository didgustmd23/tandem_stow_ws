# 공용 감독기의 상태(1초마다). 토픽 /fleet/supervisor/status. 관제 화면이 보인다.
builtin_interfaces/Time stamp
string supervisor_id           # "gen-N/pid-P"
bool d_available               # 작업 관리의 재시작 서비스가 응답하는가
SupervisedProcess[] processes
