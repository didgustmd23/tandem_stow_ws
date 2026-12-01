# Fleet의 로봇 목록(설계 9.10절). 발행: 작업 관리, 토픽 /fleet/robots(1초마다, 마지막 값 유지).
# 로봇마다 역할·가용(AVAILABLE 예비, BUSY 팀 자리에 앉음, FAULT 고장으로 내림)·고장 사유·배정 세대.
builtin_interfaces/Time stamp
RobotSummary[] robots
