# 로봇 한 대의 실제 구동 상태. 발행: 그 로봇의 최종 구동 게이트(ts_executor/drive_gate), 로봇 namespace 아래 actuation_state.
# 설계 9.3절: "정지 요청"과 "실제 정지 확인"을 구분한다. motion은 바퀴 오도메트리로 확인한 사실이다.
# enum의 0은 "값이 채워지지 않음"으로 남겨 두고 쓰지 않는다.

uint8 MOTION_MOVING = 1      # 움직이고 있다
uint8 MOTION_STOPPING = 2    # 구동이 잠겼지만(정지 요청됨) 아직 실제 정지가 확인되지 않았다
uint8 MOTION_STOPPED = 3     # 속도가 정지 기준 아래로 일정 시간 유지됐다(실제 정지 확인)
uint8 MOTION_UNKNOWN = 4     # 오도메트리가 오래돼 알 수 없다. 받는 쪽은 "정지"로 해석하면 안 된다

builtin_interfaces/Time stamp
string robot_id
uint8 motion
bool drive_locked                # 잠금이 하나라도 걸려 있다(걸려 있는 동안 주행 명령은 0으로 바뀐다)
string[] lock_holders            # 잠금을 건 주체. 예: handover(인계 잠금), protection:load(적재 이상 보호 잠금)
float32 linear_speed_mps         # 오도메트리의 선속도 크기
float32 angular_speed_radps      # 오도메트리의 각속도 크기
uint32 blocked_command_count     # 잠금 중에 들어와 차단한 주행 명령(0이 아닌 것)의 누적 수
