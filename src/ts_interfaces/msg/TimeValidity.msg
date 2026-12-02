# 시간 유효성(설계 6·7.6절, 계약 D-05·D-09·D-16). 발행: A 공용 감독기의 시계 감시(ts_supervisor/time_monitor),
# 토픽 /fleet/time_validity, 1 Hz. 받는 쪽은 자기 단조 시계(CLOCK_BOOTTIME)로 3.0초 넘게 받지 못하면 무효로 본다
# (감독기가 없어도 정상으로 추정하지 않는다).
# 판정: /clock(sim time)의 진행량을 감시 쪽 CLOCK_BOOTTIME 관측 구간과 견준다.
uint8 STATE_UNKNOWN = 0            # 판정할 표본이 아직 모자란다(시작 직후, 이상 뒤 다시 모으는 중)
uint8 STATE_VALID = 1              # 측정 창 동안 RTF가 허용 범위 안
uint8 STATE_PAUSED = 2             # /clock이 정해 둔 시간 넘게 진행하지 않았다(받지 못함 포함)
uint8 STATE_REVERSED = 3           # sim time이 역행했다(월드 재시작 등)
uint8 STATE_RTF_OUT_OF_RANGE = 4   # 측정 창의 RTF가 허용 범위 밖

builtin_interfaces/Time stamp      # 마지막으로 받은 sim time(받은 적이 없으면 0)
uint8 state
float32 rtf                        # 측정 창의 RTF(sim 진행 / BOOTTIME 진행). 잴 수 없으면 -1
float32 window_s                   # 측정 창(초)
float32 rtf_min
float32 rtf_max
float32 since_progress_s           # /clock이 마지막으로 진행한 뒤 지난 BOOTTIME 초
string source_session_id           # 감시 노드가 뜰 때마다 새로
uint64 revision                    # 발행마다 1씩
string detail                      # 사람이 읽는 설명
