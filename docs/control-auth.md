# 발신자 인증 2단계: 제어 평면 보호 (설계 9.4절, [auth-design.md](auth-design.md))

1단계([agent-auth.md](agent-auth.md))는 Agent 평면만 SROS2로 보호했다. 2단계는 로봇을 움직이는 경로(구동, 구동 잠금, 실행·조작·정차·주행·충전 Action, 팔·집게 제어기, 작업 관리가 믿고 움직이는 입력, 운영자 요청)를 보호 이름에 넣고, 그 경로를 쓰는 프로세스마다 enclave를 준다. 보안을 켜지 않은 프로세스와 권한이 없는 enclave는 보호 이름의 상대와 연결되지 않는다.

거버넌스는 여전히 혼합 구성이다(인증되지 않은 참여자 허용). 센서, `tf`, `/clock`, 지도, MoveIt 내부 토픽, 상태 보고(`/fleet/tasks` 등)는 보호하지 않는다(6절).

## 1. 보호 이름

`config/security/governance.xml`. 규칙은 위에서부터 처음 맞는 것을 쓴다. 물음표는 한 글자와 맞아 `r?`가 토픽 `rt`에도 맞으므로, 서비스는 요청 `rq`와 응답 `rr`을 따로 적는다(처음에 `r?/*controller_manager/*`로 적었다가 제어기 관리자의 `activity` 토픽까지 보호되어 Gazebo가 죽었다). 실행기 이름공간만 lease 회수 토픽까지 일부러 `r?`로 묶는다.

| 묶음 | DDS 이름 | 무엇 |
|---|---|---|
| Agent 평면(1단계) | `rt/fleet/agent/*`, `rt/*/agent/snapshot` | 계획·제안·추론 상태, snapshot |
| 구동 | `rt/*cmd_vel*` | Nav2 내부 사슬(`cmd_vel_nav`, `cmd_vel_smoothed`), `cmd_vel_request`(게이트 입력), `cmd_vel`(게이트 출력), `platform/cmd_vel`, 원격 조종 입력 |
| 상태·입력 | `rt/*/actuation_state`, `rt/*/load_state`, `rt/inbound/*`, `rt/*/amcl_pose`, `rt/*/initialpose`, `rt/*/battery_state`, `rt/*/battery_low`, `rt/fleet/time_validity`, `rt/*_controller/joint_trajectory` | 구동 상태(정지 확인), 적재 판정, 입고, 위치 추정과 초기 위치, 잔량, 시간 유효성, 궤적 제어기의 직접 입력 |
| Action 전부 | `*/_action/*` | 실행(`execute_local_task`), 조작(`manipulate_object`), 정차(`dock_at_pose`), 충전, Nav2 전체, MoveIt(`move_action`, `execute_trajectory`), 팔·집게 제어기 |
| 서비스 | `rq`·`rr` 각각: `*/set_drive_lock*`, `fleet/assignment_check*`, `*/controller_manager/*`(MoveIt의 `moveit_simple_controller_manager` 매개변수 서비스와 겹치지 않게 빗금을 넣는다), `*/battery/reset*`, 운영자 요청 6개, `fleet/supervisor/restart*`. 그리고 `r?/*/executor/*`, `r?/*/_container/*` | 구동 잠금, 실행 조회·lease(와 lease 회수 토픽), 배정 확인, 제어기 관리자(켜기·끄기·바꾸기), 잔량 초기화, 전체 정지·보류·재검토·작업 취소·통로 가중치·사후 조치, 재시작 허가, 노드 컨테이너의 적재(`load_node` 등. 막지 않으면 아무 프로세스나 Nav2·위치 추정 컨테이너에 노드를 넣어 그 enclave의 구동 권한을 얻는다. Nav2 enclave만 쓴다) |

## 2. enclave

`config/security/permissions.yaml`. 이름에 `@R@`이 있으면 `robots`의 로봇마다 하나씩 만든다(4대 × 8종 + 공용 13개 = 45개). 서비스·Action은 이름만 적으면 생성기(`scripts/security_render.py`)가 요청·응답·피드백·상태의 DDS 이름으로 펼친다.

| enclave | 프로세스(기동 지점) | 쓰는 보호 이름 |
|---|---|---|
| `gate_<로봇>` | 구동 게이트(`sim_fleet.sh`) | `cmd_vel_request` → `cmd_vel`, `actuation_state`, 구동 잠금 서비스 |
| `platform_<로봇>` | Clearpath 차체 launch(`sim_fleet.sh`): 명령 다중화, Gazebo 중계, 원격 조종, 제어기 spawner | 그 로봇의 `*cmd_vel*`, 제어기 관리자 |
| `executor_<로봇>` | 실행기(`pick_setup.sh`) | 적재 판정, lease, 구동 잠금(제 로봇만), 실행 조회, 배정 확인, 실행·조작 Action |
| `manip_<로봇>` | 조작 서버(`pick_setup.sh`, 감독기) | lease, 조작 Action, MoveIt Action, 집게 Action |
| `moveit_<로봇>` | MoveIt `move_group`(`pick_setup.sh`) | MoveIt Action, 팔·집게 제어기 Action |
| `dock_<로봇>` | 정밀 정차 서버(`pick_setup.sh`) | 그 로봇의 `cmd_vel_request`, 정차 Action |
| `power_<로봇>` | 전원 모의·저전력 감시(`pick_setup.sh`) | 잔량, 저전력, 충전 Action |
| `nav_<로봇>` | 위치 추정·Nav2(`nav.sh`, `nav_ensure.sh`, `slam.sh`) | 그 로봇의 `*cmd_vel*`, `amcl_pose`, `initialpose`, Nav2 Action |
| `sim_plant` | Gazebo 프로세스(`sim_fleet.sh`) 안의 ros2_control | 모든 로봇의 제어기(시뮬레이션 전용. 실로봇에서는 로봇마다 차체 enclave) |
| `time_monitor` | 시계 감시 | 시간 유효성 |
| `inbound` | 입고 장치(`inbound_feeder.py`) | 입고 |
| `task_manager` | 작업 관리 | Agent 창구 + 입력 구독, 구동 잠금, 실행 조회, 운영자 서비스 제공, 주행·정차·실행·충전 Action |
| `supervisor` | 공용 감독기 | 재시작 허가, Agent 추론 상태 |
| `dashboard` | 관제 중계 | 읽기, 통로 가중치 요청 |
| `operator` | `scripts/op.sh`로 부르는 운영자 명령 | 운영자 서비스 6개 |
| `judge` | 판정·관찰 도구(`check_ops.py`, `inject_fault.py`, 이상 탐지 노드, 이 점검) | 읽기만 |
| `check_injector`, `control_injector` | 시험 도구 | 시험 전용. 실환경에 배포하지 않는다 |
| `agent_*` | Agent(1단계) | 제어 평면에는 권한이 없다 |

보안을 켜지 않는 것: 인식 노드, 센서 중계(라이다·카메라·집게 감지·적재 광선), `/clock` 중계와 줄이기, 집기 후보, 보유 감시, RViz.

`ROS_SECURITY_ENCLAVE_OVERRIDE`는 환경 변수라 자식 프로세스에 물려진다. 그래서 감독기·시험 하네스(`ts_supervisor`)는 자식을 띄울 때 자기 SROS2 변수를 지운다(`procs.child_env`). 보안이 필요한 자식은 `config/supervision.yaml`의 명령 앞 `${TS_SEC_ENV}`·`${TS_SEC_MANIP_<로봇>}`와 `--enclave`로 제 자격을 받는다. 처음에는 관제 중계가 감독기 자격으로 떠 Agent 수신 상태를 구독하지 못하고 죽었고, 인식 노드도 감독기 자격으로 돌았다.

## 3. 쓰는 법

```bash
bash scripts/security_setup.sh                        # 원본을 바꾸면 다시(새 enclave 생성, 거버넌스·권한 재서명)
bash scripts/demo_control_auth.sh --headless          # 제어 평면 점검(약 10분) → log/control_auth_check.json
source scripts/env.sh && python3 scripts/check_auth.py   # Agent 평면 점검(약 3분) → log/auth_check.json
TS_SECURITY=1 bash scripts/demo_ops.sh --headless 2   # 보안 운송 시연
bash scripts/op.sh ros2 service call /fleet/safe_stop/request ts_interfaces/srv/RequestSafeStop "{request_id: op-1, reason: 확인}"
```

- `TS_SECURITY=1`이면 1·2단계를 함께 켠다(한 거버넌스). 제어 평면을 쓰는 노드가 보안이 아니면 보호 이름에서 상대를 찾지 못하므로, 둘을 나눠 켤 수 없다.
- 운영자 요청(전체 정지, 보류, 재검토, 작업 취소, 통로 가중치, 사후 조치)은 `scripts/op.sh`로 보낸다. 그냥 `ros2 service call`은 닿지 않는다.
- 작업 관리의 `VERIFIED`(ASSISTED의 조건)에는 두 점검 기록이 모두 지금 거버넌스 지문으로 통과해야 한다(`control_auth_check_record`).

## 4. 점검

`scripts/demo_control_auth.sh --headless`(로봇 2대: 조작 robot_1, 운송 robot_2). 판정 도구는 `judge` enclave로 뜨고, 공격·대조 시도는 자격을 바꿔 따로 띄운다(`scripts/control_probe.py`, `ros2 service call`, `ros2 action send_goal`). 거짓 메시지에는 표시(`robot_id: spoof`, 값 77 등)를 붙여 판정 도구가 가려낸다.

| 사례 | 시도 | 결과(2026-12-02) |
|---|---|---|
| 준비 | 판정 도구가 정상 구동 상태·적재·시간 유효성·위치·잔량을 받는다 | 모두 받음 |
| A 구동 잠금 | 보안 밖 / Agent / robot_1 실행기 자격 → robot_2 잠금 풀기 | 셋 다 닿지 못함 |
| A 대조 | 시험 도구 자격 → 잠금·해제 | 게이트 잠금 주체에 보이고 풀림 |
| C 거짓 입고 | 보안 밖 → `/inbound/receipts` | 작업 관리 기록 0건 |
| D Action | 보안 밖 → 팔·집게 제어기, 조작, 실행, 정차, 주행, 충전 | 7개 모두 서버를 찾지 못함 |
| D 대조 | 시험 도구 자격 → 팔 접기 | SUCCEEDED |
| E 서비스 | 보안 밖 → 제어기 관리자, 실행 조회, 배정 확인, 전체 정지, 통로 가중치, 사후 조치, 재시작 허가, 잔량 초기화. Agent 자격 → 통로 가중치, 전체 정지 | 10개 모두 닿지 못함, 작업 관리 기록 0건 |
| E 대조 | 운영자 자격 → 통로 가중치 / 시험 도구 → 제어기 목록 | 받아들여짐 / 응답 |
| F 정상 경로 | 시험 도구 → `cmd_vel_request` → 게이트 → 차체 | 약 100도 돎 |
| F 자격 없는 구동 | Agent, robot_1 정밀 정차 자격 → robot_2 `cmd_vel_request` | 발행자 생성 거절, 0도 |
| B 거짓 상태 | 보안 밖 → 구동 상태·적재·시간 유효성·위치·잔량. Agent·robot_1 실행기 자격 → robot_2 구동 상태·적재 | 판정 도구가 받은 거짓 0건(남의 자격은 발행자 생성 거절) |
| G 게이트 우회 | 보안 밖 → `joy_teleop/cmd_vel`, `platform/cmd_vel`, `cmd_vel` | 0도. 게이트는 예상하지 않은 발행자를 보고 UNKNOWN으로 세움 |
| 권한 부족 | 이번 실행의 기록에서 `failed to create` | 없음 |

- B는 F 뒤에 한다. 보안 밖 발행자가 `actuation_state`에 생기면 게이트의 발행자 감시가 그 로봇을 다시 띄울 때까지 세우기 때문이다(6절의 서비스 거부).
- 권한 부족 검사는 사례가 건드리지 않는 노드를 위한 것이다. 처음 돌렸을 때 Nav2 `route_server`(`compute_route`), MoveIt Pilz(`sequence_move_group`)의 Action과 제어기 관리자의 `activity` 토픽이 빠져 그 노드가 죽었는데, 사례는 통과했다.
- 통과하면 `log/control_auth_check.json`에 지금 거버넌스 지문과 함께 남는다. 권한 부족이 있으면 기록도 실패로 고친다.

## 5. 회귀

2026-12-02, 로봇 2대. 거버넌스 지문 `b251953d61c7…`. 각 회차 뒤 그 회차의 기록에서 권한 부족(`failed to create`)을 찾았고 모두 0건이었다.

| 시험 | 결과 |
|---|---|
| Agent 평면 점검 `check_auth.py`(지문이 바뀌어 다시) | 11/11 통과 |
| 보안 운송 시연(`TS_SECURITY=1 demo_ops.sh --headless 2`) | 통과, 389초. 관제 중계는 `dashboard` 자격, 인식 노드는 보안 없음 |
| 보안 ASSISTED 운송 시연(`TS_AGENT_MODE=ASSISTED`) | 통과, 421초. 작업 관리 `VERIFIED`(두 점검 기록), 모드 ASSISTED, 후보 선호 제안 2건 반영(`applied: true`) |
| 보안 실행기 시연(`demo_executor.sh`) | 9/9 통과 |
| 보안 복구 시연(`demo_recovery.sh retry`: 헛집기, 통로 막힘) | 통과 |
| Agent 통합 점검 21가지, 보안 켬·끔 | 21/21, 21/21 통과 |
| 보안 끈 운송 시연 | 통과, 356초. 모든 노드 보안 없음(예전과 같다) |
| 단위 시험(`ts_operations` 인증 상태 7, `ts_supervisor` 24) | 통과 |

- 운송 시간은 보안 켬 389초, 끔 356초(한 번씩이라 차이의 대부분은 회차 편차로 본다. 게이트 지연을 따로 재지는 않았다).
- 시뮬레이션 중 WSL 사용 메모리는 5.8~6.8 GB로 보안을 끈 때와 비슷했다.
- 시도하지 않은 것: `demo_recovery.sh`의 다른 시나리오(exhaust 등), 시간 유효성·재관측 시험, 로봇 4대·두 팀 운영을 보안 켜고 돌리기.

## 6. 남는 것

- **센서·`tf`·`/clock`은 보호하지 않는다.** 라이다·카메라·관절 상태를 속이면 위치 추정·인식·조작이 틀어질 수 있다. 가짜 `/clock`은 시간 유효성을 무효로 만들어 세울 수 있다(서비스 거부). 입력 상식 검사(설계 9.6절)와 발행자 감시가 일부만 잡는다.
- **MoveIt 내부 토픽(`planning_scene`, `trajectory_execution_event` 등)은 보호하지 않는다.** 팔을 직접 움직이는 Action은 보호하지만 계획 장면을 흐리거나 실행을 멈추게 할 수는 있다.
- **Gazebo 안에서는 Gazebo transport가 따로 있다.** 같은 `GZ_PARTITION`의 프로세스는 ROS를 거치지 않고 모델을 움직일 수 있다. 시뮬레이션의 한계이고 실로봇에는 없다.
- **보안 밖 발행자는 막히지만 게이트의 발행자 감시는 여전히 본다.** 보호 토픽에 보안 밖 발행자가 생기면 게이트가 차체를 세운다(겹 방어). 거꾸로 말하면 같은 도메인의 아무 프로세스가 로봇을 세울 수 있다(서비스 거부).
- **서비스·Action은 그 이름을 쓰는 enclave끼리 서로 사칭할 수 있다.** 부르는 쪽과 받는 쪽 모두에 요청·응답 양방향을 허용하기 때문이다. 그 밖의 프로세스는 닿지 못한다.
- 매개변수 서비스는 보호하지 않는다(안전 노드는 실행 중 변경을 거절한다, 설계 9.5절).
- 시뮬레이션에서는 ros2_control이 Gazebo 프로세스 하나에 있어 `sim_plant`에 모든 로봇의 제어기 권한을 준다.
- 키를 훔친 프로세스는 그 노드로 보인다. CA 비밀 키의 분리 보관, 기계별 배포, 시계 동기는 실로봇의 일이다.
