# TandemStow

두 대의 로봇이 한 팀으로 창고 입고 작업을 처리하는 ROS 2 시뮬레이션 프로젝트입니다.
조작 로봇이 입고 도크의 상자를 집어 운송 로봇의 적재함에 싣고, 두 로봇이 통로를 건너 목적지 선반에 상자를 넣은 뒤 대기 위치로 돌아옵니다.

| 로봇 | 역할 | 구성 |
|---|---|---|
| `robot_1` | 조작 | Clearpath Husky A200 + UR5e 팔 + Robotiq 2F-140 집게 + 손목 깊이 카메라 |
| `robot_2` | 운송 | Clearpath Husky A200 + 적재함(3칸) |

## 환경

- Ubuntu 24.04 (WSL2에서 개발), ROS 2 **Jazzy**, Gazebo Harmonic
- Clearpath Simulator (`clearpath_simulator`, `clearpath_gz`, `clearpath_manipulators` 등)
- Nav2, slam_toolbox, MoveIt 2
- Python: `numpy`, `opencv`, `yaml`

WSL2는 기본 렌더링이 CPU(llvmpipe)라 매우 느립니다. `scripts/env.sh`가 Mesa D3D12 드라이버로 NVIDIA GPU를 쓰도록 설정합니다.

## 빌드

```bash
cd ~/tandem_stow_ws
source /opt/ros/jazzy/setup.bash
colcon build
```

모든 스크립트는 `scripts/env.sh`를 불러 ROS 환경, 빌드 결과(`install/`), 전용 도메인(`ROS_DOMAIN_ID=77`), Gazebo 파티션(`tandem_stow`)을 설정합니다. 그래서 다른 ROS 실행과 섞이지 않습니다.

## 실행

전체 흐름을 보려면 작업 관리 시연을 실행합니다.

```bash
scripts/demo_ops.sh [--headless] [상자 수=2]
```

브라우저에서 http://localhost:8765/ 를 열면 관제 화면이 나옵니다. 작업 기록은 `log/ops_ledger.jsonl`에 쌓입니다.
시연이 끝나도 시뮬레이션은 계속 떠 있으니 `Ctrl-C`로 끄고, 남은 프로세스는 `scripts/sim_stop.sh`로 정리합니다.

### 시연 스크립트

| 스크립트 | 내용 |
|---|---|
| `demo_ops.sh` | 입고 → 적재 → 통로 통과 → 선반 → 복귀 전체 흐름(작업 관리가 자동 지휘) |
| `demo_dock.sh` | Nav2 주행 후 정밀 정차. `--pick`, `--deliver`, `--unload`로 이어서 실행 |
| `demo_pick.sh` | 작업대의 상자를 카메라로 찾아 집어 적재함에 싣기 |
| `demo_unload.sh` | 적재함의 상자를 집어 선반 2단에 놓기 |
| `demo_reroute.sh` | 가운데 통로가 막혔을 때 다른 통로로 우회 |
| `demo_recovery.sh <retry\|exhaust\|load-lost>` | 고장을 주입하고 복구 또는 실패 처리 확인 |
| `demo_executor.sh` | 구동 게이트와 로컬 작업 실행기의 잠금·확인·중단 동작 9가지 확인 |

대부분 `--headless` 옵션으로 Gazebo 창 없이 실행할 수 있습니다.

### 기본 도구

| 스크립트 | 내용 |
|---|---|
| `sim_fleet.sh` | 창고 월드에 로봇 여러 대 생성 (기본: `robot_1 robot_2`) |
| `sim_single.sh` | 로봇 한 대만 생성 |
| `nav.sh <robot_id>` | 위치 추정(지도 서버 + AMCL)과 Nav2 실행 |
| `slam.sh`, `make_map.sh` | SLAM으로 지도를 새로 작성 |
| `sim_stop.sh` | 이 프로젝트의 시뮬레이션 프로세스 전부 종료 |
| `check_*.py` | 각 기능의 점검 스크립트 (시연 스크립트가 호출) |

## 구조

```
src/
  ts_interfaces     공용 메시지·서비스·액션 정의
  ts_executor       (A) 로봇별 실행 계층: 최종 구동 게이트, 로컬 작업 실행기 (C++)
  ts_docking        정밀 정차 액션 서버: 라이다로 작업대 앞면을 보고 목표 자세에 정차 (C++)
  ts_manipulation   (C) 조작 액션 서버: MoveIt으로 UR5e·집게 제어 (C++)
  ts_perception     깊이 영상에서 상자·적재함 위치 찾기, 집게 상태 감시 (Python)
  ts_operations     (D) 작업 관리: 작업 등록, 팀 배정, 단계 지휘, 통로 허가, 재고 기록, 관제 화면 중계 (Python)
robots/             로봇별 Clearpath 구성(robot.yaml)과 URDF/SRDF
config/             Nav2 설정 (nav2_a200.yaml)
maps/               점유 지도 (pgm/yaml)
worlds/             창고 월드(SDF)와 배치 정보(layout.yaml) — scripts/make_world.py로 생성
dashboard/          관제 화면 (index.html)
scripts/            실행·시연·점검 스크립트
```

### 제어 흐름

```
작업 관리 (ts_operations/task_manager)
   ├─ Nav2 ──────────────┐
   ├─ DockAtPose ────────┤ cmd_vel_request
   │   (ts_docking)      ▼
   │                 최종 구동 게이트 (ts_executor/drive_gate) ──cmd_vel──▶ 차체
   │                     ▲ SetDriveLock
   └─ ExecuteLocalTask ──┘
       (ts_executor/task_executor) ──ManipulateObject──▶ 조작 서버 (ts_manipulation)
```

- 차체로 나가는 주행 명령은 모두 최종 구동 게이트를 거칩니다. 게이트는 잠금, 실제 정지 확인, 명령 끊김 감시, 속도 상한을 처리합니다.
- 조작은 두 로봇이 모두 잠겨 있고 실제로 멈춘 것이 확인됐을 때만 실행되며, 실행 중에도 같은 조건을 계속 감시합니다.
- 통로(`C-01`~`C-03`)에는 한 번에 한 대만 들어갈 수 있습니다. 통로에서 주행이 실패하면 그 통로를 `BLOCKED_UNKNOWN`으로 표시하고 다른 통로를 배정합니다.
- 실패하면 원인별로 정해진 횟수 안에서 재관측, 재집기, 재정차 등을 시도합니다. 횟수를 다 쓰면 그 작업만 `FAILED`로 처리합니다.

## 알려진 한계

- 보류된 입고 지점과 `BLOCKED_UNKNOWN` 통로는 자동으로 풀리지 않습니다(사람이 확인하고 해제하는 절차가 아직 없음).
- 작업 기록 파일은 쓰기만 하며, 재시작하면 이전 상태를 이어받지 않습니다.
- 목적지 선택은 규칙 기반입니다(선반 순서, 자리 번호 순서).
- 시뮬레이션 전용입니다. `robot.yaml`의 hosts·IP는 실물 연결용 자리값입니다.
