# TandemStow

> 조작 로봇과 운송 로봇이 한 팀이 되어 창고 입고(집기 → 싣기 → 통로 통과 → 선반 넣기)를 하는 ROS 2 Jazzy 다중 로봇 시스템입니다. Gazebo와 Isaac Sim에서 같은 노드로 돌립니다.

![TandemStow 입고 시연: 왼쪽은 Gazebo 시뮬레이션, 오른쪽은 관제 화면](docs/media/tandemstow_intro.gif)

*`scripts/demo_ops.sh 2`로 상자 2개를 입고하는 한 주기입니다(실제 약 5분을 6~14배속으로 줄였습니다).*

두 대의 로봇이 한 팀으로 창고 입고 작업을 처리하는 ROS 2 시뮬레이션 프로젝트입니다.
조작 로봇이 입고 도크의 상자를 집어 운송 로봇의 적재함에 싣고, 두 로봇이 통로를 건너 목적지 선반에 상자를 넣은 뒤 대기 위치로 돌아옵니다.

| 로봇 | 역할 | 구성 |
|---|---|---|
| `robot_1` | 조작 | Clearpath Husky A200 + UR5e 팔 + Robotiq 2F-140 집게 + 손목 깊이 카메라 |
| `robot_2` | 운송 | Clearpath Husky A200 + 적재함(3칸) |
| `robot_3` | 조작(예비) | `robot_1`과 같은 구성 |
| `robot_4` | 운송(예비) | `robot_2`와 같은 구성 |

시뮬레이터는 Gazebo Harmonic(기본, WSL)과 Windows의 Isaac Sim 6.1 두 가지입니다. Isaac에서도 2대·4대로 운송 시나리오 전체를 돌렸습니다([아래](#isaac-sim에서-실행)). 어느 쪽이든 그 위의 Nav2·MoveIt·작업 계층은 같은 노드와 설정을 씁니다. 시뮬레이션은 수단이고 실제 로봇으로 옮기는 것을 전제로 합니다.

`robot_3`·`robot_4`는 `TS_FLEET`로 함께 띄우면 예비로 대기하다가, 같은 역할의 로봇이 고장 나면 그 자리를 이어받습니다([docs/fleet.md](docs/fleet.md)). `TS_TEAMS="team_1 team_2"`로 두 팀을 함께 운영하면 robot_3·robot_4가 team_2로 일합니다(입고 도크 IB-02, 선반 rack_A-01·A-02). 기본은 team_1의 두 대만 띄웁니다.

## 아키텍처

```mermaid
flowchart TB
  OP["운영자<br/>ros2 service · post_action.py"]
  UI["관제 화면<br/>브라우저 · three.js"]
  subgraph E["Agent 계층 · ts_agent — 제안만 한다"]
    CA["중앙 Agent<br/>다음 회차 계획"]
    RA["로봇별 Agent<br/>집기 후보 선호 · 보류 요청 · 관측 영상"]
    LLM[("Ollama 로컬 LLM<br/>또는 모의 LLM")]
  end
  subgraph D["작업 관리 · ts_operations"]
    VAL["계획 · 제안 검증기"]
    TM["task_manager<br/>작업 등록 · 팀 배정 · 단계 지휘"]
    POL["통로 허가 · 보류 · 실패 사건 · Fleet 재배정"]
    LED[("실행 원장<br/>log/ops_ledger.jsonl")]
    BR["dashboard_bridge"]
  end
  subgraph A["로봇별 실행 계층 · ts_executor"]
    EX["task_executor<br/>실행 ID · 배정 확인 · lease"]
    GATE["drive_gate<br/>최종 구동 게이트"]
  end
  subgraph C["능력 계층"]
    NAV["Nav2 · AMCL"]
    DOCK["ts_docking<br/>정밀 정차"]
    MAN["ts_manipulation<br/>MoveIt 2 · UR5e · 2F-140"]
    PER["ts_perception<br/>상자 · 적재함 인식 · YOLO11n"]
    ML["ML 진단 · 참고값<br/>이상 탐지 · 이동시간 · 집기 확률"]
  end
  SIM["Gazebo Harmonic (WSL) · Isaac Sim 6.1 (Windows) · 실제 로봇"]

  CA --> LLM
  RA --> LLM
  CA -- 계획 --> VAL
  RA -- 제안 --> VAL
  VAL -- 통과한 것만 --> TM
  OP --> TM
  UI <--> BR
  BR <--> TM
  TM --> POL
  TM --> LED
  TM -- 주행 목표 --> NAV
  TM -- DockAtPose --> DOCK
  TM -- ExecuteLocalTask --> EX
  EX -- ManipulateObject --> MAN
  NAV -- cmd_vel_request --> GATE
  DOCK -- cmd_vel_request --> GATE
  EX -- SetDriveLock --> GATE
  GATE -- cmd_vel --> SIM
  MAN -- 팔 · 집게 --> SIM
  SIM -- 센서 · TF --> PER
  SIM -- 센서 · TF --> NAV
  SIM -- 센서 · TF --> ML
  PER --> MAN
```

- 계층 이름(A·C·D·E)은 설계 문서의 것입니다. Agent는 계획과 제안만 내고, 작업 관리가 검증한 것만 씁니다. Agent는 좌표나 관절 명령을 만들지 않습니다.
- 차체로 가는 주행 명령은 모두 최종 구동 게이트를 지납니다. 조작은 실행기의 lease가 살아 있을 때만 움직입니다.
- 시뮬레이터 위의 노드와 설정은 Gazebo·Isaac·실제 로봇이 같이 씁니다. 바뀌는 것은 차체·센서·관절을 맡는 맨 아래뿐입니다.
- 토픽·액션 이름까지 그린 제어 흐름은 [구조](#제어-흐름)에, 설계 시나리오별 흐름도는 [docs/scenarios/](docs/scenarios/README.md)에 있습니다.

## 실행 환경

개발과 시험에 쓴 환경입니다.

| 항목 | 내용 |
|---|---|
| OS | Windows 11 + WSL2 Ubuntu 24.04. ROS 2와 Gazebo는 WSL 안에서, Isaac Sim은 Windows에서 돕니다 |
| ROS | ROS 2 **Jazzy**(`ros-jazzy-desktop`), 통신 계층 Cyclone DDS(`rmw_cyclonedds_cpp`) |
| 시뮬레이터 | Gazebo Harmonic 8.15.0(기본), Isaac Sim 6.1(선택, `C:\isaacsim`) |
| GPU | NVIDIA GeForce RTX 5080(드라이버 621.01): Gazebo 렌더링, Isaac, 로컬 LLM. AMD 내장 GPU(선택). WSL에서는 Mesa 25.2.8 D3D12 드라이버로 그립니다 |
| CPU·메모리 | AMD Ryzen 7 9800X3D(8코어 16스레드). WSL 메모리 한도 약 16 GB. Isaac은 Windows에서 약 9 GB를 씁니다 |
| 로컬 LLM(선택) | Windows의 Ollama, `qwen3.5:9b`(Q4_K_M) |

시험한 패키지 판:

- Clearpath Simulator 2.9(`clearpath_simulator`, `clearpath_gz`, `clearpath_manipulators` 등)
- Nav2 1.3.14, slam_toolbox 2.8.5, MoveIt 2 2.12.4, ros_gz 1.0.25, SROS2 0.13.6, vision_msgs 4.1.1
- Python: 시스템의 `numpy`·`opencv`·`yaml`·`scikit-learn`, 가상환경(`scripts/setup_venv.sh`)의 `xgboost-cpu`·`onnxruntime`

WSL2는 기본 렌더링이 CPU(llvmpipe)라 매우 느립니다. `scripts/env.sh`가 Mesa D3D12 드라이버로 GPU를 쓰도록 설정합니다.

기본 어댑터는 NVIDIA입니다. AMD 내장 GPU로 돌리려면 명령 앞에 환경 변수를 줍니다.

```bash
MESA_D3D12_DEFAULT_ADAPTER_NAME=AMD scripts/demo_ops.sh --headless
```

Gazebo 서버의 메모리가 라이다를 그릴 때마다 새는 문제가 있었습니다(로봇 2대 기준 NVIDIA 분당 약 170 MB, AMD 25~40 MB). 원인은 Mesa D3D12 드라이버의 버그이고, `scripts/env.sh`가 내보내는 `MESA_EXTENSION_OVERRIDE` 설정으로 두 어댑터 모두 0이 됩니다. 이 설정을 끄면 다시 샙니다. 조사 내용은 [docs/nvidia-investigation.md](docs/nvidia-investigation.md)에 있습니다.

## 설치와 빌드

ROS 2 Jazzy와 Gazebo Harmonic을 설치한 Ubuntu 24.04(WSL2)에서 합니다. `apt` 설치에는 관리자 권한이 필요합니다.

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-clearpath-simulator ros-jazzy-clearpath-manipulators \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-moveit \
  ros-jazzy-ros-gz ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-sros2 ros-jazzy-vision-msgs \
  python3-sklearn python3-opencv python3-yaml
git clone https://github.com/didgustmd23/tandem_stow_ws.git ~/tandem_stow_ws
cd ~/tandem_stow_ws
scripts/setup_venv.sh            # ML 라이브러리(xgboost-cpu, onnxruntime)를 .venv에 넣습니다
source /opt/ros/jazzy/setup.bash
colcon build
```

학습한 모델(`models/`)은 저장소에 없습니다. 없으면 이동시간 예측·집기 확률 같은 참고값만 꺼지고 운송은 그대로 돕니다. 만드는 법은 [docs/ml.md](docs/ml.md)에 있습니다.

모든 스크립트는 `scripts/env.sh`를 불러 ROS 환경, 빌드 결과(`install/`), 전용 도메인(`ROS_DOMAIN_ID=77`), Gazebo 파티션(`tandem_stow`), 통신 계층(Cyclone DDS, `config/cyclonedds.xml`)을 설정합니다. 그래서 다른 ROS 실행과 섞이지 않습니다.

## 실행 절차 (처음부터 진행 현황 확인까지)

Windows의 PowerShell이나 터미널에서 WSL 안으로 들어가 실행합니다.

**1. WSL로 들어가 작업 폴더로 이동**

```powershell
wsl -d ubuntu-24.04
```

```bash
cd ~/tandem_stow_ws
```

**2. 빌드** (처음 한 번, 또는 소스를 바꾼 뒤)

```bash
source /opt/ros/jazzy/setup.bash
colcon build
```

**3. 운송 시연 실행** (상자 2개, 중앙 Agent와 로봇별 Agent 포함)

```bash
TS_AGENT_MODE=ADVISORY scripts/demo_ops.sh --headless 2
```

시뮬레이션이 뜨는 데 2~3분, 운송이 끝나기까지 약 10분 걸립니다. 진행 상황이 이 창에 한 줄씩 나오고, 끝나면 `종합: 통과` 또는 `종합: 실패`로 판정한 뒤 시뮬레이션을 스스로 끕니다.

**4. 관제 화면 보기**

시연이 도는 동안 Windows 브라우저에서 http://localhost:8765/ 를 엽니다. 창고 3D 화면과 작업 진행 단계, 통로 상태가 보이고, 오른쪽 아래 목록에 탭이 있습니다.

- 조작 로봇의 UR5e 팔과 Robotiq 2F-140 집게는 로봇의 TF(실제 관절 상태)대로 움직입니다. 열려 있던 집게가 상자를 사이에 두고 닫히면 그 상자를 손가락 사이에 붙여 그립니다(관절 자세로 추론, 가제보의 실제 상자 위치는 쓰지 않음).
- 주행 중인 로봇은 Nav2의 예정 경로가 바닥에 팀 색 띠로, 목적지가 고리로 보입니다. 지나온 부분은 잘라 냅니다.
- 왼쪽의 R1·R2를 누르면 그 로봇을 따라갑니다.
- **카메라:** 3D 장면의 로봇 이름표나 왼쪽의 R1·R2를 누르면 그 로봇의 카메라 창이 오른쪽에 열립니다(조작 로봇은 손목 카메라부터). 창 머리의 "+ 추가"로 다른 카메라(몸통 앞·팔·손목)를 더 열 수 있습니다.
  - 카드마다 컬러/깊이(가까울수록 따뜻한 색), 인식 상자(상자 인식 결과를 화면에 투영, 물체 인식이 떠 있으면 그 결과도), 크게, 닫기. 머리에 받는 주기와 지연을 보입니다.
  - 3D 장면에는 열린 카메라마다 같은 색의 시야 원뿔을 그립니다(카드에 마우스를 올리면 진해짐).
  - 창의 왼쪽 가장자리를 끌면 폭이, 아래 가장자리를 끌면 높이가, 왼쪽 아래 모서리를 끌면 둘 다 바뀝니다(브라우저에 기억, 두 번 누르면 기본 크기). 크게 본 카드가 있으면 창 폭이 두 배가 됩니다.
  - 카메라 위치: 몸통 앞(camera_0, D435), 팔(camera_1, 상완의 팔꿈치 쪽에 묻혀 집게와 그 아래 작업대를 봄, 화각 80°), 손목(camera_2, D435). 시뮬레이션 카메라의 형상·센서는 `robots/common/cameras.urdf.xacro`에서 만듭니다(가까운 클립 0.1 m, 팔 카메라는 몸체 없이 렌즈면만).
  - 영상은 중계 노드가 MJPEG로 흘려보냅니다. 보는 창이 있을 때만 구독하고, 닫으면 5초 뒤 구독을 끊습니다. 시뮬레이션 카메라는 WSL 부담 때문에 4 Hz로 낮춰 두었습니다.
- **왼쪽 도구 막대의 "모양"** 에서 테마와 스킨을 고릅니다. 고른 것은 브라우저에 기억하고, 주소에 `?theme=dark&skin=mesh`를 붙여 열 수도 있습니다.
  - 테마(`dashboard/themes/*.json`, 파일을 더하면 늘어남): 밝은(기본), 어두운 관제실, 데이터 관제(어두운 바탕에 반투명 설비와 윤곽선, 빛나는 경로·자취), 디지털 트윈(물리 기반 재질·환경광·톤 매핑, 가장 무거움), 도면(단색 면과 선, 가장 가벼움)
  - 겹쳐 보기(테마와 따로 켜고 끔): 자취(최근 2분, 오래될수록 흐리게), 라이다 점(앞·뒤 2D 라이다, 5 Hz. 기본은 꺼짐이고 위쪽 막대의 "라이다" 단추로 켬. 꺼져 있으면 중계 노드가 라이다를 구독하지 않고 보내지도 않음), 경보 표시(로봇 발밑 고리: 보류는 주황, 실패·격리·전체 정지는 빨강으로 깜빡임)
  - 스킨: 단순(가벼운 도형), 실제 메시(로봇의 `robot_description` 메시를 링크마다 TF 자세대로, 처음 한 번 약 17 MB), 엑스레이(반투명 메시와 링크 축). 메시는 중계 노드가 모델이 참조하는 패키지의 share 안에 있는 메시·이미지 파일만 내줍니다. RealSense D435 메시(15 MB)는 같은 크기의 상자로 대신합니다. 실로봇에도 TF와 `robot_description`이 있으므로 그대로 동작합니다.
- 로봇과 팔은 0.05초마다 받은 자세 사이를 보간해 0.15초 늦게 그립니다(끊김 없이 일정한 속도). 위치 추정 보정은 0.5초에 걸쳐 나눠 반영합니다.
- 통로에 가중치가 있으면 옅은 주황, 폐쇄면 회색으로 칠하고 이름표에 "가중치 N" 또는 "폐쇄"를 붙입니다.
- **오른쪽 위 통로 칩을 누르면 그 통로의 가중치를 바꾸거나 폐쇄·해제할 수 있습니다.** 사유를 적고 확인하면 작업 관리의 `/fleet/corridors/set_weight`로 보냅니다(기록 파일에 "관제 화면: 사유"로 남음). 관제 화면에서 바꿀 수 있는 것은 이것 하나입니다. 로그인은 없고, 중계 노드는 이 PC(localhost)에서 온 요청만 받습니다. 끄려면 중계 노드를 `-p control:=false`로 띄웁니다.

| 탭 | 내용 |
|---|---|
| 작업 | 작업마다 상태와 단계 |
| 로봇 | 위치, 배터리, 지금 하는 일, Fleet 상태(예비·배정·고장)와 배정 세대 |
| 선반 | 목적지 자리마다 재고·예약 |
| Agent | 운영 모드, Agent별 추론 상태(모델, 추론 시간, 낸 것)와 작업 관리의 수신 상태(수신 중·격리), 중앙 계획과 로봇별 제안(무엇을 왜 냈는지, 후보별 성공 확률)과 작업 관리의 판정(기록만·거절·반영) |
| 보류 | 보류의 상태(정지 확인 중·보류·재판정·풀림·실패·격리)와 실패 사건(사후 검토 알림), 전체 정지 여부 |
| 프로세스 | 공용 감독기가 맡은 노드마다 상태(준비됨·죽음·막힘), PID, 재시작 수/예산, 작업 관리 응답 여부([docs/supervisor.md](docs/supervisor.md)) |
| 기록 | 작업 관리 기록 파일의 최근 80줄 |

화면은 통로 가중치·폐쇄를 빼면 읽기 전용입니다. 위의 머리에는 운영 상태(정상 운영, 보류 N건, 확인 필요, 전체 정지)가 나옵니다.

**5. 명령으로 상태 보기** (시연이 도는 동안, 새 WSL 창에서)

새 창에서는 먼저 환경을 불러옵니다.

```bash
cd ~/tandem_stow_ws && source scripts/env.sh
```

| 보고 싶은 것 | 명령 |
|---|---|
| 작업 목록과 상태 | `ros2 topic echo --once /fleet/tasks` |
| 통로 상태 | `ros2 topic echo --once /fleet/corridors` |
| 보류(HOLD_PENDING·HELD·RECHECK·RELEASED·FAILED_ISOLATED) | `ros2 topic echo --once /fleet/holds` |
| 실패 사건(사후 검토 알림) | `ros2 topic echo --once /fleet/failures/history` |
| 운영 모드와 전체 정지 여부 | `ros2 topic echo --once /fleet/mode` |
| 로봇의 구동 상태(정지 확인, 잠금 주체) | `ros2 topic echo --once /robot_2/actuation_state` |
| 운송 로봇 적재함 | `ros2 topic echo --once /robot_2/load_state` |
| 작업 기록(사건 이력) | `tail -f log/ops_ledger.jsonl` |
| 작업 관리의 영속 상태(재시작 때 되살리는 파일) | `python3 -m json.tool log/ops_ledger_state.json \| less` |
| 작업 관리 로그 | `tail -f log/task_manager.log` |

**6. 운영자 요청 해 보기** (선택, 시연이 도는 동안)

보안을 켜고 띄웠다면(`TS_SECURITY=1`) 아래 `ros2 service call`과 `post_action.py` 앞에 `bash scripts/op.sh`를 붙인다(운영자 자격, [docs/control-auth.md](docs/control-auth.md)). 그냥 부르면 닿지 않는다.

```bash
# 팀 보류: 주행을 세운다(진행 중인 팔 동작은 끝까지 한다)
ros2 service call /fleet/holds/request ts_interfaces/srv/RequestHold "{team_id: team_1, reason: 확인}"
# 재검토 요청: 실제 정지·적재 일치를 확인한 뒤에만 풀린다(hold_id는 위 응답에 나온다)
ros2 service call /fleet/holds/resume_review ts_interfaces/srv/RequestResumeReview "{hold_id: hold-0001}"
# 대기 작업 취소(실행 중인 작업은 거절한다)
ros2 service call /fleet/tasks/cancel ts_interfaces/srv/CancelTask "{task_id: task-0002, reason: 확인}"
# 전체 정지: 저절로 풀리지 않는다(아래 사후 조치로 푼다)
ros2 service call /fleet/safe_stop/request ts_interfaces/srv/RequestSafeStop "{request_id: op-1, reason: 확인}"
# 사후 조치: 현장을 확인한 뒤 사유를 적어 요청한다. 실제 상태를 대조해 맞는 것만 풀고, 남긴 이유를 알려 준다
python3 scripts/post_action.py list
python3 scripts/post_action.py safe-stop "현장 확인"
python3 scripts/post_action.py failure fail-0001 "작업대 비움 확인"
# 통로 가중치(0~100): 높을수록 덜 쓰고(1당 0.2 m 돌아가는 것으로 친다), 100이면 폐쇄. 다음 허가부터 적용, 재시작해도 유지
ros2 service call /fleet/corridors/set_weight ts_interfaces/srv/SetCorridorWeight "{request_id: op-2, corridor_id: C-03, weight: 100, reason: 청소}"
ros2 service call /fleet/corridors/set_weight ts_interfaces/srv/SetCorridorWeight "{request_id: op-3, corridor_id: C-03, weight: 0, reason: 청소 끝}"
# 배치 다시 읽기: worlds/*.layout.yaml의 좌표나 inactive_locations를 고친 뒤 부른다. 지점 삭제·팀·통로 변경은 거절([docs/locations.md](docs/locations.md))
ros2 service call /fleet/layout/reload ts_interfaces/srv/ReloadLayout "{request_id: op-4, reason: 선반 점검}"
```

**7. 시뮬레이션 없이 확인할 수 있는 것**

```bash
source scripts/env.sh
for d in src/*/test; do python3 -m pytest -q "$d"; done   # 단위 시험
scripts/demo_agent.sh                                     # Agent 통합 점검 21가지 (약 7분)
```

**8. 기능별 시연** (각 10분 안팎)

```bash
scripts/demo_recovery.sh --headless load-lost   # 운송 중 적재 이탈 → 보류 → 실패 사건으로 격리
scripts/demo_recovery.sh --headless exhaust     # 복구 예산 소진 → 입고 지점 격리
scripts/demo_recovery.sh --headless retry       # 헛집기·막힌 통로에서 복구
scripts/demo_anomaly.sh --headless              # 제어 이상 탐지 (약 16분)
```

**9. 정리**

시연은 끝나면 시뮬레이션을 스스로 끕니다. 중간에 멈췄거나 `TS_KEEP_SIM=1`로 띄워 두었다면 직접 정리합니다.

```bash
scripts/sim_stop.sh
```

작업 관리는 `log/ops_ledger_state.json`이 있으면 이전 상태를 되살립니다. 시연 스크립트는 시작할 때 이 파일을 지우지만, 작업 관리를 직접 띄울 때 처음 상태로 시작하려면 이 파일을 지우거나 `-p restore:=false`를 줍니다.

## 실행

전체 흐름을 보려면 작업 관리 시연을 실행합니다.

```bash
scripts/demo_ops.sh [--headless] [상자 수=2]
```

브라우저에서 http://localhost:8765/ 를 열면 관제 화면이 나옵니다. 화면은 끌어서 이동하고, 오른쪽 버튼(또는 Shift)으로 끌어 회전하고, 휠로 확대합니다. R1/R2 단추는 그 로봇을 따라갑니다. 작업 기록은 `log/ops_ledger.jsonl`에 쌓입니다.

시연은 판정이 끝나면 시뮬레이션을 스스로 종료합니다. 띄워 두려면 `TS_KEEP_SIM=1`을 줍니다. 남은 프로세스는 `scripts/sim_stop.sh`로 정리합니다.

Gazebo 서버의 메모리가 실행 내내 조금씩 늘기 때문에, 실행은 `--headless`로 15분 안쪽을 권합니다. 시연을 띄우면 메모리 감시(`scripts/mem_guard.sh`)가 함께 돌아 남은 메모리를 `log/memory.log`에 적고, 1.5 GB 아래로 떨어지면 시뮬레이션을 끝냅니다.

### Isaac Sim에서 실행

로봇을 Windows의 Isaac Sim에 띄우고, WSL에서 주행·조작 계층이나 작업 관리까지 붙입니다. 통신은 도메인 78(가제보 77과 분리), Cyclone DDS 상대 주소로 합니다. 처음 준비(작업 폴더, 로봇 USD, 창고 장면)와 실행 명령은 [isaac/windows/README.md](isaac/windows/README.md)에 있습니다.

| 무엇 | Windows | WSL |
|---|---|---|
| 주행(Nav2·AMCL, 지도 `maps/tandem_warehouse_isaac.yaml`) | `run_robot.bat --no-odom-tf --duration 600` | `isaac/nav_isaac.sh robot_1` |
| 조작(입고 작업대 앞 정차, 시험 상자) | `run_robot.bat --no-odom-tf --pose=-8.53,-1.6,3.1416 --box=-9.38,-1.6,0.56 --duration 300` | `isaac/manip_isaac.sh robot_1` |
| 운송 시나리오 전체(2대, 상자 2개) | `set TS_ROBOTS=robot_1 robot_2` 뒤 `run_robot.bat --no-odom-tf --feeder 6 --duration 3600` | `isaac/ops_isaac.sh 2` |
| 두 팀 운송(4대, 상자 4개) | `set TS_ROBOTS=robot_1 robot_2 robot_3 robot_4` 뒤 위와 같이 | `TS_TEAMS="team_1 team_2" isaac/ops_isaac.sh 4` |

- 관제 화면용 창고 메시(`worlds/tandem_warehouse.isaac_scene.glb`)는 NVIDIA Isaac Sim 자산에서 내보낸 파일이라 저장소에 넣지 않습니다. Windows에서 `build_world.bat`을 돌리면 만들어지고, 없으면 관제 화면은 상자로 그립니다. `isaac/make_map.py`도 이 파일이 있어야 돕니다.
- Isaac은 약 9 GB를 씁니다. 가제보와 함께 띄우지 않고, Isaac 둘을 겹쳐 띄우지 않습니다.
- Isaac이 맡는 것은 차체·센서·관절뿐입니다. 가제보의 ros2_control 대신 `isaac/arm_bridge.py`가 팔 궤적·집게 Action을 냅니다. 작업 관리·실행기·Nav2는 가제보와 같은 것을 쓰고, 판정도 같은 `scripts/check_ops.py`로 합니다(실제 위치만 Isaac의 값으로 봅니다).
- 운송 시연은 할 때마다 Isaac을 새로 띄웁니다. 띄워 둔 Isaac을 다시 쓰면 작업이 등록되지 않을 수 있습니다.
- 확인한 것과 겪은 문제는 [docs/experiments.md](docs/experiments.md)의 4·5·8절에 있습니다.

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
| `demo_lease_revoke.sh` | 상자를 들어 올리는 도중 lease를 철회해, 팔이 멈추고 다시 움직이지 않고 집게를 열지 않는지 확인(5가지, [docs/lease.md](docs/lease.md)) |
| `demo_power.sh` | 운송 로봇을 저전력(25%)에서 시작해 충전 뒤 운송까지 확인 |
| `demo_anomaly.sh` | 정상 주행으로 학습한 뒤 고장 세 가지를 주입해 제어 이상 탐지 평가 (약 16분) |
| `demo_collect.sh [분]` | ML 학습 자료 수집: 두 로봇을 무작위 목표로 주행시켜 구간별 소요 시간과 위치 특징을 모은다 |
| `demo_localization.sh` | 위치 추정을 일부러 틀리게 해서 위치 이상 탐지의 오탐·탐지 여부·지연을 평가 (약 9분) |
| `demo_grasp_collect.sh [분]` | 집기 성공 확률의 학습 자료 수집: 작업대에 상자를 조건을 바꿔 가며 놓고 집게 한다 (250회에 약 2시간). `--candidate both`면 같은 상자를 고정 방향과 상자에 맞춰 돌린 집기로 한 번씩 집어 견준다. `--hold-s N`이면 결과가 나온 뒤 N초 들고 있다가 들렸는지 본다 |
| `demo_yolo_dataset.sh` | YOLO 학습 영상 만들기: 촬영용 카메라를 옮겨 가며 찍고 정답은 가제보의 실제 값으로 매긴다 (2,000장에 약 55분) |
| `demo_fleet.sh [A] [B] [C]` | A: 4대(team_1 + 예비 2대)에서 운송 로봇 고장 → 예비 투입과 고장 로봇 복귀. B: 물품 실은 고장의 격리. C: 3대에서 조작 로봇 고장 → 조작 예비 robot_3이 집기부터 이어 감 (고르지 않으면 모두, 약 50분, [docs/fleet.md](docs/fleet.md)) |
| `fleet_load.sh` | 1·2·4대를 차례로 띄워 실시간 배율·메모리·토픽 주기·정지 시간·로봇 사이 분리를 잰다(결과 `log/fleet_load.md`) |
| `demo_agent.sh` | 중앙 Agent의 계획과 로봇별 Agent의 제안: 제출·검증·기록·거절·격리 확인(21가지). 시뮬레이션 없이 약 7분, `--sim`이면 전체 운송을 ADVISORY로(중앙 Agent만) |

대부분 `--headless` 옵션으로 Gazebo 창 없이 실행할 수 있습니다.

`demo_anomaly.sh`는 기본 어댑터(NVIDIA)에서 평가 기준을 통과합니다. AMD로 그리면 정상 주행 중에도 경보가 3분에 한 번꼴로 울립니다(이유는 [docs/experiments.md](docs/experiments.md) 3장).

### 환경 변수

| 변수 | 내용 | 기본 |
|---|---|---|
| `MESA_D3D12_DEFAULT_ADAPTER_NAME` | 렌더링 어댑터 (`NVIDIA` 또는 `AMD`) | `NVIDIA` |
| `TS_ALLOW_FAULT_INJECTION` | `true`면 구동 게이트가 시험용 고장 주입(`inject_*`)을 받는다. `demo_anomaly.sh`가 켠다. 운용에서는 끈다 | `false` |
| `RMW_IMPLEMENTATION` | ROS 통신 계층. Fast DDS에서는 프로세스 사이의 연결이 가끔 맺어지지 않아 바꿨다([progress.md](docs/progress.md)의 알려진 문제) | `rmw_cyclonedds_cpp` |
| `TS_REQUIRE_ASSIGNMENT` | `false`면 실행기가 실행 ID와 작업 관리의 배정 확인을 요구하지 않는다. 실행기를 직접 부르는 `demo_executor.sh`·`demo_lease_revoke.sh`만 끈다. 운용에서는 켠다([docs/lease.md](docs/lease.md)) | `true` |
| `TS_REQUIRE_LEASE` | `false`면 조작 서버가 실행 ID와 실행기의 lease를 요구하지 않는다. 조작 서버를 직접 부르는 시연(`demo_pick.sh` 등)이 끈다. 운용에서는 켠다 | `true` |
| `TS_CLOCK_HZ` | 시뮬레이션 시각(`/clock`)을 내는 최대 횟수(초당). 가제보는 물리 한 걸음마다(초당 약 280번) 시각을 내는데, 시뮬레이션 시각을 쓰는 노드 100여 개가 그때마다 깨어나 CPU를 크게 썼다. `clock_throttle`이 이 횟수까지만 낸다. `0`이면 줄이지 않는다 | `100` |
| `TS_RTF_MIN`·`TS_RTF_MAX` | 시간 유효성의 허용 RTF. 벗어나면 새 실행을 막고 팀을 보류한다([docs/time.md](docs/time.md)) | `0.5`·`1.5` |
| `TS_ARM_SPEED` | 팔의 속도·가속도 배율(MoveIt 최대값 대비). 실물에서는 낮춰 시작한다 | `0.5` |
| `TS_INJECT_DOCK_SHORT` | 시험용. 첫 회차에 조작 로봇이 입고 도크에서 이만큼(m) 덜 들어가 선다(음수면 더 들어간다). 재관측 이동 시험에 쓴다([docs/reobserve.md](docs/reobserve.md)) | `0.0` |
| `TS_INJECT_LOST_RESPONSES` | 시험용. N을 주면 `demo_ops.sh`의 작업 관리가 처음 N번의 로컬 작업 수락 응답을 잃은 것으로 친다(실행 ID 조회로 이어 가는지 본다) | `0` |
| `TS_KEEP_SIM` | 값을 주면 시연이 끝나도 시뮬레이션을 띄워 둔다 | 없음 |
| `TS_SUPERVISE` | `demo_ops.sh`에서 `0`이면 프로세스 감독 없이 예전처럼 직접 띄운다. 기본은 작업 관리·감독기를 시험 하네스가, 인식·조작 서버·Agent·관제 중계를 공용 감독기가 띄운다([docs/supervisor.md](docs/supervisor.md)) | `1` |
| `TS_FLEET` | 띄울 로봇(공백으로 구분). 팀 자리에 앉지 않은 로봇은 같은 역할의 예비가 된다(`config/fleet.yaml`, [docs/fleet.md](docs/fleet.md)) | 운영할 팀의 로봇 |
| `TS_TEAMS` | 운영할 팀(공백으로 구분). `team_1 team_2`면 두 팀이 각자의 입고 도크에서 받아 동시에 일한다. 팀마다 조작 로봇에 MoveIt·조작 서버를 띄우고, 상자 수는 두 도크에 번갈아 나눈다(설계 13.2절 P6) | `team_1` |
| `TS_SERVICE_RESTART_LIMIT`, `TS_SERVICE_RESTART_WINDOW` | 시험 하네스가 작업 관리·감독기를 다시 띄우는 한도(창 안의 횟수, 창 길이 초) | `3`, `600` |
| `TS_LIDAR_RATE` | 2D 라이다 주기(Hz). 낮을수록 메모리 증가가 준다 | `10` |
| `TS_NAV_COMPOSITION` | `0`이면 Nav2·위치 추정을 노드마다 프로세스로 띄운다. 기본은 로봇당 노드 컨테이너 두 개([docs/fleet.md](docs/fleet.md)의 2절) | `1` |
| `TS_MERGE_BRIDGES` | `0`이면 Clearpath가 만든 Gazebo 중계를 그대로 띄운다. 기본은 로봇당 `parameter_bridge`·`image_bridge` 하나씩으로 합친다(`scripts/merge_bridges.py`) | `1` |
| `TS_BATTERY_robot_1`, `TS_BATTERY_robot_2` | 시작 잔량(%). 30 미만이면 싣기 전에 충전한다 | `100` |
| `TS_MEM_MIN_MB` | 남은 메모리가 이 값 아래면 시뮬레이션을 끝낸다 | `1500` |
| `TS_EXPECT` | `demo_ops.sh`가 `check_ops.py`에 넘길 추가 판정 조건 | 없음 |
| `TS_ETA` | `0`이면 `demo_ops.sh`가 이동시간 예측 기록을 끈다. 모델(`models/eta_a200.pkl`)이 있을 때만 켜진다 | `1` |
| `TS_AGENT_MODE` | `ADVISORY`면 `demo_ops.sh`가 중앙 Agent와 로봇별 Agent를 함께 띄운다. 계획과 제안은 기록만 하고 실행은 규칙대로 | `OFF` |
| `TS_SECURITY` | `1`이면 SROS2(enclave)로 띄워 Agent 평면과 제어 평면(구동·상태 입력·Action·제어 서비스·운영자 요청)을 보호한다. 키 저장소가 먼저 있어야 한다(`scripts/security_setup.sh`, [docs/agent-auth.md](docs/agent-auth.md), [docs/control-auth.md](docs/control-auth.md)) | `0` |
| `TS_KEYSTORE` | SROS2 키 저장소 위치(작업공간 밖) | `~/.ros/tandem_stow_keystore` |
| `TS_ROBOT_AGENTS` | `0`이면 `TS_AGENT_MODE=ADVISORY`일 때 로봇별 Agent와 집기 후보 게시를 띄우지 않는다 | `1` |
| `TS_SIM_APPLY_CANDIDATES` | `1`이면 조작 로봇 Agent의 후보 선호를 집기에 반영한다. **발신자 인증 없음, 시뮬레이션 시험 전용**. `observe`는 비교용 대조군(관측만 하고 싣지 않음). `TS_AGENT_MODE=ADVISORY`일 때만 켜진다 | 끔 |
| `TS_FEED_YAW` | `"최소 최대"`(도). 입고 상자를 작업대에 그 범위에서 돌려 놓는다(`TS_FEED_SEED`로 순서 고정) | 돌리지 않음 |
| `TS_AGENT_POLICY` | 모의 LLM의 정책 (`rule` 또는 `last_rack`) | `rule` |
| `TS_OLLAMA_URL` | 중앙 Agent를 Ollama의 로컬 LLM으로 돌릴 때의 서버 주소 (`backend:=ollama`) | `http://localhost:11434` |
| `TS_GRASP` | `0`이면 `demo_grasp_collect.sh`가 성공 확률 추정 노드를 띄우지 않는다. 모델(`models/grasp_a200.pkl`)이 있을 때만 켜진다 | `1` |
| `TS_GRIPPER_GRASP` | 조작 서버가 상자 크기를 받지 못했을 때 집게를 닫는 고정 위치(`pick_setup.sh`를 거치는 시연). 크기를 받으면 쓰지 않는다 | `0.26` |
| `TS_ANOMALY_ARGS` | `demo_anomaly.sh`의 구간 길이 등 (예: `--normal 300`) | 없음 |

### 기본 도구

| 스크립트 | 내용 |
|---|---|
| `sim_fleet.sh` | 창고 월드에 로봇 여러 대 생성 (기본: `robot_1 robot_2`, 4대까지) |
| `sim_single.sh` | 로봇 한 대만 생성 |
| `nav.sh <robot_id>` | 위치 추정(지도 서버 + AMCL, `config/localization_a200.yaml`)과 Nav2 실행 |
| `slam.sh`, `make_map.sh` | SLAM으로 지도를 새로 작성 |
| `sim_stop.sh` | 이 프로젝트의 시뮬레이션 프로세스 전부 종료 |
| `view_rviz.sh [robot_id]` | 로봇 한 대의 주행 화면을 RViz2로 연다 (창을 닫으면 시뮬레이션도 끝난다) |
| `mem_guard.sh` | 남은 메모리를 기록하고 부족하면 시뮬레이션을 끝낸다 (시연이 함께 띄운다) |
| `measure_gz_memory.sh` | 구성별로 Gazebo 서버의 메모리 증가율을 잰다 |
| `set_rear_lidar.py on\|off\|status` | 후방 라이다를 켜고 끈다 |
| `trace_gz_gdb.sh` | Gazebo 서버가 메모리를 늘리는 호출 경로를 GDB로 모은다 |
| `check_*.py` | 각 기능의 점검 스크립트 (시연 스크립트가 호출) |
| `security_setup.sh [--renew]` | 발신자 인증 키 저장소·enclave를 만들고 원본(`config/security`)의 거버넌스·권한을 서명한다 |
| `check_auth.py` | 발신자 인증 점검 11가지(보안 끈 프로세스·남의 경로·엿듣기·위조 권한·ASSISTED 관문). 통과하면 `log/auth_check.json` |
| `demo_control_auth.sh [--headless]` | 제어 평면 인증 점검 13가지(구동 잠금·거짓 상태·거짓 입고·Action·서비스·주행·게이트 우회)와 권한 부족 검사. 통과하면 `log/control_auth_check.json`(약 10분) |
| `op.sh <명령>` | 운영자 자격(enclave `operator`)으로 명령을 부른다. 보안을 켰을 때 운영자 요청은 이것으로만 닿는다 |
| `ros2 run ts_supervisor time_monitor` | 시계 감시: sim time 정지·역행·RTF 이탈을 `/fleet/time_validity`로 낸다(`sim_fleet.sh`가 띄운다, [docs/time.md](docs/time.md)) |
| `post_action.py list\|failure\|corridor\|safe-stop\|robot` | 운영자 사후 조치: 실패 사건의 격리, 막힌 통로, 전체 정지, 고장 로봇을 실제 상태 대조 뒤 하나씩 푼다 (사유 필수, [docs/holds.md](docs/holds.md)의 5절) |
| `inbound_feeder.py` | 입고 장치 모의: 컨베이어로 상자를 작업대에 보내고 `/inbound/<지점>/occupied`(작업대 점유)를 1초마다 낸다. `--wait 초`면 첫 상자를 늦춘다 |
| `setup_venv.sh [--train]` | ML 라이브러리용 가상환경(`.venv`)을 만든다. `--train`이면 YOLO 학습용(`.venv-train`)도 |
| `train_yolo.sh` | YOLO11n 학습과 ONNX 내보내기 (시뮬레이션 불필요) |
| `eval_yolo.py` | 내보낸 ONNX를 로봇이 쓰는 경로(onnxruntime)로 평가: 정밀도·재현율·mAP·처리 시간 |
| `eval_agent_llm.py` | 중앙 Agent의 추론 모델 측정: 같은 상황 24개를 주고 검증 통과율과 응답 시간을 잰다 (시뮬레이션 불필요) |
| `eval_robot_agent_llm.py` | 로봇별 Agent의 추론 모델 측정: 상황 18개(조작 10, 운송 8) |

## 구조

```
src/
  ts_interfaces     공용 메시지·서비스·액션 정의
  ts_executor       (A) 로봇별 실행 계층: 최종 구동 게이트, 로컬 작업 실행기(실행 원장, 배정 확인, 조작 lease 발급) (C++)
  ts_docking        정밀 정차 액션 서버: 라이다로 작업대 앞면을 보고 목표 자세에 정차 (C++)
  ts_manipulation   (C) 조작 액션 서버: MoveIt으로 UR5e·집게 제어 (C++)
  ts_perception     깊이 영상(32FC1·16UC1)에서 상자·적재함 위치 찾기, 집게 상태 감시, 컬러 영상에서 상자·로봇·사람 인식 (Python, YOLO11n ONNX)
  ts_operations     (D) 작업 관리: 작업 등록, 팀 배정, 단계 지휘, 통로 허가, 재고 기록, 보류·실패 사건·격리,
                    입력 상식 검사, 실행 원장과 재시작 복원, Fleet(로봇 상태·배정 세대·예비 재배정), 관제 화면 중계 (Python)
  ts_power          배터리 모의, 저전력 감시, 충전 액션 (Python)
  ts_supervisor     (A) 공용 프로세스 감독기, 서비스 관리자 역할의 시험 하네스, 재시작 원장 (Python)
  ts_control_ml     제어 이상 탐지: 주행 명령과 실제 움직임을 견줘 경보 (Python, Isolation Forest)
  ts_eta_ml         이동시간 예측: 주행 구간의 예상 소요 시간, 참고값 (Python, 선형식 + XGBoost)
  ts_localization_ml  위치 이상 탐지: 위치 추정이 믿을 만한지 진단 (Python, Isolation Forest)
  ts_grasp_ml       집기 성공 확률: 집기 직전의 인식 결과로 성공 확률을 낸다, 참고값. 집기 후보 묶음 게시 (Python, XGBoost)
  ts_agent          중앙 Agent: 상태를 읽고 다음 회차 계획을 만들어 작업 관리에 제출. 로봇별 Agent: 자기 로봇의 집기 후보 선호·보류 요청을 제안 (Python, 추론은 모의 LLM 또는 Ollama의 로컬 LLM)
robots/             로봇별 Clearpath 구성(robot.yaml)과 URDF/SRDF, 덧붙이는 것(extras.urdf.xacro: 집게 감지 센서·카메라·적재함), 공용 정의(common/: 카메라·집게 감지 센서·적재함)
config/             Nav2 설정(nav2_a200.yaml), 위치 추정 설정(localization_a200.yaml, 가제보·Isaac·실로봇 공통),
                    통신 설정(cyclonedds.xml), 작업 관리 입력의 발행 노드 목록(input_sources.yaml),
                    공용 감독기의 허용 목록(supervision.yaml), 로봇별 역할·공구·적재함(fleet.yaml), 발신자 인증 원본(security/)
maps/               점유 지도 (pgm/yaml). 가제보 SLAM 지도와 Isaac 장면에서 자른 지도(tandem_warehouse_isaac)
worlds/             창고 월드(SDF)와 배치 정보(layout.yaml) — scripts/make_world.py로 생성. Isaac 장면의 관제 화면용 JSON(GLB는 저장소에 없음, 아래 Isaac 절 참고)
isaac/              Isaac Sim 연결: 로봇 실행(run_robot.py, Windows), 창고 장면 짓기(build_warehouse.py), 팔·집게 중계(arm_bridge.py),
                    주행·조작·운송 계층 기동(nav_isaac.sh, manip_isaac.sh, ops_isaac.sh), 지도 만들기(make_map.py), Windows 쪽 준비(windows/)
dashboard/          관제 화면 (index.html)
models/             학습한 모델과 정상 주행 모음 (실행하면 만들어진다. 깃에 넣지 않는다)
datasets/, runs/    YOLO 학습 영상과 학습 기록 (만들면 생긴다. 깃에 넣지 않는다)
scripts/            실행·시연·점검 스크립트
docs/               진행 현황과 실험 기록. docs/reports/ 에 모델별 전처리·학습·평가 보고서(노트북)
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
            ▲  ▲ 배정 확인·실행 조회              │
            │  └──────── 작업 관리               │ lease 발급·갱신(0.5초)
            └────────────────────────────────────┘
```

- 차체로 나가는 주행 명령은 모두 최종 구동 게이트를 거칩니다. 게이트는 잠금, 실제 정지 확인, 명령 끊김 감시, 속도 상한을 처리합니다.
- 조작은 두 로봇이 모두 잠겨 있고 실제로 멈춘 것이 확인됐을 때만 실행되며, 실행 중에도 같은 조건을 계속 감시합니다.
- 실행기와 조작 서버는 작업 관리가 준 실행 ID로만 움직이고, 같은 ID는 두 번 실행하지 않습니다. 조작 서버는 실행기의 lease가 살아 있는 동안만 팔을 움직이며, 작업 관리가 배정을 확인해 주지 못하면(죽었거나 다시 떴으면) 3초 안에 팔을 멈춥니다(집게는 그대로). 수락 응답을 잃으면 작업 관리가 실행 ID로 결과를 물어 이어 갑니다([docs/lease.md](docs/lease.md)).
- 통로(`C-01`~`C-03`)에는 한 번에 한 대만 들어갈 수 있습니다. 통로에서 주행이 실패하면 그 통로를 `BLOCKED_UNKNOWN`으로 표시하고 다른 통로를 배정합니다.
- 통로는 덜 돌아가는 쪽을 고르되, 운영자가 정한 가중치(`/fleet/corridors/set_weight`, 0~100)만큼 비용을 더합니다(`ts_operations/corridor_policy.py`). 100이면 폐쇄로 허가하지 않습니다. 쓸 수 있는 통로가 없으면 로봇은 기다립니다. 허가를 받은 뒤라도 통로에 들어가기 전(입구 앞 대기 지점까지 가는 동안)에 가중치가 바뀌어 다른 통로가 낫게 되면, 멈추고 허가를 돌려준 뒤 다시 고릅니다(받은 통로가 닫히면 다른 통로가 없어도 들어가지 않고 기다림). 통로에 들어간 뒤에는 바꾸지 않습니다. Nav2 경로 계획 자체에는 아직 반영하지 않습니다(허가받은 통로로만 보내고 통로를 벗어나는지 감시하는 것으로 막습니다).
- 실패하면 원인별로 정해진 횟수 안에서 재관측, 재집기, 재정차 등을 시도합니다. 횟수를 다 쓰면 그 작업만 `FAILED`로 처리합니다.
- 운송 로봇은 적재함의 자리마다 상자가 있는지 감시합니다. 운송 중에 상자가 사라지면 스스로 구동을 잠그고, 작업 관리가 팀을 멈춥니다.
- 회차를 시작하기 전에 배터리가 30% 미만인 로봇이 있으면 대기 위치에서 90%까지 충전한 뒤 출발합니다.
- 상자를 실은 뒤 다음 상자를 `load_wait`(기본 5초) 기다리고, 없으면 실은 것만 가지고 출발합니다(적재함이 차면 바로).
- 나란히 선 두 로봇은 동시에 후진해 떠납니다. 입고 도크에 도착할 때는 조작 로봇이 정밀 정차하는 동안 운송 로봇이 자기 접근 시작점까지 갑니다(접근 시작점끼리 가까워 동시에 몰아넣지는 않음).
- 제어 이상 탐지는 진단만 합니다. 경보를 내지만 로봇을 세우거나 잠그지 않습니다.
- 작업 관리는 로봇마다 실행기·Nav2·구동 게이트의 응답을 1초마다 봅니다. 2초 넘게 응답이 없으면 고장으로 보고 팀을 보류한 뒤, 실제 정지와 잠금을 확인하고 같은 역할의 예비로 바꿉니다. 물품을 실었거나 통로 안이면 바꾸지 않고 격리합니다. 바뀐 자리에서 빠진 로봇의 명령은 배정 확인에서 거절됩니다([docs/fleet.md](docs/fleet.md)).

## 결과

주요 시험의 결과입니다. 모두 시뮬레이션에서 잰 값이고 실제 로봇 검증은 하지 않았습니다. 대부분 한 번씩 돌린 값이며, 자세한 조건과 반복 횟수는 각 문서에 있습니다.

| 시험 | 환경 | 결과 | 자세히 |
|---|---|---|---|
| 운송 시나리오(상자 2개) | Gazebo 4대 | 통과. 선반 자리와의 수평 오차 1.7 cm, 통로 겹침·추가 시도 없음 | [fleet.md](docs/fleet.md) 2절, [scenarios/transport.md](docs/scenarios/transport.md) |
| 두 팀 동시 운영(4대, 상자 12개) | Gazebo | 통과(1164초). 세 통로 동시 사용, 겹침·추가 시도 없음, 수평 1.7~2.1 cm | [fleet.md](docs/fleet.md) 5절 |
| 고장 로봇의 예비 재배정(운송·조작) | Gazebo 4대 | 빈 로봇은 예비로 바꿔 같은 회차를 마침, 물품을 실은 로봇은 바꾸지 않고 격리. 모두 통과 | [fleet.md](docs/fleet.md) 4절 |
| 4대 속도 조정(MPPI 그리기 끄기, 보지 않는 카메라 끄기, 라이다 20 Hz) | Gazebo 4대 | 평균 실시간 배율 0.63 → 0.92, 상자 4개 운송 539 → 395초 | [gazebo_speed.md](docs/gazebo_speed.md) |
| 운송 시나리오 | Isaac 2대 / 4대 | 통과. 실시간 배율 0.77 / 0.39, 수평 1.2~1.9 cm | [experiments.md](docs/experiments.md) 5.6·5.7절 |
| 운반 중 목적지 비활성 → 예약 옮기기(E-32) | Isaac 2대 | 통과. 도착 전에 같은 선반의 빈 자리로 옮김, 수평 2.7·2.8 cm | [experiments.md](docs/experiments.md) 8절 |
| 성공 보고 뒤 상자를 떨어뜨림 | Gazebo, 10초 들기 70회 + 3초 들기 201회 | 큰 상자 30회 중 11회 → 271회 중 0회 | [agent.md](docs/agent.md) |
| 가제보 서버 메모리 누수(라이다 그리기 경로) | Gazebo 2대, NVIDIA, 라이다 10 Hz | 약 170 MB/분 → 0 MB/분 | [experiments.md](docs/experiments.md) 1절 |
| 이동시간 예측 | Gazebo 주행 213구간 | MAE 7.41 → 6.72초(선형식 → XGBoost, 5묶음 교차 평가) | [ml.md](docs/ml.md) 1절 |
| 위치 이상 탐지 | Gazebo | 1.0 m·20도 어긋남을 네 번 모두 5초 안에 경보, 정상 주행의 이상 구간 비율 1.4% 이하 | [ml.md](docs/ml.md) 2절 |
| 집기 성공 확률 | 집기 기록 | ROC-AUC 0.955, Brier 0.081(XGBoost, 5겹 교차 검증) | [ml.md](docs/ml.md) 3절 |
| 물체 인식(YOLO11n) | 다른 구역 시험 영상 360장 | mAP50 0.901, 영상 1장 7.4 ms(CPU) | [ml.md](docs/ml.md) 4절 |
| 중앙 Agent(`qwen3.5:9b`) | 상황 24개 | 다시 물은 뒤 22/24 통과, 응답 중앙값 9.5초 | [agent.md](docs/agent.md) |
| 조작 로봇 Agent의 영상 관찰(VLM) | Isaac 관찰 영상 3장면 | 관찰 10/10, 판단 9/10, 응답 중앙값 1.4초 | [agent.md](docs/agent.md) |
| 발신자 인증 / 제어 평면 인증 | Gazebo | 11/11, 13/13 통과 | [agent-auth.md](docs/agent-auth.md), [control-auth.md](docs/control-auth.md) |

측정 과정과 시행착오는 [docs/experiments.md](docs/experiments.md)에 있습니다.

## 알려진 한계

- Gazebo 서버의 메모리가 실행 내내 늡니다. WSL의 GPU 렌더링 경로에서 생기는 문제라 줄이기만 했고 없애지 못했습니다.
- 제어 이상 탐지는 NVIDIA 어댑터에서만 평가 기준을 통과합니다. 바퀴 미끄러짐은 탐지가 느립니다(약 18초).
- 실패 사건으로 격리된 로봇·입고 지점·물품, `BLOCKED_UNKNOWN` 통로, 전체 정지, 적재 이탈·재시작으로 걸린 구동 잠금은 자동으로 풀리지 않습니다. 사람이 현장을 확인한 뒤 `scripts/post_action.py`로 요청하면 작업 관리가 실제 상태를 대조해 맞는 것만 풉니다([docs/holds.md](docs/holds.md)의 5절). 물체의 재등록(새 ID)은 아직 없습니다.
- 작업 관리는 재시작하면 상태 파일로 되살아나지만, 일하던 중이었던 팀은 이어 가지 않고 격리합니다([docs/ledger.md](docs/ledger.md)). 실행기에 물어 본 결과는 기록만 합니다. 주행·정차는 실행 ID로 중복을 막지 않습니다.
- 관제 화면의 통로 가중치 변경에는 로그인이 없습니다(이 PC에서 온 요청만 받음).
- 보안을 켜지 않으면(`TS_SECURITY` 기본 `0`) 운영자 서비스, 구동 잠금 서비스, 팔·집게 제어기 Action은 같은 ROS 도메인의 누구나 부를 수 있습니다. 켜면 막히지만 센서·`tf`·`/clock`은 보호 밖이고, 보안 밖 프로세스도 로봇을 세울 수는 있습니다([docs/control-auth.md](docs/control-auth.md)의 6절).
- 목적지 선택은 규칙 기반입니다(선반 순서, 자리 번호 순서).
- 예비 재배정은 4대에서 운송·조작 로봇 고장을 한 번씩 통과했습니다. 고장 로봇이 입고 도크나 선반의 진입로를 막으면 바꾸지 않고 팀을 격리할 뿐, 치운 뒤 이어 가거나 다른 도크로 돌리는 절차는 없습니다. 두 팀 동시 운영의 고장(통로 안 고장 → 그 팀만 격리)과 상자 12개 반복은 각 1회만 돌렸습니다.
- Isaac Sim에서는 운송(2대·4대)과 운반 중 목적지 변경까지 돌렸고, 고장·복구 시연은 돌리지 않았습니다. 4대는 같은 PC의 WSL과 CPU를 나눠 써 약 0.4배속입니다. 달리며 도는 동작은 차체에 보조 힘(`--assist`)을 주는 시뮬레이션 쪽 장치로 맞췄습니다. 팔이 움직이면 차체가 1~2 cm 밀리고, 손목 카메라 컬러 영상은 Windows → WSL로 초당 약 1장만 닿습니다([docs/experiments.md](docs/experiments.md)의 5.4절).
- 아직 실제 로봇에서 돌린 적은 없습니다. `robot.yaml`의 hosts·IP는 실물 연결용 자리값입니다.

구현 범위와 남은 일은 [docs/progress.md](docs/progress.md)에, 설계 시나리오별 구현·시험 상태와 흐름도는 [docs/scenarios/](docs/scenarios/README.md)에 정리했습니다.

## 참고한 오픈소스와 자료

이 프로젝트가 쓰거나 설정·구성을 가져온 오픈소스입니다.

| 이름 | 쓰는 곳 |
|---|---|
| [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) | 전체 |
| [Clearpath Simulator](https://github.com/clearpathrobotics/clearpath_simulator), [Clearpath 문서](https://docs.clearpathrobotics.com/docs/ros/) | Husky A200 모델, `robot.yaml`에서 URDF·런치 생성, UR5e·Robotiq 2F-140 구성 |
| [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/), [ros_gz](https://github.com/gazebosim/ros_gz) | 기본 시뮬레이터와 ROS 중계 |
| [NVIDIA Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/) | 두 번째 시뮬레이터(`isaac/`) |
| [Nav2](https://docs.nav2.org/) | 주행(MPPI 제어기), 위치 추정(AMCL) |
| [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | 가제보 창고 지도 작성 |
| [MoveIt 2](https://moveit.picknik.ai/) | 팔 경로 계획 |
| [Eclipse Cyclone DDS](https://cyclonedds.io/), [SROS2](https://github.com/ros2/sros2) | 통신 계층, 발신자 인증 |
| [Ultralytics YOLO11](https://docs.ultralytics.com/), [ONNX Runtime](https://onnxruntime.ai/) | 물체 인식 학습(학습 도구로만, AGPL-3.0)과 로봇 쪽 추론 |
| [XGBoost](https://xgboost.readthedocs.io/), [scikit-learn](https://scikit-learn.org/) | 이동시간 예측·집기 확률, 이상 탐지(Isolation Forest) |
| [Ollama](https://ollama.com/) | 로컬 LLM 서버(`qwen3.5:9b`) |
| [three.js](https://threejs.org/) | 관제 화면의 3D 장면 |

설정을 정할 때 참고한 문서입니다.

- [Nav2 MPPI 설정 가이드(Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/)
- [Nav2 costmap 설정(Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/)
- [ros_gz_bridge 문서(Jazzy, lazy 옵션)](https://docs.ros.org/en/jazzy/p/ros_gz_bridge)
- 가제보 속도 조정에 쓴 공식 문서와 다른 프로젝트·커뮤니티 자료 전체는 [docs/gazebo_speed.md](docs/gazebo_speed.md) 5절에 있습니다.
- Mesa D3D12 메모리 누수 조사 자료는 [docs/nvidia-investigation.md](docs/nvidia-investigation.md)에 있습니다.
