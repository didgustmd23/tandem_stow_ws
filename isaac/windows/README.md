# Isaac Sim(Windows) 준비와 실행

Isaac Sim 6.1은 Windows에서 돌고, 그 위의 주행·조작 계층(Nav2, MoveIt, 조작 서버, 인식)은 WSL의 ROS 2 Jazzy에서 돈다.
여기 있는 파일로 Windows 쪽 작업 폴더를 처음부터 만들고 로봇을 띄운다. 가제보·실제 로봇과 같은 노드·설정을 그대로 쓰고,
Isaac은 차체·센서·관절만 맡는다. 겪은 문제와 수치는 [docs/experiments.md](../../docs/experiments.md)의 3~5절.

## 준비물

- Windows: Isaac Sim 6.1(`C:\isaacsim`, 다른 곳이면 환경 변수 `ISAAC_ROOT`), NVIDIA GPU
- WSL(ubuntu-24.04): 이 저장소를 빌드한 상태(`colcon build`), ROS 2 Jazzy, Cyclone DDS
- 방화벽·`.wslconfig`는 바꾸지 않아도 된다(WSL NAT에서 상대 주소로 통신 확인, 2026-12-02)

## 처음 한 번

1. WSL: 작업 폴더를 만들고 로봇 URDF·메시를 넣는다(기본 `%LOCALAPPDATA%\tandem_stow_isaac`, 메시 약 170 MB).

   ```bash
   isaac/windows/setup.sh robot_1
   isaac/windows/setup.sh robot_2      # 운송 로봇도 띄울 때
   ```

2. Windows(cmd 또는 PowerShell): 로봇을 USD로 가져오고, 창고 장면을 짓는다. 각각 몇 분 걸린다.

   ```bat
   %LOCALAPPDATA%\tandem_stow_isaac\import_robot.bat robot_1
   %LOCALAPPDATA%\tandem_stow_isaac\import_robot.bat robot_2
   %LOCALAPPDATA%\tandem_stow_isaac\build_world.bat
   ```

로봇 URDF(xacro)나 `worlds/tandem_warehouse.parts.json`을 바꿨으면 해당 단계를 다시 한다. `isaac/*.bat`이나
`run_robot.py`만 바뀌었으면 `setup.sh`만 다시 돌리면 된다(`run_robot.py`는 `run_robot.bat`이 실행마다 복사한다).

## 실행

| 무엇 | Windows | WSL |
|---|---|---|
| 주행(Nav2·AMCL) | `run_robot.bat --no-odom-tf --duration 600` | `isaac/nav_isaac.sh robot_1` |
| 조작(입고 작업대 앞 정차, 시험 상자) | `run_robot.bat --no-odom-tf --pose=-8.53,-1.6,3.1416 --box=-9.38,-1.6,0.56 --duration 300` | `isaac/manip_isaac.sh robot_1` |

| 두 대(조작·운송)와 입고 장치 | `set TS_ROBOTS=robot_1 robot_2` 뒤 `run_robot.bat --no-odom-tf --feeder 6 --duration 1200` | `source isaac/isaac_env.sh && python3 isaac/inbound_isaac.py`(입고 사건·작업대 점유) |
| 운송 시나리오 전체(작업 관리·실행기·정차·조작) | 위와 같고 `--duration 3600` | `isaac/ops_isaac.sh 2`(상자 수). 관제 화면 http://localhost:8765/ (Isaac 장면) |
| 두 팀 4대 운송 | `set TS_ROBOTS=robot_1 robot_2 robot_3 robot_4` 뒤 `run_robot.bat --no-odom-tf --feeder 6 --duration 3600 --lidar physx` | `TS_TEAMS="team_1 team_2" isaac/ops_isaac.sh 4`(상자는 두 도크에 번갈아) |

- 여러 대는 `TS_ROBOTS`(공백으로 구분)로 띄운다. 시작 자세는 `--pose=`를 로봇 순서대로 되풀이하고, 빼면 배치 파일의 home이다.
  팔이 있는 로봇은 집게 카메라·손바닥 센서를, 적재함이 있는 로봇은 칸별 적재 광선(`sensors/load_beam_{0,1,2}/scan`)을 낸다.
- 입고 장치: `--feeder N`이면 상자 N개를 동쪽 벽 바깥에 세워 두고, WSL의 `isaac/inbound_isaac.py`가 작업대가 빌 때마다 하나씩
  집기 위치에 놓게 한다(컨베이어는 흉내 내지 않는다). 그 노드가 가제보 입고 장치와 같은 이름(`/inbound_scanner`)·토픽으로
  입고 사건과 작업대 점유를 낸다.
- 창은 기본으로 띄우지 않는다. `--gui`면 Isaac 창을 띄우고, `--show-colliders`를 더하면 충돌체를 그린다. 창을 띄우면 시뮬레이션
  속도가 약 0.16배로 떨어지므로 WSL 시간 감시의 `rtf_min`을 0.1쯤으로 낮춰야 구동 게이트가 잠기지 않는다.
- 주행 물리 관련 옵션(기본값으로 운송이 돌아간다, 바꿀 때는 [docs/experiments.md](../../docs/experiments.md) 5.6절 참고):
  `--assist kv,kw,최대힘,최대회전력`(차체 주행 보조, 기본 50,60,400,300, 0,0,0,0이면 끔),
  `--yaw-pi kp,ki`(바퀴 좌우 차 회전 보정, 기본 1.0,3.0), `--lin-pi`(전진 보정, 기본 끔),
  `--wheel-collider sphere|exact|cylinder`(바퀴 충돌체, 기본 구), `--keep-chassis-com`(URDF 질량 중심 그대로), `--no-imu`.
- 속도 관련 옵션([docs/experiments.md](../../docs/experiments.md) 5.7절). Isaac은 메인 스레드 하나가 병목이라 GPU·코어 수보다
  그 스레드의 일을 줄여야 빨라진다:
  `--lidar rtx|physx`(2D 라이다, 기본 rtx. physx는 레이캐스트 센서로 렌더를 쓰지 않아 4대에서 프레임당 약 10 ms 가볍다),
  `--ros-mode thread|loop`(기본 thread: ROS 처리를 별도 스레드로, 시뮬레이션 시각은 직접 읽음),
  `--physx-threads N`(기본 0: 물리를 메인 스레드에서 바로 풂), `--keep-viewport`(창 없이 돌 때도 뷰포트 갱신을 끄지 않음),
  `--profile`(주 반복 구간별 시간을 기록), `--async-render`·`--minimal-render`·`--kit-arg`(시험용, 효과 없었음), `--frame-hz`(주 반복 주기, 기본 60. 30은 단독 1.0배속이지만
  운송에서 정밀 정차가 깨졌다), `--physics-out usd|fabric`(물리 결과를 쓰는 곳, 기본 usd. fabric은 단독 0.80 → 0.88),
  `--ros-pub-every N`(OmniGraph ROS 발행을 N프레임마다, 기본 1), `--robot-domains 81,82,...`(로봇별 ROS 도메인, 기본 끔.
  WSL 쪽도 로봇마다 `ROS_DOMAIN_ID`를 맞춰야 한다. [docs/robot-domains-plan.md](../../docs/robot-domains-plan.md)).
- WSL 쪽 운송 옵션: `TS_TEAMS`(운영할 팀, 기본 team_1), `TS_NAV_COMPOSITION=1`(Nav2를 로봇당 컨테이너 하나로, 기본 끔),
  `TS_ISAAC_RELAY=1`(Isaac과 WSL 사이에 중계 하나를 두고 WSL 노드는 도메인 79로. 시험용, 배속 효과 없었음),
  `TS_NAV_BOND_TIMEOUT=0`(Nav2 생명주기 관리자의 생존 신호 끔. 시험용, 배속 효과 없었음).
- 4대 운송은 같은 PC에서 약 0.4배속이 한계다(WSL과 CPU를 나눠 쓰는 간섭, [docs/experiments.md](../../docs/experiments.md) 5.7절).
  더 빨리 돌리려면 ROS 계층을 다른 리눅스 PC에서 돌린다.
- 음수로 시작하는 값은 `--pose=-8.53,...`처럼 `=`로 붙인다(띄우면 옵션으로 읽혀 실패한다).
- Isaac은 약 9 GB를 쓴다. 가제보와 함께 띄우지 않고 Isaac 둘을 겹쳐 띄우지 않는다. 실행 파일들은 `kit.exe`가 이미 있으면 멈춘다.
  끝나지 않고 남았으면 `taskkill /F /IM kit.exe`.
- 기록은 작업 폴더의 `robot_<로봇들>.log`(예: `robot_robot_1_robot_2.log`)(Windows 코드 페이지. WSL에서는 `iconv -f cp949 -t utf-8`), WSL 쪽은 `log/isaac_*.log`.
- 지도는 `maps/tandem_warehouse_isaac.yaml`(장면 GLB를 라이다 높이에서 자른 것, `isaac/make_map.py`). 장면을 바꿨으면
  `TS_UPDATE_SCENE=1`로 `build_world.bat`을 돌려 `worlds/`의 장면 파일을 갱신하고 지도도 다시 만든다.

## 파일

| 파일 | 어디서 | 하는 일 |
|---|---|---|
| `setup.sh` | WSL | 작업 폴더, 실행 파일 복사(cp949·CRLF로), 경로 설정 `ts_paths.bat`, URDF 펼치기 |
| `prep_urdf.py` | WSL | 메시 복사, `package://`·`file://` → Windows 절대 경로, 가제보 전용 요소 제거 |
| `import_robot.bat` | Windows | URDF → USD(고정 관절 합침, 위치 구동). 결과 `robot\<id>\usd\<id>\<id>.usda` |
| `build_world.bat` | Windows | `isaac/build_warehouse.py`로 창고 USD, 관제 화면 장면 JSON·GLB |
| `run_robot.bat` | Windows | 통신 설정을 만들고(`win_cyclone.sh`) `isaac/run_robot.py` 실행 |
| `win_cyclone.sh` | WSL(bat이 부름) | Windows 쪽 Cyclone 설정. WSL 주소가 재시작마다 바뀔 수 있어 매번 만든다 |

WSL 쪽 통신 설정은 [isaac/isaac_env.sh](../isaac_env.sh)(도메인 78, 깊이 영상용 수신 버퍼 2 MB, `TS_ISAAC_RELAY=1`이면 WSL 노드는 79).

## 실제 로봇으로 옮길 때

Isaac 전용은 이 폴더와 `isaac/run_robot.py`, `isaac/arm_bridge.py`(가제보·실제 로봇의 ros2_control 대신 팔·집게 Action을 냄),
`isaac/isaac_platform.launch.py`뿐이다. 실제 로봇에서는 Clearpath 플랫폼·ros2_control이 같은 토픽·Action을 낸다.
