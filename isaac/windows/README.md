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
   ```

2. Windows(cmd 또는 PowerShell): 로봇을 USD로 가져오고, 창고 장면을 짓는다. 각각 몇 분 걸린다.

   ```bat
   %LOCALAPPDATA%\tandem_stow_isaac\import_robot.bat robot_1
   %LOCALAPPDATA%\tandem_stow_isaac\build_world.bat
   ```

로봇 URDF(xacro)나 `worlds/tandem_warehouse.parts.json`을 바꿨으면 해당 단계를 다시 한다. `isaac/*.bat`이나
`run_robot.py`만 바뀌었으면 `setup.sh`만 다시 돌리면 된다(`run_robot.py`는 `run_robot.bat`이 실행마다 복사한다).

## 실행

| 무엇 | Windows | WSL |
|---|---|---|
| 주행(Nav2·AMCL) | `run_robot.bat --no-odom-tf --duration 600` | `isaac/nav_isaac.sh robot_1` |
| 조작(입고 작업대 앞 정차, 시험 상자) | `run_robot.bat --no-odom-tf --pose=-8.53,-1.6,3.1416 --box=-9.38,-1.6,0.56 --duration 300` | `isaac/manip_isaac.sh robot_1` |

- 음수로 시작하는 값은 `--pose=-8.53,...`처럼 `=`로 붙인다(띄우면 옵션으로 읽혀 실패한다).
- Isaac은 약 9 GB를 쓴다. 가제보와 함께 띄우지 않고 Isaac 둘을 겹쳐 띄우지 않는다. 실행 파일들은 `kit.exe`가 이미 있으면 멈춘다.
  끝나지 않고 남았으면 `taskkill /F /IM kit.exe`.
- 기록은 작업 폴더의 `robot_<id>.log`(Windows 코드 페이지. WSL에서는 `iconv -f cp949 -t utf-8`), WSL 쪽은 `log/isaac_*.log`.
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

WSL 쪽 통신 설정은 [isaac/isaac_env.sh](../isaac_env.sh)(도메인 78, 깊이 영상용 수신 버퍼 2 MB).

## 실제 로봇으로 옮길 때

Isaac 전용은 이 폴더와 `isaac/run_robot.py`, `isaac/arm_bridge.py`(가제보·실제 로봇의 ros2_control 대신 팔·집게 Action을 냄),
`isaac/isaac_platform.launch.py`뿐이다. 실제 로봇에서는 Clearpath 플랫폼·ros2_control이 같은 토픽·Action을 낸다.
