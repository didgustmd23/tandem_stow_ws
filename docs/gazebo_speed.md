# 가제보·ROS 2 다수 로봇 시뮬레이션 속도 조정의 근거 (2026-12-03 조사, 12-04 정리)

[fleet.md](fleet.md) 7절의 단계별 조정이 무엇에 근거했는지 남긴다. 다른 프로젝트에 옮길 수 있는지 검토할 때 쓴다.
측정 결과와 적용 상태는 7절에 있고, 여기에는 근거(공식 문서·다른 프로젝트·설치본에서 확인한 것)와 옮길 때의 조건을 둔다.

## 1. 환경과 문제

- ROS 2 Jazzy, 가제보 Harmonic(gz-sim 8, gz-sensors 8), WSL2 안에서 시뮬레이터와 ROS 노드가 같은 CPU를 나눠 쓴다.
- A200 4대(조작 2대, 운송 2대), 로봇마다 Nav2(MPPI)·AMCL, GPU 2D 라이다 2개, RGB-D·RGB 카메라 1~3대.
- 4대 두 팀 운송의 평균 RTF가 0.63이었다(시뮬레이션만 띄워도 0.78). 1대에서도 40 Hz 라이다가 실제로는 10 Hz만 나왔다.
- 앞서 Isaac 분석에서 ROS 쪽 원인은 통신이 아니라 로봇마다 도는 Nav2·위치 추정의 계산이었다([experiments.md](experiments.md)).

## 2. 항목별 근거

### 2.1 Nav2 MPPI (ROS 쪽, 실물에도 해당)

공식 설정 가이드는 표본 수(`batch_size`)를 계산량을 정하는 주된 값으로 보고, "1000개 @ 50 Hz 또는 2000개 @ 30 Hz"를 권한다.

| 설정 | 우리 값(전) | 공식 문서 | 판단 |
|---|---|---|---|
| `visualize` | true | 후보 궤적 발행은 제어기를 상당히 느리게 하므로 운영에서 쓰지 말 것 | 끔(1단계). 받는 곳이 없었다 |
| `regenerate_noises` | true | 매 주기 잡음을 새로 만들면 스레드가 깨어나 계산이 들쭉날쭉해진다(기본 false) | 끔(1단계) |
| `batch_size` | 2000 × 20 Hz × 4대 | 기본 1000 | 3단계 후보. 좁은 통로·정차 접근을 다시 봐야 한다 |
| `consider_footprint` | true | 계산이 는다 | 유지. 사각 차체가 좁은 통로를 지난다 |

- Nav2 개발진이 MPPI를 Eigen으로 바꿔 45~50% 빨라졌다고 공지했으나, Jazzy로는 옮기지 않는다고 했다.

### 2.2 보지 않는 센서를 그리지 않기 (시뮬레이터 쪽)

- `ros_gz_bridge`의 `lazy: true`는 ROS 쪽에 구독자가 있을 때만 가제보 쪽 토픽을 구독한다(공식 문서·README, Jazzy 지원).
- 가제보가 구독자 없는 렌더 센서를 건너뛰는지는 문서로 확인하지 못했다. 설치본에서 확인한 것:
  - gz-sensors 8의 카메라·GPU 라이다에 구독자 확인 함수(`HasConnections`)가 있다.
  - gz-sim 8의 Sensors 시스템 플러그인(`libgz-sim8-sensors-system.so`)에 `SensorsPrivate::SensorsHaveConnections` 기호가 있다.
  - 설치된 `libros_gz_bridge.so`에 `BridgeHandle::IsLazy`와 "(Lazy %d)" 로그 문구가 있다.
- `ros_gz_image`의 `image_bridge`에는 lazy가 없어 가제보 영상 토픽을 늘 구독한다. Clearpath 생성기는 카메라 영상을 이것으로 중계한다.
  그래서 영상은 `parameter_bridge`(`sensor_msgs/msg/Image` ↔ `gz.msgs.Image`)로 옮겨야 lazy가 걸린다. 이때 image_transport의 압축 토픽은 없어진다.
- RGB-D 센서는 영상·깊이·점구름·보정값 중 하나라도 구독되면 그리므로, 카메라 관련 중계를 모두 lazy로 둬야 효과가 있다.
- 측정에서는 효과가 컸다(2단계 전체 0.69 → 0.92). 다만 라이다 주기와 함께 바꿔 몫을 나누지는 않았다.

### 2.3 라이다 렌더 주기 (시뮬레이터 쪽)

- GPU 라이다 8개가 40 Hz였는데 1대에서도 10 Hz만 나왔다. 렌더가 따라가지 못한다는 뜻이다.
- 커뮤니티 토론에서도 다수 로봇 시뮬레이션의 주된 비용은 렌더 센서였다(로봇 9대 × 렌더 센서 10개에서 RTF가 크게 떨어진 사례).
- 렌더를 쓰지 않는 CPU 라이다는 gz-sensors PR #593으로 Gazebo 10 계열에만 있다. Harmonic에서는 쓸 수 없다.
- 시뮬레이션에서만 20 Hz로 낮췄다. 소비자 기준으로 충분한지 본 값: 제어기 20 Hz, 지역 지도 5 Hz, 충돌 감시 `source_timeout` 1초.

### 2.4 지역 지도의 3차원 층 (ROS 쪽)

- 입력이 2D 라이다뿐인데 3차원 층(voxel, 16칸)을 쓰고 결과도 발행한다(`publish_voxel_map: true`).
- 3차원 층은 높이 정보를 주는 센서가 있을 때 의미가 있다(costmap 문서, 층 차이 토론). 3단계 후보.

### 2.5 물리 주기 (시뮬레이터 쪽)

- 지금 0.003초. 조작 시뮬레이션 사례(ARIAC UR10)는 0.00625초를 썼다.
- 집게 접촉 안정성이 걸려 위험이 가장 크다. 4단계 후보.
- 월드 파일의 `type="ode"`는 gz-sim에서 쓰이지 않고 기본 물리 엔진이 돈다. 엔진 교체는 근거가 약해 후보에서 뺐다.

## 3. 다른 프로젝트가 하는 방식

| 방법 | 내용 | 우리에게 |
|---|---|---|
| 헤드리스·센서 줄이기·주기 낮추기 | 공통적으로 쓰는 방법 | 헤드리스는 이미 씀. 2단계가 나머지 둘 |
| 시뮬레이터와 ROS 계층을 다른 컴퓨터로 | 플릿 시뮬레이션 사례들 | Isaac 분석의 결론과 같다. 이 PC 한 대에서는 못 한다 |
| 가제보를 여러 개로 나누기 | 로봇끼리 상호작용이 없을 때 | 통로를 함께 써서 맞지 않다 |
| 실행기 교체(EventsExecutor 등) | ROS 쪽 CPU 줄이기 | Jazzy에서 오히려 CPU가 늘었다는 보고가 있어 하지 않음 |
| 프로세스 합치기 | 중계·노드를 한 프로세스로 | 이미 함([fleet.md](fleet.md) 2절). 메모리는 줄었으나 RTF는 그대로였다 |

## 4. 다른 프로젝트에 옮길 때

| 항목 | 옮기는 조건 | 주의 |
|---|---|---|
| MPPI `visualize: false` | Nav2 MPPI를 쓰고 후보 궤적을 받는 곳이 없으면 | 디버깅 때만 켠다. 실물에도 이롭다 |
| MPPI `regenerate_noises: false` | 같음 | 기본값이다 |
| 카메라 lazy 중계 | `ros_gz_bridge`가 lazy를 지원하는 판(Jazzy 이후)이고, 카메라를 늘 받는 노드가 없으면 | 압축 토픽이 필요한 소비자가 있으면 원본을 받게 고쳐야 한다(우리는 `dashboard_bridge`) |
| 라이다 주기 낮추기 | GPU 라이다가 여러 개이고 실제 수신 주기가 설정값에 못 미치면 | 소비자(제어기·지도·충돌 감시)의 주기·시간 제한과 맞춰 본다. 실물 설정은 따로 둔다 |
| 효과의 크기 | WSL처럼 GPU 경로가 느리고 렌더 센서가 많을 때 큼 | 수치는 이 PC에서 각 1회 잰 것이다 |

우리 구현: [scripts/merge_bridges.py](../scripts/merge_bridges.py)(`--lazy-cameras`), [scripts/sim_fleet.sh](../scripts/sim_fleet.sh)(`TS_LAZY_CAMERAS`, `TS_SIM_LIDAR_HZ`),
[config/nav2_a200.yaml](../config/nav2_a200.yaml)(MPPI), 측정 도구 [scripts/rtf_probe.py](../scripts/rtf_probe.py)와 `scripts/demo_p6.sh F`.

## 5. 출처

공식 문서
- [Nav2 MPPI 설정 가이드(Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/)
- [Nav2 MPPI·Smac 속도 개선 공지](https://discourse.openrobotics.org/t/nav2-speedups-in-mppi-smac-planner/41667)
- [Nav2 costmap 설정(Jazzy)](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/)
- [ros_gz_bridge 문서(Jazzy, lazy 옵션)](https://docs.ros.org/en/jazzy/p/ros_gz_bridge)
- [ros_gz_bridge README](https://github.com/gazebosim/ros_gz/blob/ros2/ros_gz_bridge/README.md)
- [gz-sensors CPU 라이다 PR #593](https://github.com/gazebosim/gz-sensors/pull/593)
- [Gazebo Sensors 10 CpuLidarSensor](https://gazebosim.org/api/sensors/10/classgz_1_1sensors_1_1CpuLidarSensor.html)

다른 프로젝트·커뮤니티
- [로봇 100대 시뮬레이션 역량 토론](https://discourse.openrobotics.org/t/capacity-of-gazebo-to-simulate-100-robots-its-hardware-compability-to-run-it-smoothly/47996)
- [분산 시뮬레이션 성능 토론](https://community.gazebosim.org/t/distributed-simulation-performance/483)
- [로봇 플릿 시뮬레이션 글](https://elanius.github.io/posts/Robot-fleet-simulation)
- [Gazebo 부하 줄이기(옛 Gazebo)](https://jpiramirez.github.io/ros/2015/12/18/gazebo.html)
- [물리 주기 사례(ARIAC UR10)](https://bitbucket.org/osrf/ariac/issues/15/ur10-not-performing-well-with-current)
- [ROSCon 2024 Gazebo 최적화 발표](https://roscon.ros.org/2024/talks/Optimizing_Gazebo_simulation-_Challenges_in_building_complex_simulation_environments..pdf) — 접근이 막혀 본문은 읽지 못하고 검색 요약만 참고했다
- [costmap 층 차이 토론](https://answers.ros.org/question/357412/what-difference-between-voxel-layer-and-obstacle-layer)
- [EventsExecutor Jazzy 성능 이슈](https://github.com/ros2/rclcpp/issues/2799)
