#!/bin/bash
# 창고 월드에 여러 로봇을 띄운다.
# 사용: scripts/sim_fleet.sh [--headless] [--no-feed] [robot_1 robot_2 ...]   (기본: robot_1 robot_2)
#   --no-feed  입고 상자 유입 장치를 띄우지 않는다
#
# Clearpath의 robot_spawn.launch.py는 launch 프로세스 하나에 로봇 한 대를 전제로 한다
# (한 launch에 두 번 넣으면 생성기 단계의 설정값이 섞인다). 그래서 가제보 1개와
# 로봇별 spawn launch를 각각 별도 프로세스로 띄우고, 이 스크립트가 함께 종료시킨다.
source "$(dirname "$0")/env.sh"
WORLD=tandem_warehouse
HEADLESS=false
FEED=true
ROBOTS=()
for a in "$@"; do
  case "$a" in
    --headless) HEADLESS=true ;;
    --no-feed) FEED=false ;;
    *) ROBOTS+=("$a") ;;
  esac
done
[ ${#ROBOTS[@]} -eq 0 ] && ROBOTS=(robot_1 robot_2)
[ -f "$TS_WS/worlds/$WORLD.sdf" ] || python3 "$TS_WS/scripts/make_world.py" || exit 1
mkdir -p "$TS_WS/log"

# 로봇의 시작 위치(x y yaw)를 배치 파일의 home 항목에서 읽는다
pose_of() {
  python3 - "$TS_WS/worlds/$WORLD.layout.yaml" "$1" <<'EOF'
import sys, yaml
layout = yaml.safe_load(open(sys.argv[1]))
for team in layout['teams'].values():
    if sys.argv[2] in team['home']:
        print(*team['home'][sys.argv[2]]); break
else:
    sys.exit(f'{sys.argv[2]}의 시작 위치가 배치 파일에 없다')
EOF
}

PIDS=()
cleanup() {
  trap - INT TERM EXIT
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 4
  pkill -9 -f "gz sim" 2>/dev/null
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  exit 0
}
trap cleanup INT TERM EXIT

# 가제보가 로봇 메시(package://)와 월드 메시를 찾는 경로
CP_GZ=$(ros2 pkg prefix clearpath_gz)/share/clearpath_gz
export GZ_SIM_RESOURCE_PATH="$TS_WS/worlds:$CP_GZ/meshes:$(echo "$AMENT_PREFIX_PATH" | sed 's#:#/share:#g')/share"

if [ "$HEADLESS" = true ]; then
  # --headless-rendering(EGL)은 WSL에서 CPU 렌더링으로 떨어지므로 쓰지 않는다
  MODE="-s"
else
  # 창 설정: Clearpath 기본 설정을 바탕으로 창을 화면 가운데에 두고 창고 전체가 보이는 시점으로 시작한다.
  # 창 위치 지정은 X11에서만 적용되므로 Qt가 X11(xcb)을 쓰게 한다.
  export QT_QPA_PLATFORM=xcb
  GUI_CFG="$TS_WS/log/gui.config"
  python3 "$TS_WS/scripts/make_gui_config.py" "$CP_GZ/config/gui.config" "$GUI_CFG" || exit 1
  MODE="--gui-config $GUI_CFG"
fi
$(ts_sec sim_plant) ros2 launch ros_gz_sim gz_sim.launch.py gz_args:="$TS_WS/worlds/$WORLD.sdf -r -v 3 $MODE" &
PIDS+=($!)
# 시뮬레이션 시각: 가제보는 물리 한 걸음(0.003초)마다 시각을 내 /clock이 초당 280번 안팎이다. 시뮬레이션 시각을 쓰는
# 노드 100여 개가 그때마다 깨어나 CPU를 크게 썼다. 다리는 /clock_raw로 내고, clock_throttle이 초당 TS_CLOCK_HZ(기본 100)번까지만
# /clock으로 낸다. TS_CLOCK_HZ=0이면 예전처럼 다리가 /clock을 바로 낸다
if [ "${TS_CLOCK_HZ:-100}" = 0 ]; then
  ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    --ros-args -r __node:=clock_bridge &
  PIDS+=($!)
else
  ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    --ros-args -r __node:=clock_bridge -r /clock:=/clock_raw &
  PIDS+=($!)
  ros2 run ts_executor clock_throttle --ros-args -p rate_hz:="${TS_CLOCK_HZ:-100}" > "$TS_WS/log/clock_throttle.log" 2>&1 &
  PIDS+=($!)
fi
# 시계 감시(설계 7.6절, A 공용 감독기의 몫): /clock의 정지·역행·RTF 이탈을 /fleet/time_validity로 낸다. 작업 관리·실행기·
# 구동 게이트는 이것이 VALID가 아니거나 끊기면 새 실행을 막는다(없으면 무효로 본다). 허용 RTF는 TS_RTF_MIN~TS_RTF_MAX(0.5~1.5)
$(ts_sec time_monitor) ros2 run ts_supervisor time_monitor --ros-args -p rtf_min:="${TS_RTF_MIN:-0.5}" -p rtf_max:="${TS_RTF_MAX:-1.5}" \
  > "$TS_WS/log/time_monitor.log" 2>&1 &
PIDS+=($!)
sleep 6
# 가제보↔ROS 중계 합치기(TS_MERGE_BRIDGES, 기본 1): Clearpath 생성기는 센서마다 중계 프로세스를 따로 만들어 4대에서
# 50개를 넘었다(약 4 GB, docs/fleet.md 2절). 생성기를 여기서 먼저 돌리고, scripts/merge_bridges.py가 생성된 런치에서
# 중계 노드를 빼 로봇당 parameter_bridge 1개·image_bridge 1개로 모은 뒤, 로봇은 generate:=false로 만든다.
# 생성기가 모르는 중계(집게 센서·적재 광선)와 라이다 발행 깊이(TS_LIDAR_DEPTH)도 같은 설정에 넣는다.
# 중계는 생성기 출력과 같은 enclave(platform_<id>)로 띄운다(cmd_vel 중계가 보호 이름을 쓴다). 0이면 예전 방식이다
MERGE=${TS_MERGE_BRIDGES:-1}
# 가제보 속도 조정 2단계(docs/fleet.md 7절): 아무도 보지 않는 카메라는 그리지 않고(TS_LAZY_CAMERAS, 기본 1),
# 라이다 렌더 주기를 낮춘다(TS_SIM_LIDAR_HZ, 기본 20. 비우면 생성기 값 40 그대로). 둘 다 합치기(MERGE=1)에서만 쓴다
LAZY_CAMERAS=${TS_LAZY_CAMERAS:-1}
SIM_LIDAR_HZ=${TS_SIM_LIDAR_HZ-20}
extras_of() {   # 로봇의 extras.urdf.xacro가 불러오는 직접 넣은 센서의 중계 인자
  local x="$TS_WS/robots/$1/extras.urdf.xacro"
  grep -q "grip_sensor.urdf.xacro" "$x" 2>/dev/null && echo "/$1/sensors/grip_sensor/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"
  grep -q "tray.urdf.xacro" "$x" 2>/dev/null && for i in 0 1 2; do
    echo "/$1/sensors/load_beam_$i/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"; done
}
if [ "$MERGE" = 1 ]; then
  GEN_PIDS=()
  for r in "${ROBOTS[@]}"; do
    (
      S="$TS_WS/robots/$r/"
      for g in "clearpath_generator_common generate_description" "clearpath_generator_common generate_semantic_description" \
               "clearpath_generator_gz generate_launch" "clearpath_generator_gz generate_param"; do
        ros2 run $g -s "$S" > /dev/null 2>&1 || { echo "[sim_fleet] $r 생성기 실패: $g"; exit 1; }
      done
      mapfile -t EX < <(extras_of "$r")
      ARGS=()
      [ ${#EX[@]} -gt 0 ] && ARGS+=(--extra "${EX[@]}")
      [ -n "$TS_LIDAR_DEPTH" ] && ARGS+=(--lidar-depth "$TS_LIDAR_DEPTH")
      [ "$LAZY_CAMERAS" = 1 ] && ARGS+=(--lazy-cameras)
      python3 "$TS_WS/scripts/merge_bridges.py" "$S" "${ARGS[@]}"
      # 2D 라이다 렌더 주기(시뮬레이션에서만): 실물 UST는 40 Hz지만 가제보에서는 GPU 라이다 8개가 가장 큰 비용이다.
      # 제어기 20 Hz·지역 지도 5 Hz·충돌 감시 1초 제한에는 20 Hz로 충분하다. 실물 설정(robot.yaml)은 그대로다
      [ -n "$SIM_LIDAR_HZ" ] && sed -i -E "/<xacro:hokuyo_ust /s/update_rate=\"[0-9.]+\"/update_rate=\"$SIM_LIDAR_HZ\"/" "$S/robot.urdf.xacro"
    ) &
    GEN_PIDS+=($!)
  done
  for p in "${GEN_PIDS[@]}"; do wait "$p" || { echo "[sim_fleet] 로봇 설정 생성 실패"; exit 1; }; done
fi
for r in "${ROBOTS[@]}"; do
  # 시작 위치는 배치 파일의 home 값. 환경 변수 TS_POSE_<robot_id>="x y yaw" 로 바꿀 수 있다
  # (지도 작성 때 로봇을 월드 원점에 두어 SLAM 지도 좌표가 월드 좌표와 일치하게 하는 데 쓴다).
  ov="TS_POSE_$r"
  if [ -n "${!ov}" ]; then read -r X Y YAW <<<"${!ov}"; else read -r X Y YAW <<<"$(pose_of "$r")" || exit 1; fi
  echo "[sim_fleet] $r 생성: x=$X y=$Y yaw=$YAW"
  $(ts_sec platform_$r) ros2 launch clearpath_gz robot_spawn.launch.py setup_path:="$TS_WS/robots/$r/" world:=$WORLD \
    use_sim_time:=true x:=$X y:=$Y yaw:=$YAW generate:=$([ "$MERGE" = 1 ] && echo false || echo true) &
  PIDS+=($!)
  if [ "$MERGE" = 1 ]; then
    C="$TS_WS/robots/$r/sensors/config"
    $(ts_sec platform_$r) ros2 run ros_gz_bridge parameter_bridge --ros-args -r __node:=gz_bridge -r __ns:=/$r \
      -p use_sim_time:=true -p config_file:="$C/merged_bridges.yaml" &
    PIDS+=($!)
    if grep -q "^/" "$C/merged_images.args"; then
      # shellcheck disable=SC2046  # 인자 파일의 토픽과 -r 규칙을 낱낱이 넘긴다
      $(ts_sec platform_$r) ros2 run ros_gz_image image_bridge $(cat "$C/merged_images.args") \
        -r __node:=gz_image_bridge -r __ns:=/$r/sensors -p use_sim_time:=true &
      PIDS+=($!)
    fi
  fi
  sleep 5
done
# 집게의 물체 감지 센서(robots/common/grip_sensor.urdf.xacro)를 단 로봇은 그 측정값을 ROS로 중계한다.
# Clearpath 생성기는 직접 넣은 센서의 중계를 만들어 주지 않는다. 중계를 합칠 때는 위에서 함께 띄웠다.
[ "$MERGE" = 1 ] || for r in "${ROBOTS[@]}"; do
  # 로봇의 extras.urdf.xacro가 그 정의를 불러오는지로 판단한다
  if grep -q "grip_sensor.urdf.xacro" "$TS_WS/robots/$r/extras.urdf.xacro" 2>/dev/null; then
    ros2 run ros_gz_bridge parameter_bridge "/$r/sensors/grip_sensor/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
      --ros-args -r __node:=grip_sensor_bridge -r __ns:=/$r &
    PIDS+=($!)
  fi
done
# 적재함(robots/common/tray.urdf.xacro, 자리별 감지 광선 포함)을 단 로봇은 그 측정값을 ROS로 중계한다.
[ "$MERGE" = 1 ] || for r in "${ROBOTS[@]}"; do
  if grep -q "tray.urdf.xacro" "$TS_WS/robots/$r/extras.urdf.xacro" 2>/dev/null; then
    ros2 run ros_gz_bridge parameter_bridge \
      "/$r/sensors/load_beam_0/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
      "/$r/sensors/load_beam_1/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
      "/$r/sensors/load_beam_2/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
      --ros-args -r __node:=load_beam_bridge -r __ns:=/$r &
    PIDS+=($!)
  fi
done
# 최종 구동 게이트(src/ts_executor): 주행 명령(cmd_vel_request)이 차체(cmd_vel)로 나가기 전의 마지막 관문.
# 로봇이 있는 동안 늘 떠 있어야 한다(Nav2와 정밀 정차 서버는 cmd_vel_request로만 낸다).
# 고장 주입(inject_*)은 TS_ALLOW_FAULT_INJECTION=true일 때만 받는다(제어 이상 탐지 시연이 켠다). 운용에서는 끈다.
for r in "${ROBOTS[@]}"; do
  $(ts_sec gate_$r) ros2 run ts_executor drive_gate --ros-args -r __ns:=/$r -p allow_fault_injection:=${TS_ALLOW_FAULT_INJECTION:-false} &
  PIDS+=($!)
done
# RGB 카메라(FLIR Blackfly)의 주기를 실행 중에 지정한다.
# Clearpath의 Blackfly 모델은 가제보 센서에 주기 설정이 빠져 있어, 그대로 두면 시뮬레이션
# 매 단계(초당 약 333번)마다 영상을 그려 실시간 배율이 0.1 밑으로 떨어진다.
# 표준 모델 파일은 고치지 않고, 가제보의 set_rate 서비스로 맞춘다.
RGB_RATE=${TS_RGB_RATE:-5.0}
(
  want=$(grep -l "model: flir_blackfly" $(printf "$TS_WS/robots/%s/robot.yaml " "${ROBOTS[@]}") 2>/dev/null | wc -l)
  [ "$want" -eq 0 ] && exit 0
  for i in $(seq 1 60); do                       # 로봇 생성이 끝나 서비스가 나타날 때까지 기다린다
    svcs=$(gz service -l 2>/dev/null | grep -E "/sensors/camera_[0-9]+/image/set_rate$")
    [ "$(echo "$svcs" | grep -c .)" -ge "$want" ] && break
    sleep 2
  done
  for s in $svcs; do
    gz service -s "$s" --reqtype gz.msgs.Double --reptype gz.msgs.Empty --timeout 3000 --req "data: $RGB_RATE" >/dev/null 2>&1
    echo "[sim_fleet] RGB 카메라 주기 ${RGB_RATE} Hz 지정: $s"
  done
) &
# 2D 라이다의 주기를 실행 중에 낮춘다(기본 10 Hz, 환경 변수 TS_LIDAR_RATE).
# Clearpath의 Hokuyo 모델은 40 Hz로 고정돼 있고 설정 파일로 바꿀 수 없다. 주행·위치 추정·정밀 정차에는 10 Hz면 충분하다.
# 낮추는 이유는 메모리다: WSL의 GPU 렌더링 드라이버(Mesa D3D12)가 라이다(gpu_lidar)를 한 번 그릴 때마다 메모리를
# 조금씩(약 15 KB) 돌려주지 않아, 로봇 2대(라이다 4개 × 40 Hz)면 가제보 서버가 분당 약 370 MB씩 불어난다
# (2026-11-20 측정: 월드만 0, 센서 없는 로봇 0, 카메라만 0, 라이다만 분당 79 MB, 같은 구성을 소프트웨어 렌더링으로 0).
# 드라이버를 고칠 수는 없으니 그리는 횟수를 줄인다. 측정은 scripts/measure_gz_memory.sh.
LIDAR_RATE=${TS_LIDAR_RATE:-10.0}
(
  # 모델에 들어간(urdf_enabled) 2D 라이다의 수
  want=$(python3 -c "
import sys, yaml
print(sum(1 for r in sys.argv[1:] for l in yaml.safe_load(open('$TS_WS/robots/' + r + '/robot.yaml'))['sensors'].get('lidar2d', []) if l.get('urdf_enabled', True)))" "${ROBOTS[@]}")
  [ "$want" -eq 0 ] && exit 0
  for i in $(seq 1 60); do                       # 로봇 생성이 끝나 서비스가 나타날 때까지 기다린다
    svcs=$(gz service -l 2>/dev/null | grep -E "/sensors/lidar2d_[0-9]+/scan/set_rate$")
    [ "$(echo "$svcs" | grep -c .)" -ge "$want" ] && break
    sleep 2
  done
  for s in $svcs; do
    gz service -s "$s" --reqtype gz.msgs.Double --reptype gz.msgs.Empty --timeout 3000 --req "data: $LIDAR_RATE" >/dev/null 2>&1
    echo "[sim_fleet] 라이다 주기 ${LIDAR_RATE} Hz 지정: $s"
  done
  # 2D 라이다 중계의 발행 큐 깊이를 바꾼다(환경 변수 TS_LIDAR_DEPTH. 지정하지 않으면 중계 프로그램 기본값 10 그대로).
  # 중계 설정 파일(robots/<id>/sensors/config/lidar2d_N.yaml)은 로봇을 만들 때마다 Clearpath 생성기가 다시 쓰므로
  # 고쳐 둘 수 없다. 그래서 생성기가 띄운 중계를 끝내고, 깊이 항목(publisher_queue)을 더한 설정으로 같은 이름의 중계를 다시 띄운다.
  if [ -n "$TS_LIDAR_DEPTH" ] && [ "$MERGE" != 1 ]; then   # 합칠 때는 merge_bridges.py가 넣었다
    for r in "${ROBOTS[@]}"; do
      for cfg in "$TS_WS"/robots/"$r"/sensors/config/lidar2d_*.yaml; do
        [ -f "$cfg" ] || continue
        n=$(basename "$cfg" .yaml); new="$TS_WS/log/bridge_${r}_${n}.yaml"
        { cat "$cfg"; echo "  publisher_queue: $TS_LIDAR_DEPTH"; } > "$new"
        for pid in $(pgrep -x parameter_bridg); do
          cmd=$(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null)
          case "$cmd" in *"__node:=${n}_gz_bridge"*"/$r/sensors"*) kill "$pid" 2>/dev/null ;; esac
        done
        ros2 run ros_gz_bridge parameter_bridge --ros-args -r __node:=${n}_gz_bridge -r __ns:=/$r/sensors \
          -p use_sim_time:=true -p config_file:="$new" &
        echo "[sim_fleet] 라이다 중계 발행 깊이 ${TS_LIDAR_DEPTH} 지정: /$r/sensors/$n/scan"
      done
    done
    wait
  fi
) &
if [ "$FEED" = true ]; then
  # 입고 상자를 유입 컨베이어로 흘려보내는 환경 장치
  $(ts_sec inbound) python3 "$TS_WS/scripts/inbound_feeder.py" &
  PIDS+=($!)
fi
wait
