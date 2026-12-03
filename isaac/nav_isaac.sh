#!/bin/bash
# Isaac Sim에 띄운 로봇(isaac/run_robot.py --no-odom-tf)에 WSL에서 주행 계층 전체를 붙인다.
#   시계 감시 → 로봇 기술·EKF(isaac/isaac_platform.launch.py) → 구동 게이트 → 위치 추정(지도 서버·AMCL) + Nav2(scripts/nav.sh)
# 가제보 대신 Isaac이 차체·센서를 맡을 뿐, 그 위는 가제보·실제 로봇과 같은 노드와 설정이다.
# 사용: isaac/nav_isaac.sh [robot_id=robot_1] [지도 yaml]
#
# 통신: Isaac은 Windows에서, 이 스크립트는 WSL에서 돈다. WSL은 NAT라 멀티캐스트 탐색이 안 되므로 Cyclone DDS의 상대 주소
# (Windows 쪽 = WSL의 기본 게이트웨이)를 적은 설정을 그때그때 만든다. 도메인은 가제보 실행(77)과 섞이지 않게 78을 쓴다.
# Windows 쪽 설정에도 WSL 주소(ip -4 addr show eth0)를 상대 주소로 적어야 한다. WSL 주소는 재시작마다 바뀔 수 있다.
ROBOT=${1:-robot_1}
# 지도는 Isaac 장면을 라이다 높이에서 잘라 만든 것(isaac/make_map.py)을 쓴다. 가제보 SLAM 지도에는 Isaac에만 있는
# 소품이 없어 AMCL이 1 m 넘게 어긋났다. 없으면 nav.sh 기본(가제보 SLAM 지도)
MAP=${2:-}
ISAAC_MAP="$(cd "$(dirname "$0")/.." && pwd)/maps/tandem_warehouse_isaac.yaml"
[ -z "$MAP" ] && [ -f "$ISAAC_MAP" ] && MAP=$ISAAC_MAP
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-78}
GW=$(ip route | awk '/^default/ {print $3; exit}')
ME=$(ip -4 -o addr show eth0 | awk '{print $4}' | cut -d/ -f1)   # WSL 안의 프로세스끼리도 서로 찾게 자기 주소도 적는다
CFG=/tmp/ts_isaac_cyclone_$USER.xml
cat > "$CFG" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces><NetworkInterface name="eth0"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>40</MaxAutoParticipantIndex>
      <Peers><Peer address="$GW"/><Peer address="$ME"/></Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
EOF
export CYCLONEDDS_URI=file://$CFG
source "$(dirname "$0")/../scripts/env.sh"
echo "[nav_isaac] 도메인 $ROS_DOMAIN_ID, Windows 상대 $GW, WSL $ME"

PIDS=()
cleanup() { trap - INT TERM EXIT; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3
            for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM EXIT

for i in $(seq 1 60); do                 # Isaac 쪽 시계가 보일 때까지 기다린다
  ros2 topic list 2>/dev/null | grep -q "^/clock$" && break
  sleep 2
done
mkdir -p "$TS_WS/log"
ros2 run ts_supervisor time_monitor > "$TS_WS/log/isaac_time_monitor.log" 2>&1 &
PIDS+=($!)
ros2 launch "$TS_WS/isaac/isaac_platform.launch.py" namespace:="$ROBOT" &
PIDS+=($!)
ros2 run ts_executor drive_gate --ros-args -r __ns:=/"$ROBOT" &
PIDS+=($!)
sleep 4
# Nav2를 컨테이너 하나에 묶으면(composition) Isaac 쪽 TF가 제어기에 1초 넘게 늦게 닿아 "Unable to transform goal pose
# into costmap frame"으로 주행이 끊겼다(AMCL의 map → odom은 제때 나오는데 컨테이너 안의 TF 수신이 밀렸다).
# Isaac에서는 노드별 프로세스로 띄운다. 묶어서 시험하려면 TS_NAV_COMPOSITION=1
export TS_NAV_COMPOSITION=${TS_NAV_COMPOSITION:-0}
bash "$TS_WS/scripts/nav.sh" "$ROBOT" $MAP &
PIDS+=($!)
# AMCL은 가제보·실제 로봇과 같은 공통 설정(config/localization_a200.yaml)을 그대로 쓴다. 예전에는 Isaac에서만 운동 잡음
# (alpha 0.05)과 센서 모형을 바꿨는데, 원인이 바퀴 충돌체 출렁임과 센서 모형이었음을 확인해 고친 뒤 공통 설정으로 합쳤다
# (2026-12-03, docs/experiments.md). 시험으로 값을 바꾸려면 AMCL_SET="laser_model_type=likelihood_field alpha1=0.1"처럼 준다
if [ -n "$AMCL_SET" ]; then
  ( for i in $(seq 1 60); do
      ros2 param get "/$ROBOT/amcl" alpha1 >/dev/null 2>&1 && break
      sleep 2
    done
    for kv in $AMCL_SET; do ros2 param set "/$ROBOT/amcl" "${kv%%=*}" "${kv#*=}" >/dev/null 2>&1; done
    echo "[nav_isaac] AMCL 시험 설정 → $AMCL_SET" ) &
fi
wait
