#!/bin/bash
# SLAM으로 창고 지도를 새로 작성해 maps/tandem_warehouse_slam.{pgm,yaml}로 저장한다.
# 순서: 기존 실행 종료 → robot_2만 월드 원점에 생성(상자 유입 없음) → SLAM+Nav2 → 경유점 순회 → 저장 → 비교
# 사용: scripts/make_map.sh [--headless]
source "$(dirname "$0")/env.sh"
cd "$TS_WS"; mkdir -p log maps
ROBOT=robot_2
OUT=maps/tandem_warehouse_slam
bash scripts/sim_stop.sh
export TS_POSE_robot_2="0 0 0"        # SLAM 지도 원점 = 월드 원점이 되게 한다
bash scripts/sim_fleet.sh --no-feed "$@" $ROBOT > log/map_sim.log 2>&1 &
SIM=$!
trap 'kill -INT $SLAM $SIM 2>/dev/null; sleep 5; bash scripts/sim_stop.sh >/dev/null 2>&1' EXIT
echo "[지도] 시뮬레이션 시작 대기"
for i in $(seq 1 60); do
  # 제어기 2개(관절 상태·주행)가 켜졌는지 실행 로그로 확인한다(ros2 control 명령은 부하가 클 때 응답을 놓친다)
  [ "$(grep -a -c "$ROBOT\..*Configured and activated" log/map_sim.log)" -ge 2 ] && break
  sleep 3
done
sleep 5
# SLAM + Nav2를 띄우고 Nav2가 켜진 것을 로그로 확인한다. 켜는 도중 노드의 상태 전환 응답이 유실되어
# 기동이 그대로 멈추는 일이 있어(관찰: "failed to send response to .../change_state"), 그러면 다시 띄운다.
NAV_OK=0
for TRY in 1 2 3; do
  bash scripts/slam.sh $ROBOT > log/map_slam.log 2>&1 &
  SLAM=$!
  for i in $(seq 1 45); do
    grep -a -q "lifecycle_manager_navigation.*Managed nodes are active" log/map_slam.log && { NAV_OK=1; break; }
    sleep 2
  done
  [ $NAV_OK = 1 ] && break
  echo "[지도] Nav2가 켜지지 않았다 — 다시 띄운다 ($TRY/3)"
  kill -TERM $SLAM 2>/dev/null; sleep 6
  pgrep -af "__ns:=/$ROBOT( |$)" | grep -E "nav2_|opennav_|slam_toolbox" | awk '{print $1}' | xargs -r kill -9 2>/dev/null
  sleep 2
done
[ $NAV_OK = 1 ] || { echo "[지도] Nav2 시작 실패 — log/map_slam.log 확인. 기존 지도는 그대로 둔다"; exit 1; }
sleep 5
echo "[지도] 순회 주행 시작"
$(ts_sec control_injector) python3 scripts/mapping_drive.py $ROBOT --ros-args -r /tf:=/$ROBOT/tf -r /tf_static:=/$ROBOT/tf_static
DRIVE=$?
echo "[지도] 저장"
ros2 run nav2_map_server map_saver_cli -f "$TS_WS/$OUT" --free 0.25 --occ 0.65 \
  --ros-args -r __ns:=/$ROBOT -p use_sim_time:=true -p save_map_timeout:=10.0 2>&1 | grep -E "Map saved|rror|Saving" | tail -3
ros2 service call /$ROBOT/slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$TS_WS/$OUT'}" 2>&1 | tail -1
ls -la maps | grep slam
[ -f "$OUT.yaml" ] || { echo "[지도] 저장 실패"; exit 1; }
sed -i "1i # SLAM(slam_toolbox)으로 작성한 지도. scripts/make_map.sh 가 생성한다. 원점은 월드 원점과 같게 시작했다." "$OUT.yaml"
echo "[지도] 임시 지도(월드 기하)와 비교: 기준=임시 지도, 비교=SLAM 지도"
python3 scripts/compare_maps.py maps/tandem_warehouse.yaml "$OUT.yaml" 0.15
exit $DRIVE
