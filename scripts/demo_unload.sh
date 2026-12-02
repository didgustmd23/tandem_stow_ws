#!/bin/bash
# 선반에 내려놓기 시연: 목적지 선반 앞에 선 조작 로봇(robot_1)이 운송 로봇(robot_2) 적재함의 상자를
# 집어 선반 2단에 놓는다.
# 사용: scripts/demo_unload.sh [--headless] [--tray-shift] [상자 수=2, 최대 3]
#   --tray-shift  운송 로봇을 정차 자세에서 몇 cm·몇 도 어긋나게 세운다(적재함을 카메라로 찾는지 확인용)
#   끝나면 시뮬레이션을 스스로 종료한다. 띄워 두려면 환경 변수 TS_KEEP_SIM=1 을 준다.
#
# 이 시연은 입고·운송을 건너뛴다: 두 로봇을 목적지 정차 자세에 직접 배치하고, 적재함의 자리에 상자를
# 만들어 둔다. 입고부터 이어서 보려면 scripts/demo_dock.sh --pick N --deliver --unload 를 쓴다.
ARGS=(); COUNT=2
for a in "$@"; do
  case "$a" in
    --headless|--tray-shift) ARGS+=("$a") ;;
    *) COUNT=$a ;;
  esac
done
[ "$COUNT" -gt 3 ] && { echo "적재함과 선반의 자리가 3곳씩이라 상자 수는 3 이하여야 한다"; exit 1; }
# 이 시연은 조작 서버를 실행기 없이 직접 부른다(시험 하네스): lease 확인을 끈다(운용에서는 켠다)
export TS_REQUIRE_LEASE=false
source "$(dirname "$0")/pick_setup.sh" "${ARGS[@]}" --dest 0 || exit 1
trap 'echo; echo "[시연] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
ros2 run ts_perception tray_detector --ros-args -r __ns:=/robot_1 -r /tf:=tf -r /tf_static:=tf_static \
  -p use_sim_time:=true > log/tray_detector.log 2>&1 &
# 적재함의 자리(scripts/check_pick.py와 같은 위치)에 상자를 만들어 둔다. 운송 로봇의 실제 자세를 기준으로 한다.
python3 - "$COUNT" <<'EOF' || exit 1
import math, os, subprocess, sys, time
sys.path.insert(0, os.path.join(os.environ['TS_WS'], 'scripts'))
from inbound_feeder import box_sdf
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.transport13 import Node
out = subprocess.run(['gz', 'model', '-m', 'robot_2/robot', '-p'], capture_output=True, text=True, timeout=10).stdout
rows = [l.strip().strip('[]').split() for l in out.splitlines() if l.strip().startswith('[')]
(x, y, z), yaw = [float(v) for v in rows[0]], float(rows[1][2])
node = Node()
for n in range(int(sys.argv[1])):
    fwd, lat = (0.15, 0.0, -0.15)[n], -0.10              # 조작 로봇(오른쪽) 쪽으로 0.10 m
    req = EntityFactory()
    req.sdf = box_sdf(f'box_{n + 1:03d}', 0.10, 0.3, '0.79 0.64 0.42', driven=False)
    req.pose.position.x = x + fwd * math.cos(yaw) - lat * math.sin(yaw)
    req.pose.position.y = y + fwd * math.sin(yaw) + lat * math.cos(yaw)
    req.pose.position.z = z + 0.224 + 0.01 + 0.15 + 0.01 + 0.05 + 0.005
    node.request('/world/tandem_warehouse/create', req, EntityFactory, Boolean, 3000)
    time.sleep(0.5)
print(f'[준비] 적재함에 상자 {sys.argv[1]}개를 만들어 두었다')
EOF
sleep 3
RESULT=0
for n in $(seq 1 "$COUNT"); do
  BOX=$(printf "box_%03d" "$n")
  echo "[시연] $n/$COUNT: $BOX 를 적재함에서 선반으로"
  $(ts_sec control_injector) python3 scripts/check_unload.py robot_1 robot_2 "$BOX" --slot $((n - 1)) --shelf $((n - 1)) || RESULT=1
done
echo "[시연] 마지막 확인: 모든 상자가 선반의 놓은 자리에 그대로 있는지"
for n in $(seq 1 "$COUNT"); do
  $(ts_sec control_injector) python3 scripts/check_unload.py robot_1 robot_2 "$(printf "box_%03d" "$n")" --slot $((n - 1)) --shelf $((n - 1)) --verify
  [ $? = 0 ] || RESULT=1
done
echo "[시연] 끝 ($([ $RESULT = 0 ] && echo 전부 통과 || echo 실패 있음)). 시뮬레이션을 종료한다(띄워 두려면 TS_KEEP_SIM=1)."
if [ -n "$TS_KEEP_SIM" ]; then wait $SIM; else bash scripts/sim_stop.sh | tail -1; fi
exit $RESULT
