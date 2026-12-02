#!/bin/bash
# Fleet 기본 부하 비교(설계 13.2절 P2): 같은 월드·설정에서 로봇 1대·2대·4대를 띄워 대기 부하를 재고,
# 4대가 모두 대기한 상태에서 한 대씩 주행시켜 명령 분리와 정지 요청부터 실제 정지까지의 시간을 잰다.
# 위치 추정·Nav2·조작·Agent는 띄우지 않는다(센서·제어기·상태 발행·구동 게이트까지가 "활성"의 기본).
# 사용: scripts/fleet_load.sh [대수 목록=1 2 4] [--idle 초=60]
#   대수 1 = robot_1(조작), 2 = robot_1·robot_2(조작·운송), 4 = robot_1~robot_4(조작 2·운송 2)
# 결과: log/fleet_load_<대수>.json(측정값), log/fleet_load.md(요약 표). 회차마다 월드 파일 sha256·렌더러·메모리를 함께 남긴다.
# 메모리 감시(mem_guard.sh)가 남은 메모리가 1.5 GB 아래로 떨어지면 시뮬레이션을 끝낸다.
source "$(dirname "$0")/env.sh"
cd "$TS_WS"; mkdir -p log
SETS=(); IDLE=60
while [ $# -gt 0 ]; do
  case "$1" in --idle) IDLE=$2; shift ;; *) SETS+=("$1") ;; esac; shift
done
[ ${#SETS[@]} -eq 0 ] && SETS=(1 2 4)
WORLD_SHA=$(sha256sum worlds/tandem_warehouse.sdf | cut -c1-16)
: > log/fleet_load.md
echo "| 대수 | 로봇(역할) | RTF | 남은 메모리(MB) | 가제보 서버(MB) | 부하 평균(1분) | 로봇당 오도메트리·라이다·카메라(Hz) | 구동 상태 끊김 | 정지까지(초) | 다른 로봇 최대 각속도 |" >> log/fleet_load.md
echo "|---|---|---|---|---|---|---|---|---|---|" >> log/fleet_load.md
role_of() { grep -q "^manipulators:" "robots/$1/robot.yaml" && echo 조작 || echo 운송; }
for N in "${SETS[@]}"; do
  case $N in 1) ROB=(robot_1) ;; 2) ROB=(robot_1 robot_2) ;; 4) ROB=(robot_1 robot_2 robot_3 robot_4) ;; *) echo "대수는 1·2·4"; exit 1 ;; esac
  bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 3
  BASE_MB=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
  echo "[부하] ${N}대 시작: ${ROB[*]} (시작 전 남은 메모리 ${BASE_MB} MB)"
  bash scripts/sim_fleet.sh --headless --no-feed "${ROB[@]}" > "log/fleet_sim_$N.log" 2>&1 &
  bash scripts/mem_guard.sh &
  ok=0
  for i in $(seq 1 80); do
    ok=1
    for r in "${ROB[@]}"; do
      want=2; [ "$(role_of "$r")" = 조작 ] && want=4
      [ "$(grep -a -c "$r\..*Configured and activated" "log/fleet_sim_$N.log")" -ge $want ] || ok=0
    done
    [ $ok = 1 ] && break
    grep -a -q "spawner.*process has died" "log/fleet_sim_$N.log" && break
    sleep 3
  done
  if [ $ok != 1 ]; then echo "[부하] ${N}대: 제어기가 다 켜지지 않았다(log/fleet_sim_$N.log)"; bash scripts/sim_stop.sh >/dev/null 2>&1; continue; fi
  for r in "${ROB[@]}"; do
    [ "$(role_of "$r")" = 조작 ] || continue
    timeout 30 $(ts_sec control_injector) ros2 action send_goal "/$r/arm_0_joint_trajectory_controller/follow_joint_trajectory" control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [arm_0_shoulder_pan_joint, arm_0_shoulder_lift_joint, arm_0_elbow_joint, arm_0_wrist_1_joint, arm_0_wrist_2_joint, arm_0_wrist_3_joint], points: [{positions: [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0], time_from_start: {sec: 4}}]}}" >/dev/null 2>&1
  done
  sleep 20                                       # 생성 직후의 일시 부하가 가라앉기를 기다린다
  $(ts_sec control_injector) python3 scripts/fleet_probe.py --robots "${ROB[@]}" --idle "$IDLE" --drive > "log/fleet_load_$N.json.tmp" 2> "log/fleet_probe_$N.err" &
  PROBE=$!
  sleep $((IDLE / 2 + 5))                        # 대기 측정의 중간에 자원을 잰다
  AVAIL=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
  GZ=$(pgrep -f "^gz sim" | xargs -r ps -o rss= -p | awk '{s += $1} END {print int(s / 1024)}')
  LOAD=$(cut -d' ' -f1 /proc/loadavg)
  TOP=$(ps -eo pcpu,args --sort=-pcpu | sed -n 2,9p | awk '{printf "%s%% %s; ", $1, $2}' | cut -c1-400)
  wait $PROBE
  python3 - "$N" "$AVAIL" "$GZ" "$LOAD" "$BASE_MB" "$WORLD_SHA" "$TOP" <<'EOF'
import json, os, sys
n, avail, gz, load, base, sha, top = sys.argv[1:]
d = json.loads(open(f'log/fleet_load_{n}.json.tmp').read().strip().splitlines()[-1])
d.update(available_mb=int(avail), gz_server_mb=int(gz or 0), loadavg_1m=float(load), available_before_mb=int(base),
         world_sha256_16=sha, renderer=f"{os.environ.get('GALLIUM_DRIVER')}/{os.environ.get('MESA_D3D12_DEFAULT_ADAPTER_NAME')}",
         top_cpu=top)
json.dump(d, open(f'log/fleet_load_{n}.json', 'w'), ensure_ascii=False, indent=1)
os.remove(f'log/fleet_load_{n}.json.tmp')
roles = {r: ('조작' if 'manipulators:' in open(f'robots/{r}/robot.yaml').read().split('\nsensors:')[0] else '운송') for r in d['robots']}
rates = d['idle']['rates']
hz = ' / '.join(f"{r[-1]}: {rates[r].get('odom', 0):.0f}·{rates[r].get('lidar', 0):.0f}·{rates[r].get('camera_0', 0):.1f}" for r in d['robots'])
stops = ', '.join(f"{x['robot'][-1]}: {x['stop_s']}" for x in d.get('drive', []))
other = max([v for x in d.get('drive', []) for v in x['other_max_yaw_rate'].values()] or [0])
gaps = sum(d['idle']['actuation_gaps'].values())
line = (f"| {n} | {', '.join(f'{r}({roles[r]})' for r in d['robots'])} | {d['idle']['rtf']} | {avail} | {gz} | {load} | {hz} | {gaps} | {stops} | {other:.3f} |")
open('log/fleet_load.md', 'a').write(line + '\n')
print(line)
EOF
  bash scripts/sim_stop.sh >/dev/null 2>&1
  for i in $(seq 1 20); do [ "$(pgrep -fc '[g]z sim|[c]ontroller_manager')" = 0 ] && break; sleep 3; done
done
echo; cat log/fleet_load.md
