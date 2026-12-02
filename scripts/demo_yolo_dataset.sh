#!/bin/bash
# YOLO 학습 영상 만들기: 창고에 로봇 2대를 띄우고, 촬영용 카메라를 옮겨 가며 찍는다(scripts/make_yolo_dataset.py).
# 사용: scripts/demo_yolo_dataset.sh [--gui] [make_yolo_dataset.py 의 인자...]
#   scripts/demo_yolo_dataset.sh --scenes 500 --views 4 --area west --seed 1          # 학습·검증용
#   scripts/demo_yolo_dataset.sh --scenes 80 --area east --split test --seed 9       # 시험용(다른 구역)
#   결과는 datasets/warehouse/. 끝나면 시뮬레이션을 스스로 종료한다.
#   주행·조작 서버는 띄우지 않는다(로봇은 순간 이동으로 옮긴다). 그래서 집기 시험 환경보다 가볍다.
source "$(dirname "$0")/env.sh"
cd "$TS_WS"; mkdir -p log
MODE=(--headless); PASS=()
for a in "$@"; do case "$a" in --gui) MODE=() ;; *) PASS+=("$a") ;; esac; done
unset TS_POSE_robot_1 TS_POSE_robot_2
OK=0
for TRY in 1 2 3; do
  bash scripts/sim_stop.sh >/dev/null 2>&1; sleep 2
  bash scripts/sim_fleet.sh "${MODE[@]}" --no-feed robot_1 robot_2 > log/yolo_sim.log 2>&1 &
  echo "[영상] 시뮬레이션 시작 대기 (약 1분, 시도 $TRY/3)"
  for i in $(seq 1 50); do
    a=$(grep -a -c "robot_1\..*Configured and activated" log/yolo_sim.log)
    b=$(grep -a -c "robot_2\..*Configured and activated" log/yolo_sim.log)
    [ "$a" -ge 4 ] && [ "$b" -ge 2 ] && { OK=1; break; }
    grep -a -q "spawner.*process has died" log/yolo_sim.log && { echo "[영상] 제어기 시작 프로세스가 죽었다 — 다시 띄운다"; break; }
    sleep 3
  done
  [ $OK = 1 ] && break
done
[ $OK = 1 ] || { echo "[영상] 시뮬레이션 시작 실패 — log/yolo_sim.log 확인"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 1; }
trap 'echo; echo "[영상] 종료 중"; bash scripts/sim_stop.sh >/dev/null 2>&1; exit 0' INT TERM
bash scripts/mem_guard.sh &
sleep 6
echo "[영상] robot_1의 팔을 접는다"
for FOLD in 1 2 3; do
  timeout 30 $(ts_sec control_injector) ros2 action send_goal /robot_1/arm_0_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [arm_0_shoulder_pan_joint, arm_0_shoulder_lift_joint, arm_0_elbow_joint, arm_0_wrist_1_joint, arm_0_wrist_2_joint, arm_0_wrist_3_joint], points: [{positions: [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0], time_from_start: {sec: 4}}]}}" >/dev/null 2>&1 && break
  echo "[영상] 팔 접기 응답이 없어 다시 보낸다 ($FOLD/3)"
done
echo "[영상] 촬영을 시작한다"
python3 scripts/make_yolo_dataset.py "${PASS[@]}"
RESULT=$?
echo "[영상] 끝. 시뮬레이션을 종료한다."
bash scripts/sim_stop.sh | tail -1
exit $RESULT
