#!/bin/bash
# 이 프로젝트의 공통 실행 환경. 다른 스크립트가 source 해서 쓴다.
source /opt/ros/jazzy/setup.bash
# 다른 ROS·가제보 실행과 섞이지 않도록 전용 도메인·파티션을 쓴다.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export GZ_PARTITION=${GZ_PARTITION:-tandem_stow}
# WSL2는 기본이 CPU 소프트웨어 렌더링(llvmpipe)이라 창고 월드가 실시간의 6% 속도로 돈다.
# Mesa의 D3D12 드라이버를 지정해 GPU로 렌더링한다.
# 어댑터는 NVIDIA(RTX 5080)를 기본으로 쓴다(2026-11-23 에 AMD 에서 되돌림).
# 2026-11-20 에 AMD 내장 GPU 로 바꿨던 이유는 가제보 서버의 메모리 누수였다(로봇 2대 기준 NVIDIA 분당 약 170 MB,
# AMD 약 25 MB). 그 누수는 아래의 MESA_EXTENSION_OVERRIDE 로 두 어댑터 모두 0 이 됐으므로 AMD 를 쓸 이유가 없어졌고,
# 제어 이상 탐지는 NVIDIA 에서만 평가 기준을 통과한다(AMD 는 정상 주행 중 오경보). 단, 아래 설정을 끄면
# NVIDIA 에서는 다시 분당 약 170 MB 씩 샌다.
# AMD 로 돌리려면 실행 전에 MESA_D3D12_DEFAULT_ADAPTER_NAME=AMD 를 준다.
export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}
# 간접 그리기 확장을 숨긴다. 가제보 서버 메모리 누수의 원인을 피하는 설정이다(2026-11-21 확인, docs/nvidia-investigation.md).
# Mesa D3D12 드라이버(25.2.8)는 간접 그리기를 할 때마다 "명령 서명" 객체를 캐시에서 찾지 못하고 새로 만들며 풀지 않는다
# (30초에 조회 9,893회·생성 9,895회). 확장을 숨기면 ogre2 엔진이 간접 그리기를 쓰지 않아 그 경로를 타지 않는다:
# NVIDIA로 로봇 2대를 띄운 상태에서 분당 약 170 MB → 0 MB, 배속과 라이다 값은 그대로였다.
# 부작용: OpenGL 버전이 4.6 → 3.3 으로 내려간다(4.0의 필수 기능을 숨기기 때문). 가제보의 최소 요구가 3.3 이라 동작하며,
# 이 셸에서 띄우는 다른 프로그램(RViz2 등)도 3.3 으로 뜬다.
# 끄려면 실행 전에 MESA_EXTENSION_OVERRIDE= (빈 값)을 준다. Mesa가 이 버그를 고친 버전으로 올라가면 지워도 된다.
export MESA_EXTENSION_OVERRIDE="${MESA_EXTENSION_OVERRIDE--GL_ARB_multi_draw_indirect -GL_ARB_draw_indirect}"
export TS_WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# ROS 통신 계층: Cyclone DDS를 쓴다(2026-11-28, docs/progress.md의 "robot_1이 출발하지 못함").
# 기본(Fast DDS)에서는 프로세스 둘 사이의 연결이 가끔 끝내 맺어지지 않았다: Nav2 관리 노드가 다른 노드의 서비스를
# 찾지 못해 기동이 멈춤, 제어 노드만 map 좌표 변환을 끝까지 받지 못함, 주행 목표의 수락 응답 유실. 기동과 주행
# 목표만 보는 점검(scripts/check_comm.py)을 12번씩 돌려 Fast DDS는 4번(공유 메모리를 꺼도 2번), Cyclone DDS는 0번
# 문제가 났다. 설정 파일은 노드가 많아 참여자 번호가 모자라는 것을 피한다(config/cyclonedds.xml).
# Fast DDS로 돌리려면 실행 전에 RMW_IMPLEMENTATION=rmw_fastrtps_cpp 를 준다.
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
if [ "$RMW_IMPLEMENTATION" = rmw_cyclonedds_cpp ]; then
  export CYCLONEDDS_URI=${CYCLONEDDS_URI:-file://$TS_WS/config/cyclonedds.xml}
fi
# Agent의 로컬 LLM(Ollama) 주소. 주어지면 그대로 쓴다. WSL에서는 Ollama가 Windows에 있으므로 Windows 쪽 주소(기본 게이트웨이,
# 재시작마다 바뀔 수 있다)로, 그 밖(실제 로봇 컴퓨터 등)은 같은 컴퓨터로 본다. Windows 쪽 준비는 docs/agent.md "WSL에서 Windows의 Ollama에 닿는 길"
if [ -z "$TS_OLLAMA_URL" ]; then
  if grep -qi microsoft /proc/version 2>/dev/null; then
    export TS_OLLAMA_URL="http://$(ip route 2>/dev/null | awk '/^default/ {print $3; exit}'):11434"
  else
    export TS_OLLAMA_URL=http://localhost:11434
  fi
fi
# 발신자 인증 1단계(docs/auth-design.md, docs/agent-auth.md): TS_SECURITY=1이면 작업 관리·Agent·관제 중계만 SROS2로 띄운다.
# ROS_SECURITY_*를 셸 전체에 주면 Nav2 등 모든 노드가 enclave를 찾다가 뜨지 못하므로, 보안 노드의 명령 앞에만 TS_SEC_ENV를
# 붙인다(꺼져 있으면 빈 값). 각 노드의 --enclave 인자는 보안이 꺼져 있으면 쓰이지 않는다. 키 저장소: scripts/security_setup.sh
export TS_KEYSTORE=${TS_KEYSTORE:-$HOME/.ros/tandem_stow_keystore}
if [ "${TS_SECURITY:-0}" = 1 ]; then
  export TS_SEC_ENV="env ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_KEYSTORE=$TS_KEYSTORE"
else
  export TS_SEC_ENV=""
fi
# 2단계(제어 평면, docs/control-auth.md): 남의 launch(Gazebo, Clearpath, Nav2, MoveIt)가 띄우는 노드에는 --enclave를 줄 수
# 없으므로 프로세스의 환경으로 enclave를 준다. 그 launch가 띄우는 모든 노드가 같은 enclave가 된다.
#   $(ts_sec gate_robot_1) ros2 run ...     # 보안을 끄면 빈 값
ts_sec() {
  [ "${TS_SECURITY:-0}" = 1 ] && echo "$TS_SEC_ENV ROS_SECURITY_ENCLAVE_OVERRIDE=/tandem_stow/$1"
  return 0
}
# 이 작업공간에서 빌드한 패키지(colcon build)를 불러온다
[ -f "$TS_WS/install/setup.bash" ] && source "$TS_WS/install/setup.bash"
# 프로젝트 전용 가상환경(scripts/setup_venv.sh)에 넣은 파이썬 패키지(xgboost 등)를 노드가 찾게 한다.
# 시스템 파이썬에는 설치하지 않는다. 가상환경이 없으면 그 패키지를 쓰는 기능은 기존 방식으로 돌아간다.
for TS_SITE in "$TS_WS"/.venv/lib/python3*/site-packages; do
  [ -d "$TS_SITE" ] && export PYTHONPATH="$TS_SITE${PYTHONPATH:+:$PYTHONPATH}"
done
