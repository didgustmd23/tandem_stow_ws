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
# 이 작업공간에서 빌드한 패키지(colcon build)를 불러온다
[ -f "$TS_WS/install/setup.bash" ] && source "$TS_WS/install/setup.bash"
# 프로젝트 전용 가상환경(scripts/setup_venv.sh)에 넣은 파이썬 패키지(xgboost 등)를 노드가 찾게 한다.
# 시스템 파이썬에는 설치하지 않는다. 가상환경이 없으면 그 패키지를 쓰는 기능은 기존 방식으로 돌아간다.
for TS_SITE in "$TS_WS"/.venv/lib/python3*/site-packages; do
  [ -d "$TS_SITE" ] && export PYTHONPATH="$TS_SITE${PYTHONPATH:+:$PYTHONPATH}"
done
