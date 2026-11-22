#!/bin/bash
# 이 프로젝트의 공통 실행 환경. 다른 스크립트가 source 해서 쓴다.
source /opt/ros/jazzy/setup.bash
# 다른 ROS·가제보 실행과 섞이지 않도록 전용 도메인·파티션을 쓴다.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export GZ_PARTITION=${GZ_PARTITION:-tandem_stow}
# WSL2는 기본이 CPU 소프트웨어 렌더링(llvmpipe)이라 창고 월드가 실시간의 6% 속도로 돈다.
# Mesa의 D3D12 드라이버를 지정해 GPU로 렌더링한다.
# 어댑터는 AMD 내장 GPU를 기본으로 쓴다. NVIDIA(RTX 5080)로 그리면 가제보 서버의 메모리가 라이다를 그릴 때마다
# 새어 로봇 2대 기준 분당 약 170 MB씩 는다(AMD는 약 25 MB). 2026-11-20 측정: 화면 없는 전체 시나리오가 AMD로
# 2회 통과했고 걸린 시간도 NVIDIA와 같았다. 단, RViz2를 같은 내장 GPU에 함께 띄운 1회는 정차에 실패했다.
# NVIDIA로 돌리려면 실행 전에 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA 를 준다.
export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-AMD}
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
