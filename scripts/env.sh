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
export TS_WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# 이 작업공간에서 빌드한 패키지(colcon build)를 불러온다
[ -f "$TS_WS/install/setup.bash" ] && source "$TS_WS/install/setup.bash"
