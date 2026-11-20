#!/bin/bash
# 이 프로젝트의 공통 실행 환경. 다른 스크립트가 source 해서 쓴다.
source /opt/ros/jazzy/setup.bash
# 다른 ROS·가제보 실행과 섞이지 않도록 전용 도메인·파티션을 쓴다.
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export GZ_PARTITION=${GZ_PARTITION:-tandem_stow}
# WSL2는 기본이 CPU 소프트웨어 렌더링(llvmpipe)이라 창고 월드가 실시간의 6% 속도로 돈다.
# Mesa의 D3D12 드라이버를 지정해 NVIDIA GPU로 렌더링한다.
export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}
export TS_WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# 이 작업공간에서 빌드한 패키지(colcon build)를 불러온다
[ -f "$TS_WS/install/setup.bash" ] && source "$TS_WS/install/setup.bash"
