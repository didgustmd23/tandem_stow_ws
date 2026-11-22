#!/bin/bash
# 로봇 한 대를 Clearpath 가제보 시뮬레이션으로 띄운다.
# 사용: scripts/sim_single.sh [robot_id=robot_1] [world=empty] [headless=true]
# 다른 ROS·가제보 실행과 섞이지 않도록 전용 도메인·파티션을 쓴다.
set -e
ROBOT=${1:-robot_1}; WORLD=${2:-empty}; HEADLESS=${3:-true}
WS=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
export GZ_PARTITION=${GZ_PARTITION:-tandem_stow}
# WSL2는 기본이 CPU 소프트웨어 렌더링(llvmpipe)이라 창고 월드가 실시간의 6% 속도로 돈다.
# Mesa의 D3D12 드라이버를 지정해 GPU로 렌더링한다. 어댑터 기본값(NVIDIA)에 대해서는 scripts/env.sh 참고.
export GALLIUM_DRIVER=${GALLIUM_DRIVER:-d3d12}
export MESA_D3D12_DEFAULT_ADAPTER_NAME=${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}
# 가제보 서버 메모리 누수를 피하는 설정(이유는 scripts/env.sh)
export MESA_EXTENSION_OVERRIDE="${MESA_EXTENSION_OVERRIDE--GL_ARB_multi_draw_indirect -GL_ARB_draw_indirect}"
exec ros2 launch clearpath_gz simulation.launch.py \
  setup_path:="$WS/robots/$ROBOT/" world:="$WORLD" headless:="$HEADLESS"
