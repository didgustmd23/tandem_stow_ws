#!/bin/bash
# Isaac Sim(Windows)용 작업 폴더를 만든다. WSL에서 실행한다.
#   1) Windows 실행 파일(*.bat)과 경로 설정(ts_paths.bat)을 작업 폴더에 둔다
#   2) 로봇 URDF를 xacro로 펼치고, 메시를 작업 폴더로 복사하고, package:// · file:// 경로를 Windows 절대 경로로 바꾼다
#      (Isaac은 Windows에서 돌아 WSL의 ROS 패키지 경로를 읽지 못한다)
# 그다음 Windows에서 import_robot.bat → build_world.bat → run_robot.bat 순서로 쓴다(isaac/windows/README.md).
#
# 사용: isaac/windows/setup.sh [robot_id=robot_1] [Windows 작업 폴더(기본 %LOCALAPPDATA%\tandem_stow_isaac)]
# 작업 폴더는 저장소 밖이다(메시·USD가 수백 MB). cmd는 \\wsl.localhost 같은 UNC 경로를 현재 폴더로 쓰지 못해
# 실행 파일과 Isaac 쪽 파이썬 스크립트를 Windows 폴더에 복사해 돌린다.
set -e
ROBOT=${1:-robot_1}
WS=$(cd "$(dirname "$0")/../.." && pwd)
DISTRO=${WSL_DISTRO_NAME:?WSL 안에서 실행해야 합니다}

if [ -n "$2" ]; then
  WIN_DIR=$2
else
  WIN_DIR="$(cd /mnt/c && cmd.exe /c 'echo %LOCALAPPDATA%' 2>/dev/null | tr -d '\r')\\tandem_stow_isaac"
fi
DIR=$(wslpath -u "$WIN_DIR")
WIN_DIR=$(wslpath -m "$DIR")            # C:/... 형태(Isaac·Cyclone 모두 이 형태를 읽는다)
mkdir -p "$DIR"

# 1) 실행 파일과 경로 설정
cp "$WS"/isaac/windows/*.bat "$DIR"/
WS_UNC="\\\\wsl.localhost\\$DISTRO$(echo "$WS" | tr '/' '\\')"
cat > "$DIR/ts_paths.bat" <<EOF
@rem isaac/windows/setup.sh가 만든다. 손으로 고치지 말고 setup.sh를 다시 돌린다
set TS_WS=$WS_UNC
set TS_WS_LINUX=$WS
set TS_DISTRO=$DISTRO
if "%ISAAC_ROOT%"=="" set ISAAC_ROOT=C:\\isaacsim
EOF
# cmd는 bat을 시스템 코드 페이지(한국어 Windows는 cp949)로, CRLF 줄로 읽는다. 저장소의 UTF-8·LF 그대로면
# 한글 안내문이 깨지고 줄이 엉켜 명령으로 읽힐 수 있어 바꿔 둔다. 다른 코드 페이지면 TS_WIN_CODEPAGE로 준다
for f in "$DIR"/*.bat; do
  iconv -f utf-8 -t "${TS_WIN_CODEPAGE:-cp949}" "$f" | sed 's/\r$//; s/$/\r/' > "$f.tmp" && mv "$f.tmp" "$f"
done

# 2) 로봇 URDF와 메시
source "$WS/scripts/env.sh" >/dev/null 2>&1 || true
mkdir -p "$DIR/robot/$ROBOT"
xacro "$WS/robots/$ROBOT/robot.urdf.xacro" > "$DIR/robot/$ROBOT/$ROBOT.xacro.urdf"
python3 "$WS/isaac/windows/prep_urdf.py" "$DIR/robot/$ROBOT/$ROBOT.xacro.urdf" "$DIR/robot/$ROBOT/$ROBOT.urdf" \
  "$DIR/robot/meshes" "$WIN_DIR/robot/meshes"
echo "[setup] 작업 폴더 $WIN_DIR"
echo "[setup] 다음(Windows): $WIN_DIR\\import_robot.bat $ROBOT, build_world.bat, run_robot.bat"
