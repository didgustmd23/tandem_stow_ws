@echo off
rem Isaac Sim에 창고와 로봇(한 대 또는 여러 대)을 띄우고 ROS 2(도메인 78)로 센서·관절을 낸다(isaac/run_robot.py).
rem 그 위의 주행·조작 계층은 WSL에서 isaac/nav_isaac.sh, isaac/manip_isaac.sh 로, 입고 장치는 isaac/inbound_isaac.py 로 붙인다.
rem 사용: run_robot.bat [run_robot.py 인자...]   예: run_robot.bat --no-odom-tf --pose=-8.53,-1.6,3.1416 --box=-9.38,-1.6,0.56 --duration 300
rem   음수로 시작하는 값은 반드시 = 로 붙여 쓴다(--pose -8.53 처럼 띄우면 옵션으로 읽혀 실패한다)
rem   로봇은 환경 변수 TS_ROBOTS(공백으로 구분, 예: "robot_1 robot_2"), 없으면 TS_ROBOT(기본 robot_1).
rem   --pose는 로봇 순서대로 되풀이한다(빼면 배치 파일의 home). 기록은 robot_<로봇들>.log (Windows 코드 페이지)
rem Isaac은 약 9 GB를 쓴다(로봇이 늘면 더). 가제보와 함께 띄우지 않고, Isaac도 둘을 겹쳐 띄우지 않는다.
setlocal EnableDelayedExpansion
cd /d %~dp0
call "%~dp0ts_paths.bat"
if "%TS_ROBOTS%"=="" (if "%TS_ROBOT%"=="" (set TS_ROBOTS=robot_1) else (set TS_ROBOTS=%TS_ROBOT%))
tasklist /FI "IMAGENAME eq kit.exe" | "%SystemRoot%\System32\find.exe" /I "kit.exe" >nul && (echo [run_robot] Isaac kit.exe 가 이미 돌고 있습니다. 끈 뒤 다시 실행하세요 & exit /b 1)
set ROBOT_ARGS=
for %%r in (%TS_ROBOTS%) do (
  if not exist "%~dp0robot\%%r\usd\%%r\%%r.usda" (echo [run_robot] %%r 로봇 USD가 없습니다. import_robot.bat %%r 를 먼저 실행하세요 & exit /b 1)
  set ROBOT_ARGS=!ROBOT_ARGS! --robot "%~dp0robot\%%r\usd\%%r\%%r.usda" --ns %%r
)
if not exist "%~dp0usd\tandem_warehouse.usd" (echo [run_robot] 창고 USD가 없습니다. build_world.bat 을 먼저 실행하세요 & exit /b 1)
copy /y "%TS_WS%\isaac\run_robot.py" "%~dp0run_robot.py" >nul
rem 배치 파일(로봇 시작 자세 home 등). run_robot.py가 옆에서 읽는다
copy /y "%TS_WS%\worlds\tandem_warehouse.layout.yaml" "%~dp0layout.yaml" >nul
rem 통신 설정: WSL 주소가 재시작마다 바뀔 수 있어 매번 WSL에서 받아 만든다. Windows Cyclone은 file:// 주소를 못 열어 C:/ 경로로 준다
wsl.exe -d %TS_DISTRO% -- bash "%TS_WS_LINUX%/isaac/windows/win_cyclone.sh" > "%~dp0cyclone_win.xml"
set CYCLONEDDS_URI=%~dp0cyclone_win.xml
set CYCLONEDDS_URI=%CYCLONEDDS_URI:\=/%
set ROS_DOMAIN_ID=78
set ROS_DISTRO=jazzy
set RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
rem Isaac 안의 ROS 2 브리지는 이 폴더가 PATH에 있어야 rcutils.dll 을 찾는다
set PATH=%PATH%;%ISAAC_ROOT%\exts\isaacsim.ros2.core\jazzy\lib
set TAG=%TS_ROBOTS: =_%
echo [run_robot] %TS_ROBOTS% 기동, 기록 robot_%TAG%.log
call "%ISAAC_ROOT%\python.bat" "%~dp0run_robot.py" --world "%~dp0usd\tandem_warehouse.usd" ^
  %ROBOT_ARGS% --render "%~dp0render_robot" %* > "%~dp0robot_%TAG%.log" 2>&1
