@echo off
rem Isaac Sim에 창고와 로봇 한 대를 띄우고 ROS 2(도메인 78)로 센서·관절을 낸다(isaac/run_robot.py).
rem 그 위의 주행·조작 계층은 WSL에서 isaac/nav_isaac.sh, isaac/manip_isaac.sh 로 붙인다.
rem 사용: run_robot.bat [run_robot.py 인자...]   예: run_robot.bat --no-odom-tf --pose=-8.53,-1.6,3.1416 --box=-9.38,-1.6,0.56 --duration 300
rem   음수로 시작하는 값은 반드시 = 로 붙여 쓴다(--pose -8.53 처럼 띄우면 옵션으로 읽혀 실패한다)
rem   로봇은 환경 변수 TS_ROBOT(기본 robot_1). 기록은 robot_<id>.log (Windows 코드 페이지)
rem Isaac은 약 9 GB를 쓴다. 가제보와 함께 띄우지 않고, Isaac도 둘을 겹쳐 띄우지 않는다.
setlocal
cd /d %~dp0
call "%~dp0ts_paths.bat"
if "%TS_ROBOT%"=="" set TS_ROBOT=robot_1
tasklist /FI "IMAGENAME eq kit.exe" | "%SystemRoot%\System32\find.exe" /I "kit.exe" >nul && (echo [run_robot] Isaac kit.exe 가 이미 돌고 있습니다. 끈 뒤 다시 실행하세요 & exit /b 1)
if not exist "%~dp0robot\%TS_ROBOT%\usd\%TS_ROBOT%\%TS_ROBOT%.usda" (echo [run_robot] 로봇 USD가 없습니다. import_robot.bat %TS_ROBOT% 를 먼저 실행하세요 & exit /b 1)
if not exist "%~dp0usd\tandem_warehouse.usd" (echo [run_robot] 창고 USD가 없습니다. build_world.bat 을 먼저 실행하세요 & exit /b 1)
copy /y "%TS_WS%\isaac\run_robot.py" "%~dp0run_robot.py" >nul
rem 통신 설정: WSL 주소가 재시작마다 바뀔 수 있어 매번 WSL에서 받아 만든다. Windows Cyclone은 file:// 주소를 못 열어 C:/ 경로로 준다
wsl.exe -d %TS_DISTRO% -- bash "%TS_WS_LINUX%/isaac/windows/win_cyclone.sh" > "%~dp0cyclone_win.xml"
set CYCLONEDDS_URI=%~dp0cyclone_win.xml
set CYCLONEDDS_URI=%CYCLONEDDS_URI:\=/%
set ROS_DOMAIN_ID=78
set ROS_DISTRO=jazzy
set RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
rem Isaac 안의 ROS 2 브리지는 이 폴더가 PATH에 있어야 rcutils.dll 을 찾는다
set PATH=%PATH%;%ISAAC_ROOT%\exts\isaacsim.ros2.core\jazzy\lib
echo [run_robot] %TS_ROBOT% 기동, 기록 robot_%TS_ROBOT%.log
call "%ISAAC_ROOT%\python.bat" "%~dp0run_robot.py" --world "%~dp0usd\tandem_warehouse.usd" ^
  --robot "%~dp0robot\%TS_ROBOT%\usd\%TS_ROBOT%\%TS_ROBOT%.usda" --ns %TS_ROBOT% --render "%~dp0render_robot" %* > "%~dp0robot_%TS_ROBOT%.log" 2>&1
