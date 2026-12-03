@echo off
rem 로봇 URDF(setup.sh가 만든 robot\<id>\<id>.urdf)를 Isaac USD로 가져온다.
rem 사용: import_robot.bat [robot_id=robot_1]   결과: robot\<id>\usd\<id>\<id>.usda
rem 고정 관절을 합친다(--merge-fixed-joints): 합치지 않으면 질량 없는 링크 때문에 몇 초 안에 NaN으로 발산했다.
rem 대신 센서 프레임이 사라져 run_robot.py가 URDF 사슬로 계산한 위치에 센서를 단다.
setlocal
cd /d %~dp0
call "%~dp0ts_paths.bat"
set ROBOT=%1
if "%ROBOT%"=="" set ROBOT=robot_1
tasklist /FI "IMAGENAME eq kit.exe" | "%SystemRoot%\System32\find.exe" /I "kit.exe" >nul && (echo [import_robot] Isaac kit.exe 가 이미 돌고 있습니다. 끈 뒤 다시 실행하세요 & exit /b 1)
if not exist "%~dp0robot\%ROBOT%\%ROBOT%.urdf" (echo [import_robot] robot\%ROBOT%\%ROBOT%.urdf 가 없습니다. WSL에서 isaac/windows/setup.sh %ROBOT% 를 먼저 실행하세요 & exit /b 1)
rem 같은 폴더에 다시 가져오면 이름 뒤에 _1이 붙는다. 매번 지우고 새로 만든다
if exist "%~dp0robot\%ROBOT%\usd" rmdir /s /q "%~dp0robot\%ROBOT%\usd"
call "%ISAAC_ROOT%\python.bat" "%ISAAC_ROOT%\standalone_examples\api\isaacsim.asset.importer.urdf\urdf_import.py" ^
  --urdf "%~dp0robot\%ROBOT%\%ROBOT%.urdf" --usd-path "%~dp0robot\%ROBOT%\usd" ^
  --merge-fixed-joints --no-fix-base --joint-target-type position --no-merge-mesh > "%~dp0import_%ROBOT%.log" 2>&1
if exist "%~dp0robot\%ROBOT%\usd\%ROBOT%\%ROBOT%.usda" (echo [import_robot] 완료: robot\%ROBOT%\usd\%ROBOT%\%ROBOT%.usda) else (echo [import_robot] 실패: import_%ROBOT%.log 를 보세요 & exit /b 1)
