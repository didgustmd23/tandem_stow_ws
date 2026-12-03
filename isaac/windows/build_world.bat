@echo off
rem 창고 장면 USD를 짓는다(isaac/build_warehouse.py). 결과: usd\tandem_warehouse.usd
rem 충돌 형상은 scripts/make_world.py가 낸 worlds/tandem_warehouse.parts.json을 그대로 쓴다(가제보와 좌표가 같다).
rem 관제 화면 장면(JSON)과 지도용 GLB는 작업 폴더에 쓴다. 저장소의 worlds\ 를 바꾸려면 TS_UPDATE_SCENE=1 로 실행한다
rem (그 뒤 지도도 WSL에서 python3 isaac/make_map.py 로 다시 만든다).
rem 사용: build_world.bat [build_warehouse.py 추가 인자, 예: --render render --no-assets]
setlocal
cd /d %~dp0
call "%~dp0ts_paths.bat"
tasklist /FI "IMAGENAME eq kit.exe" | "%SystemRoot%\System32\find.exe" /I "kit.exe" >nul && (echo [build_world] Isaac kit.exe 가 이미 돌고 있습니다. 끈 뒤 다시 실행하세요 & exit /b 1)
copy /y "%TS_WS%\isaac\build_warehouse.py" "%~dp0build_warehouse.py" >nul
copy /y "%TS_WS%\isaac\scene_glb.py" "%~dp0scene_glb.py" >nul
copy /y "%TS_WS%\worlds\tandem_warehouse.parts.json" "%~dp0parts.json" >nul
set SCENE_DIR=%~dp0
if "%TS_UPDATE_SCENE%"=="1" set SCENE_DIR=%TS_WS%\worlds\
if not exist "%~dp0usd" mkdir "%~dp0usd"
call "%ISAAC_ROOT%\python.bat" "%~dp0build_warehouse.py" --parts "%~dp0parts.json" --out "%~dp0usd\tandem_warehouse.usd" ^
  --scene-out "%SCENE_DIR%tandem_warehouse.isaac_scene.json" --glb-out "%SCENE_DIR%tandem_warehouse.isaac_scene.glb" %* > "%~dp0build.log" 2>&1
if exist "%~dp0usd\tandem_warehouse.usd" (echo [build_world] 완료: usd\tandem_warehouse.usd) else (echo [build_world] 실패: build.log 를 보세요 & exit /b 1)
