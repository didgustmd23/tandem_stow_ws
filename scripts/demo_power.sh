#!/bin/bash
# 전원 시연: 운송 로봇(robot_2)이 저전력(25%)인 채로 시작한다. 상자가 입고되면 작업 관리가 싣기 전에
# 두 로봇을 대기 위치(충전 자리)에서 90%까지 충전시키고, 그 뒤에 평소처럼 싣고·옮기고·내려놓는다.
# 사용: scripts/demo_power.sh [--headless] [상자 수=2]
# 관제 화면(http://localhost:8765/)의 "로봇" 탭에 잔량과 충전 상태가 나온다.
export TS_BATTERY_robot_2=25.0
export TS_EXPECT="--expect-event charge"
exec bash "$(dirname "$0")/demo_ops.sh" "$@"
