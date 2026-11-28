"""프로세스 사이의 통신이 맺어졌는지 짧게 점검한다(운송 시연 전체를 돌리지 않고).

운송 시연이 가끔 처음부터 실패하는데(robot_1이 출발하지 못함), 기록마다 모양이 달랐다: Nav2가 목표를 받지
못함, 목표는 받았는데 수락 응답이 돌아오지 않음, 제어 노드만 map 좌표 변환을 끝까지 받지 못함. 모두 두
프로세스 사이의 메시지가 통째로 닿지 않은 것이다. 이 점검은 그 셋을 직접 본다.

사용: python3 scripts/check_comm.py [--goals 3]   (scripts/pick_setup.sh --drive 로 띄운 뒤)
  1. 로봇마다 대기 위치로 주행 목표를 goals번 보낸다(이미 그 자리라 곧 끝난다). 수락 응답과 결과가 오는지 본다
  2. Nav2 기록(log/nav_<robot>.log)에서 제어 노드의 "map 없음" 오류가 지금도 나는지 본다
결과: 첫 줄부터 한 줄씩, 끝에 'COMM_OK' 또는 'COMM_FAIL <이유들>'. 반환값 0 = 정상.
"""
import argparse
import math
import os
import re
import sys
import time

import rclpy
import yaml
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STAMP = re.compile(r'\[(\d+\.\d+)\]')


def homes():
    layout = yaml.safe_load(open(os.path.join(WS, 'worlds/tandem_warehouse.layout.yaml')))
    out = {}
    for team in layout['teams'].values():
        out.update(team['home'])
    return out


def recent_map_errors(robot, window_s=10.0):
    """Nav2 기록 끝 window_s초 안에 제어 노드(지역 비용 지도)가 'map 없음'을 낸 횟수."""
    path = os.path.join(WS, 'log', f'nav_{robot}.log')
    try:
        lines = open(path, encoding='utf-8', errors='replace').read().splitlines()
    except OSError:
        return -1
    stamps = [float(m.group(1)) for line in lines for m in [STAMP.search(line)] if m]
    if not stamps:
        return -1
    last = max(stamps)
    return sum(1 for line in lines if 'local_costmap' in line and '"map"' in line and 'does not exist' in line
               and (m := STAMP.search(line)) and float(m.group(1)) > last - window_s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--goals', type=int, default=3)
    ap.add_argument('--robots', default='robot_1,robot_2')
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('check_comm')
    problems = []
    home = homes()
    for robot in a.robots.split(','):
        client = ActionClient(node, NavigateToPose, f'/{robot}/navigate_to_pose')
        if not client.wait_for_server(timeout_sec=20.0):
            print(f'[{robot}] 주행 액션 서버가 보이지 않는다')
            problems.append(f'{robot}:no_server')
            continue
        x, y, yaw = home[robot]
        for k in range(a.goals):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            started = time.time()
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
            if not sent.done():
                print(f'[{robot}] 목표 {k + 1}: 수락 응답 없음(10초)')
                problems.append(f'{robot}:no_goal_response')
                continue
            handle = sent.result()
            if not handle.accepted:
                print(f'[{robot}] 목표 {k + 1}: 거절')
                problems.append(f'{robot}:rejected')
                continue
            done = handle.get_result_async()
            rclpy.spin_until_future_complete(node, done, timeout_sec=40.0)
            if not done.done():
                print(f'[{robot}] 목표 {k + 1}: 결과 없음(40초)')
                problems.append(f'{robot}:no_result')
                rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=5.0)
                continue
            status = done.result().status
            ok = status == 4                       # GoalStatus.STATUS_SUCCEEDED
            print(f'[{robot}] 목표 {k + 1}: {"성공" if ok else f"실패(상태 {status})"}, {time.time() - started:.1f}초')
            if not ok:
                problems.append(f'{robot}:goal_failed')
        errors = recent_map_errors(robot)
        print(f'[{robot}] 최근 10초의 제어 노드 map 없음 오류: {errors}건')
        if errors > 0:
            problems.append(f'{robot}:controller_no_map_tf')
    node.destroy_node()
    rclpy.shutdown()
    print('COMM_OK' if not problems else 'COMM_FAIL ' + ' '.join(sorted(set(problems))))
    return 0 if not problems else 1


if __name__ == '__main__':
    sys.exit(main())
