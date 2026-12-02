#!/usr/bin/env python3
"""운영자 사후 조치 도구: 사람이 원인을 확인·정리한 뒤 작업 관리에 해제를 요청한다(/fleet/post_action/release).
작업 관리가 실제 상태를 대조해 조건이 맞는 것만 푼다. 맞지 않으면 무엇이 막는지 돌려준다(docs/holds.md의 6절).

사용:
  python3 scripts/post_action.py list                                  # 풀 수 있는 대상(실패 사건, 막힌 통로, 전체 정지, 고장 로봇)
  python3 scripts/post_action.py failure fail-0001 "적재함 비움 확인"   # 실패 사건의 격리(로봇·물체·입고 지점)
  python3 scripts/post_action.py corridor C-01 "장애물 치움 확인"       # 막힌 통로(BLOCKED_UNKNOWN) → FREE
  python3 scripts/post_action.py safe-stop "현장 확인"                 # 전체 정지 해제
  python3 scripts/post_action.py robot robot_2 "실행기 다시 띄움 확인"  # 고장 로봇 → 예비
사유는 필수다(기록 파일과 실패 사건의 사후 조치 칸에 남는다). 종료 코드: 하나라도 풀었으면 0, 아니면 1.
"""
import sys
import time
import uuid

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ts_interfaces.msg import CorridorStateList, FailureEventList, FleetRobotList, OperationMode
from ts_interfaces.srv import PostActionRelease

KINDS = {'failure': PostActionRelease.Request.KIND_FAILURE_EVENT, 'corridor': PostActionRelease.Request.KIND_CORRIDOR,
         'safe-stop': PostActionRelease.Request.KIND_SAFE_STOP, 'robot': PostActionRelease.Request.KIND_ROBOT_FAULT}


def latched(node, typ, topic, wait=3.0):
    got = []
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(typ, topic, got.append, qos)
    end = time.time() + wait
    while not got and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    drain = time.time() + 0.8                         # 남아 있던 이력이 차례로 온다: 다 받은 뒤 마지막 값을 쓴다
    while got and time.time() < drain:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    return got[-1] if got else None


def show(node):
    fails = latched(node, FailureEventList, '/fleet/failures/history')
    print('실패 사건:')
    for e in (fails.events if fails else []):
        print(f'  {e.failure_event_id} {e.cause_code} 팀 {e.team_id or "-"} 로봇 {",".join(e.robot_ids) or "-"} '
              f'물체 {",".join(e.object_ids) or "-"} 입고 지점 {e.station_id or "-"}')
        if e.post_action:
            print(f'      사후 조치: {e.post_action}')
    corr = latched(node, CorridorStateList, '/fleet/corridors')
    blocked = [c.corridor_id for c in (corr.corridors if corr else []) if c.state == c.STATE_BLOCKED_UNKNOWN]
    print('막힌 통로:', ', '.join(blocked) or '없음')
    mode = latched(node, OperationMode, '/fleet/mode')
    print('전체 정지:', (mode.safe_stop_reason or '예') if mode and mode.system_state == mode.SYSTEM_SAFE_STOP else '아님')
    fleet = latched(node, FleetRobotList, '/fleet/robots')
    faults = [r.robot_id for r in (fleet.robots if fleet else []) if r.availability == 'FAULT']
    print('고장 로봇:', ', '.join(faults) or '없음')


def main():
    args = sys.argv[1:]
    if not args or args[0] not in ('list', *KINDS):
        print(__doc__)
        return 2
    rclpy.init()
    node = rclpy.create_node('post_action_cli')
    try:
        if args[0] == 'list':
            show(node)
            return 0
        if args[0] == 'safe-stop':
            target, reason = '', ' '.join(args[1:])
        else:
            if len(args) < 3:
                print(__doc__)
                return 2
            target, reason = args[1], ' '.join(args[2:])
        cli = node.create_client(PostActionRelease, '/fleet/post_action/release')
        if not cli.wait_for_service(timeout_sec=10.0):
            print('작업 관리의 사후 조치 서비스가 없다(/fleet/post_action/release)')
            return 1
        req = PostActionRelease.Request(request_id=f'post-{uuid.uuid4().hex[:8]}', kind=KINDS[args[0]],
                                        target_id=target, reason=reason)
        future = cli.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        res = future.result()
        if res is None:
            print('응답이 없다(30초)')
            return 1
        print(f'[{req.request_id}] {"풀었다" if res.accepted else "풀지 않았다"}: {res.message}')
        for item in res.released:
            print(f'  해제: {item}')
        for item in res.blockers:
            print(f'  남김: {item}')
        return 0 if res.accepted else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
