#!/usr/bin/env python3
"""인증 점검(scripts/check_auth.py)이 따로 띄우는 작은 프로세스. 보안 설정(환경 변수)은 띄우는 쪽이 정한다.

  python3 scripts/auth_probe.py pub <Agent ID> <경로의 로봇 Agent ID> <제안 ID>   # 그 경로로 제안을 3초 동안 6번 낸다
  python3 scripts/auth_probe.py sub <토픽> <초>                                   # FleetSnapshot을 듣고 받은 수를 찍는다
종료 코드: 발행자·구독자를 만들지 못하면(권한 없음 등) 3, 그 밖 0.
"""
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ts_interfaces.msg import AgentProposal, FleetSnapshot

EVENT = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main(argv):
    try:
        rclpy.init()
    except Exception as e:                       # 서명이 맞지 않는 권한·만료 등으로 참여자를 만들지 못했다
        print(f'INIT_FAILED {type(e).__name__}: {e}', flush=True)
        return 3
    try:
        node = rclpy.create_node('auth_probe')
    except Exception as e:
        print(f'NODE_FAILED {type(e).__name__}: {e}', flush=True)
        return 3
    code = 0
    try:
        if argv[0] == 'pub':
            sender, path_agent, proposal_id = argv[1], argv[2], argv[3]
            try:
                pub = node.create_publisher(AgentProposal, f'/fleet/agent/{path_agent}/proposal', EVENT)
            except Exception as e:
                print(f'PUB_FAILED {type(e).__name__}: {e}', flush=True)
                return 3
            msg = AgentProposal(sender_agent_id=sender, agent_session_id='auth-check', agent_receive_generation=1,
                                proposal_id=proposal_id, schema_version=1, action=AgentProposal.NO_ACTION, team_id='team_1',
                                target_robot_id=path_agent.replace('agent_', ''), reason_code='NOTHING_TO_DO')
            time.sleep(1.5)                      # 디스커버리
            for _ in range(6):
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.5)
            print('PUBLISHED', flush=True)
        elif argv[0] == 'sub':
            got = []
            try:
                node.create_subscription(FleetSnapshot, argv[1], got.append, STATE)
            except Exception as e:
                print(f'SUB_FAILED {type(e).__name__}: {e}', flush=True)
                return 3
            end = time.time() + float(argv[2])
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
            print(f'RECEIVED {len(got)}', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
