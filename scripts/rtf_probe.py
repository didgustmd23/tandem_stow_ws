#!/usr/bin/env python3
"""실시간 배율(RTF) 기록: /clock을 받아 10초(벽시계)마다 그 구간의 RTF를 한 줄씩 쓴다. 끝낼 때(SIGINT·SIGTERM) 전체 평균을 쓴다.

사용: python3 scripts/rtf_probe.py <기록 파일>
줄 형식: 벽시계 초, 구간 RTF, 누적 시뮬레이션 초. 시간 감시(/fleet/time_validity)의 판정과 따로, 설정을 바꾼 전후를 견주는 데 쓴다.
"""
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

out = open(sys.argv[1], 'w', buffering=1)
out.write('# 벽시계초 구간RTF 시뮬레이션초\n')
rclpy.init()
node = Node('rtf_probe')
state = dict(sim=None, sim0=None, wall0=None, last_sim=None, last_wall=None)


def on_clock(msg):
    state['sim'] = msg.clock.sec + msg.clock.nanosec * 1e-9


node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)


def tick():
    now, sim = time.time(), state['sim']
    if sim is None:
        return
    if state['sim0'] is None:
        state.update(sim0=sim, wall0=now, last_sim=sim, last_wall=now)
        return
    rtf = (sim - state['last_sim']) / max(now - state['last_wall'], 1e-6)
    out.write(f'{now - state["wall0"]:.0f} {rtf:.3f} {sim - state["sim0"]:.1f}\n')
    state.update(last_sim=sim, last_wall=now)


def finish(*_):
    if state['sim0'] is not None and state['sim'] is not None:
        wall = time.time() - state['wall0']
        out.write(f'# 전체: 벽시계 {wall:.0f}초, 시뮬레이션 {state["sim"] - state["sim0"]:.1f}초, '
                  f'평균 RTF {(state["sim"] - state["sim0"]) / max(wall, 1e-6):.3f}\n')
    out.close()
    sys.exit(0)


signal.signal(signal.SIGTERM, finish)
signal.signal(signal.SIGINT, finish)
node.create_timer(10.0, tick)
rclpy.spin(node)
