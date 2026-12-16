#!/usr/bin/env python3
"""Agent 동시 추론의 부하 측정(docs/agent.md "4대로 넓히는 조건"의 6, 설계 13.2절 P5).

운영을 돌리는 동안 함께 띄워 두고, 끝낼 때(SIGINT·SIGTERM) 요약을 JSON 한 개로 쓴다.
  추론    Agent마다 추론 상태(/fleet/agent/<id>/reasoning_state)를 받아, 0.1초마다 REASONING인 Agent 수를 센다
          → 동시 추론 수의 분포와 최대, Agent별 추론 횟수와 걸린 시간(벽시계 초), 버린 출력 수
  센서    로봇마다 2D 라이다(/<robot>/sensors/lidar2d_0/scan)를 받아
          → 시뮬레이션 시각 기준 주기(Hz), 받은 순간의 시뮬레이션 시각과 측정 시각의 차(나이, 시뮬레이션 초), 벽시계 최대 공백
RTF는 scripts/rtf_probe.py, 제어 주기 초과는 Nav2 기록(scripts/demo_p6.sh F가 센다)으로 따로 본다.
사용: agent_load_probe.py <결과 JSON> --robots robot_1 ... --agents agent_central agent_robot_1 ...
"""
import argparse
import json
import signal
import statistics
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from ts_interfaces.msg import AgentReasoningState

STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pct(values, q):
    if not values:
        return None
    values = sorted(values)
    return round(values[min(len(values) - 1, int(q * len(values)))], 4)


class Probe(Node):
    def __init__(self, robots, agents):
        super().__init__('agent_load_probe')
        self.lock = threading.Lock()
        self.sim = None
        self.state = {a: AgentReasoningState.DISABLED for a in agents}
        self.agent = {a: dict(reasonings=0, latencies=[], discarded=0, model='') for a in agents}
        self.concurrent = {}                     # 동시 추론 수 → 표본 수
        self.scan = {r: dict(n=0, sim0=None, sim1=None, ages=[], wall=None, max_gap=0.0) for r in robots}
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        for a in agents:
            self.create_subscription(AgentReasoningState, f'/fleet/agent/{a}/reasoning_state',
                                     lambda m, a=a: self.on_state(a, m), STATE)
        for r in robots:
            self.create_subscription(LaserScan, f'/{r}/sensors/lidar2d_0/scan', lambda m, r=r: self.on_scan(r, m),
                                     qos_profile_sensor_data)
        self.create_timer(0.1, self.sample)

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_state(self, agent, msg):
        with self.lock:
            a, before = self.agent[agent], self.state[agent]
            if msg.state == AgentReasoningState.REASONING and before != AgentReasoningState.REASONING:
                a['reasonings'] += 1
            if before == AgentReasoningState.REASONING and msg.state != AgentReasoningState.REASONING:
                a['latencies'].append(round(float(msg.last_latency_s), 3))
            a['discarded'], a['model'] = int(msg.outputs_discarded), msg.model_id
            self.state[agent] = msg.state

    def on_scan(self, robot, msg):
        now, stamp = time.monotonic(), msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            s = self.scan[robot]
            s['n'] += 1
            s['sim0'] = stamp if s['sim0'] is None else s['sim0']
            s['sim1'] = stamp
            if self.sim is not None:
                s['ages'].append(self.sim - stamp)
            if s['wall'] is not None:
                s['max_gap'] = max(s['max_gap'], now - s['wall'])
            s['wall'] = now

    def sample(self):
        with self.lock:
            n = sum(1 for v in self.state.values() if v == AgentReasoningState.REASONING)
            self.concurrent[n] = self.concurrent.get(n, 0) + 1

    def summary(self):
        with self.lock:
            total = sum(self.concurrent.values()) or 1
            scans = {}
            for r, s in self.scan.items():
                span = (s['sim1'] - s['sim0']) if s['n'] > 1 else 0.0
                scans[r] = dict(messages=s['n'], hz_sim=round((s['n'] - 1) / span, 2) if span > 0 else None,
                                age_p50=pct(s['ages'], 0.5), age_p95=pct(s['ages'], 0.95), age_max=pct(s['ages'], 1.0),
                                max_wall_gap_s=round(s['max_gap'], 3))
            agents = {a: dict(model=v['model'], reasonings=v['reasonings'], discarded=v['discarded'],
                              latency_median=round(statistics.median(v['latencies']), 3) if v['latencies'] else None,
                              latency_max=max(v['latencies']) if v['latencies'] else None)
                      for a, v in self.agent.items()}
            return dict(concurrent_max=max((k for k, v in self.concurrent.items() if v), default=0),
                        concurrent_share={str(k): round(v / total, 4) for k, v in sorted(self.concurrent.items())},
                        samples=total, agents=agents, scans=scans)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--robots', nargs='+', default=['robot_1', 'robot_2', 'robot_3', 'robot_4'])
    ap.add_argument('--agents', nargs='+', default=['agent_central', 'agent_robot_1', 'agent_robot_2', 'agent_robot_3',
                                                    'agent_robot_4'])
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Probe(args.robots, args.agents)

    def finish(*_):
        with open(args.out, 'w', encoding='utf-8') as f:
            json.dump(node.summary(), f, ensure_ascii=False, indent=1)
        sys.exit(0)

    signal.signal(signal.SIGTERM, finish)
    signal.signal(signal.SIGINT, finish)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
