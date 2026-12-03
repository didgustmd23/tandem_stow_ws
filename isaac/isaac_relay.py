#!/usr/bin/env python3
"""Isaac Sim(Windows)과 WSL 노드 사이의 토픽 중계.

왜(시험용, 기본 끔): WSL은 NAT 뒤라 Isaac은 WSL의 구독 프로세스마다 같은 메시지를 따로 보낸다. 이 중계가 Isaac 도메인
(기본 78)에서 토픽마다 한 번만 받고 WSL 내부 도메인(기본 79)에 다시 내므로, Isaac의 송신 부담이 WSL 노드 수와 상관없게 된다.
결과(2026-12-03, docs/experiments.md 5.7절): 배속은 오르지 않았다(2대 0.56 → 0.54, 4대 운송 그대로). 4대 운송이 느린 까닭은
송신이 아니라 같은 PC의 CPU를 WSL과 나눠 쓰는 간섭이었고, 이 중계 자체도 코어 약 0.33개를 쓴다. 기능은 2대 운송으로 확인했다.

방향(그래프를 2초마다 다시 보고 새 토픽을 붙인다):
  Isaac → WSL: Isaac 도메인에 이 중계가 아닌 발행자가 있는 토픽
  WSL → Isaac: Isaac 도메인에 구독자가 있고, Isaac 도메인에는 발행자가 없으며, WSL 도메인에 발행자가 있는 토픽
  같은 토픽을 두 방향으로 잇지 않으므로 메시지가 되돌아 돌지 않는다.
메시지는 직렬화된 바이트 그대로 옮기고(풀지 않음), QoS는 원래 발행자의 신뢰성·지속성을 따른다.
서비스·액션은 옮기지 않는다(Isaac 쪽은 토픽만 쓴다, isaac/run_robot.py).

사용: isaac/isaac_relay.py [--isaac-domain 78] [--wsl-domain 79]   (isaac/ops_isaac.sh가 TS_ISAAC_RELAY=1이면 띄운다)
"""
import argparse
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

NODE = 'isaac_relay'
SKIP = ('/rosout', '/parameter_events')


def make_node(domain, name):
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=domain)
    node = rclpy.create_node(name, context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    return node


def others(infos):
    return [i for i in infos if i.node_name != NODE]


def qos_of(infos):
    """원래 끝점들의 QoS를 따른다: 하나라도 신뢰성(RELIABLE)·지속(TRANSIENT_LOCAL)이면 그쪽으로."""
    rel = ReliabilityPolicy.RELIABLE if any(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE for i in infos) \
        else ReliabilityPolicy.BEST_EFFORT
    dur = DurabilityPolicy.TRANSIENT_LOCAL if any(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                                                  for i in infos) else DurabilityPolicy.VOLATILE
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=rel, durability=dur)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--isaac-domain', type=int, default=78)
    ap.add_argument('--wsl-domain', type=int, default=79)
    ap.add_argument('--period', type=float, default=2.0, help='그래프를 다시 보는 간격(초)')
    args = ap.parse_args()
    isaac = make_node(args.isaac_domain, NODE)
    wsl = make_node(args.wsl_domain, NODE)
    links = {}                       # 토픽 → (방향, 구독, 발행, [개수])
    log = isaac.get_logger()
    log.info(f'중계 시작: Isaac 도메인 {args.isaac_domain} ↔ WSL 도메인 {args.wsl_domain}')

    def link(topic, tname, src, dst, qos_src, qos_dst, way):
        T = get_message(tname)
        pub = dst.create_publisher(T, topic, qos_dst)
        n = [0]

        def fwd(raw):
            pub.publish(raw)
            n[0] += 1
        sub = src.create_subscription(T, topic, fwd, qos_src, raw=True)
        links[topic] = (way, sub, pub, n)
        log.info(f'{way} {topic} [{tname}]')

    last_report = time.time()
    while rclpy.ok(context=isaac.context):
        for topic, types in isaac.get_topic_names_and_types():
            if topic in links or topic in SKIP or topic.endswith('/rosout'):
                continue
            ipub = others(isaac.get_publishers_info_by_topic(topic))
            if ipub:
                q = qos_of(ipub)
                link(topic, types[0], isaac, wsl, q, q, 'Isaac→WSL')
                continue
            isub = others(isaac.get_subscriptions_info_by_topic(topic))
            wpub = others(wsl.get_publishers_info_by_topic(topic))
            if isub and wpub:
                link(topic, types[0], wsl, isaac, qos_of(wpub), qos_of(isub), 'WSL→Isaac')
        if time.time() - last_report > 60:
            last_report = time.time()
            tot = {}
            for way, _, _, n in links.values():
                tot[way] = tot.get(way, 0) + n[0]
            log.info(f'중계 토픽 {len(links)}개, 지금까지 옮긴 메시지 {tot}')
        time.sleep(args.period)


if __name__ == '__main__':
    main()
