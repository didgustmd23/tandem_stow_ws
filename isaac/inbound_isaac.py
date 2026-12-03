#!/usr/bin/env python3
"""Isaac Sim용 입고 장치(scripts/inbound_feeder.py의 Isaac판, WSL에서 돈다).

가제보 입고 장치와 같은 노드 이름(/inbound_scanner)과 같은 출력을 낸다. 작업 관리는 둘을 구별하지 않는다.
  냄    /inbound/receipts (ts_interfaces/ReceiptEvent, transient local): 상자가 작업대에 놓이면
        /inbound/<도크>/occupied (std_msgs/Bool, 1초마다): 작업대 집기 위치 반경 0.35 m 안에 상자가 있는가
  Isaac /isaac/spawn_box (geometry_msgs/PoseStamped, frame_id = 상자 이름)로 놓기를 요청하고,
        /isaac/boxes (std_msgs/String, JSON)로 놓인 상자 위치를 받는다(isaac/run_robot.py --feeder N)
가제보판과 다른 점: 컨베이어를 흉내 내지 않고 작업대가 비면 집기 위치에 바로 놓는다(벨트 위 줄 서기 없음). 놓을 수 있는
상자 수는 Isaac을 띄울 때 정한 --feeder N개다.

사용: python3 isaac/inbound_isaac.py [--interval 4] [--max N] [--only team_1] [--wait 초] [--yaw MIN MAX] [--seed N]
환경: isaac/isaac_env.sh 를 먼저 source 한다(도메인 78).
"""
import argparse
import json
import math
import os
import random
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from ts_interfaces.msg import ReceiptEvent

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TABLE_RADIUS = 0.35   # 집기 위치에서 이 반경 안에 상자가 있으면 작업대가 차 있다고 본다(가제보판과 같다)
BOX_SIZE = 0.10


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--interval', type=float, default=4.0, help='작업대가 빈 뒤 다음 상자를 놓기까지(초)')
    ap.add_argument('--max', type=int, default=0, help='놓을 상자 수 상한(0이면 Isaac에 준비된 만큼)')
    ap.add_argument('--start', type=int, default=0, help='상자 번호의 시작(이 값 다음부터)')
    ap.add_argument('--only', default='', help='이 그룹(team_1 등)의 도크로만 보낸다')
    ap.add_argument('--wait', type=float, default=0.0, help='첫 상자를 이 초만큼 늦게 놓는다(그동안 작업대 점유만 낸다)')
    ap.add_argument('--yaw', type=float, nargs=2, default=None, metavar=('MIN', 'MAX'),
                    help='작업대에 놓을 때 상자를 이 범위(도)에서 무작위로 돌려 놓는다')
    ap.add_argument('--seed', type=int, default=None)
    args = ap.parse_args()

    layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
    z = layout['table_top_z'] + BOX_SIZE / 2 + 0.003
    docks = {team: dict(name=t['dock'], pick=(layout['pick_x'], t['dock_y']))
             for team, t in layout['teams'].items() if not args.only or team == args.only}
    rng = random.Random(args.seed)

    rclpy.init()
    node = rclpy.create_node('inbound_scanner')
    receipt_pub = node.create_publisher(ReceiptEvent, '/inbound/receipts', QoSProfile(
        depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    # 작업대 점유: 실물이라면 작업대의 물체 감지 센서가 낼 값이다(토픽 이름은 task_manager.station_topic과 같다)
    occ_pubs = {team: node.create_publisher(Bool, f'/inbound/{d["name"].lower().replace("-", "_")}/occupied', 10)
                for team, d in docks.items()}
    spawn_pub = node.create_publisher(PoseStamped, '/isaac/spawn_box', 10)
    st = {'boxes': {}, 't': 0.0}
    node.create_subscription(String, '/isaac/boxes',
                             lambda m: st.update(boxes=json.loads(m.data).get('boxes', {}), t=time.time()), 10)

    def occupied(team):
        px, py = docks[team]['pick']
        return any(math.hypot(b[0] - px, b[1] - py) < TABLE_RADIUS and b[2] > 0.3 for b in st['boxes'].values())

    count, pending = args.start, {}          # pending: 놓기를 요청했고 아직 작업대에서 보지 못한 상자 → (팀, 요청 시각)
    empty_since = {team: None for team in docks}
    start_at = time.time() + args.wait
    next_occ = 0.0
    order = 0
    teams = list(docks)
    print(f'[입고] Isaac 입고 장치: 도크 {[d["name"] for d in docks.values()]}, 간격 {args.interval}초, '
          f'상한 {args.max or "Isaac 준비 수"}', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.time()
            fresh = now - st['t'] < 3.0             # Isaac의 상자 위치가 끊기면 점유도 판정하지 않는다
            if fresh and now >= next_occ:
                next_occ = now + 1.0
                for team, pub in occ_pubs.items():
                    pub.publish(Bool(data=occupied(team)))
            # 요청한 상자가 작업대에 보이면 입고 사건
            for name, (team, t_req) in list(pending.items()):
                b = st['boxes'].get(name)
                d = docks[team]
                if b and math.hypot(b[0] - d['pick'][0], b[1] - d['pick'][1]) < TABLE_RADIUS:
                    ev = ReceiptEvent(receipt_event_id=f'{d["name"]}-{int(name[4:]):04d}-{int(time.time())}',
                                      object_id=name, station_id=d['name'])
                    ev.stamp = node.get_clock().now().to_msg()
                    receipt_pub.publish(ev)
                    print(f'[입고] {name} → {d["name"]} 작업대 도착', flush=True)
                    del pending[name]
                elif now - t_req > 10.0:
                    print(f'[입고] {name}: Isaac이 놓지 않았다(준비된 상자가 모자라거나 요청이 닿지 않음) — 그만 기다린다',
                          flush=True)
                    del pending[name]
            if not fresh or now < start_at or (args.max and count - args.start >= args.max):
                continue
            for k in range(len(teams)):              # 도크를 번갈아 가며, 작업대가 빈 곳에 놓는다
                team = teams[(order + k) % len(teams)]
                if occupied(team) or any(t == team for t, _ in pending.values()):
                    empty_since[team] = None
                    continue
                if empty_since[team] is None:
                    empty_since[team] = now
                if now - empty_since[team] < args.interval:
                    continue
                count += 1
                name = f'box_{count:03d}'
                yaw = math.radians(rng.uniform(*args.yaw)) if args.yaw else 0.0
                m = PoseStamped()
                m.header.frame_id = name
                m.pose.position.x, m.pose.position.y, m.pose.position.z = docks[team]['pick'][0], docks[team]['pick'][1], z
                m.pose.orientation.w, m.pose.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
                spawn_pub.publish(m)
                pending[name] = (team, now)
                empty_since[team] = None
                order = (order + k + 1) % len(teams)
                print(f'[입고] {name} 놓기 요청 → {docks[team]["name"]}'
                      + (f' (돌려 놓음 {math.degrees(yaw):.1f}도)' if args.yaw else ''), flush=True)
                break
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl+C·종료 신호
        pass
    print('[입고] 종료', flush=True)


if __name__ == '__main__':
    main()
