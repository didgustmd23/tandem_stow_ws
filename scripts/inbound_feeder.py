#!/usr/bin/env python3
"""입고 상자를 유입 컨베이어 경로로 흘려보내 도크 작업대에 내려놓는다(시뮬레이션 환경 장치).

경로: 건물 밖 서쪽 벨트의 남쪽 끝 → 북쪽으로 → 도크 지선(동쪽으로) → 정지선 → 작업대의 집기 위치.

움직이는 방법: 벨트 자체는 움직이지 않는다. 벨트 위의 상자는 가제보의 속도 제어 플러그인(VelocityControl)을
단 모델로 만들고, 이 스크립트는 속도 명령만 보낸다(출발·꺾임·정지 때). 상자는 가제보가 시뮬레이션 매 단계마다
일정한 속도로 옮기므로 끊기지 않는다. 처음에는 상자 위치를 서비스 요청으로 매번 순간 이동시켰는데,
요청마다 응답을 기다리느라 시뮬레이션이 바쁘면 상자가 멈췄다가 건너뛰었다.

줄 서기: 여러 상자가 간격을 두고 함께 흐른다. 앞 상자와 가까워지면 멈추고, 맨 앞 상자는 작업대 앞
정지선에서 작업대(집기 위치)가 빌 때까지 기다린다. 도크마다 벨트 위에 둘 수 있는 상자 수에 상한이 있다.

작업대에 도착하면: 속도 제어가 붙은 상자(inbox_NNN)를 지우고 같은 자리에 보통 상자(box_NNN)를 만든다.
속도 제어 플러그인은 마지막 명령을 계속 적용해서, 그대로 두면 로봇이 상자를 들어 올릴 수 없기 때문이다.
그 뒤는 물리 엔진과 로봇이 다룬다.

로봇 제어와 무관한 환경 장치라 Python으로 두었고, 가제보 통신 라이브러리를 직접 쓴다.

사용: python3 scripts/inbound_feeder.py [--speed 0.6] [--interval 4] [--max N] [--queue 4] [--only team_1]
                                       [--yaw MIN MAX] [--seed N]
환경: scripts/env.sh 를 먼저 source 한다(GZ_PARTITION).
"""
import argparse
import math
import os
import random
import subprocess
import threading
import time

import yaml
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COLORS = ['0.79 0.64 0.42', '0.85 0.73 0.54', '0.73 0.56 0.37', '0.88 0.79 0.63', '0.18 0.44 0.82', '0.23 0.56 0.88']
GAP = 0.28            # 앞 상자와 이 거리(중심 간, m) 안으로 붙으면 멈춘다
STOP_BEFORE = 1.25    # 정지선: 집기 위치에서 이만큼 앞(롤러 컨베이어의 끝). 작업대가 차 있으면 여기서 기다린다
TABLE_RADIUS = 0.35   # 집기 위치에서 이 반경 안에 상자가 있으면 작업대가 차 있다고 본다


def box_sdf(name, size, mass, color, driven):
    """상자 모델. driven이면 속도 제어 플러그인을 단다(벨트 위 이동용)."""
    i = mass * size * size / 6
    g = f'<geometry><box><size>{size} {size} {size}</size></box></geometry>'
    plugin = ('<plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl"/>'
              if driven else '')
    return (f'<sdf version="1.9"><model name="{name}"><link name="link">'
            f'<inertial><mass>{mass}</mass><inertia><ixx>{i:.6f}</ixx><iyy>{i:.6f}</iyy><izz>{i:.6f}</izz>'
            f'<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            f'<visual name="visual">{g}<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>'
            f'<collision name="collision">{g}<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>'
            f'</surface></collision></link>{plugin}</model></sdf>')


class Feeder:
    def __init__(self, args):
        layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
        self.world = layout['world']
        inb = layout['inbound']
        self.size, self.mass = inb['box_size'], inb['box_mass']
        self.z = inb['belt_top_z'] + self.size / 2 + 0.003
        sx, sy = inb['start']
        # 도크별 경로(꺾이는 지점들)와 정지선까지의 거리
        self.docks = {}
        for team, t in layout['teams'].items():
            if args.only and team != args.only:
                continue
            pts = [(sx, sy), (inb['feed_x'], sy), (inb['feed_x'], t['dock_y']), (layout['pick_x'], t['dock_y'])]
            # 길이가 0인 구간(시작점이 이미 서쪽 벨트 위인 경우)은 뺀다
            path = [p for i, p in enumerate(pts) if i == 0 or math.hypot(p[0] - pts[i - 1][0], p[1] - pts[i - 1][1]) > 1e-6]
            starts = [0.0]                           # 구간별 시작 거리(경로를 따라 잰 누적 길이)
            for (x0, y0), (x1, y1) in zip(path, path[1:]):
                starts.append(starts[-1] + math.hypot(x1 - x0, y1 - y0))
            self.docks[team] = dict(name=t['dock'], pick=(layout['pick_x'], t['dock_y']), path=path, starts=starts,
                                    total=starts[-1], stop=starts[-1] - STOP_BEFORE)
        self.start = (sx, sy)
        self.speed, self.interval, self.max, self.queue = args.speed, args.interval, args.max, args.queue
        self.wait = args.wait
        self.yaw, self.rng = args.yaw, random.Random(args.seed)
        self.node = Node()
        self.poses = {}                 # 모델 이름 -> (x, y, z, 받은 시각): 가제보가 알려 주는 실제 위치
        self.lock = threading.Lock()
        self.node.subscribe(Pose_V, f'/world/{self.world}/dynamic_pose/info', self._on_poses)
        self.moving = []                # 벨트 위 상자: dict(n, name, dock, seg, s, vel, pub, sent, color)
        self.count = self.first = args.start    # 상자 번호는 이 다음부터(이미 있는 상자와 이름이 겹치지 않게)
        # 입고 사건 발행(ROS): 상자가 작업대에 놓이면 작업 관리(ts_operations)에 알린다. 실제 현장이라면 입고 지점의
        # 감지 장치(바코드 리더 등)나 인식 노드가 낼 사건이다. ROS 환경이 없으면 발행 없이 상자만 흘려보낸다.
        self.receipt_pub = None
        try:
            import rclpy
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from ts_interfaces.msg import ReceiptEvent
            rclpy.init()
            self.ros = rclpy.create_node('inbound_scanner')
            self.receipt_type = ReceiptEvent
            self.receipt_pub = self.ros.create_publisher(ReceiptEvent, '/inbound/receipts', QoSProfile(
                depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            # 작업대 점유(1초마다): 실물이라면 작업대의 물체 감지 센서가 낼 값이다. 작업 관리의 사후 조치가 입고 지점 격리를
            # 풀기 전에 "작업대가 비었다"를 확인하는 데 쓴다(토픽 이름은 task_manager.station_topic과 같다)
            from std_msgs.msg import Bool
            self.bool_type = Bool
            self.occupied_pubs = {team: self.ros.create_publisher(
                Bool, f'/inbound/{d["name"].lower().replace("-", "_")}/occupied', 10) for team, d in self.docks.items()}
            self.next_occupied = 0.0
        except Exception as e:          # ROS가 없거나 메시지 패키지를 아직 빌드하지 않았다
            print(f'[유입] 입고 사건을 발행하지 않는다 ({type(e).__name__}: {e})', flush=True)

    def _on_poses(self, msg):
        now = time.time()
        with self.lock:
            for p in msg.pose:
                if p.name.startswith(('box_', 'inbox_')):
                    self.poses[p.name] = (p.position.x, p.position.y, p.position.z, now)

    # 만들기·지우기 요청의 응답은 믿을 수 없다: 실패(또는 응답 없음)로 돌아왔는데 실제로는 처리된 경우를
    # 여러 번 겪었다. 그래서 응답과 별개로 모델이 실제로 있는지를 물어 확인한다.
    # 또 응답을 기다리는 동안에는 이 스크립트가 멈추므로, 요청을 보내기 전에 벨트 위의 상자를 모두 세운다
    # (hold_all). 상자는 마지막 속도 명령대로 계속 움직이기 때문에, 세우지 않으면 정지선·앞 상자를 지나쳐 버린다.
    def _call(self, service, req, req_type):
        ok, rep = self.node.request(f'/world/{self.world}/{service}', req, req_type, Boolean, 2000)
        return ok and rep.data

    def exists(self, name):
        """가제보에 그 이름의 모델이 지금 있는가."""
        try:
            out = subprocess.run(['gz', 'model', '-m', name, '-p'], capture_output=True, text=True, timeout=5).stdout
        except subprocess.TimeoutExpired:
            return None                              # 알 수 없음
        return sum(1 for line in out.splitlines() if line.strip().startswith('[')) >= 2

    def spawn(self, name, x, y, color, driven, yaw=0.0):
        req = EntityFactory()
        req.sdf = box_sdf(name, self.size, self.mass, color, driven)
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, self.z
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        if self._call('create', req, EntityFactory):
            return True
        for _ in range(6):                           # 실패 응답이어도 실제로 생겼는지 확인한다
            if self.exists(name):
                return True
            time.sleep(0.4)
        return False

    def remove(self, name):
        """모델을 지우고 실제로 없어졌는지 확인한다."""
        req = Entity()
        req.name, req.type = name, Entity.MODEL
        for attempt in range(3):
            self._call('remove', req, Entity)
            for _ in range(5):
                if self.exists(name) is False:
                    return True
                time.sleep(0.3)
        return False

    def hold_all(self):
        """벨트 위의 상자를 모두 세운다(응답을 기다려야 하는 요청을 보내기 직전에 부른다)."""
        for m in self.moving:
            self.command(m, 0.0, 0.0, force=True)

    def pose(self, name, max_age=1.0):
        with self.lock:
            p = self.poses.get(name)
        return p[:3] if p and time.time() - p[3] < max_age else None

    def table_busy(self, team):
        """작업대의 집기 위치 근처에 (로봇이 아직 가져가지 않은) 상자가 있으면 True."""
        px, py = self.docks[team]['pick']
        with self.lock:
            return any(name.startswith('box_') and math.hypot(x - px, y - py) < TABLE_RADIUS and z > 0.3
                       for name, (x, y, z, _) in self.poses.items())

    def command(self, m, vx, vy, force=False):
        """속도 명령을 보낸다. 값이 바뀌었을 때와, 놓쳤을 경우를 대비해 0.5초마다 다시 보낸다."""
        now = time.time()
        if not force and m['vel'] == (vx, vy) and now - m['sent'] < 0.5:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y = vx, vy
        m['pub'].publish(msg)
        m['vel'], m['sent'] = (vx, vy), now

    def step(self):
        # 앞선 상자부터 처리한다(뒤 상자가 앞 상자의 이번 상태를 보고 멈출 수 있게)
        for m in sorted(self.moving, key=lambda b: -b['s']):
            dock = self.docks[m['dock']]
            path, starts = dock['path'], dock['starts']
            p = self.pose(m['name'])
            if p is None:
                self.command(m, 0.0, 0.0)            # 위치를 모르는 동안은 세워 둔다
                continue
            (x0, y0), (x1, y1) = path[m['seg']], path[m['seg'] + 1]
            length = starts[m['seg'] + 1] - starts[m['seg']]
            ux, uy = (x1 - x0) / length, (y1 - y0) / length
            along = (p[0] - x0) * ux + (p[1] - y0) * uy
            if along >= length:
                if m['seg'] < len(path) - 2:
                    # 꺾이는 지점: 다음 구간으로 넘긴다. 지나친 몇 cm는 아래의 옆 방향 보정이 바로잡는다
                    # (위치를 고쳐 놓는 요청을 보내지 않으므로 여기서 멈추지 않는다).
                    m['seg'] += 1
                    m['s'] = starts[m['seg']]
                    continue
                self.arrive(m)
                continue
            m['s'] = starts[m['seg']] + max(0.0, along)
            # 멈춰야 하는 경우: 앞 상자에 붙었거나, 정지선에 왔는데 작업대가 차 있거나 앞 상자가 아직 작업대로 가는 중
            blocked = any(o is not m and o['s'] > m['s'] and self.near(o, p) for o in self.moving)
            at_stop_line = m['s'] >= dock['stop'] - 0.01
            if at_stop_line and not m.get('released'):
                ahead = any(o is not m and o['dock'] == m['dock'] and o.get('released') for o in self.moving)
                if not ahead and not self.table_busy(m['dock']):
                    m['released'] = True             # 작업대가 비었다: 집기 위치까지 들어간다
                else:
                    blocked = True
            if blocked:
                self.command(m, 0.0, 0.0)
            else:
                # 구간 중심선에서 옆으로 벗어난 만큼 되돌아오는 속도를 더한다(최대 0.15 m/s, 1 mm 단위로 끊어
                # 명령이 매번 바뀌지 않게 한다)
                cross = round(-(p[0] - x0) * uy + (p[1] - y0) * ux, 3)
                back = max(-0.15, min(0.15, -3.0 * cross))
                self.command(m, round(ux * self.speed - uy * back, 3), round(uy * self.speed + ux * back, 3))

    def near(self, other, p):
        q = self.pose(other['name'], max_age=5.0)
        return q is not None and math.hypot(q[0] - p[0], q[1] - p[1]) < GAP

    def arrive(self, m):
        """집기 위치 도착: 속도 제어 상자를 지우고 같은 자리에 보통 상자를 만든다."""
        dock = self.docks[m['dock']]
        self.hold_all()
        box = f'box_{m["n"]:03d}'
        if not self.remove(m['name']):
            # 지워지지 않았으면 같은 자리에 새 상자를 만들 수 없다(겹쳐서 튕겨 나간다). 다음 주기에 다시 한다.
            print(f'[유입] {m["name"]} 을 지우지 못했다 — 다시 시도한다', flush=True)
            return
        self.moving.remove(m)
        with self.lock:
            self.poses.pop(m['name'], None)
        # --yaw: 작업대에 놓을 때 상자를 돌려 놓는다(벨트 위에서는 돌리지 않는다). 집기 후보 비교 시험용
        yaw = math.radians(self.rng.uniform(*self.yaw)) if self.yaw else 0.0
        if self.spawn(box, dock['pick'][0], dock['pick'][1], m['color'], driven=False, yaw=yaw):
            with self.lock:                          # 위치 알림이 오기 전에도 작업대가 찬 것으로 보이게 한다
                self.poses[box] = (dock['pick'][0], dock['pick'][1], self.z, time.time())
            print(f'[유입] {box} → {dock["name"]} 작업대 도착' + (f' (돌려 놓음 {math.degrees(yaw):.1f}도)' if self.yaw else ''),
                  flush=True)
            if self.receipt_pub is not None:
                event = self.receipt_type(receipt_event_id=f'{dock["name"]}-{m["n"]:04d}-{int(time.time())}',
                                          object_id=box, station_id=dock['name'])
                event.stamp = self.ros.get_clock().now().to_msg()
                self.receipt_pub.publish(event)
        else:
            print(f'[유입] {box} 생성 실패(가제보에 나타나지 않음)', flush=True)

    def try_spawn(self, team):
        if sum(1 for m in self.moving if m['dock'] == team) >= self.queue:
            return False                             # 이 도크로 가는 줄이 가득 찼다
        for m in self.moving:                        # 출발점이 비어 있어야 한다
            p = self.pose(m['name'], max_age=5.0)
            if p is None or math.hypot(p[0] - self.start[0], p[1] - self.start[1]) < GAP + 0.1:
                return False
        self.count += 1
        name, color = f'inbox_{self.count:03d}', random.choice(COLORS)
        self.hold_all()
        if not self.spawn(name, self.start[0], self.start[1], color, driven=True):
            print(f'[유입] {name} 생성 실패(가제보에 나타나지 않음)', flush=True)
            self.count -= 1
            return False
        pub = self.node.advertise(f'/model/{name}/cmd_vel', Twist)
        self.moving.append(dict(n=self.count, name=name, dock=team, seg=0, s=0.0, vel=None, sent=0.0, pub=pub, color=color))
        print(f'[유입] box_{self.count:03d} 투입 → {self.docks[team]["name"]}', flush=True)
        return True

    def table_occupied(self, team, max_age=2.0):
        """작업대 위에 상자가 있는가(최근 max_age초 안에 위치를 본 상자만 센다: 지워진 상자는 위치가 더 오지 않는다)."""
        px, py = self.docks[team]['pick']
        now = time.time()
        with self.lock:
            return any(name.startswith('box_') and math.hypot(x - px, y - py) < TABLE_RADIUS and z > 0.3 and now - t < max_age
                       for name, (x, y, z, t) in self.poses.items())

    def publish_occupied(self):
        """작업대 점유를 1초마다 낸다. 종료 신호로 ROS 문맥이 닫혔으면 False(더 내지 않고 끝낸다)."""
        if self.receipt_pub is None or time.time() < self.next_occupied:
            return True
        if not self.ros.context.ok():
            return False
        self.next_occupied = time.time() + 1.0
        try:
            for team, pub in self.occupied_pubs.items():
                pub.publish(self.bool_type(data=self.table_occupied(team)))
        except Exception:                 # 확인한 뒤에 문맥이 닫힌 경우(종료 신호와 겹침)
            return False
        return True

    def run(self):
        print(f'[유입] 월드 {self.world}, 속도 {self.speed} m/s, 도크 {[d["name"] for d in self.docks.values()]}, '
              f'도크별 줄 상한 {self.queue}', flush=True)
        next_try, order = time.time() + self.wait, 0      # --wait: 첫 상자를 늦게 보낸다(그동안 작업대 점유만 낸다)
        teams = list(self.docks)
        while True:
            now = time.time()
            self.step()
            if not self.publish_occupied():
                print('[유입] 종료 신호를 받았다', flush=True)
                return
            if now >= next_try and (self.max == 0 or self.count - self.first < self.max):
                next_try = now + self.interval
                for k in range(len(teams)):             # 도크를 번갈아 가며, 줄에 자리가 있는 곳으로 보낸다
                    if self.try_spawn(teams[(order + k) % len(teams)]):
                        order = (order + k + 1) % len(teams)
                        break
            time.sleep(0.05)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed', type=float, default=0.6, help='벨트 위 이동 속도(m/s)')
    ap.add_argument('--interval', type=float, default=4.0, help='새 상자 투입을 시도하는 간격(초)')
    ap.add_argument('--max', type=int, default=0, help='투입할 상자 수 상한(0이면 제한 없음)')
    ap.add_argument('--start', type=int, default=0, help='상자 번호의 시작(이 값 다음부터). 시뮬레이션에 이미 상자가 있을 때 쓴다')
    ap.add_argument('--queue', type=int, default=4, help='도크 하나로 가는 벨트 위 상자 수 상한')
    ap.add_argument('--only', default='', help='이 그룹(team_1 등)의 도크로만 보낸다')
    ap.add_argument('--wait', type=float, default=0.0, help='첫 상자를 이 초만큼 늦게 보낸다(그동안 작업대 점유만 낸다)')
    ap.add_argument('--yaw', type=float, nargs=2, default=None, metavar=('MIN', 'MAX'),
                    help='작업대에 놓을 때 상자를 이 범위(도)에서 무작위로 돌려 놓는다. 주지 않으면 돌리지 않는다')
    ap.add_argument('--seed', type=int, default=None, help='--yaw의 무작위 시드(같은 시드면 같은 각도 순서)')
    try:
        Feeder(ap.parse_args()).run()
    except KeyboardInterrupt:
        print('[유입] 중단', flush=True)
