"""관제 화면 중계: ROS의 운영 상태를 브라우저가 읽을 수 있게 내주고, 화면 파일도 함께 제공한다.

브라우저는 ROS 토픽을 직접 받을 수 없다. 이 노드가 필요한 토픽을 구독해 두었다가 HTTP로 내준다.
  GET /            관제 화면(dashboard/index.html)
  GET /api/state   지금 상태(JSON): 작업, 통로, 로봇 위치, 최근 기록, Agent(추론·수신 상태와 계획·제안·결정 기록),
                   보류·실패 사건·운영 모드
  GET /api/layout  현장 배치(JSON): 통로, 도크, 선반 자리 등(worlds/<world>.layout.yaml)
  GET /api/scene   창고 형상(JSON): 가제보에 보이는 상자 전부(worlds/<world>.scene.json)
읽기만 한다. 화면에서 로봇이나 작업을 조작하는 경로는 없다.

로봇 위치: 위치 추정(AMCL)은 로봇이 조금 움직일 때마다만 갱신된다. 화면이 끊겨 보이지 않도록, 마지막
위치 추정 이후의 움직임을 주행 기록(odom)으로 이어 붙인다. 가제보의 실제 위치는 쓰지 않으므로 화면의
로봇 위치에는 위치 추정 오차(도크 앞에서 20 cm 안팎)가 그대로 들어 있다.

외부 패키지(rosbridge 등)를 쓰지 않고 파이썬 기본 HTTP 서버만 쓴다. 인증이 없으므로 개발용이다.
"""
import json
import math
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState

from ts_interfaces.msg import (AgentReasoningState, AgentReceiveState, CorridorState, CorridorStateList, FailureEventList,
                               GroupTask, GroupTaskList, HoldStatus, HoldStatusList, OperationMode)

TASK_STATES = {GroupTask.STATE_QUEUED: 'QUEUED', GroupTask.STATE_ASSIGNED: 'ASSIGNED', GroupTask.STATE_RUNNING: 'RUNNING',
               GroupTask.STATE_COMPLETED: 'COMPLETED', GroupTask.STATE_FAILED: 'FAILED', GroupTask.STATE_CANCELED: 'CANCELED',
               GroupTask.STATE_RETRY_PENDING: 'RETRY_PENDING'}
REASONING_STATES = {AgentReasoningState.DISABLED: 'DISABLED', AgentReasoningState.IDLE: 'IDLE',
                    AgentReasoningState.REASONING: 'REASONING', AgentReasoningState.VALIDATING: 'VALIDATING',
                    AgentReasoningState.ACCEPTED: 'ACCEPTED', AgentReasoningState.REJECTED: 'REJECTED',
                    AgentReasoningState.FALLBACK: 'FALLBACK'}
RECEIVE_STATES = {AgentReceiveState.UNKNOWN: 'UNKNOWN', AgentReceiveState.ACTIVE: 'ACTIVE',
                  AgentReceiveState.QUARANTINED: 'QUARANTINED', AgentReceiveState.RECOVERY_SHADOW: 'RECOVERY_SHADOW'}
HOLD_STATES = {HoldStatus.STATE_HOLD_PENDING: 'HOLD_PENDING', HoldStatus.STATE_HELD: 'HELD', HoldStatus.STATE_RECHECK: 'RECHECK',
               HoldStatus.STATE_RELEASED: 'RELEASED', HoldStatus.STATE_FAILED_ISOLATED: 'FAILED_ISOLATED'}
CORRIDOR_STATES = {CorridorState.STATE_FREE: 'FREE', CorridorState.STATE_RESERVED: 'RESERVED',
                   CorridorState.STATE_OCCUPIED: 'OCCUPIED', CorridorState.STATE_BLOCKED_UNKNOWN: 'BLOCKED_UNKNOWN'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DashboardBridge(Node):
    def __init__(self):
        super().__init__('dashboard_bridge')
        workspace = os.environ.get('TS_WS', os.getcwd())
        self.port = self.declare_parameter('port', 8765).value
        world = self.declare_parameter('world', 'tandem_warehouse').value
        self.web_dir = self.declare_parameter('web_dir', os.path.join(workspace, 'dashboard')).value
        self.ledger_path = self.declare_parameter('ledger', os.path.join(workspace, 'log', 'ops_ledger.jsonl')).value
        self.layout = yaml.safe_load(open(os.path.join(workspace, 'worlds', world + '.layout.yaml')))
        self.scene_path = os.path.join(workspace, 'worlds', world + '.scene.json')
        self.lock = threading.Lock()
        self.tasks, self.corridors = [], []
        self.robots = {}                       # 로봇 -> dict(team, role, home, amcl, odom_at_amcl, odom)
        latched = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pose_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GroupTaskList, '/fleet/tasks', self.on_tasks, latched)
        self.create_subscription(CorridorStateList, '/fleet/corridors', self.on_corridors, latched)
        # Agent: 추론 상태(Agent마다)와 작업 관리의 수신 상태. 계획·제안·결정은 기록 파일에서 읽는다(지난 것도 보이게)
        self.agents, self.receive = {}, {}
        robots = [r for team in self.layout['teams'].values() for r in (team['manipulator'], team['transport'])]
        agent_ids = ['agent_central'] + [f'agent_{r}' for r in robots]
        for agent_id in agent_ids:
            self.create_subscription(AgentReasoningState, f'/fleet/agent/{agent_id}/reasoning_state', self.on_reasoning, latched)
        self.create_subscription(AgentReceiveState, '/fleet/agent/receive_state', self.on_receive, latched)
        # 보류·실패 사건·운영 모드(작업 관리)
        self.holds, self.failures, self.mode = [], [], None
        self.create_subscription(HoldStatusList, '/fleet/holds', self.on_holds, latched)
        self.create_subscription(FailureEventList, '/fleet/failures/history', self.on_failures, latched)
        self.create_subscription(OperationMode, '/fleet/mode', self.on_mode, latched)
        for team_id, team in self.layout['teams'].items():
            for role, robot in (('manipulator', team['manipulator']), ('transport', team['transport'])):
                self.robots[robot] = dict(team=team_id, role=role, home=team['home'][robot], amcl=None, odom_at_amcl=None, odom=None,
                                          battery=None, charging=False)
                self.create_subscription(BatteryState, f'/{robot}/battery_state',
                                         lambda m, r=robot: self.on_battery(r, m), pose_qos)
                self.create_subscription(PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                                         lambda m, r=robot: self.on_amcl(r, m), pose_qos)
                self.create_subscription(Odometry, f'/{robot}/platform/odom/filtered',
                                         lambda m, r=robot: self.on_odom(r, m), qos_profile_sensor_data)
        server = ThreadingHTTPServer(('0.0.0.0', self.port), self.handler())
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.get_logger().info(f'관제 화면: http://localhost:{self.port}/')

    # ── 구독 ────────────────────────────────────────────────────────────
    def on_tasks(self, msg):
        with self.lock:
            self.tasks = [dict(id=t.task_id, object=t.object_id, team=t.team_id, state=TASK_STATES.get(t.state, '?'),
                               step=t.step, source=t.source_location_id, destination=t.destination_location_id,
                               generation=t.assignment_generation, receipt=t.receipt_event_id, message=t.message)
                          for t in msg.tasks]

    def on_corridors(self, msg):
        with self.lock:
            self.corridors = [dict(id=c.corridor_id, state=CORRIDOR_STATES.get(c.state, '?'), owner=c.owner_robot_id,
                                   grant=c.active_grant_id, revision=c.corridor_revision) for c in msg.corridors]

    def on_reasoning(self, msg):
        with self.lock:
            self.agents[msg.sender_agent_id] = dict(state=REASONING_STATES.get(msg.state, '?'), model=msg.model_id,
                                                    latency=round(msg.last_latency_s, 2), plans_sent=msg.plans_sent,
                                                    discarded=msg.outputs_discarded, last_error=msg.last_error)

    def on_receive(self, msg):
        with self.lock:
            self.receive[msg.sender_agent_id] = dict(state=RECEIVE_STATES.get(msg.state, '?'), generation=msg.agent_receive_generation,
                                                     violations=msg.violations, reason=msg.reason_code)

    def on_holds(self, msg):
        with self.lock:
            self.holds = [dict(id=h.hold_id, state=HOLD_STATES.get(h.state, '?'), reason=h.reason_code, source=h.source,
                               team=h.team_id, robots=list(h.robot_ids), tasks=list(h.task_ids), station=h.station_id,
                               detail=h.detail, stop=['UNKNOWN', 'CONFIRMED', 'NOT_CONFIRMED'][min(h.stop_state, 2)],
                               recheck=h.recheck_count, limit=h.recheck_limit, failure=h.failure_event_id) for h in msg.holds]

    def on_failures(self, msg):
        with self.lock:
            self.failures = [dict(id=e.failure_event_id, cause=e.cause_code, hold=e.hold_id, team=e.team_id, tasks=list(e.task_ids),
                                  robots=list(e.robot_ids), station=e.station_id, objects=e.object_states, follow_up=e.follow_up,
                                  post_action=e.post_action, detail=e.detail) for e in msg.events]

    def on_mode(self, msg):
        with self.lock:
            self.mode = dict(agent_mode=msg.agent_mode, safe_stop=msg.system_state == OperationMode.SYSTEM_SAFE_STOP,
                             reason=msg.safe_stop_reason)

    def on_odom(self, robot, msg):
        p = msg.pose.pose
        with self.lock:
            self.robots[robot]['odom'] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_battery(self, robot, msg):
        with self.lock:
            self.robots[robot]['battery'] = round(msg.percentage * 100.0, 1)
            self.robots[robot]['charging'] = msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING

    def on_amcl(self, robot, msg):
        p = msg.pose.pose
        with self.lock:
            r = self.robots[robot]
            r['amcl'] = (p.position.x, p.position.y, yaw_of(p.orientation))
            r['odom_at_amcl'] = r['odom']

    # ── 상태 모으기 ──────────────────────────────────────────────────────
    @staticmethod
    def robot_pose(r):
        """지도 위의 자세: 마지막 위치 추정에 그 뒤의 주행 기록 변화를 이어 붙인다. 위치 추정이 없으면 None."""
        if r['amcl'] is None:
            return None
        ax, ay, ath = r['amcl']
        if r['odom'] is None or r['odom_at_amcl'] is None:
            return ax, ay, ath
        (x0, y0, th0), (x1, y1, th1) = r['odom_at_amcl'], r['odom']
        c, s = math.cos(-th0), math.sin(-th0)
        dx, dy = c * (x1 - x0) - s * (y1 - y0), s * (x1 - x0) + c * (y1 - y0)       # 위치 추정 시점의 차체 기준 이동
        return ax + math.cos(ath) * dx - math.sin(ath) * dy, ay + math.sin(ath) * dx + math.cos(ath) * dy, ath + (th1 - th0)

    def state(self):
        with self.lock:
            robots = []
            for robot_id, r in sorted(self.robots.items()):
                pose = self.robot_pose(r)
                x, y, yaw = pose if pose else r['home']
                robots.append(dict(id=robot_id, team=r['team'], role=r['role'], x=round(x, 3), y=round(y, 3),
                                   yaw=round(yaw, 4), localized=pose is not None, battery=r['battery'], charging=r['charging']))
            tasks, corridors = list(self.tasks), list(self.corridors)
            agents = [dict(id=a, **self.agents.get(a, {}), receive=self.receive.get(a)) for a in sorted(set(self.agents) | set(self.receive))]
            holds, failures, mode = list(self.holds), list(self.failures), self.mode
        events, agent_log = [], []
        try:                                   # 기록 파일: 마지막 80줄, Agent 기록은 전부에서 마지막 60건
            with open(self.ledger_path) as f:
                lines = f.readlines()
            for line in lines:
                if '"kind": "agent_' in line or '"kind": "candidate_preference"' in line or '"kind": "grasp_result"' in line:
                    agent_log.append(json.loads(line))
            events = [json.loads(line) for line in lines[-80:]]
        except (OSError, ValueError):
            pass
        return dict(sim_time=round(self.get_clock().now().nanoseconds / 1e9, 1), tasks=tasks, corridors=corridors,
                    robots=robots, events=events, agents=agents, agent_log=agent_log[-60:], holds=holds, failures=failures,
                    mode=mode)

    # ── HTTP ────────────────────────────────────────────────────────────
    def handler(self):
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):       # 요청마다 로그를 남기지 않는다
                pass

            def send(self, body, content_type, status=200):
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split('?')[0]
                try:
                    if path == '/api/state':
                        return self.send(json.dumps(bridge.state(), ensure_ascii=False).encode(), 'application/json; charset=utf-8')
                    if path == '/api/layout':
                        return self.send(json.dumps(bridge.layout, ensure_ascii=False).encode(), 'application/json; charset=utf-8')
                    if path == '/api/scene':
                        return self.send(open(bridge.scene_path, 'rb').read(), 'application/json')
                    if path in ('/', '/index.html'):
                        return self.send(open(os.path.join(bridge.web_dir, 'index.html'), 'rb').read(), 'text/html; charset=utf-8')
                    self.send(b'not found', 'text/plain', 404)
                except (OSError, BrokenPipeError) as e:
                    try:
                        self.send(str(e).encode(), 'text/plain; charset=utf-8', 500)
                    except OSError:
                        pass

        return Handler


def main():
    rclpy.init()
    node = DashboardBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
