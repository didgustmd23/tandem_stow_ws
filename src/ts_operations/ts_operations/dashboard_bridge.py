"""관제 화면 중계: ROS의 운영 상태를 브라우저가 읽을 수 있게 내주고, 화면 파일도 함께 제공한다.

브라우저는 ROS 토픽을 직접 받을 수 없다. 이 노드가 필요한 토픽을 구독해 두었다가 HTTP로 내준다.
  GET /            관제 화면(dashboard/index.html)
  GET /api/state   지금 상태(JSON): 작업, 통로, 로봇 위치, 최근 기록, Agent(추론·수신 상태와 계획·제안·결정 기록),
                   보류·실패 사건·운영 모드, 로봇별 주행 예정 경로(Nav2)
  GET /api/motion  움직임만(JSON, 화면이 20 Hz로 읽는다): 로봇 자세와 조작 로봇 팔·집게의 부품 자세, 보낸 시각
  GET /api/layout  현장 배치(JSON): 통로, 도크, 선반 자리 등(worlds/<world>.layout.yaml)
  GET /api/scene   창고 형상(JSON): 가제보에 보이는 상자 전부(worlds/<world>.scene.json)
화면에서 바꿀 수 있는 것은 통로 가중치(폐쇄 포함) 하나다:
  POST /api/corridor_weight  {"corridor_id", "weight", "reason"} → 작업 관리의 /fleet/corridors/set_weight로 넘긴다.
  이 PC(localhost)에서 온 요청만 받고, 사유가 없으면 받지 않는다. 로그인은 없다(혼자 쓰는 개발용, 매개변수 control:=false로 끈다).
로봇이나 작업을 직접 조작하는 경로는 없다.

로봇 위치: 위치 추정(AMCL)은 로봇이 조금 움직일 때마다만 갱신된다. 화면이 끊겨 보이지 않도록, 마지막
위치 추정 이후의 움직임을 주행 기록(odom)으로 이어 붙인다. 새 위치 추정이 오면 그 보정만큼 자세가 튀므로,
보정을 0.5초에 걸쳐 나눠 반영한다(1 m 넘는 보정은 재위치로 보고 바로 반영한다). 가제보의 실제 위치는 쓰지 않으므로 화면의
로봇 위치에는 위치 추정 오차(도크 앞에서 20 cm 안팎)가 그대로 들어 있다.

팔·집게: 로봇의 TF(/<로봇>/tf, tf_static)에서 팔 관절과 집게 손가락 프레임의 자세를 차체 바닥(base_footprint)
기준으로 읽어 내준다. 화면은 이 자세대로 UR5e·Robotiq 2F-140을 그린다(실제 관절 상태와 같은 모양).
예정 경로: Nav2 전역 계획(/<로봇>/plan, map 좌표). 주행 중에는 계속 다시 계획되므로, 3초 넘게 새 계획이 없으면
주행이 끝난 것으로 보고 내주지 않는다. 정밀 정차(DockAtPose)는 경로를 내지 않는다.

외부 패키지(rosbridge 등)를 쓰지 않고 파이썬 기본 HTTP 서버만 쓴다. 인증이 없으므로 개발용이다.
"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from ts_interfaces.srv import SetCorridorWeight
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


# 화면이 그리는 조작 로봇의 부품(Clearpath가 붙인 접두사 arm_0_). 모두 base_footprint 기준 자세로 내준다
ARM_FRAMES = ['arm_0_base_link', 'arm_0_shoulder_link', 'arm_0_upper_arm_link', 'arm_0_forearm_link', 'arm_0_wrist_1_link',
              'arm_0_wrist_2_link', 'arm_0_wrist_3_link', 'arm_0_tool0'] + [
    f'arm_0_gripper_{side}_{part}' for side in ('left', 'right')
    for part in ('outer_knuckle', 'outer_finger', 'inner_knuckle', 'inner_finger', 'inner_finger_pad')]
PLAN_STALE_S = 3.0          # 이보다 오래 새 계획이 없으면 주행이 끝난 것으로 본다
PLAN_STEP_M = 0.10          # 경로 점을 이 간격으로 솎는다
CORRECTION_S = 0.5          # 위치 추정 보정을 나눠 반영하는 시간
CORRECTION_MAX_M = 1.0      # 이보다 큰 보정은 재위치로 보고 바로 반영한다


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
                                          battery=None, charging=False, correction=None)
                self.create_subscription(BatteryState, f'/{robot}/battery_state',
                                         lambda m, r=robot: self.on_battery(r, m), pose_qos)
                self.create_subscription(PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                                         lambda m, r=robot: self.on_amcl(r, m), pose_qos)
                self.create_subscription(Odometry, f'/{robot}/platform/odom/filtered',
                                         lambda m, r=robot: self.on_odom(r, m), qos_profile_sensor_data)
        # 조작 로봇의 TF(팔·집게 자세)와 모든 로봇의 주행 예정 경로
        self.tf = {}
        self.plans = {}                        # 로봇 -> (받은 벽시계 시각, [[x, y], ...])
        tf_static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot, r in self.robots.items():
            self.create_subscription(Path, f'/{robot}/plan', lambda m, rb=robot: self.on_plan(rb, m), 1)
            if r['role'] != 'manipulator':
                continue
            self.tf[robot] = Buffer()
            self.create_subscription(TFMessage, f'/{robot}/tf', lambda m, rb=robot: self.on_tf(rb, m, False), 100)
            self.create_subscription(TFMessage, f'/{robot}/tf_static', lambda m, rb=robot: self.on_tf(rb, m, True), tf_static_qos)
        # 화면에서 통로 가중치를 바꾸는 창구(작업 관리 서비스로 넘긴다)
        self.control = bool(self.declare_parameter('control', True).value)
        self.weight_client = self.create_client(SetCorridorWeight, '/fleet/corridors/set_weight')
        self.request_count = 0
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
                                   grant=c.active_grant_id, revision=c.corridor_revision, weight=round(c.weight, 1),
                                   closed=c.closed) for c in msg.corridors]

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

    def on_tf(self, robot, msg, static):
        buf = self.tf[robot]
        for tr in msg.transforms:
            if static:
                buf.set_transform_static(tr, 'dashboard')
            else:
                buf.set_transform(tr, 'dashboard')

    def on_plan(self, robot, msg):
        points, last = [], None
        for ps in msg.poses:
            x, y = ps.pose.position.x, ps.pose.position.y
            if last is None or math.hypot(x - last[0], y - last[1]) >= PLAN_STEP_M:
                points.append([round(x, 3), round(y, 3)])
                last = (x, y)
        if msg.poses:
            end = msg.poses[-1].pose.position
            points.append([round(end.x, 3), round(end.y, 3)])
        with self.lock:
            self.plans[robot] = (time.monotonic(), points)

    def arm_pose(self, robot):
        """팔·집게 부품의 자세 {프레임: [x, y, z, qx, qy, qz, qw]}. 하나라도 못 구하면 None(화면은 접은 자세로 그린다)."""
        buf, out = self.tf[robot], {}
        for frame in ARM_FRAMES:
            try:
                tr = buf.lookup_transform('base_footprint', frame, rclpy.time.Time())
            except Exception:              # 아직 TF를 못 받았거나 끊겼다
                return None
            p, q = tr.transform.translation, tr.transform.rotation
            out[frame.replace('arm_0_', '')] = [round(v, 4) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)]
        return out

    def on_amcl(self, robot, msg):
        p = msg.pose.pose
        with self.lock:
            r = self.robots[robot]
            before = self.robot_pose(r)
            r['amcl'] = (p.position.x, p.position.y, yaw_of(p.orientation))
            r['odom_at_amcl'] = r['odom']
            after = self.robot_pose(r)
            r['correction'] = None
            if before is not None and math.hypot(before[0] - after[0], before[1] - after[1]) < CORRECTION_MAX_M:
                dth = math.atan2(math.sin(before[2] - after[2]), math.cos(before[2] - after[2]))
                r['correction'] = (before[0] - after[0], before[1] - after[1], dth, time.monotonic())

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

    def shown_pose(self, r):
        """화면에 보일 자세: 위치 추정 보정을 CORRECTION_S에 걸쳐 나눠 반영한다."""
        pose = self.robot_pose(r)
        if pose is None or r['correction'] is None:
            return pose
        dx, dy, dth, at = r['correction']
        k = max(0.0, 1.0 - (time.monotonic() - at) / CORRECTION_S)
        return pose[0] + dx * k, pose[1] + dy * k, pose[2] + dth * k

    def motion(self):
        with self.lock:
            robots = []
            for robot_id, r in sorted(self.robots.items()):
                pose = self.shown_pose(r)
                x, y, yaw = pose if pose else r['home']
                robots.append(dict(id=robot_id, x=round(x, 4), y=round(y, 4), yaw=round(yaw, 4), localized=pose is not None))
        arms = {r: a for r in self.tf if (a := self.arm_pose(r)) is not None}
        return dict(t=round(time.time(), 4), robots=robots, arms=arms)

    def set_corridor_weight(self, body):
        """화면의 요청을 작업 관리 서비스로 넘기고 응답을 기다린다(HTTP 스레드에서 부른다. ROS는 주 스레드가 돌린다)."""
        cid, reason = str(body.get('corridor_id', '')), str(body.get('reason', '')).strip()
        if cid not in self.layout['corridors']:
            return 400, dict(accepted=False, message=f'통로 {cid!r}가 없다')
        if not reason:
            return 400, dict(accepted=False, message='사유를 적어야 한다')
        try:
            weight = float(body.get('weight'))
        except (TypeError, ValueError):
            return 400, dict(accepted=False, message='가중치가 숫자가 아니다')
        if not self.weight_client.wait_for_service(timeout_sec=2.0):
            return 503, dict(accepted=False, message='작업 관리의 통로 가중치 서비스가 없다')
        self.request_count += 1
        req = SetCorridorWeight.Request(request_id=f'dashboard-{os.getpid()}-{self.request_count}', corridor_id=cid,
                                        weight=weight, reason=f'관제 화면: {reason}'[:200])
        done = threading.Event()
        future = self.weight_client.call_async(req)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(5.0):
            return 504, dict(accepted=False, message='작업 관리가 5초 안에 답하지 않았다(적용됐는지는 통로 상태로 확인한다)')
        r = future.result()
        self.get_logger().info(f'[관제 화면 요청] 통로 {cid} 가중치 {weight:g}: {r.message}')
        return 200, dict(accepted=r.accepted, message=r.message, weight=r.weight, closed=r.closed)

    def state(self):
        with self.lock:
            robots = []
            for robot_id, r in sorted(self.robots.items()):
                pose = self.shown_pose(r)
                x, y, yaw = pose if pose else r['home']
                robots.append(dict(id=robot_id, team=r['team'], role=r['role'], x=round(x, 3), y=round(y, 3),
                                   yaw=round(yaw, 4), localized=pose is not None, battery=r['battery'], charging=r['charging']))
            tasks, corridors = list(self.tasks), list(self.corridors)
            agents = [dict(id=a, **self.agents.get(a, {}), receive=self.receive.get(a)) for a in sorted(set(self.agents) | set(self.receive))]
            holds, failures, mode = list(self.holds), list(self.failures), self.mode
            now = time.monotonic()
            plans = {r: pts for r, (at, pts) in self.plans.items() if now - at <= PLAN_STALE_S and len(pts) >= 2}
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
                    mode=mode, plans=plans)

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

            def do_POST(self):
                path = self.path.split('?')[0]
                if path != '/api/corridor_weight' or not bridge.control:
                    return self.send(b'not found', 'text/plain', 404)
                if self.client_address[0] not in ('127.0.0.1', '::1', '::ffff:127.0.0.1'):
                    return self.send('이 PC에서 온 요청만 받는다'.encode(), 'text/plain; charset=utf-8', 403)
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if size > 4096:
                        raise ValueError('요청이 너무 크다')
                    body = json.loads(self.rfile.read(size) or b'{}')
                    status, out = bridge.set_corridor_weight(body)
                except (ValueError, OSError) as e:
                    status, out = 400, dict(accepted=False, message=str(e))
                try:
                    self.send(json.dumps(out, ensure_ascii=False).encode(), 'application/json; charset=utf-8', status)
                except OSError:
                    pass

            def do_GET(self):
                path = self.path.split('?')[0]
                try:
                    if path == '/api/state':
                        return self.send(json.dumps(dict(bridge.state(), control=bridge.control), ensure_ascii=False).encode(),
                                     'application/json; charset=utf-8')
                    if path == '/api/motion':
                        return self.send(json.dumps(bridge.motion()).encode(), 'application/json')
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
