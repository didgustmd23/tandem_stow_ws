"""관제 화면 중계: ROS의 운영 상태를 브라우저가 읽을 수 있게 내주고, 화면 파일도 함께 제공한다.

브라우저는 ROS 토픽을 직접 받을 수 없다. 이 노드가 필요한 토픽을 구독해 두었다가 HTTP로 내준다.
  GET /            관제 화면(dashboard/index.html)
  GET /api/state   지금 상태(JSON): 작업, 통로, 로봇 위치, 최근 기록, Agent(추론·수신 상태와 계획·제안·결정 기록),
                   보류·실패 사건·운영 모드, 로봇별 주행 예정 경로(Nav2)
  GET /api/motion  움직임만(JSON, 화면이 20 Hz로 읽는다): 로봇 자세, 조작 로봇 팔·집게의 부품 자세, 로봇마다 시각 요소가 있는
                   모든 링크의 자세(base_footprint 기준, "실제 메시" 스킨용), 보낸 시각
  GET /api/cameras 카메라 목록(로봇, 카메라, 장착 위치 이름, 해상도·초점거리, 깊이 영상이 있는가)
  GET /camera/<로봇>/<카메라>/<color|depth>.mjpg  실시간 영상(MJPEG). 컬러는 카메라가 낸 JPEG를 그대로, 깊이는 색 지도로 바꿔
                   JPEG로. 보는 사람이 있을 때만 구독하고, 없으면 5초 뒤 구독을 끊는다(시뮬레이션의 압축 부담을 줄인다)
  GET /api/camera_overlay/<로봇>/<카메라>  영상 위에 겹쳐 그릴 인식 상자(픽셀 좌표)와 받는 주기·지연
  GET /api/scan    로봇마다 2D 라이다 점(앞·뒤, 5 Hz로 솎음). base_footprint 기준 [x, y, z]. 1초 넘은 것은 뺀다
  GET /api/model/<로봇>  링크별 시각 요소(robot_description을 읽어 만든다, urdf_visuals.py)
  GET /mesh/<패키지>/<경로>  메시·텍스처 파일. 모델이 참조하는 패키지의 share 디렉터리 안에 있는 메시·이미지 파일만 내준다
  GET /themes/<이름>.json, /api/themes  관제 화면 테마(dashboard/themes)
  GET /api/layout  현장 배치(JSON): 통로, 도크, 선반 자리 등(worlds/<world>.layout.yaml)
  GET /api/scene   창고 형상(JSON): 가제보에 보이는 상자 전부(worlds/<world>.scene.json).
                   매개변수 scene:=isaac이면 Isaac Sim 창고의 상자들(worlds/<world>.isaac_scene.json)
  GET /api/scene.glb  창고의 실제 메시·재질(GLB, 위 JSON 옆의 같은 이름 .glb). 없으면 404이고 화면은 상자로 그린다.
                   Isaac 장면은 isaac/build_warehouse.py --glb-out으로 만든다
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
import re
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.serialization import deserialize_message
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage, Image, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer

from vision_msgs.msg import Detection2DArray

from ts_interfaces.srv import SetCorridorWeight
from ts_operations import urdf_visuals
from ts_interfaces.msg import (AgentReasoningState, AgentReceiveState, CorridorState, CorridorStateList, FailureEventList,
                               FleetRobotList, GroupTask, GroupTaskList, HoldStatus, HoldStatusList, OperationMode,
                               SupervisedProcess,
                               SupervisorStatus, TimeValidity)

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
PROC_STATES = {SupervisedProcess.STATE_WAITING_D: 'WAITING_D', SupervisedProcess.STATE_STARTING: 'STARTING',
               SupervisedProcess.STATE_READY: 'READY', SupervisedProcess.STATE_DOWN: 'DOWN',
               SupervisedProcess.STATE_BLOCKED: 'BLOCKED', SupervisedProcess.STATE_STOPPED: 'STOPPED'}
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
CAM_LINGER_S = 30.0                         # 마지막으로 보던 사람이 떠난 뒤 구독을 유지하는 시간(로봇을 오가며 볼 때 바로 나오게)
DEPTH_RANGE = (0.2, 3.0)                    # 깊이 색 지도의 범위(m). 가까울수록 따뜻한 색
DETECTION_MAX_AGE_S = 1.5                   # 이보다 오래된 인식 결과는 겹쳐 그리지 않는다
SCAN_TOPICS = ('lidar2d_0', 'lidar2d_1')   # Clearpath 구성의 앞·뒤 2D 라이다
SCAN_PERIOD_S = 0.2                         # 화면에 내는 주기(라이다는 약 8 Hz)
SCAN_STEP = 3                               # 광선을 이만큼 건너뛰어 솎는다
MESH_TYPES = {'.dae': 'model/vnd.collada+xml', '.stl': 'model/stl', '.obj': 'text/plain', '.glb': 'model/gltf-binary',
              '.png': 'image/png', '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DashboardBridge(Node):
    def fresh_layout(self):
        """배치 파일이 바뀌었으면 다시 읽는다(E-32: 지점 비활성·위치 변경을 화면에 반영). 읽지 못하면 이전 것을 쓴다.
        팀·로봇·통로는 작업 관리가 바꾸지 못하게 막으므로(locations.layout_problems) 여기서는 지점 쪽만 달라진다.
        작업 관리가 그 변경을 받아들였는지는 /fleet/layout/reload의 응답과 기록(layout_reload)으로 본다."""
        try:
            mtime = os.path.getmtime(self.layout_path)
            if mtime != self.layout_mtime:
                with open(self.layout_path) as f:
                    self.layout = yaml.safe_load(f)
                self.layout_mtime = mtime
        except (OSError, yaml.YAMLError) as e:
            self.get_logger().warn(f'배치 파일을 다시 읽지 못했다(이전 배치를 쓴다): {e}')
        return self.layout

    def __init__(self):
        super().__init__('dashboard_bridge')
        workspace = os.environ.get('TS_WS', os.getcwd())
        self.port = self.declare_parameter('port', 8765).value
        world = self.declare_parameter('world', 'tandem_warehouse').value
        self.web_dir = self.declare_parameter('web_dir', os.path.join(workspace, 'dashboard')).value
        self.ledger_path = self.declare_parameter('ledger', os.path.join(workspace, 'log', 'ops_ledger.jsonl')).value
        self.layout_path = os.path.join(workspace, 'worlds', world + '.layout.yaml')
        self.layout = yaml.safe_load(open(self.layout_path))
        self.layout_mtime = os.path.getmtime(self.layout_path)
        # 창고 형상 파일. 기본은 가제보 월드의 상자들. Isaac Sim 창고로 돌릴 때는 isaac/build_warehouse.py가 내보낸
        # <world>.isaac_scene.json을 준다(scene:=isaac). 파일 이름이나 경로를 그대로 줄 수도 있다
        scene = self.declare_parameter('scene', '').value
        name = {'': world + '.scene.json', 'gazebo': world + '.scene.json', 'isaac': world + '.isaac_scene.json'}.get(scene, scene)
        self.scene_path = name if os.path.isabs(name) else os.path.join(workspace, 'worlds', name)
        self.lock = threading.Lock()
        self.tasks, self.corridors = [], []
        self.robots = {}                       # 로봇 -> dict(team, role, home, amcl, odom_at_amcl, odom)
        self.raw_seen = {}                     # (로봇, 메시지 크기 또는 종류) -> 마지막으로 해석한 시각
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
        # 공용 프로세스 감독기의 상태(설계 9.8절): 감독 대상마다 상태·PID·재시작 수
        self.supervisor = None
        # Fleet(설계 9.10절): 로봇마다 지금 앉은 팀·가용(예비·배정·고장)·배정 세대. 작업 관리가 낸다
        self.fleet = {}
        self.create_subscription(FleetRobotList, '/fleet/robots', self.on_fleet, latched)
        self.create_subscription(SupervisorStatus, '/fleet/supervisor/status', self.on_supervisor, 10)
        self.create_subscription(HoldStatusList, '/fleet/holds', self.on_holds, latched)
        self.create_subscription(FailureEventList, '/fleet/failures/history', self.on_failures, latched)
        self.create_subscription(OperationMode, '/fleet/mode', self.on_mode, latched)
        # 시간 유효성(설계 7.6절, ts_supervisor/time_monitor): 화면에 상태·RTF를 보인다. 3초 넘게 없으면 끊김으로 보인다
        self.time_validity = None
        self.create_subscription(TimeValidity, '/fleet/time_validity', self.on_time_validity, 10)
        for team_id, team in self.layout['teams'].items():
            for role, robot in (('manipulator', team['manipulator']), ('transport', team['transport'])):
                self.robots[robot] = dict(team=team_id, role=role, home=team['home'][robot], amcl=None, odom_at_amcl=None, odom=None,
                                          battery=None, charging=False, correction=None)
                self.create_subscription(BatteryState, f'/{robot}/battery_state',
                                         lambda m, r=robot: self.on_battery(r, m), pose_qos)
                self.create_subscription(PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                                         lambda m, r=robot: self.on_amcl(r, m), pose_qos)
                self.create_subscription(Odometry, f'/{robot}/platform/odom/filtered',
                                         lambda d, r=robot: self.on_odom_raw(r, d), qos_profile_sensor_data, raw=True)
        # 로봇마다 TF(팔·집게와 모든 링크의 자세)·모델(robot_description)과 주행 예정 경로
        self.tf = {}
        self.models, self.model_links, self.mesh_pkgs, self.shares = {}, {}, set(), {}
        self.plans = {}                        # 로봇 -> (받은 벽시계 시각, [[x, y], ...])
        self.scans = {}                        # (로봇, 라이다) -> (받은 시각, [[x, y, z], ...]) base_footprint 기준
        # 카메라: 목록은 토픽 이름으로 찾고(5초마다), 영상은 보는 사람이 있을 때만 구독한다
        self.cameras = {}                      # (로봇, 카메라) -> dict(label, depth, info)
        self.parents = {}                      # 로봇 -> {자식 링크: 부모 링크}
        self.feeds = {}                        # (로봇, 카메라, 종류) -> dict(sub, jpeg, seq, times, viewers, idle_since)
        self.feed_cond = threading.Condition()
        self.detections = {}                   # (로봇, 카메라) -> (받은 시각, [dict(x0, y0, x1, y1, label, score)])
        self.box_pose, self.box_size = {}, {}  # 로봇 -> (받은 시각, 메시지)
        tf_static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        description_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot, r in self.robots.items():
            self.create_subscription(Path, f'/{robot}/plan', lambda m, rb=robot: self.on_plan(rb, m), 1)
            self.create_subscription(String, f'/{robot}/robot_description', lambda m, rb=robot: self.on_description(rb, m),
                                     description_qos)
            self.tf[robot] = Buffer()
            self.create_subscription(PoseStamped, f'/{robot}/perception/box_pose', lambda m, rb=robot: self.on_box_pose(rb, m), 10)
            self.create_subscription(Vector3Stamped, f'/{robot}/perception/box_size', lambda m, rb=robot: self.on_box_size(rb, m), 10)
            self.create_subscription(Detection2DArray, f'/{robot}/perception/detections', lambda m, rb=robot: self.on_detections(rb, m), 10)

            # 움직이는 TF는 해석하기 전(바이트)에 걸러 초당 20번까지만 해석한다(raw=True). 파이썬은 메시지 해석 비용이 커서
            # 로봇 TF(초당 수백 개)를 전부 해석하면 이 노드만으로 CPU를 60% 넘게 썼다
            self.create_subscription(TFMessage, f'/{robot}/tf', lambda d, rb=robot: self.on_tf_raw(rb, d), 100, raw=True)
            self.create_subscription(TFMessage, f'/{robot}/tf_static', lambda m, rb=robot: self.on_tf(rb, m, True), tf_static_qos)
        # 화면에서 통로 가중치를 바꾸는 창구(작업 관리 서비스로 넘긴다)
        self.control = bool(self.declare_parameter('control', True).value)
        self.weight_client = self.create_client(SetCorridorWeight, '/fleet/corridors/set_weight')
        self.request_count = 0
        self.create_timer(1.0, self.tend_cameras)
        self.tf_pending, self.scan_subs, self.scan_wanted_at = {}, [], 0.0
        self.create_timer(0.05, self.flush_tf)
        self.create_timer(1.0, self.tend_scans)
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

    def on_fleet(self, msg):
        with self.lock:
            self.fleet = {r.robot_id: dict(team=r.team_id, availability=r.availability, fault=r.fault_reason,
                                           generation=r.assignment_generation) for r in msg.robots}

    def robot_team_label(self, robot):
        """로봇에 딸린 노드의 팀 칸: 그 로봇이 지금 앉은 팀, 아니면 "robot_3(예비)"·"robot_1(고장)"."""
        if not robot:
            return ''
        info = self.fleet.get(robot) or {}
        if info.get('team'):
            return info['team']
        return f'{robot}({"고장" if info.get("availability") == "FAULT" else "예비"})'

    def on_supervisor(self, msg):
        with self.lock:
            self.supervisor = dict(id=msg.supervisor_id, d=msg.d_available, at=time.monotonic(), procs=[
                dict(name=p.name, team=p.team_id or self.robot_team_label(p.robot_id),
                     state=PROC_STATES.get(p.state, '?'), pid=p.pid, restarts=p.restarts,
                     limit=p.restart_limit, window=round(p.window_s), detail=p.detail) for p in msg.processes])

    def on_failures(self, msg):
        with self.lock:
            self.failures = [dict(id=e.failure_event_id, cause=e.cause_code, hold=e.hold_id, team=e.team_id, tasks=list(e.task_ids),
                                  robots=list(e.robot_ids), station=e.station_id, objects=e.object_states, follow_up=e.follow_up,
                                  post_action=e.post_action, detail=e.detail) for e in msg.events]

    def on_mode(self, msg):
        with self.lock:
            self.mode = dict(agent_mode=msg.agent_mode, safe_stop=msg.system_state == OperationMode.SYSTEM_SAFE_STOP,
                             reason=msg.safe_stop_reason)

    def on_time_validity(self, msg):
        names = {0: 'UNKNOWN', 1: 'VALID', 2: 'PAUSED', 3: 'REVERSED', 4: 'RTF_OUT_OF_RANGE'}
        with self.lock:
            self.time_validity = dict(state=names.get(msg.state, str(msg.state)), rtf=round(float(msg.rtf), 2),
                                      detail=msg.detail, at=time.monotonic())

    def on_odom(self, robot, msg):
        p = msg.pose.pose
        with self.lock:
            self.robots[robot]['odom'] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_battery(self, robot, msg):
        with self.lock:
            self.robots[robot]['battery'] = round(msg.percentage * 100.0, 1)
            self.robots[robot]['charging'] = msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING

    def on_tf_raw(self, robot, data):
        """보내는 노드마다 메시지 크기가 달라(관절 TF 묶음, 주행 기록 TF 하나 등) 크기별로 0.05초에 한 번만 해석한다."""
        key, now = (robot, len(data)), time.monotonic()
        if now - self.raw_seen.get(key, 0.0) < 0.05:
            return
        self.raw_seen[key] = now
        self.on_tf(robot, deserialize_message(data, TFMessage), False)

    def on_odom_raw(self, robot, data):
        key, now = (robot, 'odom'), time.monotonic()
        if now - self.raw_seen.get(key, 0.0) < 0.05:
            return
        self.raw_seen[key] = now
        self.on_odom(robot, deserialize_message(data, Odometry))

    def on_tf(self, robot, msg, static):
        """정적 변환은 바로 넣고, 움직이는 변환은 프레임마다 최신 것만 모아 둔다(20 Hz로 묶어 넣는다).
        메시지마다 tf 버퍼에 넣으면 이 노드가 CPU를 70% 넘게 써서 시뮬레이션 전체가 느려졌다."""
        if static:
            for tr in msg.transforms:
                self.tf[robot].set_transform_static(tr, 'dashboard')
            return
        pending = self.tf_pending.setdefault(robot, {})
        for tr in msg.transforms:
            pending[tr.child_frame_id] = tr

    def flush_tf(self):
        for robot, pending in self.tf_pending.items():
            if not pending:
                continue
            batch, self.tf_pending[robot] = pending, {}
            buf = self.tf[robot]
            for tr in batch.values():
                buf.set_transform(tr, 'dashboard')

    def tend_scans(self):
        """라이다는 화면이 최근 3초 안에 /api/scan을 물었을 때만 구독한다."""
        want = time.monotonic() - self.scan_wanted_at < 3.0
        if want and not self.scan_subs:
            for robot in self.robots:
                for lidar in SCAN_TOPICS:
                    self.scan_subs.append(self.create_subscription(
                        LaserScan, f'/{robot}/sensors/{lidar}/scan',
                        lambda m, rb=robot, ld=lidar: self.on_scan(rb, ld, m), qos_profile_sensor_data))
            self.get_logger().info('라이다 구독을 시작했다(화면이 라이다 점을 본다)')
        elif not want and self.scan_subs:
            for s in self.scan_subs:
                self.destroy_subscription(s)
            self.scan_subs = []
            self.get_logger().info('라이다 구독을 끊었다(보는 화면 없음)')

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

    def on_scan(self, robot, lidar, msg):
        """라이다 점을 base_footprint 기준으로 바꿔 둔다(라이다의 장착 자세를 TF로, 뒤집힌 장착도 그대로)."""
        key, now = (robot, lidar), time.monotonic()
        if now - self.scans.get(key, (0.0, None))[0] < SCAN_PERIOD_S:
            return
        try:
            tr = self.tf[robot].lookup_transform('base_footprint', msg.header.frame_id, rclpy.time.Time())
        except Exception:
            return
        p, q = tr.transform.translation, tr.transform.rotation
        # 쿼터니언으로 (lx, ly, 0)을 돌린다
        xx, yy, zz = q.x * q.x, q.y * q.y, q.z * q.z
        xy, xz, yz, wx, wy, wz = q.x * q.y, q.x * q.z, q.y * q.z, q.w * q.x, q.w * q.y, q.w * q.z
        r00, r01, r10, r11, r20, r21 = 1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (xz - wy), 2 * (yz + wx)
        pts = []
        for i in range(0, len(msg.ranges), SCAN_STEP):
            r = msg.ranges[i]
            if not (msg.range_min < r < msg.range_max):          # inf·nan도 여기서 걸러진다
                continue
            a = msg.angle_min + i * msg.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            pts.append([round(p.x + r00 * lx + r01 * ly, 2), round(p.y + r10 * lx + r11 * ly, 2), round(p.z + r20 * lx + r21 * ly, 2)])
        with self.lock:
            self.scans[key] = (now, pts)

    def scan_points(self):
        now = time.monotonic()
        self.scan_wanted_at = now
        out = {}
        with self.lock:
            for (robot, _), (at, pts) in self.scans.items():
                if now - at <= 1.0:
                    out.setdefault(robot, []).extend(pts)
        return out

    # ── 카메라 ────────────────────────────────────────────────────────────
    def tend_cameras(self):
        """1초마다: 5초에 한 번 카메라 목록을 새로 찾고, 보는 사람이 없어진 영상 구독을 끊는다."""
        now = time.monotonic()
        if now - getattr(self, '_cam_scan_at', 0.0) > 5.0:
            self._cam_scan_at = now
            names = {n for n, _ in self.get_topic_names_and_types()}
            for n in names:
                # 압축 영상이 있으면 그것을 받는다(실물 드라이버). 없고 원본 영상만 있으면(가제보에서 받는 노드가 있을 때만
                # 중계하는 설정, docs/fleet.md 7절) 원본을 받아 여기서 JPEG로 바꾼다
                m = re.match(r'^/([^/]+)/sensors/(camera_\d+)/color/(compressed|image)$', n)
                if not m or m.group(1) not in self.robots:
                    continue
                robot, cam, _ = m.groups()
                key = (robot, cam)
                with self.lock:
                    known = key in self.cameras
                    label = urdf_visuals.mount_label(f'{cam}_link', self.parents.get(robot, {}))
                    entry = self.cameras.setdefault(key, dict(label=label, depth=False, info=None))
                    entry['label'] = label
                    entry['depth'] = f'/{robot}/sensors/{cam}/depth/image' in names
                    entry['compressed'] = f'/{robot}/sensors/{cam}/color/compressed' in names
                if not known:                  # 보정값(해상도·초점거리)은 한 번만 받는다
                    holder = {}

                    def on_info(msg, k=key, h=holder):
                        with self.lock:
                            self.cameras[k]['info'] = dict(w=msg.width, h=msg.height, fx=msg.k[0], fy=msg.k[4], cx=msg.k[2], cy=msg.k[5])
                        if 'sub' in h:
                            self.destroy_subscription(h.pop('sub'))
                    holder['sub'] = self.create_subscription(CameraInfo, f'/{robot}/sensors/{cam}/color/camera_info', on_info,
                                                             qos_profile_sensor_data)
        with self.feed_cond:
            for key, f in list(self.feeds.items()):
                if f['viewers'] == 0 and f['sub'] is not None and now - f['idle_since'] > CAM_LINGER_S:
                    self.destroy_subscription(f['sub'])
                    f['sub'] = None
                    # 마지막 사진도 버린다: 다시 볼 때 옛 장면을 먼저 보내지 않고 새 장면을 기다린다
                    f['jpeg'], f['times'] = None, []
                    self.get_logger().info(f'카메라 {"/".join(key)} 구독을 끊었다(보는 사람 없음)')

    def camera_list(self):
        with self.lock:
            return [dict(robot=r, cam=c, label=e['label'], depth=e['depth'], info=e['info'])
                    for (r, c), e in sorted(self.cameras.items())]

    def feed_attach(self, robot, cam, kind):
        key = (robot, cam, kind)
        with self.feed_cond:
            f = self.feeds.setdefault(key, dict(sub=None, jpeg=None, seq=0, times=[], viewers=0, idle_since=0.0, last_encode=0.0))
            f['viewers'] += 1
            if f['sub'] is None:
                with self.lock:
                    compressed = self.cameras.get((robot, cam), {}).get('compressed', True)
                if kind == 'color' and compressed:
                    f['sub'] = self.create_subscription(CompressedImage, f'/{robot}/sensors/{cam}/color/compressed',
                                                        lambda m, k=key: self.on_frame(k, bytes(m.data)), qos_profile_sensor_data)
                elif kind == 'color':
                    f['sub'] = self.create_subscription(Image, f'/{robot}/sensors/{cam}/color/image',
                                                        lambda m, k=key: self.on_color(k, m), qos_profile_sensor_data)
                else:
                    f['sub'] = self.create_subscription(Image, f'/{robot}/sensors/{cam}/depth/image',
                                                        lambda m, k=key: self.on_depth(k, m), qos_profile_sensor_data)
                self.get_logger().info(f'카메라 {robot}/{cam}/{kind} 구독을 시작했다')
            return f

    def feed_detach(self, robot, cam, kind):
        with self.feed_cond:
            f = self.feeds[(robot, cam, kind)]
            f['viewers'] = max(0, f['viewers'] - 1)
            if f['viewers'] == 0:
                f['idle_since'] = time.monotonic()

    def on_frame(self, key, jpeg):
        now = time.monotonic()
        with self.feed_cond:
            f = self.feeds[key]
            f['jpeg'], f['seq'] = jpeg, f['seq'] + 1
            f['times'] = [x for x in f['times'] if now - x < 3.0] + [now]
            self.feed_cond.notify_all()

    def on_color(self, key, msg):
        """압축 토픽이 없는 카메라의 원본 색 영상을 JPEG로. 초당 5번까지만."""
        f = self.feeds[key]
        if time.monotonic() - f['last_encode'] < 0.2:
            return
        f['last_encode'] = time.monotonic()
        try:
            import cv2
            import numpy as np
            ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding)
            if ch is None:
                return
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
            img = img.reshape(msg.height, msg.width, ch) if ch > 1 else img.reshape(msg.height, msg.width)
            conv = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR}.get(msg.encoding)
            if conv is not None:
                img = cv2.cvtColor(img, conv)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        except Exception as e:                 # 영상을 못 바꿔도 다른 기능은 그대로
            self.get_logger().warn(f'색 영상을 바꾸지 못했다: {e}', throttle_duration_sec=30.0)
            return
        if ok:
            self.on_frame(key, buf.tobytes())

    def on_depth(self, key, msg):
        """깊이 영상을 색 지도로 바꿔 JPEG로(가까울수록 따뜻한 색, 잴 수 없는 곳은 검정). 초당 5번까지만."""
        f = self.feeds[key]
        if time.monotonic() - f['last_encode'] < 0.2:
            return
        f['last_encode'] = time.monotonic()
        try:
            import cv2
            import numpy as np
            if msg.encoding == '32FC1':
                d = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
            elif msg.encoding == '16UC1':
                d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float32) / 1000.0
            else:
                return
            lo, hi = DEPTH_RANGE
            valid = np.isfinite(d) & (d > lo * 0.5)
            u8 = (255 * (1.0 - np.clip((np.nan_to_num(d, nan=hi) - lo) / (hi - lo), 0, 1))).astype(np.uint8)
            img = cv2.applyColorMap(u8, cv2.COLORMAP_TURBO)
            img[~valid] = 0
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        except Exception as e:                 # 깊이를 못 바꿔도 다른 기능은 그대로
            self.get_logger().warn(f'깊이 영상을 바꾸지 못했다: {e}', throttle_duration_sec=30.0)
            return
        if ok:
            self.on_frame(key, buf.tobytes())

    def on_box_pose(self, robot, msg):
        with self.lock:
            self.box_pose[robot] = (time.monotonic(), msg)

    def on_box_size(self, robot, msg):
        with self.lock:
            self.box_size[robot] = (time.monotonic(), msg)

    def on_detections(self, robot, msg):
        """물체 인식(YOLO) 결과: 픽셀 좌표 상자. 프레임 이름(camera_N_...)으로 어느 카메라의 것인지 정한다."""
        cam = msg.header.frame_id.split('_color')[0].split('_depth')[0] if msg.header.frame_id else ''
        boxes = []
        for det in msg.detections:
            b = det.bbox
            hyp = det.results[0].hypothesis if det.results else None
            boxes.append(dict(x0=b.center.position.x - b.size_x / 2, y0=b.center.position.y - b.size_y / 2,
                              x1=b.center.position.x + b.size_x / 2, y1=b.center.position.y + b.size_y / 2,
                              label=hyp.class_id if hyp else '물체', score=round(hyp.score, 2) if hyp else None, src='yolo'))
        with self.lock:
            self.detections[(robot, cam)] = (time.monotonic(), boxes)

    def project_box(self, robot, cam):
        """상자 인식(box_detector, 차체 기준 3D 자세·크기)을 이 카메라 화면의 픽셀 상자로 투영한다. 못 하면 None."""
        with self.lock:
            bp, bs, info = self.box_pose.get(robot), self.box_size.get(robot), (self.cameras.get((robot, cam)) or {}).get('info')
        now = time.monotonic()
        if not bp or not bs or not info or now - bp[0] > DETECTION_MAX_AGE_S:
            return None
        pose, size = bp[1], bs[1].vector
        try:
            tr = self.tf[robot].lookup_transform(f'{cam}_color_optical_frame', pose.header.frame_id or 'base_link', rclpy.time.Time())
        except Exception:
            return None

        def rot(q, v):                         # 쿼터니언 q로 벡터 v를 돌린다
            x, y, z, w = q.x, q.y, q.z, q.w
            tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
            return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)
        o, tq, tt = pose.pose.orientation, tr.transform.rotation, tr.transform.translation
        c = pose.pose.position
        us, vs = [], []
        for dx in (-0.5, 0.5):
            for dy in (-0.5, 0.5):
                for dz in (-0.5, 0.5):
                    lx, ly, lz = rot(o, (dx * size.x, dy * size.y, dz * size.z))
                    px, py, pz = rot(tq, (c.x + lx, c.y + ly, c.z + lz))
                    px, py, pz = px + tt.x, py + tt.y, pz + tt.z
                    if pz <= 0.02:
                        return None            # 카메라 뒤에 있다
                    us.append(info['fx'] * px / pz + info['cx'])
                    vs.append(info['fy'] * py / pz + info['cy'])
        return dict(x0=min(us), y0=min(vs), x1=max(us), y1=max(vs), label='상자', score=None, src='box')

    def camera_overlay(self, robot, cam):
        now = time.monotonic()
        with self.lock:
            info = (self.cameras.get((robot, cam)) or {}).get('info')
            det = self.detections.get((robot, cam))
        boxes = list(det[1]) if det and now - det[0] <= DETECTION_MAX_AGE_S else []
        projected = self.project_box(robot, cam)
        if projected:
            boxes.append(projected)
        stats = {}
        with self.feed_cond:
            for kind in ('color', 'depth'):
                f = self.feeds.get((robot, cam, kind))
                if f and f['times']:
                    span = f['times'][-1] - f['times'][0]
                    stats[kind] = dict(hz=round((len(f['times']) - 1) / span, 1) if span > 0 else None,
                                       age=round(now - f['times'][-1], 2))
        return dict(info=info, boxes=[{k: (round(v, 1) if isinstance(v, float) else v) for k, v in b.items()} for b in boxes], stats=stats)

    def camera_frames(self, robot):
        """카메라 광학 프레임의 자세(base_footprint 기준). 화면이 시야 원뿔을 그린다."""
        out = {}
        for (r, cam) in list(self.cameras):
            if r != robot:
                continue
            try:
                tr = self.tf[robot].lookup_transform('base_footprint', f'{cam}_color_optical_frame', rclpy.time.Time())
            except Exception:
                continue
            p, q = tr.transform.translation, tr.transform.rotation
            out[cam] = [round(v, 4) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)]
        return out

    def share_of(self, pkg):
        if pkg not in self.shares:
            try:
                self.shares[pkg] = get_package_share_directory(pkg)
            except (PackageNotFoundError, ValueError):
                self.shares[pkg] = None
        return self.shares[pkg]

    def on_description(self, robot, msg):
        try:
            links, files = urdf_visuals.parse(msg.data, self.share_of)
        except Exception as e:                 # 모델을 못 읽어도 화면은 단순 스킨으로 그린다
            self.get_logger().warn(f'{robot} 모델(robot_description)을 읽지 못했다: {e}')
            return
        try:
            par = urdf_visuals.parents(msg.data)
        except Exception:
            par = {}
        with self.lock:
            self.parents[robot] = par
            self.models[robot] = links
            self.model_links[robot] = sorted(links)
            self.mesh_pkgs |= {url.split('/')[2] for url in files}
        self.get_logger().info(f'{robot} 모델: 시각 요소가 있는 링크 {len(links)}개, 메시 파일 {len(files)}개')

    def mesh_file(self, url_path):
        """/mesh/<패키지>/<경로> → 실제 파일 경로. 모델이 참조한 패키지의 share 안에 있는 메시·이미지 파일만. 아니면 None."""
        parts = url_path.split('/', 3)
        if len(parts) < 4 or parts[1] != 'mesh':
            return None
        pkg, rel = parts[2], parts[3]
        share = self.share_of(pkg) if pkg in self.mesh_pkgs else None
        if not share or os.path.splitext(rel)[1].lower() not in MESH_TYPES:
            return None
        path = os.path.realpath(os.path.join(share, rel))
        return path if path.startswith(os.path.realpath(share) + os.sep) and os.path.isfile(path) else None

    def link_poses(self, robot):
        """시각 요소가 있는 링크마다 base_footprint 기준 자세 {링크: [x, y, z, qx, qy, qz, qw]}. 못 구한 링크는 뺀다."""
        buf, out = self.tf[robot], {}
        for link in self.model_links.get(robot, []):
            try:
                tr = buf.lookup_transform('base_footprint', link, rclpy.time.Time())
            except Exception:
                continue
            p, q = tr.transform.translation, tr.transform.rotation
            out[link] = [round(v, 4) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)]
        return out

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
        arms = {r: a for r in self.tf if self.robots[r]['role'] == 'manipulator' and (a := self.arm_pose(r)) is not None}
        links = {r: lp for r in self.tf if (lp := self.link_poses(r))}
        cams = {r: cf for r in self.tf if (cf := self.camera_frames(r))}
        return dict(t=round(time.time(), 4), robots=robots, arms=arms, links=links, cams=cams)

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
                                   yaw=round(yaw, 4), localized=pose is not None, battery=r['battery'], charging=r['charging'],
                                   fleet=self.fleet.get(robot_id)))
                if self.fleet.get(robot_id) and self.fleet[robot_id]['team']:
                    robots[-1]['team'] = self.fleet[robot_id]['team']      # 예비 재배정으로 앉은 팀
            tasks, corridors = list(self.tasks), list(self.corridors)
            agents = [dict(id=a, **self.agents.get(a, {}), receive=self.receive.get(a)) for a in sorted(set(self.agents) | set(self.receive))]
            holds, failures, mode = list(self.holds), list(self.failures), self.mode
            supervisor = None
            if self.supervisor:                # 5초 넘게 상태가 없으면 감독기가 없는 것으로 본다(마지막 상태는 함께 보인다)
                supervisor = dict({k: v for k, v in self.supervisor.items() if k != 'at'},
                                  stale=time.monotonic() - self.supervisor['at'] > 5.0)
            now = time.monotonic()
            clock = None
            if self.time_validity:
                clock = dict({k: v for k, v in self.time_validity.items() if k != 'at'},
                             stale=now - self.time_validity['at'] > 3.0)
            plans = {r: pts for r, (at, pts) in self.plans.items() if now - at <= PLAN_STALE_S and len(pts) >= 2}
        events, agent_log, hold_log = [], [], []
        try:                                   # 기록 파일: 마지막 80줄, Agent 기록은 전부에서 마지막 60건, 보류 경과는 전부에서 마지막 400건
            with open(self.ledger_path) as f:
                lines = f.readlines()
            for line in lines:
                if '"kind": "agent_' in line or '"kind": "candidate_preference"' in line or '"kind": "grasp_result"' in line:
                    agent_log.append(json.loads(line))
                elif '"kind": "hold"' in line:  # 보류 상태가 바뀐 경과(관제 화면 보류 탭의 상세)
                    hold_log.append(json.loads(line))
            events = [json.loads(line) for line in lines[-80:]]
        except (OSError, ValueError):
            pass
        return dict(sim_time=round(self.get_clock().now().nanoseconds / 1e9, 1), tasks=tasks, corridors=corridors,
                    robots=robots, events=events, agents=agents, agent_log=agent_log[-60:], holds=holds, hold_log=hold_log[-400:],
                    failures=failures,
                    mode=mode, plans=plans, supervisor=supervisor, time_validity=clock)

    # ── HTTP ────────────────────────────────────────────────────────────
    def handler(self):
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):       # 요청마다 로그를 남기지 않는다
                pass

            def send(self, body, content_type, status=200, cache='no-store'):
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', cache)
                self.end_headers()
                self.wfile.write(body)

            def stream(self, robot, cam, kind):
                """MJPEG: 새 장면이 올 때마다 JPEG 한 장씩. 연결이 끊기면 구독을 놓는다."""
                if (robot, cam) not in bridge.cameras or (kind == 'depth' and not bridge.cameras[(robot, cam)]['depth']):
                    return self.send(b'not found', 'text/plain', 404)
                f = bridge.feed_attach(robot, cam, kind)
                try:
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    seen = -1
                    while True:
                        with bridge.feed_cond:
                            bridge.feed_cond.wait_for(lambda: f['seq'] != seen, timeout=2.0)
                            jpeg, seen = f['jpeg'], f['seq']
                        if jpeg is None:
                            continue
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpeg)).encode()
                                         + b'\r\n\r\n' + jpeg + b'\r\n')
                        self.wfile.flush()
                except (OSError, BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    bridge.feed_detach(robot, cam, kind)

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
                    if path == '/api/cameras':
                        return self.send(json.dumps(bridge.camera_list(), ensure_ascii=False).encode(), 'application/json; charset=utf-8')
                    m = re.match(r'^/api/camera_overlay/([^/]+)/([^/]+)$', path)
                    if m:
                        return self.send(json.dumps(bridge.camera_overlay(*m.groups()), ensure_ascii=False).encode(),
                                         'application/json; charset=utf-8')
                    m = re.match(r'^/camera/([^/]+)/([^/]+)/(color|depth)\.mjpg$', path)
                    if m:
                        return self.stream(*m.groups())
                    if path == '/api/scan':
                        return self.send(json.dumps(bridge.scan_points()).encode(), 'application/json')
                    if path.startswith('/api/model/'):
                        model = bridge.models.get(path[len('/api/model/'):])
                        if model is None:
                            return self.send('모델을 아직 받지 못했다'.encode(), 'text/plain; charset=utf-8', 404)
                        return self.send(json.dumps(dict(links=model)).encode(), 'application/json')
                    if path.startswith('/mesh/'):
                        f = bridge.mesh_file(path)
                        if f is None:
                            return self.send(b'not found', 'text/plain', 404)
                        return self.send(open(f, 'rb').read(), MESH_TYPES[os.path.splitext(f)[1].lower()], cache='max-age=3600')
                    if path == '/api/themes':
                        names = sorted(n[:-5] for n in os.listdir(os.path.join(bridge.web_dir, 'themes')) if n.endswith('.json'))
                        return self.send(json.dumps(names).encode(), 'application/json')
                    if path.startswith('/themes/') and path.endswith('.json') and '/' not in path[len('/themes/'):]:
                        f = os.path.join(bridge.web_dir, 'themes', path[len('/themes/'):])
                        if os.path.isfile(f):
                            return self.send(open(f, 'rb').read(), 'application/json; charset=utf-8')
                    if path == '/api/layout':
                        return self.send(json.dumps(bridge.fresh_layout(), ensure_ascii=False).encode(), 'application/json; charset=utf-8')
                    if path == '/api/scene':
                        return self.send(open(bridge.scene_path, 'rb').read(), 'application/json')
                    if path == '/api/scene.glb':
                        glb = bridge.scene_path[:-len('.json')] + '.glb' if bridge.scene_path.endswith('.json') else ''
                        if glb and os.path.isfile(glb):
                            return self.send(open(glb, 'rb').read(), 'model/gltf-binary')
                        return self.send(b'no mesh scene', 'text/plain', 404)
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
    # 이벤트 실행기: 기본 실행기는 메시지 하나마다 구독 수십 개를 모두 훑어 대기 목록을 다시 만든다.
    # 이 노드는 구독이 많고(로봇마다 TF·주행 기록·라이다 등) 메시지가 초당 수백 개라 그 비용만으로 CPU를 60% 넘게 썼다
    try:
        from rclpy.experimental import EventsExecutor
        executor = EventsExecutor()
    except ImportError:                        # 이벤트 실행기가 없는 배포판: 기본 실행기
        from rclpy.executors import SingleThreadedExecutor
        executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
