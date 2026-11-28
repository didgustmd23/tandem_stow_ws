"""작업 관리(설계의 D 영역): 입고 사건을 작업으로 등록하고 팀을 움직여 목적지 선반에 넣는다.

하는 일
  1. 입고 사건(/inbound/receipts)을 받아 그룹 작업을 등록한다. 같은 사건은 한 번만 등록한다.
  2. 규칙으로 목적지 자리를 정해 예약하고 팀(조작 로봇 + 운송 로봇)을 배정한다.
     규칙: 팀에 등록된 선반을 순서대로, 선반 안에서는 자리 번호 순서대로 채운다.
     agent_mode가 ADVISORY면 중앙 Agent의 계획을 받아 검증·기록하지만(agent_desk.py), 실제 작업과 목적지는
     여전히 이 규칙이 정한다.
  3. 한 번 왕복(회차)의 단계를 순서대로 지시한다:
       입고 도크 정차 → 상자를 적재함에 싣기(적재함이 차거나 더 올 상자가 없을 때까지)
       → 도크 이탈 → 통로 통과 → 목적지 정차 → 선반에 내려놓기 → 이탈 → 통로 통과 → 복귀
     주행은 Nav2, 정차는 정밀 정차 서버(DockAtPose)를 직접 부른다. 제자리 작업(인계 잠금·해제, 집기·놓기,
     적재 확인)은 조작 서버를 직접 부르지 않고 로봇별 실행기(설계의 A, ExecuteLocalTask)에 맡긴다.
       - 팔을 움직이기 전에 두 로봇에 인계 잠금을 건다. 실행기가 실제 정지를 확인해야 성공이고,
         잠금 해제는 조작 로봇의 팔이 접힌 것이 확인돼야 성공이다.
       - 놓았다는 보고만으로 실렸다고 보지 않는다. 싣기·내리기마다 운송 로봇의 실행기가 적재함 자리를 확인한다.
       - 운송 중 실은 물품이 사라지거나(LOST) 판정 불가(UNKNOWN)가 3초 넘게 이어지면 팀의 주행을 세운다.
  4. 통로 허가를 관리한다. 통로마다 한 대만 들어간다(FREE → RESERVED → OCCUPIED → FREE).
     두 로봇은 서로 다른 통로를 받아 동시에 지나간다(빈 통로가 하나뿐이면 차례로). 통로 안에서 주행이
     실패하거나, 지나온 뒤에도 위치 추정상 통로 밖으로 나왔다고 확인되지 않으면 그 통로를
     BLOCKED_UNKNOWN으로 두고(저절로 풀리지 않는다) 다른 통로를 받는다.
  5. 재고는 놓았다는 결과가 온 뒤에만 갱신한다. 실패한 작업의 예약은 풀지 않고 남겨 둔다(물체가 어디 있는지
     모르는 채로 그 자리를 다시 쓰지 않는다).
  6. 상태 전이를 모두 기록 파일에 한 줄씩 남기고, 작업·통로 상태를 토픽으로 낸다(/fleet/tasks, /fleet/corridors).

  7. 실패하면 원인에 맞는 복구를 정해진 횟수 안에서 한다(설계 9.2·9.7절). 조작 예산은 작업마다 따로 세고,
     정차·우회 예산은 정차·통로 통과 한 번마다 센다.
       상자·적재함을 찾지 못함     → 팔을 접고 다시 관측                         (재관측 3회)
       집었는데 집게에 물체가 없음  → 팔을 접고 다시 관측해서 집기                 (집기 추가 2회)
       집기 전의 팔 동작 실패       → 팔을 접고 다시                              (동작 재시도 2회)
       놓기 전의 실패(물체는 들고 있음) → 든 채로 다시 놓기                        (놓기 재시도 2회)
       놓은 뒤 물러나다 실패        → 물체는 놓인 것으로 보고 팔만 다시 접는다
       정차 실패                    → 접근 시작점으로 돌아가 다시 정차             (2회)
       통로 안에서 막힘·허가 없는 통로로 벗어남 → 그 통로를 막힌 것으로 두고 다른 통로를 받는다 (2회)
     자동 복구는 "물체를 물고 있지 않다"거나 "물고 있다"가 확인된 경우에만 한다. 보유 상태를 모르면 추측하지
     않고 팀을 멈춘다. 예산이 떨어지면 그 작업만 FAILED로 두고, 이미 실은 물품은 끝까지 배달한 뒤 대기 위치로
     돌아가 그 입고 지점을 보류한다(작업대에 남은 물체 때문에 다음 상자를 받을 수 없다).

지금의 한계(설계와 다른 점)
  - 보류된 입고 지점과 BLOCKED_UNKNOWN 통로는 저절로 풀리지 않는다(사람의 확인·해제 절차가 아직 없다).
  - 시간 예산은 없다(횟수 예산만 센다). 예산은 메모리와 기록 파일에만 있고 재시작하면 이어지지 않는다.
  - 기록 파일은 쓰기만 한다. 재시작했을 때 읽어서 이어가지 않는다.
  - 통로에 들어갔는지·나왔는지는 설계에서는 B의 관측인데, 지금은 주행 결과와 위치 추정(AMCL)으로 대신한다.
  - 통로 허가는 진입 대기 지점에 도착하기 전에 미리 잡는다(설계는 대기 지점에 정지한 뒤 요청).
  - 로봇의 위치 추정은 이미 초기화돼 있어야 한다.
"""
import json
import math
import os
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

from ts_interfaces.action import Charge, DockAtPose, ExecuteLocalTask, ManipulateObject
from ts_interfaces.msg import CorridorState, CorridorStateList, GroupTask, GroupTaskList, LoadState, ReceiptEvent
from ts_operations.agent_desk import AgentDesk
from ts_operations.site import SHELF_APPROACH, Site

LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATE_NAMES = {GroupTask.STATE_QUEUED: 'QUEUED', GroupTask.STATE_ASSIGNED: 'ASSIGNED', GroupTask.STATE_RUNNING: 'RUNNING',
               GroupTask.STATE_COMPLETED: 'COMPLETED', GroupTask.STATE_FAILED: 'FAILED', GroupTask.STATE_CANCELED: 'CANCELED',
               GroupTask.STATE_RETRY_PENDING: 'RETRY_PENDING'}
# 추가 시도 예산(작업 하나당, 설계 9.2절의 초깃값). 처음 시도는 세지 않는다.
CHARGE_TARGET = 90.0                         # 저전력이면 이 잔량(%)까지 충전하고 다음 회차를 시작한다
LOAD_UNKNOWN_HOLD = 3.0                      # 운송 중 적재 판정 불가가 이만큼 이어지면 팀을 세운다(벽시계 초)
LIMITS = {'reobserve': 3, 'grasp': 2, 'motion': 2, 'place': 2, 'dock': 2, 'reroute': 2}
KIND_NAMES = {'reobserve': '재관측', 'grasp': '집기 재시도', 'motion': '동작 재시도', 'place': '놓기 재시도'}
HOLDING_NAMES = {ManipulateObject.Result.HOLDING_YES: '물고 있음', ManipulateObject.Result.HOLDING_NO: '물고 있지 않음',
                 ManipulateObject.Result.HOLDING_UNKNOWN: '알 수 없음'}
CORRIDOR_NAMES = {CorridorState.STATE_FREE: 'FREE', CorridorState.STATE_RESERVED: 'RESERVED',
                  CorridorState.STATE_OCCUPIED: 'OCCUPIED', CorridorState.STATE_BLOCKED_UNKNOWN: 'BLOCKED_UNKNOWN'}


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        workspace = os.environ.get('TS_WS', os.getcwd())
        layout = self.declare_parameter('layout', os.path.join(workspace, 'worlds', 'tandem_warehouse.layout.yaml')).value
        self.team_ids = self.declare_parameter('teams', ['team_1']).value
        self.ledger_path = self.declare_parameter('ledger', os.path.join(workspace, 'log', 'ops_ledger.jsonl')).value
        self.tray_capacity = self.declare_parameter('tray_capacity', 3).value
        # 적재함에 하나 이상 실은 뒤 다음 상자를 기다리는 시간(벽시계 초). 지나면 실은 것만 가지고 출발한다
        self.load_wait = self.declare_parameter('load_wait', 15.0).value
        # Agent 운영 모드(설계 5.1절): OFF(기본, Agent 창구 없음) 또는 ADVISORY(계획을 받아 검증·기록만 한다).
        # 시작할 때 정하고 운영 중에는 올리지 않는다
        # 명령줄의 agent_mode:=OFF 는 YAML이 거짓(false)으로 읽는다. 형을 고정하면 노드가 뜨지 못하므로 받아서 OFF로 본다
        value = self.declare_parameter('agent_mode', 'OFF', ParameterDescriptor(dynamic_typing=True)).value
        agent_mode = 'OFF' if value is False else str(value).upper()
        self.site = Site(layout)
        self.lock = threading.RLock()
        self.group = ReentrantCallbackGroup()
        self.tasks, self.order, self.receipts = {}, [], set()
        self.corridors = {cid: dict(state=CorridorState.STATE_FREE, owner='', grant='', revision=0) for cid in self.site.corridors}
        self.inventory, self.reserved = {}, {}        # 목적지 자리 -> 놓인 물품 ID / 예약한 작업 ID
        self.poses = {}                               # 로봇 -> (x, y): 위치 추정
        self.grant_count = 0
        os.makedirs(os.path.dirname(self.ledger_path), exist_ok=True)
        self.ledger = open(self.ledger_path, 'a', buffering=1)
        self.record('start', teams=list(self.team_ids))

        self.task_pub = self.create_publisher(GroupTaskList, '/fleet/tasks', LATCHED)
        self.corridor_pub = self.create_publisher(CorridorStateList, '/fleet/corridors', LATCHED)
        self.create_subscription(ReceiptEvent, '/inbound/receipts', self.on_receipt, LATCHED, callback_group=self.group)
        # 로봇에게 시키는 길: 주행(Nav2)·정밀 정차는 직접, 제자리 작업(잠금·조작·적재 확인)은 로봇의 실행기(A)를 거친다
        self.nav, self.dock, self.local = {}, {}, {}
        self.partner = {}                             # 로봇 -> 같은 팀의 상대 로봇
        self.halted = {}                              # 로봇 -> 세운 사유. 들어 있는 동안 그 로봇에 주행을 시키지 않는다
        # 조작 로봇 -> (물체 ID, 시작한 단조 시각): 작업대에서 인식으로 집는 중인 물체. 그동안 그 로봇이 낸 집기 후보
        # 묶음이 어느 물체의 것인지 Agent 창구가 정하는 데 쓴다(인식만으로는 물체 ID를 모른다)
        self.picking = {}
        self.in_handover, self.load_unknown_since, self.transfer_count = {}, {}, 0
        self.stopped = {}                             # 팀 -> 멈춘 사유. 들어 있으면 그 팀은 더 움직이지 않는다
        # 이동시간 예측(설계 4.4절): 모델 파일을 주면 주행 구간마다 출발 전 예측과 실제 걸린 시간을 기록한다.
        # 참고값이다. 지금은 배정이나 통로 선택에 쓰지 않는다. 모델을 못 읽으면 예측 없이 그대로 운영한다
        self.eta, self.yaws, self.planner = None, {}, {}
        eta_path = self.declare_parameter('eta_model', '').value
        if eta_path:
            try:
                from ts_eta_ml.features import leg_features
                from ts_eta_ml.model import EtaModel
                self.eta, self.leg_features = EtaModel.load(eta_path), leg_features
            except Exception as e:
                self.get_logger().warn(f'이동시간 예측 모델을 읽지 못했다({e}). 예측 없이 운영한다')
        self.agent = None
        # 전원: 로봇 -> 잔량(%), 저전력 여부, 충전 액션. 배터리 노드(ts_power)가 떠 있지 않으면 값이 없고, 그러면 전원을 따지지 않는다
        self.battery, self.battery_low, self.charger = {}, {}, {}
        pose_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for team_id in self.team_ids:
            team = self.site.team(team_id)
            for robot in (team['manipulator'], team['transport']):
                self.nav[robot] = ActionClient(self, NavigateToPose, f'/{robot}/navigate_to_pose', callback_group=self.group)
                self.dock[robot] = ActionClient(self, DockAtPose, f'/{robot}/dock_at_pose', callback_group=self.group)
                self.local[robot] = ActionClient(self, ExecuteLocalTask, f'/{robot}/execute_local_task', callback_group=self.group)
                self.charger[robot] = ActionClient(self, Charge, f'/{robot}/battery/charge', callback_group=self.group)
                if self.eta:
                    self.planner[robot] = ActionClient(self, ComputePathToPose, f'/{robot}/compute_path_to_pose',
                                                       callback_group=self.group)
                self.create_subscription(BatteryState, f'/{robot}/battery_state',
                                         lambda m, r=robot: self.battery.__setitem__(r, m.percentage * 100.0),
                                         pose_qos, callback_group=self.group)
                self.create_subscription(Bool, f'/{robot}/battery_low',
                                         lambda m, r=robot: self.battery_low.__setitem__(r, m.data),
                                         pose_qos, callback_group=self.group)
                self.create_subscription(
                    PoseWithCovarianceStamped, f'/{robot}/amcl_pose',
                    lambda m, r=robot: self.on_pose(r, m),
                    pose_qos, callback_group=self.group)
            self.partner[team['manipulator']], self.partner[team['transport']] = team['transport'], team['manipulator']
            self.create_subscription(LoadState, f'/{team["transport"]}/load_state',
                                     lambda m, tid=team_id: self.on_load(tid, m), 10, callback_group=self.group)
        if agent_mode not in ('OFF', 'ADVISORY', 'ASSISTED'):
            self.get_logger().error(f'모르는 agent_mode {agent_mode!r}: OFF로 뜬다')
        elif agent_mode != 'OFF':
            self.agent = AgentDesk(self, agent_mode)
        # 시뮬레이션 시험용: 검증을 통과한 조작 로봇 Agent의 후보 선호를 집기 Goal에 싣는다(설계의 ASSISTED가 하는 일 가운데
        # 이 하나만). 실제 발신자 인증이 없어 ASSISTED는 막혀 있다. 설계는 개발 모의 시험을 허용하되 그것을 인증 검증으로
        # 보고하지 말라고 한다. 그래서 ADVISORY에서만 켜지고, 켜면 기록과 기록 파일에 그렇게 남긴다
        self.sim_apply = bool(self.declare_parameter('sim_apply_candidates', False).value)
        # 비교 시험의 대조군: 관측 단계와 의견 선택은 똑같이 하되 집기 Goal에 싣지 않는다(반영의 효과만 가르려고)
        self.sim_observe_only = bool(self.declare_parameter('sim_observe_only', False).value)
        if self.sim_apply and agent_mode != 'ADVISORY':
            self.get_logger().error('sim_apply_candidates는 agent_mode가 ADVISORY일 때만 켠다: 끈다')
            self.sim_apply = False
        if self.sim_apply:
            self.get_logger().warn('[시험용] 조작 로봇 Agent의 후보 선호를 집기에 반영한다. 발신자 인증 없음, 시뮬레이션 시험 전용')
            self.record('sim_apply_candidates', enabled=True, observe_only=self.sim_observe_only,
                        note='발신자 인증 없음. 시뮬레이션 시험 전용이며 인증 검증이 아니다')
            if self.sim_observe_only:
                self.get_logger().warn('[시험용] 대조군: 관측과 의견 선택만 하고 집기에는 싣지 않는다')
        self.create_timer(1.0, self.publish, callback_group=self.group)
        for team_id in self.team_ids:
            threading.Thread(target=self.team_loop, args=(team_id,), daemon=True).start()
        self.get_logger().info(f'작업 관리 시작: 팀 {list(self.team_ids)}, 기록 {self.ledger_path}')

    def on_pose(self, robot, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.poses[robot] = (p.x, p.y)
        self.yaws[robot] = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def predict_leg(self, robot, pose):
        """이 로봇이 지금 자리에서 pose까지 가는 데 걸릴 시간의 예측: (초, 출처, 경로 길이). 예측할 수 없으면 None.
        경로는 Nav2 계획기에 묻는다. 짧게만 기다리고, 못 받으면 직선으로 가정한다(그러면 기존 방식으로 예측된다)."""
        if self.eta is None or robot not in self.poses or robot not in self.yaws:
            return None
        try:
            start = self.poses[robot] + (self.yaws[robot],)
            path, client = None, self.planner[robot]
            if client.server_is_ready():
                goal = ComputePathToPose.Goal(use_start=False)
                goal.goal.header.frame_id = 'map'
                goal.goal.pose.position.x, goal.goal.pose.position.y = float(pose[0]), float(pose[1])
                goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
                accepted, done, box = threading.Event(), threading.Event(), {}
                client.send_goal_async(goal).add_done_callback(lambda f: (box.__setitem__('handle', f.result()), accepted.set()))
                if accepted.wait(2.0) and box['handle'] is not None and box['handle'].accepted:
                    box['handle'].get_result_async().add_done_callback(lambda f: (box.__setitem__('result', f.result()), done.set()))
                    if done.wait(3.0) and box['result'].status == GoalStatus.STATUS_SUCCEEDED:
                        path = [(q.pose.position.x, q.pose.position.y) for q in box['result'].result.path.poses]
            manipulator = any(self.site.team(t)['manipulator'] == robot for t in self.team_ids)
            x = self.leg_features(start, pose, path, manipulator)
            seconds, source = self.eta.predict(x)
            return seconds, source, x[0]
        except Exception as e:                        # 예측은 참고값이다: 어떤 실패도 주행을 막지 않는다
            self.get_logger().warn(f'이동시간을 예측하지 못했다: {e}', throttle_duration_sec=30.0)
            return None

    # ── 기록과 상태 발행 ─────────────────────────────────────────────────
    def record(self, kind, **fields):
        """상태 전이 하나를 기록 파일에 남긴다(한 줄에 JSON 하나)."""
        self.ledger.write(json.dumps(dict(wall_time=round(time.time(), 3), kind=kind, **fields), ensure_ascii=False) + '\n')

    def publish(self):
        with self.lock:
            tasks = GroupTaskList(stamp=self.get_clock().now().to_msg())
            for task_id in self.order:
                t = self.tasks[task_id]
                tasks.tasks.append(GroupTask(
                    task_id=task_id, receipt_event_id=t['receipt'], object_id=t['object'], team_id=t['team'],
                    assignment_generation=t['generation'], state=t['state'], step=t['step'],
                    source_location_id=t['source'], destination_location_id=t['destination'], message=t['message']))
            corridors = CorridorStateList(stamp=tasks.stamp)
            for cid, c in sorted(self.corridors.items()):
                corridors.corridors.append(CorridorState(
                    corridor_id=cid, state=c['state'], owner_robot_id=c['owner'], active_grant_id=c['grant'],
                    corridor_revision=c['revision']))
        self.task_pub.publish(tasks)
        self.corridor_pub.publish(corridors)
        if self.agent:
            self.agent.publish()

    def set_task(self, task, state=None, step=None, message=None):
        with self.lock:
            if state is not None:
                task['state'] = state
            if step is not None:
                task['step'] = step
            if message is not None:
                task['message'] = message
            self.record('task', task_id=task['id'], object=task['object'], state=STATE_NAMES[task['state']], step=task['step'],
                        team=task['team'], destination=task['destination'], message=task['message'])
            if self.agent and state == GroupTask.STATE_ASSIGNED:
                self.agent.on_assigned(task)
        self.get_logger().info(f'[작업 {task["id"]} / {task["object"]}] {STATE_NAMES[task["state"]]} {task["step"]}'
                               + (f' — {task["message"]}' if task['message'] else ''))
        self.publish()

    # ── 입고 사건 → 작업 등록 ────────────────────────────────────────────
    def on_receipt(self, msg):
        with self.lock:
            if msg.receipt_event_id in self.receipts:
                return                                # 같은 사건을 다시 받았다: 새 작업을 만들지 않는다
            self.receipts.add(msg.receipt_event_id)
            team_id = self.site.team_of_station(msg.station_id)
            task = dict(id=f'task-{len(self.order) + 1:04d}', receipt=msg.receipt_event_id, object=msg.object_id,
                        source=msg.station_id, destination='', team='', generation=0, state=GroupTask.STATE_QUEUED,
                        step='', message='', budget={})
            self.tasks[task['id']] = task
            self.order.append(task['id'])
            self.record('receipt', receipt=msg.receipt_event_id, object=msg.object_id, station=msg.station_id, task_id=task['id'])
        if team_id is None or team_id not in self.team_ids:
            self.set_task(task, state=GroupTask.STATE_FAILED, message=f'입고 지점 {msg.station_id}을 맡는 팀이 없다')
        else:
            self.set_task(task)

    def next_queued(self, team_id, wait):
        """이 팀의 입고 지점에서 가장 먼저 등록된 대기 작업. wait초(None이면 끝없이) 기다려도 없으면 None."""
        station = self.site.team(team_id)['dock']
        end = None if wait is None else time.time() + wait
        while rclpy.ok():
            with self.lock:
                for task_id in self.order:
                    t = self.tasks[task_id]
                    if t['state'] == GroupTask.STATE_QUEUED and t['source'] == station:
                        return t
            if end is not None and time.time() > end:
                return None
            time.sleep(0.5)
        return None

    def free_slots(self, team_id):
        """비어 있고 예약도 없는 자리가 있는 첫 선반의 (선반 ID, 자리 목록)."""
        with self.lock:
            by_rack = {}
            for slot in self.site.destination_slots(team_id):
                if slot not in self.inventory and slot not in self.reserved:
                    by_rack.setdefault(self.site.rack_of(slot), []).append(slot)
        for rack in self.site.team(team_id)['slots']:
            if by_rack.get(rack):
                return rack, by_rack[rack]
        return None, []

    # ── 통로 허가 ────────────────────────────────────────────────────────
    def set_corridor(self, cid, state, owner='', grant=''):
        with self.lock:
            c = self.corridors[cid]
            c.update(state=state, owner=owner, grant=grant, revision=c['revision'] + 1)
            self.record('corridor', corridor=cid, state=CORRIDOR_NAMES[state], owner=owner, grant=grant, revision=c['revision'])
        self.get_logger().info(f'[통로 {cid}] {CORRIDOR_NAMES[state]}' + (f' ({owner}, {grant})' if owner else ''))
        self.publish()

    def grant(self, cid, robot):
        self.grant_count += 1
        self.set_corridor(cid, CorridorState.STATE_RESERVED, robot, f'grant-{self.grant_count:04d}')

    def acquire(self, requests, timeout=900.0):
        """로봇들에게 통로를 하나씩 내준다. requests는 [(로봇, 지금의 y)], 결과는 {로봇: 통로}.
        함께 요청한 로봇들의 경로가 출발 쪽에서 엇갈리지 않게, y 순서대로 통로를 맞춰 준다
        (남쪽 로봇에게 남쪽 통로). 빈 통로가 요청보다 적으면 있는 만큼만 내주고(결과에 없는 로봇은 나중에
        혼자 다시 요청한다), 하나도 없으면 생길 때까지 기다린다."""
        requests = sorted(requests, key=lambda r: r[1])
        end = time.time() + timeout
        while rclpy.ok() and time.time() < end:
            with self.lock:
                free = sorted((cid for cid, c in self.corridors.items() if c['state'] == CorridorState.STATE_FREE),
                              key=lambda cid: self.site.corridors[cid]['y'])
                if free:
                    best, best_cost = None, None
                    count = min(len(free), len(requests))
                    # 통로가 모자라면 요청 가운데 어느 로봇들에게 줄지도 함께 고른다(가장 덜 돌아가는 조합)
                    for chosen in self.combinations(requests, count):
                        for combo in self.combinations(free, count):
                            cost = sum(abs(self.site.corridors[cid]['y'] - y) for cid, (_, y) in zip(combo, chosen))
                            if best is None or cost < best_cost:
                                best, best_cost = list(zip(combo, chosen)), cost
                    for cid, (robot, _) in best:
                        self.grant(cid, robot)
                    return {robot: cid for cid, (robot, _) in best}
            time.sleep(1.0)
        return {}

    @staticmethod
    def combinations(items, count):
        """items에서 순서를 지켜 count개를 고르는 모든 경우."""
        if count == 0:
            yield ()
            return
        for i, item in enumerate(items):
            for rest in TaskManager.combinations(items[i + 1:], count - 1):
                yield (item,) + rest

    def outside(self, robot, cid):
        """위치 추정으로 볼 때 로봇이 통로 밖에 있는가(통로 끝에서 0.6 m 넘게 벗어났는가)."""
        pose, c = self.poses.get(robot), self.site.corridors[cid]
        return pose is not None and (pose[0] < c['x_min'] - 0.6 or pose[0] > c['x_max'] + 0.6)

    def in_band(self, robot, cid):
        """위치 추정으로 볼 때 로봇이 이 통로의 띠(통로 폭 + 0.3 m) 안에 있는가. 위치를 모르면 True로 둔다."""
        pose, c = self.poses.get(robot), self.site.corridors[cid]
        return pose is None or abs(pose[1] - c['y']) < c['half_width'] + 0.3

    def traverse(self, robot, cid, eastward):
        """허가받은 통로를 지나간다. 통로 안에서 주행이 실패하거나, Nav2가 막힌 통로를 피해 허가받지 않은
        다른 통로로 돌아가려 하면(통로 띠를 벗어나면) 주행을 세우고, 그 통로를 막힌 것으로 둔 뒤 다른 통로를 받는다."""
        reroutes = 0
        while rclpy.ok():
            entry, exit_point = self.site.corridor_points(cid, eastward)
            grant = self.corridors[cid]['grant']
            if not self.navigate(robot, entry):
                if robot in self.halted:
                    return False                      # 세운 것이다: 통로 상태는 그대로 둔다
                # 통로에 들어가기 전이다. 밖에 있는 것이 확인되면 허가를 돌려준다
                self.set_corridor(cid, CorridorState.STATE_FREE if self.outside(robot, cid) else CorridorState.STATE_BLOCKED_UNKNOWN)
                return False
            self.set_corridor(cid, CorridorState.STATE_OCCUPIED, robot, grant)
            # 통로 구간(약 6.4 m)은 정상이면 40초 안팎이다. 150초를 넘기면 막힌 것으로 본다
            if self.navigate(robot, exit_point, attempts=1, keep=lambda: self.in_band(robot, cid), timeout=150.0):
                if self.outside(robot, cid):
                    self.set_corridor(cid, CorridorState.STATE_FREE)
                else:                                 # 도착했다는데 위치 추정은 아직 안이다: 비었다고 확정하지 않는다
                    self.set_corridor(cid, CorridorState.STATE_BLOCKED_UNKNOWN)
                return True
            if robot in self.halted:
                return False                          # 세운 것이다: 로봇이 통로 안에 있으므로 점유 상태로 둔다
            self.get_logger().warn(f'{robot}: 통로 {cid}를 지나지 못했다(막혔거나 다른 통로로 벗어나려 했다) — 막힌 것으로 둔다')
            self.set_corridor(cid, CorridorState.STATE_BLOCKED_UNKNOWN)
            reroutes += 1
            self.record('retry', robot=robot, what='reroute', used=reroutes, limit=LIMITS['reroute'], corridor=cid)
            if reroutes > LIMITS['reroute']:
                return False
            if not self.outside(robot, cid) and not self.navigate(robot, entry):     # 통로 안이면 들어온 쪽으로 물러난다
                return False
            granted = self.acquire([(robot, self.poses.get(robot, entry)[1])])
            if robot not in granted:
                return False
            cid = granted[robot]
        return False

    # ── 전원 ────────────────────────────────────────────────────────────
    def team_low(self, team_id):
        """팀에서 저전력인 로봇들(배터리 감시 노드의 판정)."""
        team = self.site.team(team_id)
        return [r for r in (team['manipulator'], team['transport']) if self.battery_low.get(r)]

    def ensure_charged(self, team_id, waiting=None):
        """팀에 저전력 로봇이 있으면 두 로봇 모두 CHARGE_TARGET까지 충전한다. 로봇이 대기 위치(= 충전 자리)에 있을 때 부른다.
        저전력이 없으면 바로 True. waiting은 그동안 기다리는 작업(사유를 붙여 둔다)."""
        low = self.team_low(team_id)
        if not low:
            return True
        team = self.site.team(team_id)
        robots = (team['manipulator'], team['transport'])
        percent = lambda: {r: (None if r not in self.battery else round(self.battery[r], 1)) for r in robots}   # noqa: E731
        self.record('charge', team=team_id, phase='start', low=low, percent=percent(), target=CHARGE_TARGET)
        self.get_logger().warn(f'[{team_id}] 저전력({", ".join(low)}): 다음 회차 전에 {CHARGE_TARGET:.0f}%까지 충전한다 — 지금 {percent()}')
        if waiting is not None:
            self.set_task(waiting, message=f'충전 대기({", ".join(low)} 저전력)')
        detail = {}

        def charge(robot):
            response = self.call(self.charger[robot], Charge.Goal(target_percent=CHARGE_TARGET), 900.0)
            if response is None or response == 'stopped':
                detail[robot] = '충전 서버가 응답하지 않았다'
                return False
            detail[robot] = response.result.message
            return response.result.status == Charge.Result.STATUS_SUCCEEDED

        ok = self.together(*[lambda r=r: charge(r) for r in robots])
        self.record('charge', team=team_id, phase='done', ok=ok, percent=percent(), detail=detail)
        if waiting is not None:
            self.set_task(waiting, message='')
        if not ok:
            self.get_logger().error(f'[{team_id}] 충전 실패: {detail}')
        return ok

    # ── 적재 감시 ────────────────────────────────────────────────────────
    def on_load(self, team_id, msg):
        """운송 로봇(A)이 내는 적재 판정을 본다. 이동 중에 실은 물품이 사라졌거나(LOST) 판정 불가(UNKNOWN)가
        이어지면 팀의 주행을 세운다(설계 9.1절: 적재 UNKNOWN/LOST → 그룹 보류). 인계 중의 변화는 확인 절차가 다룬다."""
        team = self.site.team(team_id)
        if self.in_handover.get(team_id) or team['transport'] in self.halted:
            self.load_unknown_since.pop(team_id, None)
            return
        carried = [(i, oid, s) for i, (oid, s) in enumerate(zip(msg.slot_object_ids, msg.slot_states)) if oid]
        lost = [f'{oid}(자리 {i})' for i, oid, s in carried if s == LoadState.SLOT_LOST]
        unknown = [f'{oid}(자리 {i})' for i, oid, s in carried if s == LoadState.SLOT_UNKNOWN]
        reason = ''
        if lost:
            reason = f'운송 중 적재 이상: {", ".join(lost)}가 적재함에서 사라졌다'
        elif unknown:
            since = self.load_unknown_since.setdefault(team_id, time.time())
            if time.time() - since > LOAD_UNKNOWN_HOLD:
                reason = f'운송 중 적재 판정 불가: {", ".join(unknown)}'
        else:
            self.load_unknown_since.pop(team_id, None)
        if reason:
            for robot in (team['manipulator'], team['transport']):
                self.halted[robot] = reason
            self.record('load_alarm', team=team_id, robot=team['transport'], reason=reason)
            self.get_logger().error(f'[{team_id}] {reason} — 팀의 주행을 세운다')

    # ── 로봇에게 지시하기 ────────────────────────────────────────────────
    def call(self, client, goal, timeout, keep=None):
        """액션 Goal을 보내고 끝날 때까지 기다린다. 결과(상태·결과 메시지를 가진 응답) 또는 None.
        keep을 주면 기다리는 동안 0.5초마다 불러 보고, False를 돌려주면 Goal을 취소하고 'stopped'를 돌려준다."""
        if not client.wait_for_server(timeout_sec=30.0):
            return None
        accepted, done, box = threading.Event(), threading.Event(), {}
        future = client.send_goal_async(goal)
        future.add_done_callback(lambda f: (box.__setitem__('handle', f.result()), accepted.set()))
        if not accepted.wait(20.0) or box['handle'] is None or not box['handle'].accepted:
            return None
        result = box['handle'].get_result_async()
        result.add_done_callback(lambda f: (box.__setitem__('result', f.result()), done.set()))
        end = time.time() + timeout
        while not done.wait(0.5):
            if keep is not None and not keep():
                box['handle'].cancel_goal_async()
                done.wait(10.0)
                return 'stopped'
            if time.time() > end:
                box['handle'].cancel_goal_async()
                return None
        return box['result']

    def navigate(self, robot, pose, attempts=3, keep=None, timeout=300.0):
        """Nav2로 pose = (x, y, yaw)까지 간다. 중단되면 몇 번 다시 보낸다.
        keep을 주면 주행 중 계속 확인해, False가 되는 순간 주행을 취소하고 False를 돌려준다(다시 보내지 않는다)."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'             # 시각은 0으로 둔다(= 가장 최근 변환 사용)
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose[0]), float(pose[1])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        for attempt in range(attempts):
            if robot in self.halted:
                return False
            predicted = self.predict_leg(robot, pose)
            started = self.get_clock().now()
            response = self.call(self.nav[robot], goal, timeout, lambda: robot not in self.halted and (keep is None or keep()))
            ok = response is not None and response != 'stopped' and response.status == GoalStatus.STATUS_SUCCEEDED
            if predicted is not None:
                # 걸린 시간은 시뮬레이션 시각으로 잰다(모델을 그렇게 학습했다)
                self.record('leg', robot=robot, goal=[round(float(v), 2) for v in pose], success=ok,
                            actual_s=round((self.get_clock().now() - started).nanoseconds / 1e9, 2),
                            predicted_s=round(predicted[0], 2), predicted_by=predicted[1], path_length=round(predicted[2], 2))
            if response == 'stopped':
                return False
            if ok:
                return True
            self.get_logger().warn(f'{robot}: ({pose[0]:.2f}, {pose[1]:.2f})로의 주행이 끝나지 못했다 ({attempt + 1}/{attempts})')
            time.sleep(3.0)
        return False

    def dock_at(self, robot, target, edge, tolerance=0.0):
        """정밀 정차 서버로 target = (x, y, yaw)에 선다. edge는 정차 기준선."""
        goal = DockAtPose.Goal(task_id='ops', location_id=f'{robot}@({target[0]:.2f},{target[1]:.2f})')
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.pose.position.x, goal.target_pose.pose.position.y = float(target[0]), float(target[1])
        goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w = math.sin(target[2] / 2), math.cos(target[2] / 2)
        goal.reference_edge = [Point(x=float(edge[0][0]), y=float(edge[0][1])), Point(x=float(edge[1][0]), y=float(edge[1][1]))]
        goal.position_tolerance_m = tolerance
        if robot in self.halted:
            return False
        response = self.call(self.dock[robot], goal, 180.0, lambda: robot not in self.halted)
        return (response is not None and response != 'stopped' and response.status == GoalStatus.STATUS_SUCCEEDED
                and response.result.status == DockAtPose.Result.STATUS_SUCCEEDED)

    def arrive(self, robot, park, edge):
        """접근 시작점까지 주행한 뒤 정밀 정차한다. 정차에 실패하면 접근 시작점으로 돌아가 다시 한다."""
        for attempt in range(1 + LIMITS['dock']):
            if self.navigate(robot, self.site.standoff(park)) and self.dock_at(robot, park, edge):
                return True
            self.record('retry', robot=robot, what='dock', used=attempt + 1, limit=LIMITS['dock'])
            self.get_logger().warn(f'{robot}: 정차에 실패했다 ({attempt + 1}/{1 + LIMITS["dock"]})')
        return False

    def leave(self, robot, park, edge):
        """정차 자세에서 접근 시작점까지 곧게 후진한다."""
        return self.dock_at(robot, self.site.standoff(park), edge, tolerance=0.05)

    def manipulate(self, robot, task, operation, target=(0.0, 0.0, 0.0), container=None, perception=False, approach=0.0,
                   preference=None):
        """조작 하나를 로봇의 실행기(A)에 맡긴다. 실행기는 두 로봇의 인계 잠금·실제 정지를 확인한 뒤에만 조작 서버(C)에
        넘기고, 실행 중에도 그 조건을 감시한다. 결과: dict(ok, answered, error, phase, holding, message).
        answered가 False면 조작 결과를 믿을 수 없는 것이다(응답 없음, 시작 거절, 실행 중 조건이 깨져 중단)."""
        goal = ExecuteLocalTask.Goal(task_id=task['id'], object_id=task['object'], kind=ExecuteLocalTask.Goal.KIND_MANIPULATE,
                                     partner_robot_id=self.partner.get(robot, ''), operation=operation,
                                     use_perception=perception or container is not None, approach_height_m=approach)
        goal.target_pose.header.frame_id = 'base_link'
        goal.target_pose.pose.position.x, goal.target_pose.pose.position.y, goal.target_pose.pose.position.z = map(float, target)
        goal.target_pose.pose.orientation.w = 1.0
        if preference is not None:
            goal.has_candidate_preference = True
            goal.preferred_candidate_id = preference['candidate_id']
            goal.candidate_set_id = preference['candidate_set_id']
            goal.candidate_proposal_id = preference['proposal_id']
            goal.candidate_scene_revision = preference['scene_revision']
        if container is not None:
            goal.container_pose.header.frame_id = 'base_link'
            p = goal.container_pose.pose
            p.position.x, p.position.y, p.position.z = map(float, container[:3])
            p.orientation.z, p.orientation.w = math.sin(container[3] / 2), math.cos(container[3] / 2)
        response = self.call(self.local[robot], goal, 260.0)
        unknown = dict(ok=False, answered=False, error=0, phase='', holding=ManipulateObject.Result.HOLDING_UNKNOWN)
        if response is None or response == 'stopped':
            return dict(unknown, message='로봇의 실행기가 응답하지 않았다')
        r = response.result
        if r.manipulation_status == 0 or r.error_code == ExecuteLocalTask.Result.ERROR_INTERLOCK_TRIPPED:
            # 실행기가 조작을 시작하지 않았거나(잠금·정지·상대 상태 조건), 실행 중 조건이 깨져 중단시켰다
            self.record('interlock', robot=robot, task_id=task['id'], error=r.error_code, message=r.message)
            return dict(unknown, message=f'실행기: {r.message}')
        ok = response.status == GoalStatus.STATUS_SUCCEEDED and r.status == ExecuteLocalTask.Result.STATUS_SUCCEEDED
        return dict(ok=ok, answered=True, error=r.manipulation_error_code, phase=r.failed_phase, holding=r.tool_holding, message=r.message,
                    candidate=r.grasp_candidate, grasp_yaw=r.grasp_yaw_rad)

    def local_task(self, robot, kind, task_id='ops', **fields):
        """조작이 아닌 로컬 작업(잠금·해제·적재 확인)을 로봇의 실행기에 맡긴다. 결과: (성공, 설명)."""
        response = self.call(self.local[robot], ExecuteLocalTask.Goal(task_id=task_id, kind=kind, **fields), 30.0)
        if response is None or response == 'stopped':
            return False, '로봇의 실행기가 응답하지 않았다'
        r = response.result
        return response.status == GoalStatus.STATUS_SUCCEEDED and r.status == ExecuteLocalTask.Result.STATUS_SUCCEEDED, r.message

    def handover(self, team_id, begin):
        """인계 잠금을 건다(begin) / 푼다. 두 로봇 모두에 한다. 거는 것은 각 로봇의 실제 정지가 확인돼야 성공이고,
        푸는 것은 조작 로봇의 팔이 접힌 것이 확인돼야 성공이다(판단은 로봇의 실행기가 한다)."""
        team = self.site.team(team_id)
        if begin:
            self.transfer_count += 1
            self.in_handover[team_id] = True
        transfer = f'{team_id}-x{self.transfer_count:04d}'
        kind = ExecuteLocalTask.Goal.KIND_LOCK if begin else ExecuteLocalTask.Goal.KIND_UNLOCK
        for robot in (team['manipulator'], team['transport']):
            ok, message = self.local_task(robot, kind, transfer_id=transfer)
            self.record('handover', team=team_id, robot=robot, transfer_id=transfer, action='lock' if begin else 'unlock',
                        ok=ok, message=message)
            if not ok:
                self.get_logger().error(f'[{team_id}] {robot}: 인계 잠금 {"설정" if begin else "해제"} 실패 — {message}')
                return False
        if not begin:
            self.in_handover[team_id] = False
        return True

    def confirm_load(self, robot, task, slot, state):
        """운송 로봇의 적재함 slot번 자리가 state(실림/비었음)인지 그 로봇의 실행기에 확인시킨다. 결과: (성공, 설명)."""
        ok, message = self.local_task(robot, ExecuteLocalTask.Goal.KIND_CONFIRM_LOAD, task_id=task['id'], object_id=task['object'],
                                      slot_index=slot, expected_load_state=state)
        self.record('load_confirm', robot=robot, task_id=task['id'], slot=slot,
                    expected='STOWED' if state == LoadState.SLOT_STOWED else 'EMPTY', ok=ok, message=message)
        return ok, f'적재 확인 실패: {message}'

    def stow(self, robot, task):
        """팔을 접는다(복구 절차의 한 단계)."""
        return self.manipulate(robot, task, ManipulateObject.Goal.OPERATION_STOW)['ok']

    def spend(self, task, kind):
        """작업의 추가 시도 예산을 한 번 쓴다. 남아 있지 않으면 False."""
        used = task['budget'].get(kind, 0) + 1
        if used > LIMITS[kind]:
            return False
        task['budget'][kind] = used
        self.record('retry', task_id=task['id'], what=kind, used=used, limit=LIMITS[kind])
        return True

    def observe_for_preference(self, robot, task, target):
        """시험용 모드의 집기 앞 단계: 관측만 하고(OBSERVE), 그동안 도착한 후보 선호를 고른다. 선호 dict 또는 None.
        관측이 실패해도 집기는 그대로 한다(집기 Goal이 스스로 다시 관측한다)."""
        started = time.monotonic()
        r = self.manipulate(robot, task, ManipulateObject.Goal.OPERATION_OBSERVE, target, perception=True)
        if not r['ok']:
            self.record('candidate_preference', task_id=task['id'], robot=robot, applied=False, why='OBSERVE_FAILED',
                        message=r['message'])
            return None
        preference, why = self.agent.preference_for(robot, task['id'], started)
        if preference is not None and self.sim_observe_only:
            why = 'OBSERVE_ONLY'                  # 대조군: 실을 수 있었지만 싣지 않는다
        self.record('candidate_preference', task_id=task['id'], robot=robot,
                    applied=preference is not None and not self.sim_observe_only, why=why,
                    proposal_id=(preference or {}).get('proposal_id', ''), candidate_id=(preference or {}).get('candidate_id', ''),
                    candidate_set_id=(preference or {}).get('candidate_set_id', ''),
                    waited_s=round(time.monotonic() - started, 2))
        return None if self.sim_observe_only else preference

    def pick(self, robot, task, target, container=None, perception=False, before=None):
        """집는다. 실패하면 원인에 맞는 복구를 예산 안에서 반복한다. 결과: (성공, 실패 사유, 팔이 비어 안전한가).
        before: 시도마다 집기 Goal 앞에 부르는 함수. 후보 선호(dict) 또는 None을 돌려준다(시험용 모드)."""
        R = ManipulateObject.Result
        while rclpy.ok():
            preference = before() if before else None
            r = self.manipulate(robot, task, ManipulateObject.Goal.OPERATION_PICK, target, container, perception,
                                preference=preference)
            if before:
                self.record('grasp_result', task_id=task['id'], robot=robot, ok=r['ok'], error=r['error'], phase=r['phase'],
                            requested=(preference or {}).get('candidate_id', ''), used=r.get('candidate', ''),
                            grasp_yaw_deg=round(math.degrees(r.get('grasp_yaw', 0.0)), 1))
            if r['ok']:
                return True, '', False
            if not r['answered']:
                return False, r['message'], False
            if r['holding'] != R.HOLDING_NO:
                # 물고 있거나 알 수 없다: 물체가 어디 있는지 확정할 수 없으므로 자동으로 다시 하지 않는다
                return False, f'{r["message"]} (보유 상태: {HOLDING_NAMES.get(r["holding"], "?")})', False
            kind = {R.ERROR_NO_DETECTION: 'reobserve', R.ERROR_GRASP_FAILED: 'grasp', R.ERROR_MOTION: 'motion'}.get(r['error'])
            if kind is None or not self.spend(task, kind):
                why = r['message'] + ('' if kind is None else f' — {KIND_NAMES[kind]} 예산 {LIMITS[kind]}회를 다 썼다')
                return False, why, self.stow(robot, task)       # 물고 있지 않으므로 팔만 접으면 안전하다
            self.set_task(task, state=GroupTask.STATE_RETRY_PENDING,
                          message=f'{KIND_NAMES[kind]} {task["budget"][kind]}/{LIMITS[kind]}: {r["message"]}')
            if not self.stow(robot, task):
                return False, '복구하려고 팔을 접다가 실패했다', False
            self.set_task(task, state=GroupTask.STATE_RUNNING, message='')
        return False, '종료 중', False

    def place(self, robot, task, target, container=None, approach=0.0):
        """놓는다. 결과: (성공, 실패 사유, 팔이 비어 안전한가)."""
        R = ManipulateObject.Result
        while rclpy.ok():
            r = self.manipulate(robot, task, ManipulateObject.Goal.OPERATION_PLACE, target, container, approach=approach)
            if r['ok']:
                return True, '', True
            if not r['answered']:
                return False, r['message'], False
            if r['holding'] == R.HOLDING_NO and r['phase'] in ('RETREAT', 'RETRACT', 'STOW'):
                # 놓은 뒤 물러나다 실패했다: 물체는 놓였다. 팔만 다시 접는다
                self.get_logger().warn(f'{robot}: 놓은 뒤 {r["phase"]} 단계가 실패했다 — 팔만 다시 접는다')
                if self.stow(robot, task):
                    return True, '', True
                return False, '놓은 뒤 팔을 접지 못했다', False
            if r['holding'] == R.HOLDING_YES and r['phase'] in ('OBSERVE', 'DETECT', 'CARRY', 'APPROACH', 'DESCEND'):
                kind = 'reobserve' if r['error'] == R.ERROR_NO_DETECTION else 'place'
                if not self.spend(task, kind):
                    return False, f'{r["message"]} — {KIND_NAMES[kind]} 예산 {LIMITS[kind]}회를 다 썼다. 물체를 든 채 멈춘다', False
                self.set_task(task, state=GroupTask.STATE_RETRY_PENDING,
                              message=f'{KIND_NAMES[kind]} {task["budget"][kind]}/{LIMITS[kind]}: {r["message"]}')
                time.sleep(2.0)
                self.set_task(task, state=GroupTask.STATE_RUNNING, message='')
                continue                             # 든 채로 처음부터 다시 놓는다
            return False, f'{r["message"]} (보유 상태: {HOLDING_NAMES.get(r["holding"], "?")})', False
        return False, '종료 중', False

    def together(self, *jobs):
        """여러 일을 동시에 하고 모두 성공했는지 돌려준다."""
        results = [False] * len(jobs)

        def run(i, job):
            results[i] = bool(job())

        threads = [threading.Thread(target=run, args=(i, job)) for i, job in enumerate(jobs)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        return all(results)

    def cross(self, team_id, eastward, manip_then, transport_then):
        """두 로봇이 통로를 하나씩 받아 건넌다. 빈 통로가 둘이면 동시에, 하나뿐이면 차례로 건넌다.
        건넌 뒤의 일(정차 등)은 조작 로봇이 먼저 하고, 운송 로봇은 그것이 끝나기를 기다렸다가 한다(도착지에서
        두 경로가 엇갈리기 때문). 기다릴 때는 통로 출구에서 비켜선다: 출구에 서 있으면 뒤따라 같은 통로로 온
        로봇이 나오지 못한다(실제로 그렇게 막혀, 멀쩡한 통로가 막힌 것으로 처리된 적이 있다)."""
        team = self.site.team(team_id)
        m, t = team['manipulator'], team['transport']
        granted = self.acquire([(r, self.poses.get(r, (0.0, 0.0))[1]) for r in (m, t)])
        if not granted:
            return False
        manip_done, manip_ok = threading.Event(), [False]

        def through(robot):
            cid = granted.get(robot)
            if cid is None:                           # 통로가 모자라 아직 못 받았다: 빌 때까지 기다려 받는다
                cid = self.acquire([(robot, self.poses.get(robot, (0.0, 0.0))[1])]).get(robot)
            return cid is not None and self.traverse(robot, cid, eastward)

        def manip_job():
            try:
                manip_ok[0] = through(m) and manip_then()
            finally:
                manip_done.set()
            return manip_ok[0]

        def transport_job():
            if not through(t):
                return False
            if not manip_done.is_set():
                # 출구에서 2 m 더 나아가 옆으로 1 m 비켜서 기다린다(조작 로봇이 갈 쪽의 반대편으로)
                pose, other = self.poses.get(t), self.poses.get(m)
                if pose is not None:
                    side = 1.0 if (other is None or other[1] <= pose[1]) else -1.0
                    self.navigate(t, (pose[0] + (2.0 if eastward else -2.0), pose[1] + side, 0.0 if eastward else math.pi), attempts=1)
            manip_done.wait()
            return manip_ok[0] and transport_then()

        return self.together(manip_job, transport_job)

    # ── 팀 한 조의 작업 흐름 ─────────────────────────────────────────────
    def team_loop(self, team_id):
        team = self.site.team(team_id)
        m, t = team['manipulator'], team['transport']
        source = {r: self.site.source_dock(team_id, r) for r in (m, t)}
        tray_at_source = self.site.tray(source[m][0], source[t][0])
        PICK_FROM_TABLE = self.site.table_pick(team_id)
        docked = False
        while rclpy.ok():
            first = self.next_queued(team_id, None)
            if first is None:
                return
            # 대기 위치(충전 자리)에 있을 때만 전원을 본다. 저전력이면 충전부터 한다
            if not docked and not self.ensure_charged(team_id, first):
                return self.stop_team(team_id, [], '충전하지 못했다')
            rack, slots = self.free_slots(team_id)
            if rack is None:
                self.set_task(first, state=GroupTask.STATE_FAILED, message='목적지에 빈 자리가 없다')
                continue
            if not docked:
                self.get_logger().info(f'[{team_id}] 입고 도크로 간다')
                if not (self.arrive(m, *source[m]) and self.arrive(t, *source[t])):
                    self.set_task(first, state=GroupTask.STATE_FAILED, message='입고 도크에 정차하지 못했다')
                    return self.stop_team(team_id)
                docked = True

            # 인계 잠금: 두 로봇의 구동을 잠그고 실제 정지를 확인한 뒤에만 팔을 움직인다
            if not self.handover(team_id, True):
                self.set_task(first, state=GroupTask.STATE_FAILED, message='인계 잠금(실제 정지 확인)에 실패했다')
                return self.stop_team(team_id)

            # 싣기: 적재함이 차거나, 선반의 빈 자리만큼 실었거나, 기다려도 다음 상자가 없을 때까지
            loaded, hold = [], ''
            while len(loaded) < min(self.tray_capacity, len(slots)):
                task = self.next_queued(team_id, None if not loaded else self.load_wait)
                if task is None:
                    break
                with self.lock:
                    task.update(team=team_id, generation=task['generation'] + 1, destination=slots[len(loaded)])
                    self.reserved[task['destination']] = task['id']
                self.set_task(task, state=GroupTask.STATE_ASSIGNED)
                self.set_task(task, state=GroupTask.STATE_RUNNING, step='LOAD')
                with self.lock:
                    self.picking[m] = (task['object'], time.monotonic())
                try:
                    before = (lambda: self.observe_for_preference(m, task, PICK_FROM_TABLE)) if self.sim_apply else None
                    ok, why, safe = self.pick(m, task, PICK_FROM_TABLE, perception=True, before=before)
                finally:
                    with self.lock:
                        self.picking.pop(m, None)
                if ok:
                    ok, why, safe = self.place(m, task, self.site.tray_slot(tray_at_source, len(loaded), lift=0.01), container=tray_at_source)
                if ok:
                    # 놓았다는 보고만으로 실렸다고 보지 않는다: 운송 로봇이 그 자리에 물품이 있는지 확인한다
                    ok, why = self.confirm_load(t, task, len(loaded), LoadState.SLOT_STOWED)
                    safe = False                     # 놓았는데 확인되지 않는다: 물품이 어디 있는지 확정할 수 없다
                if ok:
                    loaded.append((task, len(loaded)))
                    self.set_task(task, step='LOADED')
                    continue
                self.set_task(task, state=GroupTask.STATE_FAILED, message=f'싣기 실패: {why}')
                if not safe:
                    return self.stop_team(team_id, [x for x, _ in loaded])
                # 팔은 비었고 접혔다. 그 물체는 작업대에 남았을 것이라 다음 상자를 받을 수 없다: 이 입고 지점을 보류한다
                hold = f'{task["id"]}({task["object"]})를 싣지 못해 입고 지점 {team["dock"]}을 보류한다'
                break

            at_dest = False
            if loaded:
                # 운송: 도크에서 물러나 통로를 건너 목적지 선반 앞에 선다
                for task, _ in loaded:
                    self.set_task(task, step='TRANSPORT')
                dest = {r: self.site.dest_dock(team_id, r, rack) for r in (m, t)}
                ok = self.handover(team_id, False) and self.leave(m, *source[m]) and self.leave(t, *source[t])
                docked = False
                ok = ok and self.cross(team_id, True, lambda: self.arrive(m, *dest[m]), lambda: self.arrive(t, *dest[t]))
                if not ok:
                    return self.stop_team(team_id, [x for x, _ in loaded], '목적지까지 가지 못했다')
                at_dest = True
                if not self.handover(team_id, True):
                    return self.stop_team(team_id, [x for x, _ in loaded], '목적지에서 인계 잠금(실제 정지 확인)에 실패했다')

                # 내려놓기: 적재함의 자리에서 집어 예약한 선반 자리에 놓는다. 놓였다는 결과가 온 뒤에만 재고를 고친다
                tray_at_dest = self.site.tray(dest[m][0], dest[t][0])
                for position, (task, index) in enumerate(loaded):
                    self.set_task(task, step='UNLOAD')
                    ok, why, safe = self.pick(m, task, self.site.tray_slot(tray_at_dest, index), container=tray_at_dest)
                    if ok:
                        ok, why = self.confirm_load(t, task, index, LoadState.SLOT_EMPTY)
                        safe = False                 # 집었다는데 적재함의 그 자리가 비지 않았다: 모순이라 더 진행하지 않는다
                    if ok:
                        ok, why, safe = self.place(m, task, self.site.shelf_place(team_id, task['destination']), approach=SHELF_APPROACH)
                    if not ok:
                        self.set_task(task, state=GroupTask.STATE_FAILED, message=f'내려놓기 실패: {why}')
                        if not safe:
                            return self.stop_team(team_id, [x for x, _ in loaded[position + 1:]])
                        hold = hold or f'{task["id"]}({task["object"]})가 적재함에 남아 입고 지점 {team["dock"]}을 보류한다'
                        continue                     # 팔은 비었다: 나머지 물품은 계속 내려놓는다
                    with self.lock:
                        self.inventory[task['destination']] = task['object']
                        self.reserved.pop(task['destination'], None)
                        self.record('inventory', slot=task['destination'], object=task['object'], task_id=task['id'])
                    self.set_task(task, state=GroupTask.STATE_COMPLETED, step='DONE')
                ok = self.handover(team_id, False) and self.leave(m, *dest[m]) and self.leave(t, *dest[t])
            else:
                ok = True

            # 복귀: 기다리는 작업이 있으면 입고 도크로, 없거나 입고 지점이 보류됐으면 대기 위치로
            # 저전력이면 입고 도크로 바로 가지 않고 대기 위치로 돌아가 충전한 뒤 다음 회차를 시작한다
            more = not hold and self.next_queued(team_id, 0.0) is not None and not self.team_low(team_id)
            go_home = (lambda: self.navigate(m, self.site.home(team_id, m)), lambda: self.navigate(t, self.site.home(team_id, t)))
            if at_dest and more:
                ok = ok and self.cross(team_id, False, lambda: self.arrive(m, *source[m]), lambda: self.arrive(t, *source[t]))
                docked = ok
            elif at_dest:
                ok = ok and self.cross(team_id, False, *go_home)
            elif hold:                               # 아무것도 싣지 못하고 입고 도크에 서 있다
                ok = self.handover(team_id, False) and self.leave(m, *source[m]) and self.leave(t, *source[t]) and go_home[0]() and go_home[1]()
                docked = False
            if not ok:
                return self.stop_team(team_id, [], '복귀하지 못했다')
            self.record('trip_done', team=team_id, returned_to='source_dock' if (at_dest and more) else 'home')
            self.get_logger().info(f'[{team_id}] 회차 끝: {"다음 작업을 위해 입고 도크에 섰다" if (at_dest and more) else "대기 위치로 돌아왔다"}')
            if hold:
                # 보류: 이 팀은 여기서 멈춘다. 남은 대기 작업은 그대로 두고 사유를 붙인다
                station = team['dock']
                for task_id in list(self.order):
                    task = self.tasks[task_id]
                    if task['state'] == GroupTask.STATE_QUEUED and task['source'] == station:
                        self.set_task(task, message='입고 지점 보류 중')
                self.stopped[team_id] = hold
                self.record('station_hold', team=team_id, station=station, reason=hold)
                self.get_logger().error(f'[{team_id}] {hold}. 로봇은 대기 위치로 돌아왔다. 사람이 확인해야 한다')
                return

    def stop_team(self, team_id, tasks=(), message='앞 단계가 실패해 중단했다'):
        """팀을 멈춘다. 진행 중이던 작업은 FAILED로 두고, 예약은 풀지 않는다(물체가 어디 있는지 확정할 수 없다)."""
        message = self.halted.get(self.site.team(team_id)['transport'], message)     # 적재 이상으로 세운 것이면 그 사유
        for task in tasks:
            self.set_task(task, state=GroupTask.STATE_FAILED, message=message)
        self.stopped[team_id] = message
        self.record('team_stopped', team=team_id, reason=message)
        self.get_logger().error(f'[{team_id}] 팀을 멈춘다. 복구 절차가 아직 없어 사람이 확인해야 한다')


def main():
    rclpy.init()
    node = TaskManager()
    executor = MultiThreadedExecutor(num_threads=8)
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
