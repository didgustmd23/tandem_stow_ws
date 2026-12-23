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
  - 입력의 발신자를 인증하지 않는다. 상식 검사(input_guard.py)만 한다: 정해 둔 노드 밖의 발행자가 보이거나 내용이
    맞지 않으면 그 입력을 믿지 않고 멈춘다(로봇 입력 → 그 팀의 주행을 세움, 입고 → 입고 등록을 멈춤). 다시 띄울 때까지.
"""
import json
import math
import os
import sys
import threading
import time
import types
import uuid

import yaml

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool

from ts_interfaces.action import Charge, DockAtPose, ExecuteLocalTask, ManipulateObject
from ts_interfaces.msg import (ActuationState, CorridorState, CorridorStateList, FailureEvent, FailureEventList, GroupTask,
                               GroupTaskList, HoldStatus, HoldStatusList, LoadState, OperationMode, ReceiptEvent,
                               FleetRobotList, RobotSummary, TimeValidity)
from ts_interfaces.srv import (CancelTask, CheckAssignment, PostActionRelease, QueryExecution, RequestHold, RequestResumeReview,
                               ReloadLayout, RequestSafeStop, SetCorridorWeight, SetDriveLock, SupervisorRestart)
from ts_operations import auth_state
from ts_operations import corridor_policy
from ts_operations import fleet as fleet_mod
from ts_operations import holds as hb
from ts_operations import input_guard
from ts_operations import locations as loc_mod
from ts_operations import ledger_store
from ts_operations import post_action as pa
from ts_operations.agent_desk import AgentDesk
from ts_operations.site import SHELF_APPROACH, Site, reobserve_park
from ts_operations.time_gate import Freshness, boottime

LATCHED = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATE_NAMES = {GroupTask.STATE_QUEUED: 'QUEUED', GroupTask.STATE_ASSIGNED: 'ASSIGNED', GroupTask.STATE_RUNNING: 'RUNNING',
               GroupTask.STATE_COMPLETED: 'COMPLETED', GroupTask.STATE_FAILED: 'FAILED', GroupTask.STATE_CANCELED: 'CANCELED',
               GroupTask.STATE_RETRY_PENDING: 'RETRY_PENDING'}
# 추가 시도 예산(작업 하나당, 설계 9.2절의 초깃값). 처음 시도는 세지 않는다.
CHARGE_TARGET = 90.0                         # 저전력이면 이 잔량(%)까지 충전하고 다음 회차를 시작한다
LOAD_UNKNOWN_HOLD = 3.0                      # 운송 중 적재 판정 불가가 이만큼 이어지면 팀을 세운다(벽시계 초)
TERMINAL_EXEC = ('SUCCEEDED', 'FAILED', 'REJECTED', 'CANCELED', 'UNCERTAIN')   # 실행기 원장의 끝난 상태
HANDOVER_GRACE = 2.0                         # 인계 잠금을 푼 뒤 이만큼은 적재 대조를 하지 않는다(그 전에 보낸 판정이 늦게 올 수 있다)
LIMITS = {'reobserve': 3, 'grasp': 2, 'motion': 2, 'place': 2, 'dock': 2, 'reroute': 2, 'reobserve_move': 2}
KIND_NAMES = {'reobserve': '재관측', 'grasp': '집기 재시도', 'motion': '동작 재시도', 'place': '놓기 재시도',
              'reobserve_move': '재관측 이동'}
NEED_MOVE = 'NEED_REOBSERVATION_MOVE'        # pick()의 실패 사유: 차체를 옮긴 뒤 다시 봐야 한다(설계 9.7절)
REOBSERVE_MOVE_MAX = 0.35                     # 재관측 이동으로 옮길 수 있는 최대 거리(m). 넘으면 옮기지 않는다
HOLDING_NAMES = {ManipulateObject.Result.HOLDING_YES: '물고 있음', ManipulateObject.Result.HOLDING_NO: '물고 있지 않음',
                 ManipulateObject.Result.HOLDING_UNKNOWN: '알 수 없음'}
OPERATION_NAMES = {ManipulateObject.Goal.OPERATION_PICK: 'PICK', ManipulateObject.Goal.OPERATION_PLACE: 'PLACE',
                   ManipulateObject.Goal.OPERATION_STOW: 'STOW', ManipulateObject.Goal.OPERATION_OBSERVE: 'OBSERVE'}
LOCAL_KIND_NAMES = {ExecuteLocalTask.Goal.KIND_LOCK: 'LOCK', ExecuteLocalTask.Goal.KIND_UNLOCK: 'UNLOCK',
                    ExecuteLocalTask.Goal.KIND_CONFIRM_LOAD: 'CONFIRM_LOAD', ExecuteLocalTask.Goal.KIND_MANIPULATE: 'MANIPULATE'}
CORRIDOR_NAMES = {CorridorState.STATE_FREE: 'FREE', CorridorState.STATE_RESERVED: 'RESERVED',
                  CorridorState.STATE_OCCUPIED: 'OCCUPIED', CorridorState.STATE_BLOCKED_UNKNOWN: 'BLOCKED_UNKNOWN'}


def station_topic(station_id):
    """입고 지점 작업대 점유 토픽(std_msgs/Bool). ROS 이름에는 '-'를 쓸 수 없어 IB-01 → /inbound/ib_01/occupied."""
    return f'/inbound/{station_id.lower().replace("-", "_")}/occupied'


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')
        workspace = os.environ.get('TS_WS', os.getcwd())
        layout = self.declare_parameter('layout', os.path.join(workspace, 'worlds', 'tandem_warehouse.layout.yaml')).value
        self.team_ids = self.declare_parameter('teams', ['team_1']).value
        self.ledger_path = self.declare_parameter('ledger', os.path.join(workspace, 'log', 'ops_ledger.jsonl')).value
        self.tray_capacity = self.declare_parameter('tray_capacity', 3).value
        # 적재함에 하나 이상 실은 뒤 다음 상자를 기다리는 시간(벽시계 초). 지나면 실은 것만 가지고 출발한다.
        # 운영 정책이다(모아서 실을지, 바로 떠날지). 15초에서 줄였다: 시연에서 오지 않을 상자를 매 회차 15초씩 기다렸다
        self.load_wait = self.declare_parameter('load_wait', 5.0).value
        # Agent 운영 모드(설계 5.1절): OFF(기본, Agent 창구 없음) 또는 ADVISORY(계획을 받아 검증·기록만 한다).
        # 시작할 때 정하고 운영 중에는 올리지 않는다
        # 명령줄의 agent_mode:=OFF 는 YAML이 거짓(false)으로 읽는다. 형을 고정하면 노드가 뜨지 못하므로 받아서 OFF로 본다
        value = self.declare_parameter('agent_mode', 'OFF', ParameterDescriptor(dynamic_typing=True)).value
        agent_mode = 'OFF' if value is False else str(value).upper()
        self.site = Site(layout)
        # 등록 지점과 지도 버전(설계 7.12절, 시나리오 E-32, locations.py). 지점의 revision은 상태 파일에 남아 다시 떠도 이어진다.
        # map: 위치 추정이 쓰는 지도(maps/<이름>.yaml). 옆의 정보 파일과 배치의 surveyed_maps를 대조한다. 비면 대조하지 않는다
        self.layout_path = layout
        self.map_path = str(self.declare_parameter('map', '').value or '')
        # 지점 비활성으로 건 보류(LOCATION_INACTIVE)의 시간 예산(초). 지나도록 유효한 자리가 생기지 않으면 실패 종료한다
        self.location_hold_limit = float(self.declare_parameter('location_hold_limit', 1800.0).value)
        self.locations = loc_mod.LocationBook()
        self.locations.apply(self.site.layout)
        self.map = loc_mod.map_status(self.map_path, self.site.layout)
        # Fleet(설계 9.10절, fleet.py): 로봇마다 역할·능력·상태·배정 세대. fleet_robots가 비면 운영하는 팀의 로봇만.
        # 팀에 앉지 않은 로봇은 같은 역할의 예비다. 팀 자리의 로봇이 고장나면 조건을 확인한 뒤 예비로 바꾼다
        fleet_cfg = self.declare_parameter('fleet_config', os.path.join(workspace, 'config', 'fleet.yaml')).value
        fleet_robots = [r.strip() for r in str(self.declare_parameter('fleet_robots', '').value).replace(',', ' ').split()]
        if not fleet_robots:
            fleet_robots = [self.site.layout['teams'][t][s] for t in self.team_ids for s in fleet_mod.SEATS]
        with open(fleet_cfg, encoding='utf-8') as f:
            self.fleet = fleet_mod.Fleet(yaml.safe_load(f), self.site.layout['teams'], fleet_robots, self.team_ids)
        for team_id in self.team_ids:
            self.apply_seats(team_id)
        # 고장 판정: 실행기(1초마다 조회, 3초 무응답)·주행 서버·구동 게이트(3초) 가운데 하나라도 응답이 없는 상태가 이만큼(벽시계 초) 이어지면 고장으로 본다.
        # 한 번이라도 모두 응답한 로봇만 본다(띄우는 중의 로봇을 고장으로 보지 않게)
        self.fault_grace = float(self.declare_parameter('fault_grace', 2.0).value)
        self.fault_since, self.healthy_seen, self.faulting = {}, set(), set()
        self.ping_sent, self.ping_ok = {}, {}         # 로봇 -> 실행기 조회를 보낸 / 응답을 받은 단조 시각
        # 입력의 상식 검사: 토픽마다 발행해도 되는 노드. 읽지 못하면 뜨지 않는다(검사 없이 운영하지 않는다)
        sources_path = self.declare_parameter('input_sources', os.path.join(workspace, 'config', 'input_sources.yaml')).value
        extra = [s.strip() for s in str(self.declare_parameter('extra_input_sources', '').value).split(',') if s.strip()]
        self.sources = input_guard.load_sources(sources_path, extra)
        self.distrusted = {}                          # (입력, 로봇) -> 믿지 않는 사유. 다시 띄울 때까지 남는다
        self.unknown_since = {}                       # (입력, 로봇) -> 이름을 모르는 발행자가 처음 보인 단조 시각
        self.pose_seen, self.pose_bad = {}, set()     # 로봇 -> (x, y, 받은 단조 시각) / 위치를 믿지 않는 로봇
        self.carrying, self.handover_end = {}, {}     # 팀 -> {적재함 자리: 물품 ID}(실렸다고 확인한 것) / 인계 잠금을 푼 시각
        self.lock = threading.RLock()
        self.group = ReentrantCallbackGroup()
        # 감독 루프의 시계(설계 6·7.6절): 기한은 CLOCK_BOOTTIME(time_gate.boottime)으로 재고, 1초 점검 타이머는 sim time이
        # 멈춰도 돌게 단조 시계로 돈다(ROS 타이머의 시계 선택만으로 기한을 구현했다고 보지 않는다)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        # 시간 유효성(/fleet/time_validity, A 공용 감독기의 시계 감시): 무효·끊김이면 운영 중인 팀을 보류(TIME_INVALID)해
        # 새 단계를 막는다. 다시 유효해져도 구동 상태·적재 판정을 새로 받은 뒤에만 푼다(재동기화)
        self.time = Freshness(max_age=3.0)
        self.require_time = bool(self.declare_parameter('require_time_validity', True).value)
        self.time_invalid_limit = float(self.declare_parameter('time_invalid_limit', 600.0).value)
        self.time_armed = False                       # 시간 유효성이 한 번 VALID였다(그 전에는 팀을 움직이지 않는다)
        self.time_logged = None
        self.tasks, self.order, self.receipts = {}, [], set()
        # weight: 운영자가 정한 통로 가중치(0~100, 100이면 폐쇄). 상태 파일에 함께 남는다
        self.corridors = {cid: dict(state=CorridorState.STATE_FREE, owner='', grant='', revision=0, weight=0.0)
                          for cid in self.site.corridors}
        self.corridor_closed_warned = 0.0
        self.inventory, self.reserved = {}, {}        # 목적지 자리 -> 놓인 물품 ID / 예약한 작업 ID
        self.poses = {}                               # 로봇 -> (x, y): 위치 추정
        self.grant_count = 0
        os.makedirs(os.path.dirname(self.ledger_path), exist_ok=True)
        # 상태 파일(영속 원장). 기본은 기록 파일 옆의 <이름>_state.json
        self.state_path = self.declare_parameter('state_file', os.path.splitext(self.ledger_path)[0] + '_state.json').value
        self.persist_ready = False                    # 되살리기 전에는 쓰지 않는다(빈 상태로 덮어쓰지 않게)
        self.execs = ledger_store.Executions()
        self.object_budget = {}                       # 물품 ID -> {예산 종류: 쓴 횟수}. 새 작업 ID로 다시 와도 이어 쓴다
        self.trip_count, self.trip_root = 0, {}       # 회차 번호 / 팀 -> 지금 회차의 최상위 실행 ID
        self.restore_corridors = []                   # 되살린 뒤 실제 이탈을 확인해야 하는 통로
        self.ledger = open(self.ledger_path, 'a', buffering=1)
        self.record('start', teams=list(self.team_ids))

        self.task_pub = self.create_publisher(GroupTaskList, '/fleet/tasks', LATCHED)
        self.corridor_pub = self.create_publisher(CorridorStateList, '/fleet/corridors', LATCHED)
        self.create_subscription(ReceiptEvent, '/inbound/receipts', self.on_receipt, LATCHED, callback_group=self.group)
        # 로봇에게 시키는 길: 주행(Nav2)·정밀 정차는 직접, 제자리 작업(잠금·조작·적재 확인)은 로봇의 실행기(A)를 거친다
        self.nav, self.dock, self.local = {}, {}, {}
        self.partner = {}                             # 로봇 -> 같은 팀의 상대 로봇
        # 로봇 -> 세운 사유. 보류(holds.py)에서 계산한다: 진행 중인 보류가 막고 있거나 실패 사건으로 격리된 로봇.
        # 들어 있는 동안 그 로봇에 주행·정차·조작을 새로 시키지 않는다(보류가 풀리면 이어 간다)
        self.halted = {}
        self.book = hb.HoldBook()
        self.review_lock = threading.Lock()
        # 발신자 인증 상태(설계 7.6절, docs/agent-auth.md): ASSISTED는 VERIFIED일 때만 받는다. 아니면 ADVISORY로 낮춰 뜬다
        ws = os.environ.get('TS_WS') or os.getcwd()
        check_record = self.declare_parameter('auth_check_record', os.path.join(ws, 'log', 'auth_check.json')).value
        # 제어 평면 점검 기록(docs/control-auth.md). VERIFIED에는 두 점검이 모두 같은 거버넌스로 통과해야 한다.
        # 빈 값은 Agent 평면만 보는 인증 점검(check_auth.py)이 제 경우를 시험할 때만 쓴다
        control_record = self.declare_parameter(
            'control_auth_check_record', os.path.join(ws, 'log', 'control_auth_check.json')).value
        self.auth_state, auth_why, self.auth_fingerprint = auth_state.evaluate(
            os.environ, sys.argv, ws, check_record, control_record or None)
        self.record('auth_state', state=self.auth_state, why=auth_why, fingerprint=self.auth_fingerprint, requested_mode=agent_mode)
        if self.auth_state == auth_state.NONE:
            self.get_logger().info(f'발신자 인증 {self.auth_state}: {"; ".join(auth_why)}')
        else:
            self.get_logger().info(f'발신자 인증 {self.auth_state}' + (f': {"; ".join(auth_why)}' if auth_why else '')
                                   + f' (거버넌스 {self.auth_fingerprint[:12]})')
        mode, downgrade = auth_state.effective_mode(agent_mode, self.auth_state)
        if downgrade:
            self.get_logger().error(downgrade)
            self.record('agent_mode_downgrade', requested=agent_mode, effective=mode, why=downgrade)
        agent_mode = mode
        self.agent_mode_name = agent_mode
        self.assisted = agent_mode == 'ASSISTED'
        self.safe_stop = ''                           # 전체 정지(SAFE_STOP) 사유. 비어 있지 않으면 새 작업을 시작하지 않는다
        self.actuation = {}                           # 로봇 -> (ActuationState, 받은 단조 시각)
        self.arm_busy = {}                            # 로봇 -> 조작을 맡겨 결과를 기다리는 중
        self.last_load = {}                           # 팀 -> 마지막 적재 판정
        # 사후 조치(post_action.py)의 실제 상태 대조에 쓰는 관측. 모두 (값, 받은 단조 시각)
        self.load_of = {}                             # 운송 로봇 -> 적재 판정(팀에 앉지 않은 로봇 것도 받는다)
        self.in_hand = {}                             # 조작 로봇 -> 집게 보유 감시(hand_monitor)
        self.manip_ready = {}                         # 조작 로봇 -> ((조작 서버 응답, 팔 접힘), 단조 시각). 실행기 조회 응답
        self.station_occupied = {}                    # 입고 지점 -> 작업대 점유(시뮬레이션에서는 입고 장치가 낸다)
        self.team_running = set()                     # 운송 루프가 돌고 있는 팀(사후 조치 뒤 다시 띄울 때 둘이 되지 않게)
        self.operator_hold_limit = float(self.declare_parameter('operator_hold_limit', 1800.0).value)
        # ASSISTED에서 Agent가 건 보류(설계 E-24-A)의 시간 예산(초). 지나면 요청이 없어도 한 번 재판정한다: 사유가 해소되고
        # 재개 조건이 맞으면 풀고, 아니면 예산 소진으로 실패 종료한다(건 Agent가 응답하지 않아도 팀이 끝없이 서 있지 않게)
        self.agent_hold_limit = float(self.declare_parameter('agent_hold_limit', 120.0).value)
        # 비핵심 노드 재시작(설계 9.8절): 공용 감독기가 다시 띄우기 전에 묻는다. 작업 관리 쪽 예산(프로세스마다 창 안의 횟수)과
        # 재시작 보류의 시간 예산. 예산 기록은 상태 파일에 남아 작업 관리가 다시 떠도 유지된다
        self.restart_limit = int(self.declare_parameter('restart_limit', 3).value)
        self.restart_window = float(self.declare_parameter('restart_window', 600.0).value)
        self.restart_hold_limit = float(self.declare_parameter('restart_hold_limit', 600.0).value)
        self.restarts = {}                            # 프로세스 -> 허가한 재시작의 벽시계 시각들
        # 조작 로봇 -> (물체 ID, 시작한 단조 시각): 작업대에서 인식으로 집는 중인 물체. 그동안 그 로봇이 낸 집기 후보
        # 묶음이 어느 물체의 것인지 Agent 창구가 정하는 데 쓴다(인식만으로는 물체 ID를 모른다)
        self.picking = {}
        self.move_hint = {}                           # 조작 로봇 -> (인식 위치, 예상 지점): 재관측 이동 요구의 근거
        # 로봇 -> 정밀 정차가 끝난 자리(x, y, yaw): 정차 목표 + 정차 서버가 잰 오차. 정밀 정차 뒤에는 위치 추정(amcl_pose)이
        # 갱신되지 않을 수 있어(움직인 거리가 작다) 재관측 이동은 이것을 지금 자리로 쓴다. 다시 주행하면 지운다
        self.docked_at = {}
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
        self.gate_lock = {}                           # 로봇 -> 구동 게이트의 잠금 서비스(전체 정지 때만 쓴다)
        self.query_clients = {}                       # 로봇 -> 실행기의 실행 조회 서비스(응답 유실·재시작 때)
        # 배정 유효성(설계 7.11절): 실행기가 물리 동작 전과 실행 중에 묻는다. 권한의 길이(H, 초)
        self.assignment_validity = float(self.declare_parameter('assignment_validity', 3.0).value)
        self.d_session = uuid.uuid4().hex[:12]
        # 시험용 주입: 처음 N번의 로컬 작업 수락 응답을 잃은 것으로 친다(응답 유실 시험 E-04). 운용에서는 0
        self.lost_responses_left = int(self.declare_parameter('inject_lost_responses', 0).value)
        # 시험용 주입(설계 9.7절 재관측 이동 시험): 첫 회차에 조작 로봇이 입고 도크에서 이만큼(m) 덜 들어가 선다(음수면 더 들어간다).
        # 작업 관리의 계획은 원래 자리 그대로다: 실제 정차가 어긋난 것과 같다. 운용에서는 0
        self.inject_dock_short = float(self.declare_parameter('inject_dock_short', 0.0).value)
        self.dock_short_used = set()
        pose_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for robot in sorted(self.fleet.robots):          # Fleet의 모든 로봇(예비 포함): 바꿔 앉혔을 때 바로 부를 수 있게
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
            self.create_subscription(ActuationState, f'/{robot}/actuation_state',
                                     lambda m, r=robot: self.actuation.__setitem__(r, (m, boottime())), 10,
                                     callback_group=self.group)
            self.gate_lock[robot] = self.create_client(SetDriveLock, f'/{robot}/set_drive_lock', callback_group=self.group)
            self.query_clients[robot] = self.create_client(QueryExecution, f'/{robot}/executor/query',
                                                           callback_group=self.group)
            if self.fleet.robots[robot]['role'] == 'TRANSPORTER':
                # 적재 판정은 그 로봇이 지금 앉은 팀으로 보낸다(예비·고장 로봇의 판정은 쓰지 않는다)
                self.create_subscription(LoadState, f'/{robot}/load_state', lambda m, r=robot: self.on_load_of(r, m), 10,
                                         callback_group=self.group)
            else:
                # 집게 보유 감시: 사후 조치가 "집게에 물체가 없다"를 확인하는 데 쓴다(운송 판정에는 쓰지 않는다)
                self.create_subscription(Bool, f'/{robot}/perception/in_hand',
                                         lambda m, r=robot: self.in_hand.__setitem__(r, (m.data, boottime())), 10,
                                         callback_group=self.group)
        # 입고 지점의 작업대 점유(사후 조치가 입고 지점 격리를 풀 때 확인한다). 실물에서는 작업대 센서, 시뮬레이션에서는
        # 입고 장치(scripts/inbound_feeder.py)가 낸다
        for team in self.site.layout['teams'].values():
            sid = team['dock']
            self.create_subscription(Bool, station_topic(sid),
                                     lambda m, s=sid: self.station_occupied.__setitem__(s, (m.data, boottime())), 10,
                                     callback_group=self.group)
        for team_id in self.team_ids:
            self.set_partners(team_id)
        if agent_mode not in ('OFF', 'ADVISORY', 'ASSISTED'):
            self.get_logger().error(f'모르는 agent_mode {agent_mode!r}: OFF로 뜬다')
        elif agent_mode != 'OFF':
            self.agent = AgentDesk(self, agent_mode)
            self.agent.hold_limit = self.agent_hold_limit
        # 시뮬레이션 시험용: 검증을 통과한 조작 로봇 Agent의 후보 선호를 집기 Goal에 싣는다(설계의 ASSISTED가 하는 일 가운데
        # 이 하나만). 실제 발신자 인증이 없어 ASSISTED는 막혀 있다. 설계는 개발 모의 시험을 허용하되 그것을 인증 검증으로
        # 보고하지 말라고 한다. 그래서 ADVISORY에서만 켜지고, 켜면 기록과 기록 파일에 그렇게 남긴다
        self.sim_apply = bool(self.declare_parameter('sim_apply_candidates', False).value)
        # 비교 시험의 대조군: 관측 단계와 의견 선택은 똑같이 하되 집기 Goal에 싣지 않는다(반영의 효과만 가르려고)
        self.sim_observe_only = bool(self.declare_parameter('sim_observe_only', False).value)
        # 관측이 끝난 뒤 후보 선호를 기다리는 최대 초(벽시계). 조작 로봇 Agent는 관측 끝에 게시되는 후보 묶음을 보고 추론하므로
        # (로컬 LLM 약 1.5초) 기다리지 않으면 의견이 늘 집기 Goal보다 늦는다. Goal을 보내기 전에 도착한 의견만 쓴다는 조건은
        # 그대로다(설계 7.13절). Agent가 ACTIVE·결합 상태가 아니면 기다리지 않는다. 0이면 기다리지 않는다
        self.preference_wait = max(0.0, float(self.declare_parameter('preference_wait_s', 3.0).value))
        if self.sim_apply and agent_mode != 'ADVISORY':
            self.get_logger().error('sim_apply_candidates는 agent_mode가 ADVISORY일 때만 켠다: 끈다')
            self.sim_apply = False
        if self.sim_apply:
            self.get_logger().warn('[시험용] 조작 로봇 Agent의 후보 선호를 집기에 반영한다. 발신자 인증 없음, 시뮬레이션 시험 전용')
            self.record('sim_apply_candidates', enabled=True, observe_only=self.sim_observe_only,
                        note='발신자 인증 없음. 시뮬레이션 시험 전용이며 인증 검증이 아니다')
            if self.sim_observe_only:
                self.get_logger().warn('[시험용] 대조군: 관측과 의견 선택만 하고 집기에는 싣지 않는다')
        # 보류·실패 사건·운영 상태(설계 9.5·9.6절)
        self.hold_pub = self.create_publisher(HoldStatusList, '/fleet/holds', LATCHED)
        self.failure_pub = self.create_publisher(FailureEvent, '/fleet/failures', LATCHED)
        self.history_pub = self.create_publisher(FailureEventList, '/fleet/failures/history', LATCHED)
        self.mode_pub = self.create_publisher(OperationMode, '/fleet/mode', LATCHED)
        self.create_service(RequestSafeStop, '/fleet/safe_stop/request', self.on_safe_stop, callback_group=self.group)
        self.create_service(RequestHold, '/fleet/holds/request', self.on_hold_request, callback_group=self.group)
        self.create_service(RequestResumeReview, '/fleet/holds/resume_review', self.on_resume_review, callback_group=self.group)
        self.create_service(CancelTask, '/fleet/tasks/cancel', self.on_cancel, callback_group=self.group)
        self.create_service(SetCorridorWeight, '/fleet/corridors/set_weight', self.on_corridor_weight, callback_group=self.group)
        self.create_service(CheckAssignment, '/fleet/assignment_check', self.on_assignment_check, callback_group=self.group)
        self.create_service(PostActionRelease, '/fleet/post_action/release', self.on_post_action, callback_group=self.group)
        self.create_service(ReloadLayout, '/fleet/layout/reload', self.on_layout_reload, callback_group=self.group)
        self.create_timer(1.0, self.publish, callback_group=self.group, clock=self.steady)
        self.create_timer(1.0, self.check_sources, callback_group=self.group, clock=self.steady)
        self.create_timer(1.0, self.review_holds, callback_group=self.group, clock=self.steady)
        self.create_timer(1.0, self.publish_holds, callback_group=self.group, clock=self.steady)
        # Fleet 상태(로봇별 역할·가용·고장·배정 세대)와 고장 판정
        self.fleet_pub = self.create_publisher(FleetRobotList, '/fleet/robots', LATCHED)
        self.create_timer(1.0, self.check_health, callback_group=self.group, clock=self.steady)
        self.create_subscription(TimeValidity, '/fleet/time_validity', self.on_time_validity, 10, callback_group=self.group)
        self.create_timer(1.0, self.check_time, callback_group=self.group, clock=self.steady)
        # 시작할 때 읽은 매개변수를 실행 중에 바꾸지 못하게 한다(새로 선언하는 것은 받는다)
        self.add_on_set_parameters_callback(self.on_set_parameters)
        # 영속 원장(설계 7.9절, ledger_store.py): 상태 파일이 있으면 되살리고, 실제 상태와 대조한 뒤에 팀을 움직인다
        saved = None
        if self.declare_parameter('restore', True).value:
            saved = ledger_store.load(self.state_path)          # 읽을 수 없으면 뜨지 않는다(추측해서 되살리지 않는다)
        if saved:
            self.restore_state(saved)
        self.persist_ready = True
        self.persist()
        self.record('map_status', **self.map)
        self.check_map()
        # 감독기의 재시작 서비스는 상태를 되살린 뒤에 연다: 그전에는 감독기가 작업 관리가 없는 것으로 보고 아무것도 띄우지 않는다
        self.create_service(SupervisorRestart, '/fleet/supervisor/restart', self.on_supervisor_restart,
                            callback_group=self.group)
        threading.Thread(target=self.startup, args=(saved is not None,), daemon=True).start()
        self.get_logger().info(f'작업 관리 시작: 팀 {list(self.team_ids)}, 기록 {self.ledger_path}, 상태 {self.state_path}'
                               + (' (되살림)' if saved else ''))

    def on_set_parameters(self, params):
        declared = [p.name for p in params if self.has_parameter(p.name)]
        if declared:
            return SetParametersResult(successful=False, reason=f'실행 중에는 바꿀 수 없다: {", ".join(declared)}')
        return SetParametersResult(successful=True)

    # ── Fleet: 자리 배정·고장·예비 재배정(fleet.py, 설계 9.10절) ─────────────
    def apply_seats(self, team_id, site=None):
        """Fleet의 자리 배정을 배치 계산(Site)에 반영한다: 정차 자세는 자리를, 대기 자세는 로봇을 따른다.
        site: 다시 읽은 배치(바꿔 끼우기 전에 자리를 먼저 앉힌다). 비우면 지금 배치."""
        site = site or self.site
        seats = dict(self.fleet.seats[team_id])
        homes = {rid: site.home_of(rid, self.fleet.robots[rid]['home_team']) for rid in seats.values()}
        site.seat(team_id, seats, self.fleet.seat_key[team_id], homes)

    def set_partners(self, team_id):
        team = self.site.team(team_id)
        self.partner[team['manipulator']], self.partner[team['transport']] = team['transport'], team['manipulator']

    def on_load_of(self, robot, msg):
        self.load_of[robot] = (msg, boottime())
        team_id = self.robot_team(robot)
        if team_id is not None:
            self.on_load(team_id, msg)

    def ping_executor(self, robot):
        """실행기에 1초마다 실행 조회를 보내 응답 시각을 남긴다. 그래프(DDS 참가자 만료)로만 보면 죽은 것을 10~20초 늦게
        알아서, 그동안 고장 로봇이 계속 움직인다(Nav2는 따로 산다)."""
        now = boottime()
        sent = self.ping_sent.get(robot)
        if sent is not None and now - sent < 2.0:
            return                                    # 앞 조회의 응답을 기다린다
        cli = self.query_clients[robot]
        if not cli.service_is_ready():
            return
        self.ping_sent[robot] = now
        future = cli.call_async(QueryExecution.Request(execution_id='health-ping'))

        def done(f, r=robot):
            self.ping_ok[r] = boottime()
            self.ping_sent.pop(r, None)
            res = f.result()
            if res is not None:                       # 조작 능력(조작 서버 응답·팔 접힘): 예비 조작 로봇을 고를 때 본다
                self.manip_ready[r] = ((bool(res.manipulation_ready), bool(res.arm_stowed)), boottime())
        future.add_done_callback(done)

    def robot_up(self, robot):
        """실행기·주행 서버·구동 게이트가 응답하는가: (모두 응답, 응답하지 않는 것들)."""
        missing = []
        if boottime() - self.ping_ok.get(robot, -1e9) > 3.0:
            missing.append('실행기(A)')
        if not self.nav[robot].server_is_ready():
            missing.append('주행 서버(Nav2)')
        entry = self.actuation.get(robot)
        if entry is None or boottime() - entry[1] > 3.0:
            missing.append('구동 게이트 상태')
        return not missing, missing

    def check_health(self):
        """1초마다 Fleet 로봇의 응답을 본다. 한 번 모두 응답했던 로봇이 fault_grace초 넘게 하나라도 응답하지 않으면 고장."""
        now = boottime()
        for rid, r in list(self.fleet.robots.items()):
            if r['state'] == fleet_mod.FAULT or rid in self.faulting:
                # 고장 판정은 다시 하지 않지만 응답은 계속 본다: 사후 조치가 "실행기가 다시 응답한다"를 확인한다
                self.ping_executor(rid)
                continue
            self.ping_executor(rid)
            up, missing = self.robot_up(rid)
            if up:
                self.healthy_seen.add(rid)
                self.fault_since.pop(rid, None)
                continue
            if rid not in self.healthy_seen:
                continue
            first = self.fault_since.setdefault(rid, now)
            if now - first > self.fault_grace:
                with self.lock:
                    self.faulting.add(rid)
                threading.Thread(target=self.on_robot_fault, args=(rid, f'응답 없음: {", ".join(missing)}'),
                                 daemon=True).start()
        self.publish_fleet()

    def publish_fleet(self):
        msg = FleetRobotList(stamp=self.get_clock().now().to_msg())
        with self.lock:
            for rid, r in sorted(self.fleet.robots.items()):
                msg.robots.append(RobotSummary(
                    robot_id=rid, team_id=r['team'], role='MANIPULATOR' if r['role'] == 'MANIPULATOR' else 'TRANSPORTER',
                    availability={fleet_mod.ASSIGNED: 'BUSY'}.get(r['state'], r['state']), fault_reason=r['fault'],
                    pose_known=rid in self.poses and rid not in self.pose_bad,
                    battery_percent=float(self.battery.get(rid, -1.0)), battery_low=bool(self.battery_low.get(rid)),
                    assignment_generation=int(r['generation'])))
        self.fleet_pub.publish(msg)

    def lock_drive(self, robot, holder, locked=True, timeout=5.0):
        """구동 게이트에 잠금을 걸고(풀고) 응답을 기다린다. 받아들여졌으면 True."""
        cli = self.gate_lock[robot]
        if not cli.wait_for_service(timeout_sec=timeout):
            return False
        done, box = threading.Event(), {}
        future = cli.call_async(SetDriveLock.Request(holder=holder, locked=locked))
        future.add_done_callback(lambda f: (box.__setitem__('r', f.result()), done.set()))
        return done.wait(timeout) and bool(box.get('r') and box['r'].accepted)

    def on_robot_fault(self, rid, why):
        """고장 로봇: 예비면 예비 목록에서 빼고, 팀 자리면 팀을 보류한 뒤 조건(fleet.substitution_blockers)을 확인해
        같은 역할의 예비로 바꾼다. 하나라도 확인하지 못하면 바꾸지 않고 보류를 실패로 끝내 격리한다."""
        team_id = self.fleet.team_of(rid)
        self.record('robot_fault', robot=rid, team=team_id, reason=why)
        self.get_logger().error(f'[Fleet] {rid} 고장: {why}' + (f' — {team_id}를 보류하고 예비 재배정을 판단한다' if team_id else ''))
        if team_id is None:
            with self.lock:
                self.fleet.mark_fault(rid, why)
                self.refresh_halted()
            self.lock_drive(rid, 'fault')
            self.persist()
            return
        seat = self.fleet.robots[rid]['seat']
        hold = self.hold_team(team_id, 'ROBOT_FAULT', f'{rid} 고장({why})')
        # 1) 고장 로봇의 구동을 잠그고 실제 정지를 확인한다(구동 게이트는 실행기와 따로 산다)
        locked = self.lock_drive(rid, 'fault')
        end = boottime() + 15.0
        while boottime() < end and self.stopped_now(rid) is not True:
            time.sleep(0.5)
        with self.lock:
            corridor_owner = [cid for cid, c in self.corridors.items() if c['owner'] == rid]
            team = self.site.team(team_id)
            # 그 자리가 쓰는 정차 자세마다 접근 시작점까지의 선분(그 사이에 선 고장 로봇도 진입을 막는다)
            parks = [(*p[:2], *self.site.standoff(p)[:2])
                     for p in [team['source_park'][rid]] + [d['park'][rid] for d in team['dest'].values()]]
            facts = dict(stopped=self.stopped_now(rid), locked=locked, carrying=len(self.carrying.get(team_id, {})),
                         in_handover=bool(self.in_handover.get(team_id)),
                         arm_busy=any(self.arm_busy.get(r) for r in self.team_robots(team_id)),
                         # 통로 안 = 통로 띠(y) 안이면서 통로 양 끝(x) 밖으로 벗어나지 않음. 위치를 모르면 안으로 본다
                         in_corridor=next((cid for cid in self.site.corridors
                                           if self.in_band(rid, cid) and not self.outside(rid, cid)), ''),
                         corridor_owner=corridor_owner,
                         pose=None if rid in self.pose_bad or rid not in self.poses else tuple(self.poses[rid][:2]),
                         parks=parks)
        blockers = fleet_mod.substitution_blockers(facts)
        # 2) 같은 역할·능력의 예비 가운데 지금 쓸 수 있는 것
        spare, spare_why = None, {}
        for s in self.fleet.spares(team_id, seat):
            up, missing = self.robot_up(s)
            sf = dict(localized=s in self.poses and s not in self.pose_bad,
                      stopped=self.stopped_now(s), executor=self.local[s].server_is_ready(),
                      navigation=self.nav[s].server_is_ready(),
                      battery_low=self.battery_low.get(s), halted=self.halted.get(s))
            if self.fleet.robots[s]['role'] == 'MANIPULATOR':
                # 조작 자리는 조작할 수 있어야 이어받는다: 조작 서버 응답, 팔 접힘(실행기), 빈 집게(보유 감시)
                ready, stowed = self.fresh(self.manip_ready, s) or (False, False)
                sf.update(manipulator=True, manipulation=ready, arm_stowed=stowed, in_hand=self.fresh(self.in_hand, s))
            sb = fleet_mod.spare_blockers(sf)
            if not sb:
                spare = s
                break
            spare_why[s] = sb
        if blockers or spare is None:
            reasons = blockers + ([] if spare else [f'쓸 수 있는 예비가 없다({spare_why or "같은 역할·능력의 예비 없음"})'])
            self.record('substitution_refused', team=team_id, seat=seat, robot=rid, reasons=reasons,
                        facts={k: (list(v) if isinstance(v, (list, tuple)) else v) for k, v in facts.items()})
            self.get_logger().error(f'[Fleet] {rid}를 예비로 바꾸지 않는다: {"; ".join(reasons)}')
            with self.lock:
                hold['terminal_cause'] = 'SUBSTITUTION_REFUSED'
                hold['detail'] += f' — 재배정 불가: {"; ".join(reasons)}'
            return
        # 3) 고장 로봇의 열린 실행을 철회한다(구동이 잠겨 실제로 움직일 수 없다). 결과는 확정하지 않는다
        with self.lock:
            revoked = [r['execution_id'] for r in self.execs.open() if r['robot'] == rid]
            for exec_id in revoked:
                self.execs.finish(exec_id, 'UNCERTAIN', f'재배정: 고장 로봇({rid})의 실행을 철회했다', time.time())
            gen = self.fleet.substitute(team_id, seat, spare, why)
            self.apply_seats(team_id)
            self.set_partners(team_id)
            self.last_load.pop(team_id, None)          # 앞 운송 로봇의 적재 판정은 이 팀의 것이 아니다
            open_tasks = self.open_tasks(team_id)
            for task in open_tasks:                   # 앞 세대 배정의 명령은 배정 확인에서 거절된다
                task['generation'] += 1
            hold['robot_ids'] = self.team_robots(team_id)
            hold['substituted'] = spare
            self.refresh_halted()
        self.record('substitution', team=team_id, seat=seat, old=rid, new=spare, generation=gen, reason=why,
                    trip_root=self.trip_root.get(team_id, ''), revoked=revoked,
                    tasks=[t['id'] for t in open_tasks], budgets={t['object']: t['budget'] for t in open_tasks},
                    facts={k: (list(v) if isinstance(v, (list, tuple)) else v) for k, v in facts.items()})
        self.get_logger().warn(f'[Fleet] {team_id}의 {seat} 자리: {rid}(고장) → {spare}(배정 세대 {gen}). '
                               f'철회한 실행 {len(revoked)}건. 보류를 재판정한 뒤 이어 간다')
        self.publish_fleet()
        if self.agent:                                # Agent 권한도 같은 순간에 옮긴다(옛 로봇의 Agent는 권한을 잃는다)
            self.agent.sync_bindings()

    # ── 입력의 상식 검사(input_guard.py) ─────────────────────────────────
    def robot_team(self, robot):
        return self.fleet.team_of(robot)

    def distrust(self, key, robot, reason):
        """입력을 믿지 않기로 한다(다시 띄울 때까지). 로봇 입력이면 그 팀의 두 로봇 주행을 세우고, 입고면 등록을 멈춘다."""
        with self.lock:
            if (key, robot) in self.distrusted:
                return
            self.distrusted[(key, robot)] = reason
            if key == 'amcl_pose':
                self.pose_bad.add(robot)
            team_id = self.robot_team(robot) if robot else None
            text = f'입력 {key}{f"({robot})" if robot else ""}을 믿지 않는다: {reason}'
        self.record('input_alarm', input=key, robot=robot, team=team_id, reason=reason)
        if team_id is not None:
            # 믿을 수 없는 입력을 되돌릴 검증된 절차가 없다: 정지를 확인한 뒤 실패로 끝내고 격리한다
            self.hold_team(team_id, 'INPUT_UNTRUSTED', text, terminal_cause='RECOVERY_UNSUPPORTED')
        self.get_logger().error(text + (f' — {team_id}의 주행을 세운다' if team_id else ' — 입고 등록을 멈춘다'))

    # ── 보류·실패 종료·격리(holds.py, 설계 9.5·9.6절) ─────────────────────
    def team_robots(self, team_id):
        team = self.site.team(team_id)
        return [team['manipulator'], team['transport']]

    def open_tasks(self, team_id):
        """이 팀이 맡아 아직 끝나지 않은 작업."""
        return [t for t in self.tasks.values() if t['team'] == team_id
                and t['state'] in (GroupTask.STATE_ASSIGNED, GroupTask.STATE_RUNNING, GroupTask.STATE_RETRY_PENDING)]

    def hold_team(self, team_id, reason_code, detail, source='D_RULE', terminal_cause='', recheck_limit=0, time_limit=0.0,
                  auto=True, robots=None, station='', review_on_timeout=False, extra=None):
        """보류를 만든다(같은 팀·같은 사유의 보류가 진행 중이면 그것을 돌려준다). 영향 로봇의 다음 단계가 곧바로 막힌다.
        extra: 보류에 덧붙여 남길 칸(Agent 보류의 발신 Agent·자리·제안 ID 등). 새로 만들 때만 붙인다."""
        with self.lock:
            same = self.book.find_active(reason_code=reason_code, team_id=team_id)
            if same:
                return same[0]
            tasks = self.open_tasks(team_id) if team_id else []
            hold = self.book.create(reason_code, source, boottime(), team_id=team_id,
                                    robots=self.team_robots(team_id) if robots is None else robots,
                                    tasks=[t['id'] for t in tasks], objects=[t['object'] for t in tasks], station=station,
                                    detail=detail, recheck_limit=recheck_limit, time_limit=time_limit,
                                    terminal_cause=terminal_cause, auto=auto, review_on_timeout=review_on_timeout)
            hold.update(extra or {})
            self.refresh_halted()
        self.record('hold', hold_id=hold['hold_id'], state='HOLD_PENDING', reason=reason_code, source=source, team=team_id,
                    robots=hold['robot_ids'], tasks=hold['task_ids'], station=station, detail=detail)
        self.get_logger().warn(f'[보류 {hold["hold_id"]}] {reason_code}: {detail} — 다음 단계를 막는다 {hold["robot_ids"]}')
        self.publish_holds()
        return hold

    # ── 시간 유효성(설계 6·7.6절, 계약 D-09) ─────────────────────────────
    def on_time_validity(self, msg):
        self.time.update(msg.state, msg.detail, boottime())
        if msg.state == TimeValidity.STATE_VALID and not self.time_armed:
            self.time_armed = True
            self.get_logger().info(f'시간 유효성 VALID({msg.detail}): 팀을 움직일 수 있다')

    def time_invalid(self):
        """시간이 무효인 이유(유효하면 ''). require_time_validity를 끄면 늘 유효로 본다(시험 하네스)."""
        return '' if not self.require_time else self.time.why(boottime())

    def check_time(self):
        """1초마다: 시간이 무효이면 운영 중인 팀을 보류한다(같은 사유의 보류가 있으면 그것을 쓴다). 바뀔 때 기록한다."""
        why = self.time_invalid()
        if bool(why) != bool(self.time_logged):
            self.record('time_validity', valid=not why, detail=why or self.time.detail)
            if why:
                self.get_logger().warn(f'[시간] 무효: {why} — 새 단계를 막는다')
            else:
                self.get_logger().info(f'[시간] 다시 유효: {self.time.detail}')
        self.time_logged = why
        if not why or not self.time_armed:
            return
        for team_id in self.team_ids:
            if team_id in self.stopped:
                continue
            self.hold_team(team_id, 'TIME_INVALID', why, time_limit=self.time_invalid_limit)

    def time_resynced(self, hold):
        """시간 무효 보류가 풀려도 되는가: 시간이 다시 유효하고, 그 뒤에 영향 로봇의 구동 상태와 운송 로봇의 적재 판정을
        새로 받았다(설계 7.6절 "상태 캐시를 무효화하고 재동기화하며 시간 경과만으로 재개하지 않는다")."""
        why = self.time_invalid()
        if why:
            return False, why
        since = self.time.valid_since
        for robot in hold['robot_ids']:
            entry = self.actuation.get(robot)
            if entry is None or entry[1] <= since:
                return False, f'{robot}의 구동 상태를 시간이 돌아온 뒤에 아직 받지 못했다'
            load = self.load_of.get(robot)
            if self.fleet.robots.get(robot, {}).get('role') == 'TRANSPORTER' and (load is None or load[1] <= since):
                return False, f'{robot}의 적재 판정을 시간이 돌아온 뒤에 아직 받지 못했다'
        return True, f'시간 유효({self.time.detail}), 구동 상태·적재 판정 재동기화'

    def refresh_halted(self):
        """세운 로봇 = 진행 중인 보류가 막고 있거나 실패 사건으로 격리된 로봇."""
        halted = {}
        isolated = self.book.isolated()[0]
        for hold in list(self.book.holds.values()):
            if hold['state'] in hb.ACTIVE or (hold['state'] == hb.FAILED and set(hold['robot_ids']) & isolated):
                for robot in hold['robot_ids']:
                    halted.setdefault(robot, hold['detail'])
        for robot, r in self.fleet.robots.items():   # 고장으로 자리에서 내린 로봇은 다시 시키지 않는다(자동 복귀 없음)
            if r['state'] == fleet_mod.FAULT:
                halted.setdefault(robot, f'고장: {r["fault"]}')
        self.halted = halted

    def stopped_now(self, robot):
        """구동 게이트가 낸 실제 정지: True / False / None(상태가 없거나 오래됐거나 출처를 믿지 않음)."""
        entry = self.actuation.get(robot)
        if entry is None or boottime() - entry[1] > 2.0 or ('actuation_state', robot) in self.distrusted:
            return None
        return entry[0].motion == ActuationState.MOTION_STOPPED

    def load_consistent(self, team_id):
        """인계 밖의 적재가 작업 관리의 기록과 맞고, 실은 물품이 모두 STOWED인가: (맞는가, 설명)."""
        msg = self.last_load.get(team_id)
        team = self.site.team(team_id)
        if msg is None:
            return (not self.carrying.get(team_id)), '적재 판정을 받지 못했다'
        with self.lock:
            carrying = dict(self.carrying.get(team_id, {}))
        mismatch = input_guard.load_mismatch(msg.robot_id, team['transport'], list(msg.slot_object_ids), list(msg.slot_states),
                                             carrying)
        if mismatch:
            return False, mismatch
        bad = [f'자리 {i}' for i in carrying if i >= len(msg.slot_states) or msg.slot_states[i] != LoadState.SLOT_STOWED]
        return (not bad), (f'실은 물품의 판정이 STOWED가 아니다: {", ".join(bad)}' if bad else '적재 일치')

    def release_conditions(self, hold):
        """재개 조건(설계 9.6절 RECHECK → RELEASED): 영향 로봇의 실제 정지, 진행 중 조작 없음, 적재 일관성, 전체 정지 아님."""
        if self.safe_stop and hold['reason_code'] != 'SAFE_STOP':
            return False, '전체 정지 중'
        for robot in hold['robot_ids']:
            if self.arm_busy.get(robot):
                return False, f'{robot}의 조작이 진행 중'
            if self.stopped_now(robot) is not True:
                return False, f'{robot}의 실제 정지를 확인하지 못했다'
        if hold['team_id']:
            ok, why = self.load_consistent(hold['team_id'])
            if not ok:
                return False, why
        return True, ''

    def hold_resolved(self, hold):
        """보류 사유가 해소됐는가: (해소, 설명). 복구 절차가 정해진 사유만 판정한다."""
        reason = hold['reason_code']
        if hold['source'] == 'AGENT':
            return self.agent_hold_resolved(hold)
        if reason == 'LOAD_UNKNOWN':
            ok, why = self.load_consistent(hold['team_id'])
            return ok, ('적재 판정이 STOWED로 돌아왔다' if ok else why)
        if reason == 'OPERATOR_HOLD':
            return True, '운영자 재검토'
        if reason == 'SAFE_STOP':
            # 사후 조치(on_post_action, KIND_SAFE_STOP)가 실제 정지를 확인하고 전체 정지를 풀었을 때만 해소된다
            return (not self.safe_stop), ('사후 조치로 전체 정지를 풀었다' if not self.safe_stop else '전체 정지 중')
        if reason == 'ROBOT_FAULT':
            spare = hold.get('substituted')
            return (bool(spare), f'예비 {spare}로 바꿨다' if spare else '예비 재배정을 판단하는 중')
        if reason == 'TIME_INVALID':
            return self.time_resynced(hold)
        if reason == 'LOCATION_INACTIVE':
            return self.location_ready(hold)
        if reason == 'MAP_MISMATCH':
            return self.map['ok'], self.map['detail']
        if reason == 'NODE_RESTART':
            pending = hold.get('restart_pending', [])
            return (not pending), ('다시 띄운 노드의 준비를 감독기가 확인했다' if not pending
                                   else f'다시 띄우는 중: {", ".join(pending)}')
        return False, '정해진 복구 절차가 없다'

    def agent_hold_resolved(self, hold):
        """Agent가 건 보류(설계 E-24-A)의 사유가 지금 상태로 해소됐는가. 재검토 요청은 판정을 부를 뿐이다(설계 E-09):
        Agent가 "풀어도 된다"고 해도 여기서 상태가 뒷받침하지 않으면 보류를 유지한다."""
        reason, robot = hold['reason_code'], hold.get('agent_robot', '')
        if reason == 'BATTERY_LOW':
            low = bool(self.battery_low.get(robot, True))
            return (not low), (f'{robot} 저전력이 풀렸다' if not low else f'{robot} 아직 저전력')
        if reason == 'LOAD_UNCONFIRMED':
            ok, why = self.load_consistent(hold['team_id'])
            return ok, ('적재 판정이 STOWED로 돌아왔다' if ok else why)
        if reason == 'GRASP_UNLIKELY':
            return self.agent.grasp_ok(robot) if self.agent else (False, 'Agent 창구가 없다')
        return False, f'모르는 Agent 보류 사유 {reason}'

    def review_holds(self):
        """1초마다 진행 중인 보류를 한 단계씩 판정한다(앞 판정이 끝나지 않았으면 이번은 건너뛴다)."""
        if not self.review_lock.acquire(blocking=False):
            return
        try:
            self._review_holds()
        except Exception:
            # 판정 한 번의 오류로 작업 관리 전체가 죽지 않게 한다(보류는 그대로 남아 로봇을 계속 막는다)
            import traceback
            self.get_logger().error(f'보류 판정 중 오류:\n{traceback.format_exc()}')
            self.record('review_error', error=traceback.format_exc()[-400:])
        finally:
            self.review_lock.release()

    def _review_holds(self):
        now = boottime()
        for hold in self.book.active():
            stopped = {r: self.stopped_now(r) for r in hold['robot_ids']}
            busy = {r: bool(self.arm_busy.get(r)) for r in hold['robot_ids']}
            resolved = self.hold_resolved(hold) if hold['state'] == hb.RECHECK else (False, '')
            release = self.release_conditions(hold) if resolved[0] else (True, '')
            with self.lock:
                change = self.book.step(hold, now, stopped, busy, resolved, release)
                if change is None:
                    continue
                state, note, cause = change
                self.refresh_halted()
            self.record('hold', hold_id=hold['hold_id'], state=hb.NAMES[state], reason=hold['reason_code'], note=note,
                        stop=['UNKNOWN', 'CONFIRMED', 'NOT_CONFIRMED'][hold['stop_state']], recheck=hold['recheck_count'])
            if state == hb.FAILED:                    # rclpy는 한 호출 자리에서 수준을 바꾸면 오류를 낸다: 자리를 나눈다
                self.get_logger().error(f'[보류 {hold["hold_id"]}] {hb.NAMES[state]}: {note}')
                self.fail_hold(hold, cause)
            else:
                self.get_logger().info(f'[보류 {hold["hold_id"]}] {hb.NAMES[state]}: {note}')
            self.publish_holds()

    def fail_hold(self, hold, cause):
        """보류가 실패로 끝났다: 영향 작업을 FAILED로 두고 실패 사건(사후 검토 알림)을 남긴다. 잠금·통로는 그대로 둔다."""
        team_id = hold['team_id']
        with self.lock:
            tasks = [self.tasks[t] for t in hold['task_ids'] if t in self.tasks]
            tasks += [t for t in (self.open_tasks(team_id) if team_id else []) if t not in tasks]
            corridors = [cid for cid, c in self.corridors.items()
                         if c['owner'] in hold['robot_ids'] or c['state'] == CorridorState.STATE_BLOCKED_UNKNOWN]
            carrying = dict(self.carrying.get(team_id, {})) if team_id else {}
        load = self.last_load.get(team_id) if team_id else None
        states = {LoadState.SLOT_STOWED: 'STOWED', LoadState.SLOT_EMPTY: 'EMPTY', LoadState.SLOT_UNKNOWN: 'UNKNOWN',
                  LoadState.SLOT_LOST: 'LOST'}
        object_states = ', '.join(f'{oid}: 적재함 자리 {i} {states.get(load.slot_states[i], "?") if load and i < len(load.slot_states) else "판정 없음"}'
                                  for i, oid in sorted(carrying.items())) or '적재함에 등록된 물품 없음'
        queued = [t['id'] for t in self.tasks.values() if t['state'] == GroupTask.STATE_QUEUED
                  and (t['source'] == hold['station_id'] or (team_id and t['source'] == self.site.team(team_id)['dock']))]
        event = self.book.failure_event(
            hold, cause, time.time(), task_ids=[t['id'] for t in tasks], object_ids=[t['object'] for t in tasks],
            corridor_ids=corridors, object_states=object_states,
            attempts=', '.join(f'{t["id"]}: {t["budget"]}' for t in tasks if t['budget']) + f' / 재판정 {hold["recheck_count"]}회',
            follow_up=(f'막힘: {", ".join(queued)}(격리된 로봇·입고 지점을 쓴다)' if queued else '막힌 대기 작업 없음'),
            post_action='실제 물체 위치·적재·팔 상태를 확인하고 원인을 고친 뒤 사후 조치 도구(scripts/post_action.py)로 해제를 '
                        '요청한다(작업 관리가 실제 상태를 대조해 맞는 것만 푼다. 자동 해제 없음)',
            detail=f'{hold["detail"]} — {hold["note"]}')
        for task in tasks:
            self.set_task(task, state=GroupTask.STATE_FAILED, message=f'{hold["detail"]} ({event["failure_event_id"]})')
        if team_id and hold['robot_ids']:
            self.stopped[team_id] = hold['detail']
        self.record('failure_event', **{k: v for k, v in event.items() if k != 'time'})
        self.get_logger().error(f'[실패 사건 {event["failure_event_id"]}] {cause}: {event["detail"]} — 사후 검토가 필요하다')
        self.failure_pub.publish(self.failure_msg(event))
        self.publish_holds()

    def held(self, robot):
        """이 로봇의 새 단계를 막는 이유(보류 또는 시간 무효). 막지 않으면 ''. 주행·정차는 이 이유로 멈춘 것을 시도로 세지 않는다."""
        if robot in self.halted:
            return self.halted[robot] or '보류'
        return self.time_invalid()

    def wait_clear(self, robot):
        """이 로봇을 막은 보류가 풀리고 시간이 유효해질 때까지 기다린다. 풀렸으면 True, 격리됐으면(보류가 실패로 끝남) False.
        시간 유효성도 여기서 본다: 무효가 보류로 이어지기 전(감지 지연 1초 안팎)에도 새 단계를 보내지 않는다."""
        while rclpy.ok() and (robot in self.halted or self.time_invalid()):
            if robot in self.book.isolated()[0] or self.fleet.robots[robot]['state'] == fleet_mod.FAULT:
                return False
            time.sleep(0.5)
        return rclpy.ok()

    def failure_msg(self, e):
        return FailureEvent(failure_event_id=e['failure_event_id'], stamp=self.get_clock().now().to_msg(),
                            classification=e['classification'], cause_code=e['cause_code'], hold_id=e['hold_id'],
                            team_id=e['team_id'], task_ids=e['task_ids'], robot_ids=e['robot_ids'], object_ids=e['object_ids'],
                            station_id=e['station_id'], corridor_ids=e['corridor_ids'], attempts=e['attempts'],
                            object_states=e['object_states'], stop_state=e['stop_state'], follow_up=e['follow_up'],
                            post_action=e['post_action'], detail=e['detail'])

    def publish_holds(self):
        stamp = self.get_clock().now().to_msg()
        with self.lock:
            holds = list(self.book.holds.values())[-100:]
            events = list(self.book.failures)[-100:]
        self.hold_pub.publish(HoldStatusList(stamp=stamp, holds=[HoldStatus(
            hold_id=h['hold_id'], state=h['state'], reason_code=h['reason_code'], source=h['source'], team_id=h['team_id'],
            robot_ids=h['robot_ids'], task_ids=h['task_ids'], object_ids=h['object_ids'], station_id=h['station_id'],
            detail=h['detail'] + (f' — {h["note"]}' if h['note'] else ''), stop_state=h['stop_state'],
            recheck_count=h['recheck_count'], recheck_limit=h['recheck_limit'], failure_event_id=h['failure_event_id'])
            for h in holds]))
        self.history_pub.publish(FailureEventList(stamp=stamp, events=[self.failure_msg(e) for e in events]))
        self.mode_pub.publish(OperationMode(stamp=stamp, agent_mode=self.agent_mode_name,
                                            system_state=OperationMode.SYSTEM_SAFE_STOP if self.safe_stop
                                            else OperationMode.SYSTEM_NORMAL, safe_stop_reason=self.safe_stop))

    # ── 운영자·시험 하네스의 요청 ─────────────────────────────────────────
    def on_safe_stop(self, request, response):
        """전체 정지: 모든 로봇의 다음 단계를 막고 구동 게이트에 잠금(safe_stop)을 건다. 수락은 정지 완료가 아니다."""
        reason = request.reason.strip() or '운영자 요청'
        with self.lock:
            first = not self.safe_stop
            self.safe_stop = self.safe_stop or f'{reason}({request.request_id or "요청 ID 없음"})'
        if first:
            robots = [r for team_id in self.team_ids for r in self.team_robots(team_id)]
            self.record('safe_stop', phase='enter', request_id=request.request_id, reason=reason, robots=robots)
            self.get_logger().error(f'[전체 정지] {reason}: 새 작업을 시작하지 않고 모든 로봇을 세운다')
            self.hold_team('', 'SAFE_STOP', f'전체 정지: {reason}', source='SAFE_STOP', auto=False, robots=robots)
            for robot in robots:
                if self.gate_lock[robot].service_is_ready():
                    self.gate_lock[robot].call_async(SetDriveLock.Request(holder='safe_stop', locked=True))
                else:
                    self.record('safe_stop', phase='gate_unreachable', robot=robot)
                    self.get_logger().error(f'[전체 정지] {robot}의 구동 게이트에 잠금을 걸지 못했다(서비스 없음)')
        response.accepted = True
        response.message = '전체 정지 진입을 받았다(정지 완료가 아니다. /fleet/holds의 정지 확인을 본다)' if first else \
            f'이미 전체 정지 중이다: {self.safe_stop}'
        return response

    # ── 사후 조치(설계 9.5·9.6·9.10절, post_action.py) ──────────────────────────────
    def fresh(self, table, key, max_age=3.0):
        """(값, 단조 시각)으로 든 관측의 값. 없거나 max_age초보다 오래됐으면 None."""
        entry = table.get(key)
        return entry[0] if entry is not None and boottime() - entry[1] <= max_age else None

    def robot_facts(self, robot):
        """사후 조치가 대조할 로봇의 실제 상태(post_action.robot_blockers의 f)."""
        role = 'manipulator' if self.fleet.robots[robot]['role'] == 'MANIPULATOR' else 'transport'
        pose = None if robot in self.pose_bad or robot not in self.poses else tuple(self.poses[robot][:2])
        f = dict(robot=robot, role=role, stopped=self.stopped_now(robot),
                 executor=boottime() - self.ping_ok.get(robot, -1e9) <= 3.0, pose=pose,
                 in_corridor='' if pose is None else next(
                     (cid for cid in self.site.corridors if self.in_band(robot, cid) and not self.outside(robot, cid)), ''),
                 cargo=None, in_hand=None, healthy=self.robot_up(robot)[0])
        if role == 'transport':
            load = self.fresh(self.load_of, robot)
            if load is not None:
                f['cargo'] = [f'자리 {i}' for i, s in enumerate(load.slot_states) if s != LoadState.SLOT_EMPTY]
        else:
            f['in_hand'] = self.fresh(self.in_hand, robot)
        return f

    def corridor_where(self, robot, cid):
        """통로에 대한 로봇의 위치: 'inside' / 'outside' / None(위치를 모르거나 믿지 않는다)."""
        if robot in self.pose_bad or robot not in self.poses:
            return None
        return 'inside' if self.in_band(robot, cid) and not self.outside(robot, cid) else 'outside'

    def unlock_gate(self, robot, holder, timeout=3.0):
        """구동 게이트에서 그 주체의 잠금 하나를 푼다(다른 주체의 잠금은 그대로). 응답을 받았으면 True."""
        cli = self.gate_lock[robot]
        if not cli.service_is_ready():
            return False
        future = cli.call_async(SetDriveLock.Request(holder=holder, locked=False))
        end = boottime() + timeout
        while not future.done() and boottime() < end:
            time.sleep(0.05)
        return future.done() and future.result() is not None

    def gate_holders(self, robot):
        state = self.fresh(self.actuation, robot)
        return list(state.lock_holders) if state is not None else []

    def maybe_restart_team(self, team_id):
        """사후 조치로 멈췄던 팀의 로봇이 모두 풀렸으면 운송 루프를 다시 띄운다. 실패한 작업은 FAILED 그대로고,
        새 입고(새 회차)만 받는다(설계 9.5절 "사후 수동 복구 후 재실행은 별도 회차")."""
        robots = self.team_robots(team_id)
        if team_id not in self.stopped or any(r in self.halted for r in robots):
            return False
        with self.lock:
            reason = self.stopped.pop(team_id)
        self.record('team_restart', team=team_id, robots=robots, after=reason)
        self.get_logger().warn(f'[{team_id}] 사후 조치로 로봇이 풀려 운송 루프를 다시 띄운다(새 입고만 받는다)')
        return self.start_team(team_id)

    def on_post_action(self, request, response):
        """운영자 사후 조치(PostActionRelease.srv). 실제 상태를 대조해 조건이 맞는 것만 푼다(자동으로 부르지 않는다)."""
        reason = request.reason.strip()
        request_id = request.request_id or f'post-{uuid.uuid4().hex[:8]}'
        kind, target = request.kind, request.target_id.strip()
        response.released, response.blockers = [], []
        if not reason:
            response.accepted, response.message = False, '사유가 필요하다(사람이 무엇을 확인했는지 기록에 남긴다)'
            return response
        handler = {pa.FAILURE_EVENT: self.release_failure, pa.CORRIDOR: self.release_corridor,
                   pa.SAFE_STOP: self.release_safe_stop, pa.ROBOT_FAULT: self.release_fault}.get(kind)
        if handler is None:
            response.accepted, response.message = False, f'모르는 종류 {kind}'
            return response
        try:
            released, blockers, message = handler(target, request_id, reason)
        except Exception as e:                        # 판정 오류로 작업 관리가 죽지 않게 한다(아무것도 풀지 않는다)
            import traceback
            self.get_logger().error(f'사후 조치 처리 중 오류:\n{traceback.format_exc()}')
            released, blockers, message = [], [f'처리 중 오류: {e}'], '처리 중 오류로 아무것도 풀지 않았다'
        response.accepted, response.released, response.blockers = bool(released), released, blockers
        response.message = message
        self.record('post_action', request_id=request_id, kind_name=pa.KIND_NAMES.get(kind, str(kind)), target=target,
                    reason=reason, accepted=bool(released), released=released, blockers=blockers, message=message)
        line = (f'[사후 조치 {request_id}] {pa.KIND_NAMES.get(kind)} {target}: {message}'
                + (f' — 남김: {"; ".join(blockers)}' if blockers else ''))
        # rclpy는 한 호출 위치에서 로그 등급이 바뀌면 오류를 낸다(작업 관리가 죽었다): 등급마다 호출 위치를 나눈다
        if released:
            self.get_logger().warn(line)
        else:
            self.get_logger().info(line)
        self.publish_holds()
        return response

    def release_failure(self, target, request_id, reason):
        hold = self.book.by_failure(target)
        if hold is None or hold['state'] != hb.FAILED:
            return [], [f'실패 사건 {target}이 없거나 실패로 끝난 보류가 아니다'], '아무것도 풀지 않았다'
        rel = hold.get('released', {})
        blockers, robots, objects, station = [], [], [], False
        for robot in hold['robot_ids']:
            if robot in rel.get('robots', []):
                continue
            out = pa.robot_blockers(self.robot_facts(robot))
            (blockers.extend(out) if out else robots.append(robot))
        carrying = {o: team for team, slots in self.carrying.items() for o in slots.values()}
        for obj in hold['object_ids']:
            if obj in rel.get('objects', []):
                continue
            out = pa.object_blockers(obj, carrying.get(obj, ''))
            (blockers.extend(out) if out else objects.append(obj))
        if hold['station_id'] and not rel.get('station'):
            out = pa.station_blockers(hold['station_id'], self.fresh(self.station_occupied, hold['station_id']))
            (blockers.extend(out) if out else None)
            station = not out
        if not (robots or objects or station):
            return [], blockers, '조건이 맞는 것이 없어 아무것도 풀지 않았다'
        with self.lock:
            left = self.book.release(hold, boottime(), request_id, reason, robots, objects, station)
        # 그 사건 때문에 걸린 구동 잠금만 푼다(전체 정지·고장 잠금은 각자의 경로로만)
        unlocked = []
        for robot in robots:
            for holder in pa.EVENT_LOCKS:
                if holder in self.gate_holders(robot) and self.unlock_gate(robot, holder):
                    unlocked.append(f'{robot}:{holder}')
        team_id = hold['team_id']
        if team_id and not left['robots'] and self.in_handover.get(team_id):
            self.in_handover[team_id] = False         # 두 로봇이 모두 서 있고 비어 있음을 확인했다: 인계는 끝난 것이다
        self.refresh_halted()
        restarted = bool(team_id) and self.maybe_restart_team(team_id)
        released = robots + objects + ([hold['station_id']] if station else [])
        message = (f'{target}: {", ".join(released)} 격리 해제' + (f', 구동 잠금 해제 {", ".join(unlocked)}' if unlocked else '')
                   + (f', {team_id} 운송 루프 다시 띄움' if restarted else ''))
        return released, blockers, message

    def release_corridor(self, target, request_id, reason):
        c = self.corridors.get(target)
        if c is None:
            return [], [f'통로 {target}이 없다'], '아무것도 풀지 않았다'
        if c['state'] != CorridorState.STATE_BLOCKED_UNKNOWN:
            return [], [f'{target}은 막힌 상태(BLOCKED_UNKNOWN)가 아니다({CORRIDOR_NAMES[c["state"]]})'], '아무것도 풀지 않았다'
        blockers = pa.corridor_blockers(target, {r: self.corridor_where(r, target) for r in self.fleet.robots})
        if blockers:
            return [], blockers, '통로 안에 로봇이 없는 것을 확인하지 못해 풀지 않았다'
        self.set_corridor(target, CorridorState.STATE_FREE)
        return [target], [], f'{target} FREE(모든 로봇이 통로 밖. 장애물 제거는 관측하지 않았다: 운영자 사유로 기록)'

    def release_safe_stop(self, target, request_id, reason):
        if not self.safe_stop:
            return [], ['전체 정지 중이 아니다'], '아무것도 풀지 않았다'
        robots = [r for team_id in self.team_ids for r in self.team_robots(team_id)]
        blockers = pa.safe_stop_blockers({r: self.stopped_now(r) for r in robots})
        if blockers:
            return [], blockers, '모든 로봇의 실제 정지를 확인하지 못해 풀지 않았다'
        with self.lock:
            was, self.safe_stop = self.safe_stop, ''
            for hold in self.book.find_active(reason_code='SAFE_STOP'):
                hold['review_requested'] = True
        unlocked = [r for r in robots if 'safe_stop' in self.gate_holders(r) and self.unlock_gate(r, 'safe_stop')]
        self.record('safe_stop', phase='release', request_id=request_id, reason=reason, was=was, unlocked=unlocked)
        return ['SAFE_STOP'], [], (f'전체 정지 해제(새 작업 승인 가능). 구동 잠금 safe_stop 해제: {", ".join(unlocked) or "없음"}. '
                                  '다른 잠금은 그대로')

    def release_fault(self, target, request_id, reason):
        r = self.fleet.robots.get(target)
        if r is None or r['state'] != fleet_mod.FAULT:
            return [], [f'{target}은 고장 상태가 아니다'], '아무것도 풀지 않았다'
        blockers = pa.fault_blockers(self.robot_facts(target))
        if blockers:
            return [], blockers, f'{target}의 실제 상태가 조건에 맞지 않아 예비로 되돌리지 않았다'
        with self.lock:
            self.fleet.reinstate(target)
            self.fault_since.pop(target, None)
            self.faulting.discard(target)             # 다시 건전성 판정을 받는다(또 응답이 끊기면 고장)
        unlocked = 'fault' in self.gate_holders(target) and self.unlock_gate(target, 'fault')
        self.refresh_halted()
        self.publish_fleet()
        if self.agent:                                # 예비로 돌아온 로봇은 자리에 없으므로 Agent 권한도 없다(결합 확인)
            self.agent.sync_bindings()
        self.record('fleet_reinstate', robot=target, request_id=request_id, reason=reason)
        return [target], [], f'{target} 고장 → 예비(AVAILABLE)' + (', 구동 잠금 fault 해제' if unlocked else '')

    def on_assignment_check(self, request, response):
        """배정 유효성(설계 7.11절, 계약 5.3절). 그 실행이 이 작업 관리가 보내고 아직 끝나지 않은 것이고(원장에
        열려 있음), 작업이면 배정 세대가 지금 것과 같을 때만 유효하다. 전체 정지 중이면 무효다. 권한의 기한은 실행기가
        요청을 보낸 시각 + validity_s로 실행기가 계산한다. 재시작하면 세션이 바뀌고 이전 실행은 원장에서 UNCERTAIN이다."""
        response.d_session_id = self.d_session
        with self.lock:
            rec = self.execs.records.get(request.execution_id)
            task = self.tasks.get(request.task_id) if request.task_id else None
            fleet_state = self.fleet.robots.get(request.robot_id, {}).get('state')
            if self.safe_stop:
                reason = 'SYSTEM_SAFE_STOP'
            elif fleet_state != fleet_mod.ASSIGNED:
                # 고장으로 내렸거나 예비인 로봇: 다시 뜬 고장 로봇의 과거 명령도 여기서 막힌다(설계 9.10절)
                reason = f'ROBOT_NOT_ASSIGNED:{fleet_state or "UNKNOWN"}'
            elif rec is None:
                reason = 'EXECUTION_UNKNOWN'
            elif rec['state'] not in ('SENT', 'ACCEPTED'):
                reason = f'EXECUTION_CLOSED:{rec["state"]}'
            elif rec['robot'] != request.robot_id:
                reason = 'ROBOT_MISMATCH'
            elif task is not None and (task['generation'] != request.assignment_generation or task['team'] == ''):
                reason = 'ASSIGNMENT_STALE'
            elif task is not None and task['state'] in (GroupTask.STATE_FAILED, GroupTask.STATE_CANCELED,
                                                        GroupTask.STATE_COMPLETED):
                reason = f'TASK_CLOSED:{STATE_NAMES[task["state"]]}'
            else:
                reason = ''
        response.valid = not reason
        response.validity_s = self.assignment_validity if response.valid else 0.0
        response.reason = reason
        if reason:
            self.record('assignment_check', robot=request.robot_id, execution_id=request.execution_id, valid=False,
                        reason=reason, a_session=request.a_session_id)
        return response

    def on_hold_request(self, request, response):
        if request.team_id not in self.team_ids:
            response.accepted, response.message = False, f'팀 {request.team_id!r}가 없다'
            return response
        reason = request.reason.strip() or '운영자 보류'
        existing = self.book.find_active(reason_code='OPERATOR_HOLD', team_id=request.team_id)
        hold = self.hold_team(request.team_id, 'OPERATOR_HOLD', reason, source='OPERATOR', auto=False,
                              time_limit=self.operator_hold_limit)
        response.accepted, response.hold_id = True, hold['hold_id']
        response.message = (f'이미 운영자 보류 중이다({hold["hold_id"]})' if existing
                            else '보류를 걸었다. 진행 중 팔 동작은 끝까지 하고, 주행은 세운다')
        return response

    def on_supervisor_restart(self, request, response):
        """공용 감독기의 재시작 요청(설계 9.8·9.7절). REQUEST면 영향 팀을 보류(NODE_RESTART)하고 작업 관리의 예산을 본다.
        READY면 그 노드를 보류의 대기 목록에서 뺀다(보류는 재판정에서 정지·적재·진행 중 동작을 확인한 뒤 풀린다).
        FAILED거나 예산이 소진됐으면 그 팀의 보류를 실패로 끝내 격리한다(RESTART_BUDGET_EXHAUSTED)."""
        P = SupervisorRestart.Request
        proc, team, detail = request.process, request.team_id, request.detail.strip()
        if request.robot_id:
            # 로봇에 딸린 노드: 영향 팀은 지금 그 로봇이 앉은 팀이다(예비 재배정으로 바뀐다). 예비·고장 로봇이면 팀 없음
            team = (self.fleet.team_of(request.robot_id) or '') if request.robot_id in self.fleet.robots else ''
        response.d_session_id = self.d_session
        phase = {P.PHASE_REQUEST: 'request', P.PHASE_READY: 'ready', P.PHASE_FAILED: 'failed',
                 P.PHASE_STARTUP: 'startup'}.get(request.phase, f'?{request.phase}')
        if team and team not in self.team_ids:
            response.accepted, response.message = False, f'팀 {team!r}가 없다'
        elif request.phase == P.PHASE_STARTUP:
            response.accepted, response.message = True, '작업 관리가 있다: 띄워도 된다'
        elif request.phase == P.PHASE_REQUEST:
            now = time.time()
            with self.lock:
                history = [t for t in self.restarts.get(proc, []) if now - t < self.restart_window]
                exhausted = len(history) >= self.restart_limit
                if not exhausted:
                    history.append(now)
                self.restarts[proc] = history
            if exhausted:
                response.accepted = False
                response.message = (f'작업 관리의 재시작 예산 소진({len(history)}/{self.restart_limit}회, '
                                    f'{self.restart_window:.0f}초)')
                if team:
                    response.hold_id = self.isolate_for_restart(team, proc, response.message)
            else:
                response.accepted = True
                response.message = f'재시작 허가({len(history)}/{self.restart_limit}회째)'
                if team:
                    hold = self.hold_team(team, 'NODE_RESTART', f'비핵심 노드 재시작: {proc}({detail})',
                                          time_limit=self.restart_hold_limit)
                    with self.lock:
                        hold['restart_pending'] = sorted(set(hold.get('restart_pending', [])) | {proc})
                    response.hold_id = hold['hold_id']
        elif request.phase == P.PHASE_READY:
            with self.lock:
                held = self.book.find_active(reason_code='NODE_RESTART', team_id=team) if team else []
                for hold in held:
                    hold['restart_pending'] = [n for n in hold.get('restart_pending', []) if n != proc]
            response.accepted = True
            response.hold_id = held[0]['hold_id'] if held else ''
            response.message = '준비 확인을 받았다' + (': 보류를 재판정한다' if held else '')
        elif request.phase == P.PHASE_FAILED:
            response.accepted, response.message = True, '재시작 실패를 받았다'
            if team:
                response.hold_id = self.isolate_for_restart(team, proc, f'감독기가 다시 띄우지 못했다: {detail}')
        else:
            response.accepted, response.message = False, f'모르는 단계 {request.phase}'
        self.record('supervisor', phase=phase, process=proc, team=team, supervisor=request.supervisor_id,
                    attempt=request.attempt, accepted=response.accepted, hold_id=response.hold_id,
                    message=response.message, detail=detail)
        text = f'[감독기] {proc}({team or "팀 없음"}) {phase}: {response.message}'
        if phase in ('request', 'failed') or not response.accepted:   # rclpy는 한 호출 자리에서 수준을 바꾸면 오류: 자리를 나눈다
            self.get_logger().warn(text)
        else:
            self.get_logger().info(text)
        self.persist()
        return response

    def isolate_for_restart(self, team, proc, why):
        """다시 띄울 수 없는 노드: 그 팀의 재시작 보류를 실패로 끝나게 한다(정지를 확인한 뒤 FAILED_ISOLATED)."""
        hold = self.hold_team(team, 'NODE_RESTART', f'비핵심 노드 재시작 불가: {proc}({why})',
                              terminal_cause='RESTART_BUDGET_EXHAUSTED')
        with self.lock:
            hold['terminal_cause'] = 'RESTART_BUDGET_EXHAUSTED'
            if proc not in hold['detail']:
                hold['detail'] += f' / 재시작 불가: {proc}({why})'
        return hold['hold_id']

    def on_resume_review(self, request, response):
        with self.lock:
            response.accepted, response.message = self.book.request_review(request.hold_id)
        self.record('resume_review', hold_id=request.hold_id, accepted=response.accepted, message=response.message)
        return response

    def on_cancel(self, request, response):
        with self.lock:
            task = self.tasks.get(request.task_id)
            if task is None:
                response.accepted, response.message = False, f'작업 {request.task_id!r}가 없다'
            elif task['state'] != GroupTask.STATE_QUEUED:
                response.accepted = False
                response.message = (f'{STATE_NAMES.get(task["state"], "?")} 작업은 취소하지 않는다(물체가 어디 있는지 확정할 수 없다). '
                                    '실행 중이면 보류(/fleet/holds/request)로 멈춘다')
            else:
                response.accepted, response.message = True, '대기 작업을 취소했다'
        self.record('cancel', task_id=request.task_id, accepted=response.accepted, reason=request.reason, message=response.message)
        if response.accepted:
            self.set_task(task, state=GroupTask.STATE_CANCELED, message=f'취소: {request.reason or "운영자 요청"}')
        return response

    def on_corridor_weight(self, request, response):
        """운영자의 통로 가중치 설정. 다음 허가부터 적용한다(지금 통로에 있거나 허가를 받은 로봇은 그대로 둔다)."""
        cid = request.corridor_id
        try:
            weight = corridor_policy.clamp_weight(request.weight)
        except ValueError as e:
            weight = None
            response.accepted, response.message = False, str(e)
        if weight is not None:
            with self.lock:
                c = self.corridors.get(cid)
                if c is None:
                    response.accepted, response.message = False, f'통로 {cid!r}가 없다'
                else:
                    before, c['weight'] = c['weight'], weight
                    c['revision'] += 1
                    closed = corridor_policy.is_closed(weight)
                    response.accepted, response.weight, response.closed = True, weight, closed
                    response.message = (f'통로 {cid} 가중치 {before:g} → {weight:g}' + (' (폐쇄: 새 허가를 내지 않는다)' if closed else '')
                                        + (f'. 지금 {c["owner"]}가 쓰고 있다(세우지 않는다)' if c['owner'] else ''))
        self.record('corridor_weight', request_id=request.request_id, corridor=cid, weight=request.weight,
                    accepted=response.accepted, applied=response.weight, closed=response.closed, reason=request.reason,
                    message=response.message)
        # rclpy 로거는 한 호출 자리에서 심각도를 바꾸면 예외를 낸다: 자리를 나눈다
        if response.accepted:
            self.get_logger().info(f'[통로 가중치] {response.message}')
            self.publish()
        else:
            self.get_logger().warn(f'[통로 가중치] 거절: {response.message}')
        return response

    def publishers_problem(self, key, robot, topic):
        endpoints = [(e.node_namespace, e.node_name) for e in self.get_publishers_info_by_topic(topic)]
        problems = input_guard.unexpected_publishers(self.sources, key, robot, endpoints)
        if problems:
            return f'정해 두지 않은 발행자 {", ".join(problems)}'
        # 이름을 아직 모르는 발행자: 디스커버리 직후에는 정상이다. 계속 남아 있을 때만 문제로 본다
        if input_guard.unknown_publishers(endpoints):
            since = self.unknown_since.setdefault((key, robot), boottime())
            if boottime() - since > input_guard.UNKNOWN_HOLD:
                return f'이름을 알 수 없는 발행자가 {input_guard.UNKNOWN_HOLD:.0f}초 넘게 남아 있다'
        else:
            self.unknown_since.pop((key, robot), None)
        return ''

    def check_sources(self):
        """1초마다 입력 토픽의 발행자를 본다. 메시지 하나하나의 발신자는 알 수 없어 토픽 단위로 본다."""
        checks = [('receipts', '', '/inbound/receipts')]
        for team_id in self.team_ids:
            team = self.site.team(team_id)
            for robot in (team['manipulator'], team['transport']):
                checks += [('amcl_pose', robot, f'/{robot}/amcl_pose'), ('battery_state', robot, f'/{robot}/battery_state'),
                           ('battery_low', robot, f'/{robot}/battery_low'),
                           ('actuation_state', robot, f'/{robot}/actuation_state')]
            checks.append(('load_state', team['transport'], f'/{team["transport"]}/load_state'))
        for key, robot, topic in checks:
            if (key, robot) not in self.distrusted:
                problem = self.publishers_problem(key, robot, topic)
                if problem:
                    self.distrust(key, robot, problem)

    def on_pose(self, robot, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if robot in self.pose_bad:
            return                                    # 믿지 않는 위치는 쓰지 않는다(통로를 비었다고 보지 않게 된다)
        now = (p.x, p.y, boottime())
        jump = input_guard.pose_jump(self.pose_seen.get(robot), now)
        self.pose_seen[robot] = now
        if jump:
            self.distrust('amcl_pose', robot, jump)
            return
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
        """상태 전이 하나를 기록 파일에 남기고(한 줄에 JSON 하나), 상태 파일(영속 원장)을 새로 쓴다.
        상태가 바뀌는 곳은 모두 기록을 남기므로, 기록한 뒤에 보내는 명령은 원장에 남은 뒤에 나간다."""
        self.ledger.write(json.dumps(dict(wall_time=round(time.time(), 3), kind=kind, **fields), ensure_ascii=False) + '\n')
        self.persist()

    # ── 영속 원장(ledger_store.py, 설계 7.9절) ────────────────────────────
    def snapshot(self):
        with self.lock:
            tasks = {tid: {k: v for k, v in t.items() if k != 'budget'} for tid, t in self.tasks.items()}
            return dict(
                saved_wall=time.time(), tasks=tasks, order=list(self.order), receipts=sorted(self.receipts),
                corridors=self.corridors, grant_count=self.grant_count, inventory=self.inventory, reserved=self.reserved,
                carrying={team: {str(i): o for i, o in slots.items()} for team, slots in self.carrying.items()},
                transfer_count=self.transfer_count, trip_count=self.trip_count, trip_root=self.trip_root,
                in_handover=self.in_handover, stopped=self.stopped, safe_stop=self.safe_stop,
                distrusted=[[k, r, why] for (k, r), why in self.distrusted.items()],
                object_budget=self.object_budget, holds=self.book.to_dict(), executions=self.execs.to_dict(),
                restarts=self.restarts, fleet=self.fleet.to_dict(), locations=self.locations.to_dict(), map=dict(self.map))

    def persist(self):
        """상태 파일을 새로 쓴다. 쓰지 못하면 오류를 남긴다(운영은 계속하지만 재시작 뒤에는 되살릴 수 없다)."""
        if not self.persist_ready:
            return
        try:
            with self.lock:
                ledger_store.save(self.state_path, self.snapshot())
        except Exception as e:
            self.get_logger().error(f'상태 파일을 쓰지 못했다({e})', throttle_duration_sec=10.0)

    def restore_state(self, s):
        """상태 파일에서 되살린다. 실제 상태와의 대조는 startup()이 한다. 진행 중이던 보류는 정지를 다시 확인한다."""
        now = boottime()
        location_changes = []
        with self.lock:
            if s.get('locations'):
                # 지점 revision은 이어 쓴다. 꺼져 있는 동안 배치 파일이 바뀌었으면 지금 반영하고 기록한다
                self.locations = loc_mod.LocationBook(s['locations'])
                location_changes = self.locations.apply(self.site.layout)
            self.object_budget = {o: dict(b) for o, b in s.get('object_budget', {}).items()}
            for tid in s['order']:
                t = dict(s['tasks'][tid])
                t['budget'] = self.object_budget.setdefault(t['object'], {})
                self.tasks[tid] = t
            self.order, self.receipts = list(s['order']), set(s['receipts'])
            for cid, c in s['corridors'].items():
                if cid in self.corridors:
                    self.corridors[cid] = dict(c)
                    self.corridors[cid].setdefault('weight', 0.0)        # 가중치가 없던 때의 상태 파일
                    if c['state'] in (CorridorState.STATE_RESERVED, CorridorState.STATE_OCCUPIED):
                        self.restore_corridors.append(cid)
            self.grant_count, self.transfer_count, self.trip_count = s['grant_count'], s['transfer_count'], s['trip_count']
            self.trip_root = dict(s.get('trip_root', {}))
            self.inventory, self.reserved = dict(s['inventory']), dict(s['reserved'])
            self.carrying = {team: {int(i): o for i, o in slots.items()} for team, slots in s['carrying'].items()}
            self.in_handover, self.stopped, self.safe_stop = dict(s['in_handover']), dict(s['stopped']), s['safe_stop']
            self.distrusted = {(k, r): why for k, r, why in s.get('distrusted', [])}
            self.restarts = {p: list(ts) for p, ts in s.get('restarts', {}).items()}
            self.fleet.restore(s.get('fleet', {}))   # 자리 배정과 고장은 그대로 이어진다(고장 로봇이 저절로 돌아오지 않는다)
            for team_id in self.team_ids:
                self.apply_seats(team_id)
                self.set_partners(team_id)
            self.book = hb.HoldBook.from_dict(s['holds'], now)
            self.execs = ledger_store.Executions(s['executions']['records'], s['executions']['attempts'])
            self.refresh_halted()
        if location_changes:
            self.record('location_changes', cause='restore', changes=location_changes)
        self.record('restore', phase='loaded', tasks=len(self.tasks), holds=len(self.book.active()),
                    isolated=sorted(self.book.isolated()[0]), open_executions=len(self.execs.open()),
                    corridors_to_check=self.restore_corridors, saved_wall=s.get('saved_wall'))

    def home_side(self, robot):
        """위치 추정으로 볼 때 로봇이 입고 쪽(모든 통로의 서쪽 끝보다 0.6 m 넘게 서쪽)에 있는가. 모르면 None."""
        pose = self.poses.get(robot)
        if pose is None or robot in self.pose_bad:
            return None
        return pose[0] < min(c['x_min'] for c in self.site.corridors.values()) - 0.6

    def startup(self, restored):
        """되살렸으면 실제 상태와 대조한 뒤에, 아니면 바로 팀을 움직인다. 대조가 끝나기 전에는 새 작업을 시작하지 않는다.
        - 점유·예약 통로: 그 로봇이 통로 밖에 있는 것이 위치 추정으로 확인되면 FREE, 아니면 BLOCKED_UNKNOWN(관측 없이 비우지 않는다)
        - 팀이 일을 하던 중이었으면(실은 물품, 인계 중, 결과를 모르는 실행, 실행을 하나라도 보낸 작업, 입고 쪽 밖의 로봇)
          결과를 확정할 수 없다: 다시 보내지 않고 보류한 뒤 실패 사건으로 격리한다
        - 실행을 하나도 보내지 않은 배정 작업은 대기로 되돌리고 예약을 푼다"""
        if restored:
            robots = [r for team_id in self.team_ids for r in self.team_robots(team_id)]
            # 상태 파일만으로 일하던 중이 분명하면(실은 물품, 인계 중, 결과를 모르는 실행) 위치를 기다리기 전에 먼저 세운다
            for team_id in self.team_ids:
                team_robots = self.team_robots(team_id)
                with self.lock:
                    busy = (self.carrying.get(team_id) or self.in_handover.get(team_id)
                            or any(r['robot'] in team_robots for r in self.execs.open()))
                if busy:
                    self.lock_gates(team_robots, 'restart')
            end = boottime() + 15.0
            while rclpy.ok() and boottime() < end and not all(r in self.poses for r in robots):
                time.sleep(0.5)
            for cid in self.restore_corridors:
                c = self.corridors[cid]
                seen_out = c['owner'] and self.outside(c['owner'], cid)
                self.set_corridor(cid, CorridorState.STATE_FREE if seen_out else CorridorState.STATE_BLOCKED_UNKNOWN,
                                  '' if seen_out else c['owner'], '' if seen_out else c['grant'])
            for team_id in self.team_ids:
                self.reconcile_team(team_id)
            if self.safe_stop:                        # 구동 게이트가 다시 떴을 수 있다: 잠금을 다시 건다
                for robot in robots:
                    if self.gate_lock[robot].wait_for_service(timeout_sec=5.0):
                        self.gate_lock[robot].call_async(SetDriveLock.Request(holder='safe_stop', locked=True))
            self.record('restore', phase='reconciled', holds=[h['hold_id'] for h in self.book.active()],
                        corridors={cid: CORRIDOR_NAMES[c['state']] for cid, c in self.corridors.items()})
            self.publish_holds()
        if self.require_time:
            end = boottime() + 120.0
            while rclpy.ok() and not self.time_armed and boottime() < end:
                time.sleep(0.5)
            if not self.time_armed:
                self.get_logger().error(f'시간 유효성이 120초 안에 VALID가 되지 않았다({self.time_invalid()}): '
                                        '팀을 띄우되 시간 유효성 보류가 다음 단계를 막는다')
                self.time_armed = True
        for team_id in self.team_ids:
            self.start_team(team_id)

    def start_team(self, team_id):
        """팀의 운송 루프를 띄운다. 이미 돌고 있으면 띄우지 않는다(사후 조치 뒤 다시 띄울 때 루프가 둘이 되지 않게)."""
        with self.lock:
            if team_id in self.team_running:
                return False
            self.team_running.add(team_id)

        def run():
            try:
                self.team_loop(team_id)
            finally:
                with self.lock:
                    self.team_running.discard(team_id)
        threading.Thread(target=run, daemon=True).start()
        return True

    def lock_gates(self, robots, holder):
        """구동 게이트에 잠금을 건다(이미 걸려 있으면 그대로). 서비스가 없으면 기록을 남긴다."""
        for robot in robots:
            if self.gate_lock[robot].wait_for_service(timeout_sec=5.0):
                self.gate_lock[robot].call_async(SetDriveLock.Request(holder=holder, locked=True))
            else:
                self.record('restore', phase='gate_unreachable', robot=robot, holder=holder)

    def reconcile_team(self, team_id):
        team = self.site.team(team_id)
        robots = self.team_robots(team_id)
        with self.lock:
            open_tasks = self.open_tasks(team_id)
            roots = {t['root'] for t in open_tasks if t.get('root')} | ({self.trip_root[team_id]} if team_id in self.trip_root else set())
            open_execs = [r for r in self.execs.open() if r['robot'] in robots or r['root'] in roots]
            touched = {r['root'] for r in self.execs.records.values()}
            started = [t for t in open_tasks if t.get('root') in touched]
            carrying = dict(self.carrying.get(team_id, {}))
            handover = bool(self.in_handover.get(team_id))
        busy, why = ledger_store.in_flight(team, carrying, handover, open_execs, {r: self.home_side(r) for r in robots})
        if started:
            busy, why = True, why + [f'실행을 보낸 작업 {[t["id"] for t in started]}']
        if not open_tasks and not carrying and not handover and not open_execs:
            busy = False                              # 하던 일이 없다: 위치만 보고 실패로 만들지 않는다(다음 회차가 위치를 확인한다)
        for rec in open_execs:
            # 실행기에 실제로 어떻게 됐는지 묻는다(주행·정차는 실행기가 모른다). 지금은 기록만 하고, 일하던 중이면 격리한다
            q = self.executor_query(rec['robot'])(rec['execution_id']) if rec['operation'] not in ('NAVIGATE', 'DOCK') else None
            known = f'실행기: {q.state} {q.message}' if q is not None and q.known else '실행기도 모른다'
            self.execs.finish(rec['execution_id'], 'UNCERTAIN', f'재시작: 결과를 확정할 수 없다({known})', time.time())
            self.record('restore', phase='queried', execution_id=rec['execution_id'], step_key=rec['step_key'], executor=known)
        if busy:
            self.record('restore', phase='in_flight', team=team_id, reasons=why)
            # 죽기 전에 보낸 주행 목표는 Nav2가 계속 따라간다(취소할 손잡이가 없다): 구동 게이트를 잠가 바로 세운다.
            # 실패로 끝나도 이 잠금은 풀지 않는다(물리 잠금은 사후 조치로 푼다)
            self.lock_gates(robots, 'restart')
            self.hold_team(team_id, 'RESTART_UNCERTAIN', f'재시작 전에 하던 일의 결과를 확정할 수 없다: {"; ".join(why)}',
                           terminal_cause='RECOVERY_UNSUPPORTED')
            return
        for task in open_tasks:                       # 실행을 하나도 보내지 않았다: 대기로 되돌린다
            with self.lock:
                self.reserved.pop(task['destination'], None)
                task.update(team='', destination='')
            self.set_task(task, state=GroupTask.STATE_QUEUED, step='', message='재시작: 시작 전이라 대기로 되돌렸다')

    def publish(self):
        with self.lock:
            tasks = GroupTaskList(stamp=self.get_clock().now().to_msg())
            for task_id in self.order:
                t = self.tasks[task_id]
                tasks.tasks.append(GroupTask(
                    task_id=task_id, receipt_event_id=t['receipt'], object_id=t['object'], team_id=t['team'],
                    assignment_generation=t['generation'], state=t['state'], step=t['step'],
                    source_location_id=t['source'], destination_location_id=t['destination'], message=t['message'],
                    source_location_revision=int(t.get('source_revision', 0)),
                    destination_location_revision=int(t.get('destination_revision', 0)),
                    map_revision=int(t.get('map_revision', 0))))
            corridors = CorridorStateList(stamp=tasks.stamp)
            for cid, c in sorted(self.corridors.items()):
                corridors.corridors.append(CorridorState(
                    corridor_id=cid, state=c['state'], owner_robot_id=c['owner'], active_grant_id=c['grant'],
                    corridor_revision=c['revision'], weight=float(c['weight']), closed=corridor_policy.is_closed(c['weight'])))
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
        # 받은 때의 발행자도 본다(1초 감시 사이에 나타났다 사라지는 발행자). 그래도 메시지의 발신자를 아는 것은 아니다
        problem = '' if ('receipts', '') in self.distrusted else self.publishers_problem('receipts', '', '/inbound/receipts')
        if problem:
            self.distrust('receipts', '', problem)
        with self.lock:
            if msg.receipt_event_id in self.receipts:
                return                                # 같은 사건을 다시 받았다: 새 작업을 만들지 않는다
            if ('receipts', '') in self.distrusted:
                reason = f'입고 등록을 멈췄다({self.distrusted[("receipts", "")]})'
            else:
                live = {t['object'] for t in self.tasks.values()
                        if t['state'] not in (GroupTask.STATE_FAILED, GroupTask.STATE_CANCELED, GroupTask.STATE_COMPLETED)}
                reason = input_guard.receipt_problem(msg.receipt_event_id, msg.object_id, live | set(self.inventory.values()))
            if reason:
                self.record('receipt_rejected', receipt=msg.receipt_event_id, object=msg.object_id, station=msg.station_id,
                            reason=reason)
                self.get_logger().error(f'입고 사건 {msg.receipt_event_id!r}({msg.object_id!r})를 받지 않는다: {reason}')
                return
            self.receipts.add(msg.receipt_event_id)
            team_id = self.site.team_of_station(msg.station_id)
            task = dict(id=f'task-{len(self.order) + 1:04d}', receipt=msg.receipt_event_id, object=msg.object_id,
                        source=msg.station_id, destination='', team='', generation=0, state=GroupTask.STATE_QUEUED,
                        step='', message='', root='', budget=self.object_budget.setdefault(msg.object_id, {}))
            # 같은 물품이 새 작업 ID로 다시 와도 이미 쓴 추가 시도 예산을 이어 쓴다(설계 9.5절: 새 task_id로 초기화하지 않는다)
            self.tasks[task['id']] = task
            self.order.append(task['id'])
            self.record('receipt', receipt=msg.receipt_event_id, object=msg.object_id, station=msg.station_id, task_id=task['id'])
        if team_id is None or team_id not in self.team_ids:
            self.set_task(task, state=GroupTask.STATE_FAILED, message=f'입고 지점 {msg.station_id}을 맡는 팀이 없다')
        else:
            self.set_task(task)

    def next_queued(self, team_id, wait):
        """이 팀의 입고 지점에서 가장 먼저 등록된 대기 작업. wait초(None이면 끝없이) 기다려도 없으면 None.
        후속 작업 승인(설계 9.5절): 전체 정지 중이거나, 입고 지점·물품이 실패 사건으로 격리됐으면 내주지 않는다."""
        station = self.site.team(team_id)['dock']
        end = None if wait is None else time.time() + wait
        while rclpy.ok():
            with self.lock:
                for task_id in self.order:
                    t = self.tasks[task_id]
                    if t['state'] != GroupTask.STATE_QUEUED or t['source'] != station:
                        continue
                    block = hb.follow_up_block(self.book, (), station, t['object'], self.safe_stop)
                    if block:
                        if t['message'] != f'시작 보류: {block}':
                            self.set_task(t, message=f'시작 보류: {block}')
                            self.record('follow_up_blocked', task_id=t['id'], reason=block)
                        continue
                    return t
            if end is not None and time.time() > end:
                return None
            time.sleep(0.5)
        return None

    def free_slots(self, team_id):
        """비어 있고 예약도 없는 유효한 자리가 있는 첫 선반의 (선반 ID, 자리 목록). 비활성 지점(E-32)은 쓰지 않는다."""
        with self.lock:
            by_rack = {}
            for slot in self.site.destination_slots(team_id):
                if slot not in self.inventory and slot not in self.reserved and self.locations.active(slot):
                    by_rack.setdefault(self.site.rack_of(slot), []).append(slot)
        for rack in self.site.team(team_id)['slots']:
            if by_rack.get(rack):
                return rack, by_rack[rack]
        return None, []

    # ── 등록 지점·지도 버전(설계 7.12절, 시나리오 E-32) ─────────────────────
    def check_map(self):
        """지도와 배치 좌표가 맞지 않으면 운영 중인 팀을 보류한다(새 단계를 막는다). 맞게 되면 재판정에서 풀린다."""
        if self.map['ok']:
            return
        self.get_logger().error(f'[지도] {self.map["detail"]} — 새 단계를 막는다')
        for team_id in self.team_ids:
            if team_id not in self.stopped:
                self.hold_team(team_id, 'MAP_MISMATCH', self.map['detail'])

    def on_layout_reload(self, request, response):
        """배치 파일과 지도 정보를 다시 읽는다(/fleet/layout/reload). 받지 않는 변경이 하나라도 있으면 아무것도 바꾸지 않는다.
        진행 중인 작업은 여기서 건드리지 않는다: 각 팀이 다음 단계 앞에서 새 값으로 다시 확인한다(팔 동작은 끊지 않는다)."""
        try:
            fresh = Site(self.layout_path)
        except Exception as e:
            response.accepted, response.message = False, f'배치 파일을 읽지 못했다: {e}'
            self.record('layout_reload', accepted=False, reason=request.reason, message=response.message)
            return response
        with self.lock:
            problems = loc_mod.layout_problems(self.site.layout, fresh.layout)
            if not problems:
                book = loc_mod.LocationBook(self.locations.to_dict())
                changes = book.apply(fresh.layout)
                for team_id in self.team_ids:
                    self.apply_seats(team_id, fresh)
                self.site = fresh
                self.locations = book
                self.map = loc_mod.map_status(self.map_path, fresh.layout)
                impact = sorted(f'{slot}:{tid}' for slot, tid in self.reserved.items() if not book.active(slot))
                stranded = sorted(f'{slot}:{obj}' for slot, obj in self.inventory.items() if not book.active(slot))
        response.map_revision, response.map_ok = int(self.map['map_revision']), bool(self.map['ok'])
        if problems:
            response.accepted, response.message = False, '받지 않는 변경: ' + '; '.join(problems)
            self.record('layout_reload', accepted=False, reason=request.reason, message=response.message)
            self.get_logger().error(f'[배치] 다시 읽기 거절: {response.message}')
            return response
        response.accepted = True
        response.changed_locations = [f'{c["location_id"]}:{c["change"]}:r{c["revision"]}' for c in changes]
        response.message = (f'바뀐 지점 {len(changes)}개' + (f', 비활성 자리의 예약 {impact}(다음 단계 앞에서 옮긴다)' if impact else '')
                            + (f', 비활성 자리의 재고 {stranded}(그대로 둔다)' if stranded else '')
                            + f'. 지도: {self.map["detail"]}')
        self.record('layout_reload', accepted=True, reason=request.reason, changes=changes, reserved_inactive=impact,
                    inventory_inactive=stranded, map=dict(self.map))
        self.get_logger().info(f'[배치] 다시 읽음: {response.message}')
        self.check_map()
        self.publish()
        self.persist()
        return response

    def destination_plan(self, team_id, task_ids, fixed_rack=None):
        """실은 작업들의 목적지를 지금 유효한 자리로 맞춘 안(locations.plan_destinations). lock 안에서 부른다."""
        current = {tid: self.tasks[tid]['destination'] for tid in task_ids}
        own = {slot for slot, tid in self.reserved.items() if tid in current}
        taken = (set(self.inventory) | set(self.reserved)) - own
        return loc_mod.plan_destinations(current, self.site.team(team_id)['slots'], self.locations.active, taken, fixed_rack)

    def location_ready(self, hold):
        """LOCATION_INACTIVE 보류가 풀려도 되는가: 기다리던 입고 지점이 다시 유효하거나, 실은 물품을 내릴 유효한 자리가 생겼다."""
        need = hold.get('location_need') or {}
        with self.lock:
            if need.get('station'):
                ok = self.locations.active(need['station'])
                return ok, f'입고 지점 {need["station"]} ' + ('다시 유효' if ok else '아직 비활성')
            tasks = [tid for tid in need.get('tasks', []) if tid in self.tasks]
            plan = self.destination_plan(hold['team_id'], tasks, need.get('fixed_rack') or None)
        return plan is not None, ('내릴 유효한 자리가 생겼다' if plan is not None else '내릴 유효한 빈 자리가 아직 모자란다')

    def ensure_destinations(self, team_id, tasks, fixed_rack=None):
        """실은 물품의 목적지가 모두 유효한지 확인하고, 아니면 예약을 같은 팀의 다른 빈 자리로 옮긴다(시나리오 E-32).
        자리가 없으면 팀을 보류(LOCATION_INACTIVE)하고 풀리기를 기다려 다시 본다. 결과: 내릴 선반 ID, 보류가 실패로 끝나면 None.
        fixed_rack: 이미 그 선반 앞에 섰다. 그 선반 안에서만 옮긴다."""
        ids = [t['id'] for t in tasks]
        while rclpy.ok():
            moved = []
            with self.lock:
                plan = self.destination_plan(team_id, ids, fixed_rack)
                if plan is not None:
                    for task in tasks:
                        old, new = task['destination'], plan[task['id']]
                        if new != old:
                            if self.reserved.get(old) == task['id']:
                                self.reserved.pop(old)
                            self.reserved[new] = task['id']
                            task['destination'] = new
                            moved.append((task, old, new))
                        task['destination_revision'] = self.locations.revision(new)
            if plan is not None:
                for task, old, new in moved:
                    why = f'{old} 비활성' if not self.locations.active(old) else '한 선반에 모아 내리려고'
                    self.record('reservation_moved', task_id=task['id'], object=task['object'], team=team_id, old=old, new=new,
                                revision=task['destination_revision'], reason=why)
                    self.set_task(task, message=f'목적지를 {old}에서 {new}로 옮겼다({why})')
                return loc_mod.rack_of(plan[ids[0]]) if ids else (fixed_rack or '')
            detail = (f'실은 물품 {ids}을 내릴 유효한 빈 자리가 없다' + (f'(선반 {fixed_rack} 앞)' if fixed_rack else ''))
            self.hold_team(team_id, 'LOCATION_INACTIVE', detail, time_limit=self.location_hold_limit,
                           extra=dict(location_need=dict(tasks=ids, fixed_rack=fixed_rack or '')))
            team = self.site.team(team_id)
            if not (self.wait_clear(team['manipulator']) and self.wait_clear(team['transport'])):
                return None
        return None

    def wait_station(self, team_id, station):
        """입고 지점이 비활성이면 팀을 보류하고 다시 유효해지기를 기다린다. 결과: 보류가 실패로 끝나면 False."""
        if self.locations.active(station):
            return True
        self.hold_team(team_id, 'LOCATION_INACTIVE', f'입고 지점 {station}이 비활성이다', time_limit=self.location_hold_limit,
                       extra=dict(location_need=dict(station=station)))
        team = self.site.team(team_id)
        return self.wait_clear(team['manipulator']) and self.wait_clear(team['transport'])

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
        (남쪽 로봇에게 남쪽 통로). 운영자가 정한 통로 가중치만큼 그 통로를 덜 쓰고, 폐쇄된 통로는 내주지 않는다
        (corridor_policy). 쓸 수 있는 빈 통로가 요청보다 적으면 있는 만큼만 내주고(결과에 없는 로봇은 나중에
        혼자 다시 요청한다), 하나도 없으면 생길 때까지 기다린다."""
        end = time.time() + timeout
        ys = {cid: c['y'] for cid, c in self.site.corridors.items()}
        while rclpy.ok() and time.time() < end:
            with self.lock:
                free = [cid for cid, c in self.corridors.items() if c['state'] == CorridorState.STATE_FREE]
                weights = {cid: c['weight'] for cid, c in self.corridors.items()}
                best = corridor_policy.choose(requests, free, ys, weights)
                if best:
                    for cid, robot in best:
                        self.grant(cid, robot)
                    return {robot: cid for cid, robot in best}
            if free and boottime() - self.corridor_closed_warned > 60.0:
                self.corridor_closed_warned = boottime()
                self.get_logger().warn(f'빈 통로 {sorted(free)}가 모두 폐쇄되어 있다 — 가중치를 낮출 때까지 기다린다')
                self.record('corridor_wait', robots=[r for r, _ in requests], free=sorted(free), reason='모두 폐쇄')
            time.sleep(1.0)
        return {}

    def corridor_weights(self):
        with self.lock:
            return {cid: c['weight'] for cid, c in self.corridors.items()}

    def better_corridor(self, robot, cid):
        """지금 가중치로 다시 고르면 이 로봇에게 cid가 아닌 다른 통로를 주는가. 주면 그 통로, 아니면 ''.
        cid는 이 로봇이 허가를 갖고 있으므로 빈 통로로 친다."""
        pose = self.poses.get(robot)
        if pose is None:
            return ''
        with self.lock:
            free = [c for c, s in self.corridors.items() if s['state'] == CorridorState.STATE_FREE or c == cid]
            weights = {c: s['weight'] for c, s in self.corridors.items()}
        best = corridor_policy.choose([(robot, pose[1])], free, {c: s['y'] for c, s in self.site.corridors.items()}, weights)
        if corridor_policy.is_closed(weights.get(cid, 0.0)):        # 받은 통로가 닫혔다: 다른 통로가 없어도 들어가지 않는다
            return best[0][0] if best else '(쓸 수 있는 통로 없음: 열릴 때까지 기다린다)'
        return best[0][0] if best and best[0][0] != cid else ''

    def outside(self, robot, cid):
        """위치 추정으로 볼 때 로봇이 통로 밖에 있는가(통로 끝에서 0.6 m 넘게 벗어났는가)."""
        pose, c = self.poses.get(robot), self.site.corridors[cid]
        if robot in self.pose_bad:
            return False                              # 위치를 믿지 않으면 밖에 나왔다고 확정하지 않는다(통로를 비우지 않는다)
        return pose is not None and (pose[0] < c['x_min'] - 0.6 or pose[0] > c['x_max'] + 0.6)

    def passed(self, robot, cid, eastward):
        """위치 추정으로 볼 때 로봇이 통로를 나가는 쪽 끝 너머로 0.6 m 넘게 빠져나왔는가(통로 띠 안에서)."""
        pose, c = self.poses.get(robot), self.site.corridors[cid]
        if pose is None or robot in self.pose_bad:
            return False
        return pose[0] > c['x_max'] + 0.6 if eastward else pose[0] < c['x_min'] - 0.6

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
            # 통로에 들어가기 전(입구 앞 대기 지점까지 가는 동안)에는 운영자의 가중치 변경을 따른다:
            # 허가 뒤 가중치가 바뀌었고 지금 가중치로는 다른 통로가 낫다면 멈추고 허가를 돌려준 뒤 다시 고른다
            weights_at_grant = self.corridor_weights()
            redirect = lambda c=cid, w=weights_at_grant: self.corridor_weights() != w and self.better_corridor(robot, c)
            if not self.navigate(robot, entry, keep=lambda: not redirect()):
                if robot in self.halted:
                    return False                      # 세운 것이다: 통로 상태는 그대로 둔다
                if redirect() and self.outside(robot, cid):
                    better = self.better_corridor(robot, cid)
                    self.get_logger().info(f'{robot}: 통로 {cid}에 들어가기 전에 가중치가 바뀌었다 — 허가를 돌려주고 다시 고른다({better}가 낫다)')
                    self.record('corridor_regrant', robot=robot, corridor=cid, better=better, weights_at_grant=weights_at_grant,
                                weights=self.corridor_weights())
                    self.set_corridor(cid, CorridorState.STATE_FREE)
                    granted = self.acquire([(robot, self.poses.get(robot, entry)[1])])
                    if robot not in granted:
                        return False
                    cid = granted[robot]
                    continue
                # 통로에 들어가기 전이다. 밖에 있는 것이 확인되면 허가를 돌려준다
                self.set_corridor(cid, CorridorState.STATE_FREE if self.outside(robot, cid) else CorridorState.STATE_BLOCKED_UNKNOWN)
                return False
            self.set_corridor(cid, CorridorState.STATE_OCCUPIED, robot, grant)
            # 통로 구간(약 6.4 m)은 정상이면 40초 안팎이다. 150초를 넘기면 막힌 것으로 본다
            # 통과 완료 지점에 정확히 서지 않아도 된다: 나가는 쪽 끝 너머로 빠져나온 것이 위치 추정으로 확인되면 통과로 본다.
            # (지점을 지나친 뒤 방향을 맞추지 못해 "Failed to make progress"로 1분 넘게 통로를 붙잡은 적이 있다)
            if self.navigate(robot, exit_point, attempts=1, keep=lambda: self.in_band(robot, cid), timeout=150.0,
                             done=lambda: self.passed(robot, cid, eastward)):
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
        if msg.robot_id == team['transport']:
            self.last_load[team_id] = msg            # 보류의 재판정이 읽는다(세운 동안에도)
        if self.in_handover.get(team_id) or team['transport'] in self.halted:
            self.load_unknown_since.pop(team_id, None)
            return
        # 인계 밖에서는 실행기가 등록한 물품이 작업 관리가 실었다고 확인한 것과 같아야 한다(싣기·내리기 확인은 인계 중에만 한다)
        if boottime() - self.handover_end.get(team_id, -1e9) > HANDOVER_GRACE:
            with self.lock:
                carrying = dict(self.carrying.get(team_id, {}))
            mismatch = input_guard.load_mismatch(msg.robot_id, team['transport'], list(msg.slot_object_ids),
                                                 list(msg.slot_states), carrying)
            if mismatch:
                self.distrust('load_state', team['transport'], mismatch)
                return
        carried = [(i, oid, s) for i, (oid, s) in enumerate(zip(msg.slot_object_ids, msg.slot_states)) if oid]
        lost = [f'{oid}(자리 {i})' for i, oid, s in carried if s == LoadState.SLOT_LOST]
        unknown = [f'{oid}(자리 {i})' for i, oid, s in carried if s == LoadState.SLOT_UNKNOWN]
        reason = ''
        if lost:
            reason = f'운송 중 적재 이상: {", ".join(lost)}가 적재함에서 사라졌다'
        elif unknown and self.time_invalid():
            # 시간이 무효이면(시뮬레이션 일시정지 등) 센서 표본이 멈춰 판정이 UNKNOWN이 된다: 적재 판정 불가로 세지 않는다
            # (시간 유효성 보류가 팀을 막고, 다시 유효해진 뒤 새 판정으로 재동기화한다). LOST는 그대로 본다
            self.load_unknown_since.pop(team_id, None)
        elif unknown:
            since = self.load_unknown_since.setdefault(team_id, time.time())
            if time.time() - since > LOAD_UNKNOWN_HOLD:
                reason = f'운송 중 적재 판정 불가: {", ".join(unknown)}'
        else:
            self.load_unknown_since.pop(team_id, None)
        if reason:
            self.record('load_alarm', team=team_id, robot=team['transport'], reason=reason)
            self.get_logger().error(f'[{team_id}] {reason} — 팀의 주행을 세운다')
            if lost:                                  # 사라진 물품을 되찾는 검증된 절차는 없다
                self.hold_team(team_id, 'LOAD_LOST', reason, terminal_cause='RECOVERY_UNSUPPORTED')
            else:                                     # 판정이 STOWED로 돌아오면 풀고 이어 간다(재판정 6회, 약 30초)
                self.hold_team(team_id, 'LOAD_UNKNOWN', reason, recheck_limit=6)

    # ── 로봇에게 지시하기 ────────────────────────────────────────────────
    def call(self, client, goal, timeout, keep=None, execution=None, query=None):
        """액션 Goal을 보내고 끝날 때까지 기다린다. 결과(상태·결과 메시지를 가진 응답) 또는 None.
        keep을 주면 기다리는 동안 0.5초마다 불러 보고, False를 돌려주면 Goal을 취소하고 'stopped'를 돌려준다.
        execution = (최상위 실행 ID, 단계 키, 동작, 로봇, 작업 ID)를 주면 새 물리 시도로 하위 실행 ID를 만들어
        보내기 전에 원장에 남기고(SENT), goal UUID와 결과를 이어 적는다."""
        if not client.wait_for_server(timeout_sec=30.0):
            return None
        rec = None
        if execution is not None:
            with self.lock:
                rec = self.execs.begin(*execution, wall=time.time())
            if hasattr(goal, 'execution_id'):
                goal.execution_id = rec['execution_id']
            self.record('exec', execution_id=rec['execution_id'], state='SENT', root=rec['root'], step_key=rec['step_key'],
                        operation=rec['operation'], attempt=rec['attempt'], robot=rec['robot'], task_id=rec['task_id'])

        def end(state, result):
            if rec is not None:
                with self.lock:
                    self.execs.finish(rec['execution_id'], state, result, time.time())
                self.record('exec', execution_id=rec['execution_id'], state=state, result=result)

        accepted, done, box = threading.Event(), threading.Event(), {}
        future = client.send_goal_async(goal)
        drop = False
        if query is not None and self.lost_responses_left > 0:     # 시험용 주입: 이 수락 응답을 잃은 것으로 친다(E-04)
            with self.lock:
                drop, self.lost_responses_left = True, self.lost_responses_left - 1
            self.record('inject', what='lost_accept_response', execution_id=rec and rec['execution_id'])
        future.add_done_callback(lambda f: None if drop else (box.__setitem__('handle', f.result()), accepted.set()))
        if not accepted.wait(20.0):
            if rec is not None and query is not None:
                # 응답을 잃었다: 같은 동작을 다시 하기 전에 실행 ID로 실제로 어떻게 됐는지 묻는다(설계 9.7절)
                found = self.recover_by_query(rec, query, goal, client, timeout, end)
                if found is not None:
                    return found
            end('UNCERTAIN', '수락 응답이 오지 않았다')      # 받아들여졌는지 모른다: 보내지 않았다고 확정하지 않는다
            return None
        if box['handle'] is None or not box['handle'].accepted:
            end('NOT_SENT', '거절됐다')
            return None
        if rec is not None:
            with self.lock:
                self.execs.accepted(rec['execution_id'], box['handle'].goal_id.uuid.tobytes().hex()
                                    if hasattr(box['handle'].goal_id.uuid, 'tobytes') else bytes(box['handle'].goal_id.uuid).hex())
            self.persist()
        result = box['handle'].get_result_async()
        result.add_done_callback(lambda f: (box.__setitem__('result', f.result()), done.set()))
        deadline = time.time() + timeout
        while not done.wait(0.5):
            if keep is not None and not keep():
                box['handle'].cancel_goal_async()
                finished = done.wait(10.0)
                end('DONE' if finished else 'UNCERTAIN',
                    f'취소: 상태 {box["result"].status}' if finished else '취소했지만 끝난 것을 확인하지 못했다')
                return 'stopped'
            if time.time() > deadline:
                if rec is not None and query is not None:   # 결과를 잃었을 수 있다: 실행기에 먼저 묻는다
                    q = query(rec['execution_id'])
                    if q is not None and q.known and q.state in TERMINAL_EXEC:
                        end('DONE', f'결과 유실 뒤 조회: {q.state}: {q.message}')
                        return self.from_query(q)
                box['handle'].cancel_goal_async()
                end('UNCERTAIN', f'{timeout:.0f}초 안에 끝나지 않아 취소했다')
                return None
        status = box['result'].status
        message = getattr(box['result'].result, 'message', '')
        end('DONE', f'상태 {status}' + (f': {message}' if message else ''))
        return box['result']

    @staticmethod
    def from_query(q):
        """실행기 원장의 결과로 액션 응답과 같은 모양을 만든다."""
        r = ExecuteLocalTask.Result(status=q.status, error_code=q.error_code, message=q.message,
                                    manipulation_status=q.manipulation_status,
                                    manipulation_error_code=q.manipulation_error_code, tool_holding=q.tool_holding,
                                    load_state=q.load_state)
        ok = q.state == 'SUCCEEDED'
        return types.SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED if ok else GoalStatus.STATUS_ABORTED, result=r)

    def recover_by_query(self, rec, query, goal, client, timeout, end):
        """수락 응답을 잃은 실행을 되찾는다. 실행기가 알면 끝날 때까지 결과를 묻고, 모르면(받지 못했다) 같은
        실행 ID로 한 번 다시 보낸다(실행기가 같은 ID를 한 번만 실행하므로 중복 동작이 없다). 결과 또는 None."""
        exec_id = rec['execution_id']
        deadline = time.time() + timeout
        resent = False
        while rclpy.ok() and time.time() < deadline:
            q = query(exec_id)
            if q is None:
                time.sleep(1.0)
                continue
            if q.known and q.state in TERMINAL_EXEC:
                self.record('exec_recovered', execution_id=exec_id, state=q.state, message=q.message, resent=resent)
                end('DONE', f'응답 유실 뒤 조회: {q.state}: {q.message}')
                return self.from_query(q)
            if not q.known and not resent:
                resent = True
                self.record('exec_resend', execution_id=exec_id, reason='실행기가 이 실행을 모른다: 같은 ID로 다시 보낸다')
                retry = client.send_goal_async(goal)
                done = threading.Event()
                retry.add_done_callback(lambda f: done.set())
                done.wait(20.0)
            time.sleep(1.0)
        return None

    def executor_query(self, robot):
        """그 로봇 실행기의 실행 조회(QueryExecution)를 부르는 함수. 응답 또는 None."""
        client = self.query_clients.get(robot)

        def ask(exec_id):
            if client is None or not client.wait_for_service(timeout_sec=2.0):
                return None
            done, box = threading.Event(), {}
            future = client.call_async(QueryExecution.Request(execution_id=exec_id))
            future.add_done_callback(lambda f: (box.__setitem__('r', f.result()), done.set()))
            return box.get('r') if done.wait(3.0) else None
        return ask

    def exec_of(self, robot, task=None, step_key='', operation=''):
        """하위 실행의 식별: 작업에 딸린 것은 그 작업의 최상위 실행 ID, 아니면 그 팀의 지금 회차."""
        root = (task or {}).get('root') or self.trip_root.get(self.robot_team(robot) or '', f'trip-none-{robot}')
        return (root, step_key, operation, robot, (task or {}).get('id', ''))

    def navigate(self, robot, pose, attempts=3, keep=None, timeout=300.0, done=None):
        """Nav2로 pose = (x, y, yaw)까지 간다. 중단되면 몇 번 다시 보낸다.
        keep을 주면 주행 중 계속 확인해, False가 되는 순간 주행을 취소하고 False를 돌려준다(다시 보내지 않는다).
        done을 주면 주행 중 계속 확인해, True가 되는 순간 주행을 끝내고 도착으로 본다(목표 자세에 정확히 서지 않아도 될 때).
        보류가 이 로봇을 막으면 주행을 취소해 세우고, 보류가 풀리면 같은 목표를 다시 보낸다(시도로 세지 않는다).
        보류가 실패로 끝나 격리되면 False."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'             # 시각은 0으로 둔다(= 가장 최근 변환 사용)
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose[0]), float(pose[1])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        attempt = 0
        self.docked_at.pop(robot, None)
        while attempt < attempts:
            if not self.wait_clear(robot):
                return False
            predicted = self.predict_leg(robot, pose)
            started = self.get_clock().now()
            response = self.call(self.nav[robot], goal, timeout,
                                 lambda: not self.held(robot) and (keep is None or keep()) and not (done and done()),
                                 execution=self.exec_of(robot, step_key=f'NAV/{robot}/{pose[0]:.2f},{pose[1]:.2f}', operation='NAVIGATE'))
            ok = response is not None and response != 'stopped' and response.status == GoalStatus.STATUS_SUCCEEDED
            if predicted is not None:
                # 걸린 시간은 시뮬레이션 시각으로 잰다(모델을 그렇게 학습했다)
                self.record('leg', robot=robot, goal=[round(float(v), 2) for v in pose], success=ok,
                            actual_s=round((self.get_clock().now() - started).nanoseconds / 1e9, 2),
                            predicted_s=round(predicted[0], 2), predicted_by=predicted[1], path_length=round(predicted[2], 2))
            if response == 'stopped':
                if self.held(robot):
                    self.record('nav_held', robot=robot, goal=[round(float(v), 2) for v in pose], reason=self.held(robot))
                    continue                          # 보류로 세웠다: 풀리기를 기다려 같은 목표를 다시 보낸다
                if done and done():
                    self.record('nav_done_early', robot=robot, goal=[round(float(v), 2) for v in pose])
                    return True                       # 목표 자세 전에 끝낼 조건을 채웠다(예: 통로를 빠져나왔다)
                return False
            if ok:
                return True
            if self.held(robot):                      # 보류로 세우는 사이에 주행이 실패로 끝났다: 시도로 세지 않고 다시 기다린다
                self.record('nav_held', robot=robot, goal=[round(float(v), 2) for v in pose], reason=self.held(robot),
                            response='없음' if response is None else f'상태 {response.status}')
                continue
            attempt += 1
            self.get_logger().warn(f'{robot}: ({pose[0]:.2f}, {pose[1]:.2f})로의 주행이 끝나지 못했다 ({attempt}/{attempts})')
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
        while True:
            if not self.wait_clear(robot):
                return False
            response = self.call(self.dock[robot], goal, 180.0, lambda: not self.held(robot),
                                 execution=self.exec_of(robot, step_key=f'DOCK/{goal.location_id}', operation='DOCK'))
            if response == 'stopped' and self.held(robot):
                self.record('dock_held', robot=robot, location=goal.location_id, reason=self.held(robot))
                continue                              # 보류로 세웠다: 풀리면 지금 자리에서 다시 정차한다
            ok = (response is not None and response != 'stopped' and response.status == GoalStatus.STATUS_SUCCEEDED
                  and response.result.status == DockAtPose.Result.STATUS_SUCCEEDED)
            if ok:
                # 정차 서버가 잰 오차(along: 양수면 목표에 못 미침, cross: 양수면 접근선의 왼쪽)로 실제 자리를 정한다
                res, c, s = response.result, math.cos(target[2]), math.sin(target[2])
                self.docked_at[robot] = (target[0] - res.along_error_m * c - res.cross_error_m * s,
                                         target[1] - res.along_error_m * s + res.cross_error_m * c, target[2])
            if not ok:
                self.record('dock_failed', robot=robot, location=goal.location_id, halted=bool(self.held(robot)),
                            response='없음' if response is None else response if isinstance(response, str)
                            else f'상태 {response.status}: {response.result.message}')
                if self.held(robot) and response is not None and response != 'stopped':
                    continue                          # 보류로 세우는 사이에 정차가 실패로 끝났다: 풀리면 다시 한다
            return ok

    def arrive(self, robot, park, edge):
        """접근 시작점까지 주행한 뒤 정밀 정차한다. 정차에 실패하면 접근 시작점으로 돌아가 다시 한다."""
        for attempt in range(1 + LIMITS['dock']):
            reached = self.navigate(robot, self.site.standoff(park))
            if reached and self.dock_at(robot, park, edge):
                return True
            if self.fleet.robots[robot]['state'] == fleet_mod.FAULT:
                return False                          # 고장으로 자리에서 내렸다: 다시 하지 않는다(추가 시도로 세지 않는다)
            if reached:
                # 정차에 실패한 자리는 작업대 바로 앞이라 Nav2 제어기가 경로를 만들지 못했다("Optimizer fail to compute
                # path"). 접근 시작점으로 가는 주행이 세 번 다 실패해 재시도가 제자리에서 끝났다(Isaac, 2026-12-03).
                # 먼저 접근선을 따라 곧게 물러난다(정차를 마친 뒤 떠날 때와 같은 동작)
                self.leave(robot, park, edge)
            self.record('retry', robot=robot, what='dock', used=attempt + 1, limit=LIMITS['dock'])
            self.get_logger().warn(f'{robot}: 정차에 실패했다 ({attempt + 1}/{1 + LIMITS["dock"]})')
        return False

    def leave(self, robot, park, edge):
        """정차 자세에서 접근 시작점까지 곧게 후진한다."""
        return self.dock_at(robot, self.site.standoff(park), edge, tolerance=0.05)

    def leave_pair(self, m, m_park, t, t_park):
        """나란히 선 두 로봇이 각자 곧게 후진한다. 서로 옆으로 떨어져 같은 방향으로 물러나므로 길이 겹치지 않아 동시에 한다
        (예전에는 한 대씩 해서 회차마다 10초 안팎씩 기다렸다)."""
        return self.together(lambda: self.leave(m, *m_park), lambda: self.leave(t, *t_park))

    def arrive_pair(self, m, m_park, t, t_park):
        """두 로봇이 나란히 정차한다. 접근 시작점끼리 0.8 m 남짓으로 가까워 둘을 동시에 몰아넣지 않는다:
        조작 로봇이 접근 시작점에 닿은 뒤, 조작 로봇이 정밀 정차하는 동안 운송 로봇이 자기 접근 시작점으로 간다.
        운송 로봇의 정밀 정차는 조작 로봇이 선 뒤에 한다. 어느 단계든 실패하면 한 대씩 하는 원래 절차(arrive)로 돌아간다."""
        if not self.navigate(m, self.site.standoff(m_park[0])):
            return self.arrive(m, *m_park) and self.arrive(t, *t_park)
        done = {}
        self.together(lambda: done.setdefault('m', self.dock_at(m, *m_park)) or True,
                      lambda: done.setdefault('t', self.navigate(t, self.site.standoff(t_park[0]))) or True)
        if not done['m'] and not self.arrive(m, *m_park):
            return False
        if done['t'] and self.dock_at(t, *t_park):
            return True
        return self.arrive(t, *t_park)

    def manipulate(self, robot, task, operation, target=(0.0, 0.0, 0.0), container=None, perception=False, approach=0.0,
                   preference=None):
        """조작 하나를 로봇의 실행기(A)에 맡긴다. 실행기는 두 로봇의 인계 잠금·실제 정지를 확인한 뒤에만 조작 서버(C)에
        넘기고, 실행 중에도 그 조건을 감시한다. 결과: dict(ok, answered, error, phase, holding, message).
        answered가 False면 조작 결과를 믿을 수 없는 것이다(응답 없음, 시작 거절, 실행 중 조건이 깨져 중단)."""
        goal = ExecuteLocalTask.Goal(task_id=task['id'], object_id=task['object'], kind=ExecuteLocalTask.Goal.KIND_MANIPULATE,
                                     assignment_generation=int(task['generation']),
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
        unknown = dict(ok=False, answered=False, error=0, phase='', holding=ManipulateObject.Result.HOLDING_UNKNOWN)
        # 보류는 다음 조작의 시작을 막는다(진행 중인 조작은 끊지 않는다: 보류는 끝나기를 기다렸다가 HELD가 된다)
        if not self.wait_clear(robot):
            return dict(unknown, message=f'격리됐다: {self.halted.get(robot, "")}')
        with self.lock:
            if robot in self.halted:                  # 기다림이 끝난 사이에 다시 막혔다
                return self.manipulate(robot, task, operation, target, container, perception, approach, preference)
            self.arm_busy[robot] = True
        try:
            op = OPERATION_NAMES.get(operation, str(operation))
            response = self.call(self.local[robot], goal, 260.0,
                                 execution=self.exec_of(robot, task, f'{task["step"] or "OPS"}/{op}', op),
                                 query=self.executor_query(robot))
        finally:
            self.arm_busy[robot] = False
        if response is None or response == 'stopped':
            return dict(unknown, message='로봇의 실행기가 응답하지 않았다')
        r = response.result
        if r.error_code == ExecuteLocalTask.Result.ERROR_TIME_INVALID:
            # 실행기가 시간 무효로 시작하지 않았다(물리 동작 없음): 시간이 돌아오고 보류가 풀리면 같은 조작을 다시 보낸다
            self.record('time_rejected', robot=robot, task_id=task['id'], kind_name='MANIPULATE', message=r.message)
            return self.manipulate(robot, task, operation, target, container, perception, approach, preference)
        if r.manipulation_status == 0 or r.error_code in (ExecuteLocalTask.Result.ERROR_INTERLOCK_TRIPPED,
                                                          ExecuteLocalTask.Result.ERROR_ASSIGNMENT_INVALID,
                                                          ExecuteLocalTask.Result.ERROR_UNCERTAIN):
            # 실행기가 조작을 시작하지 않았거나(잠금·정지·상대 상태 조건), 실행 중 조건이 깨져 중단시켰다
            self.record('interlock', robot=robot, task_id=task['id'], error=r.error_code, message=r.message)
            return dict(unknown, message=f'실행기: {r.message}')
        ok = response.status == GoalStatus.STATUS_SUCCEEDED and r.status == ExecuteLocalTask.Result.STATUS_SUCCEEDED
        return dict(ok=ok, answered=True, error=r.manipulation_error_code, phase=r.failed_phase, holding=r.tool_holding, message=r.message,
                    candidate=r.grasp_candidate, grasp_yaw=r.grasp_yaw_rad,
                    object=(r.object_pose.pose.position.x, r.object_pose.pose.position.y) if r.object_pose.header.frame_id else None)

    def local_task(self, robot, kind, task_id='ops', **fields):
        """조작이 아닌 로컬 작업(잠금·해제·적재 확인)을 로봇의 실행기에 맡긴다. 결과: (성공, 설명)."""
        name = LOCAL_KIND_NAMES.get(kind, str(kind))
        task = self.tasks.get(task_id)
        fields.setdefault('assignment_generation', int((task or {}).get('generation', 0)))
        response = self.call(self.local[robot], ExecuteLocalTask.Goal(task_id=task_id, kind=kind, **fields), 30.0,
                             query=self.executor_query(robot),
                             execution=self.exec_of(robot, task, f'{(task or {}).get("step") or "TRIP"}/{name}/'
                                                    f'{fields.get("transfer_id", "")}{fields.get("slot_index", "")}', name))
        if response is None or response == 'stopped':
            return False, '로봇의 실행기가 응답하지 않았다'
        r = response.result
        if r.error_code == ExecuteLocalTask.Result.ERROR_TIME_INVALID:
            # 시간 무효로 시작하지 않았다(잠금 해제는 물리 동작을 여는 것이라 실행기가 막는다): 시간이 돌아오면 다시 보낸다
            self.record('time_rejected', robot=robot, task_id=task_id, kind_name=name, message=r.message)
            while rclpy.ok() and self.time_invalid():
                time.sleep(0.5)
            return self.local_task(robot, kind, task_id, **fields)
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
            self.handover_end[team_id] = boottime()
            self.in_handover[team_id] = False
            self.persist()
        return True

    def confirm_load(self, robot, task, slot, state):
        """운송 로봇의 적재함 slot번 자리가 state(실림/비었음)인지 그 로봇의 실행기에 확인시킨다. 결과: (성공, 설명)."""
        ok, message = self.local_task(robot, ExecuteLocalTask.Goal.KIND_CONFIRM_LOAD, task_id=task['id'], object_id=task['object'],
                                      slot_index=slot, expected_load_state=state)
        self.record('load_confirm', robot=robot, task_id=task['id'], slot=slot,
                    expected='STOWED' if state == LoadState.SLOT_STOWED else 'EMPTY', ok=ok, message=message)
        if ok:                                        # 실행기도 같은 때 등록·해제한다: 인계 밖의 적재 대조에 쓴다
            with self.lock:
                carrying = self.carrying.setdefault(task['team'], {})
                if state == LoadState.SLOT_STOWED:
                    carrying[slot] = task['object']
                else:
                    carrying.pop(slot, None)
            self.persist()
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
        started = boottime()
        r = self.manipulate(robot, task, ManipulateObject.Goal.OPERATION_OBSERVE, target, perception=True)
        if not r['ok']:
            self.record('candidate_preference', task_id=task['id'], robot=robot, applied=False, why='OBSERVE_FAILED',
                        message=r['message'])
            return None
        preference, why = self.agent.preference_for(robot, task['id'], started)
        deadline = boottime() + self.preference_wait
        while why == 'NO_OPINION' and boottime() < deadline and rclpy.ok():
            time.sleep(0.1)                       # 의견이 아직 없을 때만 기다린다(Agent가 없거나 낡은 경우는 바로 끝)
            preference, why = self.agent.preference_for(robot, task['id'], started)
        if preference is not None and self.sim_observe_only:
            why = 'OBSERVE_ONLY'                  # 대조군: 실을 수 있었지만 싣지 않는다
        self.record('candidate_preference', task_id=task['id'], robot=robot,
                    applied=preference is not None and not self.sim_observe_only, why=why,
                    proposal_id=(preference or {}).get('proposal_id', ''), candidate_id=(preference or {}).get('candidate_id', ''),
                    candidate_set_id=(preference or {}).get('candidate_set_id', ''),
                    waited_s=round(boottime() - started, 2))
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
            # 관측 단계에서 멈췄다(집으러 들어가지 않았다): 기동 직후라 보유 상태가 '알 수 없음'이어도 집게는 이 물체에 닿지 않았다
            if (r['error'] == R.ERROR_NEED_REOBSERVATION_MOVE and r['object'] and r['phase'] == 'DETECT'
                    and r['holding'] in (R.HOLDING_NO, R.HOLDING_UNKNOWN)):
                # 인식한 물체가 예상 지점에서 벗어났다(차체 정차가 어긋남). 집으러 들어가지 않았다: 팔을 접고 돌려보내면
                # 팀 루프가 인계를 멈추고 차체를 옮긴 뒤 다시 본다(재관측 이동, 설계 9.7절)
                self.move_hint[robot] = (r['object'], target)
                return False, NEED_MOVE, self.stow(robot, task)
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
    def reobserve_move(self, team_id, task, m, source):
        """재관측 이동(설계 9.7절 "재관측에 차체 이동이 필요하면 … D가 종료·물체 지지·팔 안전 상태를 확인한 뒤 주행하며,
        정차·정지 확인 후 새 재관측·조작 Action을 시작한다. 인계 잠금 중에는 인계 중단·잠금 해제 절차를 먼저 적용한다").
        조작은 끝났고(pick이 결과를 받았다) 집게는 비었으며(HOLDING_NO) 팔은 접혔다(pick이 접었다). 순서:
          1. 예산(재관측 이동 2회, 재관측·정차와 따로 센다)과 옮길 거리(REOBSERVE_MOVE_MAX)를 본다
          2. 두 로봇의 인계 잠금을 명시적으로 푼다(실행기가 팔이 접힌 것을 확인해야 풀린다)
          3. 실제 위치(위치 추정)와 인식 위치로 새 정차 자리를 정해 조작 로봇만 다시 정차한다(운송 로봇은 그대로)
          4. 다시 인계 잠금(두 로봇의 실제 정지 확인)
        결과: (새 정차 자리와 기준선, 새 예상 지점) / False(옮기지 않았다: 잠금은 그대로) / None(절차 중 실패)."""
        detected, expected = self.move_hint.pop(m, (None, None))
        park, edge = source[m]
        pose = self.docked_at.get(m)                  # 정밀 정차가 끝난 자리(없으면 위치 추정)
        if pose is None and m not in self.pose_bad:
            pose = self.poses.get(m)
        if detected is None or pose is None:
            task['move_why'] = '재관측 이동: 인식 위치나 조작 로봇의 위치를 몰라 옮기지 않았다'
            return False
        dx, dy = detected[0] - expected[0], detected[1] - expected[1]       # 조작 로봇 차체 기준
        new_park, target, shift = reobserve_park(pose, park[2], detected, expected)
        if shift > REOBSERVE_MOVE_MAX:
            task['move_why'] = f'재관측 이동: 상자가 {shift:.2f} m 벗어나 옮길 수 있는 거리({REOBSERVE_MOVE_MAX} m)를 넘는다'
            return False
        if not self.spend(task, 'reobserve_move'):
            task['move_why'] = f'재관측 이동 예산 {LIMITS["reobserve_move"]}회를 다 썼다'
            return False
        used = task['budget']['reobserve_move']
        self.set_task(task, state=GroupTask.STATE_RETRY_PENDING,
                      message=f'{KIND_NAMES["reobserve_move"]} {used}/{LIMITS["reobserve_move"]}: 상자가 예상 지점에서 '
                              f'({dx:+.2f}, {dy:+.2f}) m — 인계를 멈추고 {m}를 옮긴다')
        self.record('reobserve_move', team=team_id, task_id=task['id'], robot=m, offset=[round(dx, 3), round(dy, 3)],
                    from_pose=[round(pose[0], 3), round(pose[1], 3)], park=[round(v, 3) for v in new_park], phase='start')
        self.get_logger().warn(f'[{team_id}] 재관측 이동: 상자가 ({dx:+.2f}, {dy:+.2f}) m 벗어났다 — 인계 잠금을 풀고 {m}를 '
                               f'({new_park[0]:.2f}, {new_park[1]:.2f})로 옮긴다')
        if not self.handover(team_id, False):
            self.record('reobserve_move', team=team_id, task_id=task['id'], robot=m, phase='unlock_failed')
            return None
        if not self.arrive(m, new_park, edge):
            self.record('reobserve_move', team=team_id, task_id=task['id'], robot=m, phase='dock_failed')
            return None
        if not self.handover(team_id, True):
            self.record('reobserve_move', team=team_id, task_id=task['id'], robot=m, phase='relock_failed')
            return None
        self.set_task(task, state=GroupTask.STATE_RUNNING, message='')
        after = self.docked_at.get(m) or self.poses.get(m)
        self.record('reobserve_move', team=team_id, task_id=task['id'], robot=m, phase='done',
                    pose=[round(v, 3) for v in after] if after else None, target=[round(v, 3) for v in target])
        return (new_park, edge), target

    def team_loop(self, team_id):
        docked, resume, docked_rev = False, False, 0
        while rclpy.ok():
            # 자리의 로봇은 예비 재배정(fleet.py)으로 바뀔 수 있다: 회차마다 다시 읽는다
            team = self.site.team(team_id)
            m, t = team['manipulator'], team['transport']
            source = {r: self.site.source_dock(team_id, r) for r in (m, t)}
            tray_at_source = self.site.tray(source[m][0], source[t][0])
            PICK_FROM_TABLE = self.site.table_pick(team_id)
            seat_gen = self.fleet.generation[team_id]
            first = self.next_queued(team_id, None)
            if first is None:
                return
            # 입고 지점이 비활성이면(E-32) 다시 유효해질 때까지 팀을 보류한다. 그사이 좌표가 바뀌었을 수 있어 처음부터 다시 읽는다
            station, station_rev = team['dock'], self.locations.revision(team['dock'])
            if not self.locations.active(station):
                if not self.wait_station(team_id, station):
                    return self.stop_team(team_id, [], f'입고 지점 {station}이 비활성인 채 보류가 끝났다')
                continue
            if docked and docked_rev != station_rev:
                docked = False                        # 입고 지점의 정차 자세가 바뀌었다: 새 자세로 다시 선다
            if resume:
                # 예비로 바꾼 뒤 같은 회차를 이어 간다: 최상위 실행 ID를 그대로 써서 앞 로봇의 실행 기록에 잇는다
                self.record('trip_resume', team=team_id, root=self.trip_root[team_id], robots=[m, t], generation=seat_gen)
                resume = False
            else:
                with self.lock:                       # 회차의 최상위 실행 ID: 작업에 딸리지 않은 주행·정차·잠금이 쓴다
                    self.trip_count += 1
                    self.trip_root[team_id] = f'trip-{team_id}-{self.trip_count:04d}'
                self.record('trip_start', team=team_id, root=self.trip_root[team_id])
            # 보류가 막고 있으면 풀리기를 기다린다. 실패 사건으로 격리됐으면 새 회차를 시작하지 않는다
            if not (self.wait_clear(m) and self.wait_clear(t)):
                if self.fleet.generation[team_id] != seat_gen:
                    # 출발 전(보류를 기다리는 중) 한 로봇을 예비로 바꿨다: 새 로봇으로 입고 도크부터 같은 회차를 한다.
                    # 가는 도중의 재배정(아래)만 이어 가고 이 경우는 팀을 멈췄었다(부하가 높아 고장이 출발 전에 잡힌 실행)
                    self.get_logger().warn(f'[{team_id}] 출발 전에 예비로 바꿨다: 새 로봇으로 입고 도크부터 간다')
                    docked, resume = False, True
                    continue
                return self.stop_team(team_id, [], self.halted.get(t) or self.halted.get(m))
            if self.locations.revision(station) != station_rev:
                continue                              # 보류를 기다리는 사이 입고 지점이 바뀌었다(E-32): 새 값으로 다시 시작한다
            # 대기 위치(충전 자리)에 있을 때만 전원을 본다. 저전력이면 충전부터 한다
            if not docked and not self.ensure_charged(team_id, first):
                return self.stop_team(team_id, [], '충전하지 못했다')
            rack, slots = self.free_slots(team_id)
            if rack is None:
                self.set_task(first, state=GroupTask.STATE_FAILED, message='목적지에 빈 자리가 없다')
                continue
            if not docked:
                self.get_logger().info(f'[{team_id}] 입고 도크로 간다')
                m_park = source[m]
                if self.inject_dock_short and team_id not in self.dock_short_used:
                    self.dock_short_used.add(team_id)
                    (px, py, pyaw), edge = source[m]
                    d = self.inject_dock_short
                    m_park = ((px - d * math.cos(pyaw), py - d * math.sin(pyaw), pyaw), edge)
                    self.record('inject_dock_short', team=team_id, robot=m, short_m=d)
                    self.get_logger().warn(f'[시험용] {m}가 입고 도크에서 {d:.2f} m 덜 들어가 선다(계획은 원래 자리)')
                if not self.arrive_pair(m, m_park, t, source[t]):
                    if self.fleet.generation[team_id] != seat_gen:
                        # 가는 도중 한 로봇을 예비로 바꿨다(실은 것 없음, 작업은 아직 배정 전): 새 로봇으로 같은 회차를 다시 한다
                        self.get_logger().warn(f'[{team_id}] 예비로 바꿨다: 새 로봇으로 입고 도크부터 다시 간다')
                        resume = True
                        continue
                    self.set_task(first, state=GroupTask.STATE_FAILED, message='입고 도크에 정차하지 못했다')
                    return self.stop_team(team_id)
                docked, docked_rev = True, station_rev

            # 인계 잠금: 두 로봇의 구동을 잠그고 실제 정지를 확인한 뒤에만 팔을 움직인다
            if not self.handover(team_id, True):
                self.set_task(first, state=GroupTask.STATE_FAILED, message='인계 잠금(실제 정지 확인)에 실패했다')
                return self.stop_team(team_id)

            # 싣기: 적재함이 차거나, 선반의 빈 자리만큼 실었거나, 기다려도 다음 상자가 없을 때까지
            loaded, hold = [], ''
            while len(loaded) < min(self.tray_capacity, len(slots)):
                if self.locations.revision(station) != station_rev:
                    break                             # 입고 지점이 바뀌었다(E-32): 더 싣지 않고 실은 것만 가져간다
                task = self.next_queued(team_id, None if not loaded else self.load_wait)
                if task is None:
                    break
                with self.lock:
                    if not self.locations.active(slots[len(loaded)]):
                        break                         # 기다리는 사이 예약할 자리가 비활성이 됐다: 실은 것만 가져간다
                    task.update(team=team_id, generation=task['generation'] + 1, destination=slots[len(loaded)])
                    task['root'] = f'root-{task["id"]}-g{task["generation"]}'   # 최상위 실행 ID(배정마다 새로)
                    task.update(source_revision=station_rev, destination_revision=self.locations.revision(task['destination']),
                                map_revision=int(self.map['map_revision']))
                    self.reserved[task['destination']] = task['id']
                self.set_task(task, state=GroupTask.STATE_ASSIGNED)
                self.set_task(task, state=GroupTask.STATE_RUNNING, step='LOAD')
                with self.lock:
                    self.picking[m] = (task['object'], boottime())
                try:
                    target = PICK_FROM_TABLE
                    while True:
                        # 후보 선호 반영: ASSISTED(발신자 인증 VERIFIED) 또는 시뮬레이션 시험용 모드(인증 없음, ADVISORY에서만)
                        before = ((lambda: self.observe_for_preference(m, task, target)) if self.sim_apply or self.assisted
                                  else None)
                        ok, why, safe = self.pick(m, task, target, perception=True, before=before)
                        if why != NEED_MOVE:
                            break
                        if not safe:                 # 팔을 접지 못했다: 옮기지 않는다
                            why = '재관측 이동 앞에서 팔을 접지 못했다'
                            break
                        moved = self.reobserve_move(team_id, task, m, source)
                        if moved is None:
                            ok, why, safe = False, '재관측 이동을 하지 못했다(인계 해제·정차·다시 잠금 중 실패)', False
                            break
                        if moved is False:
                            ok, why, safe = False, task.get('move_why', '재관측 이동 예산을 다 썼다'), True
                            break
                        source[m], target = moved
                        tray_at_source = self.site.tray(source[m][0], source[t][0])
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
                # 떠나기 전에 목적지가 아직 유효한지 본다(E-32). 비활성이면 예약을 옮기고, 자리가 없으면 보류해 기다린다
                rack = self.ensure_destinations(team_id, [x for x, _ in loaded])
                if rack is None:
                    return self.stop_team(team_id, [x for x, _ in loaded], '실은 물품을 내릴 자리를 정하지 못했다(지점 비활성)')
                rack_rev = self.locations.revision(rack)
                dest = {r: self.site.dest_dock(team_id, r, rack) for r in (m, t)}
                ok = self.handover(team_id, False) and self.leave_pair(m, source[m], t, source[t])
                docked = False
                ok = ok and self.cross(team_id, True, lambda: self.arrive(m, *dest[m]), lambda: self.arrive(t, *dest[t]))
                if not ok:
                    return self.stop_team(team_id, [x for x, _ in loaded], '목적지까지 가지 못했다')
                at_dest = True
                # 건너오는 사이 목적지나 선반 정차 자세가 바뀌었으면 새 값으로 다시 선다(낡은 목표에서 내려놓지 않는다)
                while True:
                    new_rack = self.ensure_destinations(team_id, [x for x, _ in loaded])
                    if new_rack is None:
                        return self.stop_team(team_id, [x for x, _ in loaded], '실은 물품을 내릴 자리를 정하지 못했다(지점 비활성)')
                    if new_rack == rack and self.locations.revision(rack) == rack_rev:
                        break
                    old = dest
                    rack, rack_rev = new_rack, self.locations.revision(new_rack)
                    dest = {r: self.site.dest_dock(team_id, r, rack) for r in (m, t)}
                    self.record('redock', team=team_id, rack=rack, revision=rack_rev, cause='layout_change')
                    if not (self.leave_pair(m, old[m], t, old[t]) and self.arrive_pair(m, dest[m], t, dest[t])):
                        return self.stop_team(team_id, [x for x, _ in loaded], '바뀐 목적지에 다시 서지 못했다')
                if not self.handover(team_id, True):
                    return self.stop_team(team_id, [x for x, _ in loaded], '목적지에서 인계 잠금(실제 정지 확인)에 실패했다')

                # 내려놓기: 적재함의 자리에서 집어 예약한 선반 자리에 놓는다. 놓였다는 결과가 온 뒤에만 재고를 고친다
                tray_at_dest = self.site.tray(dest[m][0], dest[t][0])
                for position, (task, index) in enumerate(loaded):
                    # 집기 전에(팔 동작을 끊지 않는다) 남은 물품의 자리와 선반 정차 자세를 다시 본다(E-32)
                    remaining = [x for x, _ in loaded[position:] if x['state'] == GroupTask.STATE_RUNNING]
                    if self.ensure_destinations(team_id, remaining, fixed_rack=rack) is None:
                        return self.stop_team(team_id, remaining, '선반 앞에서 내릴 자리를 정하지 못했다(지점 비활성)')
                    if self.locations.revision(rack) != rack_rev:
                        old, rack_rev = dest, self.locations.revision(rack)
                        dest = {r: self.site.dest_dock(team_id, r, rack) for r in (m, t)}
                        self.record('redock', team=team_id, rack=rack, revision=rack_rev, cause='layout_change')
                        if not (self.handover(team_id, False) and self.leave_pair(m, old[m], t, old[t])
                                and self.arrive_pair(m, dest[m], t, dest[t]) and self.handover(team_id, True)):
                            return self.stop_team(team_id, remaining, '바뀐 선반 정차 자세에 다시 서지 못했다')
                        tray_at_dest = self.site.tray(dest[m][0], dest[t][0])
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
                ok = self.handover(team_id, False) and self.leave_pair(m, dest[m], t, dest[t])
            else:
                ok = True

            # 복귀: 기다리는 작업이 있으면 입고 도크로, 없거나 입고 지점이 보류됐으면 대기 위치로
            # 저전력이면 입고 도크로 바로 가지 않고 대기 위치로 돌아가 충전한 뒤 다음 회차를 시작한다
            # 입고 지점이 비활성이면(E-32) 대기 위치로 돌아간다. 돌아가는 입고 도크 자세는 지금 배치에서 새로 읽는다
            more = (not hold and self.next_queued(team_id, 0.0) is not None and not self.team_low(team_id)
                    and self.locations.active(station))
            go_home = (lambda: self.navigate(m, self.site.home(team_id, m)), lambda: self.navigate(t, self.site.home(team_id, t)))
            if at_dest and more:
                source = {r: self.site.source_dock(team_id, r) for r in (m, t)}
                back_rev = self.locations.revision(station)
                ok = ok and self.cross(team_id, False, lambda: self.arrive(m, *source[m]), lambda: self.arrive(t, *source[t]))
                docked, docked_rev = ok, back_rev
            elif at_dest:
                ok = ok and self.cross(team_id, False, *go_home)
            elif hold:                               # 아무것도 싣지 못하고 입고 도크에 서 있다
                ok = self.handover(team_id, False) and self.leave_pair(m, source[m], t, source[t]) and go_home[0]() and go_home[1]()
                docked = False
            if not ok and self.fleet.generation[team_id] != seat_gen and not self.carrying.get(team_id):
                # 돌아오는 도중 한 로봇을 예비로 바꿨다(내려놓기는 끝났고 실은 것 없음): 새 로봇으로 다음 회차를 시작한다
                self.get_logger().warn(f'[{team_id}] 복귀 중 예비로 바꿨다: 새 로봇으로 다음 회차를 시작한다')
                docked = False
                continue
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
                # 작업대에 남은 물체를 치우는 검증된 절차가 없다: 입고 지점을 격리하는 실패 사건으로 끝낸다(로봇은 막지 않는다)
                self.hold_team(team_id, 'STATION_BLOCKED', hold, robots=[], station=station,
                               terminal_cause='RECOVERY_UNSUPPORTED')
                self.get_logger().error(f'[{team_id}] {hold}. 로봇은 대기 위치로 돌아왔다. 사람이 확인해야 한다')
                return

    def stop_team(self, team_id, tasks=(), message='앞 단계가 실패해 중단했다'):
        """팀을 멈춘다. 진행 중이던 작업은 FAILED로 두고, 예약은 풀지 않는다(물체가 어디 있는지 확정할 수 없다).
        자동 복구가 끝난 것이므로 보류(복구 없음)를 만들어 두 로봇의 실제 정지를 확인하고 실패 사건으로 격리한다.
        이미 다른 사유(적재 이상, 믿지 않는 입력)로 격리됐으면 그 사건을 따른다."""
        robots = self.team_robots(team_id)
        if not set(robots) & self.book.isolated()[0]:
            hold = self.hold_team(team_id, 'RECOVERY_EXHAUSTED', message, terminal_cause='RECOVERY_UNSUPPORTED')
            end = boottime() + hb.BOUNDARY_TIMEOUT + 3 * hb.RECHECK_INTERVAL + 10.0
            while rclpy.ok() and hold['state'] in hb.ACTIVE and boottime() < end:
                time.sleep(0.5)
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
