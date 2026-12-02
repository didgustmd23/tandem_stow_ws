"""공용 프로세스 감독기(설계 9.8절 "허용 목록의 B·C·E 비핵심 노드", 9.7절 "허용 목록의 비핵심 노드 종료").

허용 목록(config/supervision.yaml) 가운데 켠 것만 띄우고 지켜본다. 목록 밖 프로세스에는 손대지 않는다.
  - 작업 관리(D)가 없으면 아무것도 띄우지 않는다(처음 띄울 때도 /fleet/supervisor/restart STARTUP 응답을 받은 뒤).
  - 죽거나(프로세스 종료) 멈추면(정해 둔 토픽이 끊김) 다시 띄우기 전에:
      1. 감독기 예산을 본다(재시작 원장). 소진이면 다시 띄우지 않고 D에 FAILED를 알린다 → D가 그 팀을 격리
      2. D에 REQUEST: D가 영향 팀을 보류(NODE_RESTART)하고 자기 예산을 본다. 거절하면 다시 띄우지 않는다
      3. 원장에 예약을 기록한다(그 뒤에 띄운다)
      4. 죽은 노드가 그래프에서 사라지기를 기다렸다가(최대 15초) 띄우고, 준비(노드·Action·토픽)를 확인한다
      5. D에 READY: D가 정지·적재·진행 중 동작을 확인한 뒤 보류를 푼다(작업 재개는 D가 정한다)
  - 감독기 자신이 다시 뜨면 원장의 앞 주인·자식 신원(PID, 시작 틱, boot_id)·세대와 대조한다. 앞 감독기가 살아 있으면
    시작을 거절하고, 앞 세대의 자식이 살아 있으면 새로 띄우지 않고 이어받는다(중복 실행 없음).
  - 제어기·구동 게이트·실행기·Nav2는 이 목록에 넣지 않는다(설계: 자동 재시작 제외, Nav2는 기동 보정으로 둔다).

사용: ros2 run ts_supervisor supervisor --config config/supervision.yaml --ledger log/supervisor_ledger.json \
        [--only box_detector,tray_detector,...]   (원장은 init_ledger로 미리 만든다)
"""
import argparse
import os
import signal
import sys
import threading
import time

import rclpy
import yaml
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.utilities import get_message
from ts_interfaces.msg import SupervisedProcess, SupervisorStatus
from ts_interfaces.srv import SupervisorRestart

from ts_supervisor import procs
from ts_supervisor.restart_ledger import Ledger, LedgerError, now_clock

GONE_WAIT = 15.0            # 죽은 노드가 그래프에서 사라지기를 기다리는 최대 시간(DDS 참가자 만료)
CALL_TIMEOUT = 5.0
MISSING_LIMIT = 5.0         # 준비됐던 노드가 그래프에서 이만큼 안 보이면 죽은 것으로 본다

WAITING_D, STARTING, READY, DOWN, BLOCKED, STOPPED = (SupervisedProcess.STATE_WAITING_D, SupervisedProcess.STATE_STARTING,
                                                       SupervisedProcess.STATE_READY, SupervisedProcess.STATE_DOWN,
                                                       SupervisedProcess.STATE_BLOCKED, SupervisedProcess.STATE_STOPPED)
NAMES = {WAITING_D: 'D 대기', STARTING: '준비 중', READY: '준비됨', DOWN: '죽음', BLOCKED: '막힘', STOPPED: '내림'}


class Proc:
    def __init__(self, name, cfg, defaults):
        self.name = name
        self.team = cfg.get('team', '') or ''
        self.robot = cfg.get('robot', '') or ''   # 로봇에 딸린 노드: 영향 팀은 작업 관리가 지금 그 로봇의 팀으로 정한다
        self.command = cfg['command']
        self.log_path = cfg.get('log', '')
        self.ready = cfg.get('ready', {}) or {}
        self.alive_topic = cfg.get('alive_topic')
        self.limit = int(cfg.get('restart_limit', defaults.get('restart_limit', 3)))
        self.window = float(cfg.get('window_s', defaults.get('window_s', 600)))
        self.ready_timeout = float(cfg.get('ready_timeout_s', defaults.get('ready_timeout_s', 60)))
        self.popen = None
        self.ident = None
        self.pgid = None
        self.state = WAITING_D
        self.detail = 'D(작업 관리)를 기다린다'
        self.deadline = 0.0
        self.down_at = 0.0
        self.restarting = False         # 지금 준비를 기다리는 것이 재시작인가(READY를 D에 알려야 함)
        self.unreported = None          # D에 아직 전하지 못한 알림(phase)
        self.attempt = 0
        self.last_alive = 0.0
        self.seen_alive = False
        self.approved = False           # D가 이번 재시작을 허가했다(죽은 노드가 사라지기를 기다리는 중)
        self.missing_since = None       # 준비 조건이 그래프에서 처음 안 보인 때

    def alive(self):
        if self.popen is not None:
            return self.popen.poll() is None
        return bool(self.ident) and procs.alive(self.ident['pid'], self.ident['ticks'])

    def exit_text(self):
        if self.popen is not None and self.popen.returncode is not None:
            code = self.popen.returncode
            return f'종료 코드 {code}' + (f'(신호 {-code})' if code < 0 else '')
        return '프로세스가 없어졌다'


class Supervisor(Node):
    def __init__(self, config, only, ledger):
        super().__init__('process_supervisor', namespace='/fleet')
        defaults = config.get('defaults', {}) or {}
        table = config.get('processes', {}) or {}
        unknown = [n for n in only if n not in table]
        if unknown:
            raise ValueError(f'허용 목록에 없는 이름: {unknown}')
        self.procs = [Proc(n, table[n], defaults) for n in (only or list(table))]
        self.ledger = ledger
        self.boot = procs.boot_id()
        self.sup_id = ''
        self.cli = self.create_client(SupervisorRestart, '/fleet/supervisor/restart')
        self.status_pub = self.create_publisher(SupervisorStatus, '/fleet/supervisor/status', 10)
        self.d_ok = False
        for p in self.procs:
            if p.alive_topic:
                self.watch(p)

    def watch(self, p):
        spec = p.alive_topic
        msg_type = get_message(spec['type'])

        def on_msg(_msg, p=p):
            p.last_alive, p.seen_alive = time.monotonic(), True
        self.create_subscription(msg_type, spec['topic'], on_msg, QoSProfile(depth=1))

    # ── D와의 통신 ───────────────────────────────────────────────────────
    def call(self, phase, p, detail=''):
        """D의 재시작 서비스를 부른다. 응답이 없으면 None(D 없음으로 본다)."""
        if not self.cli.service_is_ready():
            return None
        req = SupervisorRestart.Request(phase=phase, process=p.name, team_id=p.team, robot_id=p.robot,
                                        supervisor_id=self.sup_id, attempt=p.attempt, detail=detail[:300])
        future = self.cli.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(CALL_TIMEOUT):
            future.cancel()
            return None
        return future.result()

    # ── 준비·그래프 ──────────────────────────────────────────────────────
    def nodes(self):
        return {(ns.rstrip('/') + '/' + n) for n, ns in self.get_node_names_and_namespaces()}

    def topics(self):
        return {t for t, _ in self.get_topic_names_and_types()}

    def is_ready(self, p):
        r = p.ready
        if r.get('node') and r['node'] not in self.nodes():
            return False
        if r.get('action') and f'{r["action"]}/_action/status' not in self.topics():
            return False
        if r.get('topic') and r['topic'] not in self.topics():
            return False
        return True

    def gone(self, p):
        r = p.ready
        return not (r.get('node') and r['node'] in self.nodes())

    # ── 띄우기·내리기 ────────────────────────────────────────────────────
    def spawn(self, p):
        p.popen = procs.spawn(p.command, p.log_path)
        p.pgid = p.popen.pid
        p.ident = procs.identity(p.popen.pid)
        self.ledger.set_child(p.name, p.ident, p.pgid)
        p.state, p.deadline = STARTING, time.monotonic() + p.ready_timeout
        p.seen_alive, p.approved, p.missing_since = False, False, None
        p.detail = f'띄웠다(PID {p.popen.pid}), 준비를 기다린다'
        self.get_logger().info(f'{p.name}: {p.detail}')

    def kill(self, p, why):
        if p.pgid:
            procs.stop_group(p.pgid)
        self.down(p, why)

    def down(self, p, why):
        p.state, p.down_at, p.detail = DOWN, time.monotonic(), why
        p.approved = False
        self.get_logger().warn(f'{p.name}: {why}')

    def block(self, p, why, tell_d=True):
        self.ledger.block(p.name, why)
        p.state, p.detail = BLOCKED, why
        p.unreported = SupervisorRestart.Request.PHASE_FAILED if tell_d else None
        self.get_logger().error(f'{p.name}: 다시 띄우지 않는다 — {why}')

    # ── 시작 대조 ────────────────────────────────────────────────────────
    def adopt_or_mark(self):
        """원장의 앞 세대 자식과 대조한다: 살아 있으면 이어받고, 죽었으면 재시작 대상으로, 처음이면 D를 기다린다."""
        enabled = {p.name for p in self.procs}
        for name, ident in list(self.ledger.children().items()):
            if name not in enabled and procs.same_boot_alive(ident):
                # 이번 설정에서 뺀 앞 세대 자식: 신원이 맞으면 내린다(목록 밖 프로세스가 아니라 이 감독기가 띄운 것)
                procs.stop_group(ident.get('pgid', ident['pid']))
                self.get_logger().warn(f'{name}: 이번 감독 목록에 없는 앞 세대 자식(PID {ident["pid"]})을 내렸다')
            if name not in enabled:
                self.ledger.drop_child(name)
        for p in self.procs:
            why = self.ledger.blocked(p.name)
            if why:
                p.state, p.detail = BLOCKED, f'원장에 막혀 있다: {why}'
                continue
            old = self.ledger.children().get(p.name)
            if old and procs.same_boot_alive(old):
                p.ident, p.pgid = old, old.get('pgid', old['pid'])
                p.state, p.deadline = STARTING, time.monotonic() + p.ready_timeout
                p.detail = f'앞 세대가 띄운 프로세스(PID {old["pid"]})를 이어받았다'
                self.get_logger().info(f'{p.name}: {p.detail}')
            elif old:
                self.down(p, '감독기가 없는 동안 끝났다')
                p.down_at -= GONE_WAIT          # 이미 오래전에 죽었다
            else:
                p.state = WAITING_D

    # ── 한 회차 ─────────────────────────────────────────────────────────
    def step(self):
        self.d_ok = self.cli.service_is_ready()
        now = time.monotonic()
        for p in self.procs:
            if p.unreported and self.d_ok:
                resp = self.call(p.unreported, p, p.detail)
                if resp is not None:
                    p.unreported = None
            if p.state == WAITING_D:
                if not self.d_ok:
                    p.detail = 'D(작업 관리)가 없어 띄우지 않는다'
                    continue
                resp = self.call(SupervisorRestart.Request.PHASE_STARTUP, p)
                if resp is not None and resp.accepted:
                    self.spawn(p)
            elif p.state == STARTING:
                if not p.alive():
                    self.down(p, f'준비 전에 끝났다({p.exit_text()})')
                elif self.is_ready(p):
                    p.state, p.detail = READY, '준비됨'
                    p.last_alive = now
                    self.get_logger().info(f'{p.name}: 준비됨')
                    if p.restarting:
                        p.restarting = False
                        p.unreported = SupervisorRestart.Request.PHASE_READY
                elif now > p.deadline:
                    self.kill(p, f'{p.ready_timeout:.0f}초 안에 준비되지 않았다')
            elif p.state == READY:
                ready_now = self.is_ready(p)
                p.missing_since = None if ready_now else (p.missing_since or now)
                if not p.alive():
                    self.down(p, f'끝났다({p.exit_text()})')
                elif p.missing_since and now - p.missing_since > MISSING_LIMIT:
                    # ros2 launch는 노드가 죽어도 남아 있다: 준비 조건(노드·Action)이 그래프에서 사라진 것으로 본다
                    self.kill(p, f'준비 조건이 {MISSING_LIMIT:.0f}초 넘게 그래프에 없다(노드가 죽었다)')
                elif p.alive_topic and p.seen_alive and now - p.last_alive > float(p.alive_topic.get('stall_s', 15)):
                    self.kill(p, f'멈췄다({p.alive_topic["topic"]}가 {now - p.last_alive:.0f}초 끊김)')
            elif p.state == DOWN:
                self.restart(p, now)

    def restart(self, p, now):
        if not self.d_ok:
            p.detail = f'{p.detail.split(" — ")[0]} — D가 없어 다시 띄우지 않는다'
            return
        if not p.approved:
            p.detail = p.detail.split(' — ')[0]         # 기다리며 붙인 설명을 떼고 죽은 까닭만 D에 보낸다
            clock = now_clock(self.boot)
            used = self.ledger.used(p.name, clock, p.window)
            if used >= p.limit:
                self.block(p, f'감독기 재시작 예산 소진({used}/{p.limit}회, {p.window:.0f}초): {p.detail}')
                return
            p.attempt = used + 1
            resp = self.call(SupervisorRestart.Request.PHASE_REQUEST, p, p.detail)
            if resp is None:
                p.detail = f'{p.detail.split(" — ")[0]} — D의 응답이 없다'
                return
            if not resp.accepted:
                self.block(p, f'D가 재시작을 거절했다: {resp.message}', tell_d=False)
                return
            ok, used = self.ledger.reserve(p.name, clock, p.limit, p.window, p.detail)
            if not ok:
                self.block(p, f'감독기 재시작 예산 소진({used}/{p.limit}회)')
                return
            p.approved = True
            self.get_logger().warn(f'{p.name}: D가 허가했다({resp.hold_id or "보류 없음"}). 재시작 {used}/{p.limit}회째')
        if p.pgid and procs.group_alive(p.pgid):
            # 맨 위(ros2 run·launch)만 죽고 노드가 남았을 수 있다: 묶음에 남은 것을 모두 내린 뒤에 띄운다(중복 노드 없음)
            procs.stop_group(p.pgid)
            self.get_logger().warn(f'{p.name}: 묶음에 남은 프로세스를 내렸다')
        if not self.gone(p) and now - p.down_at < GONE_WAIT:
            return                                  # 죽은 노드가 그래프에서 사라지기를 기다린다(준비 판정이 헷갈리지 않게)
        p.restarting = True
        self.spawn(p)

    def publish_status(self):
        msg = SupervisorStatus(stamp=self.get_clock().now().to_msg(), supervisor_id=self.sup_id, d_available=self.d_ok)
        clock = now_clock(self.boot)
        for p in self.procs:
            msg.processes.append(SupervisedProcess(
                name=p.name, team_id=p.team, robot_id=p.robot, state=p.state, pid=int(p.ident['pid']) if p.ident and p.alive() else 0,
                restarts=self.ledger.used(p.name, clock, p.window), restart_limit=p.limit, window_s=p.window,
                detail=p.detail))
        self.status_pub.publish(msg)

    def shutdown_children(self):
        for p in self.procs:
            if p.pgid and p.alive():
                procs.stop_group(p.pgid)
            self.ledger.drop_child(p.name)
            p.state, p.detail = STOPPED, '감독기가 끝나며 내렸다'


def main(argv=None):
    ap = argparse.ArgumentParser(description='공용 프로세스 감독기(설계 9.8절)')
    ap.add_argument('--config', required=True)
    ap.add_argument('--ledger', required=True)
    ap.add_argument('--only', default='', help='켤 이름(쉼표로). 비면 목록 전부')
    args, ros_args = ap.parse_known_args(argv if argv is not None else sys.argv[1:])

    def say(text):
        print(f'[{time.strftime("%H:%M:%S")}] [감독기] {text}', flush=True)

    with open(args.config, encoding='utf-8') as f:
        config = yaml.safe_load(f)
    try:
        ledger = Ledger.open(args.ledger)
    except LedgerError as e:
        say(f'시작을 거절한다: {e}')
        return 2
    me = procs.identity(os.getpid())
    prev = ledger.owner()
    if prev and prev.get('pid') != me['pid'] and procs.same_boot_alive(prev):
        say(f'시작을 거절한다: 앞 감독기(PID {prev["pid"]}, 세대 {prev.get("generation")})가 아직 살아 있다')
        return 3

    rclpy.init(args=['ros2-supervisor'] + ros_args, signal_handler_options=SignalHandlerOptions.NO)
    only = [n.strip() for n in args.only.split(',') if n.strip()]
    node = Supervisor(config, only, ledger)
    gen = ledger.take_ownership(me)
    node.sup_id = f'gen-{gen}/pid-{me["pid"]}'
    say(f'세대 {gen} 시작(PID {me["pid"]}). 감독 대상: {", ".join(p.name for p in node.procs)}')
    node.adopt_or_mark()

    stopping = []
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(1))
    signal.signal(signal.SIGINT, lambda *_: stopping.append(1))
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    last_pub = 0.0
    try:
        while not stopping:
            node.step()
            if time.monotonic() - last_pub >= 1.0:
                node.publish_status()
                last_pub = time.monotonic()
            time.sleep(0.5)
    finally:
        say('끝내라는 신호를 받았다: 감독 대상을 내린다')
        node.shutdown_children()
        node.publish_status()
        ledger.release_ownership()
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
