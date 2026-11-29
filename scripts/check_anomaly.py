#!/usr/bin/env python3
"""제어 이상 탐지 평가 (설계 4.1절): 정상 주행으로 학습한 뒤 고장을 주입해 탐지율·오탐률·탐지 지연을 잰다.

한 번의 실행으로 끝낸다. 로봇 한 대가 통로 하나를 계속 왕복하는 동안 구간을 나눈다.
  train   정상 주행. 이 구간의 특징으로 Isolation Forest를 학습한다.
  normal  정상 주행(학습에 쓰지 않은 구간). 여기서 울리면 오탐이다.
  delay   응답 지연: 최종 구동 게이트가 주행 명령을 늦게 내보낸다(시험용 주입).
  gain    구동력 저하: 게이트가 주행 명령을 줄여서 내보낸다(시험용 주입).
  slip    바퀴 미끄러짐: 통로 바닥에 마찰이 매우 낮은 판을 깐다(환경을 바꾼다. 로봇 소프트웨어는 그대로다).
  고장 구간 사이에는 settle(정상으로 돌려놓고 가라앉히는 구간)을 둔다.

판정은 로봇에서 돌고 있는 탐지 노드(ts_control_ml/control_monitor)가 실시간으로 낸 값을 그대로 쓴다.
학습 구간의 자료는 정상 주행 모음(models/control_normal_a200.csv)에 쌓이고, 모델은 모음 전체로 학습한다
(이유는 ts_control_ml/train.py). --fresh 를 주면 모음을 비우고 이번 실행의 학습 구간만으로 학습한다.
사용: python3 scripts/check_anomaly.py [--robot robot_2] [--train 240] [--normal 100] [--fault 75] [--fresh]   (초, 벽시계)
"""
import argparse
import csv
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GzNode
from ts_interfaces.msg import ControlAnomaly

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
parser = argparse.ArgumentParser()
parser.add_argument('--robot', default='robot_2')
parser.add_argument('--corridor', default='C-03')
parser.add_argument('--train', type=float, default=240.0)
parser.add_argument('--normal', type=float, default=100.0)
parser.add_argument('--fault', type=float, default=75.0)
parser.add_argument('--settle', type=float, default=25.0)
parser.add_argument('--delay', type=float, default=0.4, help='주입할 응답 지연(초)')
parser.add_argument('--gain', type=float, default=0.5, help='주입할 구동력 배율')
parser.add_argument('--fresh', action='store_true', help='정상 주행 모음을 비우고 이번 실행의 학습 구간만으로 학습한다')
args = parser.parse_args()

layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
corridor = layout['corridors'][args.corridor]
CSV = os.path.join(WS, 'log', f'control_features_{args.robot}.csv')
MODEL = os.path.join(WS, 'models', 'control_iforest_a200.pkl')
POOL = os.path.join(WS, 'models', 'control_normal_a200.csv')
if args.fresh and os.path.exists(POOL):
    os.remove(POOL)
GATE = f'/{args.robot}/drive_gate'

rclpy.init()
node = Node('check_anomaly')
nav = ActionClient(node, NavigateToPose, f'/{args.robot}/navigate_to_pose')
live = {'msg': None, 'alarms': 0}


def on_anomaly(msg):
    if msg.anomalous and not (live['msg'] and live['msg'].anomalous):
        live['alarms'] += 1
    live['msg'] = msg


node.create_subscription(ControlAnomaly, f'/{args.robot}/control_anomaly', on_anomaly, 10)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
running, trips = [True], [0, 0]


def drive():
    """통로 양쪽 끝을 번갈아 오간다(끝에서 돌아서므로 직진과 제자리 회전이 모두 들어간다)."""
    ends = [(corridor['x_max'] + 1.3, 0.0), (corridor['x_min'] - 1.3, math.pi)]
    nav.wait_for_server()
    i = 0
    while running[0]:
        x, yaw = ends[i % 2]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, float(corridor['y'])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        done = threading.Event()
        box = {}
        future = nav.send_goal_async(goal)
        future.add_done_callback(lambda f: (box.__setitem__('h', f.result()), done.set()))
        if not done.wait(20.0) or box['h'] is None or not box['h'].accepted:
            time.sleep(2.0)
            continue
        done.clear()
        result = box['h'].get_result_async()
        result.add_done_callback(lambda f: (box.__setitem__('r', f.result()), done.set()))
        end = time.time() + 240.0
        while running[0] and not done.wait(0.5) and time.time() < end:
            pass
        if not done.is_set():
            box['h'].cancel_goal_async()
            done.wait(10.0)
        ok = done.is_set() and box.get('r') is not None and box['r'].status == GoalStatus.STATUS_SUCCEEDED
        trips[0 if ok else 1] += 1
        i += 1 if ok else 0                    # 못 갔으면 같은 곳으로 다시 간다


def set_gate(name, value):
    said = ''
    for _ in range(4):
        try:
            out = subprocess.run(['ros2', 'param', 'set', GATE, name, str(value)], capture_output=True, text=True, timeout=40)
        except subprocess.TimeoutExpired:      # 응답이 유실되면 끝없이 기다린다. 한 번 그래서 평가 전체가 중단된 적이 있다
            said = '응답 없음(40초)'
            continue
        if 'successful' in out.stdout:
            return True
        said = f'{out.stdout.strip()} {out.stderr.strip()[:120]}'
        time.sleep(1.0)
    print(f'[평가] 게이트 설정 실패: {name}={value} — {said}', flush=True)
    return False


gz = GzNode()


def slip_patch(on):
    world = layout['world']
    if on:
        length, width = corridor['x_max'] - corridor['x_min'] + 1.0, 2 * corridor['half_width'] - 0.3
        req = EntityFactory()
        req.sdf = ('<sdf version="1.9"><model name="slip_patch"><static>true</static><link name="link">'
                   f'<collision name="c"><geometry><box><size>{length:.2f} {width:.2f} 0.004</size></box></geometry>'
                   '<surface><friction><ode><mu>0.03</mu><mu2>0.03</mu2></ode></friction></surface></collision>'
                   f'<visual name="v"><geometry><box><size>{length:.2f} {width:.2f} 0.004</size></box></geometry>'
                   '<material><ambient>0.55 0.8 0.95 1</ambient><diffuse>0.55 0.8 0.95 1</diffuse></material></visual>'
                   '</link></model></sdf>')
        req.pose.position.x, req.pose.position.y, req.pose.position.z = (corridor['x_min'] + corridor['x_max']) / 2, corridor['y'], 0.002
        gz.request(f'/world/{world}/create', req, EntityFactory, Boolean, 5000)
    else:
        req = Entity()
        req.name, req.type = 'slip_patch', Entity.MODEL
        gz.request(f'/world/{world}/remove', req, Entity, Boolean, 5000)


phases = []


def phase(name, seconds):
    start = time.time()
    print(f'[평가] 구간 {name} 시작 ({seconds:.0f}초)', flush=True)
    end = start + seconds
    while time.time() < end:
        time.sleep(5.0)
        m = live['msg']
        if m is not None and int(time.time() - start) % 30 < 5:
            print(f'       {name} {time.time() - start:4.0f}s: 모델 {"있음" if m.model_available else "없음"}, 점수 {m.anomaly_score:.3f}'
                  f' / 기준 {m.threshold:.3f}, 경보 {"울림" if m.anomalous else "없음"}, 왕복 구간 성공 {trips[0]} 실패 {trips[1]}', flush=True)
    phases.append(dict(name=name, start=start, end=time.time()))


threading.Thread(target=drive, daemon=True).start()
phase('warmup', 20.0)
phase('train', args.train)
t = phases[-1]
out = subprocess.run([sys.executable, '-m', 'ts_control_ml.train', '--csv', CSV, '--out', MODEL,
                      '--from', str(t['start']), '--until', str(t['end']), '--keep', POOL], capture_output=True, text=True)
print('[평가] ' + (out.stdout.strip().replace('\n', '\n[평가] ') or out.stderr.strip()[-300:]), flush=True)
if out.returncode != 0:
    running[0] = False
    sys.exit(1)
phase('load', 25.0)                            # 탐지 노드가 새 모델을 읽을 때까지
phase('normal', args.normal)
for name, begin, finish in (('delay', lambda: set_gate('inject_delay_s', args.delay), lambda: set_gate('inject_delay_s', 0.0)),
                            ('gain', lambda: set_gate('inject_gain', args.gain), lambda: set_gate('inject_gain', 1.0)),
                            ('slip', lambda: slip_patch(True), lambda: slip_patch(False))):
    begin()
    phase(name, args.fault)
    finish()
    phase('settle', args.settle)
running[0] = False
json.dump(phases, open(os.path.join(WS, 'log', 'anomaly_phases.json'), 'w'), indent=1)

# ── 판정: 탐지 노드가 남긴 기록에서 구간별로 센다
rows = [r for r in csv.DictReader(open(CSV, newline=''))]
print('--- 판정')
print(f'주행: 통로 {args.corridor} 왕복 구간 성공 {trips[0]}회, 실패 {trips[1]}회')
summary, ok = {}, True
for p in phases:
    if p['name'] in ('warmup', 'load', 'settle', 'train'):
        continue
    inside = [r for r in rows if p['start'] <= float(r['wall_time']) <= p['end']]
    judged = [r for r in inside if r['evaluated'] == '1']
    flagged = [r for r in judged if r['window_anomalous'] == '1']
    alarms = [r for r in inside if r['alarm'] == '1']
    carried = bool(inside) and inside[0]['alarm'] == '1'
    latency = float(alarms[0]['wall_time']) - p['start'] if alarms else None
    sim_span = float(inside[-1]['sim_time']) - float(inside[0]['sim_time']) if len(inside) > 1 else 0.0
    rate = len(flagged) / len(judged) if judged else 0.0
    furthest = {}
    for r in flagged:
        furthest[r['furthest']] = furthest.get(r['furthest'], 0) + 1
    top = ', '.join(f'{k} {v}' for k, v in sorted(furthest.items(), key=lambda kv: -kv[1])[:3])
    summary[p['name']] = dict(judged=len(judged), flagged=len(flagged), rate=rate, alarm=bool(alarms), latency=latency)
    label = {'normal': '정상(오탐 확인)', 'delay': f'응답 지연 {args.delay:.1f}초', 'gain': f'구동력 {args.gain:.0%}', 'slip': '바퀴 미끄러짐'}[p['name']]
    if len(judged) < 20:
        # 로봇이 거의 움직이지 않았다(주행이 무너졌다): 탐지했다/못 했다를 말할 수 없다
        summary[p['name']]['measured'] = False
        print(f'[{label}] 측정하지 못했다: 판정 구간이 {len(judged)}개뿐이다(로봇이 거의 움직이지 않았다)')
        continue
    print(f'[{label}] 판정 구간 {len(judged)}개(시뮬레이션 {sim_span:.0f}초) 중 이상 {len(flagged)}개 = {rate:.1%}; '
          + (f'경보 울림, 주입 뒤 {latency:.1f}초(벽시계)' + (' — 앞 구간의 경보가 이어진 것' if carried else '') if alarms else '경보 없음')
          + (f'; 가장 벗어난 특징: {top}' if top else ''))
n = summary.get('normal', {})
if not n or n['judged'] < 30:
    print('[결과] 정상 구간의 판정 구간이 너무 적다'); ok = False
elif n['alarm'] or n['rate'] > 0.05:
    print(f'[결과] 오탐: 정상 구간에서 경보 {"울림" if n["alarm"] else "없음"}, 구간 오탐률 {n["rate"]:.1%} (기준: 경보 없음, 5% 이하)'); ok = False
else:
    print(f'[결과] 오탐률 {n["rate"]:.1%} (구간 기준), 정상 구간 경보 없음')
# 통과 기준: 정상 구간에서 경보가 없고 구간 오탐률 5% 이하, 구동력 저하는 구간의 절반 이상을 이상으로 보고 경보,
# 응답 지연은 경보(지연은 명령이 변하는 순간에만 드러나므로 구간 비율은 기준에 넣지 않는다).
# 미끄러짐은 지금 특징으로 잡히는지 알아보는 항목이라 결과만 적는다.
for name, need in (('gain', 0.5), ('delay', 0.0)):
    s = summary.get(name, {})
    if s.get('measured') is False:
        print(f'[결과] {name} 구간을 측정하지 못했다'); ok = False
    elif not s.get('alarm') or s['rate'] < need:
        print(f'[결과] {name} 고장 탐지가 기준에 못 미친다(경보 {"울림" if s.get("alarm") else "없음"}, 구간 {s.get("rate", 0):.1%})'); ok = False
detected = [k for k in ('delay', 'gain', 'slip') if summary.get(k, {}).get('alarm') and summary[k].get('measured') is not False]
unmeasured = [k for k in ('delay', 'gain', 'slip') if summary.get(k, {}).get('measured') is False]
print(f'[결과] 경보가 울린 고장: {", ".join(detected) or "없음"} / 주입 3종' + (f' (측정 못 함: {", ".join(unmeasured)})' if unmeasured else ''))
print('종합:', '통과' if ok else '실패', flush=True)
# 다른 스레드가 rclpy.spin(C++ 대기) 중일 때 인터프리터가 끝나면 프로세스가 중단돼(terminate called without an active
# exception) 판정과 다른 종료 코드가 나갔다(통신 계층을 Cyclone DDS로 바꾼 뒤 처음 돌렸을 때). 판정은 이미 출력했으므로
# 정리를 시도한 뒤 종료 코드를 확실히 남기고 끝낸다
try:
    rclpy.shutdown()
except Exception:
    pass
os._exit(0 if ok else 1)
