#!/usr/bin/env python3
"""위치 이상 탐지 평가(설계 4.2절): 정상 주행의 오탐과, 위치 추정을 일부러 틀리게 했을 때의 탐지 여부·지연을 잰다.

사용: python3 scripts/check_localization.py [--robot robot_2] [--normal 120] [--fault 40]
  시뮬레이션, 그 로봇의 위치 추정·Nav2, 위치 이상 탐지 노드(학습된 모델)가 떠 있어야 한다(scripts/demo_localization.sh).

로봇은 서쪽 빈 구역의 두 지점을 계속 오간다. 구간은 차례로
  normal      아무것도 하지 않는다(오탐 확인)
  offset_1.0  AMCL에 실제보다 옆으로 1.0 m 어긋난 자세를 알려 준다(잘못된 위치를 믿게 한다)
  yaw_20      실제보다 20도 돌아간 자세를 알려 준다
  offset_0.5  옆으로 0.5 m
  slip        오가는 길에 마찰이 매우 낮은 판을 깐다(바퀴 odometry와 라이다 정합이 어긋난다). 환경을 바꾸는 것이다
고장 구간이 끝나면 올바른 자세를 다시 알려 주고 30초 동안은 판정에서 뺀다.
"틀린 시간"은 추정이 실제에서 0.5 m 또는 15도 넘게 벗어나 있던 시간, "그중 경보"는 그 가운데 경보가 켜져 있던 시간이다.
0.5초마다의 오차와 경보는 log/localization_eval_errors.csv 에 남는다.

가제보의 실제 자세는 이 평가 스크립트만 쓴다(탐지 노드는 쓰지 않는다): 틀린 자세를 만들 때의 기준, 고장 뒤에 바로잡을 자세,
그리고 고장 구간 동안 추정이 실제로 얼마나 틀려 있었는지의 측정. AMCL이 스스로 바로잡으면 그 고장은 오래가지 않는다.
(처음에는 "고장 직전의 추정 + 그 뒤의 odometry 이동"을 기준으로 썼는데, 40초 동안 odometry가 흘러 오차를 믿을 수 없었다.)

통과 기준(실행 전에 정한 것): 정상 구간에 경보가 없고 이상 구간 비율이 5% 미만, offset_1.0과 yaw_20에서 15초 안에 경보.
offset_0.5와 slip은 결과만 적는다(작은 어긋남은 AMCL이 곧 바로잡고, 미끄러짐은 위치 추정을 틀리게 하지 못할 수 있다).
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from ts_interfaces.msg import LocalizationAnomaly
from ts_localization_ml.features import wrap

ap = argparse.ArgumentParser()
ap.add_argument('--robot', default='robot_2')
ap.add_argument('--normal', type=float, default=120.0)
ap.add_argument('--fault', type=float, default=40.0)
ap.add_argument('--settle', type=float, default=30.0)
args = ap.parse_args()
WS = os.environ.get('TS_WS', os.getcwd())
layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
ENDS = [(-3.4, -4.3, 0.0), (-7.4, -4.3, math.pi)]          # 서쪽 빈 구역의 왕복 지점

rclpy.init()
node = Node('check_localization', parameter_overrides=[Parameter('use_sim_time', value=True)])
nav = ActionClient(node, NavigateToPose, f'/{args.robot}/navigate_to_pose')
init_pub = node.create_publisher(PoseWithCovarianceStamped, f'/{args.robot}/initialpose', 10)
gz = GzNode()
state = dict(est=None, est_truth=None, truth=None, odom=None, msgs=[], running=True, trips=[0, 0])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def on_est(msg):
    p = msg.pose.pose
    # 추정과, 그 추정이 나온 순간의 실제 자세를 짝지어 둔다(AMCL은 움직일 때만 추정을 내므로 둘의 시각이 다르면 견줄 수 없다)
    state['est'], state['est_truth'] = (p.position.x, p.position.y, yaw_of(p.orientation)), state['truth']


def on_odom(msg):
    p = msg.pose.pose
    state['odom'] = (p.position.x, p.position.y, yaw_of(p.orientation))


node.create_subscription(PoseWithCovarianceStamped, f'/{args.robot}/amcl_pose', on_est,
                         QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(Odometry, f'/{args.robot}/platform/odom/filtered', on_odom, qos_profile_sensor_data)


def on_truth(msg):
    for q in msg.pose:
        if q.name == f'{args.robot}/robot':
            state['truth'] = (q.position.x, q.position.y, yaw_of(q.orientation))


gz.subscribe(Pose_V, f'/world/{layout["world"]}/dynamic_pose/info', on_truth)
node.create_subscription(LocalizationAnomaly, f'/{args.robot}/localization_anomaly',
                         lambda m: state['msgs'].append((time.time(), m)), 10)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()


def drive():
    nav.wait_for_server()
    i = 0
    while state['running']:
        x, y, yaw = ENDS[i % 2]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        done, box = threading.Event(), {}
        nav.send_goal_async(goal).add_done_callback(lambda f: (box.__setitem__('h', f.result()), done.set()))
        if not done.wait(20.0) or box['h'] is None or not box['h'].accepted:
            time.sleep(2.0)
            continue
        done.clear()
        box['h'].get_result_async().add_done_callback(lambda f: (box.__setitem__('r', f.result()), done.set()))
        end = time.time() + 120.0
        while state['running'] and not done.wait(0.5) and time.time() < end:
            pass
        if not done.is_set():
            box['h'].cancel_goal_async()
            done.wait(10.0)
        ok = done.is_set() and box.get('r') is not None and box['r'].status == GoalStatus.STATUS_SUCCEEDED
        state['trips'][0 if ok else 1] += 1
        i += 1                                      # 못 갔어도 반대쪽으로 보낸다(틀린 위치를 믿는 동안은 못 가는 것이 정상이다)
        if not ok:
            time.sleep(1.0)


def set_pose(pose):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id, msg.header.stamp = 'map', node.get_clock().now().to_msg()
    msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05
    msg.pose.covariance[35] = 0.03
    init_pub.publish(msg)


def slip_patch(on):
    world = layout['world']
    if on:
        req = EntityFactory()
        req.sdf = ('<sdf version="1.9"><model name="slip_patch_loc"><static>true</static><link name="link">'
                   '<collision name="c"><geometry><box><size>5.0 2.4 0.004</size></box></geometry>'
                   '<surface><friction><ode><mu>0.03</mu><mu2>0.03</mu2></ode></friction></surface></collision>'
                   '<visual name="v"><geometry><box><size>5.0 2.4 0.004</size></box></geometry>'
                   '<material><ambient>0.55 0.8 0.95 1</ambient><diffuse>0.55 0.8 0.95 1</diffuse></material></visual>'
                   '</link></model></sdf>')
        req.pose.position.x, req.pose.position.y, req.pose.position.z = -5.4, -4.3, 0.002
        gz.request(f'/world/{world}/create', req, EntityFactory, Boolean, 5000)
    else:
        req = Entity()
        req.name, req.type = 'slip_patch_loc', Entity.MODEL
        gz.request(f'/world/{world}/remove', req, Entity, Boolean, 5000)


class Reference:
    """가제보의 실제 자세를 기준으로 본 추정의 오차."""

    @staticmethod
    def now():
        return state['truth']

    @staticmethod
    def error():
        """가장 최근 추정이, 그 추정이 나온 순간의 실제 자세에서 벗어난 정도: (거리 m, 방향 rad)."""
        true, est = state['est_truth'], state['est']
        return math.hypot(est[0] - true[0], est[1] - true[1]), abs(wrap(est[2] - true[2]))


def shifted(pose, lateral=0.0, turn=0.0):
    """자세를 옆으로(로봇의 왼쪽으로) lateral m 옮기고 turn rad 돌린 것."""
    return pose[0] - lateral * math.sin(pose[2]), pose[1] + lateral * math.cos(pose[2]), wrap(pose[2] + turn)


def wrong(error):
    """추정이 틀렸다고 볼 오차: 0.5 m 또는 15도 초과. 정상 주행에서도 0.3 m·10도까지는 나온다(AMCL의 정확도)."""
    return error[0] > 0.5 or error[1] > math.radians(15)


os.makedirs(os.path.join(WS, 'log'), exist_ok=True)
series_file = open(os.path.join(WS, 'log', 'localization_eval_errors.csv'), 'w', newline='', buffering=1)
series = csv.writer(series_file)
series.writerow(['wall_time', 'phase', 'error_m', 'error_deg', 'alarm'])


def phase(name, seconds, inject=None, clear=None):
    """한 구간을 돌리고 결과를 돌려준다."""
    ref = Reference()
    # 앞 구간의 경보가 아직 켜져 있으면 이 구간의 "경보까지 걸린 시간"은 잴 수 없다
    carried = bool(state['msgs'] and state['msgs'][-1][1].anomalous)
    start = time.time()
    if inject:
        inject(ref)
    first = len(state['msgs'])
    errors, alarm_at, covered = [], None, 0
    while time.time() - start < seconds:
        time.sleep(0.5)
        e = ref.error()
        errors.append(e)
        alarming = bool(state['msgs'][-1][1].anomalous)
        covered += wrong(e) and alarming
        series.writerow([round(time.time(), 2), name, round(e[0], 3), round(math.degrees(e[1]), 1), int(alarming)])
        if alarm_at is None and any(m.anomalous for _, m in state['msgs'][first:]):
            alarm_at = next(t for t, m in state['msgs'][first:] if m.anomalous) - start
    msgs = [m for _, m in state['msgs'][first:]]
    judged = [m for m in msgs if m.evaluated and m.model_available]
    result = dict(name=name, seconds=seconds, windows=len(judged), anomalous=sum(m.window_anomalous for m in judged),
                  alarm_at=alarm_at, max_error=max((e[0] for e in errors), default=0.0),
                  max_yaw_error=max((e[1] for e in errors), default=0.0),
                  wrong_s=0.5 * sum(1 for e in errors if wrong(e)), covered_s=0.5 * covered,
                  max_score=max((m.anomaly_score for m in judged), default=0.0),
                  furthest=max(judged, key=lambda m: m.anomaly_score).furthest_feature if judged else '',
                  carried=carried, cleared_s=None)
    if clear:
        clear(ref)
        # 바로잡은 뒤 가라앉을 때까지는 판정에서 뺀다: 적어도 settle초, 경보가 꺼질 때까지(최대 90초 더)
        cleared = time.time()
        time.sleep(args.settle)
        while state['msgs'][-1][1].anomalous and time.time() - cleared < args.settle + 90.0:
            time.sleep(1.0)
        if not state['msgs'][-1][1].anomalous:
            on = [t for t, m in state['msgs'] if t >= cleared and m.anomalous]
            result['cleared_s'] = (max(on) - cleared) if on else 0.0
    return result


def main():
    end = time.time() + 60.0
    ready = lambda: state['est'] is not None and state['est_truth'] is not None and state['msgs']
    while not ready() and time.time() < end:
        time.sleep(0.5)
    if not ready():
        print('[위치 이상] 위치 추정·가제보의 실제 자세·탐지 노드의 출력을 받지 못했다')
        return 2
    if not state['msgs'][-1][1].model_available:
        print('[위치 이상] 탐지 노드에 학습된 모델이 없다(models/localization_iforest_a200.pkl)')
        return 2
    threading.Thread(target=drive, daemon=True).start()
    # 출발 직후에는 AMCL이 아직 자리를 잡는 중이다(3차 실행에서 그때 실제 오차가 16도였고 경보가 켜진 채 정상 구간이 시작됐다).
    # 고장 뒤와 같은 규칙을 쓴다: 20초 주행한 뒤, 경보가 꺼져 있을 때 정상 구간을 시작한다(최대 90초 더 기다린다)
    time.sleep(20.0)
    waited, early = time.time(), any(m.anomalous for _, m in state['msgs'])
    while state['msgs'][-1][1].anomalous and time.time() - waited < 90.0:
        time.sleep(1.0)
    if early:
        print(f'[위치 이상] 참고: 출발 직후(정상 구간 시작 전)에 경보가 켜졌었다. 그때의 실제 오차 {Reference.error()[0]:.2f} m')
    restore = lambda ref: set_pose(ref.now())
    plan = [('normal', args.normal, None, None),
            ('offset_1.0', args.fault, lambda ref: set_pose(shifted(ref.now(), lateral=1.0)), restore),
            ('yaw_20', args.fault, lambda ref: set_pose(shifted(ref.now(), turn=math.radians(20))), restore),
            ('offset_0.5', args.fault, lambda ref: set_pose(shifted(ref.now(), lateral=0.5)), restore),
            ('slip', args.fault, lambda ref: slip_patch(True), lambda ref: slip_patch(False))]
    results = []
    for name, seconds, inject, clear in plan:
        print(f'[위치 이상] 구간 {name} ({seconds:.0f}초)', flush=True)
        results.append(phase(name, seconds, inject, clear))
    state['running'] = False
    print(f'[위치 이상] 왕복 주행: 도착 {state["trips"][0]}회, 실패 {state["trips"][1]}회')
    print(f'  {"구간":<12}{"판정":>6}{"이상":>8}{"경보":>10}{"틀린 시간":>10}{"그중 경보":>8}{"최대 오차":>16}{"최고 점수":>8}  가장 벗어난 특징')
    by = {}
    for r in results:
        by[r['name']] = r
        rate = r['anomalous'] / r['windows'] if r['windows'] else 0.0
        alarm = '없음' if r['alarm_at'] is None else ('이월' if r['carried'] else f'{r["alarm_at"]:.1f}초')
        print(f'  {r["name"]:<12}{r["windows"]:>6}{rate:>8.1%}{alarm:>10}{r["wrong_s"]:>9.1f}초{r["covered_s"]:>7.1f}초'
              f'{r["max_error"]:>9.2f} m {math.degrees(r["max_yaw_error"]):>4.0f}°{r["max_score"]:>8.3f}  {r["furthest"]}')
    for r in results[1:]:
        note = '바로잡은 뒤 경보가 꺼지지 않았다(120초 안에)' if r['cleared_s'] is None else f'바로잡은 뒤 {r["cleared_s"]:.0f}초에 경보가 꺼졌다'
        print(f'  {r["name"]}: {note}' + (' / 시작 때 앞 구간의 경보가 켜져 있어 경보 시각은 잴 수 없다(이월)' if r['carried'] else ''))
    normal = by['normal']
    ok = (normal['windows'] > 50 and normal['alarm_at'] is None and not normal['carried']
          and normal['anomalous'] / normal['windows'] < 0.05)
    print(f'[위치 이상] 정상 구간: {"통과" if ok else "실패"} (판정 {normal["windows"]}개, 이상 {normal["anomalous"]}개, 경보 '
          f'{"없음" if normal["alarm_at"] is None else "있음"})')
    for name in ('offset_1.0', 'yaw_20'):
        r = by[name]
        hit = r['alarm_at'] is not None and r['alarm_at'] <= 15.0 and not r['carried']
        if r['carried']:
            print(f'[위치 이상] {name}: 측정 불가 — 시작 때 앞 구간의 경보가 켜져 있었다')
            ok = False
        elif r['wrong_s'] < 3.0 and not hit:
            print(f'[위치 이상] {name}: 측정 불가 — 추정이 틀려 있던 시간이 {r["wrong_s"]:.1f}초뿐이다(AMCL이 곧 바로잡았다)')
            ok = False
        else:
            print(f'[위치 이상] {name}: {"통과" if hit else "실패"} (경보 {"없음" if r["alarm_at"] is None else f"{r['alarm_at']:.1f}초"})')
            ok = ok and hit
    print(f'종합: {"통과" if ok else "실패"}')
    return 0 if ok else 1


if __name__ == '__main__':
    code = main()
    state['running'] = False
    rclpy.shutdown()
    sys.exit(code)
