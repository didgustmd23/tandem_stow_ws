#!/usr/bin/env python3
"""복구 시험용 고장 주입: 시뮬레이션 환경에 고장 상황을 만든다. 로봇 소프트웨어는 건드리지 않는다.

사용: python3 scripts/inject_fault.py block-corridor <통로 ID>
        그 통로 한가운데에 통로를 가로막는 장애물을 만든다(지도에 없는 물체).
      python3 scripts/inject_fault.py remove-on-descend <상자 모델 이름>
        조작 로봇이 그 상자를 집으려고 내려가는 순간(작업 단계 LOAD, 조작 단계 DESCEND)에 상자를 없앤다.
        집게가 허공을 물게 되고, 다시 찾아도 상자가 없는 상황이 된다. 그 순간이 올 때까지 기다린다.
      python3 scripts/inject_fault.py remove-in-transit <상자 모델 이름>
        그 상자를 실은 운송 로봇이 통로 한가운데를 지나는 순간(작업 단계 TRANSPORT)에 상자를 없앤다.
        운송 중에 적재물이 떨어져 나간 상황이 된다. 그 순간이 올 때까지 기다린다.
환경: scripts/env.sh 를 먼저 source 한다.
"""
import os
import sys
import time

import yaml
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GzNode

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
layout = yaml.safe_load(open(os.path.join(WS, 'worlds', 'tandem_warehouse.layout.yaml')))
world = layout['world']
kind, target = sys.argv[1], sys.argv[2]
gz = GzNode()

if kind == 'block-corridor':
    c = layout['corridors'][target]
    width = 2 * c['half_width'] - 0.2            # 양옆 0.1 m씩만 남긴다(로봇이 지나갈 수 없다)
    req = EntityFactory()
    req.sdf = ('<sdf version="1.9"><model name="corridor_block_%s"><static>true</static><link name="link">'
               '<visual name="v"><geometry><box><size>1.0 %.2f 1.0</size></box></geometry>'
               '<material><ambient>0.85 0.2 0.15 1</ambient><diffuse>0.85 0.2 0.15 1</diffuse></material></visual>'
               '<collision name="c"><geometry><box><size>1.0 %.2f 1.0</size></box></geometry></collision>'
               '</link></model></sdf>') % (target, width, width)
    req.pose.position.x, req.pose.position.y, req.pose.position.z = (c['x_min'] + c['x_max']) / 2, c['y'], 0.5
    gz.request(f'/world/{world}/create', req, EntityFactory, Boolean, 5000)
    print(f'[고장 주입] 통로 {target} 한가운데를 장애물로 막았다 (1.0 x {width:.1f} m)', flush=True)

elif kind == 'remove-on-descend':
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from ts_interfaces.action import ManipulateObject
    from ts_interfaces.msg import GroupTask, GroupTaskList

    rclpy.init()
    node = Node('inject_fault')
    seen = {'loading': False, 'phase': ''}

    def on_tasks(msg):
        seen['loading'] = any(t.object_id == target and t.state == GroupTask.STATE_RUNNING and t.step == 'LOAD' for t in msg.tasks)

    node.create_subscription(GroupTaskList, '/fleet/tasks', on_tasks, QoSProfile(
        depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(ManipulateObject.Impl.FeedbackMessage, '/robot_1/manipulate_object/_action/feedback',
                             lambda m: seen.__setitem__('phase', m.feedback.phase), 10)
    print(f'[고장 주입] {target}를 집으러 내려가는 순간을 기다린다', flush=True)
    while rclpy.ok() and not (seen['loading'] and seen['phase'] == 'DESCEND'):
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(0.3)
    req = Entity()
    req.name, req.type = target, Entity.MODEL
    gz.request(f'/world/{world}/remove', req, Entity, Boolean, 5000)
    print(f'[고장 주입] {target}를 작업대에서 없앴다(집게가 내려가는 중)', flush=True)
    rclpy.shutdown()
elif kind == 'remove-in-transit':
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from ts_interfaces.msg import GroupTask, GroupTaskList

    rclpy.init()
    node = Node('inject_fault')
    transport = layout['teams']['team_1']['transport']
    seen = {'moving': False, 'x': None}
    latched = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def on_tasks(msg):
        seen['moving'] = any(t.object_id == target and t.state == GroupTask.STATE_RUNNING and t.step == 'TRANSPORT' for t in msg.tasks)

    node.create_subscription(GroupTaskList, '/fleet/tasks', on_tasks, latched)
    node.create_subscription(PoseWithCovarianceStamped, f'/{transport}/amcl_pose',
                             lambda m: seen.__setitem__('x', m.pose.pose.position.x), latched)
    print(f'[고장 주입] {target}를 실은 {transport}가 통로 한가운데를 지나는 순간을 기다린다', flush=True)
    while rclpy.ok() and not (seen['moving'] and seen['x'] is not None and abs(seen['x']) < 1.0):
        rclpy.spin_once(node, timeout_sec=0.1)
    req = Entity()
    req.name, req.type = target, Entity.MODEL
    gz.request(f'/world/{world}/remove', req, Entity, Boolean, 5000)
    print(f'[고장 주입] {target}를 적재함에서 없앴다({transport}가 통로를 지나는 중, x = {seen["x"]:.2f})', flush=True)
    rclpy.shutdown()
else:
    sys.exit(f'모르는 고장 종류: {kind}')
