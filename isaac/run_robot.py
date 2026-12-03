"""Isaac Sim 창고에 로봇 한 대(Husky A200 + UR5e + 2F-140)를 올리고 ROS 2로 잇는다.

가제보에서 Clearpath 플랫폼이 하던 일을 Isaac 쪽에서 대신한다(같은 토픽 이름).
  받음  /<ns>/cmd_vel (geometry_msgs/TwistStamped) → 4바퀴 속도(스키드 스티어, control.yaml과 같은 바퀴 값)
  냄    /clock, /<ns>/platform/odom (nav_msgs/Odometry), /<ns>/tf (odom → base_link, --no-odom-tf면 안 냄),
        /<ns>/platform/joint_states, /<ns>/sensors/lidar2d_0/scan, /<ns>/sensors/lidar2d_1/scan (RTX 2D 라이다),
        /<ns>/sim/ground_truth_pose (평가용 실제 자세, 월드 = 지도 좌표. 위치 추정 입력으로 쓰지 않는다)
로봇 USD는 Isaac URDF 가져오기로 robots/<ns> URDF에서 만든 것을 쓴다.

사용(Windows, Isaac Sim 내장 파이썬, ROS 환경은 실행 bat에서 준다):
  python.bat isaac/run_robot.py --world <창고.usd> --robot <robot_1.usda> [--ns robot_1] [--pose -5.5,-1.6,3.1416]
         [--duration 150] [--render <폴더>]
"""
import argparse
import math
import os
import time

ap = argparse.ArgumentParser()
ap.add_argument('--world', required=True)
ap.add_argument('--robot', required=True)
ap.add_argument('--ns', default='robot_1')
ap.add_argument('--pose', default='-5.5,-1.6,3.1416')
ap.add_argument('--duration', type=float, default=150.0)
ap.add_argument('--render', default='')
ap.add_argument('--ground-friction', type=float, default=0.5,
                help='바닥 정지 마찰(운동 마찰은 0.9배). 0이면 창고 USD 값을 그대로 쓴다')
ap.add_argument('--no-realtime', action='store_true',
                help='시뮬레이션 시계를 실제 시간에 맞추지 않고 가능한 한 빨리 돌린다. 기본은 실시간이다. 시계가 빨리 흐르면 '
                     'WSL 쪽 AMCL이 따라오지 못해 map → odom이 1초 넘게 늦었다')
ap.add_argument('--scan-lag', type=float, default=0.07,
                help='RTX 라이다 스캔 시각을 이만큼(초) 앞당겨 낸다. 스캔 데이터는 붙은 시각보다 약 0.07초 전 자세에서 찍힌다'
                     '(제자리 회전 중 스캔을 실제 자세와 지도에 맞춰 잼, 2026-12-03)')
ap.add_argument('--wheel-collider', choices=('sphere', 'cylinder'), default='sphere',
                help='바퀴 충돌체: sphere(같은 반지름의 구, 기본) 또는 cylinder(URDF 원통의 볼록 근사)')
ap.add_argument('--wheel-sep-mult', type=float, default=1.875,
                help='바퀴 간격 배율(명령 회전 → 바퀴 속도). 실제 Husky 1.875')
ap.add_argument('--yaw-pi', default='1.0,3.0',
                help='회전 속도 보정 비례·적분 이득("kp,ki", "0,0"이면 끔)')
ap.add_argument('--contact-log', action='store_true', help='진단용: 링크별 바닥 접촉 힘을 주기적으로 기록한다')
ap.add_argument('--max-depen', type=float, default=1.0, help='링크 침투 해소 속도 상한(m/s), 0이면 PhysX 기본값')
ap.add_argument('--stop-on-sink', action='store_true',
                help='진단용: 차체 높이가 5 cm 아래로 내려앉으면 그 순간 멈춘다(--render와 함께 쓰면 그 모습을 찍는다)')
ap.add_argument('--no-odom-tf', action='store_true',
                help='odom → base_link TF를 내지 않는다(실제 로봇처럼 WSL의 EKF가 낸다. Nav2와 함께 쓸 때)')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'width': 1280, 'height': 720,
                     'extra_args': ['--/exts/isaacsim.ros2.bridge/ros_distro=jazzy']})
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension('isaacsim.ros2.bridge')
app.update()
import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.usd  # noqa: E402
import rclpy  # noqa: E402
import usdrt  # noqa: E402
from geometry_msgs.msg import PoseStamped, TwistStamped  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdPhysics  # noqa: E402

NS = args.ns
X, Y, YAW = (float(v) for v in args.pose.split(','))
# 바퀴 반지름·간격·간격 배율은 control.yaml(Clearpath 플랫폼 제어기) 값. 배율 1.875는 실제 Husky에서 스키드 미끄럼을 메워
# "명령한 회전 ≈ 실제 회전"이 되게 보정한 값인데, Isaac의 미끄럼은 실제와 달라 제자리 회전이 명령의 50~65%뿐이었고 MPPI가
# 덜 도는 로봇을 따라가지 못해 목표 옆 0.25~0.36 m에 멈췄다. 배율을 3.2로 키우면 제자리 회전은 맞지만 전진하며 돌 때 과하게
# 돌아 원을 그렸다(2026-12-03). 그래서 배율은 실제 값으로 두고, 차체의 실제 회전 속도를 재서 명령에 맞추는 보정(--yaw-pi)을
# 둔다. 잘 보정된 실제 플랫폼처럼 "명령한 만큼 도는" 차체를 흉내 내는 시뮬레이션 쪽 장치다. 오도메트리에는 영향이 없다
WHEEL_R, WHEEL_SEP = 0.1651, 0.555 * args.wheel_sep_mult
STOW = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]


def log(*a):
    print('[robot]', *a, flush=True)


omni.usd.get_context().open_stage(args.world.replace('\\', '/'))
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()

# ── 로봇 올리기 ──────────────────────────────────────────────────────
RP = f'/World/{NS}'
rp = stage.DefinePrim(RP, 'Xform')
rp.GetReferences().AddReference(args.robot.replace('\\', '/'))
vs = rp.GetVariantSets()
for p in Usd.PrimRange(rp):
    if p.GetVariantSets().HasVariantSet('Physics'):
        p.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
        break
xf = UsdGeom.Xformable(rp)
t_op = xf.AddTranslateOp()
t_op.Set(Gf.Vec3d(X, Y, 0.0))
xf.AddRotateZOp().Set(math.degrees(YAW))
app.update()

prims = {p.GetName(): p for p in Usd.PrimRange(rp)}
root = next((p for p in Usd.PrimRange(rp) if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
base = prims.get('base_link')
log('관절 루트', root.GetPath() if root else None, 'base_link', base.GetPath() if base else None)
# 바퀴 충돌체를 같은 반지름의 구로 바꾼다(--wheel-collider sphere, 기본). URDF 원통을 PhysX가 각진 볼록 다각형으로
# 근사해, 굴러갈 때 차체 높이가 0.09~0.21 m로 출렁였고(라이다가 기울어 지도와 다른 높이를 본다), 제자리 회전이 잘 먹지
# 않았으며, 바퀴가 바닥 상자에 파묻혀 로봇이 얼어붙기도 했다(2026-12-03). 구는 어느 각도에서도 높이가 같고 바닥과 한 점에서
# 닿는다. 시뮬레이션 쪽 근사일 뿐 실제 로봇 설정과는 무관하다
if args.wheel_collider == 'sphere':
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())
    for p in list(Usd.PrimRange(rp)):
        if not (p.IsA(UsdGeom.Cylinder) and p.HasAPI(UsdPhysics.CollisionAPI) and 'wheel' in p.GetPath().pathString):
            continue
        link = p.GetParent()
        while link and not link.HasAPI(UsdPhysics.RigidBodyAPI):
            link = link.GetParent()
        cyl = UsdGeom.Cylinder(p)
        r = cyl.GetRadiusAttr().Get()
        sc = Gf.Transform(xc.GetLocalToWorldTransform(p)).GetScale()
        r *= max(sc[0], sc[1])                               # 원통 축이 z라 반지름 방향은 x·y 배율
        ctr = xc.GetLocalToWorldTransform(p).ExtractTranslation()
        local = xc.GetLocalToWorldTransform(link).GetInverse().Transform(ctr)
        UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
        s = UsdGeom.Sphere.Define(stage, link.GetPath().AppendChild('wheel_sphere_collider'))
        s.CreateRadiusAttr(r)
        s.AddTranslateOp().Set(Gf.Vec3d(local))
        s.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(s.GetPrim())
        log('바퀴 충돌 구', link.GetName(), f'반지름 {r:.4f}', np.round(np.array(local), 3).tolist())
# 바퀴 바닥이 바닥면 바로 위에 오게. 충돌 원통은 purpose가 guide라 기본 경계 상자에 안 잡힌다. 보이는 바퀴만으로 높이를
# 잡았을 때는 충돌 바퀴가 바닥에 4 cm 박힌 채 생겨, 튀어 오르며 명령 없이 1.2 m 밀려났다(AMCL 초기 위치 오차의 원인)
bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide]) \
    .ComputeWorldBound(rp).ComputeAlignedRange()
t_op.Set(Gf.Vec3d(X, Y, -bb.GetMin()[2] + 0.005))
log('로봇 경계 상자', bb.GetMin(), bb.GetMax())

wheels = []
for name, p in prims.items():                               # 바퀴는 속도 구동(강성 0, 감쇠로 목표 속도를 따른다)
    if p.IsA(UsdPhysics.RevoluteJoint) and name.endswith('wheel_joint'):
        d = UsdPhysics.DriveAPI.Apply(p, 'angular')
        d.CreateStiffnessAttr(0.0)
        d.CreateDampingAttr(2000.0)
        d.CreateMaxForceAttr(400.0)
        wheels.append(name)
log('바퀴', wheels)
# 바퀴 충돌체(URDF의 원통)는 PhysX가 볼록 다각형으로 근사한다. 매끈한 원통(physxCollisionCustomGeometry)도 시험했지만
# 명령 없이 차체가 4 cm 뜨고 1.2 m 밀려나(2026-12-03) 쓰지 않는다
# 안정화: 자기 충돌 끄기(바퀴·차체·팔 충돌체가 처음부터 겹쳐 튕겨 나갔다), 솔버 반복 늘리기,
# 집게 관절은 강하게 붙잡는다(닫힌 사슬 + 따라 움직이는 관절이 서로 다투면 발산한다)
from pxr import PhysxSchema  # noqa: E402

pa = PhysxSchema.PhysxArticulationAPI.Apply(root)
pa.CreateEnabledSelfCollisionsAttr(False)
pa.CreateSolverPositionIterationCountAttr(64)
pa.CreateSolverVelocityIterationCountAttr(8)
# 잠들지 않게 한다: 목표점에서 느린 회전(0.17 rad/s)으로 방향을 맞추다 거의 멈춘 순간 PhysX가 로봇을 재웠고, 이후 바퀴 속도
# 목표(텐서 API)로는 깨어나지 않아 어떤 주행 명령에도 위치가 그대로 얼어붙었다(2026-12-03). 실제 로봇에는 없는 현상이다
pa.CreateSleepThresholdAttr(0.0)
pa.CreateStabilizationThresholdAttr(0.0)
ARM_J = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
ARM_TORQUE = (150.0, 150.0, 150.0, 28.0, 28.0, 28.0)   # UR5e 관절 최대 토크(N·m, 크기 0~2 관절 / 3~5 관절)
# 충돌 안정화: 로봇이 랙에 닿으면 팔 관절부터 값이 무한대로 튀어 시뮬레이션이 멈췄다(2026-12-03 두 번). 원인은
# (1) 팔 구동에 토크 한계가 없어 충돌로 밀린 관절을 무한한 힘으로 되돌리려 했고, (2) 겹친 충돌체를 떼어 내는 속도에
# 상한이 없었다. 실제 UR5e 토크 한계를 주고, 링크마다 침투 해소 속도를 1 m/s로 묶는다
for p in Usd.PrimRange(rp):
    if p.HasAPI(UsdPhysics.RigidBodyAPI):
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
        if args.max_depen > 0:
            rb.CreateMaxDepenetrationVelocityAttr().Set(args.max_depen)
        if args.contact_log:                                 # 접촉 보고는 재생 전에 켜야 한다(재생 뒤에 켜면 시뮬레이션 뷰가 무효화된다)
            PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0)
for name, p in prims.items():
    if not p.IsA(UsdPhysics.RevoluteJoint):
        continue
    j = UsdPhysics.RevoluteJoint(p)
    if 'gripper' in name:                                   # 집게는 우선 열린 채로 잠근다(주행 시험 단계)
        j.GetLowerLimitAttr().Set(0.0)
        j.GetUpperLimitAttr().Set(0.0)
    elif name.startswith('arm_0_') and name[6:] in ARM_J:   # 팔: 접은 자세에서 시작하고 강하게 붙잡는다(값은 도 단위)
        q = math.degrees(STOW[ARM_J.index(name[6:])])
        d = UsdPhysics.DriveAPI.Apply(p, 'angular')
        log('팔 구동 원래', name, d.GetStiffnessAttr().Get(), d.GetDampingAttr().Get(), d.GetMaxForceAttr().Get())
        d.CreateStiffnessAttr().Set(2.0e4)
        d.CreateDampingAttr().Set(2.0e3)
        d.CreateMaxForceAttr().Set(ARM_TORQUE[ARM_J.index(name[6:])])
        d.CreateTargetPositionAttr().Set(q)
        st = p.GetAttribute('state:angular:physics:position')
        if st:
            st.Set(q)
# 바닥 마찰: 4륜 스키드 스티어는 돌 때 바퀴가 옆으로 미끄러져야 한다. 창고 빌드의 바닥 재질(정지 0.9)로는 회전 명령에
# 차체가 비틀리며 뒤·옆으로 밀렸다(전진 0.2 + 회전 0.3 명령에 실제 회전 0.13 rad/s, 뒤로 밀림)
gm = stage.GetPrimAtPath('/World/Looks/ground_physics')
if gm and args.ground_friction > 0:
    m = UsdPhysics.MaterialAPI(gm)
    m.GetStaticFrictionAttr().Set(args.ground_friction)
    m.GetDynamicFrictionAttr().Set(args.ground_friction * .9)
    pm = PhysxSchema.PhysxMaterialAPI.Apply(gm)
    pm.CreateFrictionCombineModeAttr().Set('min')              # 바퀴 재질과 섞지 않고 작은 쪽을 쓴다
    log('바닥 마찰', args.ground_friction)
for p in Usd.PrimRange(stage.GetPseudoRoot()):
    if p.IsA(UsdPhysics.Scene):
        ps = PhysxSchema.PhysxSceneAPI.Apply(p)
        ps.CreateTimeStepsPerSecondAttr(120)
        log('물리 장면', p.GetPath(), '120 Hz')

# ── 라이다 2대(RTX). Hokuyo UST-10LX에 가깝게: 0.06~25 m, 10 Hz, 수평 ─────────────
# 로봇은 고정 관절을 합쳐 가져온다(질량 없는 고정 링크가 많으면 물리가 발산한다). 그래서 라이다 프레임이 사라져,
# URDF 고정 사슬에서 계산한 base_link 기준 위치(x, y, z, yaw)에 직접 단다.
LASERS = {0: (0.3283, 0.0, 0.2777, 0.0), 1: (-0.2318, 0.0, 0.2777, math.pi)}
sensors = []
for i, (lx, ly, lz, lyaw) in LASERS.items():
    lidar = Lidar.create(path=f'{root.GetPath()}/lidar2d_{i}_laser', config='Example_Rotary_2D', tick_rate=10.0,
                         translations=[[lx, ly, lz]], orientations=[[math.cos(lyaw / 2), 0, 0, math.sin(lyaw / 2)]],
                         attributes={'omni:sensor:Core:scanRateBaseHz': 10.0, 'omni:sensor:Core:nearRangeM': 0.06,
                                     'omni:sensor:Core:farRangeM': 25.0})
    lp = stage.GetPrimAtPath(lidar.paths[0])
    for a in lp.GetAttributes():                            # 2D 라이다 기본 설정은 아래로 2도 기운다 → 수평으로
        if 'elevationDeg' in a.GetName():
            v = a.Get()
            if v is not None:
                a.Set(type(v)([0.0] * len(v)) if hasattr(v, '__len__') else 0.0)
    rate = float(lp.GetAttribute('omni:sensor:Core:scanRateBaseHz').Get() or 10)
    fire = int(lp.GetAttribute('omni:sensor:Core:patternFiringRateHz').Get() or 0)
    s = LidarSensor(lidar, annotators=[])
    # 가제보·URDF의 hokuyo_ust와 같은 출력: 앞쪽 180도(-90~90도), 0.5도 간격 360점. 처음에는 360도·0.1도(3600점)로
    # 냈는데 한 건이 약 29 KB라 WSL로 넘어가며 절반쯤 사라졌고, 실제 장비와도 달랐다.
    # Isaac 쪽 원본은 scan_raw로 내고, 아래 주행 루프에서 시각을 바로잡아 scan으로 다시 낸다(--scan-lag)
    s.attach_writer('RtxLidarROS2PublishLaserScan', topicName=f'/{NS}/sensors/lidar2d_{i}/scan_raw',
                    frameId=f'lidar2d_{i}_laser', horizontalFov=180.0, horizontalResolution=0.5,
                    depthRange=[0.06, 25.0], rotationRate=rate, azimuthRange=[-90.0, 90.0])
    sensors.append(s)
    log(f'라이다 {i}', lidar.paths[0], f'{rate} Hz, 발사 {fire}')

# ── 시계·오도메트리·TF(OmniGraph) ─────────────────────────────────────
K = og.Controller.Keys
nodes = [
    ('tick', 'omni.graph.action.OnPlaybackTick'),
    ('time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
    ('clock', 'isaacsim.ros2.bridge.ROS2PublishClock'),
    ('odom', 'isaacsim.core.nodes.IsaacComputeOdometry'),
    ('pubOdom', 'isaacsim.ros2.bridge.ROS2PublishOdometry'),
    ('pubJs', 'isaacsim.ros2.bridge.ROS2PublishJointState'),
]
conns = [
    ('tick.outputs:tick', 'clock.inputs:execIn'),
    ('tick.outputs:tick', 'odom.inputs:execIn'),
    ('tick.outputs:tick', 'pubJs.inputs:execIn'),
    ('odom.outputs:execOut', 'pubOdom.inputs:execIn'),
    ('time.outputs:simulationTime', 'clock.inputs:timeStamp'),
    ('time.outputs:simulationTime', 'pubOdom.inputs:timeStamp'),
    ('time.outputs:simulationTime', 'pubJs.inputs:timeStamp'),
    ('odom.outputs:position', 'pubOdom.inputs:position'),
    ('odom.outputs:orientation', 'pubOdom.inputs:orientation'),
    ('odom.outputs:linearVelocity', 'pubOdom.inputs:linearVelocity'),
    ('odom.outputs:angularVelocity', 'pubOdom.inputs:angularVelocity'),
]
values = [
    ('clock.inputs:topicName', '/clock'),
    ('odom.inputs:chassisPrim', [usdrt.Sdf.Path(str(root.GetPath()))]),
    ('pubOdom.inputs:nodeNamespace', NS),
    ('pubOdom.inputs:topicName', 'platform/odom'),
    ('pubOdom.inputs:odomFrameId', 'odom'),
    ('pubOdom.inputs:chassisFrameId', 'base_link'),
    ('pubJs.inputs:nodeNamespace', NS),
    ('pubJs.inputs:topicName', 'platform/joint_states'),
    ('pubJs.inputs:targetPrim', [usdrt.Sdf.Path(str(root.GetPath()))]),
]
if not args.no_odom_tf:
    nodes.append(('pubTf', 'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'))
    conns += [('odom.outputs:execOut', 'pubTf.inputs:execIn'),
              ('time.outputs:simulationTime', 'pubTf.inputs:timeStamp'),
              ('odom.outputs:position', 'pubTf.inputs:translation'),
              ('odom.outputs:orientation', 'pubTf.inputs:rotation')]
    values += [('pubTf.inputs:nodeNamespace', NS), ('pubTf.inputs:topicName', 'tf'),
               ('pubTf.inputs:parentFrameId', 'odom'), ('pubTf.inputs:childFrameId', 'base_link')]
og.Controller.edit({'graph_path': '/World/ROSGraph', 'evaluator_name': 'execution'},
                   {K.CREATE_NODES: nodes, K.CONNECT: conns, K.SET_VALUES: values})
log('odom TF', '안 냄(EKF가 냄)' if args.no_odom_tf else '냄')

# ── 주행 명령 받기 ────────────────────────────────────────────────────
rclpy.init()
node = rclpy.create_node('isaac_platform', namespace=NS)
cmd = {'v': 0.0, 'w': 0.0, 't': 0.0, 'n': 0}


def on_cmd(m):
    cmd.update(v=m.twist.linear.x, w=m.twist.angular.z, t=time.time(), n=cmd['n'] + 1)


node.create_subscription(TwistStamped, 'cmd_vel', on_cmd, 10)
truth_pub = node.create_publisher(PoseStamped, 'sim/ground_truth_pose', 10)
# 라이다 시각 바로잡기: RTX 렌더링 파이프라인 지연만큼 스캔 시각을 앞당긴다(가제보·실제 장비는 드라이버가 제때 찍는다)
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

LAG_NS = int(args.scan_lag * 1e9)


def restamp(pub):
    def cb(m):
        t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec - LAG_NS
        if t > 0:
            m.header.stamp.sec, m.header.stamp.nanosec = divmod(t, 1_000_000_000)
        pub.publish(m)
    return cb


for i in LASERS:
    node.create_subscription(LaserScan, f'sensors/lidar2d_{i}/scan_raw',
                             restamp(node.create_publisher(LaserScan, f'sensors/lidar2d_{i}/scan', qos_profile_sensor_data)),
                             qos_profile_sensor_data)
log('라이다 시각 보정', args.scan_lag, '초')

SimulationManager.setup_simulation(dt=1.0 / 120.0, device='cpu')
app_utils.play()
app.update()
art = Articulation(str(root.GetPath()))
names = list(art.dof_names)
widx = [names.index(n) for n in names if n.endswith('wheel_joint')]
left = [names.index(n) for n in names if n.endswith('wheel_joint') and 'left' in n]
right = [names.index(n) for n in names if n.endswith('wheel_joint') and 'right' in n]
arm = [names.index(f'arm_0_{j}') for j in ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                                            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')]
art.set_dof_position_targets(np.array([STOW]), dof_indices=arm)
# 팔은 USD에 펴진 자세(영점)로 들어 있다. 구동 목표만 주면 첫 순간 강한 구동이 팔을 접은 자세로 휘둘러, 그 반동에 차체가
# 바닥에 박히고 명령 없이 1.2 m 밀려났다(AMCL 초기 위치 오차 0.9 m의 원인). 재생 직후 관절을 접은 자세로 순간 이동시키고
# 차체도 시작 자세로 되돌린다
pos0, ori0 = art.get_world_poses()
pos0 = (pos0.numpy() if hasattr(pos0, 'numpy') else np.asarray(pos0)).copy()
ori0 = (ori0.numpy() if hasattr(ori0, 'numpy') else np.asarray(ori0)).copy()
pos0[0, :2] = (X, Y)
art.set_dof_positions(np.array([STOW]), dof_indices=arm)
art.set_dof_velocities(np.zeros((1, len(names))))
art.set_world_poses(pos0, np.array([[math.cos(YAW / 2), 0.0, 0.0, math.sin(YAW / 2)]]))
art.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
log('관절', len(names), '바퀴 왼', left, '오', right, '시작 높이', round(float(pos0[0, 2]), 3))
# 질량 분포 기록(USD MassAPI 기준, 로봇 몸체 좌표). 회전 중심이 한쪽으로 쏠리는지 볼 때 쓴다
_xc = UsdGeom.XformCache(Usd.TimeCode.Default())
_inv = _xc.GetLocalToWorldTransform(base if base else root).GetInverse()
_tot, _mc = 0.0, np.zeros(3)
for p in Usd.PrimRange(rp):
    if not p.HasAPI(UsdPhysics.RigidBodyAPI):
        continue
    ma = UsdPhysics.MassAPI(p)
    m = ma.GetMassAttr().Get() if ma and ma.GetMassAttr() else None
    c = ma.GetCenterOfMassAttr().Get() if ma and ma.GetCenterOfMassAttr() else None
    w = _xc.GetLocalToWorldTransform(p)
    cw = w.Transform(Gf.Vec3d(c) if c is not None else Gf.Vec3d(0, 0, 0))
    cl = np.array(_inv.Transform(cw))
    log('질량', p.GetName(), m, '무게중심(몸체)', np.round(cl, 3).tolist())
    if m:
        _tot += m
        _mc += m * cl
if _tot:
    log(f'전체 질량 {_tot:.1f} kg, 무게중심(몸체) {np.round(_mc / _tot, 3).tolist()}')
contact_n = {}                                               # 진단(--contact-log): 링크별 바닥 접촉 수직 충격량 합
if args.contact_log:
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    def _on_contact(headers, data):
        for h in headers:
            a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            link = a0 if a0.startswith(RP) else a1
            other = a1 if link == a0 else a0
            imp = sum(abs(data[i].impulse[2]) for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
            k = (link.rsplit('/', 1)[-1], other.rsplit('/', 1)[-1])
            contact_n[k] = contact_n.get(k, 0.0) + imp

    _contact_sub = get_physx_simulation_interface().subscribe_contact_report_events(_on_contact)

# 시뮬레이션 시각은 OmniGraph가 내는 /clock에서 읽는다(이 실행 방식에서는 omni.timeline 시각이 0에 머문다)
from rosgraph_msgs.msg import Clock  # noqa: E402
clk = {}
node.create_subscription(Clock, '/clock', lambda m: clk.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
t0, frames, nxt = time.time(), 0, time.time() + 1
sim0 = None
good, recover = None, 0        # 마지막 정상 상태(위치, 자세, 관절)와 발산 복구 횟수
contact_t0 = 0.0
YAW_KP, YAW_KI = (float(x) for x in args.yaw_pi.split(','))
yaw = {'t': 0.0, 'i': 0.0}


def sim_elapsed():
    return clk['t'] - sim0 if sim0 is not None and 't' in clk else 0.0


while time.time() - t0 < args.duration and app.is_running():
    if sim0 is None and 't' in clk:
        sim0, t0 = clk['t'], time.time()     # 첫 /clock을 받은 순간을 시작점으로 삼는다
    if not args.no_realtime and sim0 is not None:            # 시뮬레이션 시계가 실제 시간보다 앞서면 기다린다
        ahead = sim_elapsed() - (time.time() - t0)
        if ahead > 0:
            time.sleep(min(ahead, 0.1))
    v, w = (cmd['v'], cmd['w']) if time.time() - cmd['t'] < 0.5 else (0.0, 0.0)   # 0.5초 끊기면 멈춤(twist_mux와 같다)
    w_drive = w
    if YAW_KP or YAW_KI:                                     # 회전 속도 보정(--yaw-pi): 실제 차체 회전 속도를 명령에 맞춘다
        _, ang = art.get_velocities()
        wz = float((ang.numpy() if hasattr(ang, 'numpy') else np.asarray(ang))[0, 2])
        now = sim_elapsed()
        dt_y = min(max(now - yaw['t'], 0.0), 0.1)
        yaw['t'] = now
        if np.isfinite(wz) and (abs(v) > 1e-3 or abs(w) > 1e-3):
            err = w - wz
            yaw['i'] = float(np.clip(yaw['i'] + err * dt_y, -0.5, 0.5))
            w_drive = w + YAW_KP * err + YAW_KI * yaw['i']
        else:
            yaw['i'] = 0.0
    wl = (v - w_drive * WHEEL_SEP / 2) / WHEEL_R
    wr = (v + w_drive * WHEEL_SEP / 2) / WHEEL_R
    art.set_dof_velocity_targets(np.array([[wl] * len(left) + [wr] * len(right)]),          # rad/s(텐서 API)
                                 dof_indices=left + right)
    app.update()
    for _ in range(8):      # 시계(약 60 Hz)·주행 명령·스캔 2개를 밀리지 않게 한 프레임에 여러 건 처리한다
        rclpy.spin_once(node, timeout_sec=0.0)
    frames += 1
    if frames % 6 == 0:                                      # 실제 자세(약 10 Hz, 평가용)
        pos, ori = art.get_world_poses()
        p = (pos.numpy() if hasattr(pos, 'numpy') else np.asarray(pos))[0]
        o = (ori.numpy() if hasattr(ori, 'numpy') else np.asarray(ori))[0]     # (w, x, y, z)
        q_all = art.get_dof_positions()
        q_all = (q_all.numpy() if hasattr(q_all, 'numpy') else np.asarray(q_all))[0]
        if np.all(np.isfinite(p)) and np.all(np.isfinite(o)) and np.all(np.isfinite(q_all)):
            if frames % 60 == 0:                             # 0.5초마다 정상 상태를 기억해 둔다
                good = (p.copy(), o.copy(), q_all.copy())
        else:
            # 물리 발산 안전장치: 값이 무한대·NaN이 되면 마지막 정상 상태로 되돌리고 멈춘다. 숨기지 않고 매번 기록한다
            # (평가 기록에서 이 줄이 보이면 그 주행은 실패로 본다)
            recover += 1
            log(f'물리 발산 감지 {recover}회 → 마지막 정상 자세 {np.round(good[0], 2).tolist()}로 되돌림')
            if good is None:
                break
            art.set_world_poses(np.array([good[0]]), np.array([good[1]]))
            art.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
            art.set_dof_positions(np.array([good[2]]))
            art.set_dof_velocities(np.zeros((1, len(names))))
            cmd['t'] = 0.0                                   # 이어지는 명령이 올 때까지 멈춘다
            continue
        m = PoseStamped()
        m.header.frame_id = 'map'
        if 't' in clk:                                       # 시뮬레이션 시각으로 찍는다(노드 시계는 벽시계다)
            m.header.stamp.sec = int(clk['t'])
            m.header.stamp.nanosec = int((clk['t'] % 1) * 1e9)
        else:
            m.header.stamp = node.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p[0]), float(p[1]), float(p[2])
        m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = (float(v) for v in o)
        truth_pub.publish(m)
        if args.stop_on_sink and sim_elapsed() > 5.0 and p[2] < 0.05:     # 진단: 차체가 내려앉은 순간 멈추고 렌더
            log(f'차체 내려앉음 감지: 위치 {np.round(p, 3).tolist()}, 자세 {np.round(o, 3).tolist()}, '
                f'바퀴 {np.round(q_all[widx], 2).tolist()} → 멈춤')
            break
    if time.time() >= nxt:
        pos, _ = art.get_world_poses()
        p = pos.numpy()[0] if hasattr(pos, 'numpy') else np.asarray(pos)[0]
        q = art.get_dof_positions()
        q = (q.numpy() if hasattr(q, 'numpy') else np.asarray(q))[0]
        log(f'벽 {time.time() - t0:5.1f}s 시뮬 {sim_elapsed():5.1f}s 프레임 {frames} 위치 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) '
            f'cmd_vel {cmd["n"]}건 v={v:.2f} w={w:.2f} 팔 {np.round(q[arm], 2).tolist()}')
        if args.contact_log and contact_n:
            dt_c = max(sim_elapsed() - contact_t0, 1e-3)
            log('접촉 수직력(N) ' + ', '.join(f'{a}↔{b} {imp / dt_c:.0f}' for (a, b), imp in sorted(contact_n.items())))
            contact_n.clear()
        contact_t0 = sim_elapsed()
        nxt += 1 if time.time() - t0 < 10 else 5

if args.render:
    import omni.replicator.core as rep
    pos, _ = art.get_world_poses()
    p = pos.numpy()[0] if hasattr(pos, 'numpy') else np.asarray(pos)[0]
    p = [float(v) for v in p] if np.all(np.isfinite(p)) else [X, Y, 0.0]
    cam = rep.create.camera(position=(p[0] + 2.6, p[1] - 2.2, 1.9), look_at=(p[0], p[1], 0.6), focal_length=16.0)
    rpd = rep.create.render_product(cam, (1600, 900))
    wr_ = rep.WriterRegistry.get('BasicWriter')
    wr_.initialize(output_dir=args.render, rgb=True)
    wr_.attach([rpd])
    for _ in range(3):
        rep.orchestrator.step(rt_subframes=16)
    rep.orchestrator.wait_until_complete()
    log('렌더 저장', args.render)
rclpy.shutdown()
app_utils.stop()
app.close()
