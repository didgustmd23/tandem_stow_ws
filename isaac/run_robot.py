"""Isaac Sim 창고에 로봇(Husky A200, 조작 로봇은 + UR5e + 2F-140, 운송 로봇은 + 적재함)을 올리고 ROS 2로 잇는다.

가제보에서 Clearpath 플랫폼이 하던 일을 Isaac 쪽에서 대신한다(같은 토픽 이름). 로봇마다(/<ns>):
  받음  cmd_vel (geometry_msgs/TwistStamped) → 4바퀴 속도(스키드 스티어, control.yaml과 같은 바퀴 값)
        isaac/joint_commands (sensor_msgs/JointState, 팔이 있으면) → 팔·집게 관절 목표(WSL의 isaac/arm_bridge.py가 냄)
  냄    platform/odom, tf(odom → base_link, --no-odom-tf면 안 냄), platform/joint_states,
        sensors/lidar2d_0/scan, sensors/lidar2d_1/scan (RTX 2D 라이다),
        sensors/camera_2/{color/image, depth/image, color/camera_info}, sensors/grip_sensor/scan (팔이 있으면),
        sensors/load_beam_{0,1,2}/scan (적재함이 있으면: 칸별 적재 광선, ts_executor의 적재 판정 입력),
        sim/ground_truth_pose (평가용 실제 자세, 월드 = 지도 좌표. 위치 추정 입력으로 쓰지 않는다)
  공통  /clock
입고 장치(--feeder N): 상자 N개를 창고 밖에 세워 두고, /isaac/spawn_box(geometry_msgs/PoseStamped, frame_id = 상자 이름)를
받으면 하나를 그 자세로 옮겨 놓는다. 놓은 상자들의 위치를 /isaac/boxes(std_msgs/String, JSON)로 2 Hz 낸다. 입고 사건·작업대
점유는 WSL의 isaac/inbound_isaac.py가 이것을 보고 가제보 입고 장치와 같은 형식으로 낸다(Isaac 내장 ROS에는 ts_interfaces가 없다).
로봇 USD는 Isaac URDF 가져오기로 robots/<ns> URDF에서 만든 것을 쓴다(isaac/windows/import_robot.bat).

사용(Windows, Isaac Sim 내장 파이썬, ROS 환경은 isaac/windows/run_robot.bat에서 준다):
  python.bat isaac/run_robot.py --world <창고.usd> --robot <robot_1.usda> [--ns robot_1] [--pose=-5.5,-1.6,3.1416]
         [--robot <robot_2.usda> --ns robot_2 --pose=-5.5,-3.3,3.1416 ...] [--feeder 6] [--duration 150] [--render <폴더>]
--robot·--ns·--pose는 로봇마다 같은 순서로 되풀이한다(--ns를 빼면 robot_1, robot_2 …, --pose를 빼면 배치 파일의 home 값).
"""
import argparse
import json
import math
import os
import time

ap = argparse.ArgumentParser()
ap.add_argument('--world', required=True)
ap.add_argument('--robot', action='append', required=True, help='로봇 USD. 여러 대면 되풀이한다')
ap.add_argument('--ns', action='append', default=[], help='로봇 이름공간(--robot 순서대로)')
ap.add_argument('--pose', action='append', default=[], help='시작 자세 "x,y,yaw"(--robot 순서대로, 음수면 --pose=-5.5,... 로)')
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
# 집게 링크는 10~30 g, 관성 5e-7 kg·m² 수준이라 구동이 강하면 첫 닫기에서 물리가 발산했다(강성 50 N·m/도, 2026-12-03).
# 강성은 낮게 두고, 무는 힘은 "목표를 물체 너머로 주고 토크 상한으로 누르는" 방식으로 정한다
ap.add_argument('--grip-stiffness', type=float, default=0.1, help='집게 관절 위치 구동 강성(N·m/도)')
ap.add_argument('--grip-torque', type=float, default=2.0, help='집게 관절 구동 최대 토크(N·m). 무는 힘을 정한다')
ap.add_argument('--grip-mode', choices=('mimic', 'drive'), default='mimic',
                help='mimic: finger_joint만 구동하고 나머지는 USD의 mimic(NewtonMimicAPI, PhysX가 따른다)에 맡김(기본). '
                     'drive: 여섯 관절을 각자 구동(mimic과 다퉈 열 때 발산했다)')
ap.add_argument('--grip-test', action='store_true',
                help='진단용: WSL 없이 5초에 집게를 0.6까지 닫고 10초에 연다(관절 값을 기록한다)')
ap.add_argument('--render-close', action='store_true', help='렌더 시점을 집게 가까이로')
ap.add_argument('--box', default='',
                help='상자 하나를 놓는다: "x,y,z"(월드 = 지도 좌표, 상자 중심). 한 변 0.10 m, 0.3 kg(가제보 입고 상자와 같다)')
ap.add_argument('--feeder', type=int, default=0,
                help='입고 장치용 상자 수. 창고 밖에 세워 두었다가 /isaac/spawn_box 요청마다 하나씩 옮겨 놓는다')
ap.add_argument('--camera-skip', type=int, default=11,
                help='집게 카메라를 이 프레임 수만큼 건너뛰고 낸다(약 60 Hz 렌더 → 11이면 약 5 Hz, 가제보 update_rate 5)')
ap.add_argument('--no-odom-tf', action='store_true',
                help='odom → base_link TF를 내지 않는다(실제 로봇처럼 WSL의 EKF가 낸다. Nav2와 함께 쓸 때)')
args = ap.parse_args()

# 배치 파일의 home(가제보 sim_fleet.sh와 같은 시작 자세). run_robot.bat이 저장소의 배치 파일을 옆에 복사해 둔다
HOME = {'robot_1': (-5.5, -1.6, math.pi), 'robot_2': (-5.5, -3.3, math.pi),
        'robot_3': (-5.5, 3.3, math.pi), 'robot_4': (-5.5, 1.6, math.pi)}
_layout = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'layout.yaml')
if os.path.exists(_layout):
    try:
        import yaml
        for t in yaml.safe_load(open(_layout))['teams'].values():
            for r, h in t.get('home', {}).items():
                HOME[r] = tuple(float(v) for v in h)
    except Exception as e:                                   # 배치 파일을 못 읽으면 위 기본값(가제보와 같은 값)
        print('[robot] 배치 파일을 읽지 못함', e, flush=True)
SPECS = []
for i, usd in enumerate(args.robot):
    ns = args.ns[i] if i < len(args.ns) else f'robot_{i + 1}'
    pose = tuple(float(v) for v in args.pose[i].split(',')) if i < len(args.pose) else HOME.get(ns, (-5.5, -1.6 - 1.7 * i, math.pi))
    SPECS.append((ns, usd, pose))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': True, 'width': 1280, 'height': 720,
                     'extra_args': ['--/exts/isaacsim.ros2.bridge/ros_distro=jazzy']})
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension('isaacsim.ros2.bridge')
app.update()
import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
import rclpy  # noqa: E402
import usdrt  # noqa: E402
from geometry_msgs.msg import PoseStamped, TwistStamped  # noqa: E402
from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402

# 바퀴 반지름·간격·간격 배율은 control.yaml(Clearpath 플랫폼 제어기) 값. 배율 1.875는 실제 Husky에서 스키드 미끄럼을 메워
# "명령한 회전 ≈ 실제 회전"이 되게 보정한 값인데, Isaac의 미끄럼은 실제와 달라 제자리 회전이 명령의 50~65%뿐이었고 MPPI가
# 덜 도는 로봇을 따라가지 못해 목표 옆 0.25~0.36 m에 멈췄다. 배율을 3.2로 키우면 제자리 회전은 맞지만 전진하며 돌 때 과하게
# 돌아 원을 그렸다(2026-12-03). 그래서 배율은 실제 값으로 두고, 차체의 실제 회전 속도를 재서 명령에 맞추는 보정(--yaw-pi)을
# 둔다. 잘 보정된 실제 플랫폼처럼 "명령한 만큼 도는" 차체를 흉내 내는 시뮬레이션 쪽 장치다. 오도메트리에는 영향이 없다
WHEEL_R, WHEEL_SEP = 0.1651, 0.555 * args.wheel_sep_mult
STOW = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
ARM_J = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
ARM_TORQUE = (150.0, 150.0, 150.0, 28.0, 28.0, 28.0)   # UR5e 관절 최대 토크(N·m, 크기 0~2 관절 / 3~5 관절)
# 2F-140 집게: URDF는 finger_joint 하나를 나머지 다섯 관절이 따라가는(mimic) 열린 사슬이다. 가져온 USD에는 mimic이
# NewtonMimicAPI로 들어가고, 이 Isaac의 PhysX는 그것을 따른다(PhysxMimicJointAPI 문서에 "폐기, NewtonMimicAPI를 쓸 것").
# 그래서 finger_joint만 구동한다. 아래 배율은 --grip-mode drive(여섯 관절 각자 구동, 진단용)에만 쓴다
GRIP_MIMIC = {'arm_0_gripper_finger_joint': 1.0,
              'arm_0_gripper_left_inner_knuckle_joint': -1.0, 'arm_0_gripper_left_inner_finger_joint': 1.0,
              'arm_0_gripper_right_outer_knuckle_joint': -1.0, 'arm_0_gripper_right_inner_knuckle_joint': -1.0,
              'arm_0_gripper_right_inner_finger_joint': 1.0}
GRIP_MAX = 0.7                                         # finger_joint 상한(rad, URDF)
# 로봇은 고정 관절을 합쳐 가져온다(질량 없는 고정 링크가 많으면 물리가 발산한다). 그래서 센서 프레임이 사라져,
# URDF 고정 사슬에서 계산한 base_link 기준 위치(x, y, z, yaw)에 직접 단다. 두 로봇의 차체 배치가 같아 값도 같다
LASERS = {0: (0.3283, 0.0, 0.2777, 0.0), 1: (-0.2318, 0.0, 0.2777, math.pi)}
# 적재함 칸별 광선(robots/common/tray.urdf.xacro의 load_beam): base_link 기준 원점, 방향은 -y(한쪽 테두리에서 반대쪽 테두리로)
LOAD_BEAMS = {0: (0.15, 0.225, 0.434), 1: (0.0, 0.225, 0.434), 2: (-0.15, 0.225, 0.434)}
# 집게 센서: RGB-D 카메라(camera_2)와 손바닥 물체 감지(grip_sensor). URDF 고정 사슬(wrist_3_link → tool0 → …)로 계산한
# 손목 기준 자세(robots/robot_1/extras.urdf.xacro와 robots/common/*.xacro의 정의에서 나온 것).
#   camera_2_link     위치 (-0.0125, 0.0925, 0.0306), x축(보는 방향) = 손목 z축(공구 방향), z축(위) = 손목 -x축
#   grip_sensor_link  위치 (0.035, 0, 0.12), x축(광선 방향) = 손목 z축
CAM_POS, GRIP_POS = (-0.0125, 0.0925, 0.0306), (0.035, 0.0, 0.12)
CAM_W, CAM_H, CAM_F = 320, 240, 160.0 / math.tan(1.25 / 2)
BOX_SIZE, BOX_MASS = 0.10, 0.3
PARK = (17.0, -10.0)                                   # 입고 상자를 세워 두는 곳: 동쪽 벽(x 12.7) 바깥 바닥


def log(*a):
    print('[robot]', *a, flush=True)


def npa(v):
    return v.numpy() if hasattr(v, 'numpy') else np.asarray(v)


def stamp_of(msg_header, clk, node):
    if 't' in clk:                                           # 시뮬레이션 시각으로 찍는다(노드 시계는 벽시계다)
        msg_header.stamp.sec, msg_header.stamp.nanosec = int(clk['t']), int((clk['t'] % 1) * 1e9)
    else:
        msg_header.stamp = node.get_clock().now().to_msg()


def quat_to_R(q):                                            # (w, x, y, z) → 회전 행렬(열 = 몸체 축)
    return np.array(Gf.Matrix3d(Gf.Rotation(Gf.Quatd(*[float(v) for v in q]))).GetTranspose())


omni.usd.get_context().open_stage(args.world.replace('\\', '/'))
for _ in range(10):
    app.update()
stage = omni.usd.get_context().get_stage()
K = og.Controller.Keys
rclpy.init()
LAG_NS = int(args.scan_lag * 1e9)
YAW_KP, YAW_KI = (float(x) for x in args.yaw_pi.split(','))
clk = {}


class Robot:
    """로봇 한 대: 재생 전에 USD·센서·ROS 노드를 만들고(__init__), 재생 뒤에 관절을 잡고(start), 프레임마다 돌린다(step)."""

    def __init__(self, ns, usd, pose):
        self.ns, (self.X, self.Y, self.YAW) = ns, pose
        self.RP = f'/World/{ns}'
        rp = self.rp = stage.DefinePrim(self.RP, 'Xform')
        rp.GetReferences().AddReference(usd.replace('\\', '/'))
        for p in Usd.PrimRange(rp):
            if p.GetVariantSets().HasVariantSet('Physics'):
                p.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx')
                break
        xf = UsdGeom.Xformable(rp)
        t_op = xf.AddTranslateOp()
        t_op.Set(Gf.Vec3d(self.X, self.Y, 0.0))
        xf.AddRotateZOp().Set(math.degrees(self.YAW))
        app.update()
        prims = {p.GetName(): p for p in Usd.PrimRange(rp)}
        root = self.root = next((p for p in Usd.PrimRange(rp) if p.HasAPI(UsdPhysics.ArticulationRootAPI)), None)
        self.base = prims.get('base_link')
        W3 = next((q for q in Usd.PrimRange(rp) if q.GetName() == 'arm_0_wrist_3_link' and q.HasAPI(UsdPhysics.RigidBodyAPI)),
                  None)
        self.has_arm = W3 is not None
        self.has_tray = any('tray' in p.GetName() for p in Usd.PrimRange(rp))
        self.log('관절 루트', root.GetPath() if root else None, '팔' if self.has_arm else '팔 없음',
                 '적재함' if self.has_tray else '적재함 없음')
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
                r = UsdGeom.Cylinder(p).GetRadiusAttr().Get()
                sc = Gf.Transform(xc.GetLocalToWorldTransform(p)).GetScale()
                r *= max(sc[0], sc[1])                       # 원통 축이 z라 반지름 방향은 x·y 배율
                ctr = xc.GetLocalToWorldTransform(p).ExtractTranslation()
                local = xc.GetLocalToWorldTransform(link).GetInverse().Transform(ctr)
                UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
                s = UsdGeom.Sphere.Define(stage, link.GetPath().AppendChild('wheel_sphere_collider'))
                s.CreateRadiusAttr(r)
                s.AddTranslateOp().Set(Gf.Vec3d(local))
                s.CreatePurposeAttr(UsdGeom.Tokens.guide)
                UsdPhysics.CollisionAPI.Apply(s.GetPrim())
        # 바퀴 바닥이 바닥면 바로 위에 오게. 충돌 원통은 purpose가 guide라 기본 경계 상자에 안 잡힌다. 보이는 바퀴만으로 높이를
        # 잡았을 때는 충돌 바퀴가 바닥에 4 cm 박힌 채 생겨, 튀어 오르며 명령 없이 1.2 m 밀려났다(AMCL 초기 위치 오차의 원인)
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide]) \
            .ComputeWorldBound(rp).ComputeAlignedRange()
        t_op.Set(Gf.Vec3d(self.X, self.Y, -bb.GetMin()[2] + 0.005))
        for name, p in prims.items():                       # 바퀴는 속도 구동(강성 0, 감쇠로 목표 속도를 따른다)
            if p.IsA(UsdPhysics.RevoluteJoint) and name.endswith('wheel_joint'):
                d = UsdPhysics.DriveAPI.Apply(p, 'angular')
                d.CreateStiffnessAttr(0.0)
                d.CreateDampingAttr(2000.0)
                d.CreateMaxForceAttr(400.0)
        # 안정화: 자기 충돌 끄기(바퀴·차체·팔 충돌체가 처음부터 겹쳐 튕겨 나갔다), 솔버 반복 늘리기
        pa = PhysxSchema.PhysxArticulationAPI.Apply(root)
        pa.CreateEnabledSelfCollisionsAttr(False)
        pa.CreateSolverPositionIterationCountAttr(64)
        pa.CreateSolverVelocityIterationCountAttr(8)
        # 잠들지 않게 한다: 목표점에서 느린 회전(0.17 rad/s)으로 방향을 맞추다 거의 멈춘 순간 PhysX가 로봇을 재웠고, 이후 바퀴 속도
        # 목표(텐서 API)로는 깨어나지 않아 어떤 주행 명령에도 위치가 그대로 얼어붙었다(2026-12-03). 실제 로봇에는 없는 현상이다
        pa.CreateSleepThresholdAttr(0.0)
        pa.CreateStabilizationThresholdAttr(0.0)
        # 충돌 안정화: 로봇이 랙에 닿으면 팔 관절부터 값이 무한대로 튀어 시뮬레이션이 멈췄다(2026-12-03 두 번). 원인은
        # (1) 팔 구동에 토크 한계가 없어 충돌로 밀린 관절을 무한한 힘으로 되돌리려 했고, (2) 겹친 충돌체를 떼어 내는 속도에
        # 상한이 없었다. 실제 UR5e 토크 한계를 주고, 링크마다 침투 해소 속도를 1 m/s로 묶는다
        for p in Usd.PrimRange(rp):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                rb = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
                if args.max_depen > 0:
                    rb.CreateMaxDepenetrationVelocityAttr().Set(args.max_depen)
                if args.contact_log:                         # 접촉 보고는 재생 전에 켜야 한다
                    PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.0)
        for name, p in prims.items():
            if not p.IsA(UsdPhysics.RevoluteJoint):
                continue
            if name in GRIP_MIMIC:                          # 집게: 열린 자세(0)에서 시작
                d = UsdPhysics.DriveAPI.Apply(p, 'angular')
                driven = args.grip_mode == 'drive' or name == 'arm_0_gripper_finger_joint'
                d.CreateStiffnessAttr().Set(args.grip_stiffness if driven else 0.0)
                d.CreateDampingAttr().Set(args.grip_stiffness * 0.1 if driven else 0.0)
                d.CreateMaxForceAttr().Set(args.grip_torque if driven else 0.0)
                d.CreateTargetPositionAttr().Set(0.0)
            elif name.startswith('arm_0_') and name[6:] in ARM_J:   # 팔: 접은 자세에서 시작하고 강하게 붙잡는다(값은 도 단위)
                q = math.degrees(STOW[ARM_J.index(name[6:])])
                d = UsdPhysics.DriveAPI.Apply(p, 'angular')
                d.CreateStiffnessAttr().Set(2.0e4)
                d.CreateDampingAttr().Set(2.0e3)
                d.CreateMaxForceAttr().Set(ARM_TORQUE[ARM_J.index(name[6:])])
                d.CreateTargetPositionAttr().Set(q)
                st = p.GetAttribute('state:angular:physics:position')
                if st:
                    st.Set(q)
        # 집게 접촉 안정화: 빈 집게가 작업대에 닿자 집게 관절이 튀며 물리가 발산했다(2026-12-03). 링크가 10~30 g, 관성 5e-7 kg·m²
        # 수준으로 가볍고 mimic 구속까지 걸려 접촉 충격에 약하다. 물체에 닿는 손가락 끝(inner_finger, 패드 포함)만 충돌체를 남기고
        # 너클(바깥·안쪽)은 충돌을 끈다. 집게 링크 관성은 10배로 키운다(질량은 그대로). 시뮬레이션 안정용 근사다
        for p in Usd.PrimRange(rp):
            if not p.HasAPI(UsdPhysics.CollisionAPI):
                continue
            body = p
            while body and not body.HasAPI(UsdPhysics.RigidBodyAPI):
                body = body.GetParent()
            if body and 'gripper' in body.GetName() and 'knuckle' in body.GetName():
                UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
        for p in Usd.PrimRange(rp):
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and 'gripper' in p.GetName() and p.HasAPI(UsdPhysics.MassAPI):
                ia = UsdPhysics.MassAPI(p).GetDiagonalInertiaAttr()
                if ia and ia.Get() is not None:
                    ia.Set(Gf.Vec3f(*[v * 10.0 for v in ia.Get()]))

        # ── 라이다 2대(RTX). Hokuyo UST-10LX에 가깝게: 0.06~25 m, 10 Hz, 수평 ─────────────
        for i, (lx, ly, lz, lyaw) in LASERS.items():
            lidar = Lidar.create(path=f'{root.GetPath()}/lidar2d_{i}_laser', config='Example_Rotary_2D', tick_rate=10.0,
                                 translations=[[lx, ly, lz]], orientations=[[math.cos(lyaw / 2), 0, 0, math.sin(lyaw / 2)]],
                                 attributes={'omni:sensor:Core:scanRateBaseHz': 10.0, 'omni:sensor:Core:nearRangeM': 0.06,
                                             'omni:sensor:Core:farRangeM': 25.0})
            lp = stage.GetPrimAtPath(lidar.paths[0])
            for a in lp.GetAttributes():                    # 2D 라이다 기본 설정은 아래로 2도 기운다 → 수평으로
                if 'elevationDeg' in a.GetName():
                    v = a.Get()
                    if v is not None:
                        a.Set(type(v)([0.0] * len(v)) if hasattr(v, '__len__') else 0.0)
            rate = float(lp.GetAttribute('omni:sensor:Core:scanRateBaseHz').Get() or 10)
            s = LidarSensor(lidar, annotators=[])
            # 가제보·URDF의 hokuyo_ust와 같은 출력: 앞쪽 180도(-90~90도), 0.5도 간격 360점. 처음에는 360도·0.1도(3600점)로
            # 냈는데 한 건이 약 29 KB라 WSL로 넘어가며 절반쯤 사라졌고, 실제 장비와도 달랐다.
            # Isaac 쪽 원본은 scan_raw로 내고, 아래에서 시각을 바로잡아 scan으로 다시 낸다(--scan-lag)
            s.attach_writer('RtxLidarROS2PublishLaserScan', topicName=f'/{ns}/sensors/lidar2d_{i}/scan_raw',
                            frameId=f'lidar2d_{i}_laser', horizontalFov=180.0, horizontalResolution=0.5,
                            depthRange=[0.06, 25.0], rotationRate=rate, azimuthRange=[-90.0, 90.0])

        # ── 집게 카메라(USD 카메라는 -z를 보고 +y가 위라, 링크 축에 맞춰 돌려 단다) ──────────────
        # 카메라는 가제보 RealSense 설정과 같게: 320×240, 수평 화각 1.25 rad, 가까운 클립 0.1 m. 영상은 camera_2_link 원점에서
        # 그린다(box_detector가 가제보 영상을 그렇게 해석한다)
        self.W3 = W3
        if self.has_arm:
            _cam_m = Gf.Matrix3d(0, -1, 0, -1, 0, 0, 0, 0, -1)   # 행 = 카메라 x, y, z 축의 손목 좌표
            cam_geom = UsdGeom.Camera.Define(stage, W3.GetPath().AppendChild('camera_2_isaac'))
            _cx = UsdGeom.Xformable(cam_geom)
            _cx.AddTranslateOp().Set(Gf.Vec3d(*CAM_POS))
            _cx.AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Matrix4d(_cam_m, Gf.Vec3d(0)).ExtractRotation()).GetQuat()))
            _hap = 20.955
            cam_geom.CreateHorizontalApertureAttr(_hap)
            cam_geom.CreateVerticalApertureAttr(_hap * 240 / 320)
            cam_geom.CreateFocalLengthAttr((_hap / 2) / math.tan(1.25 / 2))
            cam_geom.CreateClippingRangeAttr(Gf.Vec2f(0.1, 100.0))

        # ── 오도메트리·관절 상태·TF(OmniGraph) ─────────────────────────────────────
        nodes = [('tick', 'omni.graph.action.OnPlaybackTick'), ('time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
                 ('odom', 'isaacsim.core.nodes.IsaacComputeOdometry'), ('pubOdom', 'isaacsim.ros2.bridge.ROS2PublishOdometry'),
                 ('pubJs', 'isaacsim.ros2.bridge.ROS2PublishJointState')]
        conns = [('tick.outputs:tick', 'odom.inputs:execIn'), ('tick.outputs:tick', 'pubJs.inputs:execIn'),
                 ('odom.outputs:execOut', 'pubOdom.inputs:execIn'),
                 ('time.outputs:simulationTime', 'pubOdom.inputs:timeStamp'),
                 ('time.outputs:simulationTime', 'pubJs.inputs:timeStamp'),
                 ('odom.outputs:position', 'pubOdom.inputs:position'),
                 ('odom.outputs:orientation', 'pubOdom.inputs:orientation'),
                 ('odom.outputs:linearVelocity', 'pubOdom.inputs:linearVelocity'),
                 ('odom.outputs:angularVelocity', 'pubOdom.inputs:angularVelocity')]
        values = [('odom.inputs:chassisPrim', [usdrt.Sdf.Path(str(root.GetPath()))]),
                  ('pubOdom.inputs:nodeNamespace', ns), ('pubOdom.inputs:topicName', 'platform/odom'),
                  ('pubOdom.inputs:odomFrameId', 'odom'), ('pubOdom.inputs:chassisFrameId', 'base_link'),
                  ('pubJs.inputs:nodeNamespace', ns), ('pubJs.inputs:topicName', 'platform/joint_states'),
                  ('pubJs.inputs:targetPrim', [usdrt.Sdf.Path(str(root.GetPath()))])]
        if not args.no_odom_tf:
            nodes.append(('pubTf', 'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'))
            conns += [('odom.outputs:execOut', 'pubTf.inputs:execIn'),
                      ('time.outputs:simulationTime', 'pubTf.inputs:timeStamp'),
                      ('odom.outputs:position', 'pubTf.inputs:translation'),
                      ('odom.outputs:orientation', 'pubTf.inputs:rotation')]
            values += [('pubTf.inputs:nodeNamespace', ns), ('pubTf.inputs:topicName', 'tf'),
                       ('pubTf.inputs:parentFrameId', 'odom'), ('pubTf.inputs:childFrameId', 'base_link')]
        og.Controller.edit({'graph_path': f'/World/ROSGraph_{ns}', 'evaluator_name': 'execution'},
                           {K.CREATE_NODES: nodes, K.CONNECT: conns, K.SET_VALUES: values})

        # ── ROS 노드: 주행 명령, 관절 목표, 라이다 시각 보정, 센서 발행 ─────────────────────────
        node = self.node = rclpy.create_node('isaac_platform', namespace=ns)
        self.cmd = {'v': 0.0, 'w': 0.0, 't': 0.0, 'n': 0}
        node.create_subscription(TwistStamped, 'cmd_vel', self.on_cmd, 10)
        self.truth_pub = node.create_publisher(PoseStamped, 'sim/ground_truth_pose', 10)
        # 팔·집게 관절 목표(isaac/joint_commands, sensor_msgs/JointState: 이름·위치(rad)·속도(rad/s, 있으면 앞먹임)).
        # WSL의 isaac/arm_bridge.py가 가제보·실제 로봇과 같은 이름의 제어기 Action(팔 궤적, 집게)을 받아 이 토픽으로 바꿔 보낸다.
        # 가제보에서 ros2_control 시뮬레이션 플러그인이 하던 일을 나눠 맡는 것이다. 집게는 finger_joint 값만 보면 된다
        self.jcmd = {'pos': {}, 'vel': {}, 'new': False, 'n': 0}
        if self.has_arm:
            node.create_subscription(JointState, 'isaac/joint_commands', self.on_joint_cmd, 10)
        # 라이다 시각 바로잡기: RTX 렌더링 파이프라인 지연만큼 스캔 시각을 앞당긴다(가제보·실제 장비는 드라이버가 제때 찍는다)
        for i in LASERS:
            node.create_subscription(LaserScan, f'sensors/lidar2d_{i}/scan_raw',
                                     self.restamp(node.create_publisher(LaserScan, f'sensors/lidar2d_{i}/scan',
                                                                        qos_profile_sensor_data)),
                                     qos_profile_sensor_data)
        if self.has_arm:
            # 색 영상은 OmniGraph 도우미로(관제·물체 인식용, 집기에는 쓰지 않는다). 깊이와 카메라 정보는 step()에서 직접 낸다:
            # 32FC1 깊이(320×240, 약 300 KB)는 Windows → WSL 사이에서 거의 다 사라졌다(2026-12-03). 실제 RealSense 드라이버 기본과
            # 같은 16UC1(mm, 약 150 KB)로 줄여 낸다. box_detector·tray_detector는 두 형식을 모두 받는다
            cam_rp = rep.create.render_product(str(cam_geom.GetPath()), (CAM_W, CAM_H))
            _crp = cam_rp.path if hasattr(cam_rp, 'path') else str(cam_rp)
            og.Controller.edit({'graph_path': f'/World/CamGraph_{ns}', 'evaluator_name': 'execution'},
                               {K.CREATE_NODES: [('tick', 'omni.graph.action.OnPlaybackTick'),
                                                 ('rgb', 'isaacsim.ros2.bridge.ROS2CameraHelper')],
                                K.CONNECT: [('tick.outputs:tick', 'rgb.inputs:execIn')],
                                K.SET_VALUES: [('rgb.inputs:renderProductPath', _crp), ('rgb.inputs:type', 'rgb'),
                                               ('rgb.inputs:topicName', 'sensors/camera_2/color/image'),
                                               ('rgb.inputs:frameId', 'camera_2_link'), ('rgb.inputs:nodeNamespace', ns),
                                               ('rgb.inputs:frameSkipCount', args.camera_skip)]})
            self.depth_annot = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
            self.depth_annot.attach([cam_rp])
            self.depth_pub = node.create_publisher(Image, 'sensors/camera_2/depth/image', qos_profile_sensor_data)
            self.info_pub = node.create_publisher(CameraInfo, 'sensors/camera_2/color/camera_info', qos_profile_sensor_data)
            self.grip_pub = node.create_publisher(LaserScan, 'sensors/grip_sensor/scan', qos_profile_sensor_data)
        if self.has_tray:
            self.beam_pubs = {i: node.create_publisher(LaserScan, f'sensors/load_beam_{i}/scan', qos_profile_sensor_data)
                              for i in LOAD_BEAMS}
        self.grip_last = {'r': float('inf'), 'hit': ''}
        self.beam_last = {}
        self.cam_n = 0
        self.good, self.recover = None, 0        # 마지막 정상 상태(위치, 자세, 관절)와 발산 복구 횟수
        self.yaw = {'t': 0.0, 'i': 0.0}
        self.v = self.w = 0.0
        self.stopped = False

    def log(self, *a):
        log(f'{self.ns}:', *a)

    def on_cmd(self, m):
        self.cmd.update(v=m.twist.linear.x, w=m.twist.angular.z, t=time.time(), n=self.cmd['n'] + 1)

    def on_joint_cmd(self, m):
        for i, n in enumerate(m.name):
            if i < len(m.position) and math.isfinite(m.position[i]):
                self.jcmd['pos'][n] = m.position[i]
                self.jcmd['vel'][n] = m.velocity[i] if i < len(m.velocity) and math.isfinite(m.velocity[i]) else 0.0
        self.jcmd['new'] = True
        self.jcmd['n'] += 1

    @staticmethod
    def restamp(pub):
        def cb(m):
            t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec - LAG_NS
            if t > 0:
                m.header.stamp.sec, m.header.stamp.nanosec = divmod(t, 1_000_000_000)
            pub.publish(m)
        return cb

    def start(self):
        """재생 직후: 관절 색인을 잡고, 팔을 접은 자세로·차체를 시작 자세로 되돌린다."""
        art = self.art = Articulation(str(self.root.GetPath()))
        names = self.names = list(art.dof_names)
        self.widx = [names.index(n) for n in names if n.endswith('wheel_joint')]
        self.left = [names.index(n) for n in names if n.endswith('wheel_joint') and 'left' in n]
        self.right = [names.index(n) for n in names if n.endswith('wheel_joint') and 'right' in n]
        self.nw = [i for i in range(len(names)) if i not in self.widx]
        pos0, _ = art.get_world_poses()
        pos0 = npa(pos0).copy()
        pos0[0, :2] = (self.X, self.Y)
        if self.has_arm:
            self.arm = [names.index(f'arm_0_{j}') for j in ARM_J]
            self.grip = [names.index(n) for n in GRIP_MIMIC]
            self.grip_mul = np.array([GRIP_MIMIC[n] for n in GRIP_MIMIC])
            # 팔은 USD에 펴진 자세(영점)로 들어 있다. 구동 목표만 주면 첫 순간 강한 구동이 팔을 접은 자세로 휘둘러, 그 반동에
            # 차체가 바닥에 박히고 명령 없이 1.2 m 밀려났다(AMCL 초기 위치 오차 0.9 m의 원인). 재생 직후 관절을 접은 자세로
            # 순간 이동시키고 차체도 시작 자세로 되돌린다
            art.set_dof_position_targets(np.array([STOW]), dof_indices=self.arm)
            art.set_dof_positions(np.array([STOW]), dof_indices=self.arm)
            self.w3_prim = RigidPrim(str(self.W3.GetPath()))
        art.set_dof_velocities(np.zeros((1, len(names))))
        art.set_world_poses(pos0, np.array([[math.cos(self.YAW / 2), 0.0, 0.0, math.sin(self.YAW / 2)]]))
        art.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
        # 질량 합계(USD MassAPI 기준, 로봇 몸체 좌표). 회전 중심이 한쪽으로 쏠리는지 볼 때 쓴다
        _xc = UsdGeom.XformCache(Usd.TimeCode.Default())
        _inv = _xc.GetLocalToWorldTransform(self.base if self.base else self.root).GetInverse()
        tot, mc = 0.0, np.zeros(3)
        for p in Usd.PrimRange(self.rp):
            if not p.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            ma = UsdPhysics.MassAPI(p)
            m = ma.GetMassAttr().Get() if ma and ma.GetMassAttr() else None
            c = ma.GetCenterOfMassAttr().Get() if ma and ma.GetCenterOfMassAttr() else None
            cw = _xc.GetLocalToWorldTransform(p).Transform(Gf.Vec3d(c) if c is not None else Gf.Vec3d(0, 0, 0))
            if m:
                tot += m
                mc += m * np.array(_inv.Transform(cw))
        self.log(f'관절 {len(names)}개, 바퀴 왼 {self.left} 오 {self.right}, 시작 ({self.X}, {self.Y}, {self.YAW:.3f}), '
                 f'질량 {tot:.1f} kg, 무게중심(몸체) {np.round(mc / max(tot, 1e-6), 3).tolist()}')

    def pose(self):
        pos, ori = self.art.get_world_poses()
        return npa(pos)[0], npa(ori)[0]                     # 위치, (w, x, y, z)

    def ray(self, org, dirv, max_d=1.0):
        hit = sq.raycast_closest(carb.Float3(*[float(v) for v in org]), carb.Float3(*[float(v) for v in dirv]), max_d)
        return (float(hit['distance']), hit.get('collision', '')) if hit.get('hit') else (float('inf'), '')

    def scan_msg(self, frame, r, max_d=1.0):
        sc = LaserScan()
        sc.header.frame_id = frame
        stamp_of(sc.header, clk, self.node)
        sc.angle_min = sc.angle_max = 0.0
        sc.range_min, sc.range_max = 0.01, max_d
        sc.ranges = [r]
        return sc

    def step(self, frames, sim_t):
        art, cmd = self.art, self.cmd
        v, w = (cmd['v'], cmd['w']) if time.time() - cmd['t'] < 0.5 else (0.0, 0.0)   # 0.5초 끊기면 멈춤(twist_mux와 같다)
        self.v, self.w = v, w
        w_drive = w
        if YAW_KP or YAW_KI:                                 # 회전 속도 보정(--yaw-pi): 실제 차체 회전 속도를 명령에 맞춘다
            _, ang = art.get_velocities()
            wz = float(npa(ang)[0, 2])
            dt_y = min(max(sim_t - self.yaw['t'], 0.0), 0.1)
            self.yaw['t'] = sim_t
            if np.isfinite(wz) and (abs(v) > 1e-3 or abs(w) > 1e-3):
                err = w - wz
                self.yaw['i'] = float(np.clip(self.yaw['i'] + err * dt_y, -0.5, 0.5))
                w_drive = w + YAW_KP * err + YAW_KI * self.yaw['i']
            else:
                self.yaw['i'] = 0.0
        wl = (v - w_drive * WHEEL_SEP / 2) / WHEEL_R
        wr = (v + w_drive * WHEEL_SEP / 2) / WHEEL_R
        art.set_dof_velocity_targets(np.array([[wl] * len(self.left) + [wr] * len(self.right)]),   # rad/s(텐서 API)
                                     dof_indices=self.left + self.right)
        if not self.has_arm:
            return
        jc = self.jcmd
        if args.grip_test and sim_t > 0:                     # 진단: 5초 닫기, 10초 열기, 15초 다시 닫기(렌더용)
            for t_on, g in ((5.0, 0.6), (10.0, 0.0), (15.0, 0.6)):
                if sim_t >= t_on and jc.get('gt', -1) < t_on:
                    jc['gt'] = t_on
                    jc['pos']['arm_0_gripper_finger_joint'], jc['new'] = g, True
                    self.log(f'집게 시험: {g} 명령')
        if jc['new']:                                        # 팔·집게 목표(isaac/joint_commands)
            jc['new'] = False
            P, V = jc['pos'], jc['vel']
            an = [f'arm_0_{j}' for j in ARM_J]
            if all(n in P for n in an):
                art.set_dof_position_targets(np.array([[P[n] for n in an]]), dof_indices=self.arm)
                art.set_dof_velocity_targets(np.array([[V[n] for n in an]]), dof_indices=self.arm)   # 앞먹임
            if 'arm_0_gripper_finger_joint' in P:
                g = float(np.clip(P['arm_0_gripper_finger_joint'], 0.0, GRIP_MAX))
                if args.grip_mode == 'drive':
                    art.set_dof_position_targets(np.array([g * self.grip_mul]), dof_indices=self.grip)
                else:                                        # 나머지 다섯 관절은 USD의 mimic이 따라오게 한다
                    art.set_dof_position_targets(np.array([[g]]), dof_indices=self.grip[:1])

    def sense(self, frames):
        """프레임이 진행된 뒤의 센서 발행과 발산 감시."""
        if self.has_arm and frames % (args.camera_skip + 1) == 1:     # 집게 카메라 깊이·보정값(약 5 Hz)
            d = self.depth_annot.get_data()
            d = np.asarray(d.get('data', d) if isinstance(d, dict) else d, dtype=np.float32)
            if d.size == CAM_W * CAM_H:
                d = d.reshape(CAM_H, CAM_W)
                mm = np.where(np.isfinite(d) & (d > 0) & (d < 65.0), d * 1000.0, 0.0).astype(np.uint16)
                im = Image(height=CAM_H, width=CAM_W, encoding='16UC1', is_bigendian=0, step=CAM_W * 2, data=mm.tobytes())
                stamp_of(im.header, clk, self.node)
                im.header.frame_id = 'camera_2_link'
                self.depth_pub.publish(im)
                ci = CameraInfo(height=CAM_H, width=CAM_W, distortion_model='plumb_bob', d=[0.0] * 5,
                                k=[CAM_F, 0.0, CAM_W / 2, 0.0, CAM_F, CAM_H / 2, 0.0, 0.0, 1.0],
                                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                                p=[CAM_F, 0.0, CAM_W / 2, 0.0, 0.0, CAM_F, CAM_H / 2, 0.0, 0.0, 0.0, 1.0, 0.0])
                ci.header = im.header
                self.info_pub.publish(ci)
                self.cam_n += 1
        if self.has_arm and frames % 6 == 3:                 # 손바닥 물체 감지(약 10 Hz): 손목 자세에서 광선 하나를 쏜다
            wp, wq = self.w3_prim.get_world_poses()
            Rw = quat_to_R(npa(wq)[0])                       # 열 = 손목 축
            r, hit = self.ray(npa(wp)[0] + Rw @ np.array(GRIP_POS), Rw[:, 2])
            self.grip_pub.publish(self.scan_msg('grip_sensor_link', r))
            self.grip_last = {'r': r, 'hit': hit}
        if self.has_tray and frames % 12 == 5:               # 적재함 칸별 광선(약 5 Hz, 가제보 update_rate 5)
            p, o = self.pose()
            R = quat_to_R(o)
            for i, off in LOAD_BEAMS.items():
                r, hit = self.ray(p + R @ np.array(off), -R[:, 1])
                self.beam_pubs[i].publish(self.scan_msg(f'load_beam_{i}_link', r))
                self.beam_last[i] = (r, hit)
        if frames % 6 == 0:                                  # 실제 자세(약 10 Hz, 평가용)와 발산 감시
            p, o = self.pose()
            q_all = npa(self.art.get_dof_positions())[0]
            # 값이 NaN이 아니어도 수백 m로 튀면 발산이다(집게 발산 때 위치가 500 m, 관절이 수십만 rad로 "유한하게" 튀어
            # 그 상태를 정상으로 기억했다). 위치는 창고 안, 바퀴 말고 관절은 ±10 rad 안이어야 정상으로 본다
            nw = self.nw
            if (np.all(np.isfinite(p)) and np.all(np.isfinite(o)) and np.all(np.isfinite(q_all))
                    and np.all(np.abs(p[:2]) < 200) and -1 < p[2] < 3 and np.all(np.abs(q_all[nw]) < 10)):
                if frames % 60 == 0:                         # 0.5초마다 정상 상태를 기억해 둔다
                    self.good = (p.copy(), o.copy(), q_all.copy())
            else:
                # 물리 발산 안전장치: 값이 무한대·NaN이 되면 마지막 정상 상태로 되돌리고 멈춘다. 숨기지 않고 매번 기록한다
                # (평가 기록에서 이 줄이 보이면 그 주행은 실패로 본다)
                self.recover += 1
                bad = [self.names[i] for i in nw if not (np.isfinite(q_all[i]) and abs(q_all[i]) < 10)]
                self.log(f'물리 발산 감지 {self.recover}회(위치 {np.round(p, 2).tolist()}, 튄 관절 {bad[:4]}) → 마지막 정상 자세 '
                         f'{np.round(self.good[0], 2).tolist() if self.good else None}로 되돌림')
                if self.good is None:
                    self.stopped = True
                    return
                art = self.art
                art.set_world_poses(np.array([self.good[0]]), np.array([self.good[1]]))
                art.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
                art.set_dof_positions(np.array([self.good[2]]))
                art.set_dof_velocities(np.zeros((1, len(self.names))))
                self.cmd['t'] = 0.0                          # 이어지는 명령이 올 때까지 멈춘다
                return
            m = PoseStamped()
            m.header.frame_id = 'map'
            stamp_of(m.header, clk, self.node)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(p[0]), float(p[1]), float(p[2])
            m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = (float(v) for v in o)
            self.truth_pub.publish(m)
            if args.stop_on_sink and sim_elapsed() > 5.0 and p[2] < 0.05:   # 진단: 차체가 내려앉은 순간 멈추고 렌더
                self.log(f'차체 내려앉음 감지: 위치 {np.round(p, 3).tolist()}, 자세 {np.round(o, 3).tolist()} → 멈춤')
                self.stopped = True

    def status(self):
        p, _ = self.pose()
        q = npa(self.art.get_dof_positions())[0]
        s = f'위치 ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) cmd_vel {self.cmd["n"]}건 v={self.v:.2f} w={self.w:.2f}'
        if self.has_arm:
            tg = npa(self.art.get_dof_position_targets())[0]
            s += (f' 팔 {np.round(q[self.arm], 2).tolist()} 깊이 {self.cam_n}장 손바닥 {self.grip_last["r"]:.3f} '
                  f'{self.grip_last["hit"].rsplit("/", 1)[-1]} 집게 {np.round(q[self.grip], 3).tolist()} '
                  f'목표 {np.round(tg[self.grip], 3).tolist()} 관절 명령 {self.jcmd["n"]}건')
        if self.has_tray:
            s += ' 적재 광선 ' + ' '.join(f'{i}:{r:.3f}{"(" + h.rsplit("/", 1)[-1] + ")" if h else ""}'
                                         for i, (r, h) in sorted(self.beam_last.items()))
        if self.recover:
            s += f' 발산 복구 {self.recover}회'
        return s


# 바닥 마찰: 4륜 스키드 스티어는 돌 때 바퀴가 옆으로 미끄러져야 한다. 창고 빌드의 바닥 재질(정지 0.9)로는 회전 명령에
# 차체가 비틀리며 뒤·옆으로 밀렸다(전진 0.2 + 회전 0.3 명령에 실제 회전 0.13 rad/s, 뒤로 밀림)
gm = stage.GetPrimAtPath('/World/Looks/ground_physics')
if gm and args.ground_friction > 0:
    m_ = UsdPhysics.MaterialAPI(gm)
    m_.GetStaticFrictionAttr().Set(args.ground_friction)
    m_.GetDynamicFrictionAttr().Set(args.ground_friction * .9)
    PhysxSchema.PhysxMaterialAPI.Apply(gm).CreateFrictionCombineModeAttr().Set('min')   # 바퀴 재질과 섞지 않고 작은 쪽
    log('바닥 마찰', args.ground_friction)
for p in Usd.PrimRange(stage.GetPseudoRoot()):
    if p.IsA(UsdPhysics.Scene):
        PhysxSchema.PhysxSceneAPI.Apply(p).CreateTimeStepsPerSecondAttr(120)
        log('물리 장면', p.GetPath(), '120 Hz')

robots = [Robot(ns, usd, pose) for ns, usd, pose in SPECS]


# ── 상자: 가제보 입고 상자와 같은 크기·질량·마찰(1.0). 집게 손가락과 마찰을 더 큰 쪽으로 섞는다 ──────────
def make_box(path, x, y, z, color=(0.85, 0.45, 0.15)):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    bxf = UsdGeom.Xformable(cube)
    bxf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    bxf.AddScaleOp().Set(Gf.Vec3f(BOX_SIZE, BOX_SIZE, BOX_SIZE))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(BOX_MASS)
    mat = UsdShade.Material.Get(stage, '/World/Looks/box_physics')
    if not mat:
        mat = UsdShade.Material.Define(stage, '/World/Looks/box_physics')
        pm_ = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm_.CreateStaticFrictionAttr(1.0)
        pm_.CreateDynamicFrictionAttr(1.0)
        PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim()).CreateFrictionCombineModeAttr().Set('max')
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat, UsdShade.Tokens.weakerThanDescendants, 'physics')
    return path


box_path = None
if args.box:
    bx, by, bz = (float(v) for v in args.box.split(','))
    box_path = make_box('/World/box_0', bx, by, bz)
    log('상자', (bx, by, bz))
COLORS = [(0.85, 0.45, 0.15), (0.75, 0.6, 0.35), (0.3, 0.5, 0.8), (0.6, 0.25, 0.25), (0.35, 0.6, 0.35)]
feed_paths = [make_box(f'/World/feed/box_{i:02d}', PARK[0], PARK[1] + 0.4 * i, BOX_SIZE / 2 + 0.002, COLORS[i % len(COLORS)])
              for i in range(args.feeder)]
if feed_paths:
    log(f'입고 상자 {len(feed_paths)}개를 ({PARK[0]}, {PARK[1]}) 부근에 세워 둠')

# ── 시계(OmniGraph)와 공용 노드 ─────────────────────────────────────────
og.Controller.edit({'graph_path': '/World/ClockGraph', 'evaluator_name': 'execution'},
                   {K.CREATE_NODES: [('tick', 'omni.graph.action.OnPlaybackTick'),
                                     ('time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
                                     ('clock', 'isaacsim.ros2.bridge.ROS2PublishClock')],
                    K.CONNECT: [('tick.outputs:tick', 'clock.inputs:execIn'),
                                ('time.outputs:simulationTime', 'clock.inputs:timeStamp')],
                    K.SET_VALUES: [('clock.inputs:topicName', '/clock')]})
log('odom TF', '안 냄(EKF가 냄)' if args.no_odom_tf else '냄')
world = rclpy.create_node('isaac_world')
# 시뮬레이션 시각은 OmniGraph가 내는 /clock에서 읽는다(이 실행 방식에서는 omni.timeline 시각이 0에 머문다)
world.create_subscription(Clock, '/clock', lambda m: clk.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
feed = {'free': list(range(len(feed_paths))), 'placed': {}, 'req': []}   # 놓은 상자: 이름 → 색인


def on_spawn(m):
    feed['req'].append(m)


if feed_paths:
    world.create_subscription(PoseStamped, '/isaac/spawn_box', on_spawn, 10)
    boxes_pub = world.create_publisher(String, '/isaac/boxes', 10)

SimulationManager.setup_simulation(dt=1.0 / 120.0, device='cpu')
app_utils.play()
app.update()
sq = get_physx_scene_query_interface()
for r in robots:
    r.start()
box_prim = RigidPrim(box_path) if box_path else None
feed_prims = [RigidPrim(p) for p in feed_paths]
contact_n = {}                                               # 진단(--contact-log): 링크별 바닥 접촉 수직 충격량 합
if args.contact_log:
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools

    def _on_contact(headers, data):
        for h in headers:
            a0 = str(PhysicsSchemaTools.intToSdfPath(h.actor0))
            a1 = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            link = a0 if a0.startswith('/World/robot_') else a1
            other = a1 if link == a0 else a0
            imp = sum(abs(data[i].impulse[2]) for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
            k = (link.rsplit('/', 1)[-1], other.rsplit('/', 1)[-1])
            contact_n[k] = contact_n.get(k, 0.0) + imp

    _contact_sub = get_physx_simulation_interface().subscribe_contact_report_events(_on_contact)


def handle_feeder():
    """상자 놓기 요청을 처리하고(창고 밖에 세워 둔 상자를 요청 자세로 옮김), 놓은 상자 위치를 낸다."""
    while feed['req']:
        m = feed['req'].pop(0)
        name = m.header.frame_id
        if name in feed['placed'] or not feed['free']:
            log(f'입고: {name} 놓기 거절({"이미 놓음" if name in feed["placed"] else "남은 상자 없음"})')
            continue
        k = feed['free'].pop(0)
        q = m.pose.orientation
        feed_prims[k].set_world_poses(np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z]]),
                                      np.array([[q.w if (q.w or q.x or q.y or q.z) else 1.0, q.x, q.y, q.z]]))
        feed_prims[k].set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
        feed['placed'][name] = k
        log(f'입고: {name} → ({m.pose.position.x:.2f}, {m.pose.position.y:.2f}, {m.pose.position.z:.2f})')


def publish_boxes():
    out = {}
    for name, k in feed['placed'].items():
        pos, ori = feed_prims[k].get_world_poses()
        p, o = npa(pos)[0], npa(ori)[0]
        out[name] = [round(float(v), 4) for v in p] + [round(float(2 * math.atan2(o[3], o[0])), 4)]
    boxes_pub.publish(String(data=json.dumps({'t': clk.get('t', 0.0), 'boxes': out})))


t0, frames, nxt = time.time(), 0, time.time() + 1
sim0 = None


def sim_elapsed():
    return clk['t'] - sim0 if sim0 is not None and 't' in clk else 0.0


log('로봇', [(r.ns, '조작' if r.has_arm else ('운송' if r.has_tray else '차체')) for r in robots])
nodes_all = [world] + [r.node for r in robots]
while time.time() - t0 < args.duration and app.is_running():
    if sim0 is None and 't' in clk:
        sim0, t0 = clk['t'], time.time()     # 첫 /clock을 받은 순간을 시작점으로 삼는다
    if not args.no_realtime and sim0 is not None:            # 시뮬레이션 시계가 실제 시간보다 앞서면 기다린다
        ahead = sim_elapsed() - (time.time() - t0)
        if ahead > 0:
            time.sleep(min(ahead, 0.1))
    st = sim_elapsed()
    for r in robots:
        r.step(frames, st)
    if feed_paths:
        handle_feeder()
    app.update()
    for _ in range(8):      # 시계(약 60 Hz)·주행 명령·스캔을 밀리지 않게 한 프레임에 여러 건 처리한다
        for n in nodes_all:
            rclpy.spin_once(n, timeout_sec=0.0)
    frames += 1
    for r in robots:
        r.sense(frames)
    if feed_paths and frames % 30 == 7:                      # 놓은 상자 위치(약 2 Hz)
        publish_boxes()
    if any(r.stopped for r in robots):
        break
    if time.time() >= nxt:
        head = f'벽 {time.time() - t0:5.1f}s 시뮬 {sim_elapsed():5.1f}s 프레임 {frames}'
        if box_prim:
            head += f' 상자 {np.round(npa(box_prim.get_world_poses()[0])[0], 3).tolist()}'
        if feed['placed']:
            head += f' 입고 상자 {len(feed["placed"])}개'
        log(head)
        for r in robots:
            r.log(r.status())
        if args.contact_log and contact_n:
            log('접촉 충격량 ' + ', '.join(f'{a}↔{b} {imp:.0f}' for (a, b), imp in sorted(contact_n.items())))
            contact_n.clear()
        nxt += 1 if time.time() - t0 < 10 or args.grip_test else 5

if args.render:
    r0 = robots[0]
    p, _ = r0.pose()
    p = [float(v) for v in p] if np.all(np.isfinite(p)) else [r0.X, r0.Y, 0.0]
    if args.render_close and r0.has_arm:                     # 손목 끝(wrist_3) 실제 위치를 보고 비스듬히 가까이서 찍는다
        g = [float(x) for x in npa(r0.w3_prim.get_world_poses()[0])[0]]
        log('손목 끝 위치', np.round(g, 3).tolist())
        cam = rep.create.camera(position=(g[0] + 0.45, g[1] - 0.45, g[2] + 0.25), look_at=(g[0], g[1], g[2] - 0.1),
                                focal_length=24.0)
    else:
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
