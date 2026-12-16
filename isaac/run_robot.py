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
ap.add_argument('--wheel-collider', choices=('sphere', 'exact', 'cylinder'), default='sphere',
                help='바퀴 충돌체: sphere(같은 반지름의 구, 기본. 다른 로봇과는 충돌하지 않게 거른다), exact(URDF 원통을 PhysX 실제 원통으로), '
                     'cylinder(URDF 원통의 볼록 다면체 근사)')
ap.add_argument('--wheel-sep-mult', type=float, default=1.875,
                help='바퀴 간격 배율(명령 회전 → 바퀴 속도). 실제 Husky 1.875')
ap.add_argument('--hold-gain', type=float, default=5.0,
                help='정지 유지 이득(1/s): 멈춤 명령일 때 바퀴 각도 오차 1 rad당 되돌리는 속도(rad/s). 0이면 끔')
ap.add_argument('--keep-chassis-com', action='store_true',
                help='차체 질량(inertial_link)의 옆 치우침을 URDF 그대로 둔다. 기본은 옆 치우침(y)만 0으로 옮긴다')
ap.add_argument('--assist', default='50,60,400,300',
                help='주행 보조 "kv,kw,최대 힘 N,최대 회전력 Nm"("0,0,0,0"이면 끔). 주행 명령이 있을 때 차체(base_link)에 '
                     '(명령 - 실제) 속도에 비례하는 전진 힘·회전력을 물리 걸음마다 준다. 기본값에서 원호 주행이 명령의 90%% 이상을 '
                     '따라갔다(보조 끔: 전진 28~33%%, 2026-12-03)')
ap.add_argument('--yaw-pi', default='1.0,3.0',
                help='회전 속도 보정 비례·적분 이득("kp,ki", "0,0"이면 끔)')
ap.add_argument('--no-imu', action='store_true', help='IMU(sensors/imu_0/data)를 내지 않는다')
ap.add_argument('--lin-pi', default='0,0',
                help='전진 속도 보정 비례·적분 이득("kp,ki", 기본 "0,0" 끔). 차체 질량 중심 옆 치우침을 없앤 뒤로는 쓰지 않는다'
                     '(켜면 회전 주행 중 바퀴가 명령의 4배까지 헛돌았다, 2026-12-03). 예전 값 "1.0,2.0"')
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
                help='상자 하나를 놓는다: "x,y,z[,yaw도]"(월드 = 지도 좌표, 상자 중심). 한 변 0.10 m, 0.3 kg(가제보 입고 상자와 같다). '
                     'yaw를 주면 상자를 세로축으로 그만큼 돌려 놓는다')
ap.add_argument('--feeder', type=int, default=0,
                help='입고 장치용 상자 수. 창고 밖에 세워 두었다가 /isaac/spawn_box 요청마다 하나씩 옮겨 놓는다')
ap.add_argument('--keep-viewport', action='store_true',
                help='창 없이 돌 때도 기본 뷰포트(1280×720)를 매 프레임 그린다. 기본은 창이 없으면 뷰포트 갱신을 끈다'
                     '(센서 카메라·라이다는 각자의 렌더 결과를 써서 영향이 없다)')
ap.add_argument('--lidar', choices=('rtx', 'physx'), default='rtx',
                help='2D 라이다 방식. rtx: RTX 렌더 라이다. physx: 물리 충돌 형상에 광선 360개를 쏘는 레이캐스트 센서'
                     '(같은 토픽·프레임·화각·간격, 렌더를 쓰지 않아 가볍다)')
ap.add_argument('--profile', action='store_true',
                help='주 반복의 구간별 시간(로봇 단계, 앱 갱신=물리·렌더, ROS 처리, 센서)을 기록마다 낸다(배속 진단용)')
ap.add_argument('--camera-skip', type=int, default=11,
                help='집게 카메라를 이 프레임 수만큼 건너뛰고 낸다(약 60 Hz 렌더 → 11이면 약 5 Hz, 가제보 update_rate 5)')
ap.add_argument('--frame-hz', type=float, default=60.0,
                help='주 반복(렌더·센서·ROS 발행·로봇 제어) 주기. 물리는 이와 상관없이 120 Hz. 30이면 한 반복이 1/30 s를 진행해 '
                     '물리 말고 프레임마다 드는 일이 시뮬레이션 1초당 절반이 된다(배속 시험용). 센서 주기는 프레임 수로 맞춰 그대로 둔다')
ap.add_argument('--no-odom-tf', action='store_true',
                help='odom → base_link TF를 내지 않는다(실제 로봇처럼 WSL의 EKF가 낸다. Nav2와 함께 쓸 때)')
ap.add_argument('--gui', action='store_true',
                help='Isaac 창을 띄워 장면을 직접 본다(기본은 창 없이 돈다). 화면을 그리는 만큼 시뮬레이션이 느려진다')
ap.add_argument('--show-colliders', action='store_true',
                help='--gui 창에 충돌 형상을 모두 겹쳐 그린다(바퀴 구·차체 상자 등). 물리 화면 확장(omni.physx.ui)을 켠다')
# 메인 스레드 부담 줄이기(Isaac Sim 성능 안내서 6.1, 배속 진단용). 기본은 모두 꺼짐
ap.add_argument('--async-render', action='store_true',
                help='렌더링을 시뮬레이션과 다른 스레드에서 겹쳐 돈다(안내서 "Runtime Asynchronous Rendering"). '
                     '카메라 영상이 한 프레임 늦을 수 있다')
ap.add_argument('--minimal-render', action='store_true',
                help='RTX - Minimal 렌더러(조명·반사 등을 줄인 가벼운 렌더). 집게 카메라 영상의 질이 떨어질 수 있다')
ap.add_argument('--physx-threads', type=int, default=0,
                help='PhysX 작업 스레드 수. 0(기본)이면 메인 스레드에서 바로 푼다. 물체가 적은 이 장면에서는 작업을 나눠 '
                     '주고받는 비용이 더 커서 0이 Kit 기본(8)보다 프레임당 약 2 ms 빨랐다(4대, 2026-12-03)')
ap.add_argument('--ros-mode', choices=('loop', 'thread'), default='thread',
                help='ROS 메시지 처리 방식. loop: 주 반복이 프레임마다 노드별 spin_once(8회×노드 수, 4대에서 약 6 ms). '
                     'thread(기본): 노드를 실행기 하나로 묶어 별도 스레드에서 처리하고, 시뮬레이션 시각은 /clock을 받지 않고 '
                     '직접 읽는다(4대 단독 배속 0.58 → 0.80, 2대 운송 0.56 → 0.77, 2026-12-03)')
ap.add_argument('--physics-out', choices=('usd', 'fabric'), default='usd',
                help='물리 결과(위치·속도)를 쓰는 곳. usd(기본): 물리 단계마다 USD에 다시 쓴다(Python 단독 실행의 기본 앱 설정). '
                     'fabric: omni.physx.fabric을 켜고 USD 쓰기를 끈다(Isaac의 Fabric 앱 설정·Isaac Lab의 기본, 메인 스레드 일을 줄이는 시험)')
ap.add_argument('--ros-pub-every', type=int, default=1,
                help='OmniGraph ROS 발행(로봇별 오도메트리·관절 상태·TF, /clock)을 이 프레임 수마다 한 번(Simulation Gate). '
                     '2면 60 Hz → 30 Hz. 물리·주행 제어 주기는 그대로(메인 스레드 일과 WSL 노드가 깨어나는 횟수를 줄이는 시험)')
ap.add_argument('--robot-domains', default='',
                help='로봇별 ROS 도메인(로봇 순서대로 쉼표로, 예: 81,82,83,84). 주면 그 로봇의 센서·명령·/clock을 그 도메인으로 내고 '
                     '받는다. 공용(/clock, /isaac/*)은 기본 도메인에도 낸다. 빈 값(기본)이면 모두 한 도메인. thread 방식에서만 '
                     '(docs/robot-domains-plan.md 1단계)')
ap.add_argument('--kit-arg', action='append', default=[],
                help='Kit 설정을 그대로 넘긴다(예: --kit-arg=--/app/asyncRendering=true). 여러 번 쓸 수 있다')
args = ap.parse_args()
FS = 60.0 / args.frame_hz                                   # 60 Hz 기준으로 한 프레임이 몇 배 긴지


def every(n):                                               # 60 Hz 기준 n 프레임마다 → 지금 주기의 프레임 수
    return max(1, round(n / FS))


args.camera_skip = every(args.camera_skip + 1) - 1          # 집게 카메라 주기(약 5 Hz)를 그대로

# 배치 파일의 home(가제보 sim_fleet.sh와 같은 시작 자세). run_robot.bat이 저장소의 배치 파일을 옆에 복사해 둔다
HOME = {'robot_1': (-5.5, -1.6, math.pi), 'robot_2': (-5.5, -3.3, math.pi),
        'robot_3': (-5.5, 3.3, math.pi), 'robot_4': (-5.5, 1.6, math.pi)}
_layout = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'layout.yaml')
if os.path.exists(_layout):
    try:
        import yaml
        for t in yaml.safe_load(open(_layout, encoding='utf-8'))['teams'].values():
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

_kit = ['--/exts/isaacsim.ros2.bridge/ros_distro=jazzy']
if args.async_render:
    _kit += ['--/app/asyncRendering=true', '--/app/asyncRenderingLowLatency=true',
             '--/app/omni.usd/asyncHandshake=true', '--/omni/replicator/asyncRendering=true']
if args.physx_threads is not None:
    _kit.append(f'--/persistent/physics/numThreads={args.physx_threads}')
_kit += args.kit_arg
_cfg = {'headless': not args.gui, 'width': 1280, 'height': 720, 'extra_args': _kit}
if args.minimal_render:
    _cfg['renderer'] = 'MinimalRendering'
app = SimulationApp(_cfg)
print('[robot] Kit 설정', ' '.join(_kit[1:]) or '기본', '/ 렌더러', _cfg.get('renderer', '기본'), flush=True)
import isaacsim.core.experimental.utils.app as app_utils  # noqa: E402

app_utils.enable_extension('isaacsim.ros2.bridge')
if args.physics_out == 'fabric':
    import carb  # noqa: E402
    app_utils.enable_extension('omni.physx.fabric')
    _s = carb.settings.get_settings()
    _s.set_bool('/physics/updateToUsd', False)
    _s.set_bool('/physics/updateVelocitiesToUsd', False)
    _s.set_bool('/physics/fabricEnabled', True)
    print('[robot] 물리 결과를 Fabric으로(USD 쓰기 끔)', flush=True)
if args.gui and args.show_colliders:
    # 파이썬 단독 실행에서는 물리 화면 확장이 꺼져 있어 화면 메뉴로 충돌 형상을 켤 수 없다. 확장을 켜고 '모두 표시'(2)로 둔다
    import carb  # noqa: E402
    app_utils.enable_extension('omni.physx.ui')
    carb.settings.get_settings().set_int('/persistent/physics/visualizationDisplayColliders', 2)
app.update()
import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.graph.core as og  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
import rclpy  # noqa: E402
import usdrt  # noqa: E402
import warp as wp  # noqa: E402
from omni.physx import get_physx_interface  # noqa: E402
from geometry_msgs.msg import PoseStamped, TwistStamped  # noqa: E402
from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402
from isaacsim.core.simulation_manager import SimulationManager  # noqa: E402
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor  # noqa: E402
if args.lidar == 'physx':
    app_utils.enable_extension('isaacsim.sensors.experimental.physics')
    from isaacsim.sensors.experimental.physics import Raycast, RaycastSensor  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan  # noqa: E402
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
LIDAR_N, LIDAR_MIN = 361, -math.pi / 2                       # --lidar physx: -90~90도를 0.5도 간격으로(양 끝 포함)
LIDAR_INC = math.pi / (LIDAR_N - 1)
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
if args.frame_hz != 60.0:                                   # 렌더 결과물(카메라)을 만들기 전에 정해야 한다(Fabric 주기)
    from isaacsim.core.rendering_manager import RenderingManager
    RenderingManager.set_dt(1.0 / args.frame_hz)
    print(f'[robot] 주 반복 {args.frame_hz:g} Hz(물리 120 Hz)', flush=True)
stage = omni.usd.get_context().get_stage()
K = og.Controller.Keys


def gate_tick(nodes, conns, values):
    """--ros-pub-every N이면 그래프의 매 프레임 신호(tick)를 Simulation Gate로 N프레임마다 한 번만 넘긴다."""
    if args.ros_pub_every <= 1:
        return
    nodes.append(('gate', 'isaacsim.core.nodes.IsaacSimulationGate'))
    conns[:] = [('gate.outputs:execOut', b) if a == 'tick.outputs:tick' else (a, b) for a, b in conns]
    conns.append(('tick.outputs:tick', 'gate.inputs:execIn'))
    values.append(('gate.inputs:step', args.ros_pub_every))
rclpy.init()
# 로봇별 도메인(--robot-domains): 로봇 이름 → 도메인, 도메인 → rclpy 컨텍스트
ROBOT_DOM = {}
if args.robot_domains:
    if args.ros_mode != 'thread':
        raise SystemExit('[robot] --robot-domains는 --ros-mode thread에서만 쓴다')
    _doms = [int(v) for v in args.robot_domains.split(',')]
    ROBOT_DOM = {ns: _doms[i] for i, (ns, _, _) in enumerate(SPECS) if i < len(_doms)}
_CTX = {}


def ros_ctx(dom):
    """도메인의 rclpy 컨텍스트(없으면 만든다). None이면 기본 컨텍스트."""
    if dom is None:
        return None
    if dom not in _CTX:
        c = rclpy.Context()
        rclpy.init(context=c, domain_id=dom)
        _CTX[dom] = c
    return _CTX[dom]


def graph_ctx(nodes, conns, values, dom, targets):
    """OmniGraph ROS 노드(targets)를 그 도메인의 ROS2Context에 잇는다. dom이 None이면 그대로(기본 도메인)."""
    if dom is None:
        return
    nodes.append(('ctx', 'isaacsim.ros2.bridge.ROS2Context'))
    values += [('ctx.inputs:domain_id', dom), ('ctx.inputs:useDomainIDEnvVar', False)]
    conns += [('ctx.outputs:context', f'{t}.inputs:context') for t in targets]
LAG_NS = int(args.scan_lag * 1e9)
YAW_KP, YAW_KI = (float(x) for x in args.yaw_pi.split(','))
HOLD_K = args.hold_gain
LIN_KP, LIN_KI = (float(x) for x in args.lin_pi.split(','))
AS_KV, AS_KW, AS_FMAX, AS_TMAX = (float(x) for x in args.assist.split(','))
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
        # exact: URDF 원통을 그대로 두되 PhysX가 볼록 다면체로 근사하지 않고 실제 원통으로 계산하게 한다
        # (physxCollisionCustomGeometry). 구는 높이가 일정했지만 타이어 폭(약 11.5 cm)보다 옆으로 11 cm 더 나와, 나란히 정차하는
        # 두 로봇(차체 사이 11 cm)의 바퀴 구가 맞닿았다(아래 robots 생성 뒤 거르기 참고). 다만 실제 원통은 회전할 때 차체가
        # 4 cm 내려앉고 옆으로 20~40 cm 미끄러져(2026-12-03) 기본으로 쓰지 않는다
        if args.wheel_collider == 'exact':
            n_cyl = 0
            for p in Usd.PrimRange(rp):
                if p.IsA(UsdGeom.Cylinder) and p.HasAPI(UsdPhysics.CollisionAPI) and 'wheel' in p.GetPath().pathString:
                    p.CreateAttribute('physxCollisionCustomGeometry', Sdf.ValueTypeNames.Bool).Set(True)
                    n_cyl += 1
            log(f'{ns}: 바퀴 충돌체 실제 원통 {n_cyl}개')
        elif args.wheel_collider == 'sphere':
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
        # 차체 질량 중심: Clearpath Husky URDF는 차체 질량 46 kg을 옆(y)으로 8.5 cm 치우쳐 둔다. Isaac에서는 그만큼 왼쪽 바퀴가
        # 덜 눌려, 왼쪽 바퀴가 더 빨리 돌아야 하는 회전(전진하며 오른쪽, 후진하며 왼쪽)에서 왼쪽 바퀴만 헛돌고 차체가 거의 돌지
        # 않았다(명령 0.15 rad/s에 0.018 rad/s, 반대쪽은 0.12 rad/s). 운송 로봇이 정밀 정차에서 옆 오차를 고치지 못하고 옆에 선
        # 조작 로봇과 부딪혔다(2026-12-03). Isaac으로 가져오면 inertial_link가 base_link 몸체에 합쳐지므로 그 몸체의 옆 치우침만 0으로 옮긴다(--keep-chassis-com이면 URDF 그대로)
        if not args.keep_chassis_com:
            for p in Usd.PrimRange(rp):
                if p.GetName() == 'base_link' and p.HasAPI(UsdPhysics.RigidBodyAPI) and p.HasAPI(UsdPhysics.MassAPI):
                    ca = UsdPhysics.MassAPI(p).GetCenterOfMassAttr()
                    c = ca.Get() if ca else None
                    if c is not None:
                        ca.Set(Gf.Vec3f(c[0], 0.0, c[2]))
                        log(f'{ns}: 차체 질량 중심 ({c[0]:.3f}, {c[1]:.3f}, {c[2]:.3f}) → 옆 치우침 0')
                    else:
                        log(f'{ns}: base_link 질량 중심 값을 찾지 못함')
        for p in Usd.PrimRange(rp):
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and 'gripper' in p.GetName() and p.HasAPI(UsdPhysics.MassAPI):
                ia = UsdPhysics.MassAPI(p).GetDiagonalInertiaAttr()
                if ia and ia.Get() is not None:
                    ia.Set(Gf.Vec3f(*[v * 10.0 for v in ia.Get()]))

        # ── 라이다 2대(RTX). Hokuyo UST-10LX에 가깝게: 0.06~25 m, 10 Hz, 수평 ─────────────
        self.lidar_sensors = []
        self.ray_lidars = {}                                 # --lidar physx: 라이다 번호 -> 레이캐스트 센서 경로
        if args.lidar == 'physx':
            # 가져온 USD는 링크 형상을 인스턴스로 두어, base_link 아래에 센서 프림을 만들 수 없었다(instance proxy).
            # base_link와 그 위쪽의 인스턴스 표시를 끈다(이 로봇 하나만, 형상은 그대로)
            q = self.base
            while q and q.IsValid() and q.GetPath() != root.GetPath().GetParentPath():
                if q.IsInstanceProxy() or q.IsInstance():
                    a_ = q
                    while a_.IsInstanceProxy():
                        a_ = a_.GetParent()
                    if a_.IsInstance():
                        a_.SetInstanceable(False)
                q = q.GetParent()
            self.base = stage.GetPrimAtPath(self.base.GetPath())
        for i, (lx, ly, lz, lyaw) in (LASERS.items() if args.lidar == 'physx' else []):
            # 가제보 hokuyo_ust와 같게 앞쪽 -90~90도, 0.5도 간격(LIDAR_N점), 0.06~25 m. base_link에 붙여 차체와 같이 움직인다
            ang = LIDAR_MIN + np.arange(LIDAR_N) * LIDAR_INC
            rc = Raycast.create(f'{self.base.GetPath()}/lidar2d_{i}_ray', translations=[[lx, ly, lz]],
                                orientations=[[math.cos(lyaw / 2), 0, 0, math.sin(lyaw / 2)]], min_range=0.06, max_range=25.0,
                                ray_origins=np.zeros((LIDAR_N, 3)),
                                ray_directions=np.stack([np.cos(ang), np.sin(ang), np.zeros(LIDAR_N)], axis=1))
            self.ray_lidars[i] = rc
            log(f'{ns}: 라이다 {i} 레이캐스트', rc.paths[0] if hasattr(rc, 'paths') else '', f'{LIDAR_N}점')
        for i, (lx, ly, lz, lyaw) in (LASERS.items() if args.lidar == 'rtx' else []):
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
            # 센서 객체를 붙잡아 둔다. 놓으면 Python이 정리하면서 기록기도 떨어져 라이다가 아무것도 내지 않는다
            # (로봇 단위로 나눈 뒤 실제로 겪었다: scan_raw 발행자 0, AMCL 추정 없음, 2026-12-03)
            self.lidar_sensors.append(s)
            log(f'{ns}: 라이다 {i}', lidar.paths[0], f'{rate} Hz')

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
        gate_tick(nodes, conns, values)
        if not args.no_odom_tf:
            nodes.append(('pubTf', 'isaacsim.ros2.bridge.ROS2PublishRawTransformTree'))
            conns += [('odom.outputs:execOut', 'pubTf.inputs:execIn'),
                      ('time.outputs:simulationTime', 'pubTf.inputs:timeStamp'),
                      ('odom.outputs:position', 'pubTf.inputs:translation'),
                      ('odom.outputs:orientation', 'pubTf.inputs:rotation')]
            values += [('pubTf.inputs:nodeNamespace', ns), ('pubTf.inputs:topicName', 'tf'),
                       ('pubTf.inputs:parentFrameId', 'odom'), ('pubTf.inputs:childFrameId', 'base_link')]
        self.dom = ROBOT_DOM.get(ns)
        graph_ctx(nodes, conns, values, self.dom, ['pubOdom', 'pubJs'] + ([] if args.no_odom_tf else ['pubTf']))
        og.Controller.edit({'graph_path': f'/World/ROSGraph_{ns}', 'evaluator_name': 'execution'},
                           {K.CREATE_NODES: nodes, K.CONNECT: conns, K.SET_VALUES: values})

        # ── ROS 노드: 주행 명령, 관절 목표, 라이다 시각 보정, 센서 발행 ─────────────────────────
        node = self.node = rclpy.create_node('isaac_platform', namespace=ns, context=ros_ctx(self.dom))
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
        self.scan_pubs = {i: node.create_publisher(LaserScan, f'sensors/lidar2d_{i}/scan', qos_profile_sensor_data)
                          for i in self.ray_lidars}
        for i in (LASERS if args.lidar == 'rtx' else []):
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
            _gn = [('tick', 'omni.graph.action.OnPlaybackTick'), ('rgb', 'isaacsim.ros2.bridge.ROS2CameraHelper')]
            _gc = [('tick.outputs:tick', 'rgb.inputs:execIn')]
            _gv = [('rgb.inputs:renderProductPath', _crp), ('rgb.inputs:type', 'rgb'),
                   ('rgb.inputs:topicName', 'sensors/camera_2/color/image'),
                   ('rgb.inputs:frameId', 'camera_2_link'), ('rgb.inputs:nodeNamespace', ns),
                   ('rgb.inputs:frameSkipCount', args.camera_skip)]
            graph_ctx(_gn, _gc, _gv, self.dom, ['rgb'])
            og.Controller.edit({'graph_path': f'/World/CamGraph_{ns}', 'evaluator_name': 'execution'},
                               {K.CREATE_NODES: _gn, K.CONNECT: _gc, K.SET_VALUES: _gv})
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
        self.lin = {'t': 0.0, 'i': 0.0}
        self.hold = None                                     # 정지 유지: 멈춘 순간의 바퀴 각도(멈춰 있지 않으면 None)
        # IMU(sensors/imu_0/data): 실제 로봇(Microstrain, robot.yaml)·가제보와 같은 토픽·프레임. imu_0_link는 base_link 원점에
        # 축을 맞춰 달려 있어(URDF) 차체의 자세·회전 속도·가속도를 그대로 낸다. 가제보 IMU처럼 잡음은 넣지 않고 중력은 포함한다
        # (EKF 설정 imu0_remove_gravitational_acceleration). 매 물리 단계(120 Hz, 가제보 100 Hz)
        self.imu_pub = None if args.no_imu else node.create_publisher(Imu, 'sensors/imu_0/data', qos_profile_sensor_data)
        self.imu_prev = None                                 # (시뮬레이션 시각, 월드 속도)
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
        self.ray_sensors = {i: RaycastSensor(rc) for i, rc in self.ray_lidars.items()}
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
        self.mass = tot
        self.assist_on = bool(self.base) and AS_KV + AS_KW > 0
        self.assist_ft, self.base_li = None, None   # (몸체 앞 방향 힘, 위 방향 회전력), 관절 묶음 안 base_link 번호
        self.log('주행 보조', '켬' if self.assist_on else '끔', args.assist)

    def publish_imu(self, sim_t):
        lin, ang = self.art.get_velocities()
        _, o = self.pose()
        R = quat_to_R(o)                                     # 열 = 차체 축(월드 좌표)
        v = npa(lin)[0].astype(float)
        if not np.all(np.isfinite(v)):
            return
        prev, self.imu_prev = self.imu_prev, (sim_t, v)
        if prev is None or sim_t - prev[0] <= 1e-6:
            return
        acc = (v - prev[1]) / (sim_t - prev[0]) + np.array([0.0, 0.0, 9.81])   # 비중력 가속도 + 중력 반작용(가속도계)
        m = Imu()
        stamp_of(m.header, clk, self.node)
        m.header.frame_id = 'imu_0_link'
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = (float(x) for x in o)
        wb, ab = R.T @ npa(ang)[0].astype(float), R.T @ acc
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(x) for x in wb)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (float(x) for x in ab)
        m.orientation_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
        m.angular_velocity_covariance = [1e-5, 0.0, 0.0, 0.0, 1e-5, 0.0, 0.0, 0.0, 1e-5]
        m.linear_acceleration_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3]
        self.imu_pub.publish(m)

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

    def apply_assist(self):
        """물리 한 걸음마다 불린다. 텐서 API의 외력은 다음 한 걸음에만 들어가므로 앱 프레임(물리 여러 걸음)마다 한 번 주면
        모자란다. 관절 묶음의 링크에는 RigidPrim으로 준 힘이 들어가지 않아(원호 응답이 그대로였다) 관절 묶음 뷰로 base_link에 준다."""
        if not self.assist_ft:
            return
        view = getattr(self.art, '_physics_articulation_view', None)
        if view is None:
            return
        try:
            if self.base_li is None:
                self.base_li = int(np.asarray(npa(self.art.get_link_indices('base_link'))).reshape(-1)[0])
                self.n_links = int(view.max_links)
                self.log('주행 보조 적용 링크', self.base_li, '/', self.n_links)
            f, t = self.assist_ft
            F = np.zeros((self.n_links, 3), np.float32)
            T = np.zeros((self.n_links, 3), np.float32)
            F[self.base_li, 0], T[self.base_li, 2] = f, t
            dev = getattr(self.art, '_device', 'cpu')
            view.apply_forces_and_torques_at_position(wp.array(F, dtype=wp.float32, device=dev),
                                                      wp.array(T, dtype=wp.float32, device=dev), None,
                                                      wp.array([0], dtype=wp.int32, device=dev), False)
        except Exception as e:      # noqa: BLE001
            self.log('주행 보조 실패, 끔:', repr(e))
            self.assist_on, self.assist_ft = False, None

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
        # 전진 속도 보정(--lin-pi, 기본 끔): 차체의 실제 전진 속도(차체 좌표)를 명령에 맞춘다. 아래 사정으로 넣었으나 원인이 차체
        # 질량 중심의 옆 치우침이어서 그것을 없앤 뒤(--keep-chassis-com 설명) 기본을 끔으로 바꿨다. 좌우 바퀴 하중이 달라(Clearpath Husky URDF의
        # 차체 질량이 옆으로 8.5 cm 치우침) 제자리 회전에도 하중이 큰 쪽 바퀴가 차체를 끌고 나가, 운송 로봇이 정밀 정차 중
        # 돌 때마다 앞뒤로 밀려 수렴하지 못했다(제자리 회전 77도에 0.14 m, 조작 로봇은 69도에 0.43 m, 2026-12-03).
        # 회전 보정과 같은 시뮬레이션 쪽 장치다(실제 플랫폼은 이렇게 끌려가지 않는다). 오도메트리에는 영향이 없다
        v_drive = v
        if LIN_KP or LIN_KI:
            lin, _ = art.get_velocities()
            _, o = self.pose()
            yaw_now = 2 * math.atan2(o[3], o[0])
            lv = npa(lin)[0]
            vx = float(lv[0] * math.cos(yaw_now) + lv[1] * math.sin(yaw_now))
            dt_l = min(max(sim_t - self.lin['t'], 0.0), 0.1)
            self.lin['t'] = sim_t
            if np.isfinite(vx) and (abs(v) > 1e-3 or abs(w) > 1e-3):
                err = v - vx
                self.lin['i'] = float(np.clip(self.lin['i'] + err * dt_l, -0.2, 0.2))
                v_drive = v + LIN_KP * err + LIN_KI * self.lin['i']
            else:
                self.lin['i'] = 0.0
        # 주행 보조(--assist): Isaac 바닥 마찰은 방향과 무관하게 같아(PhysX), 앞뒤·좌우 바퀴 간격이 거의 같은 Husky가 달리면서 돌
        # 때 옆 미끄럼 저항이 너무 컸다. 회전 보정이 좌우 바퀴 차를 벌리면 전진이 명령의 28~33%로 떨어지고, 끄면 회전이 11%에
        # 그쳤다(바퀴 속도만으로는 둘 다 맞출 수 없음). 그래서 Nav2가 귀환 자리 주변을 원을 그리며 돌았다(2026-12-03).
        # 실제 Husky는 타이어가 옆으로 더 잘 미끄러지고 모터 제어기가 명령 속도를 따라간다. 이를 흉내 내어 주행 명령이 있을 때
        # 차체에 (명령 - 실제) 속도에 비례하는 전진 힘·회전력을 준다(상한 있음). 바퀴·충돌 계산은 그대로다. 시뮬레이션 쪽 장치다
        self.assist_ft = None
        if self.assist_on and (abs(v) > 1e-3 or abs(w) > 1e-3):
            lin_a, ang_a = art.get_velocities()
            _, o_a = self.pose()
            yaw_a = 2 * math.atan2(o_a[3], o_a[0])
            la, aa = npa(lin_a)[0], npa(ang_a)[0]
            vx_a = float(la[0] * math.cos(yaw_a) + la[1] * math.sin(yaw_a))
            if np.isfinite(vx_a) and np.isfinite(aa[2]):
                f = float(np.clip(self.mass * AS_KV * (v - vx_a), -AS_FMAX, AS_FMAX))
                t = float(np.clip(self.mass * 0.15 * AS_KW * (w - float(aa[2])), -AS_TMAX, AS_TMAX))   # 회전 관성 ≈ 0.15·질량
                self.assist_ft = (f, t)
        wl = (v_drive - w_drive * WHEEL_SEP / 2) / WHEEL_R
        wr = (v_drive + w_drive * WHEEL_SEP / 2) / WHEEL_R
        target = np.array([[wl] * len(self.left) + [wr] * len(self.right)])
        # 정지 유지: 멈춤 명령(속도·회전 모두 거의 0)이면 멈춘 순간의 바퀴 각도로 되돌리는 속도를 준다. 바퀴는 감쇠만 있는 속도
        # 구동이라 멈춤 명령에도 차체가 조금씩 밀렸다(정차를 마친 조작 로봇이 2분에 16 cm 밀려 옆에 서려던 운송 로봇의 정차를
        # 막았다, 2026-12-03). 실제 Husky의 모터 제어기도 0 속도에서 바퀴를 그 자리에 붙잡는다(--hold-gain, 0이면 끔)
        if HOLD_K > 0 and abs(v) < 2e-3 and abs(w) < 5e-3:
            q = npa(art.get_dof_positions(dof_indices=self.left + self.right))[0]
            if self.hold is None:
                self.hold = q.copy()
            target = (-HOLD_K * (q - self.hold))[None, :]
        else:
            self.hold = None
        art.set_dof_velocity_targets(target, dof_indices=self.left + self.right)   # rad/s(텐서 API)
        if self.imu_pub is not None:
            self.publish_imu(sim_t)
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
        if self.has_arm and frames % every(6) == 3 % every(6):                 # 손바닥 물체 감지(약 10 Hz): 손목 자세에서 광선 하나를 쏜다
            wp, wq = self.w3_prim.get_world_poses()
            Rw = quat_to_R(npa(wq)[0])                       # 열 = 손목 축
            r, hit = self.ray(npa(wp)[0] + Rw @ np.array(GRIP_POS), Rw[:, 2])
            self.grip_pub.publish(self.scan_msg('grip_sensor_link', r))
            self.grip_last = {'r': r, 'hit': hit}
        if self.has_tray and frames % every(12) == 5 % every(12):               # 적재함 칸별 광선(약 5 Hz, 가제보 update_rate 5)
            p, o = self.pose()
            R = quat_to_R(o)
            for i, off in LOAD_BEAMS.items():
                r, hit = self.ray(p + R @ np.array(off), -R[:, 1])
                self.beam_pubs[i].publish(self.scan_msg(f'load_beam_{i}_link', r))
                self.beam_last[i] = (r, hit)
        if self.ray_sensors and frames % every(6) == 1 % every(6):              # 레이캐스트 라이다(약 10 Hz)
            for i, sen in self.ray_sensors.items():
                # 거리는 센서 좌표의 맞은 위치 길이로 구한다. 이 센서의 depths는 모든 광선에 같은 값(첫 광선 쪽)을 줘서
                # 스캔이 지도와 어긋나 AMCL이 1.75 m 튀었다(2026-12-03). 맞은 위치는 RTX 라이다와 같았다(정면 3.47 대 3.48 m)
                _g = sen.get_data()
                hp = np.asarray(_g['hit_positions'], dtype=np.float32).reshape(-1, 3)
                d = np.linalg.norm(hp, axis=1)
                if d.size != LIDAR_N:
                    continue
                d = np.where(np.isfinite(d) & (d > 0.06) & (d < 25.0), d, np.inf)
                m = LaserScan(angle_min=LIDAR_MIN, angle_max=LIDAR_MIN + LIDAR_INC * (LIDAR_N - 1), angle_increment=LIDAR_INC,
                              time_increment=0.0, scan_time=0.1, range_min=0.06, range_max=25.0, ranges=d.tolist())
                stamp_of(m.header, clk, self.node)
                m.header.frame_id = f'lidar2d_{i}_laser'
                self.scan_pubs[i].publish(m)
        if frames % every(6) == 0:                                  # 실제 자세(약 10 Hz, 평가용)와 발산 감시
            p, o = self.pose()
            q_all = npa(self.art.get_dof_positions())[0]
            # 값이 NaN이 아니어도 수백 m로 튀면 발산이다(집게 발산 때 위치가 500 m, 관절이 수십만 rad로 "유한하게" 튀어
            # 그 상태를 정상으로 기억했다). 위치는 창고 안, 바퀴 말고 관절은 ±10 rad 안이어야 정상으로 본다
            nw = self.nw
            if (np.all(np.isfinite(p)) and np.all(np.isfinite(o)) and np.all(np.isfinite(q_all))
                    and np.all(np.abs(p[:2]) < 200) and -1 < p[2] < 3 and np.all(np.abs(q_all[nw]) < 10)):
                if frames % every(60) == 0:                         # 0.5초마다 정상 상태를 기억해 둔다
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
# 바퀴 구 충돌체는 타이어 폭(약 11.5 cm)보다 옆으로 11 cm 더 나온다. 나란히 정차하는 두 로봇(차체 사이 11 cm)의 바퀴 구가
# 서로 닿아, 운송 로봇이 조작 로봇 뒷바퀴에 걸려 앞으로 못 가고 옆으로 밀렸다(2026-12-03). 바퀴 구는 다른 로봇(관절 전체)과
# 충돌하지 않게 짝으로 거른다. 바닥·창고 구조물과는 그대로 닿고, 로봇끼리의 충돌은 차체 충돌체가 맡는다
for a in robots:
    spheres = [q for q in Usd.PrimRange(a.rp) if q.GetName() == 'wheel_sphere_collider']
    others = [b.root.GetPath() for b in robots if b is not a and b.root]
    for q in spheres:
        rel = UsdPhysics.FilteredPairsAPI.Apply(q).CreateFilteredPairsRel()
        for o in others:
            rel.AddTarget(o)
    if spheres and others:
        log(f'{a.ns}: 바퀴 구 {len(spheres)}개를 다른 로봇 {[str(o) for o in others]}과 충돌하지 않게 거름')


# ── 상자: 가제보 입고 상자와 같은 크기·질량·마찰(1.0). 집게 손가락과 마찰을 더 큰 쪽으로 섞는다 ──────────
def make_box(path, x, y, z, color=(0.85, 0.45, 0.15), yaw_deg=0.0):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    bxf = UsdGeom.Xformable(cube)
    bxf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    if yaw_deg:
        bxf.AddRotateZOp().Set(float(yaw_deg))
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
    bx, by, bz, *byaw = (float(v) for v in args.box.split(','))
    box_path = make_box('/World/box_0', bx, by, bz, yaw_deg=byaw[0] if byaw else 0.0)
    log('상자', (bx, by, bz), f'yaw {byaw[0]}도' if byaw else '')
COLORS = [(0.85, 0.45, 0.15), (0.75, 0.6, 0.35), (0.3, 0.5, 0.8), (0.6, 0.25, 0.25), (0.35, 0.6, 0.35)]
feed_paths = [make_box(f'/World/feed/box_{i:02d}', PARK[0], PARK[1] + 0.4 * i, BOX_SIZE / 2 + 0.002, COLORS[i % len(COLORS)])
              for i in range(args.feeder)]
if feed_paths:
    log(f'입고 상자 {len(feed_paths)}개를 ({PARK[0]}, {PARK[1]}) 부근에 세워 둠')

# ── 시계(OmniGraph)와 공용 노드 ─────────────────────────────────────────
_cn = [('tick', 'omni.graph.action.OnPlaybackTick'), ('time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
       ('clock', 'isaacsim.ros2.bridge.ROS2PublishClock')]
_cc = [('tick.outputs:tick', 'clock.inputs:execIn'), ('time.outputs:simulationTime', 'clock.inputs:timeStamp')]
_cv = [('clock.inputs:topicName', '/clock')]
gate_tick(_cn, _cc, _cv)
og.Controller.edit({'graph_path': '/World/ClockGraph', 'evaluator_name': 'execution'},
                   {K.CREATE_NODES: _cn, K.CONNECT: _cc, K.SET_VALUES: _cv})
for _d in sorted(set(ROBOT_DOM.values())):                 # 로봇 도메인마다 /clock을 따로 낸다
    _cn = [('tick', 'omni.graph.action.OnPlaybackTick'), ('time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
           ('clock', 'isaacsim.ros2.bridge.ROS2PublishClock')]
    _cc = [('tick.outputs:tick', 'clock.inputs:execIn'), ('time.outputs:simulationTime', 'clock.inputs:timeStamp')]
    _cv = [('clock.inputs:topicName', '/clock')]
    gate_tick(_cn, _cc, _cv)
    graph_ctx(_cn, _cc, _cv, _d, ['clock'])
    og.Controller.edit({'graph_path': f'/World/ClockGraph_{_d}', 'evaluator_name': 'execution'},
                       {K.CREATE_NODES: _cn, K.CONNECT: _cc, K.SET_VALUES: _cv})
if ROBOT_DOM:
    log('로봇별 도메인', ROBOT_DOM, '(공용은 기본 도메인)')
if args.ros_pub_every > 1:
    log(f'OmniGraph ROS 발행(오도메트리·관절 상태·/clock) {args.ros_pub_every}프레임마다')
log('odom TF', '안 냄(EKF가 냄)' if args.no_odom_tf else '냄')
world = rclpy.create_node('isaac_world')
# 시뮬레이션 시각은 OmniGraph가 내는 /clock에서 읽는다(이 실행 방식에서는 omni.timeline 시각이 0에 머문다)
# 시뮬레이션 시각: loop 방식은 자기가 낸 /clock을 다시 받아 쓴다. thread 방식은 /clock을 받지 않고 주 반복이 프레임마다
# SimulationManager.get_simulation_time()을 바로 읽는다(60 Hz 자기 구독이 ROS 스레드와 주 반복의 GIL 경합을 키운다)
clk_topic = {}
if args.ros_mode == 'loop':
    world.create_subscription(Clock, '/clock', lambda m: clk.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
feed = {'free': list(range(len(feed_paths))), 'placed': {}, 'req': []}   # 놓은 상자: 이름 → 색인


def on_spawn(m):
    feed['req'].append(m)


if feed_paths:
    world.create_subscription(PoseStamped, '/isaac/spawn_box', on_spawn, 10)
    boxes_pub = world.create_publisher(String, '/isaac/boxes', 10)

SimulationManager.setup_simulation(dt=1.0 / 120.0, device='cpu')
if not args.gui and not args.keep_viewport:
    try:
        from omni.kit.viewport.utility import get_active_viewport
        _vp = get_active_viewport()
        if _vp is not None:
            _vp.updates_enabled = False
            log('뷰포트 갱신 끔(창 없음)')
    except Exception as e:      # noqa: BLE001
        log('뷰포트 갱신을 끄지 못함:', repr(e))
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
prof = {}
sim0 = None


def sim_elapsed():
    return clk['t'] - sim0 if sim0 is not None and 't' in clk else 0.0


_assist_sub = get_physx_interface().subscribe_physics_step_events(lambda dt: [r.apply_assist() for r in robots])
log('로봇', [(r.ns, '조작' if r.has_arm else ('운송' if r.has_tray else '차체')) for r in robots])
nodes_all = [world] + [r.node for r in robots]
if args.ros_mode == 'thread':
    # 주 반복(메인 스레드)은 Isaac 앱 갱신만으로도 한 프레임 예산(1/60 s)을 거의 다 쓴다. 메시지 처리를 뒤쪽 스레드로 옮겨
    # 주 반복에서 뺀다. 콜백은 명령·시계·상자 요청을 저장만 하고(on_cmd, on_joint_cmd, /clock, on_spawn), 주 반복이 읽는다
    import threading
    from rclpy.executors import SingleThreadedExecutor
    # 실행기는 컨텍스트 하나에만 묶이므로 도메인(컨텍스트)마다 실행기와 스레드를 하나씩 둔다
    _by_ctx = {}
    for n in nodes_all:
        _by_ctx.setdefault(id(n.context), (n.context, []))[1].append(n)
    for _c, _ns in _by_ctx.values():
        _ros_ex = SingleThreadedExecutor(context=_c)
        for n in _ns:
            _ros_ex.add_node(n)
        def _ros_spin(ex=_ros_ex):
            try:
                ex.spin()
            except Exception:      # noqa: BLE001  끝낼 때 rclpy가 내는 종료 예외(ExternalShutdownException)는 무시한다
                pass
        threading.Thread(target=_ros_spin, name='ros_spin', daemon=True).start()
    log('ROS 처리: 별도 스레드')
while time.time() - t0 < args.duration and app.is_running():
    if sim0 is None and 't' in clk:
        sim0, t0 = clk['t'], time.time()     # 첫 /clock을 받은 순간을 시작점으로 삼는다
    if not args.no_realtime and sim0 is not None:            # 시뮬레이션 시계가 실제 시간보다 앞서면 기다린다
        ahead = sim_elapsed() - (time.time() - t0)
        if ahead > 0:
            time.sleep(min(ahead, 0.1))
    st = sim_elapsed()
    _t0 = time.perf_counter()
    for r in robots:
        r.step(frames, st)
    if feed_paths:
        handle_feeder()
    _t1 = time.perf_counter()
    app.update()
    _t2 = time.perf_counter()
    for _ in range(8 if args.ros_mode == 'loop' else 0):   # 시계(약 60 Hz)·주행 명령·스캔을 밀리지 않게 한 프레임에 여러 건
        for n in nodes_all:
            rclpy.spin_once(n, timeout_sec=0.0)
    _simt = SimulationManager.get_simulation_time()      # 방금 갱신에서 /clock으로 낸 것과 같은 시뮬레이션 시각
    if args.ros_mode == 'thread':
        clk['t'] = _simt
    elif args.profile and 't' in clk:                    # loop 방식: 받은 /clock과 직접 읽은 값의 차이(검증용)
        clk_topic['d'] = max(clk_topic.get('d', 0.0), abs(_simt - clk['t']))
    frames += 1
    _t3 = time.perf_counter()
    for r in robots:
        r.sense(frames)
    if args.profile:
        for k, v in zip(('step', 'update', 'ros', 'sense'), (_t1 - _t0, _t2 - _t1, _t3 - _t2, time.perf_counter() - _t3)):
            prof[k] = prof.get(k, 0.0) + v
        prof['n'] = prof.get('n', 0) + 1
    if feed_paths and frames % every(30) == 7 % every(30):                      # 놓은 상자 위치(약 2 Hz)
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
        if args.profile and prof.get('n'):
            n_ = prof.pop('n')
            log('한 프레임 평균(ms): ' + ', '.join(f'{k} {v / n_ * 1000:.1f}' for k, v in prof.items())
                + (f', /clock과 직접 읽은 시각의 최대 차이 {clk_topic.pop("d") * 1000:.1f} ms' if 'd' in clk_topic else ''))
            prof.clear()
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
