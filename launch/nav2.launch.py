"""Nav2를 이 프로젝트의 설정 파일로 띄운다.

Clearpath의 nav2.launch.py는 자기 패키지 안의 설정 파일만 읽는다. 그 설정에는 제어기 서버의
odom 토픽 지정이 빠져 있어 로봇이 0.15 m/s로만 움직였다(config/nav2_a200.yaml 머리말 참고).
같은 방식(로봇 namespace 아래에서 nav2_bringup 실행, 라이다 토픽을 절대 경로로 치환)을 따르되
설정 파일만 프로젝트의 것을 쓴다.

사용: ros2 launch launch/nav2.launch.py namespace:=robot_2 [slam:=true] [params_file:=...]
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter, SetRemap
from nav2_common.launch import RewrittenYaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# costmap·충돌 감시는 하위 namespace에서 돌므로 라이다 토픽을 절대 경로로 넣어야 한다
SCAN_TOPIC_PARAMS = [
    'local_costmap.local_costmap.ros__parameters.voxel_layer.scan.topic',
    'global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.topic',
    'collision_monitor.ros__parameters.scan.topic',
]
# 후방 라이다(costmap 두 곳에 추가한 관측원)
REAR_SCAN_TOPIC_PARAMS = [
    'local_costmap.local_costmap.ros__parameters.voxel_layer.scan_rear.topic',
    'global_costmap.global_costmap.ros__parameters.obstacle_layer.scan_rear.topic',
]


# 시험용(TS_NAV_BOND_TIMEOUT, 기본 없음 = Nav2 기본 4초): 생명주기 관리자의 생존 신호(bond) 제한 시간. 0이면 관리자가 bond를
# 만들지 않는다. 신호는 로봇마다 토픽 하나에 모든 노드가 0.1초마다 내고 구독자마다 전부 받아 걸러, 4대 운송에서 관리자 8개가
# 코어 약 0.7개를 썼다(docs/experiments.md 5.7절). 관리자는 설정 파일을 받지 않아 여기서 묶음 전체에 매개변수로 준다
BOND = os.environ.get('TS_NAV_BOND_TIMEOUT')

def setup(context):
    ns = LaunchConfiguration('namespace').perform(context)
    scan = f'/{ns}/sensors/lidar2d_0/scan'
    rewrites = {p: scan for p in SCAN_TOPIC_PARAMS}
    # 후방 라이다가 있는 로봇만 후방 관측원을 쓴다(robots/<id>/robot.yaml의 두 번째 lidar2d 항목, scripts/set_rear_lidar.py로 켜고 끈다).
    # 없는데 관측원으로 남겨 두면 costmap이 오지 않는 자료를 기다리게 된다.
    lidars = yaml.safe_load(open(os.path.join(WS, 'robots', ns, 'robot.yaml')))['sensors'].get('lidar2d', [])
    if len(lidars) > 1 and lidars[1].get('urdf_enabled', True):
        for p in REAR_SCAN_TOPIC_PARAMS:
            rewrites[p] = f'/{ns}/sensors/lidar2d_1/scan'
    else:
        for p in REAR_SCAN_TOPIC_PARAMS:
            rewrites[p.replace('.scan_rear.topic', '.observation_sources')] = 'scan'
    if LaunchConfiguration('slam').perform(context) != 'true':
        # 위치 추정 모드에서는 전역 costmap을 지도 전체 크기로 쓴다(SLAM 중에는 이동 창)
        rewrites['global_costmap.global_costmap.ros__parameters.rolling_window'] = 'false'
    params = RewrittenYaml(source_file=LaunchConfiguration('params_file'), param_rewrites=rewrites, convert_types=True)
    nav2 = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    # Nav2 노드 11개를 한 프로세스(컨테이너)에 넣는다. 노드마다 프로세스를 따로 띄우면 ROS·DDS 라이브러리와 통신 버퍼를
    # 각자 들어 4대에서 Nav2·위치 추정만 약 4 GB였다(docs/fleet.md 2절). 실제 로봇에서도 권하는 방식이다.
    # navigation_launch.py는 컨테이너에 노드를 넣기만 하므로 컨테이너는 여기서 띄운다(nav2_bringup의 bringup_launch.py와 같게).
    # 컨테이너에 노드를 넣는 서비스(<ns>/nav2_container/_container/*)는 보호 이름이다: Nav2 enclave만 쓴다(config/security)
    composition = LaunchConfiguration('use_composition').perform(context) == 'true'
    # 컨테이너가 받은 설정은 프로세스 안 모든 노드(costmap 같은 하위 노드 포함)에 쓰이므로 nav2_bringup처럼 로봇 namespace를 뿌리 키로
    # 씌운다. 안 씌우면 costmap이 외곽선(footprint)을 못 받고 MPPI가 설정 중에 죽는다(exit -11)
    container = [Node(
        package='rclcpp_components', executable='component_container_isolated', name='nav2_container',
        output='screen', parameters=[RewrittenYaml(source_file=params, root_key=ns, param_rewrites={}, convert_types=True), {'autostart': True, 'use_sim_time': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])] if composition else []
    return [GroupAction([
        PushRosNamespace(ns),
        *([SetParameter('bond_timeout', float(BOND))] if BOND else []),
        *container,
        # 바퀴로 가는 길은 구동 게이트 하나뿐이어야 한다(docs/auth-design.md 9.4절). nav2_bringup은 주행 노드들의 cmd_vel을
        # cmd_vel_nav로 돌려 속도 평활 → 충돌 감시 → cmd_vel_request(게이트 입력)로 보내지만, 도킹 서버(opennav_docking)는
        # 돌려 두지 않아 게이트를 거치지 않고 차체(cmd_vel)에 바로 쓴다(구동 게이트의 발행자 감시가 잡았다).
        # 모든 노드의 cmd_vel을 cmd_vel_nav로 돌린다. 이미 그렇게 돌려 둔 노드에는 같은 규칙이다
        SetRemap(src='cmd_vel', dst='cmd_vel_nav'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav2), launch_arguments=[
            ('use_sim_time', 'true'), ('params_file', params), ('autostart', 'true'),
            ('use_composition', str(composition)), ('container_name', 'nav2_container'),
            ('use_respawn', 'false'), ('namespace', ns)]),
    ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace'),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('use_composition', default_value='true',
                              description='Nav2 노드를 한 프로세스에 넣는다(false면 노드마다 프로세스)'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(WS, 'config', 'nav2_a200.yaml')),
        OpaqueFunction(function=setup),
    ])
