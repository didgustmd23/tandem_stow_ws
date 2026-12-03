"""위치 추정(지도 서버 + AMCL)을 이 프로젝트의 설정 파일로 띄운다.

Clearpath의 localization.launch.py는 자기 패키지 안의 설정 파일만 읽어 AMCL 값을 바꿀 수 없다. 같은 방식(robot.yaml의
namespace 아래에서 nav2_bringup의 localization_launch.py 실행, 라이다 토픽을 절대 경로로 치환)을 따르되 설정 파일만
config/localization_a200.yaml을 쓴다(바꾼 값과 이유는 그 파일 머리말).

사용: ros2 launch launch/localization.launch.py setup_path:=robots/robot_1/ map:=<지도 yaml> [use_sim_time:=true]
      [use_composition:=true] [params_file:=...]
"""
import os

from ament_index_python.packages import get_package_share_directory
from clearpath_config.clearpath_config import ClearpathConfig
from clearpath_config.common.utils.yaml import read_yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from nav2_common.launch import RewrittenYaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

ARGUMENTS = [
    DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
    DeclareLaunchArgument('setup_path', default_value='/etc/clearpath/', description='Clearpath 설정 폴더(robot.yaml)'),
    DeclareLaunchArgument('map', description='지도 yaml 전체 경로'),
    DeclareLaunchArgument('params_file', default_value=os.path.join(WS, 'config', 'localization_a200.yaml')),
    DeclareLaunchArgument('scan_topic', default_value='', description='비우면 /<namespace>/sensors/lidar2d_0/scan'),
    DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false']),
    DeclareLaunchArgument('use_composition', default_value='false', choices=['true', 'false']),
    DeclareLaunchArgument('use_respawn', default_value='false', choices=['true', 'false']),
    DeclareLaunchArgument('log_level', default_value='info'),
]


# 시험용(TS_NAV_BOND_TIMEOUT, 기본 없음 = Nav2 기본 4초): 생명주기 관리자의 생존 신호(bond) 제한 시간. 0이면 관리자가 bond를
# 만들지 않는다. 신호는 로봇마다 토픽 하나에 모든 노드가 0.1초마다 내고 구독자마다 전부 받아 걸러, 4대 운송에서 관리자 8개가
# 코어 약 0.7개를 썼다(docs/experiments.md 5.7절). 관리자는 설정 파일을 받지 않아 여기서 묶음 전체에 매개변수로 준다
BOND = os.environ.get('TS_NAV_BOND_TIMEOUT')

def launch_setup(context, *args, **kwargs):
    setup_path = LaunchConfiguration('setup_path').perform(context)
    namespace = ClearpathConfig(read_yaml(os.path.join(setup_path, 'robot.yaml'))).system.namespace
    scan_topic = LaunchConfiguration('scan_topic').perform(context) or f'/{namespace}/sensors/lidar2d_0/scan'
    use_composition = str(LaunchConfiguration('use_composition').perform(context) == 'true')
    container_name = 'localization_container'
    params = RewrittenYaml(source_file=LaunchConfiguration('params_file'),
                           param_rewrites={'scan_topic': scan_topic}, convert_types=True)
    bringup = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py')
    return [GroupAction([
        PushRosNamespace(namespace),
        *([SetParameter('bond_timeout', float(BOND))] if BOND else []),
        Node(condition=IfCondition(use_composition), package='rclcpp_components',
             executable='component_container_isolated', name=container_name, output='screen',
             arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
             parameters=[{'autostart': LaunchConfiguration('autostart'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bringup), launch_arguments=[
            ('namespace', namespace),
            ('map', LaunchConfiguration('map')),
            ('use_sim_time', LaunchConfiguration('use_sim_time')),
            ('params_file', params),
            ('autostart', LaunchConfiguration('autostart')),
            ('use_composition', use_composition),
            ('container_name', container_name),
            ('use_respawn', LaunchConfiguration('use_respawn')),
            ('log_level', LaunchConfiguration('log_level')),
        ]),
    ])]


def generate_launch_description():
    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
