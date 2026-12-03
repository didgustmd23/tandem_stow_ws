"""Isaac Sim 로봇에 WSL 쪽 플랫폼 상위 계층을 붙인다: 로봇 기술(robot_state_publisher)과 EKF.

가제보에서는 clearpath_common의 platform.launch.py가 이 둘과 차체 제어기(ros2_control)·twist_mux를 함께 띄운다.
Isaac에서는 차체 제어(바퀴 속도·오도메트리·관절 상태)를 isaac/run_robot.py가 하므로 제어기를 빼고 이 둘만 띄운다.
  robot_state_publisher  robots/<ns> URDF, 관절 상태는 platform/joint_states(Isaac이 냄)
  ekf_node               platform/odom(+ sensors/imu_0/data) → platform/odom/filtered + odom → base_link TF
                         Isaac 전용 시각 설정은 isaac/ekf_odom_only.yaml. imu:=true(기본)면 실제 로봇의 EKF 설정
                         (robots/<ns>/platform/config/localization.yaml)의 imu0 항목을 그대로 더한다(run_robot.py가 IMU를 낸다)

사용: ros2 launch isaac/isaac_platform.launch.py namespace:=robot_1 [imu:=false]
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def imu_params(ns):
    """실제 로봇 EKF 설정의 imu0 항목(없으면 빈 사전)."""
    path = os.path.join(WS, 'robots', ns, 'platform', 'config', 'localization.yaml')
    try:
        with open(path, encoding='utf-8') as f:
            p = yaml.safe_load(f)[ns]['ekf_node']['ros__parameters']
    except (OSError, KeyError, TypeError):
        return {}
    return {k: v for k, v in p.items() if k.startswith('imu0')}


def setup(context):
    ns = LaunchConfiguration('namespace').perform(context)
    imu = LaunchConfiguration('imu').perform(context).lower() in ('true', '1')
    desc = os.path.join(get_package_share_directory('clearpath_platform_description'), 'launch', 'description.launch.py')
    params = [os.path.join(WS, 'isaac', 'ekf_odom_only.yaml'), {'use_sim_time': True}]
    if imu:
        params.append(imu_params(ns))
    return [GroupAction([
        PushRosNamespace(ns),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(desc), launch_arguments=[
            ('setup_path', os.path.join(WS, 'robots', ns) + '/'), ('use_sim_time', 'true'), ('namespace', ns)]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_node', output='screen',
             parameters=params,
             remappings=[('odometry/filtered', 'platform/odom/filtered'), ('/tf', 'tf'), ('/tf_static', 'tf_static')]),
    ])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('namespace', default_value='robot_1'),
                              DeclareLaunchArgument('imu', default_value='true'),
                              OpaqueFunction(function=setup)])
