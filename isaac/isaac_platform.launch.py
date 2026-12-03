"""Isaac Sim 로봇에 WSL 쪽 플랫폼 상위 계층을 붙인다: 로봇 기술(robot_state_publisher)과 EKF.

가제보에서는 clearpath_common의 platform.launch.py가 이 둘과 차체 제어기(ros2_control)·twist_mux를 함께 띄운다.
Isaac에서는 차체 제어(바퀴 속도·오도메트리·관절 상태)를 isaac/run_robot.py가 하므로 제어기를 빼고 이 둘만 띄운다.
  robot_state_publisher  robots/<ns> URDF, 관절 상태는 platform/joint_states(Isaac이 냄)
  ekf_node               platform/odom → platform/odom/filtered + odom → base_link TF (isaac/ekf_odom_only.yaml)

사용: ros2 launch isaac/isaac_platform.launch.py namespace:=robot_1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def setup(context):
    ns = LaunchConfiguration('namespace').perform(context)
    desc = os.path.join(get_package_share_directory('clearpath_platform_description'), 'launch', 'description.launch.py')
    return [GroupAction([
        PushRosNamespace(ns),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(desc), launch_arguments=[
            ('setup_path', os.path.join(WS, 'robots', ns) + '/'), ('use_sim_time', 'true'), ('namespace', ns)]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_node', output='screen',
             parameters=[os.path.join(WS, 'isaac', 'ekf_odom_only.yaml'), {'use_sim_time': True}],
             remappings=[('odometry/filtered', 'platform/odom/filtered'), ('/tf', 'tf'), ('/tf_static', 'tf_static')]),
    ])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('namespace', default_value='robot_1'), OpaqueFunction(function=setup)])
