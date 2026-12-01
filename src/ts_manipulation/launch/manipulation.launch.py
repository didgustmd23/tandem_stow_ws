"""조작 액션 서버를 로봇 namespace에서 실행한다 (/<robot>/manipulate_object).

MoveGroupInterface가 로봇 모델을 읽을 수 있도록 robot_description·robot_description_semantic·
기구학 설정을 Clearpath의 move_group과 같은 출처(robots/<robot_id>/)에서 넘긴다.

사용: ros2 launch ts_manipulation manipulation.launch.py setup_path:=<작업공간>/robots/robot_1/
Goal 예(차체 기준 좌표):
  ros2 action send_goal /robot_1/manipulate_object ts_interfaces/action/ManipulateObject \
    "{operation: 1, use_perception: true, target_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.70, y: 0.0, z: 0.368}}}}"
"""
import os

from clearpath_config.clearpath_config import ClearpathConfig
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    setup_path = arg('setup_path')
    namespace = ClearpathConfig(os.path.join(setup_path, 'robot.yaml')).get_namespace()
    moveit_yaml = yaml.safe_load(open(os.path.join(setup_path, 'manipulators', 'config', 'moveit.yaml')))
    kinematics = moveit_yaml[namespace]['move_group']['ros__parameters']['robot_description_kinematics']
    params = {
        'robot_description': xacro.process_file(os.path.join(setup_path, 'robot.urdf.xacro')).toxml(),
        'robot_description_semantic': xacro.process_file(os.path.join(setup_path, 'robot.srdf')).toxml(),
        'robot_description_kinematics': kinematics,
        'use_sim_time': True,
        'gripper_grasp': float(arg('gripper_grasp')),
        'tcp_offset': float(arg('tcp_offset')),
        'observe_height': float(arg('observe_height')),
        'inject_grasp_failures': int(arg('inject_grasp_failures')),
        'verify_holding': arg('verify_holding').lower() == 'true',
        'require_lease': arg('require_lease').lower() == 'true',
        'velocity_scale': float(arg('velocity_scale')),
    }
    return [Node(
        package='ts_manipulation', executable='manipulate_object_server', name='manipulation_server',
        namespace=namespace, output='screen', parameters=[params],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static'), ('joint_states', 'platform/joint_states')],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('setup_path'),
        DeclareLaunchArgument('observe_height', default_value='0.50'),
        DeclareLaunchArgument('gripper_grasp', default_value='0.26'),
        DeclareLaunchArgument('tcp_offset', default_value='0.20'),
        # 시험용 고장 주입: 처음 N번의 집기를 헛집기로 만든다(복구 시험용). 운용에서는 0
        DeclareLaunchArgument('inject_grasp_failures', default_value='0'),
        # 집은 뒤 집게 카메라로 보유를 확인할지. false는 기준값을 잴 때만 쓴다
        DeclareLaunchArgument('verify_holding', default_value='true'),
        # 실행기의 lease 없이는 팔을 움직이지 않는다. false는 시험 하네스가 이 서버를 직접 부를 때만(TS_REQUIRE_LEASE=false)
        DeclareLaunchArgument('require_lease', default_value='true'),
        # 팔의 속도·가속도 배율(MoveIt 최대값 대비). 0.3이던 것을 0.5로 올렸다(조작 1회 45초 안팎 → 단축). 실물에서는 낮춰 시작한다
        DeclareLaunchArgument('velocity_scale', default_value='0.5'),
        OpaqueFunction(function=setup),
    ])
