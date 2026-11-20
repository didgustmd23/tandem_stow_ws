"""정밀 정차 액션 서버를 로봇 namespace에서 실행한다 (/<robot>/dock_at_pose).

위치 추정(지도 서버 + AMCL, scripts/nav.sh)이 떠 있어야 map→base_link 변환을 받을 수 있다.
사용: ros2 launch ts_docking docking.launch.py namespace:=robot_1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace'),
        Node(
            package='ts_docking', executable='precision_dock_server', name='precision_dock_server',
            namespace=LaunchConfiguration('namespace'), output='screen',
            parameters=[{'use_sim_time': True}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
    ])
