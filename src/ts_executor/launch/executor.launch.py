"""로봇 한 대의 로컬 작업 실행기를 띄운다 (/<robot>/execute_local_task, 운송 로봇은 /<robot>/load_state도).

같은 계층의 최종 구동 게이트(drive_gate)는 로봇이 있는 동안 늘 떠 있어야 하므로 scripts/sim_fleet.sh가 띄운다.
사용: ros2 launch ts_executor executor.launch.py namespace:=robot_1 role:=manipulator
      ros2 launch ts_executor executor.launch.py namespace:=robot_2 role:=transport
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace'),
        DeclareLaunchArgument('role'),
        # false는 시험 하네스가 작업 관리 없이 실행기를 직접 부를 때만(TS_REQUIRE_ASSIGNMENT=false). 운용에서는 true
        DeclareLaunchArgument('require_assignment', default_value='true'),
        # 시뮬레이션 시계를 쓰지 않는다: 시계가 멈춰도 감시는 계속돼야 한다(내부 시간은 모두 벽시계 기준)
        Node(package='ts_executor', executable='task_executor', name='task_executor',
             namespace=LaunchConfiguration('namespace'), output='screen',
             parameters=[{'role': LaunchConfiguration('role'),
                          'require_assignment': ParameterValue(LaunchConfiguration('require_assignment'), value_type=bool)}]),
    ])
