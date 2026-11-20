"""로봇 한 대의 전원 노드를 띄운다: 모의 배터리 + 저전력 감시.

  /<robot>/battery_state, /<robot>/battery_low, /<robot>/battery/charge(액션), /<robot>/battery/reset(서비스)

사용: ros2 launch ts_power power.launch.py namespace:=robot_2 charger_x:=-5.5 charger_y:=-3.3 [initial_percent:=25.0]
충전 자리는 그 로봇의 대기 위치(home)다. 소모·충전 속도와 임계값은 개발 초깃값이다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def number(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def generate_launch_description():
    ns = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace'),
        DeclareLaunchArgument('initial_percent', default_value='100.0'),
        DeclareLaunchArgument('charger_x'),
        DeclareLaunchArgument('charger_y'),
        # 위치 추정 오차(10~30 cm)를 감안한 허용 반경
        DeclareLaunchArgument('charger_radius', default_value='0.8'),
        Node(package='ts_power', executable='battery_sim', name='battery_sim', namespace=ns, output='screen',
             parameters=[{'use_sim_time': True, 'initial_percent': number('initial_percent'),
                          'idle_drain_per_sec': 0.01, 'drain_per_meter': 0.15, 'charge_per_sec': 2.0,
                          'charger_x': number('charger_x'), 'charger_y': number('charger_y'),
                          'charger_radius': number('charger_radius')}]),
        Node(package='ts_power', executable='battery_monitor', name='battery_monitor', namespace=ns, output='screen',
             parameters=[{'use_sim_time': True, 'low_threshold': 30.0, 'recover_threshold': 60.0}]),
    ])
