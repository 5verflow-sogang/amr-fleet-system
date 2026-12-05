"""구역 진입 처리 노드. 로봇 네임스페이스 안에서 띄운다.

    ros2 launch amr_zone_client zone_client.launch.py namespace:=amr_01 robot_id:=amr_01
    # amr_bringup(시뮬레이션): 시계는 시뮬레이션 시간
    ros2 launch amr_zone_client zone_client.launch.py namespace:=amr_02 robot_id:=amr_02 use_sim_time:=true
    # 식당 서빙 로봇: zone_client.yaml 뒤에 zone_client_restaurant.yaml(차체 0.565 x 0.537 m)을 얹는다
    ros2 launch amr_zone_client zone_client.launch.py profile:=restaurant
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PROFILES = ('warehouse', 'restaurant')


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('amr_zone_client'), 'config')
    config = os.path.join(config_dir, 'zone_client.yaml')
    # profile마다 얹는 파일 (warehouse는 zone_client.yaml 값 그대로라 내용 없는 덮개)
    profile_config = PathJoinSubstitution([config_dir, ['zone_client_', LaunchConfiguration('profile'), '.yaml']])
    # 좌석 띠 속도 (식당 시연 스위치, 기본 끔): 켜면 식당 좌석 파일, 끄면 빈 값 (노드가 아무것도 안 한다)
    seat_file = os.path.join(config_dir, 'seat_areas_restaurant.yaml')
    seat_areas_file = PythonExpression(["'", seat_file, "' if '", LaunchConfiguration('seat_speed'), "' == 'true' else ''"])
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr_01', description='로봇 네임스페이스'),
        DeclareLaunchArgument('robot_id', default_value='amr_01', description='ZoneRequest.robot_id'),
        DeclareLaunchArgument(
            'zones_file', default_value='', description='zones.yaml 경로 (서버와 같은 파일)'),
        DeclareLaunchArgument(
            'cmd_vel_out_topic', default_value='cmd_vel_zone_limited',
            description='구역 속도 제한 출력. 안전 노드(amr_safety)가 없으면 cmd_vel'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='서버 lease와 같은 시계로 비교하려면 시뮬레이션 시간(true)'),
        DeclareLaunchArgument(
            'zones_frame', default_value='',
            description='zones.yaml area_world의 좌표계. 시뮬레이션은 world (TF map ← world로 바꿔 쓴다). 비우면 map 그대로'),
        DeclareLaunchArgument(
            'stop_margin_m', default_value='0.5',
            description='허가 없이 서는 자리: 구역 경계 이만큼 앞 [m] (config stop_margin_m을 덮어쓴다, 기본값은 같다). '
                        '식당은 1.0 - 0.5면 기다리는 로봇이 통로 출구 길목에 서서 안의 로봇이 못 나온다 (11/28 headon_auto)'),
        DeclareLaunchArgument(
            'profile', default_value='warehouse', choices=list(PROFILES),
            description='restaurant면 zone_client_restaurant.yaml(서빙 로봇 차체, 대치 양보 뒤 확인)을 얹는다. '
                        'amr_bringup body:=serving이 넘긴다'),
        DeclareLaunchArgument(
            'seat_speed', default_value='false', choices=['true', 'false'],
            description='식당 좌석 띠 속도: 좌석까지 틈으로 정한 상한을 Nav2 speed_limit으로 (seat_speed.py). 시연 판만 켠다'),
        Node(
            package='amr_zone_client',
            executable='zone_client_node',
            name='zone_client',
            namespace=LaunchConfiguration('namespace'),
            parameters=[config, profile_config, {
                'robot_id': LaunchConfiguration('robot_id'),
                'zones_file': LaunchConfiguration('zones_file'),
                'cmd_vel_out_topic': LaunchConfiguration('cmd_vel_out_topic'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'zones_frame': LaunchConfiguration('zones_frame'),
                'stop_margin_m': ParameterValue(LaunchConfiguration('stop_margin_m'), value_type=float),
                'seat_areas_file': ParameterValue(seat_areas_file, value_type=str),
            }],
            output='screen',
        ),
    ])
