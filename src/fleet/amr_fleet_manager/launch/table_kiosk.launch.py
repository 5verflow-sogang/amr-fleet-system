"""테이블 키오스크 노드 (식당 전체에 하나). 테이블 화면은 dashboard/kiosk.html(rosbridge).

    ros2 launch amr_fleet_manager table_kiosk.launch.py use_sim_time:=true

요청 /kiosk/requests → 작업 /fleet/task_requests, 테이블별 진행 /kiosk/status (amr_fleet_manager/table_kiosk_node.py).
"""

from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'stations_file', default_value='stations_restaurant.yaml',
            description='스테이션 자세 (world). 상대 이름이면 패키지 config/ 아래'),
        DeclareLaunchArgument(
            'kiosk_file', default_value='kiosk_restaurant.yaml',
            description='키오스크 테이블·매장·우선순위. 상대 이름이면 패키지 config/ 아래'),
        DeclareLaunchArgument(
            'map_origin_in_world', default_value='[0.0, 0.0, 0.0]',
            description='world에서 본 map 원점 [x, y, yaw] (실수로). 식당 정답 지도는 map = world'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Gazebo와 함께면 true'),
        DeclareLaunchArgument(
            'cook_s', default_value='-1.0',
            description='매장 조리 시간 [s] (주문 뒤 이만큼 있다 배달 작업을 낸다). 음수면 kiosk_file 값'),
        Node(
            package='amr_fleet_manager',
            executable='table_kiosk',
            parameters=[{
                'stations_file': ParameterValue(LaunchConfiguration('stations_file'), value_type=str),
                'kiosk_file': ParameterValue(LaunchConfiguration('kiosk_file'), value_type=str),
                'map_origin_in_world': ParameterValue(LaunchConfiguration('map_origin_in_world'), value_type=List[float]),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'cook_s': ParameterValue(LaunchConfiguration('cook_s'), value_type=float),
            }],
            output='screen',
        ),
    ])
