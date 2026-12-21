"""장애물 추적 노드. 기본은 LiDAR 스캔 입력. use_synthetic:=true면 시험용 측정 발행기를 함께 띄우고 그 측정을 쓴다.

profile:=restaurant(amr_bringup body:=serving)면 tracking.yaml 뒤에 tracking_restaurant.yaml을 얹어 서빙 로봇 몸으로 TTC를
낸다. 기본 warehouse는 tracking.yaml 그대로다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


PROFILES = ('warehouse', 'restaurant')


def config_files(profile):
    """추적 노드 설정 파일 목록. ROS2 Node parameters는 나중 파일이 이긴다."""
    config_dir = os.path.join(get_package_share_directory('amr_tracking'), 'config')
    configs = [os.path.join(config_dir, 'tracking.yaml')]
    if profile == 'restaurant':
        configs.append(os.path.join(config_dir, 'tracking_restaurant.yaml'))
    return configs


def _tracking(context):
    configs = config_files(LaunchConfiguration('profile').perform(context))
    return [Node(
        package='amr_tracking', executable='tracking_node', name='tracking',
        namespace=LaunchConfiguration('namespace'),
        parameters=configs + [{
            # 시험용 측정 발행기를 쓰면 스캔 대신 PoseArray 측정을 받는다
            'measurement_source': PythonExpression([
                "'poses' if '", LaunchConfiguration('use_synthetic'),
                "' == 'true' else 'scan'"]),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        output='screen'),
        Node(
        package='amr_tracking', executable='synthetic_obstacles_node',
        name='synthetic_obstacles', namespace=LaunchConfiguration('namespace'),
        parameters=configs, output='screen',
        condition=IfCondition(LaunchConfiguration('use_synthetic')))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_synthetic', default_value='false',
            description='LiDAR 스캔 대신 시험용 장애물 측정(PoseArray) 발행·구독'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        # 로봇 네임스페이스 (amr_bringup이 로봇마다 namespace:=<이름>으로 넘긴다)
        DeclareLaunchArgument('namespace', default_value='amr_01'),
        DeclareLaunchArgument(
            'profile', default_value='warehouse', choices=list(PROFILES),
            description='restaurant면 tracking_restaurant.yaml을 얹는다 (서빙 로봇 몸체 TTC)'),
        OpaqueFunction(function=_tracking),
    ])
