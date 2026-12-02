"""고정 카메라(CCTV) 사람 인식 노드. 이미지 → /fleet/cctv_people (카메라별 CctvPeople), /fleet/cctv_status.

    ros2 launch amr_cctv_perception cctv.launch.py                       # 식당 천장 CCTV 다섯 대 (config/cctv.yaml)
    ros2 launch amr_cctv_perception cctv.launch.py camera_ids:=cctv_s calibration_file:=/path/cams.yaml

카메라 보정 파일을 비우면 amr_gazebo config/cctv_cameras_restaurant.yaml(카메라를 스폰하는 바로 그 파일)을 쓴다.
카메라 스폰은 하지 않는다 (amr_gazebo demo_cameras.launch.py 또는 amr_bringup system.launch.py congestion_source:=cctv).
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    calibration = arg('calibration_file')
    if not calibration:
        try:
            calibration = os.path.join(get_package_share_directory('amr_gazebo'), 'config',
                                       'cctv_cameras_restaurant.yaml')
        except PackageNotFoundError:
            raise ValueError('amr_gazebo가 없다: calibration_file을 직접 준다')
    config = os.path.join(get_package_share_directory('amr_cctv_perception'), 'config', 'cctv.yaml')
    overrides = {
        'calibration_file': calibration,
        'use_sim_time': arg('use_sim_time').lower() == 'true',
    }
    if arg('camera_ids'):
        overrides['camera_ids'] = [c.strip() for c in arg('camera_ids').split(',') if c.strip()]
    if arg('device'):
        overrides['model.device'] = arg('device')
    return [Node(package='amr_cctv_perception', executable='cctv_node', name='cctv_perception',
                 parameters=[config, *([arg('params_file')] if arg('params_file') else []), overrides],
                 output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_ids', default_value='',
                              description='쓸 카메라 (쉼표로 구분, 보정 파일의 이름). 비우면 config/cctv.yaml (천장 다섯 대)'),
        DeclareLaunchArgument(
            'calibration_file', default_value='',
            description='카메라 보정 yaml (자세·화각 또는 바닥 대응점). 비우면 amr_gazebo cctv_cameras_restaurant.yaml'),
        DeclareLaunchArgument('device', default_value='', description='추론 장치 cpu / cuda:0. 비우면 config/cctv.yaml (cpu)'),
        DeclareLaunchArgument('params_file', default_value='', description='config/cctv.yaml 위에 얹을 파라미터 파일'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_node),
    ])
