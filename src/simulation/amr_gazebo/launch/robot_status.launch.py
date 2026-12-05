"""로봇 위 상태 표시를 켠다: 상태 표시 시스템(amr_robot_status)을 붙인 빈 모델 하나를 스폰한다.

    ros2 launch amr_gazebo robot_status.launch.py            # system.launch.py robot_status:=true가 부른다

시스템 하나가 이름이 amr_NN인 로봇 모두에 머리 위 화면·몸 LED·쟁반 불을 붙이고, 관제 토픽(/fleet/robot_states,
/fleet/task_status, /fleet/task_assignments, /fleet/task_table, /<robot>/stop_reason)으로 바꾼다. 로봇별 프로세스는 없다.
force:='amr_01:unload_food:t05;amr_02:charging::64'면 ROS 없이 상태를 고정한다 (정지 화면).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def plugin_sdf(config, textures, force=''):
    force_tag = f'<force>{force}</force>' if force else ''
    return (
        '<sdf version="1.8"><model name="robot_status_display"><static>true</static><link name="link"/>'
        '<plugin filename="amr_robot_status" name="amr_gazebo::RobotStatusDisplay">'
        f'<config>{config}</config><textures>{textures}</textures>{force_tag}'
        '</plugin></model></sdf>')


def _spawn(context):
    share = get_package_share_directory('amr_gazebo')
    config = LaunchConfiguration('config').perform(context) or os.path.join(
        share, 'config', 'robot_status_display.yaml')
    textures = os.path.join(share, 'models', 'robot_status', 'materials', 'textures')
    sdf = plugin_sdf(config, textures, LaunchConfiguration('force').perform(context))
    return [Node(package='ros_gz_sim', executable='create', arguments=['-name', 'robot_status_display', '-string', sdf],
                 output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='', description='설정 yaml (비우면 config/robot_status_display.yaml)'),
        DeclareLaunchArgument('force', default_value='', description='상태 고정 (정지 화면용). 비우면 관제 토픽'),
        OpaqueFunction(function=_spawn),
    ])
