"""로봇 1대의 작업 수행 노드(amr_bt_node)를 띄운다.

    ros2 launch amr_bt amr_bt.launch.py namespace:=amr_01
    ros2 launch amr_bt amr_bt.launch.py relayed:=true   # 장애 주입기 중계본(/<ns>/fleet/...) 구독
    ros2 launch amr_bt amr_bt.launch.py use_nav2:=true use_docking:=true   # 실제 이동·도킹 액션
    ros2 launch amr_bt amr_bt.launch.py params_file:=amr_bt_battery_restaurant.yaml   # 배터리 실험 (빨리 닳음)

서버 → 로봇: <prefix>/task_assignments, <prefix>/heartbeat (prefix: /fleet, relayed면 fleet)
로봇 → 서버: /fleet/task_assignment_acks, /fleet/task_status, /fleet/robot_states
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bt(context):
    ns = LaunchConfiguration('namespace').perform(context)
    relayed = LaunchConfiguration('relayed').perform(context).lower() == 'true'
    config = os.path.join(get_package_share_directory('amr_bt'), 'config', 'amr_bt.yaml')
    overrides = {
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true',
        'use_nav2': LaunchConfiguration('use_nav2').perform(context).lower() == 'true',
        'use_docking': LaunchConfiguration('use_docking').perform(context).lower() == 'true',
    }
    if relayed:
        overrides['server_topic_prefix'] = 'fleet'
    # amr_bt.yaml 위에 얹을 설정 (배터리 실험 등). 상대 이름이면 amr_bt config/
    # 쉼표로 여럿이면 차례로 얹는다 (예: amr_bt_battery_demo_s3.yaml,amr_bt_handoff.yaml)
    extras = [os.path.join(get_package_share_directory('amr_bt'), 'config', e) if not os.path.isabs(e) else e
              for e in (x.strip() for x in LaunchConfiguration('params_file').perform(context).split(',')) if e]
    return [
        Node(
            package='amr_bt',
            executable='amr_bt_node',
            name='amr_bt',
            namespace=ns,
            parameters=[config, *extras, overrides],
            # 4시간 운용 중 죽으면 다시 띄운다 (12/3 생존 감시). 새 BT는 맡았던 작업을 모르고 IDLE로 보고하므로 관제 서버가
            # 주인 잃은 작업으로 회수해 다시 맡긴다 (fleet_manager assignment.orphan_timeout_s). 배터리 값은 처음 값부터 다시
            # 센다 (시뮬레이션 배터리 모델이 BT 안에 있다: 남은 위험)
            respawn=True, respawn_delay=2.0,
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr_01', description='로봇 네임스페이스 = robot_id'),
        DeclareLaunchArgument(
            'relayed', default_value='false',
            description='true면 장애 주입기 중계본(/<ns>/fleet/...)을 구독한다'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'use_nav2', default_value='false',
            description='true면 MoveTo가 Nav2 navigate_to_pose를 호출한다. false면 자리채움'),
        DeclareLaunchArgument(
            'use_docking', default_value='false',
            description='true면 Dock이 docking/dock(Dock.action)을 호출한다. false면 자리채움'),
        DeclareLaunchArgument(
            'params_file', default_value='',
            description='amr_bt.yaml 위에 얹을 파라미터 파일 (상대 이름이면 amr_bt config/). 배터리 실험: amr_bt_battery_restaurant.yaml'),
        OpaqueFunction(function=_bt),
    ])
