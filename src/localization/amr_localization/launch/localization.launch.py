"""위치추정 스택: 지도 서버 + AMCL + EKF 두 개 (D4 A안, docs/api.md 2-1절).

    ros2 launch amr_localization localization.launch.py                          # amr_01, 지도 v0
    ros2 launch amr_localization localization.launch.py use_imu:=false           # IMU 없이 (센서 플러그인 전)
    ros2 launch amr_localization localization.launch.py odom_topic:=wheel/odom   # DiffDrive odom과 겹칠 때 (#35)
    ros2 launch amr_localization localization.launch.py kidnap_recovery:=true    # Kidnapped 감지·복구 노드도

구독 (<ns> = namespace):
    /<ns>/<odom_topic>  nav_msgs/Odometry   휠 오도메트리 (amr_odometry)
    /<ns>/imu/data      sensor_msgs/Imu     IMU 필터 출력 (amr_odometry, use_imu:=true일 때)
    /<ns>/scan          sensor_msgs/LaserScan  스캔 필터 출력 (AMCL)
    /map                nav_msgs/OccupancyGrid  지도 (start_map_server:=true면 여기서 띄움)
    /map_loc            nav_msgs/OccupancyGrid  AMCL 전용 위치추정 지도 (loc_map을 주면 AMCL이 /map 대신 이것을 본다)
발행:
    /<ns>/amcl_pose          AMCL 추정 (ekf_global 입력)
    /<ns>/odometry/local     ekf_local 출력, odom 기준
    /<ns>/odometry/filtered  ekf_global 출력, map 기준 (위치 오차 KPI 측정 대상)
    /tf                      map → <ns>/odom (ekf_global), <ns>/odom → <ns>/base_footprint (ekf_local)
    kidnap_recovery:=true면 /<ns>/kidnap_recovery/state(tracking·settling·rotating·failed), /<ns>/kidnap_recovery/match_ratio,
                    탐색 중에만 /<ns>/<recovery_cmd_vel_topic> (기본 cmd_vel_recovery, 안전 노드 앞에서 합친다)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# lifecycle_manager가 관리 노드의 생존 신호(bond)를 기다리는 시간. 기본 4 s면 5대가 함께 뜰 때 CPU가 밀려
# 살아 있는 amcl·map_server를 죽었다고 보고 꺼 버린다 (amr_bringup nav2.launch.py와 같은 값, 11/6)
BOND_TIMEOUT_S = 30.0


def recovery_parameters(share, profile, loc_map):
    """kidnap_recovery 노드 파라미터 파일·지도. 식당은 kidnap_recovery_restaurant.yaml을 얹는다(임계값·회전 끔 근거는 그 파일).
    일치율은 AMCL과 같은 지도로 잰다: 위치추정 지도가 있으면 /map_loc (경로 지도는 LiDAR 단면과 모양이 다르다)"""
    files = [os.path.join(share, 'config', 'kidnap_recovery.yaml')]
    if profile != 'warehouse':
        files.append(os.path.join(share, 'config', f'kidnap_recovery_{profile}.yaml'))
    return files + [{'map_topic': '/map_loc' if loc_map else '/map'}]


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def _localization(context):
    share = get_package_share_directory('amr_localization')
    ekf_config = os.path.join(share, 'config', 'ekf.yaml')
    amcl_config = os.path.join(share, 'config', 'amcl.yaml')
    # 몸체 프로필 덧씌움 (식당: 빔 건너뛰기). warehouse는 amcl.yaml 그대로
    profile = LaunchConfiguration('profile').perform(context)
    amcl_overlay = [os.path.join(share, 'config', f'amcl_{profile}.yaml')] if profile != 'warehouse' else []

    ns = LaunchConfiguration('namespace').perform(context)
    prefix = f'{ns}/' if ns else ''
    use_sim_time = _is_true(context, 'use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    # TF 프레임 이름에는 로봇 접두어가 붙는다 (docs/api.md TF 트리). map은 로봇들이 같이 쓴다
    frames = {
        'map_frame': 'map',
        'odom_frame': prefix + 'odom',
        'base_link_frame': prefix + 'base_footprint',
    }
    initial = [float(LaunchConfiguration(k).perform(context)) for k in ('initial_x', 'initial_y', 'initial_yaw')]
    inputs = {'odom0': odom_topic}
    if _is_true(context, 'use_imu'):
        inputs['imu0'] = imu_topic

    # 경로 지도(/map)와 LiDAR가 보는 모양이 다르면 AMCL만 따로 위치추정 지도(/map_loc)를 본다 (식당: 경로 지도는 충돌 상자를
    # 바닥~상판 통째로 칠해 테이블 다리 점이 덩어리 안 어디에 떨어져도 맞다고 봐 10~20 cm 미끄러진다, driving-budget.md)
    loc_map = LaunchConfiguration('loc_map').perform(context).strip()
    actions = []
    if _is_true(context, 'start_map_server'):
        servers = [Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{
                'yaml_filename': LaunchConfiguration('map').perform(context),
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        )]
        if loc_map:
            servers.append(Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server_loc',
                parameters=[{'yaml_filename': loc_map, 'topic_name': 'map_loc', 'use_sim_time': use_sim_time}],
                output='screen',
            ))
        actions += servers + [
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_map',
                parameters=[{'use_sim_time': use_sim_time, 'autostart': True,
                             'node_names': ['map_server'] + (['map_server_loc'] if loc_map else []),
                             'bond_timeout': BOND_TIMEOUT_S}],
                output='screen',
            ),
        ]

    actions += [
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            namespace=ns,
            parameters=[amcl_config] + amcl_overlay + [{
                'use_sim_time': use_sim_time,
                'base_frame_id': prefix + 'base_footprint',
                'odom_frame_id': prefix + 'odom',
                # 초기 위치는 map 기준. 기본값은 기본 스폰 위치 world (0, 1.5, 0)을 지도 v2 0.025 m의
                # 정렬 원점 map_origin_in_world [-0.0439, 1.4712, -0.00088]로 바꾼 값이다 (10/12 회의 B안, #242)
                'initial_pose.x': initial[0],
                'initial_pose.y': initial[1],
                'initial_pose.yaw': initial[2],
            }] + ([{'map_topic': '/map_loc'}] if loc_map else []),
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            namespace=ns,
            parameters=[{'use_sim_time': use_sim_time, 'autostart': True, 'node_names': ['amcl'],
                         'bond_timeout': BOND_TIMEOUT_S}],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_local',
            namespace=ns,
            parameters=[ekf_config, frames, inputs, {
                'use_sim_time': use_sim_time,
                'world_frame': frames['odom_frame'],
            }],
            # 두 EKF가 같은 네임스페이스라 출력 이름을 나눈다
            remappings=[('odometry/filtered', 'odometry/local')],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_global',
            namespace=ns,
            parameters=[ekf_config, frames, inputs, {
                'use_sim_time': use_sim_time,
                'world_frame': frames['map_frame'],
                'pose0': 'amcl_pose',
                # AMCL 초기 위치에서 시작한다. 안 주면 (0, 0)에서 시작해 첫 amcl_pose와 반반 섞이고, AMCL은
                # update_min_d(0.1 m)만큼 움직이기 전엔 다시 안 보내서 원점에서 먼 로봇이 절반 위치로 튄다
                # (fleet_stack: 초기 (21.05, -20.52) → 첫 주행 (10.6, -10.4))
                'initial_state': [initial[0], initial[1], 0.0, 0.0, 0.0, initial[2]] + [0.0] * 9,
            }],
            output='screen',
        ),
    ]
    if _is_true(context, 'kidnap_recovery'):
        actions.append(Node(
            package='amr_localization',
            executable='kidnap_recovery',
            name='kidnap_recovery',
            namespace=ns,
            parameters=recovery_parameters(share, profile, loc_map) + [{
                'use_sim_time': use_sim_time,
                'base_frame': 'base_footprint',
                'cmd_vel_topic': LaunchConfiguration('recovery_cmd_vel_topic').perform(context),
                'events_file': LaunchConfiguration('recovery_events_file').perform(context),
            }],
            output='screen',
        ))
    return actions


def generate_launch_description():
    default_map = os.path.join(
        get_package_share_directory('amr_mapping'), 'maps', 'warehouse_v2_0025.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr_01', description='로봇 네임스페이스'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=default_map, description='지도 yaml (map_server)'),
        DeclareLaunchArgument(
            'profile', default_value='warehouse', choices=['warehouse', 'restaurant'],
            description='AMCL 프로필. restaurant면 config/amcl_restaurant.yaml(빔 건너뛰기)을 amcl.yaml 위에 얹는다'),
        DeclareLaunchArgument(
            'loc_map', default_value='',
            description='AMCL 전용 위치추정 지도 yaml. 주면 /map_loc으로 띄우고 AMCL이 그것을 본다 (비우면 /map)'),
        DeclareLaunchArgument(
            'start_map_server', default_value='true',
            description='지도 서버를 여기서 띄울지. 로봇 여러 대면 한 번만 띄우고 나머지는 false'),
        DeclareLaunchArgument(
            'odom_topic', default_value='odom',
            description='휠 오도메트리 토픽 (상대 이름). DiffDrive odom과 겹치면 wheel/odom (#35)'),
        DeclareLaunchArgument('imu_topic', default_value='imu/data', description='IMU 토픽 (상대 이름)'),
        DeclareLaunchArgument(
            'use_imu', default_value='true',
            description='EKF에 IMU를 넣을지. IMU가 없는 환경(센서 플러그인 전, sandbox)에서는 false'),
        DeclareLaunchArgument(
            'kidnap_recovery', default_value='false',
            description='Kidnapped 감지·복구 노드. 켜면 위치를 잃었을 때 재초기화·회전한다 (localization.md 4절). '
                        'profile:=restaurant면 config/kidnap_recovery_restaurant.yaml을 얹는다 (회전 없음)'),
        DeclareLaunchArgument(
            'recovery_cmd_vel_topic', default_value='cmd_vel_recovery',
            description='복구 회전 속도 토픽 (상대 이름). 안전 노드 앞에서 내비보다 우선해 합친다'),
        DeclareLaunchArgument('recovery_events_file', default_value='', description='복구 이벤트 CSV (비우면 안 씀)'),
        DeclareLaunchArgument('initial_x', default_value='0.0439', description='AMCL 초기 위치 x (map 기준) [m]'),
        DeclareLaunchArgument('initial_y', default_value='0.0288', description='AMCL 초기 위치 y (map 기준) [m]'),
        DeclareLaunchArgument('initial_yaw', default_value='0.00088', description='AMCL 초기 방향 (map 기준) [rad]'),
        OpaqueFunction(function=_localization),
    ])
