"""실행 중인 Gazebo에 동적 장애물을 스폰하고 움직인다 (config/dynamic_obstacles.yaml).

    ros2 launch amr_gazebo dynamic_obstacles.launch.py                    # yaml의 5개 전부
    ros2 launch amr_gazebo dynamic_obstacles.launch.py only:=forklift_1   # 1개만 (쉼표로 여러 개)
    ros2 launch amr_gazebo dynamic_obstacles.launch.py seed:=42           # 속도·무작위 경로 재현
    ros2 launch amr_gazebo dynamic_obstacles.launch.py config:=<직원.yaml> name:=staff_obstacles   # 두 번째 파일을 같이 띄울 때

ROS 토픽 (<id> = yaml의 id):
    /dynamic_obstacles/<id>/ground_truth/odom  nav_msgs/Odometry  Gazebo → ROS (진짜 위치·속도, frame "world", 평가 전용)
    /dynamic_obstacles/<id>/cmd_vel            geometry_msgs/Twist ROS → Gazebo (dynamic_obstacles_node가 낸다)
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from amr_gazebo.guest_actor_sdf import actor_sdf

# yaml의 type → models/ 안의 모델
MODELS = {'worker': 'dynamic_worker', 'forklift': 'dynamic_forklift', 'robot': 'dynamic_robot',
          'customer': 'dynamic_customer'}


def _obstacles(context):
    share = get_package_share_directory('amr_gazebo')
    config = LaunchConfiguration('config').perform(context) \
        or os.path.join(share, 'config', 'dynamic_obstacles.yaml')
    only = [s.strip() for s in LaunchConfiguration('only').perform(context).split(',') if s.strip()]
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    name = LaunchConfiguration('name').perform(context)
    # actor: 손님(type customer)을 보이지 않는 몸 + 걷고 앉는 사람(actor)으로 (models/guest_actor, 궤적은 그대로).
    # 손님 파일에 look('<몸><k>', 섞은 손님)이 있는 손님만 그 몸 — 없으면 남자 8가지 (guest_actor_sdf)
    look = LaunchConfiguration('guest_look').perform(context)
    if look not in ('mesh', 'actor'):
        raise ValueError(f'guest_look은 mesh 또는 actor: {look!r}')

    with open(config, encoding='utf-8') as f:
        specs = yaml.safe_load(f)['obstacles']
    if only:
        specs = [s for s in specs if s['id'] in only]

    actions, bridge_args, remappings = [], [], []
    # 앉은 손님 겉모습 스위치 둘 (기본 끔, 시나리오가 판 인자로 켬 — 12/5 총괄 '시연 스위치는 시나리오 한 곳'):
    #   seat_snap 의자 자리에 그리기(라이다 정강이 점도 최대 약 11 cm 옮김) · lively 앉은 동작 섞기(다리 그대로)
    seat_snap = LaunchConfiguration('seat_snap').perform(context).lower() == 'true'
    lively = LaunchConfiguration('lively').perform(context).lower() == 'true'
    n_actor = 0
    for spec in specs:
        oid, spawn = spec['id'], spec['spawn']
        model = MODELS[spec['type']]
        if look == 'actor' and spec['type'] == 'customer':
            model = 'dynamic_customer_body'
            n_actor += 1
            actions.append(Node(package='ros_gz_sim', executable='create',
                                arguments=['-string', actor_sdf(oid, look=spec.get('look'), seat_snap=seat_snap, lively=lively),
                                           '-name', f'{oid}_look'],
                                output='screen'))
        actions.append(Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-file', os.path.join(share, 'models', model, 'model.sdf'),
                '-name', oid,
                '-x', str(spawn['x']), '-y', str(spawn['y']), '-z', '0.0',
                '-Y', str(spawn.get('yaw', 0.0)),
            ],
            output='screen',
        ))
        bridge_args += [
            f'/model/{oid}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            f'/model/{oid}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        ]
        remappings += [
            (f'/model/{oid}/cmd_vel', f'/dynamic_obstacles/{oid}/cmd_vel'),
            (f'/model/{oid}/odometry', f'/dynamic_obstacles/{oid}/ground_truth/odom'),
        ]

    if n_actor:   # 판 관문 줄 (stack.log): 시나리오 스위치가 실제로 켜졌나
        actions.append(LogInfo(msg=f'guest_actor: seat_snap={"on" if seat_snap else "off"} '
                                   f'lively={"on" if lively else "off"} (손님 {n_actor})'))
    return actions + [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=f'{name}_bridge',
            arguments=bridge_args,
            remappings=remappings,
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='amr_gazebo',
            executable='dynamic_obstacles_node.py',
            name=name,
            parameters=[{
                'config': config,
                'seed': int(LaunchConfiguration('seed').perform(context)),
                # 로봇 근처면 손님이 선다 (0이면 끔). 볼 로봇: 쉼표로 구분한 네임스페이스
                'keep_away_m': float(LaunchConfiguration('keep_away_m').perform(context)),
                'keep_away_robots': [r.strip() for r in LaunchConfiguration('keep_away_robots').perform(context).split(',')
                                     if r.strip()] or [''],
                'only': only or [''],
                'avoid_peers': LaunchConfiguration('avoid_peers').perform(context).lower() == 'true',
                'free_map': LaunchConfiguration('free_map').perform(context),
                'yield_overrides': LaunchConfiguration('yield_overrides').perform(context),
                'natural_facing': LaunchConfiguration('natural_facing').perform(context).lower() == 'true',
                'robot_detour': LaunchConfiguration('robot_detour').perform(context).lower() == 'true',
                # actor 손님: 앉은 손님 몸을 이만큼 내려 actor 시스템에 앉음을 알린다 (amr_guest_actor seated_z -0.015)
                'seated_dip_m': 0.03 if look == 'actor' else 0.0,
                # realism handoff: 손님이 일어나 음식을 받고 빈 그릇을 올리며 /fleet/handoff_done을 낸다 (amr_gazebo.handoff_story)
                'handoff_stations_file': LaunchConfiguration('handoff_stations_file').perform(context),
                # realism handoff(가까이서 찍는 시연 판)에서만: 앉은 손님이 의자 위에서 몸을 돌리거나 앉은 채 미끄러지지 않는다
                'seated_still': bool(LaunchConfiguration('handoff_stations_file').perform(context)),
                # 같은 시연 판에서만: 사람처럼 걷기 (손님끼리 비켜 걷기·로봇 앞 서기 여유 간격, dynamic_obstacles_node)
                'natural_walk': (bool(LaunchConfiguration('handoff_stations_file').perform(context))
                                 if LaunchConfiguration('natural_walk').perform(context).lower() == 'auto'
                                 else LaunchConfiguration('natural_walk').perform(context).lower() == 'true'),
                'handoff_robots': [r.strip() for r in LaunchConfiguration('handoff_robots').perform(context).split(',')
                                   if r.strip()] or [''],
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value='',
            description='장애물 yaml 경로. 비우면 config/dynamic_obstacles.yaml'),
        DeclareLaunchArgument(
            'only', default_value='',
            description='움직일 장애물 id (쉼표로 구분). 비우면 전부'),
        DeclareLaunchArgument(
            'seed', default_value='0',
            description='속도·무작위 경로 seed. 0이면 실행마다 무작위'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'handoff_stations_file', default_value='',
            description='realism handoff 정차 자리 파일. 주면 손님이 음식·빈 그릇을 주고받고 /fleet/handoff_done을 낸다. 비우면 끔'),
        DeclareLaunchArgument(
            'handoff_robots', default_value='amr_01,amr_02,amr_03,amr_04,amr_05',
            description='realism handoff: /fleet/task_status를 볼 로봇 이름 (쉼표)'),
        DeclareLaunchArgument(
            'keep_away_m', default_value='0.0',
            description='로봇 중심이 이 반경 [m] 안이고 그쪽으로 걷는 중이면 장애물이 선다. 0이면 끔'),
        DeclareLaunchArgument(
            'keep_away_robots', default_value='',
            description='keep_away_m에서 볼 로봇 네임스페이스 (쉼표로 구분, 예: amr_01,amr_02). 비우면 끔'),
        DeclareLaunchArgument(
            'avoid_peers', default_value='false',
            description='손님끼리 본다: 앞에 다른 장애물이 있으면 서고, 비킬 때 다른 장애물 자리를 피한다 (다른 이동 노드 것 포함)'),
        DeclareLaunchArgument(
            'free_map', default_value='',
            description='지도 yaml (map = world인 지도만). 주면 움직이는 로봇에 길을 비킬 때 비킬 쪽이 막혔으면 선다. 비우면 안 본다'),
        DeclareLaunchArgument(
            'yield_overrides', default_value='',
            description='손님 몇 명의 비키기를 바꾼다: id=patience|announce|never[:stubborn_s], 쉼표로 구분 '
                        '(예: routine_03=announce,routine_07=never:120). 비우면 yaml 그대로'),
        DeclareLaunchArgument(
            'natural_walk', default_value='auto',
            description='손님끼리 사람처럼 걷기(peer_steer·keep_away_hold·walk_gait). auto = 음식 주고받기 판(handoff_stations_file)에서만 켬, '
                        'true/false = 강제 (같은 SHA 켬/끔 비교 판용)'),
        DeclareLaunchArgument(
            'seat_snap', default_value='false',
            description='guest_look actor: 앉은 손님을 0.25 m 안 의자 자리에 그린다 (겉모습). gpu_lidar가 actor 메시를 보므로 '
                        '켜면 정강이 라이다 점이 최대 약 11 cm 옮겨진다 — 기본 끔, 시연 시나리오(demo_s3_story)만 켬'),
        DeclareLaunchArgument(
            'lively', default_value='false',
            description='guest_look actor: 앉은 손님마다 박자·위상을 다르게, 앉음을 먹기·대화·쉬기로 섞는다 (다리 그대로). '
                        '기본 끔, 시연 시나리오(demo_s3_story)만 켬'),
        DeclareLaunchArgument(
            'robot_detour', default_value='false',
            description='손님이 물러난 뒤 멈춘 로봇이 3 s 넘게 길을 막으면 로봇 옆을 0.8 m 넘게 띄워 돌아간다 '
                        '(obstacle_motion robot_detour). false면 로봇이 떠날 때까지 기다린다. 로봇 주변 사람 배치가 바뀌어(① 영향) '
                        '켬/끔 비교 뒤 켠다'),
        DeclareLaunchArgument(
            'natural_facing', default_value='false',
            description='손님(type customer) 몸 방향을 사람처럼 (amr_gazebo.guest_facing, 궤적은 그대로). false면 예전 body_twist'),
        DeclareLaunchArgument(
            'guest_look', default_value='mesh',
            description='손님 겉모습: mesh(서 있는 메시 하나, 예전) / actor(걷기·서기·앉기 애니메이션 사람 8가지, '
                        '몸 충돌체·움직임은 같다. models/guest_actor)'),
        DeclareLaunchArgument(
            'name', default_value='dynamic_obstacles',
            description='이동 노드 이름 (브리지는 <name>_bridge). 파일 두 개(손님·직원)를 같이 띄울 때 하나를 바꾼다'),
        OpaqueFunction(function=_obstacles),
    ])
