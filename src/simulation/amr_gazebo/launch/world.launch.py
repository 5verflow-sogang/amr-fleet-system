"""물류센터 월드를 Gazebo Fortress로 띄운다.

    ros2 launch amr_gazebo world.launch.py              # GUI 포함
    ros2 launch amr_gazebo world.launch.py gui:=false   # 서버만

models/ 경로는 package.xml의 gazebo_model_path export로 ros_gz_sim이 자동 등록한다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from amr_gazebo import realism_world


def _launch_gazebo(context):
    pkg_share = get_package_share_directory('amr_gazebo')

    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(pkg_share, 'worlds', world)

    # realism:=handoff,staff,kiosk,... — 사람·물건을 붙인 월드를 /tmp에 만들어 띄운다 (amr_gazebo/realism_world.py, 기본 off = 원래 월드)
    realism = LaunchConfiguration('realism').perform(context)
    opts = realism_world.parse(realism)
    robots = [r for r in LaunchConfiguration('realism_robots').perform(context).split(',') if r]
    world = realism_world.write(world, realism, robots, '/tmp/amr_realism',
                                LaunchConfiguration('realism_stations').perform(context))

    gz_args = f'{world} -r -v {LaunchConfiguration("verbosity").perform(context)}'
    if LaunchConfiguration('gui').perform(context).lower() != 'true':
        gz_args += ' -s'

    extra = [LogInfo(msg=line) for line in realism_world.log_lines(opts, world)]   # 판 관문이 realism 항목을 센다
    if opts.get('follow'):                       # 따라가는 카메라 사진을 ROS로 (녹화용)
        extra.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='realism_follow_bridge',
                          arguments=[f'{realism_world.FOLLOW_TOPIC}@sensor_msgs/msg/Image[ignition.msgs.Image'], output='screen'))
    return extra + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='warehouse.sdf',
            description='worlds/ 안의 파일 이름 또는 절대 경로'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='false면 GUI 없이 서버만 실행'),
        DeclareLaunchArgument(
            'verbosity', default_value='2',
            description='Gazebo 로그 레벨 (0~4)'),
        DeclareLaunchArgument(
            'realism', default_value='off',
            description='시연 월드 사람·물건 층 (쉼표): handoff,staff,kiosk,follow=<로봇>. off면 원래 월드. '
                        '항목별 라이다·CCTV·RTF·판 연동 영향은 amr_gazebo/realism_world.py 머리말'),
        DeclareLaunchArgument(
            'realism_stations', default_value='',
            description='realism handoff·kiosk 정차 자리 파일 (stations_restaurant.yaml 절대 경로, system.launch가 넘김)'),
        DeclareLaunchArgument(
            'realism_robots', default_value='amr_01,amr_02,amr_03,amr_04,amr_05',
            description='realism handoff: 쟁반 음식을 붙일 로봇 이름'),
        OpaqueFunction(function=_launch_gazebo),
        DeclareLaunchArgument(
            'clock_rate_hz', default_value='200.0',
            description='ROS /clock 발행 속도. Gazebo는 물리 스텝(1 ms)마다 내지만 노드마다 받으면 CPU를 크게 먹는다'),
        # 시뮬레이션 시간을 ROS로 넘긴다. 다른 노드는 use_sim_time:=true로 이 시간을 쓴다.
        # Gazebo 시계(약 1000 Hz)는 /clock_raw로 받아 clock_throttle이 clock_rate_hz로 줄여 /clock에 낸다
        # (use_sim_time 노드 전부가 1000 Hz 시계를 받아 GCP 5대에서 16코어를 다 썼다, amr_gazebo/clock_throttle.py)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
            remappings=[('/clock', '/clock_raw')],
            output='screen',
        ),
        Node(
            package='amr_gazebo',
            executable='clock_throttle_node.py',
            name='clock_throttle',
            parameters=[{'rate_hz': ParameterValue(LaunchConfiguration('clock_rate_hz'), value_type=float)}],
            output='screen',
        ),
    ])
