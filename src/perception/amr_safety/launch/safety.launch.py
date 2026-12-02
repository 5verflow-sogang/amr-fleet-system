"""안전 노드와 RViz2 E-Stop 버튼. 로봇 네임스페이스 안에서 띄운다 (예: ros2 launch amr_safety safety.launch.py namespace:=amr_01).

E-Stop 버튼(estop_button)은 기본으로 함께 뜬다. 원 명세 7장의 필수 기능이고, 클릭하기 전에는 마커만 내므로
비용이 작다. RViz를 쓰지 않는 헤드리스 실험에서는 estop_button:=false로 끈다.

profile:=restaurant(amr_bringup body:=serving이 넘긴다)면 safety.yaml 뒤에 safety_restaurant.yaml을 얹어
식당 값(서빙 로봇 몸체, 근접 저속)만 바꾼다. 기본 warehouse는 safety.yaml 그대로다.

escape(기본 auto = 식당만 켬)면 탈출 노드를 안전 노드 바로 앞에 끼운다:
    cmd_vel_in_topic → [escape] → cmd_vel_escape → [safety] → cmd_vel
탈출 명령도 안전 노드를 거친다. 진행 경로 판정 값(몸·앞 띠·옆 여유)은 안전 노드와 같은 파일에서 읽어 넘긴다
(escape_parameters). 근거는 amr_safety/escape.py.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROFILES = ('warehouse', 'restaurant')
ESCAPE_CHOICES = ('auto', 'true', 'false')
ESCAPE_OUT_TOPIC = 'cmd_vel_escape'
# amr_safety.escape.RULE_KEYS와 같다 (launch가 노드 모듈을 import하지 않게 여기 둔다. test_escape_launch가 같은지 본다)
ESCAPE_RULE_KEYS = ('critical_distance', 'front_band_enabled', 'front_band_reaction_time',
                    'front_band_decel', 'front_band_stop_margin', 'front_band_minimum',
                    'front_band_hysteresis', 'robot_length', 'robot_width', 'side_margin',
                    'reaction_time', 'decel', 'path_horizon_min', 'base_frame', 'cmd_timeout',
                    'scan_timeout')


def config_files(profile):
    """안전 노드 설정 파일 목록. ROS2 Node parameters는 나중 파일이 이긴다."""
    config_dir = os.path.join(get_package_share_directory('amr_safety'), 'config')
    configs = [os.path.join(config_dir, 'safety.yaml')]
    if profile == 'restaurant':
        configs.append(os.path.join(config_dir, 'safety_restaurant.yaml'))
    return configs


def escape_enabled(profile, escape):
    """auto면 식당만 (서빙 로봇이 의자·테이블에 붙어 서는 문제, 11/30·12/2). true·false는 그대로."""
    if escape not in ESCAPE_CHOICES:
        raise ValueError(f'escape는 {", ".join(ESCAPE_CHOICES)} 중 하나: {escape!r}')
    return profile == 'restaurant' if escape == 'auto' else escape == 'true'


def safety_parameters(files):
    """안전 노드 설정 파일들을 차례로 합친 ros__parameters (나중 파일이 이긴다, ROS2 Node parameters와 같다)."""
    merged = {}
    for path in files:
        with open(path) as f:
            merged.update(yaml.safe_load(f)['/**/safety']['ros__parameters'])
    return merged


def escape_parameters(profile, cmd_in):
    """탈출 노드 파라미터: 안전 노드와 같은 판정 값 + 입출력 토픽 (escape.yaml 뒤에 얹는다)."""
    merged = safety_parameters(config_files(profile))
    params = {k: merged[k] for k in ESCAPE_RULE_KEYS if k in merged}
    params['escape.cmd_vel_in_topic'] = cmd_in
    params['escape.cmd_vel_out_topic'] = ESCAPE_OUT_TOPIC
    return params


def _safety(context):
    profile = LaunchConfiguration('profile').perform(context)
    cmd_in = LaunchConfiguration('cmd_vel_in_topic').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    escape = escape_enabled(profile, LaunchConfiguration('escape').perform(context))
    nodes = [Node(
        package='amr_safety', executable='safety_node', name='safety',
        namespace=LaunchConfiguration('namespace'),
        parameters=config_files(profile) + [{
            'use_sim_time': use_sim_time,
            'cmd_vel_in_topic': ESCAPE_OUT_TOPIC if escape else cmd_in,
        }],
        output='screen')]
    if escape:
        escape_yaml = os.path.join(get_package_share_directory('amr_safety'), 'config', 'escape.yaml')
        nodes.append(Node(
            package='amr_safety', executable='escape_node', name='escape',
            namespace=LaunchConfiguration('namespace'),
            parameters=[escape_yaml, escape_parameters(profile, cmd_in), {'use_sim_time': use_sim_time}],
            output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='amr_01'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'cmd_vel_in_topic', default_value='cmd_vel_zone_limited',
            description='게이트 입력. 구역 허가 없이 시험할 때는 cmd_vel_nav나 teleop 토픽'),
        DeclareLaunchArgument(
            'estop_button', default_value='true',
            description='RViz2 E-Stop 버튼(interactive marker)을 함께 띄울지'),
        DeclareLaunchArgument(
            'profile', default_value='warehouse', choices=list(PROFILES),
            description='restaurant면 safety_restaurant.yaml을 얹는다 (서빙 로봇 몸체, 근접 저속)'),
        DeclareLaunchArgument(
            'escape', default_value='auto', choices=list(ESCAPE_CHOICES),
            description='탈출 노드를 안전 노드 앞에 끼울지. auto면 식당(profile:=restaurant)만'),
        OpaqueFunction(function=_safety),
        Node(
            package='amr_safety', executable='estop_button', name='estop_button',
            namespace=LaunchConfiguration('namespace'),
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            condition=IfCondition(LaunchConfiguration('estop_button')),
            output='screen'),
    ])
