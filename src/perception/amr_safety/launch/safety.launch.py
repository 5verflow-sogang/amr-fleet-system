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
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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


# 안전 노드가 죽으면 다시 띄우기까지 기다리는 시간 [s]. 그동안은 아래 정지 명령으로 바퀴가 서 있다
RESPAWN_DELAY_S = 2.0
# 안전 노드가 죽은 뒤 정지 명령(0)을 내는 횟수와 간격 [s]. 한 번만 내면 DDS가 그 한 건을 놓칠 때 남는 것이 없다
STOP_REPEAT = 5
STOP_PERIOD_S = 0.1


def stop_publisher(context, topic):
    """launch 프로세스 안 ROS 노드(launch_ros)에 정지 명령 publisher를 미리 만든다. 죽은 뒤에 만들면 브리지와 짝을 맞추는
    동안(수백 ms~1 s) 명령이 안 닿는다. launch 프로세스가 내므로 로봇마다 프로세스가 늘지 않는다 (DDS 참가자 수)."""
    from geometry_msgs.msg import Twist
    from launch_ros.ros_adapters import get_ros_node
    return get_ros_node(context).create_publisher(Twist, topic, 10)


def publish_stop(publisher, repeat=STOP_REPEAT, period_s=STOP_PERIOD_S):
    """정지 명령(모두 0)을 repeat번 낸다. launch 이벤트 루프를 막지 않게 따로 스레드에서."""
    import threading
    import time

    from geometry_msgs.msg import Twist

    def run():
        for _ in range(repeat):
            try:
                publisher.publish(Twist())
            except Exception:      # launch를 끄는 중이면 ROS 노드가 먼저 내려갈 수 있다
                return
            time.sleep(period_s)

    threading.Thread(target=run, daemon=True).start()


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
    """안전 노드(+ 식당 탈출 노드) + 죽음 대비.

    Gazebo DiffDrive(ignition-gazebo-diff-drive-system)는 명령 시간 제한이 없어 마지막 cmd_vel을 계속 따른다. 안전 노드는
    최종 cmd_vel을 내는 유일한 노드라(9/28 회의), 움직이는 중에 죽으면(SIGKILL·OOM·segfault: 파이썬 예외는 노드가 스스로
    0을 내고 내려간다, safety_node main) 로봇이 그 속도로 계속 간다 (12/3 점검). 그래서
    1. 프로세스가 끝나면 launch가 바로 정지 명령을 낸다 (publish_stop).
    2. RESPAWN_DELAY_S 뒤 다시 띄운다 (respawn). 새 노드는 센서를 받기 전까지 정지(센서 끊김 CRITICAL)라 그 사이에도 선다.
    탈출 노드는 같은 프로세스라 함께 죽고 함께 다시 뜬다.
    멈춤(hang)은 프로세스가 살아 있어 잡지 못한다: 남은 위험 (amr_safety README).
    """
    profile = LaunchConfiguration('profile').perform(context)
    cmd_in = LaunchConfiguration('cmd_vel_in_topic').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time')
    escape = escape_enabled(profile, LaunchConfiguration('escape').perform(context))
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    out_topic = f'/{ns}/cmd_vel' if ns else '/cmd_vel'      # safety_node cmd_vel_out_topic 기본값(상대 cmd_vel)
    escape_yaml = os.path.join(get_package_share_directory('amr_safety'), 'config', 'escape.yaml')
    # 탈출 노드는 안전 노드와 같은 프로세스(safety_node --with-escape): 프로세스마다 DDS 참가자가 하나 늘고, 5대 시스템은
    # 참가자 수 한계 가까이라 따로 띄우면 늦게 뜬 노드가 서로 못 찾는다 (12/3 integ2, safety_node.WITH_ESCAPE_ARG).
    # 그래서 name=을 주지 않는다: __node 이름 바꾸기는 프로세스 안 모든 노드에 걸린다 (노드 이름 safety·escape는 코드가 정한다)
    node = Node(
        package='amr_safety', executable='safety_node',
        **({} if escape else {'name': 'safety'}),
        namespace=LaunchConfiguration('namespace'),
        arguments=['--with-escape'] if escape else [],
        parameters=config_files(profile) + ([escape_yaml, escape_parameters(profile, cmd_in)] if escape else []) + [{
            'use_sim_time': use_sim_time,
            'cmd_vel_in_topic': ESCAPE_OUT_TOPIC if escape else cmd_in,
        }],
        respawn=True, respawn_delay=RESPAWN_DELAY_S,
        output='screen')
    publisher = stop_publisher(context, out_topic)
    on_exit = RegisterEventHandler(OnProcessExit(
        target_action=node,
        on_exit=[LogInfo(msg=f'안전 노드 종료 → {out_topic} 정지 명령, {RESPAWN_DELAY_S:.0f} s 뒤 다시 띄움'),
                 OpaqueFunction(function=lambda _context: publish_stop(publisher))]))
    actions = [node, on_exit]
    return actions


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
