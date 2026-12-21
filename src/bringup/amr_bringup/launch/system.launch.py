"""전체 시스템: Gazebo 월드 + 로봇 N대(스폰·오도메트리·센서 필터·위치추정·BT) + Fleet 서버·장애 주입기.
인자로 Nav2(2단계), 구역 클라이언트·추적·안전 노드(3단계)를 켠다.

    ros2 launch amr_bringup system.launch.py                              # 1단계: 로봇 5대, 화면 없이, 카메라 끔
    ros2 launch amr_bringup system.launch.py num_robots:=3 gui:=true
    ros2 launch amr_bringup system.launch.py delay_ms:=200.0 loss_pct:=5.0 seed:=3 dynamic_obstacles:=true
    ros2 launch amr_bringup system.launch.py nav2:=true zone_client:=true                         # 2단계
    ros2 launch amr_bringup system.launch.py nav2:=true zone_client:=true tracking:=true safety:=true  # 3단계
    ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving nav2:=true nav2_composition:=true \
        robots_file:=$(ros2 pkg prefix amr_bringup)/share/amr_bringup/config/robots_restaurant.yaml \
        map:=$(ros2 pkg prefix amr_mapping)/share/amr_mapping/maps/restaurant_gt.yaml map_origin_in_world:='[0.0, 0.0, 0.0]' \
        dynamic_obstacles:=true dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine_peak.yaml \
        guest_keep_away_m:=1.2 guest_avoid_peers:=true \
        congestion:=restaurant cost_fn:=congestion congestion_filter:=keepout \
        enable_camera:=amr_01                                               # 식당 5대 (혼잡도 켬, 1호만 카메라)
    ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving nav2:=true nav2_composition:=true ... \
        congestion:=restaurant congestion_source:=cctv congestion_filter:=speed \
        fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml   # 푸드코트: CCTV 혼잡도 + 수시 충전
    ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving nav2:=true nav2_composition:=true ... \
        congestion:=restaurant congestion_metric:=walkable cost_fn:=route_time \
        fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_route.yaml     # 통행 영역 혼잡도 + 경로 시간 비용
    ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving nav2:=true nav2_composition:=true \
        localization:=ground_truth                                         # 식당 시연 녹화 전용 - KPI에는 안 씀

기본은 1단계라 BT의 이동이 가짜(stub)여서 로봇이 움직이지 않는다. nav2 등은 꺼 둔 채로 시작해, 패키지가 준비되는 대로 인자로 켠다 (README "단계").
nav2:=true면 BT의 이동(MoveTo)도 Nav2를 부르고(amr_bt use_nav2), docking:=true면 도킹(Dock)이 도킹 서버를 부른다(use_docking).
Nav2에 직접 목표를 보내려면 `ros2 action send_goal /<ns>/navigate_to_pose ...`.

localization:=ground_truth는 AMCL+EKF 대신 시뮬레이터 정답 위치를 그대로 쓴다 - 식당 시연 녹화
전용이다(AMCL 오차 0.9~2.3 m로 로봇이 테이블 안에 있다고 믿어 멈추거나 거짓 도착이 나는 문제를
피한다). **물류센터 KPI에는 쓰지 않는다. 이 옵션으로 찍은 시연 영상은 정답 위치를 썼다는 것을
밝힌다** (amr_localization README "정답 위치로 대신하기").

로봇마다 (<ns> = robots.yaml의 이름):
    amr_gazebo spawn_robot      스폰, ROS ↔ Gazebo 브리지. odom TF는 위치추정이 내므로 끈다(localization:=off면 켬)
    amr_odometry odometry       휠 오도메트리 /<ns>/odom (TF 안 냄)
    amr_odometry sensor_filters /<ns>/scan, /<ns>/imu/data
    amr_localization            localization:=amcl(기본)면 AMCL+EKF 두 개, ground_truth면 시뮬레이터 정답 위치(식당
                                 시연 전용), off면 안 띄움(DiffDrive odom TF). map → <ns>/odom → <ns>/base_footprint
    amr_bt                      Fleet 작업 수신·Ack·상태 보고. fleet:=true면 장애 주입기 중계본을 구독한다
    nav2.launch.py              (nav2:=true) planner·controller·behavior·bt_navigator. 속도는 cmd_vel_nav로
    amr_zone_client             (zone_client:=true) 좁은 통로 진입 허가·속도 제한. cmd_vel_nav → cmd_vel_zone_limited
    amr_tracking                (tracking:=true) LiDAR 장애물 추적, TTC
    amr_safety                  (safety:=true) 최종 cmd_vel. 입력 cmd_vel_zone_limited(구역 클라이언트가 없으면 cmd_vel_nav)
    amr_detection               (detection:=true, 카메라 필요) YOLO 인식
    amr_docking                 (docking:=true, 카메라 필요) ArUco 도킹 서버. 마커판은 월드에 한 번 스폰
cmd_vel 체인: cmd_vel_nav(Nav2) → 구역 클라이언트 → cmd_vel_zone_limited → 안전 노드 → cmd_vel(Gazebo). 빠진 단계는 건너뛰어 이어진다.
전역:
    amr_gazebo world            월드, /clock
    amr_gazebo dynamic_obstacles  (dynamic_obstacles:=true)
    amr_fleet_manager congestion  (congestion:=restaurant 등) 혼잡도 노드. 손님 스폰과 같은 손님 파일·지도 원점을 쓴다.
                                 congestion_source:=cctv면 정답 위치 대신 고정 카메라 인식(/fleet/cctv_people)을 센다
    amr_gazebo demo_cameras      (congestion_source:=cctv, cctv_spawn_camera:=true) 고정 카메라 cctv_cameras 스폰·브리지
    amr_cctv_perception          (congestion_source:=cctv) 고정 카메라 사람 인식 → /fleet/cctv_people
    amr_fleet_manager           Fleet 서버 (use_sim_time:=true: 구역 lease를 로봇과 같은 시계로)
    amr_fault_injector          서버 → 로봇 지연·손실 (로봇 목록을 robots.yaml에서 넘긴다)
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from amr_bringup.robots import load_robots, world_to_map, world_to_map_tf_args
from amr_bringup.stack import LOCALIZATION_CHOICES, NAV2_PROFILE, Options, robot_stack
from amr_gazebo import realism_world

# 식당이면 관제 예외 관리를 늘 켠다: 탈출 노드 escape.yaml이 사다리 넘기기·직원 호출을 꺼 두어 (v3) 둘은 짝이다
V3_EXCEPTIONS_FLEET_PARAMS = 'fleet_manager_v3_exceptions.yaml'


def _launch(package, launch_file, **arguments):
    """다른 패키지 launch를 include한다. 넘긴 인자가 뒤의 include로 새지 않게 GroupAction으로 가둔다.

    두 번째 인자 이름을 name으로 두면 launch 인자 name(동적 장애물 등)과 겹친다.
    """
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(package), 'launch', launch_file)),
        launch_arguments={k: str(v) for k, v in arguments.items()}.items(),
    )])


def _system(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return arg(name).lower() == 'true'

    robots = load_robots(arg('robots_file'), int(arg('num_robots')))
    origin = [float(v) for v in yaml.safe_load(arg('map_origin_in_world'))]
    seed = int(arg('seed'))
    fleet = flag('fleet')
    robot_names = ','.join(r.name for r in robots)
    interval = float(arg('spawn_interval_s'))
    # 로봇마다 무엇을 띄울지는 amr_bringup/stack.py가 정한다 (ROS 없이 테스트)
    opt = Options(
        localization=arg('localization'), bt=flag('bt'), fleet=fleet, nav2=flag('nav2'),
        zone_client=flag('zone_client'), tracking=flag('tracking'), safety=flag('safety'),
        detection=flag('detection'), docking=flag('docking'), enable_camera=arg('enable_camera'),
        congestion_filter=arg('congestion_filter'), nav2_composition=flag('nav2_composition'),
        payload_mass=arg('payload_mass'), seed=seed, map=arg('map'), loc_map=arg('loc_map'), map_origin_in_world=arg('map_origin_in_world'),
        use_imu=arg('use_imu'),
        zones_file=arg('zones_file'), body=arg('body'), look=arg('look'), bt_params_file=arg('bt_params_file'),
        zone_stop_margin_m=arg('zone_stop_margin_m'), seat_speed=flag('seat_speed'),
        fleet_peer_mode=arg('fleet_peer_mode'),
        estop_button=(flag('gui') if arg('estop_button').lower() == 'auto' else flag('estop_button')))
    opt.validate([r.name for r in robots])

    # 상대 이름이면 amr_gazebo config/ 아래 파일 (식당 기본: dynamic_obstacles_restaurant_routine.yaml)
    def gazebo_config(name):
        return name if not name or os.path.isabs(name) else \
            os.path.join(get_package_share_directory('amr_gazebo'), 'config', name)

    obstacles = gazebo_config(arg('dynamic_obstacles_file'))

    # realism handoff·kiosk: 정차 자리 파일 (Fleet과 같은 파일). 손님 노드(사람 동작·handoff_done)와 월드(그릇·키오스크)가 같이 쓴다
    realism_stations = ''
    if {'handoff', 'kiosk'} & set(realism_world.parse(arg('realism'))):
        name = arg('stations_file') or 'stations_restaurant.yaml'
        realism_stations = name if os.path.isabs(name) else \
            os.path.join(get_package_share_directory('amr_fleet_manager'), 'config', name)
    handoff_stations = realism_stations if realism_world.parse(arg('realism')).get('handoff') else ''

    actions = [_launch('amr_gazebo', 'world.launch.py', gui=arg('gui'), world=arg('world'),
                       physics_step=arg('physics_step'), realism=arg('realism'), realism_robots=','.join(r.name for r in robots),
                       realism_stations=realism_stations)]
    if opt.localization != 'off':
        # world → map 정적 TF. 지도 원점(map_origin_in_world)을 여기 한 곳에서만 발행하고, world 좌표 설정
        # (zones.yaml 등)을 쓰는 노드는 이 TF로 바꾼다. 원점 값을 노드마다 복사하지 않기 위해서다
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='world_to_map',
            arguments=world_to_map_tf_args(origin), parameters=[{'use_sim_time': True}], output='screen'))
    if flag('dynamic_obstacles'):
        actions.append(_launch('amr_gazebo', 'dynamic_obstacles.launch.py', seed=seed, use_sim_time='true',
                               config=obstacles, keep_away_m=arg('guest_keep_away_m'), keep_away_robots=robot_names,
                               avoid_peers=arg('guest_avoid_peers'), free_map=arg('guest_map'),
                               yield_overrides=arg('guest_yield'), natural_facing=arg('guest_natural_facing'),
                               robot_detour=arg('guest_robot_detour'), natural_walk=arg('guest_natural_walk'),
                               seat_snap=arg('guest_seat_snap'), lively=arg('guest_lively'),
                               guest_look=arg('guest_look'), handoff_stations_file=handoff_stations,
                               handoff_robots=robot_names))
    if arg('staff_file') not in ('', 'none'):
        # 직원은 손님 파일과 따로 띄워 혼잡도 노드가 세지 않게 한다. 이동 노드·브리지 이름이 겹치지 않게 name을 바꾼다
        actions.append(_launch('amr_gazebo', 'dynamic_obstacles.launch.py', seed=seed, use_sim_time='true',
                               config=gazebo_config(arg('staff_file')), name='staff_obstacles',
                               keep_away_m=arg('guest_keep_away_m'), keep_away_robots=robot_names,
                               avoid_peers=arg('guest_avoid_peers'), free_map=arg('guest_map')))
    if arg('congestion') != 'none':
        # 혼잡도를 세는 손님이 실제로 스폰한 손님과 같아야 한다: 손님 파일과 지도 원점을 여기서 같이 넘긴다.
        # 손님 파일을 비우면 혼잡도 노드의 site 기본 손님(normal)
        # zones_file은 비워 site 기본 혼잡도 구역을 쓰게 한다. 넘기지 않으면 이 launch의 zones_file(구역 클라이언트용
        # 좁은 통로 구역)이 하위 launch로 보여 혼잡도 노드가 그 파일을 읽고 죽는다 (KeyError 'area', 11/6 녹화 스모크)
        actions.append(_launch('amr_fleet_manager', 'congestion.launch.py', site=arg('congestion'),
                               zones_file='', obstacles_file=obstacles, robots=robot_names,
                               map_origin_in_world=arg('map_origin_in_world'), use_sim_time='true',
                               source=arg('congestion_source'), metric=arg('congestion_metric')))
        if arg('congestion_source') == 'cctv':
            # 고정 카메라 인식 (정답 위치 대신). 천장 CCTV(amr_gazebo cctv_cameras_restaurant.yaml)는 월드가 뜬 뒤 한 번,
            # 녹화 카메라(demo_cameras)와 다른 모델 이름(cctv_cameras)으로 스폰해 녹화 하네스와 같이 써도 겹치지 않는다
            if flag('cctv_spawn_camera'):
                cctv_config = os.path.join(get_package_share_directory('amr_gazebo'), 'config',
                                           'cctv_cameras_restaurant.yaml')
                actions.append(TimerAction(period=interval, actions=[
                    _launch('amr_gazebo', 'demo_cameras.launch.py', config=cctv_config, name='cctv_cameras',
                            cameras=arg('cctv_cameras'), use_sim_time='true')]))
            actions.append(_launch('amr_cctv_perception', 'cctv.launch.py', camera_ids=arg('cctv_cameras'),
                                   device=arg('cctv_device'), use_sim_time='true'))

    for i, robot in enumerate(robots):
        pose = (robot.x, robot.y, robot.yaw)
        stack = [_launch(inc.package, inc.launch, **inc.arguments)
                 for inc in robot_stack(opt, i, robot.name, pose, world_to_map(*pose, origin))]
        # 한꺼번에 스폰하면 Gazebo가 수십 초 동안 크게 느려진다(명세서 11-3절 측정). 로봇마다 시차를 둔다
        actions.append(TimerAction(period=i * interval, actions=[GroupAction(stack)]))

    if flag('robot_status'):
        # 로봇 위 상태 표시: Gazebo 시스템 하나가 모든 로봇을 맡는다 (amr_gazebo robot_status_system.cpp, 노드 하나)
        actions.append(TimerAction(period=interval, actions=[_launch('amr_gazebo', 'robot_status.launch.py')]))

    if flag('docking'):
        # 스테이션 28곳의 ArUco 마커판. 월드가 뜬 뒤 한 번만 스폰한다
        actions.append(TimerAction(period=interval, actions=[_launch('amr_docking', 'aruco_markers.launch.py')]))

    if fleet:
        # 시연별 서버 설정 덮어쓰기 (예: fleet_manager_restaurant.yaml의 aging_rate). 쉼표로 여러 개면 차례로 얹는다
        # (푸드코트 수시 충전: fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml). 상대 이름이면 amr_fleet_manager config/
        fleet_config = os.path.join(get_package_share_directory('amr_fleet_manager'), 'config')
        fleet_files = [v.strip() for v in arg('fleet_params_file').split(',') if v.strip()]
        if NAV2_PROFILE.get(arg('body')) == 'restaurant':
            fleet_files.append(V3_EXCEPTIONS_FLEET_PARAMS)      # 맨 뒤: 다른 설정이 끄지 못하게
        fleet_params = ','.join(f if os.path.isabs(f) else os.path.join(fleet_config, f) for f in fleet_files)
        actions.append(_launch(
            'amr_fleet_manager', 'fleet_manager.launch.py',
            algorithm=arg('algorithm'), assignments_csv=arg('assignments_csv'), epoch_file=arg('epoch_file'),
            kill_at_s=arg('kill_at_s'), restart_after_s=arg('restart_after_s'),
            fault_events_file=arg('fault_events_file'), zones_file=arg('zones_file'),
            deadlock_strategy=arg('deadlock_strategy'), cost_fn=arg('cost_fn'),
            congestion_weight=arg('congestion_weight'), extra_params_file=fleet_params,
            # 배터리 인지 운영 (1·2·3단계). 비운 인자는 넘기지 않아 Fleet 설정 파일 값을 쓴다 (fleet_manager.launch.py
            # launch_args.py): 푸드코트 프로필(fleet_manager_foodcourt.yaml)의 수시 충전이 여기 기본값에 덮이지 않는다
            charging=arg('charging'), charge_low_percent=arg('charge_low_percent'),
            standing_radius_m=arg('standing_radius_m'), idle_return_s=arg('idle_return_s'),
            stuck_after_failures=arg('stuck_after_failures'), stall_s=arg('stall_s'),
            min_in_service=arg('min_in_service'), energy_check=arg('energy_check'),
            energy_move_per_m=arg('energy_move_per_m'), energy_idle_per_s=arg('energy_idle_per_s'),
            energy_speed_mps=arg('energy_speed_mps'), interrupt=arg('interrupt'),
            # 충전기·대기 위치는 로봇과 같은 지도 원점으로 옮긴다. 스테이션 파일은 비우면 설정 파일 값
            # (fleet_manager.yaml 물류센터, fleet_manager_foodcourt.yaml 식당), 상대 이름이면 amr_fleet_manager config/
            map_origin_in_world=arg('map_origin_in_world'), stations_file=arg('stations_file'),
            use_sim_time='true'))
        injector_config = os.path.join(
            get_package_share_directory('amr_fault_injector'), 'config', 'fault_injector.yaml')
        actions.append(Node(
            package='amr_fault_injector',
            executable='fault_injector',
            parameters=[injector_config, {
                # 로봇 수가 5대가 아니어도 중계 대상이 맞도록 직접 넘긴다
                'robot_ids': [r.name for r in robots],
                'delay_ms': float(arg('delay_ms')),
                'loss_pct': float(arg('loss_pct')),
                'seed': seed,
                'relay_auction': flag('relay_auction'),
            }],
            output='screen',
        ))
    return actions


def generate_launch_description():
    share = get_package_share_directory('amr_bringup')
    # 지도 v2 0.025 m(#242 재매핑, 물체별 밀림 최대 16.0 → 4.0 cm) + 그 지도↔월드 정렬 원점(10/12 회의 B안).
    # 0.025 m는 0.05 m보다 정지 오차가 작다 (v1 GCP 10회: 정지 2.09 vs 2.84 cm, localization.md 3-1절).
    # Nav2 경로 계획이 느리면 Nav2만 0.05 m 지도(warehouse_v2, 원점 [0.0173, 1.4556, 0.00026])로 나눈다
    default_map = os.path.join(get_package_share_directory('amr_mapping'), 'maps', 'warehouse_v2_0025.yaml')

    args = [
        # 로봇·시뮬레이터
        ('world', 'warehouse.sdf', '월드 (amr_gazebo worlds/ 아래 이름 또는 절대 경로). 식당은 restaurant.sdf'),
        ('num_robots', '5', '로봇 수. robots_file 앞에서부터 쓴다'),
        ('robots_file', os.path.join(share, 'config', 'robots.yaml'), '로봇 이름과 스폰 자세 (world)'),
        ('gui', 'false', 'Gazebo 화면. 러너·CI에서는 false'),
        ('physics_step', '', '물리 스텝 [s] (빈 값 = 월드 그대로 1 ms). 실시간 시연 전용 0.002 (amr_gazebo world.launch)'),
        ('estop_button', 'auto', 'RViz E-Stop 버튼 노드 (true/false/auto). auto면 gui를 따른다 - 화면 없는 실행은 끈다 (DDS 참가자 5개)'),
        ('zone_stop_margin_m', '0.5', '허가 없이 서는 자리: 구역 경계 이만큼 앞 [m]. 식당 하네스는 1.0'),
        ('seat_speed', 'false', '식당 좌석 띠 속도 (zone_client가 Nav2 speed_limit으로). 시연 판만 켠다, congestion_filter:=speed와 같이 못 켬'),
        ('fleet_peer_mode', 'wall', '식당 전역 costmap 다른 로봇: wall(모두 곧바로 벽, 기본) / state(머무는 상태만 벽 - 12/5 U턴 고침 후보, 켬/끔 비교용)'),
        ('enable_camera', 'false',
         'RGBD 카메라: true / false / 켤 로봇 이름 목록(amr_01,amr_03). CPU로 5대를 그리면 RTF 0.37 (명세서 11-3절)'),
        ('dynamic_obstacles', 'false', '동적 장애물 5개'),
        ('dynamic_obstacles_file', '', '동적 장애물 yaml (amr_gazebo config/ 아래 이름 또는 절대 경로). 비우면 물류센터 기본. '
         '식당 기본은 일과 손님 dynamic_obstacles_restaurant_routine.yaml, 혼잡도 시연(1-1·1-2)은 몰림 손님을 더한 _routine_peak.yaml'),
        ('guest_keep_away_m', '0.0',
         '손님·직원이 로봇 중심 이 반경 [m] 안에서 로봇 쪽으로 걷지 않고 선다 (식당 시연 1.2). 0이면 끔(물류센터 회피 시험 조건)'),
        ('guest_avoid_peers', 'false',
         '손님·직원끼리 서로 본다: 앞에 다른 손님이 있으면 서고, 다른 손님 자리로 비키지 않는다 (식당 시연 true). false면 서로 겹쳐 지나간다'),
        ('guest_natural_facing', 'false',
         '손님 몸 방향을 사람처럼: 걸을 때 빨리 돌고, 서 있으면 로봇·옆 손님·카운터를 본다 (궤적은 그대로). 기본 false: gpu_lidar는 메시 겉모습을 보므로 몸을 돌리면 라이다 모양이 바뀐다 → 관문 판 뒤에 켠다'),
        ('guest_natural_walk', 'auto',
         '손님끼리 사람처럼 걷기 (amr_gazebo dynamic_obstacles natural_walk). auto = realism handoff 판에서만 켬(지금), '
         'true/false = 강제 — 같은 SHA 켬/끔 비교 판용'),
        ('guest_seat_snap', 'false',
         '손님 actor: 앉은 손님을 가까운 의자 자리에 그린다 (amr_gazebo dynamic_obstacles seat_snap). 라이다 정강이 점이 최대 약 11 cm '
         '옮겨지므로 기본 끔, 시연 시나리오(demo_s3_story)에서만 켠다'),
        ('guest_lively', 'false',
         '손님 actor: 앉은 손님마다 박자·위상을 다르게, 먹기·대화·쉬기를 섞는다 (amr_gazebo dynamic_obstacles lively). 기본 끔'),
        ('guest_robot_detour', 'false',
         '손님이 물러난 뒤 멈춘 로봇이 3 s 넘게 길을 막으면 로봇 옆을 0.8 m 넘게 띄워 돌아간다 (amr_gazebo obstacle_motion). '
         '기본 false = 로봇이 떠날 때까지 기다림(예전). 로봇 주변 사람 배치가 바뀌므로 켬/끔 비교 판 뒤에 켠다'),
        ('realism', 'off',
         '시연 월드 사람·물건 층 (amr_gazebo world.launch.py, 쉼표): handoff(음식·빈 그릇 주고받기 — 그릇은 Gazebo 플러그인, 손님·handoff_done은 '
         '손님 노드)·staff(매장 직원 6 + 퇴식구 직원)·kiosk(테이블 주문 태블릿)·follow=<로봇>(따라가는 카메라). off면 원래 월드. '
         '항목별 라이다·CCTV·RTF 영향은 amr_gazebo/realism_world.py 머리말'),
        ('guest_look', 'mesh',
         '손님 겉모습: mesh(예전 서 있는 메시) / actor(걷기·서기·앉기 하는 사람 8가지, 움직임은 같다)'),
        ('guest_map', '',
         '손님·직원이 움직이는 로봇에 길을 비킬 때 비킬 쪽이 비었는지 볼 지도 yaml (map = world인 지도만, 식당 restaurant_gt). '
         '막혔으면 비키지 않고 선다. 비우면 안 본다'),
        ('guest_yield', '',
         '손님 몇 명을 안 비키는 손님으로: id=patience|announce|never[:stubborn_s], 쉼표로 구분. announce는 로봇 알림을 '
         '들어야 비킨다. 운용 판에서 v3 직원 호출 수를 잴 때 (12/3). 비우면 손님 파일 그대로'),
        ('staff_file', '', '혼잡도에 세지 않는 사람의 동적 장애물 yaml (같은 형식). 비우거나 none이면 띄우지 않는다. '
         '식당 직원: dynamic_obstacles_restaurant_staff.yaml'),
        ('spawn_interval_s', '3.0', '로봇 스폰 시차 (실제 시간, s)'),
        ('payload_mass', '0.0', '모든 로봇의 적재물 질량 [kg] (연구 2 Gazebo 평가)'),
        ('body', 'amr', '몸체: amr(물류 0.6 x 0.4 m) 또는 serving(식당 0.565 x 0.537 m). 스폰 몸체와 Nav2 footprint(nav2_profile)가 같이 바뀐다'),
        ('look', 'classic', '로봇 겉모습(시각만): classic(지금 모양) 또는 realistic(serving을 실제 서빙 로봇처럼). 충돌체·센서는 같다'),
        ('robot_status', 'false', '로봇 위 상태 표시 (머리 위 화면·몸 LED·쟁반 불, 관제 토픽에서). 시연 영상용, 기본 끔'),
        ('seed', '0', '실행 seed. 엔코더 노이즈·동적 장애물·손실 난수에 쓴다. 하네스는 1부터 준다'),
        # 위치추정 (localization은 choices가 있어 아래에서 따로 선언한다)
        ('map', default_map, '지도 yaml'),
        ('loc_map', 'auto',
         'AMCL만 볼 위치추정 지도 yaml. auto면 map 옆 _gt → _loc 지도가 있을 때 그것(식당 restaurant_loc: LiDAR 높이 단면), '
         '없거나 none이면 map을 그대로 쓴다'),
        ('map_origin_in_world', '[-0.0439, 1.4712, -0.00088]',
         'world에서 본 map 원점 [x, y, yaw] (지도 정렬값, amr_mapping README). AMCL 초기 위치 계산'),
        ('use_imu', 'true', 'EKF에 IMU를 넣을지'),
        # 작업 수행
        ('bt', 'true', 'amr_bt (Fleet 작업 수신). nav2:=true면 이동도 Nav2, 아니면 자리채움'),
        # 2·3단계 (꺼 두면 1단계와 같다)
        ('nav2', 'false', 'Nav2 (경로 계획·주행). localization:=amcl 또는 ground_truth 필요'),
        ('zone_client', 'false', '구역 클라이언트 (좁은 통로 진입 허가·속도 제한)'),
        ('tracking', 'false', 'LiDAR 장애물 추적·TTC'),
        ('safety', 'false', '안전 노드 (최종 cmd_vel)'),
        ('detection', 'false', 'YOLO 인식. 카메라를 켠 로봇에서만 뜬다 (CPU 렌더링 RTF 0.37)'),
        ('congestion_filter', 'none', 'Nav2 전역 costmap 혼잡도 필터: none / keepout(돌아가기) / speed(느려짐). 혼잡도 노드 필요'),
        ('nav2_composition', 'false', 'Nav2 서버 5개를 로봇마다 컨테이너 하나로. 5대에 추적·안전까지 켜면 프로세스가 많아 DDS 탐색이 실패해 켠다'),
        ('docking', 'false', 'ArUco 도킹 서버 + 마커판. BT 도킹이 이걸 부른다. enable_camera:=true가 필요하다'),
        # Fleet
        ('fleet', 'true', 'Fleet 서버 + 장애 주입기'),
        ('congestion', 'none', '혼잡도 노드 site: none / warehouse / restaurant. 손님 파일은 dynamic_obstacles_file을 같이 쓴다'),
        ('congestion_source', 'ground_truth', '혼잡도 사람 입력: ground_truth(손님 정답 위치) / cctv(고정 카메라 인식, '
                                              '식당 천장 CCTV. 카메라·인식 노드를 같이 띄운다). congestion:=restaurant 필요'),
        ('congestion_metric', 'count', '혼잡도 원시 값: count(구역 안 사람 수 / capacity) / walkable(정적 지도 통행 칸만, '
                                       '0.7 인원 + 0.3 점유, 식당 지도 restaurant_gt). congestion.launch metric'),
        ('cctv_cameras', 'cctv_sw,cctv_s,cctv_se,cctv_nw,cctv_ne',
         'congestion_source:=cctv 천장 CCTV (amr_gazebo cctv_cameras_restaurant.yaml 이름, 쉼표)'),
        ('cctv_spawn_camera', 'true', 'congestion_source:=cctv에서 천장 CCTV를 이 launch가 스폰할지 (밖에서 띄우면 false)'),
        ('cctv_device', '', 'CCTV 인식 장치 cpu / cuda:0. 비우면 amr_cctv_perception config (cpu)'),
        ('algorithm', 'nearest', '할당 알고리즘'),
        ('cost_fn', 'euclidean', '할당 비용: euclidean / congestion (식당 혼잡도, congestion:=restaurant로 혼잡도 노드를 같이 띄운다) / '
                                 'route_time (정적 지도 경로 시간. fleet_params_file에 fleet_manager_route.yaml을 더한다)'),
        ('congestion_weight', '3.0', '혼잡도 1.0인 구역 1 m를 (1 + 이 값) m로 본다 (cost_fn:=congestion일 때)'),
        ('fleet_params_file', '', 'Fleet 서버 설정 덮어쓰기 yaml (fleet_manager.launch.py extra_params_file). 쉼표로 여러 개, '
                                  '상대 이름이면 amr_fleet_manager config/ 아래. 식당 장면 2 aging: fleet_manager_restaurant.yaml, '
                                  '푸드코트 수시 충전: fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml, '
                                  '경로 시간 비용(cost_fn:=route_time): 뒤에 ,fleet_manager_route.yaml'),
        ('stations_file', '', 'Fleet 서버 충전기·대기 위치 스테이션 파일 (world 좌표). 비우면 Fleet 설정 파일 값 '
                              '(물류센터 stations.yaml, 푸드코트 프로필은 stations_restaurant.yaml). 상대 이름이면 amr_fleet_manager config/ 아래'),
        ('delay_ms', '100.0', '서버 → 로봇 지연 (원 명세 "통신 지연 100ms 반영")'),
        ('loss_pct', '0.0', '서버 → 로봇 손실률'),
        ('relay_auction', 'false', '분산 경매 토픽도 중계 (분산·하이브리드 비교군)'),
        ('assignments_csv', '', '할당 기록 (하네스가 실행 폴더를 준다)'),
        ('epoch_file', '/tmp/amr_fleet_manager/epoch', '서버 재시작 번호 파일'),
        ('kill_at_s', '-1', '서버 강제종료 시각 (launch 시작 기준, 실제 시간). 음수면 끔'),
        ('restart_after_s', '-1', '강제종료 후 재시작까지'),
        ('fault_events_file', '', '강제종료·재시작 시각 기록'),
        # 서버와 로봇(구역 클라이언트)이 같은 파일을 쓴다. 교착 유도 실험은 구역을 나눈 파일을 준다
        ('zones_file', os.path.join(get_package_share_directory('amr_fleet_manager'), 'config', 'zones.yaml'),
         '구역 목록 (world 좌표)'),
        ('deadlock_strategy', 'revoke', '교착 해소 전략: revoke / avoid'),
        # 배터리 인지 운영 (1단계 자동 충전, 2단계 에너지 예측 배정, 3단계 작업 중 인터럽트). 비우면 Fleet 설정 파일 값
        # (fleet_manager.yaml → fleet_params_file 순서, 괄호 안은 fleet_manager.yaml 기본값). 기본은 모두 꺼짐
        ('charging', '', '자동 충전 배정 true/false (false): 낮은 로봇을 빈 충전기로, 최소 운영 대수 유지'),
        ('standing_radius_m', '', '작업 없이 서 있는 다른 로봇이 픽업·하역 위치에서 이 거리(m) 안이면 그 작업은 그 로봇만 맡는다 (0.5, 0이면 끔)'),
        ('idle_return_s', '', '배송·회수를 끝내고 이 시간(s) 새 작업이 없으면 빈 대기 위치로 보낸다 (10, 0이면 끔)'),
        ('stuck_after_failures', '', '같은 자리에서 작업이 이 횟수만큼 연달아 실패하면 그 로봇을 격리한다 (3, 0이면 끔)'),
        ('stall_s', '', '작업을 든 로봇이 이동 단계에서 이 시간(s) 넘게 안 움직이면 갇힌 것으로 본다 (120, 0이면 끔)'),
        ('charge_low_percent', '', '놀고 있는 로봇이 이보다 낮으면 충전하러 보낸다 (%, 30.0)'),
        ('min_in_service', '', '운영 중 로봇 최소 대수 N (0: 충전기 수로만 묶는다)'),
        ('energy_check', '', '에너지 예측 배정 true/false (false): 작업 + 충전기까지 갈 배터리가 없으면 그 작업에서 뺀다'),
        ('energy_move_per_m', '', '서버 배터리 모델: 이동 1 m당 소모 (%, 0.05, 로봇 amr_bt battery.move_per_m과 같게)'),
        ('energy_idle_per_s', '', '서버 배터리 모델: 정지 소모 (%/s, 0.002, 로봇 battery.idle_per_s와 같게)'),
        ('energy_speed_mps', '', '서버 배터리 모델: 평균 주행 속도 (m/s, 0.5)'),
        ('interrupt', '', '작업 중 배터리 부족 인터럽트 (3단계) true/false (false): 픽업 전 배송을 끊고 바로 충전'),
        ('bt_params_file', '',
         'amr_bt.yaml 위에 얹을 파일 (amr_bt config/ 아래 이름). 배터리 실험: amr_bt_battery_restaurant.yaml'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc) for name, default, desc in args]
        + [DeclareLaunchArgument(
            'localization', default_value='amcl', choices=list(LOCALIZATION_CHOICES),
            description='위치추정. amcl(AMCL+EKF, 기본, 물류센터 KPI) / ground_truth(시뮬레이터 정답 위치 - '
                        '식당 시연 녹화 전용, KPI에는 안 씀, amr_localization README) / off(DiffDrive odom TF). '
                        '예전 값 true는 amcl, false는 off로 받는다')]
        + [OpaqueFunction(function=_system)])
