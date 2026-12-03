"""혼잡도 노드. 사람 위치로 구역별 혼잡도(/fleet/congestion)와 costmap 마스크를 발행한다 (api.md 4-5절).

    ros2 launch amr_fleet_manager congestion.launch.py                                  # 물류센터 가짜 구역
    ros2 launch amr_fleet_manager congestion.launch.py site:=restaurant guests:=peak    # 식당, 몰림 손님까지 20명
    ros2 launch amr_fleet_manager congestion.launch.py zones_file:=<구역> obstacles_file:=<손님> map_origin_in_world:='[x, y, yaw]'
    ros2 launch amr_fleet_manager congestion.launch.py site:=restaurant source:=cctv    # 식당, 고정 카메라 인식 입력

source: ground_truth(기본, 손님 정답 위치) / cctv(/fleet/cctv_people, amr_cctv_perception). cctv면 손님 파일이 필요 없고
카메라 시야 파일(coverage_file, 식당 기본 cctv_coverage_restaurant.yaml)을 쓴다. 두 입력을 같이 쓰지 않는다.

site가 구역 파일·손님 파일·map 원점의 기본값을 한 번에 고른다. 셋 중 직접 준 것은 그 값을 쓴다.
식당은 map = world([0, 0, 0])라, 물류센터 원점이 그대로 들어가면 손님이 1.47 m 밀려 다른 구역에 세어진다.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# site → CCTV 카메라 시야 파일·노드 값 (source:=cctv). 시야 파일이 없으면 coverage_file을 직접 준다
COVERAGE = {'restaurant': 'cctv_coverage_restaurant.yaml'}
CCTV_PARAMS = {'restaurant': 'congestion_cctv_restaurant.yaml'}
SOURCES = ('ground_truth', 'cctv')

# site → (구역 파일, 손님 파일 {guests: 파일}, map_origin_in_world)
# 손님 파일은 amr_gazebo config 아래. 식당 손님 파일에는 손님만 있다 (직원은 _staff.yaml).
# 식당 normal은 일과 손님 10명, peak는 몰림 손님 10명을 더한 20명 (시연 1-1·1-2). 모두 pattern routine이다
SITES = {
    'warehouse': ('congestion_zones.yaml', {'normal': 'dynamic_obstacles.yaml'}, [-0.0439, 1.4712, -0.00088]),
    'restaurant': ('congestion_zones_restaurant.yaml',
                   {'normal': 'dynamic_obstacles_restaurant_routine.yaml',
                    'peak': 'dynamic_obstacles_restaurant_routine_peak.yaml'},
                   [0.0, 0.0, 0.0]),
}


def _node(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    site, guests = arg('site'), arg('guests')
    if site not in SITES:
        raise ValueError(f'알 수 없는 site: {site} (가능: {sorted(SITES)})')
    zones_name, guest_files, origin = SITES[site]
    if guests not in guest_files:
        raise ValueError(f'{site}에 없는 guests: {guests} (가능: {sorted(guest_files)})')

    source = arg('source')
    if source not in SOURCES:
        raise ValueError(f'알 수 없는 source: {source} (가능: {list(SOURCES)})')
    config_dir = os.path.join(get_package_share_directory('amr_fleet_manager'), 'config')
    zones = arg('zones_file') or os.path.join(config_dir, zones_name)
    obstacles = arg('obstacles_file')
    coverage = arg('coverage_file')
    if source == 'cctv':
        # 정답 위치를 구독하지 않으므로 손님 파일이 필요 없다
        obstacles = ''
        if not coverage:
            if site not in COVERAGE:
                raise ValueError(f'{site}에 기본 카메라 시야 파일이 없다: coverage_file을 준다')
            coverage = os.path.join(config_dir, COVERAGE[site])
    elif not obstacles:
        # Fleet 컨테이너처럼 amr_gazebo가 없으면 obstacles_file을 직접 준다
        try:
            obstacles = os.path.join(get_package_share_directory('amr_gazebo'), 'config', guest_files[guests])
        except PackageNotFoundError:
            raise ValueError('amr_gazebo가 없다: obstacles_file을 직접 준다')
    origin_arg = arg('map_origin_in_world')
    if origin_arg:
        origin = [float(v) for v in origin_arg.strip('[] ').split(',')]
    params = {
        'zones_file': zones,
        'obstacles_file': obstacles,
        'map_origin_in_world': origin,
        'use_sim_time': arg('use_sim_time').lower() == 'true',
        'source': source,
        # 빈 목록은 ROS 파라미터 타입을 못 정하므로 비면 ['']를 준다 (노드가 빈 이름을 뺀다)
        'robots': [r.strip() for r in arg('robots').split(',') if r.strip()] or [''],
    }
    if arg('metric') == 'walkable':
        # 통행 영역 혼잡도 (명세 C.1): 정적 지도. 비우면 site 기본 (식당 amr_mapping restaurant_gt.yaml)
        map_file = arg('map_file')
        if not map_file:
            if site != 'restaurant':
                raise ValueError(f'{site}에 기본 지도가 없다: map_file을 준다')
            try:
                map_file = os.path.join(get_package_share_directory('amr_mapping'), 'maps', 'restaurant_gt.yaml')
            except PackageNotFoundError:
                raise ValueError('amr_mapping이 없다: map_file을 직접 준다')
        params['metric'] = 'walkable'
        params['walkable.map_file'] = map_file
    elif arg('metric') != 'count':
        raise ValueError(f'metric은 count 또는 walkable: {arg("metric")}')
    if source == 'cctv':
        params['cctv.coverage_file'] = coverage
        if arg('unknown_congestion'):
            params['cctv.unknown_congestion'] = float(arg('unknown_congestion'))
    files = [os.path.join(config_dir, CCTV_PARAMS[site])] if source == 'cctv' and site in CCTV_PARAMS else []
    return [Node(
        package='amr_fleet_manager',
        executable='congestion',
        parameters=[*files, params],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('site', default_value='warehouse', description='warehouse / restaurant'),
        DeclareLaunchArgument('guests', default_value='normal',
                              description='손님 파일: normal / peak (peak는 식당만. normal은 일과 손님 10명, '
                                          'peak는 서쪽 통로에 4명이 몰린 몰림 손님 10명을 더한 20명)'),
        DeclareLaunchArgument('zones_file', default_value='', description='혼잡도 구역 파일. 비우면 site 기본'),
        DeclareLaunchArgument(
            'obstacles_file', default_value='',
            description='손님 id를 읽을 동적 장애물 설정 (amr_gazebo dynamic_obstacles.yaml 형식). 비우면 site·guests 기본'),
        DeclareLaunchArgument(
            'map_origin_in_world', default_value='',
            description="world에서 본 map 원점 '[x, y, yaw]'. 비우면 site 기본 (물류센터 지도 v2, 식당 [0, 0, 0])"),
        DeclareLaunchArgument(
            'robots', default_value='',
            description='로봇별 keepout 마스크를 낼 로봇 (쉼표, 예: amr_01,amr_02). 그 로봇이 있는 구역·목적지 구역은 '
                        '그 로봇에게만 푼다. nav2.launch.py keepout_info_topic을 /<로봇>/congestion_keepout_info로 맞춘다'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'source', default_value='ground_truth',
            description='사람 위치 입력: ground_truth(손님 정답 위치) / cctv(/fleet/cctv_people 고정 카메라 인식)'),
        DeclareLaunchArgument(
            'coverage_file', default_value='',
            description='source:=cctv 카메라 시야 다각형 yaml. 비우면 site 기본 (식당 cctv_coverage_restaurant.yaml)'),
        DeclareLaunchArgument(
            'metric', default_value='count',
            description='원시 값: count(구역 안 사람 수 / capacity) / walkable(정적 지도의 통행 칸만, 0.7 인원 + 0.3 점유)'),
        DeclareLaunchArgument('map_file', default_value='', description='metric:=walkable 정적 지도 yaml. 비우면 site 기본'),
        DeclareLaunchArgument(
            'unknown_congestion', default_value='',
            description='source:=cctv 관측 불가 구역 혼잡도 (0~1). 비우면 노드 기본 0.7'),
        OpaqueFunction(function=_node),
    ])
