"""식당 프로필(footprint·순항 속도)·혼잡도 costmap 필터 오버레이 (amr_bringup.nav2_profile). ROS 없이 돈다."""

import ast
import copy
import os

import pytest
import yaml

from amr_bringup.nav2_profile import (
    build_overrides, congestion_filter_overrides, planner_profile_overrides, profile_overrides)

PARAMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')


@pytest.fixture(scope='module')
def nav2_params():
    with open(PARAMS) as f:
        return yaml.safe_load(f)


def _footprint_half_extents(footprint_str):
    points = ast.literal_eval(footprint_str)
    return {abs(p[0]) for p in points}, {abs(p[1]) for p in points}


def test_warehouse_profile_adds_nothing(nav2_params):
    assert profile_overrides(nav2_params, 'warehouse') == {}


def test_restaurant_profile_matches_serving_robot_footprint(nav2_params):
    overrides = profile_overrides(nav2_params, 'restaurant')
    assert overrides['global_costmap']['footprint'] == overrides['local_costmap']['footprint']
    xs, ys = _footprint_half_extents(overrides['global_costmap']['footprint'])
    assert sorted(xs) == pytest.approx([0.565 / 2])
    assert sorted(ys) == pytest.approx([0.537 / 2])
    assert overrides['DWA']['footprint_half_length'] == pytest.approx(0.565 / 2)
    assert overrides['DWA']['footprint_half_width'] == pytest.approx(0.537 / 2)
    # 순항 속도는 식당만 0.8 (물류센터 0.5는 Nav KPI 기준이라 그대로)
    assert overrides['DWA']['max_v'] == pytest.approx(0.8)
    assert nav2_params['controller_server']['ros__parameters']['DWA']['max_v'] == pytest.approx(0.5)


def test_escape_is_on_in_the_restaurant_profile_only(nav2_params):
    # 물류센터 Nav KPI는 탈출 없이 쟀다 (#395 리뷰). 기본 yaml은 끔(0.0), 식당 프로필만 3 s
    assert nav2_params['controller_server']['ros__parameters']['DWA']['escape_after_s'] == 0.0
    assert profile_overrides(nav2_params, 'restaurant')['DWA']['escape_after_s'] == pytest.approx(3.0)
    assert 'DWA' not in profile_overrides(nav2_params, 'warehouse')


def test_restaurant_profile_scores_clearance_over_common_length_warehouse_keeps_each_trajectory(nav2_params):
    # 식당만 clearance를 같은 길이로 잰다 (폭 1.0 m 빈틈 입구 앞 기어가기). 물류센터는 False(각 궤적 그대로)
    assert profile_overrides(nav2_params, 'restaurant')['DWA']['clearance_common_length'] is True
    assert nav2_params['controller_server']['ros__parameters']['DWA']['clearance_common_length'] is False
    dwa = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    assert dwa['clearance_common_length'] is False


def test_restaurant_wraps_the_chosen_planner_with_escape_warehouse_keeps_it(nav2_params):
    # 식당만 GridBased 자리에 출발 탈출 planner를 얹고 원래 planner를 inner로 감싼다 (navigation.md 3-8). 물류센터는 그대로
    blocks = nav2_params['planner_server']['ros__parameters']
    assert blocks['planner_plugins'] == ['GridBased']
    assert blocks['GridBased']['plugin'] == 'nav2_navfn_planner/NavfnPlanner'
    navfn = planner_profile_overrides(nav2_params, 'restaurant', 'navfn')['GridBased']
    assert navfn['plugin'] == 'amr_nav2_plugins::EscapeGlobalPlanner'
    assert navfn['inner_plugin'] == blocks['GridBased']['plugin']
    assert navfn['escape_max_distance'] == pytest.approx(0.5)
    astar = planner_profile_overrides(nav2_params, 'restaurant', 'astar')['GridBased']
    assert astar['inner_plugin'] == blocks['AStar']['plugin']
    assert blocks['EscapePlanner']['inner_plugin'] == blocks['GridBased']['plugin']  # astar가 yaml 블록을 바꾸지 않는다
    assert planner_profile_overrides(nav2_params, 'warehouse', 'navfn') == {}
    restaurant = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    assert restaurant['planner_server']['ros__parameters']['GridBased']['plugin'] == navfn['plugin']
    for planner in ('navfn', 'astar'):
        warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local', planner=planner)
        assert warehouse['planner_server']['ros__parameters'] == {}


def test_unknown_profile_is_rejected(nav2_params):
    with pytest.raises(ValueError):
        profile_overrides(nav2_params, 'cafeteria')


def test_none_filter_adds_nothing():
    assert congestion_filter_overrides('none') == {}


def test_keepout_filter_appends_to_base_plugins_and_uses_congestion_node_topic():
    overrides = congestion_filter_overrides('keepout')
    assert overrides['plugins'] == ['static_layer', 'obstacle_layer', 'fleet_peer_layer', 'inflation_layer', 'keepout_filter']
    assert overrides['keepout_filter']['plugin'] == 'nav2_costmap_2d::KeepoutFilter'
    # 절대 토픽 - 민지 혼잡도 노드(#296)가 내는 이름 그대로, 네임스페이스와 무관
    assert overrides['keepout_filter']['filter_info_topic'] == '/fleet/congestion_keepout_info'


def test_keepout_filter_can_use_a_per_robot_info_topic():
    # 혼잡도 노드에 robots를 주면 로봇별 정보 토픽 (그 로봇이 있는 구역·목적지 구역을 푼 마스크)
    overrides = congestion_filter_overrides('keepout', keepout_info_topic='/amr_01/congestion_keepout_info')
    assert overrides['keepout_filter']['filter_info_topic'] == '/amr_01/congestion_keepout_info'
    # 속도 필터는 공용 그대로
    assert congestion_filter_overrides('speed', keepout_info_topic='/amr_01/x')['speed_filter']['filter_info_topic'] \
        == '/fleet/congestion_speed_info'


def test_speed_filter_appends_to_base_plugins_and_uses_congestion_node_topic():
    overrides = congestion_filter_overrides('speed')
    assert overrides['plugins'] == ['static_layer', 'obstacle_layer', 'fleet_peer_layer', 'inflation_layer', 'speed_filter']
    assert overrides['speed_filter']['plugin'] == 'nav2_costmap_2d::SpeedFilter'
    assert overrides['speed_filter']['filter_info_topic'] == '/fleet/congestion_speed_info'
    # 지정 안 하면 speed_limit_topic은 그대로 - SpeedFilter 기본값(costmap 네임스페이스 기준)을 쓴다
    assert 'speed_limit_topic' not in overrides['speed_filter']


def test_speed_filter_speed_limit_topic_can_be_pointed_at_controller():
    # controller_server 기본 구독 토픽(<ns>/speed_limit)과 SpeedFilter 기본 발행 토픽
    # (<ns>/global_costmap/speed_limit)이 서로 달라 안 맞으면 평생 제한이 안 걸린다(실측 확인) -
    # nav2.launch.py가 로봇 네임스페이스로 만든 절대 경로를 넘겨줘야 한다
    overrides = congestion_filter_overrides('speed', speed_limit_topic='/amr_01/speed_limit')
    assert overrides['speed_filter']['speed_limit_topic'] == '/amr_01/speed_limit'


def test_keepout_filter_ignores_speed_limit_topic():
    # keepout은 속도 제한과 무관 - speed_limit_topic을 줘도 아무 효과 없어야 한다
    overrides = congestion_filter_overrides('keepout', speed_limit_topic='/amr_01/speed_limit')
    assert 'speed_limit_topic' not in overrides['keepout_filter']


def test_unknown_filter_is_rejected():
    with pytest.raises(ValueError):
        congestion_filter_overrides('block')


def test_build_overrides_warehouse_none_keeps_existing_dwa_config_and_empty_costmaps(nav2_params):
    overrides = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    dwa = nav2_params['controller_server']['ros__parameters']['DWA']
    assert overrides['controller_server']['ros__parameters']['FollowPath'] == dwa
    assert overrides['controller_server']['ros__parameters']['odom_topic'] == 'odometry/local'
    assert overrides['global_costmap']['global_costmap']['ros__parameters'] == {}
    assert overrides['local_costmap']['local_costmap']['ros__parameters'] == {}


def test_build_overrides_restaurant_keepout_combines_footprint_and_filter(nav2_params):
    overrides = build_overrides(nav2_params, 'restaurant', 'keepout', 'odometry/local')
    gc = overrides['global_costmap']['global_costmap']['ros__parameters']
    lc = overrides['local_costmap']['local_costmap']['ros__parameters']
    dwa = overrides['controller_server']['ros__parameters']['FollowPath']
    assert gc['plugins'][-1] == 'keepout_filter'
    assert 'footprint' in gc and gc['footprint'] == lc['footprint']
    assert 'plugins' not in lc  # 필터는 전역 costmap에만 붙는다
    assert dwa['footprint_half_length'] == pytest.approx(0.565 / 2)
    assert dwa['footprint_half_width'] == pytest.approx(0.537 / 2)
    assert dwa['max_v'] == pytest.approx(0.8)
    # DWA 블록의 다른 값(footprint·max_v 말고)은 기존 nav2_params.yaml 그대로다
    base_dwa = nav2_params['controller_server']['ros__parameters']['DWA']
    assert dwa['max_w'] == base_dwa['max_w']


@pytest.mark.parametrize('filter_choice', ['none', 'keepout', 'speed'])
def test_restaurant_scan_height_reaches_both_costmaps_without_changing_base(nav2_params, filter_choice):
    original = copy.deepcopy(nav2_params)
    overrides = build_overrides(nav2_params, 'restaurant', filter_choice, 'odometry/local')
    # 최종 YAML 직렬화 이후에도 관측 소스(scan) 아래에 높이가 전달되어야 한다.
    restored = yaml.safe_load(yaml.safe_dump(overrides))
    for costmap in ('global_costmap', 'local_costmap'):
        params = restored[costmap][costmap]['ros__parameters']
        assert params['obstacle_layer']['scan']['max_obstacle_height'] == 2.0
    assert nav2_params == original
    warehouse = build_overrides(nav2_params, 'warehouse', filter_choice, 'odometry/local')
    for costmap in ('global_costmap', 'local_costmap'):
        assert 'obstacle_layer' not in warehouse[costmap][costmap]['ros__parameters']


def test_build_overrides_speed_filter_threads_speed_limit_topic_through(nav2_params):
    overrides = build_overrides(
        nav2_params, 'warehouse', 'speed', 'odometry/local', speed_limit_topic='/amr_01/speed_limit')
    gc = overrides['global_costmap']['global_costmap']['ros__parameters']
    assert gc['speed_filter']['speed_limit_topic'] == '/amr_01/speed_limit'


def test_filter_base_plugins_match_nav2_params_global_costmap(nav2_params):
    # 필터를 붙이면 plugins 목록 전체를 다시 주므로 기본 목록이 yaml과 어긋나면 레이어가 빠진다
    base = nav2_params['global_costmap']['global_costmap']['ros__parameters']['plugins']
    assert congestion_filter_overrides('keepout')['plugins'][:-1] == base


def test_fleet_peer_layer_off_only_in_restaurant(nav2_params):
    for costmap in ('global_costmap', 'local_costmap'):
        params = nav2_params[costmap][costmap]['ros__parameters']
        plugins = params['plugins']
        # 팽창되도록 inflation_layer 앞
        assert plugins.index('fleet_peer_layer') < plugins.index('inflation_layer')
        assert params['fleet_peer_layer']['enabled'] is True
    restaurant = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    for costmap in ('global_costmap', 'local_costmap'):
        assert restaurant[costmap][costmap]['ros__parameters']['fleet_peer_layer'] == {'enabled': False}
        assert 'fleet_peer_layer' not in warehouse[costmap][costmap]['ros__parameters']


def test_restaurant_global_inflation_centers_paths_in_wide_aisles(nav2_params):
    # 식당만 전역 팽창 반경을 넓힌다: 의자~의자 1.65 m 통로의 반폭(0.825 m)까지 비용이 남아야 가운데가 가장 싸다
    import math
    base = nav2_params['global_costmap']['global_costmap']['ros__parameters']['inflation_layer']
    radius = profile_overrides(nav2_params, 'restaurant')['global_costmap']['inflation_layer']['inflation_radius']
    assert radius >= 1.65 / 2 and base['inflation_radius'] == 0.55
    inscribed = 0.537 / 2

    def cost(d):
        return 0 if d > radius else 252 * math.exp(-base['cost_scaling_factor'] * (d - inscribed))
    assert cost(0.825) < cost(0.825 - 0.1) < cost(0.825 - 0.24)
    # 물류센터는 그대로, 지역 costmap도 그대로
    assert 'inflation_layer' not in profile_overrides(nav2_params, 'warehouse').get('global_costmap', {})
    assert 'inflation_layer' not in profile_overrides(nav2_params, 'restaurant')['local_costmap']
