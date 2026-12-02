"""식당 프로필(footprint·MPPI·로컬 창·속도 평활기·다른 로봇 레이어)·혼잡도 costmap 필터 오버레이 (amr_bringup.nav2_profile). ROS 없이 돈다."""

import ast
import copy
import os

import pytest
import yaml

from amr_bringup.nav2_profile import (
    RESTAURANT_CIRCUMSCRIBED_RADIUS, RESTAURANT_MAX_V, build_overrides, congestion_filter_overrides, mppi_horizon,
    profile_overrides, restaurant_mppi_window, uses_velocity_smoother)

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
    # 몸 외접 반지름 약 0.39 m (driving-budget.md 4절)
    assert RESTAURANT_CIRCUMSCRIBED_RADIUS == pytest.approx(0.39, abs=0.005)
    # 순항 속도는 식당만 0.8 (물류센터 DWA 0.5는 Nav KPI 기준이라 그대로)
    assert overrides['MPPI']['vx_max'] == pytest.approx(0.8)
    assert nav2_params['controller_server']['ros__parameters']['DWA']['max_v'] == pytest.approx(0.5)


def test_dwa_escape_stays_off_by_default_and_restaurant_has_no_dwa_overrides(nav2_params):
    # 물류센터 Nav KPI는 탈출 없이 쟀다 (#395 리뷰): 기본 yaml은 끔(0.0). 식당은 MPPI라 DWA 덮어쓰기(탈출 3 s 포함)가 없다
    assert nav2_params['controller_server']['ros__parameters']['DWA']['escape_after_s'] == 0.0
    assert 'DWA' not in profile_overrides(nav2_params, 'restaurant')
    assert 'DWA' not in profile_overrides(nav2_params, 'warehouse')


def test_restaurant_follow_path_is_mppi_without_dwa_settings(nav2_params):
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    assert follow['plugin'] == 'nav2_mppi_controller::MPPIController'
    # Nav2 기본 critic 구성 + 식당 값
    assert follow['critics'] == [
        'ConstraintCritic', 'ObstaclesCritic', 'GoalCritic', 'GoalAngleCritic', 'PathAlignCritic',
        'PathFollowCritic', 'PathAngleCritic', 'PreferForwardCritic']
    assert follow['motion_model'] == 'DiffDrive'
    assert (follow['vx_max'], follow['vx_min'], follow['wz_max']) == pytest.approx((0.8, 0.0, 1.5))
    assert (follow['time_steps'], follow['model_dt']) == (56, pytest.approx(0.05))
    assert follow['prune_distance'] == pytest.approx(2.5)
    # DWA 전용 키는 식당 FollowPath에 하나도 없다
    dwa = nav2_params['controller_server']['ros__parameters']['DWA']
    assert not (set(dwa) - {'plugin'}) & set(follow)
    # critic 블록은 일부 키만 덮어써도 나머지(Nav2 기본)는 남는다
    assert follow['ObstaclesCritic']['critical_weight'] == pytest.approx(20.0)


def test_restaurant_obstacles_critic_inflation_matches_local_costmap(nav2_params):
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    inflation = nav2_params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
    assert follow['ObstaclesCritic']['inflation_radius'] == inflation['inflation_radius']
    assert follow['ObstaclesCritic']['cost_scaling_factor'] == inflation['cost_scaling_factor']


def test_obstacles_critic_follows_profile_local_inflation(nav2_params, monkeypatch):
    # 프로필이 로컬 팽창을 바꾸면 critic도 합쳐진 local_costmap 값을 따라간다 (원본 yaml 값에 머물면 안 된다)
    import amr_bringup.nav2_profile as nav2_profile
    original = nav2_profile._restaurant_costmap

    def with_local_inflation(obstacle_scan):
        costmap = original(obstacle_scan)
        if obstacle_scan:  # 로컬 쪽만 (전역은 빈 dict로 부른다)
            costmap['inflation_layer'] = {'inflation_radius': 0.77}
        return costmap

    monkeypatch.setattr(nav2_profile, '_restaurant_costmap', with_local_inflation)
    overrides = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    local = overrides['local_costmap']['local_costmap']['ros__parameters']
    critic = overrides['controller_server']['ros__parameters']['FollowPath']['ObstaclesCritic']
    base = nav2_params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
    assert local['inflation_layer']['inflation_radius'] == pytest.approx(0.77)
    assert critic['inflation_radius'] == pytest.approx(0.77)
    # 프로필이 안 바꾼 키는 원본 값
    assert critic['cost_scaling_factor'] == base['cost_scaling_factor']


# --- MPPI 창 불변 조건 (docs/algorithms/driving-budget.md 4절) ---

def _restaurant_local(nav2_params):
    return build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['local_costmap']['local_costmap'][
        'ros__parameters']


def test_mppi_horizon_from_speed_time_steps_model_dt(nav2_params):
    mppi = nav2_params['controller_server']['ros__parameters']['MPPI']
    horizon = mppi_horizon(RESTAURANT_MAX_V, mppi['time_steps'], mppi['model_dt'])
    assert horizon == pytest.approx(0.8 * 56 * 0.05) == pytest.approx(2.24)
    assert restaurant_mppi_window(nav2_params)['horizon'] == pytest.approx(horizon)


def test_local_window_half_width_covers_horizon_body_and_one_update(nav2_params):
    window = restaurant_mppi_window(nav2_params)
    local = _restaurant_local(nav2_params)
    update = RESTAURANT_MAX_V / nav2_params['local_costmap']['local_costmap']['ros__parameters']['update_frequency']
    assert update == pytest.approx(0.16)
    required = window['horizon'] + RESTAURANT_CIRCUMSCRIBED_RADIUS + update
    for key in ('width', 'height'):
        # local_costmap width·height는 정수 [m] 파라미터다 (실수면 타입 오류로 안 뜬다)
        assert isinstance(local[key], int) and not isinstance(local[key], bool)
        assert local[key] / 2 >= required
    assert (local['width'], local['height']) == (6, 6)


def test_local_obstacle_marking_and_clearing_ranges_cover_window(nav2_params):
    local = _restaurant_local(nav2_params)
    scan = local['obstacle_layer']['scan']
    half = local['width'] / 2
    assert scan['obstacle_max_range'] >= half
    assert scan['raytrace_max_range'] >= scan['obstacle_max_range'] + 0.5
    assert (scan['obstacle_max_range'], scan['raytrace_max_range']) == pytest.approx((3.0, 3.5))
    # 높이 조건은 그대로 같이 간다
    assert scan['max_obstacle_height'] == 2.0


def test_mppi_prune_distance_covers_horizon(nav2_params):
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    assert follow['prune_distance'] >= restaurant_mppi_window(nav2_params)['horizon']


def test_window_follows_speed_and_time_steps(nav2_params):
    # 손으로 박은 값이 아니라 원본에서 계산된다: time_steps를 늘리면 창·prune_distance도 커진다
    longer = copy.deepcopy(nav2_params)
    longer['controller_server']['ros__parameters']['MPPI']['time_steps'] = 80  # H = 3.2 m
    window = restaurant_mppi_window(longer)
    assert window['horizon'] == pytest.approx(3.2)
    assert window['width'] / 2 >= 3.2 + RESTAURANT_CIRCUMSCRIBED_RADIUS + 0.16
    assert window['prune_distance'] >= 3.2
    assert window['obstacle_max_range'] >= window['width'] / 2


def test_global_costmap_window_unchanged_in_restaurant(nav2_params):
    gc = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['global_costmap']['global_costmap'][
        'ros__parameters']
    assert 'width' not in gc
    assert set(gc['obstacle_layer']['scan']) == {'max_obstacle_height'}


# --- 속도 평활기 ---

def test_velocity_smoother_only_in_restaurant_with_mppi_limits(nav2_params):
    assert uses_velocity_smoother('restaurant') and not uses_velocity_smoother('warehouse')
    assert 'velocity_smoother' not in build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    smoother = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['velocity_smoother'][
        'ros__parameters']
    assert smoother['max_velocity'] == pytest.approx([0.8, 0.0, 1.5])
    assert smoother['min_velocity'] == pytest.approx([0.0, 0.0, -1.5])
    assert smoother['odom_topic'] == 'odometry/local'
    base = nav2_params['velocity_smoother']['ros__parameters']
    # 가속 한계 1.0 m/s^2 이하 (로봇 스펙), 실제 속도 기준(안전 노드가 세웠다 풀어도 0에서 다시 가속)
    assert 0 < base['max_accel'][0] <= 1.0 and -1.0 <= base['max_decel'][0] < 0
    assert base['feedback'] == 'CLOSED_LOOP'
    assert base['smoothing_frequency'] == nav2_params['controller_server']['ros__parameters']['controller_frequency']


def test_velocity_smoother_survives_yaml_round_trip(nav2_params):
    overrides = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    restored = yaml.safe_load(yaml.safe_dump(overrides))
    assert restored['velocity_smoother']['ros__parameters']['max_velocity'] == pytest.approx([0.8, 0.0, 1.5])
    assert restored['controller_server']['ros__parameters']['FollowPath']['ObstaclesCritic']['enabled'] is True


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
    follow = overrides['controller_server']['ros__parameters']['FollowPath']
    assert gc['plugins'][-1] == 'keepout_filter'
    assert 'footprint' in gc and gc['footprint'] == lc['footprint']
    assert 'plugins' not in lc  # 필터는 전역 costmap에만 붙는다
    assert follow['vx_max'] == pytest.approx(0.8)
    # MPPI 블록의 다른 값(vx_max·prune_distance 말고)은 기존 nav2_params.yaml 그대로다
    base_mppi = nav2_params['controller_server']['ros__parameters']['MPPI']
    assert follow['wz_max'] == base_mppi['wz_max']
    assert follow['batch_size'] == base_mppi['batch_size']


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


def test_fleet_peer_layer_on_in_both_profiles_with_serving_body_in_restaurant(nav2_params):
    for costmap in ('global_costmap', 'local_costmap'):
        params = nav2_params[costmap][costmap]['ros__parameters']
        plugins = params['plugins']
        # 팽창되도록 inflation_layer 앞
        assert plugins.index('fleet_peer_layer') < plugins.index('inflation_layer')
        assert params['fleet_peer_layer']['enabled'] is True
    restaurant = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    for costmap in ('global_costmap', 'local_costmap'):
        # 다른 서빙 로봇은 LiDAR에 8 cm 원통 하나로만 보여(12/2 실측) 식당도 켠다. 크기는 서빙 로봇 몸
        peer = restaurant[costmap][costmap]['ros__parameters']['fleet_peer_layer']
        assert peer['enabled'] is True
        assert peer['peer_half_length'] == pytest.approx(0.565 / 2)
        assert peer['peer_half_width'] == pytest.approx(0.537 / 2)
        assert 'fleet_peer_layer' not in warehouse[costmap][costmap]['ros__parameters']


def test_warehouse_profile_unchanged(nav2_params):
    # 물류센터: FollowPath = yaml DWA 그대로, costmap·평활기 오버레이 없음
    overrides = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    params = nav2_params['controller_server']['ros__parameters']
    follow = overrides['controller_server']['ros__parameters']['FollowPath']
    assert follow == params['DWA']
    assert follow['plugin'] == 'amr_nav2_plugins::DwaController'
    assert set(overrides) == {'controller_server', 'global_costmap', 'local_costmap'}
    # 기본 yaml의 물류센터 값(로컬 창 3 x 3 m, 장애물 거리 2.5 / 3.0 m)도 그대로다
    local = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    assert (local['width'], local['height']) == (3, 3)
    assert (local['obstacle_layer']['scan']['obstacle_max_range'],
            local['obstacle_layer']['scan']['raytrace_max_range']) == pytest.approx((2.5, 3.0))
    assert 'MPPI' not in params['controller_plugins']
