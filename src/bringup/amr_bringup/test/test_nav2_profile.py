"""식당 프로필(footprint·MPPI·로컬 창·속도 평활기·다른 로봇 레이어)·혼잡도 costmap 필터 오버레이 (amr_bringup.nav2_profile). ROS 없이 돈다."""

import ast
import copy
import math
import os

import pytest
import yaml

from amr_bringup import nav2_profile
from amr_bringup.nav2_profile import (
    RESTAURANT_VX_STD,
    RESTAURANT_ACCEL, RESTAURANT_ANGULAR_ACCEL, RESTAURANT_BAND_HYSTERESIS, RESTAURANT_BAND_MINIMUM,
    RESTAURANT_BODY_CLEARANCE, RESTAURANT_CIRCUMSCRIBED_RADIUS, RESTAURANT_PATH_HORIZON_MIN,
    RESTAURANT_GLOBAL_INFLATION_RADIUS, RESTAURANT_GLOBAL_PEER_MIN_STILL_S, RESTAURANT_GLOBAL_PEER_MOVING_COST,
    RESTAURANT_GLOBAL_PEER_IDLE_STILL_S, RESTAURANT_GLOBAL_PEER_STAY_BY_MODE, RESTAURANT_GLOBAL_PEER_STILL_RADIUS_M,
    RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH, RESTAURANT_LOCALIZATION_ERROR,
    RESTAURANT_MAX_V, RESTAURANT_OBSTACLES_CRITIC, RESTAURANT_REACTION_TIME, RESTAURANT_SAFETY_MARGIN, build_overrides, congestion_filter_overrides, planner_profile_overrides,
    goal_rotation_speed, grown_footprint, mppi_horizon, profile_overrides, restaurant_mppi_window, safety_band_critic,
    uses_velocity_smoother)

PARAMS = os.path.join(os.path.dirname(__file__), '..', 'config', 'nav2_params.yaml')
# 안전 노드 설정 (같은 저장소 src/perception/amr_safety). SafetyBandCritic이 같은 값을 쓰는지 본다
SAFETY_CONFIG = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'perception', 'amr_safety', 'config')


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
    # 전역은 몸 사각형 그대로 (padding도 yaml 0.01 그대로), 로컬은 몸 ⊕ (e + s) - 아래 키운 모양 테스트
    xs, ys = _footprint_half_extents(overrides['global_costmap']['footprint'])
    assert sorted(xs) == pytest.approx([0.565 / 2])
    assert sorted(ys) == pytest.approx([0.537 / 2])
    assert 'footprint_padding' not in overrides['global_costmap']
    # 몸 외접 반지름 약 0.39 m (driving-budget.md 4절)
    assert RESTAURANT_CIRCUMSCRIBED_RADIUS == pytest.approx(0.39, abs=0.005)
    # 순항 속도는 식당만 0.8 (물류센터 DWA 0.5는 Nav KPI 기준이라 그대로)
    assert overrides['MPPI']['vx_max'] == pytest.approx(0.8)
    assert nav2_params['controller_server']['ros__parameters']['DWA']['max_v'] == pytest.approx(0.5)


def test_restaurant_mppi_noise_lets_cruise_reach_max_speed(nav2_params):
    # 12/5: vx_std 0.2면 MPPI 제어 비용(gamma/σ²)이 순항을 0.58 m/s에 묶었다 (벤치·GCP 판). 식당만 0.3으로 넓히고
    # 평형 순항 ∝ σ²/gamma (벤치 실측 σ 0.2·gamma 0.015 → 0.58, σ 0.1 → 0.14 ≈ 0.58/4). 예측 평형이 최고 속도 이상이어야 닿는다
    over = profile_overrides(nav2_params, 'restaurant')['MPPI']
    base = nav2_params['controller_server']['ros__parameters']['MPPI']
    assert over['vx_std'] == pytest.approx(RESTAURANT_VX_STD) == pytest.approx(0.3)
    assert 0.58 * (over['vx_std'] / 0.2) ** 2 * (0.015 / base['gamma']) >= over['vx_max']
    # 샘플 잡음은 최고 속도보다 작다 (잡음이 순항보다 크면 정지·후진 쪽 샘플이 절반을 넘는다)
    assert over['vx_std'] < over['vx_max']


def test_dwa_escape_stays_off_by_default_and_restaurant_has_no_dwa_overrides(nav2_params):
    # 물류센터 Nav KPI는 탈출 없이 쟀다 (#395 리뷰): 기본 yaml은 끔(0.0). 식당은 MPPI라 DWA 덮어쓰기(탈출 3 s 포함)가 없다
    assert nav2_params['controller_server']['ros__parameters']['DWA']['escape_after_s'] == 0.0
    assert 'DWA' not in profile_overrides(nav2_params, 'restaurant')
    assert 'DWA' not in profile_overrides(nav2_params, 'warehouse')


def test_restaurant_follow_path_is_mppi_without_dwa_settings(nav2_params):
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    # FollowPath = 회전 shim, 길 따라가기는 그 안의 MPPI (MPPI 파라미터는 같은 FollowPath.* 아래)
    assert follow['plugin'] == 'nav2_rotation_shim_controller::RotationShimController'
    assert follow['primary_controller'] == 'nav2_mppi_controller::MPPIController'
    # Nav2 기본 critic 구성(ObstaclesCritic → 같은 비용의 FootprintObstaclesCritic) + 식당 값 (SafetyBand 없음, #404)
    assert follow['critics'] == [
        'ConstraintCritic', 'FootprintObstaclesCritic', 'GoalCritic', 'GoalAngleCritic',
        'PathAlignCritic', 'PathFollowCritic', 'PathAngleCritic']
    assert follow['motion_model'] == 'DiffDrive'
    assert (follow['vx_max'], follow['vx_min'], follow['wz_max']) == pytest.approx((0.8, 0.0, 1.5))
    assert (follow['time_steps'], follow['model_dt']) == (56, pytest.approx(0.05))
    assert follow['prune_distance'] == pytest.approx(2.5)
    # DWA 전용 키는 식당 FollowPath에 하나도 없다
    dwa = nav2_params['controller_server']['ros__parameters']['DWA']
    assert not (set(dwa) - {'plugin'}) & set(follow)
    # critic 블록은 일부 키만 덮어써도 나머지(Nav2 기본)는 남는다
    assert follow[RESTAURANT_OBSTACLES_CRITIC]['critical_weight'] == pytest.approx(20.0)


def test_restaurant_obstacles_critic_inflation_matches_local_costmap(nav2_params):
    overrides = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    follow = overrides['controller_server']['ros__parameters']['FollowPath']
    base = nav2_params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
    local = _deep_merge(base, overrides['local_costmap']['local_costmap']['ros__parameters']['inflation_layer'])
    assert follow[RESTAURANT_OBSTACLES_CRITIC]['inflation_radius'] == local['inflation_radius']
    assert follow[RESTAURANT_OBSTACLES_CRITIC]['cost_scaling_factor'] == local['cost_scaling_factor']


def _deep_merge(base, over):
    merged = dict(base)
    merged.update(over)
    return merged


def test_obstacles_critic_follows_profile_local_inflation(nav2_params, monkeypatch):
    # 프로필이 로컬 팽창을 바꾸면 critic도 합쳐진 local_costmap 값을 따라간다 (원본 yaml 값에 머물면 안 된다)
    monkeypatch.setattr(nav2_profile, 'restaurant_local_inflation_radius', lambda resolution: 0.77)
    overrides = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    local = overrides['local_costmap']['local_costmap']['ros__parameters']
    critic = overrides['controller_server']['ros__parameters']['FollowPath'][RESTAURANT_OBSTACLES_CRITIC]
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
    # 내다본 끝 자세의 키운 몸(로컬 footprint) 전체가 창 안
    required = window['horizon'] + RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE + update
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
    assert window['width'] / 2 >= 3.2 + RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE + 0.16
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
    # 가속 한계는 식당 기준 원본 a·회전 가속에서
    assert smoother['max_accel'] == pytest.approx([RESTAURANT_ACCEL, 0.0, RESTAURANT_ANGULAR_ACCEL])
    assert smoother['max_decel'] == pytest.approx([-RESTAURANT_ACCEL, 0.0, -RESTAURANT_ANGULAR_ACCEL])
    base = nav2_params['velocity_smoother']['ros__parameters']
    # 가속 한계 1.0 m/s^2 이하 (로봇 스펙), 실제 속도 기준(안전 노드가 세웠다 풀어도 0에서 다시 가속)
    assert 0 < base['max_accel'][0] <= 1.0 and -1.0 <= base['max_decel'][0] < 0
    assert base['feedback'] == 'CLOSED_LOOP'
    assert base['smoothing_frequency'] == nav2_params['controller_server']['ros__parameters']['controller_frequency']


def test_velocity_smoother_survives_yaml_round_trip(nav2_params):
    overrides = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    restored = yaml.safe_load(yaml.safe_dump(overrides))
    assert restored['velocity_smoother']['ros__parameters']['max_velocity'] == pytest.approx([0.8, 0.0, 1.5])
    assert restored['controller_server']['ros__parameters']['FollowPath'][RESTAURANT_OBSTACLES_CRITIC]['enabled'] is True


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
    follow = overrides['controller_server']['ros__parameters']['FollowPath']
    assert gc['plugins'][-1] == 'keepout_filter'
    assert 'footprint' in gc and 'footprint' in lc
    assert 'keepout_filter' not in lc['plugins']  # 필터는 전역 costmap에만 붙는다
    assert 'people_layer' in lc['plugins'] and 'people_layer' not in gc['plugins']  # 사람 층은 로컬만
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


def test_fleet_peer_mode_wall_restores_all_walls(nav2_params):
    # 켬/끔 비교 스위치: wall(기본)이면 전역 다른 로봇 키가 하나도 안 얹혀 예전(모두 곧바로 벽)과 같다. 지역은 두 쪽 같다
    state = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local', fleet_peer_mode='state')
    wall = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    glob = wall['global_costmap']['global_costmap']['ros__parameters']['fleet_peer_layer']
    for key in ('stay_by_mode', 'min_still_s', 'idle_still_s', 'still_radius', 'moving_cost'):
        assert key not in glob
    assert wall['local_costmap'] == state['local_costmap']
    with pytest.raises(ValueError):
        build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local', fleet_peer_mode='off')


def test_restaurant_global_costmap_draws_only_still_peers(nav2_params):
    # 12/5: 지나가는 로봇을 전역에 그리면 경로가 뒤집혀 떠나는 로봇이 U턴했다. 전역만 제자리 로봇, 지역은 모두 (state 스위치)
    restaurant = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local', fleet_peer_mode='state')
    glob = restaurant['global_costmap']['global_costmap']['ros__parameters']['fleet_peer_layer']
    local = restaurant['local_costmap']['local_costmap']['ros__parameters']['fleet_peer_layer']
    assert glob['min_still_s'] == pytest.approx(RESTAURANT_GLOBAL_PEER_MIN_STILL_S)
    # 머무는 로봇은 상태(BUSY 아님)로 가린다. 지역은 상태와 상관없이 모두 벽
    assert glob['stay_by_mode'] is True and RESTAURANT_GLOBAL_PEER_STAY_BY_MODE is True
    assert 'stay_by_mode' not in local
    # BUSY 로봇 대비 문턱은 관제 대치 해소(fleet_manager.yaml traffic.standoff still_s) + 양보 서 있기(zone_client yield_hold_s 8 s)
    # 보다 길게: 짧으면 대치 해소가 끝나기 전에 상대가 벽이 되어 경로가 뒤집혔다 (12/5 맥 pick1, 8 s). 저장소 안에서만 파일과 맞춰 본다
    fleet_yaml = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config',
                              'fleet_manager.yaml')
    standoff_still_s = 10.0
    if os.path.exists(fleet_yaml):
        with open(fleet_yaml, encoding='utf-8') as f:
            standoff_still_s = yaml.safe_load(f)['fleet_manager']['ros__parameters']['traffic']['standoff']['still_s']
    assert RESTAURANT_GLOBAL_PEER_MIN_STILL_S > standoff_still_s + 8.0
    # 직원 호출(amr_bt handoff_timeout_s 60 s)보다 먼저 — 겹치면 한 작업에 호출이 하나 더 붙는다
    assert RESTAURANT_GLOBAL_PEER_MIN_STILL_S <= 60.0 / 2
    # IDLE 벽은 배달 뒤 복귀(fleet_manager assignment.idle_return_s)보다 늦게: 그 창에 벽이면 경로가 뒤집힌다
    idle_return_s = 10.0
    if os.path.exists(fleet_yaml):
        with open(fleet_yaml, encoding='utf-8') as f:
            idle_return_s = yaml.safe_load(f)['fleet_manager']['ros__parameters']['assignment']['idle_return_s']
    assert glob['idle_still_s'] == pytest.approx(RESTAURANT_GLOBAL_PEER_IDLE_STILL_S)
    assert RESTAURANT_GLOBAL_PEER_IDLE_STILL_S > idle_return_s
    # 제자리 반경은 대치 양보 거리(zone_client yield_distance_m)보다 커야 대비 문턱이 온다
    zc_yaml = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'navigation', 'amr_zone_client', 'config',
                           'zone_client.yaml')
    yield_m = 0.6
    if os.path.exists(zc_yaml):
        with open(zc_yaml, encoding='utf-8') as f:
            yield_m = next(iter(yaml.safe_load(f).values()))['ros__parameters']['yield_distance_m']
    assert glob['still_radius'] == pytest.approx(RESTAURANT_GLOBAL_PEER_STILL_RADIUS_M)
    assert RESTAURANT_GLOBAL_PEER_STILL_RADIUS_M > yield_m
    assert 'still_radius' not in local and 'idle_still_s' not in local
    assert local.get('min_still_s', 0.0) == 0.0
    # 지나가는 로봇은 벽 아래 비용: 짧게 돌 수 있을 때만 돈다 (0이면 안 그림, 253 이상이면 벽과 같음)
    assert glob['moving_cost'] == RESTAURANT_GLOBAL_PEER_MOVING_COST
    assert 0 < RESTAURANT_GLOBAL_PEER_MOVING_COST < 253


def test_warehouse_profile_unchanged(nav2_params):
    # 물류센터: FollowPath = yaml DWA 그대로, costmap·평활기 오버레이 없음
    overrides = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    params = nav2_params['controller_server']['ros__parameters']
    follow = overrides['controller_server']['ros__parameters']['FollowPath']
    assert follow == params['DWA']
    assert follow['plugin'] == 'amr_nav2_plugins::DwaController'
    # planner_server는 키만 있고 빈 덮어쓰기 (출발 탈출 EscapePlanner는 식당만, PR #402)
    assert set(overrides) == {'controller_server', 'planner_server', 'global_costmap', 'local_costmap'}
    assert overrides['planner_server']['ros__parameters'] == {}
    # 기본 yaml의 물류센터 값(로컬 창 3 x 3 m, 장애물 거리 2.5 / 3.0 m)도 그대로다
    local = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    assert (local['width'], local['height']) == (3, 3)
    assert (local['obstacle_layer']['scan']['obstacle_max_range'],
            local['obstacle_layer']['scan']['raytrace_max_range']) == pytest.approx((2.5, 3.0))
    assert 'MPPI' not in params['controller_plugins']


# --- 식당 기준 원본 한 곳에서 계산 (driving-budget.md 4-1절) ---

def test_restaurant_source_constants_are_the_shared_promise():
    # 모든 병렬 작업(안전 노드 앞 띠, 목표 자리 검사)이 같은 값을 쓴다
    assert (RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH) == pytest.approx((0.2825, 0.2685))
    assert RESTAURANT_CIRCUMSCRIBED_RADIUS == pytest.approx(0.390, abs=1e-3)
    assert (RESTAURANT_LOCALIZATION_ERROR, RESTAURANT_SAFETY_MARGIN) == pytest.approx((0.05, 0.05))
    assert RESTAURANT_BODY_CLEARANCE == pytest.approx(RESTAURANT_LOCALIZATION_ERROR + RESTAURANT_SAFETY_MARGIN)
    assert (RESTAURANT_REACTION_TIME, RESTAURANT_ACCEL, RESTAURANT_MAX_V) == pytest.approx((0.3, 1.0, 0.8))


def test_layer_order_global_inflation_over_mppi_clearance_over_safety_line():
    # 설계 원칙: 전역 팽창 0.85 > MPPI 몸 모양 여유 e+s 0.10 > 안전선 0.05
    assert RESTAURANT_GLOBAL_INFLATION_RADIUS == pytest.approx(0.85)
    assert RESTAURANT_GLOBAL_INFLATION_RADIUS > RESTAURANT_BODY_CLEARANCE > RESTAURANT_SAFETY_MARGIN


def _signed_area(points):
    return 0.5 * sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1]))


def _rect_distance(x, y, hl, hw):
    dx, dy = max(abs(x) - hl, 0.0), max(abs(y) - hw, 0.0)
    return math.hypot(dx, dy)


def test_grown_footprint_is_body_plus_clearance_everywhere():
    points = grown_footprint(RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH, RESTAURANT_BODY_CLEARANCE)
    assert len(points) == 12
    # 꼭짓점이 모두 몸 사각형에서 정확히 e + s 밖 (원호 위)
    for x, y in points:
        assert _rect_distance(x, y, RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH) == pytest.approx(
            RESTAURANT_BODY_CLEARANCE, abs=1e-4)
    # 외접 = 몸 외접 + e + s = 목표 자리 회전 반경 0.49 (padding처럼 모서리가 대각선으로 0.53까지 나가지 않는다)
    assert max(math.hypot(x, y) for x, y in points) == pytest.approx(
        RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE, abs=1e-3)
    assert max(math.hypot(x, y) for x, y in points) == pytest.approx(0.49, abs=0.005)
    # 옆·앞 폭 = 반폭·반길이 + e + s
    assert max(abs(y) for _, y in points) == pytest.approx(RESTAURANT_HALF_WIDTH + RESTAURANT_BODY_CLEARANCE)
    assert max(abs(x) for x, _ in points) == pytest.approx(RESTAURANT_HALF_LENGTH + RESTAURANT_BODY_CLEARANCE)
    # 한 방향(시계)으로 도는 단순 다각형 - 넓이가 사각형 ⊕ 원(호를 현으로 깎은 만큼 조금 작다)과 같다
    expected = (4 * RESTAURANT_HALF_LENGTH * RESTAURANT_HALF_WIDTH
                + 2 * RESTAURANT_BODY_CLEARANCE * 2 * (RESTAURANT_HALF_LENGTH + RESTAURANT_HALF_WIDTH)
                + math.pi * RESTAURANT_BODY_CLEARANCE ** 2)
    area = _signed_area([tuple(p) for p in points])
    assert area < 0
    assert -area == pytest.approx(expected, rel=0.01)


def test_restaurant_local_footprint_is_grown_body_without_padding(nav2_params):
    local = _restaurant_local(nav2_params)
    points = ast.literal_eval(local['footprint'])
    assert points == grown_footprint(RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH, RESTAURANT_BODY_CLEARANCE)
    # 여유는 모양에 들어 있다 - padding을 더하면 두 번 센다
    assert local['footprint_padding'] == 0.0


def test_local_inflation_covers_grown_body_circumscribed_plus_one_cell(nav2_params):
    # ObstaclesCritic은 중심 칸 비용이 "키운 몸 외접 거리의 팽창 비용" 이상일 때만 몸 모양을 검사한다 -
    # 팽창이 외접보다 짧으면 그 사이 칸이 0이라 모서리 검사를 건너뛴다
    local = _restaurant_local(nav2_params)
    base = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    grown_circumscribed = RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE
    radius = local['inflation_layer']['inflation_radius']
    assert radius >= grown_circumscribed + base['resolution']
    assert radius == pytest.approx(0.55)
    # 물류센터 기본 yaml 값은 그대로
    assert base['inflation_layer']['inflation_radius'] == pytest.approx(0.5)


def test_restaurant_global_inflation_is_085_and_warehouse_keeps_055(nav2_params):
    restaurant = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')
    gc = restaurant['global_costmap']['global_costmap']['ros__parameters']
    assert gc['inflation_layer'] == {'inflation_radius': pytest.approx(0.85)}
    warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    assert 'inflation_layer' not in warehouse['global_costmap']['global_costmap']['ros__parameters']
    assert nav2_params['global_costmap']['global_costmap']['ros__parameters']['inflation_layer'][
        'inflation_radius'] == pytest.approx(0.55)


def test_obstacles_critic_checks_footprint_with_body_clearance_margin(nav2_params):
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    critic = follow[RESTAURANT_OBSTACLES_CRITIC]
    assert critic['consider_footprint'] is True
    assert critic['collision_margin_distance'] == pytest.approx(RESTAURANT_BODY_CLEARANCE)
    # 원본은 nav2_profile 한 곳: yaml MPPI 블록에는 이 둘을 적지 않는다
    base = nav2_params['controller_server']['ros__parameters']['MPPI']['ObstaclesCritic']
    assert 'consider_footprint' not in base and 'collision_margin_distance' not in base


def test_restaurant_swaps_obstacles_critic_for_same_cost_footprint_critic(nav2_params):
    # 계산량만 줄인 같은 비용 critic (amr_nav2_plugins FootprintObstaclesCritic): 목록 자리·가중치·여유는 ObstaclesCritic 그대로
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    base = nav2_params['controller_server']['ros__parameters']['MPPI']
    assert RESTAURANT_OBSTACLES_CRITIC == 'FootprintObstaclesCritic'
    assert 'ObstaclesCritic' not in follow['critics']
    assert follow['critics'].index(RESTAURANT_OBSTACLES_CRITIC) == base['critics'].index('ObstaclesCritic')
    critic = follow[RESTAURANT_OBSTACLES_CRITIC]
    for key, value in base['ObstaclesCritic'].items():
        assert critic[key] == value
    # critics 목록 이름 = "mppi::critics::" + 이름으로 pluginlib이 찾는다 - amr_nav2_plugins가 내보내는 클래스여야 한다
    critics_xml = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'navigation', 'amr_nav2_plugins',
                               'critics.xml')
    with open(critics_xml) as f:
        assert f'type="mppi::critics::{RESTAURANT_OBSTACLES_CRITIC}"' in f.read()
    # 물류센터(DWA)는 그대로
    warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    assert RESTAURANT_OBSTACLES_CRITIC not in warehouse['controller_server']['ros__parameters']['FollowPath']


def test_mppi_sampling_stays_nav2_default(nav2_params):
    # Humble 1.1.20 MPPI에는 가속 제한이 없고, 12/2 측정에서 평활기 잘림의 98 % 이상이 MPPI 샘플 분산이 아닌
    # 정지·뒤 단계 속도 제한·가속 따라잡기라 분산은 Nav2 기본 그대로 둔다 (driving-budget.md 4-1절)
    mppi = nav2_params['controller_server']['ros__parameters']['MPPI']
    assert (mppi['vx_std'], mppi['wz_std'], mppi['temperature'], mppi['gamma']) == pytest.approx((0.2, 0.4, 0.3, 0.015))


# --- 목표 방향 제자리 회전 (rotation shim) ---

def _restaurant_follow(nav2_params):
    return build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']


def test_shim_rotates_in_place_to_goal_heading_inside_goal_tolerance(nav2_params):
    follow = _restaurant_follow(nav2_params)
    assert follow['rotate_to_goal_heading'] is True
    assert follow['closed_loop'] is True
    # 회전 가속 = 평활기 회전 가속 (shim이 평활기보다 빠르게 올리면 평활기가 자른다)
    smoother = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['velocity_smoother'][
        'ros__parameters']
    assert follow['max_angular_accel'] == pytest.approx(smoother['max_accel'][2])


def test_goal_rotation_speed_stops_inside_yaw_tolerance(nav2_params):
    follow = _restaurant_follow(nav2_params)
    tol = nav2_params['controller_server']['ros__parameters']['general_goal_checker']['yaw_goal_tolerance']
    w = follow['rotate_to_heading_angular_vel']
    assert w == pytest.approx(goal_rotation_speed(tol))
    # 판정 뒤 더 도는 각 = 반응 t 동안 + 회전 가속으로 세우는 동안 ≤ 2·tol (허용 한쪽 끝에서 판정돼도 반대쪽 끝 안)
    overshoot = w * RESTAURANT_REACTION_TIME + w ** 2 / (2 * RESTAURANT_ANGULAR_ACCEL)
    assert overshoot == pytest.approx(2 * tol, abs=2e-3)
    assert w == pytest.approx(1.07, abs=0.005)
    # 회전 속도 한계(MPPI wz_max = 평활기 max_velocity) 안
    assert w <= follow['wz_max']


def test_shim_start_rotation_only_when_path_is_behind(nav2_params):
    follow = _restaurant_follow(nav2_params)
    # 경로 0.5 m 앞이 옆보다 뒤(> 90°)일 때만 서서 돈다: MPPI는 뒤로 못 가 크게 돈다. 90° 이하는 MPPI 곡선 (모퉁이마다 서지 않게)
    assert follow['angular_dist_threshold'] == pytest.approx(math.pi / 2)
    assert follow['vx_min'] == 0.0
    assert 0 < follow['angular_disengage_threshold'] < follow['angular_dist_threshold']


def test_shim_samples_path_down_to_goal_tolerance(nav2_params):
    # 방향을 잡아 주는 것에 빈틈이 없게: shim은 경로 위 forward_sampling_distance 앞 점이 없으면(남은 경로가 더 짧으면)
    # MPPI에 넘긴다 (Humble 1.1.20 "Unable to find a sampling point ... passing off"). 그 거리가 xy 허용보다 길면
    # xy 허용 ~ 그 거리 사이는 shim 출발 회전도, shim 목표 방향 회전도, MPPI 목표 방향도 없다.
    # 12/3 기준선 aisle2 amr_02: 목표 0.31 m 앞에서 목표를 등지고(약 100°) 서서 MPPI가 0.08 rad/s만 내다 60 s
    follow = _restaurant_follow(nav2_params)
    xy_tol = nav2_params['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
    assert follow['forward_sampling_distance'] == pytest.approx(xy_tol)


def test_mppi_turns_toward_path_until_goal_tolerance(nav2_params):
    # 방향 잡아 주는 것에 빈 띠가 없게: PathAngle(경로 방향)은 goal_checker xy 허용까지, 그 안은 shim·GoalAngle(목표 방향).
    # 기본 0.5면 0.25~0.5 m에서 꺾어 들어가는 마지막 구간에 아무도 몸을 안 돌려 MPPI가 선다 (12/4 매장 카운터 23번)
    follow = _restaurant_follow(nav2_params)
    xy_tol = nav2_params['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
    assert follow['PathAngleCritic']['threshold_to_consider'] == pytest.approx(xy_tol)
    assert follow['PathAngleCritic']['enabled'] is True
    assert follow['PathAngleCritic']['threshold_to_consider'] == pytest.approx(
        follow['GoalAngleCritic']['threshold_to_consider'])


def test_mppi_goal_heading_only_inside_goal_tolerance(nav2_params):
    # 위치 먼저, 방향은 나중: MPPI가 목표 방향을 보는 거리 <= shim이 넘겨받는 거리(goal_checker xy 허용).
    # 더 멀면 들어온 방향과 반대인 자리(대기 wait_1~5: 북쪽으로 들어와 남쪽을 본다)에서 위치에 닿기 전 제자리에서
    # 남쪽으로 돌고, 목표가 등 뒤라 뒤로 못 가는 MPPI가 0만 낸다 (12/3 integ1 amr_01, wait_1 31 cm 앞)
    follow = _restaurant_follow(nav2_params)
    xy_tol = nav2_params['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
    assert follow['GoalAngleCritic']['threshold_to_consider'] <= xy_tol
    assert follow['GoalAngleCritic']['enabled'] is True  # shim 회전이 충돌 검사로 빠질 때 MPPI가 대신 돈다
    # 0.25 ~ 0.5 m에서 위치로 끌어당기는 critic은 남아 있다
    assert follow['GoalCritic']['threshold_to_consider'] > xy_tol
    assert follow['vx_min'] == 0.0


def test_warehouse_follow_path_has_no_shim(nav2_params):
    follow = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    assert 'primary_controller' not in follow and 'rotate_to_goal_heading' not in follow


# --- 안전 노드 규칙을 MPPI가 미리 보기 (amr_nav2_plugins SafetyBandCritic) ---

def _safety_params(name):
    with open(os.path.join(SAFETY_CONFIG, name)) as f:
        return yaml.safe_load(f)['/**/safety']['ros__parameters']


def test_safety_band_critic_off_like_pr404(nav2_params):
    base = nav2_params['controller_server']['ros__parameters']['MPPI']
    # 원본 yaml MPPI 블록에는 없다 - 식당 프로필이 기준 원본에서 넣는다
    assert 'SafetyBandCritic' not in base['critics'] and 'SafetyBandCritic' not in base
    warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odometry/local')
    assert 'SafetyBandCritic' not in warehouse['controller_server']['ros__parameters']['FollowPath']
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    # #404와 같게 식당에도 넣지 않는다 (효과 측정 없음, 점수판 12/3 14시)
    assert 'SafetyBandCritic' not in follow['critics'] and 'SafetyBandCritic' not in follow


def test_safety_band_critic_uses_safety_node_rule_from_source(nav2_params):
    # 안전 노드(식당 = safety.yaml + safety_restaurant.yaml)와 같은 띠·옆 여유·몸 크기여야 MPPI가 막힐 궤적을 미리 안다
    safety = _deep_merge(_safety_params('safety.yaml'), _safety_params('safety_restaurant.yaml'))
    assert safety['front_band_enabled'] is True
    critic = safety_band_critic(0.05)
    assert critic['reaction_time'] == pytest.approx(safety['front_band_reaction_time']) == RESTAURANT_REACTION_TIME
    assert critic['decel'] == pytest.approx(safety['front_band_decel']) == RESTAURANT_ACCEL
    assert critic['stop_margin'] == pytest.approx(safety['front_band_stop_margin'])
    assert critic['band_minimum'] == pytest.approx(safety['front_band_minimum']) == RESTAURANT_BAND_MINIMUM
    assert critic['extra_margin'] == pytest.approx(safety['front_band_hysteresis']) == RESTAURANT_BAND_HYSTERESIS
    assert critic['side_margin'] == pytest.approx(safety['side_margin'])
    assert critic['horizon_min'] == pytest.approx(safety['path_horizon_min']) == RESTAURANT_PATH_HORIZON_MIN
    assert (critic['half_length'], critic['half_width']) == pytest.approx(
        (safety['robot_length'] / 2, safety['robot_width'] / 2))
    assert (critic['half_length'], critic['half_width']) == (RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH)
    assert critic['angular_accel'] == RESTAURANT_ANGULAR_ACCEL


def _deep_merge(base, over):
    out = dict(base)
    out.update(over)
    return out


def test_safety_band_critic_looks_ahead_reaction_time(nav2_params):
    # 지금(0)부터 반응 t(0.3 s)까지 0.15 s 간격: 스텝 0·3·6
    model_dt = nav2_params['controller_server']['ros__parameters']['MPPI']['model_dt']
    critic = safety_band_critic(model_dt)
    assert critic['step_stride'] == 3
    assert critic['check_steps'] == 3
    last = (critic['check_steps'] - 1) * critic['step_stride'] * model_dt
    assert last == pytest.approx(RESTAURANT_REACTION_TIME)
    # model_dt가 바뀌면 따라간다 (0.1 s면 간격 0.3 s라 스텝 0·3 = 0, 0.3 s)
    assert safety_band_critic(0.1)['check_steps'] == 2


def test_safety_band_weight_between_soft_critics_and_collision(nav2_params):
    # 막히는 샘플이 평균에서 빠질 만큼 크고(temperature 0.3에서 e^-333), 실제 충돌(collision_cost)보다는 늘 작다
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    critic = safety_band_critic(follow['model_dt'])
    worst = critic['cost_weight'] * critic['check_steps']
    assert worst < follow[RESTAURANT_OBSTACLES_CRITIC]['collision_cost']
    soft = [follow[name]['cost_weight'] for name in follow['critics'] if 'cost_weight' in follow.get(name, {})
            and name != 'SafetyBandCritic']
    assert critic['cost_weight'] > 5 * max(soft)
    assert critic['cost_weight'] / follow['temperature'] > 100


# ---------------------------------------------------------------------- 진행 감시 사다리 (amr_safety progress_ladder)
FLEET_TRAFFIC = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config',
                             'fleet_manager_restaurant_traffic.yaml')


def _ladder_params():
    with open(os.path.join(SAFETY_CONFIG, 'escape.yaml')) as f:
        return yaml.safe_load(f)['/**/escape']['ros__parameters']['ladder']


def test_restaurant_progress_checker_waits_for_ladder_and_beats_fleet_stall(nav2_params):
    # Nav2 진행 실패(→ BT 회전·후진 복구)는 사다리 넘기기(45 s + amr_bt 재시도 취소 handoff_retry_s × 2) 뒤, 관제 갇힘 60 s 앞
    ladder = _ladder_params()
    allowance = build_overrides(nav2_params, 'restaurant', 'none', 'odom')['controller_server']['ros__parameters'][
        'progress_checker']['movement_time_allowance']
    assert allowance == nav2_profile.RESTAURANT_PROGRESS_TIME_ALLOWANCE
    assert ladder['handoff_s'] + (ladder['handoff_cancels'] - 1) * ladder['handoff_retry_s'] <= allowance
    with open(FLEET_TRAFFIC) as f:
        stall_s = yaml.safe_load(f)['fleet_manager']['ros__parameters']['assignment']['stall_s']
    assert allowance < stall_s
    # 물류센터는 그대로 (DWA 탈출·Nav2 복구 10 s)
    warehouse = build_overrides(nav2_params, 'warehouse', 'none', 'odom')['controller_server']['ros__parameters']
    assert 'progress_checker' not in warehouse
    assert nav2_params['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance'] == 10.0


def _yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


@pytest.mark.parametrize('filter_choice', ['none', 'keepout', 'speed'])
def test_people_layer_only_in_restaurant_local_before_inflation(nav2_params, filter_choice):
    restaurant = build_overrides(nav2_params, 'restaurant', filter_choice, 'odometry/local')
    warehouse = build_overrides(nav2_params, 'warehouse', filter_choice, 'odometry/local')
    gc = restaurant['global_costmap']['global_costmap']['ros__parameters']
    assert 'people_layer' not in gc and 'people_layer' not in gc['plugins']  # 전역에는 그리지 않는다 (설계 U5)
    for costmap in ('global_costmap', 'local_costmap'):
        wh = warehouse[costmap][costmap]['ros__parameters']
        assert 'people_layer' not in wh
        assert 'people_layer' not in wh.get('plugins', [])
    for costmap in ('local_costmap',):
        base = nav2_params[costmap][costmap]['ros__parameters']['plugins']
        params = restaurant[costmap][costmap]['ros__parameters']
        plugins = params['plugins']
        # 기본 층은 그대로 다 있고, 사람 층은 팽창 층 바로 앞 (LETHAL core를 팽창 층이 로봇 크기만큼 키운다)
        assert [p for p in plugins if p in base] == base
        assert plugins.index('people_layer') == plugins.index('inflation_layer') - 1
        assert params['people_layer']['plugin'] == 'amr_nav2_plugins::PeopleLayer'
        assert params['people_layer']['enabled'] is True


def test_people_layer_numbers_match_tracking_and_safety(nav2_params):
    layer = profile_overrides(nav2_params, 'restaurant')['local_costmap']['people_layer']
    tracking = _yaml(os.path.join(SAFETY_CONFIG, '..', '..', 'amr_tracking', 'config', 'tracking.yaml'))
    tracking = tracking['/**/tracking']['ros__parameters']
    safety = _yaml(os.path.join(SAFETY_CONFIG, 'safety.yaml'))['/**/safety']['ros__parameters']
    restaurant = _yaml(os.path.join(SAFETY_CONFIG, 'safety_restaurant.yaml'))['/**/safety']['ros__parameters']
    safety = {**safety, **restaurant}
    # 사람 몸 = 추적 노드가 사람에게 주는 최소 반경
    person = tracking['min_radius_values'][tracking['min_radius_classes'].index('person')]
    assert layer['body_radius'] == pytest.approx(person)
    assert layer['body_radius'] == pytest.approx(tracking['dynamic_min_radius'])
    # LETHAL로 늘리는 시간 = 반응 + 지연 t (다음 관측에 반응하기 전까지 사람이 갈 자리), 그보다 먼 앞날은 안전 노드 TTC 정지가
    # 지킨다 (보호 층이 더 길게 본다). 늘리는 최소 속력 = 안전 노드 움직임 기준, 오래된 트랙 = 안전 노드 추적 끊김
    assert layer['predict_time'] == pytest.approx(RESTAURANT_REACTION_TIME)
    assert layer['predict_time'] < safety['ttc_critical']
    assert layer['moving_min_speed'] == pytest.approx(safety['moving_min_speed'])
    assert layer['track_timeout'] == pytest.approx(safety['tracks_timeout'])
    # 두 겹 (12/3 v3): 성능 층(사람 층 경사 끝, 몸 표면에서)이 보호 층(안전 노드 경고·근접 저속 원)보다 바깥이라
    # 평소엔 MPPI가 먼저 줄이고 안전 노드는 안 걸린다. 벽 + 키운 몸 여유 > 0.3 m/s 정지 띠
    assert layer['personal_space'] + layer['ramp_width'] > safety['dynamic_warning_distance']
    assert safety['dynamic_warning_distance'] >= safety['dynamic_slow_distance']
    v = safety['dynamic_slow_speed_limit']
    band = v * safety['front_band_reaction_time'] + v * v / (2 * safety['front_band_decel']) + safety['front_band_stop_margin']
    assert layer['personal_space'] + RESTAURANT_BODY_CLEARANCE > band
    # 손님 실제 간격(벽 + 키운 몸 여유 - 위치 오차) ≥ K3 0.10 m
    assert layer['personal_space'] + RESTAURANT_BODY_CLEARANCE - RESTAURANT_LOCALIZATION_ERROR >= 0.10 - 1e-9
    # 앉은 손님 옆 1.15 m 통로(정답 지도, 11곳 중 9곳)에 키운 몸 폭이 들어간다
    grown_width = 2 * (RESTAURANT_HALF_WIDTH + RESTAURANT_BODY_CLEARANCE)
    assert 1.15 - (layer['body_radius'] + layer['personal_space']) > grown_width
    assert layer['hold_time'] == pytest.approx(1.5)
    # 사람 반경 상한 = 추적·안전·정지 이유와 같은 0.40 (amr_perception_core body.PERSON_TRACK_MAX_RADIUS)
    assert layer['max_radius'] == pytest.approx(0.40)


def test_restaurant_mppi_drops_prefer_forward_because_no_reverse(nav2_params):
    # vx_min 0이면 뒤로 가는 궤적이 없어 PreferForward 비용이 늘 0 - 계산만 쓴다 (설계 U6)
    follow = build_overrides(nav2_params, 'restaurant', 'none', 'odometry/local')['controller_server'][
        'ros__parameters']['FollowPath']
    assert nav2_params['controller_server']['ros__parameters']['MPPI']['vx_min'] == 0.0
    assert 'PreferForwardCritic' not in follow['critics']
