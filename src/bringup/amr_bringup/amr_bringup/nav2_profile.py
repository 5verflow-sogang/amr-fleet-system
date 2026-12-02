"""Nav2 식당 프로필(footprint·로컬 플래너 MPPI·로컬 창·속도 평활기·다른 로봇 레이어)과 혼잡도 costmap 필터 오버레이.

nav2.launch.py nav2_profile·congestion_filter 인자가 고른다.

nav2_params.yaml 전체를 복사하지 않고 바뀌는 키만 돌려준다 - nav2.launch.py가 controller_server의
FollowPath override와 같은 방식으로, 로봇별 임시 yaml에 이 값만 더 써서 RewrittenYaml 뒤에
추가 parameters 소스로 얹는다 (ROS2 Node parameters는 여러 소스를 나중 것이 이기는 순서로 합친다).
기본(warehouse·none)은 아무 것도 덮어쓰지 않아 지금 물류센터 동작(FollowPath = DWA)과 완전히 같다. ROS 없이 돈다.

식당(restaurant)은 로컬 플래너가 Nav2 MPPI(nav2_mppi_controller)다 (12/2 팀 결정, docs/algorithms/driving-budget.md 4절).
MPPI가 내다보는 거리 H = vx_max × time_steps × model_dt에서 로컬 창·장애물 거리·prune_distance를 계산하고,
이 관계는 test_nav2_profile.py가 불변 조건으로 고정한다 - 속도나 time_steps를 바꾸면 창도 따라 바뀐다.
"""

import math

PROFILES = ('warehouse', 'restaurant')

# 프로필 → FollowPath 이름으로 등록할 nav2_params.yaml controller_server 블록 (bt_navigator 기본 트리가 FollowPath를 부른다)
CONTROLLER_BLOCK = {'warehouse': 'DWA', 'restaurant': 'MPPI'}

# 서빙 로봇(Pudu BellaBot 크기, #299) 바닥 0.565 x 0.537 m -> 중심 기준 반길이(x)·반폭(y).
# 지금 footprint(0.6 x 0.4 m, nav2_params.yaml 0.3/0.2)와 같은 사각형 형식.
_RESTAURANT_HALF_LENGTH = 0.565 / 2
_RESTAURANT_HALF_WIDTH = 0.537 / 2
_RESTAURANT_FOOTPRINT = (
    f'[[{_RESTAURANT_HALF_LENGTH}, {_RESTAURANT_HALF_WIDTH}], '
    f'[{_RESTAURANT_HALF_LENGTH}, -{_RESTAURANT_HALF_WIDTH}], '
    f'[-{_RESTAURANT_HALF_LENGTH}, -{_RESTAURANT_HALF_WIDTH}], '
    f'[-{_RESTAURANT_HALF_LENGTH}, {_RESTAURANT_HALF_WIDTH}]]'
)
# 몸 외접 반지름 [m] (중심에서 모서리까지, 약 0.39). 회전할 때 몸이 쓸고 가는 원
RESTAURANT_CIRCUMSCRIBED_RADIUS = math.hypot(_RESTAURANT_HALF_LENGTH, _RESTAURANT_HALF_WIDTH)
# 식당 순항 속도 [m/s]. 물류센터 DWA max_v(0.5)는 Nav KPI 기준 속도라 그대로 두고 식당만 올린다.
# 사람이 가까우면 안전 노드가 따로 묶는다(amr_safety config/safety.yaml warning_speed_limit)
RESTAURANT_MAX_V = 0.8

# --- MPPI 창 불변 조건 (driving-budget.md 4절) ---
# 로컬 창 반폭 ≥ H + 몸 외접 + 한 갱신 동안 가는 거리(vx_max / local_costmap update_frequency = 0.16 m).
# 반폭은 1 m 단위로 올린다 - local_costmap width·height는 정수 [m] 파라미터다
_WINDOW_HALF_STEP = 1
# 장애물 지우기(raytrace) 거리 = 표시(obstacle) 거리 + 이만큼. 표시 끝의 장애물이 지나간 자리도 지운다
_CLEARING_EXTRA = 0.5
# prune_distance(MPPI가 잘라 쓰는 전역 경로 길이)는 H 이상, 0.5 m 단위로 올린다
_PRUNE_STEP = 0.5


def _ceil_to(value: float, step: float) -> float:
    # 부동소수 오차로 2.5000000001이 3.0이 되지 않게 아주 작은 값을 빼고 올린다
    return math.ceil(value / step - 1e-9) * step


def mppi_horizon(vx_max: float, time_steps: int, model_dt: float) -> float:
    """MPPI가 내다보는 거리 H [m] = vx_max × time_steps × model_dt (최고 속도로 예측 시간 동안 가는 거리)."""
    return vx_max * time_steps * model_dt


def restaurant_mppi_window(nav2_params: dict) -> dict:
    """원본(최고 속도·MPPI time_steps·model_dt·몸 외접·local costmap 갱신 주기)에서 계산한 창 값.

    {'horizon', 'update_travel', 'min_half_width', 'half_width', 'width', 'obstacle_max_range',
     'raytrace_max_range', 'prune_distance'}. 값은 손으로 박지 않고 여기서만 계산한다.
    """
    mppi = nav2_params['controller_server']['ros__parameters']['MPPI']
    local = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    horizon = mppi_horizon(RESTAURANT_MAX_V, mppi['time_steps'], mppi['model_dt'])
    update_travel = RESTAURANT_MAX_V / local['update_frequency']
    min_half_width = horizon + RESTAURANT_CIRCUMSCRIBED_RADIUS + update_travel
    half_width = int(_ceil_to(min_half_width, _WINDOW_HALF_STEP))
    return {
        'horizon': horizon,
        'update_travel': update_travel,
        'min_half_width': min_half_width,
        'half_width': half_width,
        'width': 2 * half_width,
        'obstacle_max_range': float(half_width),
        'raytrace_max_range': float(half_width) + _CLEARING_EXTRA,
        'prune_distance': _ceil_to(horizon, _PRUNE_STEP),
    }


def _restaurant_costmap(obstacle_scan: dict) -> dict:
    return {
        'footprint': _RESTAURANT_FOOTPRINT,
        # 바닥에서 0.38 m 높이의 LiDAR 관측을 식당에서만 장애물로 반영한다.
        'obstacle_layer': {'scan': {'max_obstacle_height': 2.0, **obstacle_scan}},
        # 다른 서빙 로봇은 LiDAR에 지름 8 cm 원통(봉) 하나로만 보인다 - 12/2 실측: 0.6~1.5 m 거리에서 빔 중앙값 7개
        # (몸 전체가 보이면 약 85개). 그래서 식당도 /fleet/robot_states 위치로 몸 전체를 그린다. 크기는 서빙 로봇 몸
        'fleet_peer_layer': {
            'enabled': True,
            'peer_half_length': _RESTAURANT_HALF_LENGTH,
            'peer_half_width': _RESTAURANT_HALF_WIDTH,
        },
    }


def profile_overrides(nav2_params: dict, profile: str) -> dict:
    """{'global_costmap': {...}, 'local_costmap': {...}, 'MPPI': {...}, 'velocity_smoother': {...}}에 덮어쓸 키만.

    warehouse면 빈 dict. 식당 값 중 창·장애물 거리·prune_distance는 restaurant_mppi_window()가 원본에서 계산한다.
    """
    if profile not in PROFILES:
        raise ValueError(f'nav2_profile은 {", ".join(PROFILES)} 중 하나: {profile!r}')
    if profile == 'warehouse':
        return {}
    window = restaurant_mppi_window(nav2_params)
    mppi = nav2_params['controller_server']['ros__parameters']['MPPI']
    local = _restaurant_costmap({
        'obstacle_max_range': window['obstacle_max_range'],
        'raytrace_max_range': window['raytrace_max_range'],
    })
    local['width'] = window['width']
    local['height'] = window['width']
    # critic 팽창 값은 실제로 뜨는 local_costmap 값(원본 yaml + 이 프로필 오버레이를 합친 것)에서 읽는다.
    # 원본만 읽으면 프로필이 inflation_layer를 바꿀 때 critic이 옛 값으로 비용을 거리로 되돌린다
    local_inflation = _deep_update(
        nav2_params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer'],
        local.get('inflation_layer', {}))
    return {
        # 전역 costmap은 지도 전체라 창·거리는 그대로 둔다
        'global_costmap': _restaurant_costmap({}),
        'local_costmap': local,
        'MPPI': {
            'vx_max': RESTAURANT_MAX_V,
            'prune_distance': window['prune_distance'],
            # Humble ObstaclesCritic은 costmap 비용을 거리로 되돌릴 때 팽창 값을 직접 받는다 - local_costmap과 같아야 한다
            'ObstaclesCritic': {
                'inflation_radius': local_inflation['inflation_radius'],
                'cost_scaling_factor': local_inflation['cost_scaling_factor'],
            },
        },
        # 평활기 속도 한계 = MPPI 한계 (평활기가 MPPI보다 빠듯하면 MPPI가 낸 궤적과 실제 움직임이 어긋난다)
        'velocity_smoother': {
            'max_velocity': [RESTAURANT_MAX_V, 0.0, float(mppi['wz_max'])],
            'min_velocity': [float(mppi['vx_min']), 0.0, -float(mppi['wz_max'])],
        },
    }


def uses_velocity_smoother(profile: str) -> bool:
    """controller_server와 cmd_vel 사슬 사이에 nav2_velocity_smoother를 넣는가 (식당만, MPPI 출력 가속 제한)."""
    if profile not in PROFILES:
        raise ValueError(f'nav2_profile은 {", ".join(PROFILES)} 중 하나: {profile!r}')
    return profile == 'restaurant'


def _deep_update(base: dict, over: dict) -> dict:
    merged = dict(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_update(merged[key], value)
        else:
            merged[key] = value
    return merged


CONGESTION_FILTERS = ('none', 'keepout', 'speed')

# 민지 혼잡도 노드(#296)가 내는 필터 정보 토픽 - 절대 이름이라 로봇 네임스페이스와 무관하게 같은
# 값을 그대로 쓴다(#296 PR 리뷰 답). 마스크 자체(/fleet/congestion_mask)는 info 메시지의
# filter_mask_topic 필드로 알려주므로 여기서 따로 설정할 게 없다.
_KEEPOUT_INFO_TOPIC = '/fleet/congestion_keepout_info'
_SPEED_INFO_TOPIC = '/fleet/congestion_speed_info'
# nav2_params.yaml global_costmap plugins와 같아야 한다 (필터를 붙이면 목록 전체를 다시 준다)
_BASE_GLOBAL_PLUGINS = ['static_layer', 'obstacle_layer', 'fleet_peer_layer', 'inflation_layer']


def congestion_filter_overrides(filter_choice: str, speed_limit_topic: str = '') -> dict:
    """global_costmap에 덧붙일 costmap_filters 플러그인(plugins 리스트 전체 + 플러그인 블록).

    plugins는 리스트라 항목만 더하는 병합이 안 되므로(YAML 오버레이는 키 단위) 전체 목록을
    새로 준다 - 그래도 바뀌는 건 이 키 하나뿐이다. none이면 빈 dict(물류센터 그대로).

    speed_limit_topic: SpeedFilter가 속도 제한을 낼 절대 토픽. 비우면 SpeedFilter 기본값
    ("speed_limit", costmap 자신의 노드 네임스페이스 기준 - 즉 <ns>/global_costmap/speed_limit)을
    쓰는데, controller_server가 구독하는 기본 토픽은 <ns>/speed_limit라 서로 안 만난다(실측
    확인 - SpeedFilter 쪽 publisher count 0). nav2.launch.py가 로봇 네임스페이스로 절대 경로를
    만들어 넘겨준다.
    """
    if filter_choice not in CONGESTION_FILTERS:
        raise ValueError(f'congestion_filter는 {", ".join(CONGESTION_FILTERS)} 중 하나: {filter_choice!r}')
    if filter_choice == 'none':
        return {}
    if filter_choice == 'keepout':
        return {
            'plugins': _BASE_GLOBAL_PLUGINS + ['keepout_filter'],
            'keepout_filter': {
                'plugin': 'nav2_costmap_2d::KeepoutFilter',
                'enabled': True,
                'filter_info_topic': _KEEPOUT_INFO_TOPIC,
            },
        }
    speed_filter = {
        'plugin': 'nav2_costmap_2d::SpeedFilter',
        'enabled': True,
        'filter_info_topic': _SPEED_INFO_TOPIC,
    }
    if speed_limit_topic:
        speed_filter['speed_limit_topic'] = speed_limit_topic
    return {'plugins': _BASE_GLOBAL_PLUGINS + ['speed_filter'], 'speed_filter': speed_filter}


def build_overrides(
    nav2_params: dict, profile: str, filter_choice: str, odom_topic: str, speed_limit_topic: str = '',
) -> dict:
    """로봇 하나의 controller_server(FollowPath)·global_costmap·local_costmap(·velocity_smoother)에 덧붙일 오버레이 전체.

    nav2.launch.py가 {ns: 이 dict}로 감싸 임시 yaml에 써서, 로봇별 RewrittenYaml 뒤에 추가
    parameters 소스로 얹는다. FollowPath에는 프로필의 컨트롤러 블록(CONTROLLER_BLOCK: 물류센터 DWA, 식당 MPPI)을
    등록한다. 기본(warehouse, none)은 지금 controller_server override와 똑같고 global_costmap·local_costmap 쪽은
    빈 dict(변경 없음), velocity_smoother 키는 없다.
    """
    params = nav2_params['controller_server']['ros__parameters']
    profile_over = profile_overrides(nav2_params, profile)
    block = CONTROLLER_BLOCK[profile]
    controller_config = _deep_update(params[block], profile_over.get(block, {}))

    global_over = dict(profile_over.get('global_costmap', {}))
    global_over.update(congestion_filter_overrides(filter_choice, speed_limit_topic))
    local_over = dict(profile_over.get('local_costmap', {}))

    overrides = {
        'controller_server': {'ros__parameters': {
            'controller_plugins': ['FollowPath'],
            'FollowPath': controller_config,
            'odom_topic': odom_topic,
        }},
        'global_costmap': {'global_costmap': {'ros__parameters': global_over}},
        'local_costmap': {'local_costmap': {'ros__parameters': local_over}},
    }
    if uses_velocity_smoother(profile):
        # 닫힌 고리(CLOSED_LOOP)가 읽는 실제 속도 - 컨트롤러와 같은 odom
        overrides['velocity_smoother'] = {'ros__parameters': {
            **profile_over['velocity_smoother'], 'odom_topic': odom_topic}}
    return overrides
