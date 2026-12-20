"""식당 안전 프로필(config/safety_restaurant.yaml, safety.launch.py profile:=restaurant).

설정 값 확인은 파일만 읽어 ROS 없이 돈다. launch 배선(파일 목록)은 패키지가 설치된 곳(CI 컨테이너)에서만 돈다.
"""

import dataclasses
import importlib.util
import os

import pytest
import yaml

from amr_perception_core.safety import SafetyConfig

CONFIG_DIR = os.path.join(os.path.dirname(__file__), '..', 'config')


def params(name):
    with open(os.path.join(CONFIG_DIR, name)) as f:
        return yaml.safe_load(f)['/**/safety']['ros__parameters']


@pytest.fixture(scope='module')
def base():
    return params('safety.yaml')


@pytest.fixture(scope='module')
def restaurant():
    return params('safety_restaurant.yaml')


def test_restaurant_overrides_only_existing_keys(base, restaurant):
    # 오타로 새 키를 만들면 노드가 모르는 파라미터라 조용히 무시된다
    assert set(restaurant) <= set(base)


def test_restaurant_keeps_stop_rules_and_warning_limit(restaurant):
    # TTC 정지·0.6 m/s 상한·옆 여유·진행 경로 밖 근접 0.3 m는 물류센터와 같다 (앞 띠만 속도별로)
    for key in ('critical_distance', 'ttc_critical', 'ttc_warning', 'warning_speed_limit', 'side_margin'):
        assert key not in restaurant, key


def test_front_band_off_in_warehouse_on_in_restaurant(base, restaurant):
    # 물류센터는 0.3 m 고정 그대로, 식당만 d(v) = |v|·0.3 + v²/2 + 0.05 (주행 층 공통 값)
    assert base['front_band_enabled'] is False
    assert restaurant['front_band_enabled'] is True
    assert (restaurant['front_band_reaction_time'], restaurant['front_band_decel'],
            restaurant['front_band_stop_margin'], restaurant['front_band_minimum']) == pytest.approx(
        (0.3, 1.0, 0.05, 0.05))


def test_restaurant_body_is_serving_robot(restaurant):
    # amr_bringup nav2_profile 식당 footprint와 같은 서빙 로봇 크기 (#299)
    assert (restaurant['robot_length'], restaurant['robot_width']) == pytest.approx((0.565, 0.537))


def test_restaurant_values_pass_safety_config_checks(base, restaurant):
    merged = {**base, **restaurant}
    fields = {f.name for f in dataclasses.fields(SafetyConfig)}
    config = SafetyConfig(**{k: v for k, v in merged.items() if k in fields})
    assert config.dynamic_slow_distance == pytest.approx(0.4)
    assert config.dynamic_slow_speed_limit == pytest.approx(0.3)
    # 12/3 v3 사람 두 겹 보호: 바깥 0.6 m/s 원은 근접 저속 원과 같게(사실상 끔), 1 m 감속은 성능 층(MPPI) 몫
    assert config.dynamic_warning_distance == pytest.approx(config.dynamic_slow_distance)
    # 추적이 끊기면 사람 옆 상한과 같게
    assert config.tracks_fault_speed_limit == pytest.approx(config.dynamic_slow_speed_limit)
    assert config.front_margin(0.8) == pytest.approx(0.61)
    assert config.front_margin(0.05) == pytest.approx(0.06625)
    warehouse = SafetyConfig(**{k: v for k, v in base.items() if k in fields})
    assert warehouse.tracks_fault_speed_limit == 0.0
    assert warehouse.front_margin(0.8) == warehouse.front_margin(0.05) == 0.3


def load_launch_module():
    pytest.importorskip('launch_ros')
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('amr_safety'), 'launch', 'safety.launch.py')
    spec = importlib.util.spec_from_file_location('safety_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('profile, last', [('warehouse', 'safety.yaml'), ('restaurant', 'safety_restaurant.yaml')])
def test_launch_profile_picks_config_files(profile, last):
    files = load_launch_module().config_files(profile)
    assert os.path.basename(files[0]) == 'safety.yaml'
    assert os.path.basename(files[-1]) == last
    assert all(os.path.exists(f) for f in files)


@pytest.mark.parametrize('profile, escape, expected', [
    ('restaurant', 'auto', True), ('warehouse', 'auto', False),
    ('warehouse', 'true', True), ('restaurant', 'false', False)])
def test_launch_escape_enabled(profile, escape, expected):
    assert load_launch_module().escape_enabled(profile, escape) is expected


def test_launch_escape_parameters_come_from_safety_files():
    # 탈출 노드는 안전 노드와 같은 파일에서 몸·앞 띠·옆 여유를 받는다 (기준 하나)
    module = load_launch_module()
    params = module.escape_parameters('restaurant', 'cmd_vel_zone_limited')
    assert (params['robot_length'], params['robot_width']) == pytest.approx((0.565, 0.537))
    assert params['front_band_enabled'] is True
    assert params['side_margin'] == pytest.approx(0.05)
    assert params['escape.cmd_vel_in_topic'] == 'cmd_vel_zone_limited'
    assert params['escape.cmd_vel_out_topic'] == module.ESCAPE_OUT_TOPIC == 'cmd_vel_escape'
    assert set(params) - {'escape.cmd_vel_in_topic', 'escape.cmd_vel_out_topic'} <= set(module.ESCAPE_RULE_KEYS)
