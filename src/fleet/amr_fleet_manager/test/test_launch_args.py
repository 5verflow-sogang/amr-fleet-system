"""fleet_manager.launch.py 인자 처리 (launch_args). launch 없이 돈다."""

from pathlib import Path

import yaml

from amr_fleet_manager.fleet_manager_node import resolve_config_path
from amr_fleet_manager.launch_args import OPTIONAL_ARGS, optional_overrides, params_files

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_empty_args_pass_nothing_so_profile_yaml_wins():
    # 예전에는 launch 기본값(charging false 등)이 extra_params_file 뒤에 덮어써 프로필의 충전이 꺼졌다
    assert optional_overrides({name: '' for _, name, _ in OPTIONAL_ARGS}) == {}
    assert optional_overrides({}) == {}


def test_given_args_are_converted():
    out = optional_overrides({
        'charging': 'true', 'charging_policy': 'opportunity', 'charge_low_percent': '30', 'min_in_service': '3',
        'map_origin_in_world': '[0, 0, 0]', 'peaks': '[]', 'energy_check': 'false', 'energy_move_per_m': '0.1',
        'stations_file': '/x/stations.yaml'})
    assert out == {
        'charging.enabled': True, 'charging.policy': 'opportunity', 'charging.low_percent': 30.0,
        'charging.min_in_service': 3, 'charging.map_origin_in_world': [0.0, 0.0, 0.0], 'charging.peaks': [0.0],
        'energy.enabled': False, 'energy.move_per_m': 0.1, 'charging.stations_file': '/x/stations.yaml'}
    assert optional_overrides({'peaks': '[430, 730]'}) == {'charging.peaks': [430.0, 730.0]}
    assert optional_overrides({'interrupt': 'true', 'interrupt_reserve_percent': '3'}) == {
        'interrupt.enabled': True, 'interrupt.reserve_percent': 3.0}


def test_params_files_comma_list_and_relative_names():
    assert params_files('', '/cfg') == []
    assert params_files('fleet_manager_restaurant.yaml, /abs/x.yaml,', '/cfg') == [
        '/cfg/fleet_manager_restaurant.yaml', '/abs/x.yaml']


def test_resolve_config_path():
    assert resolve_config_path('stations_restaurant.yaml', '/cfg') == '/cfg/stations_restaurant.yaml'
    assert resolve_config_path('/abs/s.yaml', '/cfg') == '/abs/s.yaml'
    assert resolve_config_path('', '/cfg') == ''


def _params(name):
    return yaml.safe_load((CONFIG / name).read_text(encoding='utf-8'))['fleet_manager']['ros__parameters']


def test_base_yaml_keeps_old_launch_defaults():
    # launch 기본값을 비운 대신 fleet_manager.yaml이 예전 launch 기본값과 같아야 기존 실행이 그대로다
    p = _params('fleet_manager.yaml')
    c, e = p['charging'], p['energy']
    assert (c['enabled'], c['policy'], c['low_percent'], c['min_in_service'], c['peaks'], c['pre_peak_s'],
            c['peak_max_charging'], c['peak_target_percent'], c['stations_file']) == (
        False, 'legacy', 30.0, 0, [0.0], 0.0, 0, 100.0, 'stations.yaml')
    assert (e['enabled'], e['move_per_m'], e['idle_per_s'], e['speed_mps'], e['path_factor']) == (
        False, 0.05, 0.002, 0.5, 1.3)
    assert p['assignment']['battery_weight'] == 0.0
    assert (p['interrupt']['enabled'], p['interrupt']['reserve_percent']) == (False, 2.0)
    assert 'map_origin_in_world' not in c        # 노드 기본값(물류센터 지도 원점)과 예전 launch 기본값이 같다


def test_foodcourt_profile():
    p = _params('fleet_manager_foodcourt.yaml')
    c = p['charging']
    assert (c['enabled'], c['policy'], c['stations_file'], c['map_origin_in_world']) == (
        True, 'opportunity', 'stations_restaurant.yaml', [0.0, 0.0, 0.0])
    assert (c['low_percent'], c['opportunity_start_percent'], c['min_in_service'], c['reserve_robots']) == (
        30.0, 85.0, 2, 1)
    assert c['busy_target_percent'] == 60.0
    assert p['energy']['enabled'] is True
    assert 'peaks' not in c                      # 수시 충전과 고정 피크를 같이 쓰지 않는다
    stations = yaml.safe_load((CONFIG / c['stations_file']).read_text(encoding='utf-8'))['stations']
    assert sorted(n for n in stations if n.startswith('charger_')) == ['charger_c1', 'charger_c2', 'charger_c3']
    # 경로 시간 비용은 따로 얹는다 (fleet_manager_route.yaml): route_time과 수시 충전을 따로 켜고 끈다 (#379 리뷰 2)
    assert 'route' not in p.get('assignment', {})


def test_route_profile_does_not_touch_charging_or_energy():
    p = _params('fleet_manager_route.yaml')
    route = p['assignment']['route']
    assert route['map_file'] == 'package://amr_mapping/maps/restaurant_gt.yaml'
    assert (route['clearance_m'], route['cell_m'], route['speed_mps'], route['slowdown'], route['budget_s']) == (
        0.32, 0.2, 0.5, 0.45, 0.2)
    # cost_fn은 launch 인자가 늘 넘어가 덮으므로 적지 않는다. battery_weight(m 단위)도 켜지 않는다
    assert set(p['assignment']) == {'route'}
    # 충전·에너지 동작은 그대로: 정차 자리 점검용 스테이션·원점만 식당으로 (수시 충전 프로필과 같은 값)
    assert 'energy' not in p and 'interrupt' not in p
    assert p['charging'] == {'stations_file': 'stations_restaurant.yaml', 'map_origin_in_world': [0.0, 0.0, 0.0]}
    food = _params('fleet_manager_foodcourt.yaml')['charging']
    assert (food['stations_file'], food['map_origin_in_world']) == (
        p['charging']['stations_file'], p['charging']['map_origin_in_world'])
