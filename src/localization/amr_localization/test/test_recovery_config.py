"""kidnap_recovery 노드 파라미터 배선 (localization.launch.py recovery_parameters). ROS 노드 없이 돈다."""

import importlib.util
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)


def _launch_module():
    path = os.path.join(PKG, 'launch', 'localization.launch.py')
    spec = importlib.util.spec_from_file_location('localization_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _merged(files):
    params = {}
    for item in files:
        if isinstance(item, dict):
            params.update(item)
            continue
        with open(item, encoding='utf-8') as f:
            params.update(yaml.safe_load(f)['/**']['ros__parameters'])
    return params


def test_warehouse_keeps_base_config_and_route_map():
    files = _launch_module().recovery_parameters(PKG, 'warehouse', '')
    assert [os.path.basename(f) for f in files[:-1]] == ['kidnap_recovery.yaml']
    p = _merged(files)
    assert (p['map_topic'], p['lost_ratio'], p['allow_rotate']) == ('/map', 0.5, True)
    assert 'max_turn_rate' not in p


def test_restaurant_overlay_and_loc_map():
    files = _launch_module().recovery_parameters(PKG, 'restaurant', '/maps/restaurant_loc.yaml')
    assert [os.path.basename(f) for f in files[:-1]] == ['kidnap_recovery.yaml', 'kidnap_recovery_restaurant.yaml']
    p = _merged(files)
    # 임계값 근거는 kidnap_recovery_restaurant.yaml 머리말 (식당 bag 3개에서 잘못 켜짐 0)
    assert p['map_topic'] == '/map_loc'
    assert (p['lost_ratio'], p['lost_checks'], p['max_turn_rate']) == (0.45, 3, 0.5)
    # 회전 명령을 합치는 곳이 없고 손님 옆 회전은 위험해 돌지 않는다. 수렴 기준은 감지 기준보다 충분히 높아야 한다
    assert p['allow_rotate'] is False and p['explore_forward'] is False
    assert p['ok_ratio'] >= p['lost_ratio'] + 0.3


def test_restaurant_without_loc_map_uses_route_map():
    p = _merged(_launch_module().recovery_parameters(PKG, 'restaurant', ''))
    assert p['map_topic'] == '/map'
