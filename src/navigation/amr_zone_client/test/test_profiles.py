"""profile별 설정 (zone_client_<profile>.yaml): 대치 양보 뒤 확인 차체가 실제 몸과 같은가.

식당 값은 amr_bringup nav2_profile(RESTAURANT_HALF_LENGTH·HALF_WIDTH)이 원본이다. amr_bringup이 이 패키지에 기대므로
(exec_depend) test_depend로 거꾸로 묶으면 순환이 된다. 그래서 설치된 모듈이 없으면 같은 작업 공간 소스 파일을 읽고,
둘 다 없으면 건너뛴다.
"""

import importlib.util
import os

import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
NAV2_PROFILE_SOURCE = os.path.join(
    os.path.dirname(__file__), '..', '..', '..', 'bringup', 'amr_bringup', 'amr_bringup', 'nav2_profile.py')


def params(name):
    with open(os.path.join(CONFIG, name)) as f:
        return yaml.safe_load(f)['/**/zone_client']['ros__parameters']


def nav2_profile():
    try:
        from amr_bringup import nav2_profile as module
        return module
    except ImportError:
        pass
    if not os.path.exists(NAV2_PROFILE_SOURCE):
        pytest.skip('amr_bringup nav2_profile 없음')
    spec = importlib.util.spec_from_file_location('nav2_profile_source', NAV2_PROFILE_SOURCE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_restaurant_body_matches_nav2_profile():
    restaurant = params('zone_client_restaurant.yaml')
    profile = nav2_profile()
    assert restaurant['body_half_length_m'] == pytest.approx(profile.RESTAURANT_HALF_LENGTH)
    assert restaurant['body_half_width_m'] == pytest.approx(profile.RESTAURANT_HALF_WIDTH)


def test_warehouse_profile_is_base_values():
    base, warehouse = params('zone_client.yaml'), params('zone_client_warehouse.yaml')
    for key, value in warehouse.items():
        assert base[key] == value


def test_every_launch_profile_has_file():
    # launch가 zone_client_<profile>.yaml을 얹는다 (파일이 없으면 launch가 죽는다)
    spec = importlib.util.spec_from_file_location(
        'zone_client_launch', os.path.join(os.path.dirname(__file__), '..', 'launch', 'zone_client.launch.py'))
    pytest.importorskip('launch_ros')
    pytest.importorskip('ament_index_python')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for profile in module.PROFILES:
        assert os.path.exists(os.path.join(CONFIG, f'zone_client_{profile}.yaml')), profile
