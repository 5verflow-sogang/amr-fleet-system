"""nav2.launch.py의 _nav2()가 nav2_profile·congestion_filter 조합으로도 그냥 도는지.

ROS 환경(launch_ros)이 설치된 곳(CI 컨테이너)에서만 돈다 - test_system_launch.py와 같은 이유.
오버레이 값 자체(footprint·costmap_filters 블록)의 정확성은 ROS 없이 도는
amr_bringup.nav2_profile 쪽(test_nav2_profile.py)이 본다 - 여기서는 그 값을 실제
launch_ros.actions.Node 구성으로 엮는 배선만 깨지지 않는지 확인한다(Node.parameters는
launch_ros 내부 표현이라 직접 들여다보지 않는다).
"""

import importlib.util
import itertools
import os

import pytest

pytest.importorskip('launch_ros')
pytest.importorskip('ament_index_python')
from ament_index_python.packages import get_package_share_directory  # noqa: E402
from launch import LaunchContext  # noqa: E402
from launch.utilities import perform_substitutions  # noqa: E402
from launch_ros.actions import Node  # noqa: E402

from amr_bringup.nav2_profile import CONGESTION_FILTERS, PROFILES  # noqa: E402


def load_module():
    path = os.path.join(get_package_share_directory('amr_bringup'), 'launch', 'nav2.launch.py')
    spec = importlib.util.spec_from_file_location('nav2_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context_with_defaults(module, **overrides):
    context = LaunchContext()
    for declared in module.generate_launch_description().get_launch_arguments():
        context.launch_configurations[declared.name] = perform_substitutions(context, declared.default_value)
    context.launch_configurations.update({k: str(v) for k, v in overrides.items()})
    return context


@pytest.mark.parametrize('profile,filter_choice', itertools.product(PROFILES, CONGESTION_FILTERS))
def test_nav2_builds_for_every_profile_and_filter_combination(profile, filter_choice):
    module = load_module()
    nodes = module._nav2(context_with_defaults(
        module, nav2_profile=profile, congestion_filter=filter_choice))
    # planner_server, controller_server, behavior_server, bt_navigator, lifecycle_manager (+ 식당은 velocity_smoother)
    assert len(nodes) == (6 if profile == 'restaurant' else 5)
    assert all(isinstance(n, Node) for n in nodes)


def test_nav2_composition_puts_servers_and_restaurant_smoother_in_one_container():
    from launch_ros.actions import ComposableNodeContainer

    module = load_module()
    actions = module._nav2(context_with_defaults(module, nav2_profile='restaurant', use_composition='true'))
    assert len(actions) == 1 and isinstance(actions[0], ComposableNodeContainer)
    descriptions = actions[0]._ComposableNodeContainer__composable_node_descriptions
    plugins = [perform_substitutions(LaunchContext(), d.node_plugin) for d in descriptions]
    assert plugins == ['nav2_planner::PlannerServer', 'nav2_controller::ControllerServer',
                       'nav2_velocity_smoother::VelocitySmoother', 'behavior_server::BehaviorServer', 'nav2_bt_navigator::BtNavigator',
                       'nav2_lifecycle_manager::LifecycleManager']


def test_allocator_env_preloads_the_first_jemalloc_found_and_keeps_an_existing_preload(monkeypatch):
    # 이미지에 jemalloc이 있으면 nav2 컨테이너에만 미리 싣고, 없으면 glibc 그대로 (12/4 메모리 조각남)
    module = load_module()
    paths = ('/a/libjemalloc.so.2', '/b/libjemalloc.so.2')
    monkeypatch.delenv('LD_PRELOAD', raising=False)
    assert module.allocator_env(paths, exists=lambda p: p.startswith('/b')) == {'LD_PRELOAD': '/b/libjemalloc.so.2'}
    assert module.allocator_env(paths, exists=lambda p: False) == {}
    monkeypatch.setenv('LD_PRELOAD', '/x.so')
    assert module.allocator_env(paths, exists=lambda p: True) == {'LD_PRELOAD': '/a/libjemalloc.so.2:/x.so'}


def test_bt_navigator_waits_long_enough_for_server_acknowledgement():
    # Humble 기본 20 ms는 5대 통합 실행에서 수락이 늦으면 BT가 실패로 쳐 목표가 abort됐다 (12/4 bv3_soak_je Goal failed 9)
    from launch_ros.actions import ComposableNodeContainer

    module = load_module()
    assert module.BT_SERVER_TIMEOUT_MS >= 500
    actions = module._nav2(context_with_defaults(module, nav2_profile='restaurant', use_composition='true'))
    assert isinstance(actions[0], ComposableNodeContainer)
    descriptions = actions[0]._ComposableNodeContainer__composable_node_descriptions
    bt = [d for d in descriptions
          if perform_substitutions(LaunchContext(), d.node_plugin) == 'nav2_bt_navigator::BtNavigator'][0]
    # 파라미터 dict의 키는 launch_ros가 Substitution 튜플로 바꿔 둔다
    flat = {}
    for p in bt.parameters:
        if isinstance(p, dict):
            for k, v in p.items():
                key = k if isinstance(k, str) else perform_substitutions(LaunchContext(), list(k))
                flat[key] = v
    assert flat['default_server_timeout'] == module.BT_SERVER_TIMEOUT_MS
