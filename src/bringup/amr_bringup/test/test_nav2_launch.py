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


def start_event(container, pid):
    from launch.events.process import ProcessStarted
    return ProcessStarted(action=container, name='nav2_container', cmd=['x'], cwd=None, env=None, pid=pid)


def loaded_descriptions(actions, pid=100):
    """컨테이너에 실리는 부품: respawn이면 프로세스가 뜰 때(OnProcessStart) 싣는 LoadComposableNodes에서, 아니면 컨테이너 인자에서."""
    from launch.actions import RegisterEventHandler
    from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes

    container = actions[0]
    assert isinstance(container, ComposableNodeContainer)
    if len(actions) == 1:
        return container._ComposableNodeContainer__composable_node_descriptions
    assert len(actions) == 2 and isinstance(actions[1], RegisterEventHandler)
    loads = actions[1].event_handler.handle(start_event(container, pid), LaunchContext())
    assert len(loads) == 1 and isinstance(loads[0], LoadComposableNodes)
    return loads[0]._LoadComposableNodes__composable_node_descriptions


def respawns(action):
    from launch.utilities.type_utils import perform_typed_substitution
    return perform_typed_substitution(LaunchContext(), action._ExecuteLocal__respawn, bool)


def test_nav2_composition_puts_servers_and_restaurant_smoother_in_one_container():
    module = load_module()
    actions = module._nav2(context_with_defaults(module, nav2_profile='restaurant', use_composition='true'))
    descriptions = loaded_descriptions(actions)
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
    module = load_module()
    assert module.BT_SERVER_TIMEOUT_MS >= 500
    actions = module._nav2(context_with_defaults(module, nav2_profile='restaurant', use_composition='true'))
    descriptions = loaded_descriptions(actions)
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


def test_nav2_container_respawns_and_reloads_its_servers_every_start():
    # 12/5: 컨테이너가 죽으면 다시 띄우고, 다시 뜰 때마다 부품을 다시 싣는다. launch_ros는 respawn한 컨테이너에 부품을
    # 다시 싣지 않아(처음 한 번뿐) 그대로면 빈 컨테이너가 뜬다. 다시 뜰 때는 옛 load_node 서비스가 그래프에서 빠질 때까지
    # RELOAD_DELAY_S 기다린 뒤 싣는다
    from launch.actions import TimerAction
    from launch_ros.actions import LoadComposableNodes

    module = load_module()
    actions = module._nav2(context_with_defaults(module, nav2_profile='restaurant', use_composition='true'))
    assert respawns(actions[0])
    first = loaded_descriptions(actions, pid=100)
    container = actions[0]
    again = actions[1].event_handler.handle(start_event(container, 200), LaunchContext())
    assert len(again) == 1 and isinstance(again[0], TimerAction)
    period = again[0].period
    if not isinstance(period, (int, float)):
        period = float(perform_substitutions(LaunchContext(), period))
    assert period == module.RELOAD_DELAY_S
    (check,) = again[0].actions
    # 타이머가 터질 때 그 프로세스(pid 200)가 아직 살아 있으면 싣는다
    container._ExecuteLocal__process_event_args = {'pid': 200}
    (load,) = check.execute(LaunchContext())
    assert isinstance(load, LoadComposableNodes)
    assert load._LoadComposableNodes__composable_node_descriptions == first
    assert load._LoadComposableNodes__target_container is container
    # 기다리는 동안 또 죽고 다시 떴으면(pid 300) 옛 싣기는 버린다 - 새 프로세스는 자기 시작 때 싣는다 (두 번 싣기 막기)
    container._ExecuteLocal__process_event_args = {'pid': 300}
    assert check.execute(LaunchContext()) == []
    third = actions[1].event_handler.handle(start_event(container, 300), LaunchContext())
    assert isinstance(third[0], TimerAction)


def test_nav2_respawn_false_keeps_the_old_single_container():
    module = load_module()
    actions = module._nav2(context_with_defaults(
        module, nav2_profile='restaurant', use_composition='true', nav2_respawn='false'))
    assert len(actions) == 1 and not respawns(actions[0])
    assert len(loaded_descriptions(actions)) == 6


@pytest.mark.parametrize('flag', ['true', 'false'])
def test_nav2_separate_nodes_respawn_follows_the_argument(flag):
    module = load_module()
    nodes = module._nav2(context_with_defaults(module, nav2_profile='restaurant', nav2_respawn=flag))
    assert len(nodes) == 6 and all(respawns(n) == (flag == 'true') for n in nodes)
