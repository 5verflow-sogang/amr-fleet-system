"""식당 추적 프로필(config/tracking_restaurant.yaml, tracking.launch.py profile:=restaurant): TTC에 쓰는 몸."""

import importlib.util
import os

import pytest
import rclpy
import yaml

from amr_msgs.msg import TrackedObstacle, TrackedObstacleArray
from amr_perception_core import body
from amr_tracking.tracking_node import collision_risks, TrackingNode

PACKAGE = os.path.join(os.path.dirname(__file__), '..')


def load(name):
    with open(os.path.join(PACKAGE, 'config', name)) as f:
        return yaml.safe_load(f)


def test_restaurant_overrides_only_existing_keys():
    # 오타로 새 키를 만들면 노드가 모르는 파라미터라 조용히 무시된다
    base = load('tracking.yaml')['/**/tracking']['ros__parameters']
    over = load('tracking_restaurant.yaml')['/**/tracking']['ros__parameters']
    assert set(over) == {'robot_length', 'robot_width', 'use_static_map'} and set(over) <= set(base)
    assert over['use_static_map'] is True and base['use_static_map'] is False     # 정적 지도 대조는 식당만 켠다


def test_yaml_bodies_match_constants():
    base = load('tracking.yaml')['/**/tracking']['ros__parameters']
    assert (base['robot_length'], base['robot_width']) == (body.WAREHOUSE_ROBOT_LENGTH, body.WAREHOUSE_ROBOT_WIDTH)
    assert base['maneuver_max_radius'] == body.PERSON_TRACK_MAX_RADIUS
    restaurant = load('tracking_restaurant.yaml')
    for node in ('/**/tracking', '/**/tracking_eval'):
        p = restaurant[node]['ros__parameters']
        assert p['robot_length'] == pytest.approx(body.RESTAURANT_ROBOT_LENGTH), node
        assert p['robot_width'] == pytest.approx(body.RESTAURANT_ROBOT_WIDTH), node
    assert restaurant['/**/tracking_eval']['ros__parameters']['ttc_offset'] == pytest.approx(
        body.RESTAURANT_ROBOT_LENGTH / 2 + 0.25)


@pytest.mark.parametrize('profile, names', [('warehouse', ['tracking.yaml']),
                                            ('restaurant', ['tracking.yaml', 'tracking_restaurant.yaml'])])
def test_launch_config_files(profile, names):
    path = os.path.join(PACKAGE, 'launch', 'tracking.launch.py')
    spec = importlib.util.spec_from_file_location('tracking_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    files = module.config_files(profile)
    assert [os.path.basename(f) for f in files] == names
    assert all(os.path.isfile(f) for f in files)


@pytest.mark.parametrize('names, expected', [
    (['tracking.yaml'], (0.6, 0.4)),
    (['tracking.yaml', 'tracking_restaurant.yaml'], (0.565, 0.537)),
])
def test_node_reads_body_from_profile(names, expected):
    args = ['--ros-args', '-r', '__ns:=/amr_01']
    for name in names:
        args += ['--params-file', os.path.join(PACKAGE, 'config', name)]
    rclpy.init(args=args)
    try:
        node = TrackingNode()
        assert (node.robot_length, node.robot_width) == pytest.approx(expected)
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_restaurant_body_sees_side_pass_that_warehouse_body_misses():
    # 로봇 0.8 m/s 직진, 반경 0.25 m 손님이 중심선에서 옆으로 0.49 m: 식당 몸(반폭 0.2685)은 모서리가 닿고
    # 물류 몸(반폭 0.2)은 비껴간다
    obstacles = TrackedObstacleArray()
    person = TrackedObstacle(track_id=1, is_dynamic=True, radius=0.25)
    person.pose.pose.position.x, person.pose.pose.position.y = 1.5, 0.49
    obstacles.obstacles = [person]

    def ttc(length, width):
        return collision_risks(obstacles, (0.0, 0.0), 0.0, (0.8, 0.0), length, width, 5.0).risks[0].ttc

    assert ttc(body.WAREHOUSE_ROBOT_LENGTH, body.WAREHOUSE_ROBOT_WIDTH) == float('inf')
    assert ttc(body.RESTAURANT_ROBOT_LENGTH, body.RESTAURANT_ROBOT_WIDTH) == pytest.approx(
        (1.5 - 0.2825 - 0.12) / 0.8, abs=0.15)
