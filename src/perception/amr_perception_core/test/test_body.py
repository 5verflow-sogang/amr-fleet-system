"""로봇 몸·사람 반경 상수: 식당 몸이 기하 원본(amr_bringup nav2_profile.py 식당 블록)과 같은지."""

import importlib.util
import os

import pytest

from amr_perception_core import body
from amr_perception_core.tracker import TrackerConfig
from amr_perception_core.tracking_eval import EvalConfig

# 소스 트리의 원본 파일을 경로로 읽는다 (이 패키지는 amr_bringup에 의존하지 않는다. 원본은 math만 쓴다)
NAV2_PROFILE = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'bringup', 'amr_bringup', 'amr_bringup',
                            'nav2_profile.py')


@pytest.fixture(scope='module')
def source():
    spec = importlib.util.spec_from_file_location('nav2_profile_source', NAV2_PROFILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_restaurant_body_matches_geometry_source(source):
    assert body.RESTAURANT_ROBOT_LENGTH == pytest.approx(2 * source.RESTAURANT_HALF_LENGTH)
    assert body.RESTAURANT_ROBOT_WIDTH == pytest.approx(2 * source.RESTAURANT_HALF_WIDTH)


def test_defaults_stay_warehouse():
    config = EvalConfig()
    assert (config.robot_length, config.robot_width) == (0.6, 0.4)
    assert config.ttc_offset == pytest.approx(0.55)      # perception.md 1-7 D1 (미리 정한 판정 기준)


def test_person_radius_limit_shared():
    assert TrackerConfig().maneuver_max_radius == body.PERSON_TRACK_MAX_RADIUS == 0.4
    # 사람으로 내보내는 반경 바닥(0.25, tracking.yaml)보다 크다
    assert body.PERSON_TRACK_MAX_RADIUS > 0.25
