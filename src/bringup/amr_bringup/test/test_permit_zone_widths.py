"""관제 구역 생성기(amr_fleet_core traffic/permit_zones)의 통로 폭 기준이 식당 기준 원본(nav2_profile)과 같은지.

amr_fleet_core는 amr_bringup을 import할 수 없어(관제 라이브러리는 ROS·bringup 비의존) 같은 식으로 따로 계산한다.
원본이 바뀌면 여기서 실패한다 → permit_zones 상수를 고치고 zones_restaurant.yaml을 다시 만든다 (permit_zones 모듈 설명).
"""

import pytest

from amr_bringup import nav2_profile
from amr_fleet_core.traffic import permit_zones as pz


def mppi_body_width() -> float:
    """MPPI 키운 몸 폭 = 몸 폭 + 2 (e + s) (로컬 footprint = 몸 ⊕ 원(e + s))."""
    return 2 * (nav2_profile.RESTAURANT_HALF_WIDTH + nav2_profile.RESTAURANT_BODY_CLEARANCE)


def test_body_matches_the_profile():
    assert pz.BODY_WIDTH_M == pytest.approx(2 * nav2_profile.RESTAURANT_HALF_WIDTH)
    assert pz.BODY_LENGTH_M == pytest.approx(2 * nav2_profile.RESTAURANT_HALF_LENGTH)
    assert pz.POSE_ERROR_M == pytest.approx(nav2_profile.RESTAURANT_LOCALIZATION_ERROR)
    assert pz.SAFETY_GAP_M == pytest.approx(nav2_profile.RESTAURANT_SAFETY_MARGIN)
    assert pz.MPPI_BODY_WIDTH_M == pytest.approx(mppi_body_width())


def test_two_lane_width_is_two_mppi_bodies():
    assert pz.TWO_LANE_WIDTH_M == pytest.approx(2 * mppi_body_width())


def test_one_lane_width_matches_the_passable_width():
    """한 대 = 키운 몸 + 5° 비틀림 0.05 + 따라가기 ±0.05 + 한 칸 0.05 (약 0.94, 길 지도 설계안 3절).
    nav2_profile에 restaurant_passable_width(좁은 통로 전역 레이어, 12/3)가 있으면 그 값과도 같아야 한다."""
    assert pz.ONE_LANE_WIDTH_M == pytest.approx(mppi_body_width() + 0.05 + 2 * 0.05 + 0.05)
    passable = getattr(nav2_profile, 'restaurant_passable_width', None)
    if passable is not None:
        assert pz.ONE_LANE_WIDTH_M == pytest.approx(passable())
