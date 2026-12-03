"""통행 가능 영역과 통행 영역 혼잡도 (C.1, CT01). ROS 없이 돈다."""

from pathlib import Path

import numpy as np
import pytest
import yaml

from amr_fleet_core.congestion import CongestionTracker, CongestionZone, zones_from_dict
from amr_fleet_core.walkable import OccupancyMap, WalkableCongestion

REPO = Path(__file__).resolve().parents[4]


def grid_with_table():
    """6 x 2 m, 0.05 m 칸. x 0~4 m는 좌석·테이블(막힘), x 4~6 m는 통로 (y 전체)."""
    free = np.ones((40, 120), dtype=bool)
    free[:, :80] = False
    return OccupancyMap(0.05, (0.0, 0.0), free)


def test_walkable_keeps_clearance_from_obstacles():
    g = grid_with_table()
    walk = g.walkable(0.3)
    # 통로 칸이라도 테이블·지도 끝에서 0.3 m 안은 로봇 중심이 못 선다
    xs = [g.cell_center(i, 20)[0] for i in range(120) if walk[20, i]]
    assert min(xs) > 4.3 - 1e-9 and max(xs) < 5.7 + 1e-9


def test_ct01_person_in_aisle_costs_more_than_seated_person():
    zone = CongestionZone('z', (0.0, 6.0, 0.0, 2.0), 2)
    rater = WalkableCongestion([zone], grid_with_table(), clearance_m=0.2, person_radius_m=0.3)
    seated = rater.rate([(2.0, 1.0)])          # 테이블 사이 좌석: 원이 통로에 닿지 않는다
    aisle = rater.rate([(5.0, 1.0)])           # 통로를 막고 선 사람
    assert seated == ([0], [0.0])
    assert aisle[0] == [1] and aisle[1][0] > 0.35          # 0.7 × 1/2 + 0.3 × 덮은 비율
    # 기존 인원 방식은 두 사람을 똑같이 센다
    plain = CongestionTracker([zone])
    assert plain.update([(2.0, 1.0)])[0].value == plain.update([(5.0, 1.0)])[0].value == 0.5
    # 추적기와 함께: rater를 주면 그 raw로 평활한다
    tr = CongestionTracker([zone], alpha=0.5, rater=rater)
    assert tr.update([(2.0, 1.0)])[0].value == 0.0
    assert tr.update([(5.0, 1.0)])[0].value == pytest.approx(aisle[1][0] / 2)


def test_seated_person_touching_aisle_still_counts_and_weights_validated():
    zone = CongestionZone('z', (0.0, 6.0, 0.0, 2.0), 2)
    rater = WalkableCongestion([zone], grid_with_table(), clearance_m=0.2, person_radius_m=0.3)
    assert rater.rate([(4.15, 1.0)])[0] == [1]               # 좌석 끝이지만 원이 통로 칸에 닿는다
    for kw in ({'w_density': 0.5, 'w_occupancy': 0.3}, {'person_radius_m': 0.0}):
        with pytest.raises(ValueError):
            WalkableCongestion([zone], grid_with_table(), **kw)
    with pytest.raises(ValueError):                           # 통행 칸이 없는 구역은 설정 오류
        WalkableCongestion([CongestionZone('wall', (0.0, 3.0, 0.0, 2.0), 1)], grid_with_table())


def test_restaurant_map_every_zone_has_walkable_area():
    m = OccupancyMap.from_yaml(str(REPO / 'src/localization/amr_mapping/maps/restaurant_gt.yaml'))
    assert m.shape == (340, 500) and m.origin == (-12.5, -8.5)
    zones = zones_from_dict(yaml.safe_load(
        (REPO / 'src/fleet/amr_fleet_manager/config/congestion_zones_restaurant.yaml').read_text(encoding='utf-8')))
    rater = WalkableCongestion(zones, m, clearance_m=0.32)
    areas = {z.zone_id: rater.walkable_area_m2(k) for k, z in enumerate(zones)}
    # 구역 수는 고정하지 않는다 (구역이 늘어도 깨지지 않게, #379 리뷰). 이름이 겹치지 않고 모든 구역에 통행 면적이 있다
    assert len(areas) == len(zones) and min(areas.values()) > 0.5
    # 폭 1.0 m 통로(aisle_5)도 로봇 중심이 설 곳이 있다
    assert areas['aisle_5'] > 0.5
