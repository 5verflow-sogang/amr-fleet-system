"""지도에서 좁은 통로 구역 찾기 (amr_fleet_core.traffic.permit_zones)."""

from pathlib import Path

import numpy as np
import pytest

from amr_fleet_core.traffic import permit_zones as pz

SRC = Path(__file__).resolve().parents[3]
RESTAURANT_MAP = SRC / 'localization' / 'amr_mapping' / 'maps' / 'restaurant_gt.yaml'
FLEET_CONFIG = SRC / 'fleet' / 'amr_fleet_manager' / 'config'
RES = 0.05


def room_with_passage(width, length=2.0):
    """12 x 6 m 방. 가운데 벽(x 5 ~ 5 + length)에 y 3 중심, 폭 width인 통로 하나."""
    free = np.zeros((int(6 / RES), int(12 / RES)), bool)
    free[1:-1, 1:-1] = True
    x0, x1 = int(5 / RES), int((5 + length) / RES)
    free[:, x0:x1] = False
    y0, y1 = int(round((3 - width / 2) / RES)), int(round((3 + width / 2) / RES))
    free[y0:y1, x0:x1] = True
    return pz.Grid(free, RES, (0.0, 0.0))


def test_narrow_passage_between_two_stations_becomes_one_zone_with_end_margins():
    zones = pz.permit_zones(room_with_passage(1.0), {'a': (2.0, 3.0), 'b': (10.0, 3.0)})
    assert len(zones) == 1 and len(zones[0].rects) == 1
    x0, x1, y0, y1 = zones[0].rects[0]
    # 통로(x 5~7) 양 끝: 로봇 몸(반길이 0.28 m)이 입구를 다 빠져나간 뒤에 구역 밖이 된다. 여유는 원(지름 max_width)이
    # 못 들어가는 곳부터 재므로 입구 밖으로는 END_MARGIN_M보다 조금 짧다
    assert 5.0 - pz.END_MARGIN_M <= x0 <= 5.0 - 0.3
    assert 7.0 + 0.3 <= x1 <= 7.0 + pz.END_MARGIN_M
    # 옆으로는 통로 안 로봇 중심 범위만
    assert 2.5 <= y0 < 3.0 < y1 <= 3.5
    assert zones[0].width_m == pytest.approx(1.0, abs=1.5 * RES)    # 칸 수가 짝수면 가운데 칸이 없어 한 칸 좁게 잰다


def test_passage_wide_enough_for_two_robots_is_not_a_zone():
    assert pz.permit_zones(room_with_passage(1.6), {'a': (2.0, 3.0), 'b': (10.0, 3.0)}) == []


def test_narrow_place_nobody_drives_through_is_not_a_zone():
    """두 정차 자리가 모두 서쪽이면 통로를 아무도 지나지 않는다."""
    assert pz.permit_zones(room_with_passage(1.0), {'a': (2.0, 2.0), 'b': (3.0, 4.0)}) == []


def test_short_narrow_gap_is_not_a_zone():
    assert pz.permit_zones(room_with_passage(1.0, length=0.5), {'a': (2.0, 3.0), 'b': (10.0, 3.0)}) == []


def test_station_inside_the_margin_is_cut_out_and_the_passage_stays_covered():
    """일을 마친 로봇은 내린 자리에 서 있으므로 정차 자리는 이름과 상관없이 모두 뺀다."""
    stations = {'a': (2.0, 3.0), 'b': (10.0, 3.0), 't01': (7.3, 3.0)}
    (zone,) = pz.permit_zones(room_with_passage(1.0), stations)
    (rect,) = zone.rects
    assert rect[1] < 7.3 - pz.ROBOT_HALF_WIDTH_M
    assert rect[0] <= 5.0 and rect[1] >= 7.0
    assert zone.stations == []


def crossing_passages():
    """12 x 12 m 방을 + 모양 벽 4덩어리로 채우고 가운데에 폭 1.0 m 남북·동서 통로가 교차한다."""
    free = np.zeros((int(12 / RES), int(12 / RES)), bool)
    free[1:-1, 1:-1] = True
    lo, hi = int(2 / RES), int(10 / RES)
    free[lo:hi, lo:hi] = False
    a, b = int(5.5 / RES), int(6.5 / RES)
    free[a:b, lo:hi] = True
    free[lo:hi, a:b] = True
    return pz.Grid(free, RES, (0.0, 0.0))


def test_crossing_passages_are_one_zone_made_of_thin_rects():
    """교차로로 이어진 통로는 한 구역(정원 1)이지만, 감싸는 큰 사각형이 아니라 통로마다 얇은 사각형이다."""
    stations = {'w': (1.0, 6.0), 'e': (11.0, 6.0), 's': (6.0, 1.0), 'n': (6.0, 11.0)}
    (zone,) = pz.permit_zones(crossing_passages(), stations)
    assert len(zone.rects) >= 2
    for x0, x1, y0, y1 in zone.rects:
        assert min(x1 - x0, y1 - y0) <= 1.0          # 통로 폭보다 넓지 않다
    assert zone.area_m2 < 0.5 * (zone.bbox[1] - zone.bbox[0]) * (zone.bbox[3] - zone.bbox[2])
    assert not any(pz._inside(r, (3.0, 3.0)) for r in zone.rects)     # 벽 덩어리는 덮지 않는다


def test_station_off_the_map_is_an_error():
    with pytest.raises(ValueError, match='lost'):
        pz.permit_zones(room_with_passage(1.0), {'a': (2.0, 3.0), 'lost': (6.0, 0.5)})


@pytest.fixture(scope='module')
def restaurant():
    grid = pz.read_map(RESTAURANT_MAP)
    stations = pz.read_stations(FLEET_CONFIG / 'stations_restaurant.yaml')
    return grid, stations, pz.permit_zones(grid, stations)


def test_committed_restaurant_zones_match_the_map(restaurant):
    """지도나 정차 자리를 바꾸면 zones_restaurant.yaml을 다시 만든다 (모듈 설명의 명령)."""
    _, _, zones = restaurant
    header = pz.HEADER.format(map=RESTAURANT_MAP.name, stations='stations_restaurant.yaml', max_width=pz.MAX_WIDTH_M,
                              min_length=pz.MIN_LENGTH_M, end_margin=pz.END_MARGIN_M, capacity=pz.ONE_WAY_CAPACITY)
    assert (FLEET_CONFIG / 'zones_restaurant.yaml').read_text(encoding='utf-8') == pz.to_yaml(zones, header)


def test_two_way_width_comes_from_the_body():
    """두 대가 마주 지나갈 최소 폭 = 2 x (몸 폭 + 양옆 위치 오차) + 안전선 세 틈 (12/2 공통 약속)."""
    assert pz.MAX_WIDTH_M == pytest.approx(2 * (0.537 + 2 * 0.05) + 3 * 0.05, abs=0.01)


def test_restaurant_has_one_one_way_cross_with_four_entries(restaurant):
    """식당 좁은 통로는 6인석 네 개 사이 + 자 통로 하나다 (남북 폭 1.0 m, 동서 1.0~1.05 m, 교차점 1.36 m).
    동쪽 팔은 정차 자리 사이 최단 경로에 없지만 교차점이 좁은 칸이라 동서 통로가 한 덩어리로 이어져 덮인다.
    그 밖의 통로(서쪽 1.5 m, 동쪽 1.85 m, 4인석 사이 1.8 m)는 허가 없다."""
    from amr_fleet_core.traffic import openings
    _, _, zones = restaurant
    (zone,) = zones
    assert sorted(side for _, side, _ in openings(zone.rects)) == ['E', 'N', 'S', 'W']
    assert zone.bbox[0] > 5.0 and zone.bbox[1] < 10.7        # 서쪽(x 4.3~5.8)·동쪽(10.2~12.05) 넓은 통로 가운데는 밖
    text = (FLEET_CONFIG / 'zones_restaurant.yaml').read_text(encoding='utf-8')
    assert 'one_way: true' in text


def test_restaurant_zone_covers_the_hand_drawn_central_aisle(restaurant):
    """11/16 restaurant_headon에서 손으로 그려 정면 대치 3/3을 푼 중앙 통로(experiments/restaurant_headon/zones_aisle.yaml)의
    좁은 구간을 한 구역이 덮는다. 사각형 사이 틈(교차로)은 0.3 m보다 짧다
    (구역 클라이언트는 틈을 지나도 경로가 다시 들어가면 허가를 쥐고 있는다).
    좌표는 #381 배치(6인석 x 6.6·9.306, 중앙 통로 중심선 x 7.95, 6인석 남북 끝 y -2.6~2.95) 기준이다.
    손 구역 파일은 옛 배치(x 7.45, y -1.05~3.4) 그대로다"""
    _, _, zones = restaurant
    ys = np.arange(-2.6, 2.95 + 1e-9, 0.01)
    for z in zones:
        covered = np.array([any(pz._inside(r, (7.95, y)) for r in z.rects) for y in ys])
        if covered.any():
            break
    gaps, run = [], 0
    for c in covered:
        run = 0 if c else run + 1
        gaps.append(run)
    assert covered[0] and covered[-1] and max(gaps) * 0.01 < 0.3


def test_no_station_inside_a_restaurant_zone(restaurant):
    _, _, zones = restaurant
    assert [z.stations for z in zones if z.stations] == []


def test_restaurant_zones_do_not_overlap(restaurant):
    _, _, zones = restaurant
    for i, a in enumerate(zones):
        for b in zones[i + 1:]:
            assert not any(pz._overlap(ra, rb) for ra in a.rects for rb in b.rects)
