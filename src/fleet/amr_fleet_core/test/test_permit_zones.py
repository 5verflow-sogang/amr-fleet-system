"""지도에서 한 대 폭 통로 구역 찾기 (amr_fleet_core.traffic.permit_zones)."""

from pathlib import Path

import numpy as np
import pytest

from amr_fleet_core.traffic import openings
from amr_fleet_core.traffic import permit_zones as pz

SRC = Path(__file__).resolve().parents[3]
RESTAURANT_MAP = SRC / 'localization' / 'amr_mapping' / 'maps' / 'restaurant_gt.yaml'
FLEET_CONFIG = SRC / 'fleet' / 'amr_fleet_manager' / 'config'
RES = 0.05


def room_with_passage(width, length=2.0):
    """12 x 6 m 방. 가운데 벽(x 5 ~ 5 + length)에 y 3 중심, 폭 width인 통로 하나."""
    free = np.zeros((int(6 / RES), int(12 / RES)), bool)
    free[1:-1, 1:-1] = True
    x0, x1 = int(5 / RES), int(round((5 + length) / RES))
    free[:, x0:x1] = False
    y0, y1 = int(round((3 - width / 2) / RES)), int(round((3 + width / 2) / RES))
    free[y0:y1, x0:x1] = True
    return pz.Grid(free, RES, (0.0, 0.0))


THROUGH = {'a': (2.0, 3.0), 'b': (10.0, 3.0)}


def test_reference_widths_come_from_the_mppi_body():
    """한 대 = MPPI 키운 몸(몸 폭 + 2(e + s)) + 5° 비틀림 + 따라가기 ±0.05 + 한 칸, 두 대 = 키운 몸 두 개 (길 지도 설계안 3절).
    amr_bringup test_permit_zone_widths가 같은 값을 nav2_profile 원본과 비교한다."""
    assert pz.MPPI_BODY_WIDTH_M == pytest.approx(0.737)
    assert pz.ONE_LANE_WIDTH_M == pytest.approx(0.937)
    assert pz.TWO_LANE_WIDTH_M == pytest.approx(1.474)


def test_one_lane_passage_becomes_one_zone_with_end_margins():
    (zone,) = pz.permit_zones(room_with_passage(1.0), THROUGH)
    x0, x1, y0, y1 = zone.rect
    # 통로(x 5~7) 양 끝: 로봇 몸(반길이 0.28 m)이 입구를 다 빠져나가고 위치 오차만큼 더 간 뒤 구역 밖이 된다
    assert x0 == pytest.approx(5.0 - pz.END_MARGIN_M) and x1 == pytest.approx(7.0 + pz.END_MARGIN_M)
    # 옆으로는 통로 안 로봇 중심 범위만
    assert 2.5 <= y0 < 3.0 < y1 <= 3.5
    assert not zone.along_y and zone.width_min_m == pytest.approx(1.0)      # 연속 빈 칸 길이라 칸 수 그대로 잰다
    assert zone.capacity == 2


@pytest.mark.parametrize('width, is_zone', [(0.9, False), (1.0, True), (1.4, True), (1.5, False)])
def test_only_one_lane_widths_become_zones(width, is_zone):
    """0.94 미만은 못 지나가는 틈(전역 costmap 몫), 1.47 이상은 두 대가 엇갈린다."""
    debug = {}
    zones = pz.permit_zones(room_with_passage(width), THROUGH, debug=debug)
    assert bool(zones) == is_zone
    if width < pz.ONE_LANE_WIDTH_M:
        assert (debug['too_narrow'] & debug['on_path']).any()


def test_through_passage_nobody_takes_on_a_shortest_path_is_still_a_zone():
    """NavFn은 팽창 비용 경로라 최단 경로에 없는 통로도 고를 수 있다. 양 끝이 열려 있으면 구역으로 둔다."""
    assert len(pz.permit_zones(room_with_passage(1.0), {'a': (2.0, 2.0), 'b': (3.0, 4.0)})) == 1


def test_dead_end_niche_nobody_drives_into_is_not_a_zone():
    """한쪽이 막힌 좁은 틈(방 구석)은 아무도 지나가지 않는다."""
    free = np.zeros((int(6 / RES), int(12 / RES)), bool)
    free[1:-1, 1:int(6 / RES)] = True
    free[int(2.5 / RES):int(3.5 / RES), int(6 / RES):int(8 / RES)] = True       # 동쪽으로 2 m 막다른 1.0 m 틈
    assert pz.permit_zones(pz.Grid(free, RES, (0.0, 0.0)), {'a': (2.0, 2.0), 'b': (3.0, 4.0)}) == []


def test_gap_shorter_than_a_body_is_not_a_zone():
    assert pz.permit_zones(room_with_passage(1.0, length=0.5), THROUGH) == []
    assert len(pz.permit_zones(room_with_passage(1.0, length=0.6), THROUGH)) == 1


def test_station_inside_the_margin_is_cut_out_and_the_passage_stays_covered():
    """일을 마친 로봇은 내린 자리에 서 있으므로 정차 자리는 이름과 상관없이 모두 뺀다."""
    stations = {**THROUGH, 't01': (7.3, 3.0)}
    (zone,) = pz.permit_zones(room_with_passage(1.0), stations)
    assert zone.rect[1] < 7.3 - pz.ROBOT_HALF_WIDTH_M
    assert zone.rect[0] <= 5.0 and zone.rect[1] >= 7.0
    assert zone.stations == []


def crossing_passages():
    """12 x 12 m 방을 + 모양 벽 4덩어리로 채우고 가운데에 폭 1.0 m 남북·동서 통로가 교차한다 (식당 6인석과 같은 모양)."""
    free = np.zeros((int(12 / RES), int(12 / RES)), bool)
    free[1:-1, 1:-1] = True
    lo, hi = int(2 / RES), int(10 / RES)
    free[lo:hi, lo:hi] = False
    a, b = int(5.5 / RES), int(6.5 / RES)
    free[a:b, lo:hi] = True
    free[lo:hi, a:b] = True
    return pz.Grid(free, RES, (0.0, 0.0))


def test_crossing_passages_are_four_zones_and_the_junction_is_outside():
    """통로 구간마다 따로: 한 대가 남쪽 팔에 들어가도 북·동·서 팔은 다른 방향에 열려 있다. 교차점은 구역이 아니다
    (두 방향 연속 빈 칸이 다 길다). 끝 여유는 교차점 안으로 나가지만 서로 겹치지 않는다."""
    stations = {'w': (1.0, 6.0), 'e': (11.0, 6.0), 's': (6.0, 1.0), 'n': (6.0, 11.0)}
    zones = pz.permit_zones(crossing_passages(), stations)
    assert sorted(z.along_y for z in zones) == [False, False, True, True]
    assert not any(pz._inside(z.rect, (6.0, 6.0)) for z in zones)
    for i, a in enumerate(zones):
        assert len(openings(a.rects)) == 2
        for b in zones[i + 1:]:
            assert not pz._overlap(a.rect, b.rect)
    for z in zones:
        x0, x1, y0, y1 = z.rect
        assert min(x1 - x0, y1 - y0) <= 1.0                       # 통로 폭보다 넓지 않다
        # 바깥 끝은 여유 그대로, 교차점 쪽은 이웃 구간과 겹치기 전까지만 (교차점 1.0 m를 넷이 나눈다)
        assert 3.5 + pz.END_MARGIN_M - 1e-6 <= z.length_m <= 3.5 + 2 * pz.END_MARGIN_M + 1e-6


def test_passage_split_by_a_short_wide_gap_is_one_zone():
    """4인석 사이 통로: 양쪽 의자 쌍(0.4 m) 사이만 좁고 가운데 0.2 m는 넓다. 몸이 그 틈에 설 수 없어 한 통로다."""
    free = np.zeros((int(6 / RES), int(12 / RES)), bool)
    free[1:-1, 1:-1] = True
    x0 = int(5 / RES)
    free[:, x0:x0 + 8] = False                # 의자 0.4 m
    free[:, x0 + 12:x0 + 20] = False          # 0.2 m 틈 뒤 의자 0.4 m
    free[int(2.3 / RES):int(3.7 / RES), x0:x0 + 20] = True     # 의자 사이 폭 1.4 m
    (zone,) = pz.permit_zones(pz.Grid(free, RES, (0.0, 0.0)), THROUGH)
    assert zone.rect[0] == pytest.approx(5.0 - pz.END_MARGIN_M) and zone.rect[1] == pytest.approx(6.0 + pz.END_MARGIN_M)


def test_two_dead_end_pockets_with_an_object_between_are_not_joined():
    """바깥쪽 4인석 사이: 의자 쌍 사이 좁은 곳 둘 가운데에 물체가 있으면 지나가는 통로가 아니다 (막다른 주머니 둘)."""
    free = np.zeros((int(6 / RES), int(12 / RES)), bool)
    free[1:-1, 1:-1] = True
    x0 = int(5 / RES)
    free[:, x0:x0 + 20] = False
    free[int(2.3 / RES):int(3.7 / RES), x0:x0 + 20] = True     # 폭 1.4 m, 길이 1.0 m
    free[int(2.6 / RES):int(3.4 / RES), x0 + 8:x0 + 12] = False   # 가운데 0.2 x 0.8 m 물체: 옆 틈 0.3 m씩
    assert pz.permit_zones(pz.Grid(free, RES, (0.0, 0.0)), {'a': (2.0, 1.0), 'b': (3.0, 5.0)}) == []


def test_capacity_counts_followers_that_fit():
    assert pz.capacity_for(0.9) == 1
    assert pz.capacity_for(1.7) == 2
    assert pz.capacity_for(5.0) == pz.ONE_WAY_CAPACITY


def test_width_from_the_finer_localization_map_and_both():
    """위치추정 지도(0.025 m)에 경로 지도에 없는 의자 다리가 있으면 'loc'·'both'는 좁게, 경로 지도에만 있는 상판은 'both'만 본다."""
    path = room_with_passage(1.2)
    fine = np.repeat(np.repeat(path.free, 2, axis=0), 2, axis=1)
    fine[int(3.5 / 0.025):int(3.6 / 0.025), int(6 / 0.025):int(6.1 / 0.025)] = False   # 통로 북쪽 가장자리 다리 0.1 m
    loc = pz.Grid(fine, 0.025, (0.0, 0.0))
    r, c = int(3.0 / RES), int(6.0 / RES)
    assert pz.measure_widths(path, source='gt').width[r, c] == pytest.approx(1.2)
    assert pz.measure_widths(path, loc, 'loc').width[r, c] == pytest.approx(1.1)
    assert pz.measure_widths(path, loc, 'both').width[r, c] == pytest.approx(1.1)
    with pytest.raises(ValueError):
        pz.measure_widths(path, None, 'both')


def test_station_off_the_map_is_an_error():
    with pytest.raises(ValueError, match='lost'):
        pz.permit_zones(room_with_passage(1.0), {'a': (2.0, 3.0), 'lost': (6.0, 0.5)})


@pytest.fixture(scope='module')
def restaurant():
    grid = pz.read_map(RESTAURANT_MAP)
    widths = pz.measure_widths(grid, pz.read_map(pz.loc_map_for(RESTAURANT_MAP)), 'both')
    stations = pz.read_stations(FLEET_CONFIG / 'stations_restaurant.yaml')
    return grid, stations, pz.permit_zones(grid, stations, widths)


def test_committed_restaurant_zones_match_the_map(restaurant):
    """지도나 정차 자리를 바꾸면 zones_restaurant.yaml을 다시 만든다 (모듈 설명의 명령)."""
    _, _, zones = restaurant
    header = pz.header(RESTAURANT_MAP.name, pz.loc_map_for(RESTAURANT_MAP).name, 'stations_restaurant.yaml')
    assert (FLEET_CONFIG / 'zones_restaurant.yaml').read_text(encoding='utf-8') == pz.to_yaml(zones, header)


def _covers(zones, p):
    return [i for i, z in enumerate(zones) if pz._inside(z.rect, p)]


def test_restaurant_six_seat_cross_is_four_segments_and_the_junction_waits(restaurant):
    """6인석 네 개 사이 + 자 통로(폭 0.975~1.05 m, 로봇 눈): 남북 두 구간, 동서 두 구간이 따로 구역이고 교차점 가운데는 구역 밖.
    전에는 교차점(원 지름 1.36 m)이 좁은 칸이 되어 세 구간이 한 구역(8.2 m²)이었다."""
    _, _, zones = restaurant
    south, north, west, east = (7.95, -1.5), (7.95, 1.6), (6.6, 0.15), (9.3, 0.15)
    hits = [_covers(zones, p) for p in (south, north, west, east)]
    assert all(len(h) == 1 for h in hits) and len({h[0] for h in hits}) == 4
    assert _covers(zones, (7.95, 0.15)) == []
    for p in (south, north, west, east):
        (i,) = _covers(zones, p)
        assert zones[i].area_m2 < 1.5 and 0.94 <= zones[i].width_min_m < 1.1


def test_restaurant_four_seat_aisle_with_most_standoffs_is_a_zone(restaurant):
    """12/2 소크(#397): 대치 대부분이 3·4번 4인석 사이 통로(-1.5, 1.7, 의자 사이 1.35 m)였다. 그 통로가 한 구역이다."""
    _, _, zones = restaurant
    (i,) = _covers(zones, (-1.2, 1.7))
    assert zones[i].along_y and zones[i].width_min_m == pytest.approx(1.35, abs=0.03)


def test_restaurant_wide_aisles_are_not_zones(restaurant):
    """서쪽 6인석 옆(x 4.3~5.8, 1.5 m), 4인석 행 사이(1.8 m), 동쪽 부스 앞은 두 대가 엇갈린다."""
    _, _, zones = restaurant
    for p in ((5.0, 0.15), (-1.2, 0.2), (0.35, 1.0), (11.0, 0.15)):
        assert _covers(zones, p) == [], p


def test_no_station_inside_a_restaurant_zone(restaurant):
    _, stations, zones = restaurant
    assert [z.stations for z in zones if z.stations] == []
    assert not any(_covers(zones, p) for p in stations.values())


def test_restaurant_zones_do_not_overlap(restaurant):
    _, _, zones = restaurant
    for i, a in enumerate(zones):
        for b in zones[i + 1:]:
            assert not pz._overlap(a.rect, b.rect)
