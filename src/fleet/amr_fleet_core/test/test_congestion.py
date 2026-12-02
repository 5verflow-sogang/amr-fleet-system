"""구역별 혼잡도와 costmap 마스크 (docs/api.md 4-5절)."""

import pytest

from amr_fleet_core.congestion import (CongestionTracker, CongestionZone, count_people, make_mask, release_zones,
                                       zones_from_dict)

LINE = CongestionZone('buffet_line', (2.0, 6.0, 1.0, 2.5), 4)
HALL = CongestionZone('hall_east', (6.0, 9.0, 1.0, 5.0), 2)


def test_invalid_zone():
    with pytest.raises(ValueError):
        CongestionZone('z', (1.0, 0.0, 0.0, 1.0), 1)
    with pytest.raises(ValueError):
        CongestionZone('z', (0.0, 1.0, 0.0, 1.0), 0)
    with pytest.raises(ValueError):
        zones_from_dict({'zones': [{'id': 'z', 'area': [0, 1, 0, 1], 'capacity': 1}] * 2})


def test_zones_from_dict():
    zones = zones_from_dict({'zones': [{'id': 'buffet_line', 'area': [2, 6, 1, 2.5], 'capacity': 4}]})
    assert zones == [LINE]
    assert zones_from_dict({}) == [] and zones_from_dict(None) == []


def test_count_includes_boundary_and_overlap():
    # (6, 2)는 두 구역 경계 위라 양쪽에 센다
    assert count_people([LINE, HALL], [(3.0, 2.0), (6.0, 2.0), (8.0, 4.0), (0.0, 0.0)]) == [2, 2]


def test_tracker_starts_raw_then_smooths_and_caps():
    t = CongestionTracker([LINE, HALL], alpha=0.5)
    first = t.update([(3.0, 2.0)] * 2 + [(7.0, 2.0)] * 5)
    assert [(v.people_count, v.value) for v in first] == [(2, 0.5), (5, 1.0)]   # 정원 넘으면 1.0
    second = t.update([])
    assert [v.value for v in second] == [0.25, 0.5]
    # 다 빠지면 4주기 뒤 0.1 아래 (api.md 4-5절 "약 2초", 2 Hz)
    for _ in range(3):
        last = t.update([])
    assert last[1].value < 0.1


def test_tracker_rejects_bad_alpha():
    with pytest.raises(ValueError):
        CongestionTracker([LINE], alpha=0.0)


def test_mask_covers_all_zones_with_scaled_values():
    m = make_mask([LINE, HALL], [1.0, 0.5], resolution=1.0, max_value=90)
    assert (m.origin, m.width, m.height) == ((2.0, 1.0), 7, 4)
    rows = [m.data[j * m.width:(j + 1) * m.width] for j in range(m.height)]
    # 아래 행(칸 중심 y 1.5)부터. buffet_line은 y 1~2.5라 칸 중심 2.5(경계)까지 들어간다
    assert rows[0] == [90, 90, 90, 90, 45, 45, 45]
    assert rows[1] == [90, 90, 90, 90, 45, 45, 45]
    assert rows[2] == [0, 0, 0, 0, 45, 45, 45]
    assert rows[3] == [0, 0, 0, 0, 45, 45, 45]


def test_mask_overlap_takes_max_and_zero_value_is_free():
    a = CongestionZone('a', (0.0, 2.0, 0.0, 1.0), 1)
    b = CongestionZone('b', (1.0, 3.0, 0.0, 1.0), 1)
    m = make_mask([a, b], [0.2, 0.6], resolution=1.0, max_value=100)
    assert m.data == [20, 60, 60]
    assert make_mask([a, b], [0.0, 0.0], resolution=1.0).data == [0, 0, 0]
    assert make_mask([], []) is None


def test_mask_padding_surrounds_zones_with_free_cells():
    # 속도 필터가 마스크 밖에서 마지막 제한을 유지하므로, 구역 둘레를 값 0 칸으로 감싼다
    m = make_mask([LINE], [1.0], resolution=1.0, padding=1.0)
    assert (m.origin, m.width, m.height) == ((1.0, 0.0), 6, 4)
    rows = [m.data[j * m.width:(j + 1) * m.width] for j in range(m.height)]
    assert rows[0] == [0] * 6 and rows[3] == [0] * 6
    assert rows[1] == [0, 90, 90, 90, 90, 0]
    with pytest.raises(ValueError):
        make_mask([LINE], [1.0], padding=-0.1)


def test_mask_fine_resolution_size():
    m = make_mask([LINE], [1.0], resolution=0.1)
    assert (m.width, m.height) == (40, 15)
    assert sum(1 for c in m.data if c == 90) == 40 * 15


def test_release_zones_frees_only_zones_holding_a_point():
    # 로봇이 들어가 있는 구역(start)과 목적지 구역(goal)만 그 로봇 마스크에서 0. 겹친 구역은 둘 다 푼다
    zones = [CongestionZone('south', (0.0, 4.0, 0.0, 1.0), 2), CongestionZone('west', (0.0, 1.0, 1.0, 5.0), 2),
             CongestionZone('hall', (1.0, 4.0, 1.0, 5.0), 2)]
    values = [1.0, 1.0, 0.5]
    assert release_zones(zones, values, [(2.0, 0.5)]) == [0.0, 1.0, 0.5]
    assert release_zones(zones, values, [(2.0, 0.5), (3.0, 4.0)]) == [0.0, 1.0, 0.0]
    assert release_zones(zones, values, [(0.5, 1.0)]) == [0.0, 0.0, 0.5]       # 경계는 양쪽 구역 다
    assert release_zones(zones, values, []) == values
    assert release_zones(zones, values, [(9.0, 9.0)]) == values
    # 풀린 값으로 만든 마스크는 그 구역 칸이 0이다
    mask = make_mask(zones, release_zones(zones, values, [(2.0, 0.5)]), resolution=0.5)
    assert max(mask.data[:mask.width * 2]) == 0 and max(mask.data) == 90


# ---- CCTV 입력: 관측 불가 구역 (BT03, BT04) ----

from amr_fleet_core.congestion import ZONE_UNKNOWN, ZONE_VALID  # noqa: E402


def test_bt03_capacity3_counts_and_ema_with_observed():
    z = [CongestionZone('a', (0.0, 10.0, 0.0, 10.0), 3)]
    tr = CongestionTracker(z, alpha=0.5)
    raws = []
    for n in (0, 1, 3, 4):
        raws.append(min(1.0, n / 3))
    assert raws == [0.0, 1 / 3, 1.0, 1.0]
    # 첫 관측은 raw 그대로, 그 뒤 EMA (정답 위치 입력과 같은 규칙)
    v = [tr.update([(1.0, 1.0)] * n, observed=[True])[0].value for n in (0, 1, 3, 4)]
    assert v == pytest.approx([0.0, 1 / 6, 1 / 12 + 0.5, 0.5 * 1.0 + 0.5 * (1 / 12 + 0.5)])
    # observed를 안 주면 예전과 똑같다
    old = CongestionTracker(z, alpha=0.5)
    assert [old.update([(1.0, 1.0)] * n)[0].value for n in (0, 1, 3, 4)] == pytest.approx(v)


def test_bt04_unknown_zone_is_conservative_immediately_and_reinitializes():
    z = [CongestionZone('a', (0.0, 1.0, 0.0, 1.0), 2), CongestionZone('b', (5.0, 6.0, 0.0, 1.0), 2)]
    tr = CongestionTracker(z, alpha=0.5)
    out = tr.update([(0.5, 0.5)], observed=[True, True])
    assert [(o.value, o.health) for o in out] == [(0.5, ZONE_VALID), (0.0, ZONE_VALID)]
    # b만 관측 불가: 0명으로 세지 않고 보수 값 0.7을 평활 없이 바로, a는 그대로 정상
    out = tr.update([(0.5, 0.5)], observed=[True, False], unknown_value=0.7)
    assert [(o.value, o.health) for o in out] == [(0.5, ZONE_VALID), (0.7, ZONE_UNKNOWN)]
    # 마지막 정상 값이 더 크면 그 값을 쓴다
    tr.update([(0.5, 0.5)] * 2, observed=[True, True])
    out = tr.update([], observed=[False, False], unknown_value=0.3)
    assert [o.health for o in out] == [ZONE_UNKNOWN] * 2
    assert out[0].value == pytest.approx(0.75) and out[1].value == pytest.approx(0.3)
    # 다시 보이면 첫 새 값(raw)으로 시작 (장애 전 0.75와 섞지 않는다)
    out = tr.update([], observed=[True, True])
    assert [o.value for o in out] == [0.0, 0.0]
    with pytest.raises(ValueError):
        tr.update([], observed=[True])


def test_unknown_zone_people_count_matches_conservative_value():
    # #378 리뷰: unknown 구역이 혼잡도 0.7인데 people_count가 본 사람 수(0)면 대시보드가 "혼잡 0명"을 띄웠다.
    # 사람 수도 값에 맞춘 추정 인원(round(value × 정원))으로 내고, 실제로 본 수는 seen_count로 따로 준다
    z = [CongestionZone('a', (0.0, 1.0, 0.0, 1.0), 4), CongestionZone('b', (5.0, 6.0, 0.0, 1.0), 2),
         CongestionZone('c', (8.0, 9.0, 0.0, 1.0), 1)]
    tr = CongestionTracker(z, alpha=0.5)
    out = tr.update([(0.5, 0.5)], observed=[True, True, True])
    assert [(o.people_count, o.seen_count) for o in out] == [(1, 1), (0, 0), (0, 0)]     # 정상 구역은 본 수 그대로
    out = tr.update([], observed=[False, False, False], unknown_value=0.7)
    assert [o.value for o in out] == pytest.approx([0.7, 0.7, 0.7])
    assert [(o.people_count, o.seen_count) for o in out] == [(3, 0), (1, 0), (1, 0)]     # 2.8 → 3, 1.4 → 1, 0.7 → 1
    # 시야 일부에서 본 사람이 추정보다 많으면 본 수
    out = tr.update([(5.5, 0.5)] * 2, observed=[True, False, True], unknown_value=0.3)
    assert (out[1].people_count, out[1].seen_count, out[1].health) == (2, 2, ZONE_UNKNOWN)
    # 정답 위치 입력(observed 없음)은 예전 그대로 (seen_count 없음)
    old = CongestionTracker(z).update([(0.5, 0.5)])
    assert [(o.people_count, o.seen_count, o.health) for o in old] == [(1, None, ZONE_VALID), (0, None, ZONE_VALID),
                                                                        (0, None, ZONE_VALID)]
