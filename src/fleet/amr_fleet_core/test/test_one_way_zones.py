"""한 방향 구역 허가 (ZoneSpec.one_way): 같은 입구로 오는 로봇끼리만 같이, 반대쪽은 빌 때까지."""

import pytest

from amr_fleet_core.traffic import (GRANT_GRANTED, GRANT_QUEUED, GRANT_REVOKED, ZoneManager, ZoneSpec, entry_of,
                                    inside_rects, openings)

LEASE = 5.0
# 식당 교차 통로 (config/zones_restaurant.yaml, 12/2): 동서 통로 + 남북 통로 남쪽·북쪽
CROSS = ((5.3, 10.6, -0.35, 0.65), (7.7, 8.2, -2.65, 0.25), (7.7, 8.2, 0.05, 3.0))
NORTH, SOUTH, WEST, EAST = (7.95, 4.0), (7.95, -3.6), (4.3, 0.15), (11.5, 0.15)
INSIDE = (7.95, 1.5)


def make(capacity=2):
    return ZoneManager([ZoneSpec('cross', capacity, rects=CROSS, one_way=True)], lease_s=LEASE,
                       release_timeout_s=30.0)


def test_cross_has_four_openings_and_the_junction_ends_are_inner():
    assert sorted(side for _, side, _ in openings(CROSS)) == ['E', 'N', 'S', 'W']
    assert {entry_of(CROSS, *p)[0] for p in (NORTH, SOUTH, WEST, EAST)} == {'N', 'S', 'W', 'E'}


def test_entry_prefers_the_end_the_robot_is_outside_of():
    """L01 앞(6.6, 3.09)에서 북쪽 팔로 들어갈 로봇: 서쪽 끝이 바깥쪽이 아니므로 북쪽 입구다."""
    assert entry_of(CROSS, 6.6, 3.3).startswith('N')
    # 서쪽 통로(x 4.3~5.8) 안, 동서 통로 입구 바로 앞이면 서쪽
    assert entry_of(CROSS, 5.0, 0.6).startswith('W')


def test_one_way_needs_open_ends():
    with pytest.raises(ValueError):
        ZoneSpec('z', one_way=True)


def test_same_entry_follows_up_to_capacity_opposite_waits():
    zm = make()
    assert zm.request('amr_01', 'cross', 1, 0.0, pose=NORTH)[0].grant == GRANT_GRANTED
    assert zm.request('amr_02', 'cross', 1, 0.5, pose=NORTH)[0].grant == GRANT_GRANTED   # 따라 들어간다
    assert zm.request('amr_03', 'cross', 1, 1.0, pose=NORTH)[0].grant == GRANT_QUEUED    # 정원 2
    [d] = zm.request('amr_04', 'cross', 1, 1.0, pose=SOUTH)
    assert (d.grant, d.holder_robot_id) == (GRANT_QUEUED, 'amr_01')
    # 북쪽 한 대가 나가도 남쪽 로봇은 아직 못 들어간다. 남쪽이 기다리므로 북쪽 3호도 더 들이지 않는다
    assert zm.release('amr_01', 'cross', 5.0) == []
    # 다 비면 줄 맨 앞(같은 시각에 줄 섰으면 robot_id 순)인 북쪽 3호와 같은 입구 묶음이 들어간다
    [d] = zm.release('amr_02', 'cross', 6.0)
    assert (d.robot_id, d.grant) == ('amr_03', GRANT_GRANTED)
    assert zm.queue('cross') == ['amr_04']


def test_opposite_waiter_stops_new_same_entry_arrivals():
    """한쪽이 줄지어 계속 들어오면 반대쪽이 굶는다: 반대쪽이 기다리기 시작하면 같은 쪽 새 진입은 줄을 선다."""
    zm = make()
    zm.request('amr_01', 'cross', 1, 0.0, pose=NORTH)
    zm.request('amr_04', 'cross', 1, 0.5, pose=SOUTH)
    assert zm.request('amr_02', 'cross', 1, 1.0, pose=NORTH)[0].grant == GRANT_QUEUED
    [d] = zm.release('amr_01', 'cross', 3.0)
    assert (d.robot_id, d.grant) == ('amr_04', GRANT_GRANTED)       # 남쪽이 먼저 기다렸다
    assert zm.queue('cross') == ['amr_02']


def test_empty_zone_lets_in_the_head_and_its_followers_together():
    zm = make(capacity=3)
    zm.request('amr_01', 'cross', 1, 0.0, pose=WEST)
    for i, (robot, pose) in enumerate((('amr_02', SOUTH), ('amr_03', NORTH), ('amr_04', SOUTH))):
        assert zm.request(robot, 'cross', 1, 1.0 + i, pose=pose)[0].grant == GRANT_QUEUED
    granted = zm.release('amr_01', 'cross', 10.0)
    # 줄 맨 앞(남쪽 2호)과 같은 남쪽 4호가 같이, 북쪽 3호는 다음 묶음
    assert [(d.robot_id, d.grant) for d in granted] == [('amr_02', GRANT_GRANTED), ('amr_04', GRANT_GRANTED)]
    assert zm.queue('cross') == ['amr_03']


def test_unknown_entry_goes_alone():
    zm = make()
    zm.request('amr_01', 'cross', 1, 0.0)                     # 위치 없음
    assert zm.request('amr_02', 'cross', 1, 0.5)[0].grant == GRANT_QUEUED
    assert zm.request('amr_03', 'cross', 1, 0.5, pose=NORTH)[0].grant == GRANT_QUEUED


def test_wrong_entry_seen_before_entering_is_revoked_outside():
    """3 m 앞에서 북쪽으로 보고 허가했는데 실제로는 서쪽 입구로 온다: 북쪽 점유와 마주치니 밖에서 거둔다."""
    zm = make()
    zm.request('amr_01', 'cross', 1, 0.0, pose=NORTH)
    assert zm.observe('amr_01', *INSIDE, 0.5) == []           # 들어갔다 - 입구 고정
    zm.request('amr_02', 'cross', 7, 1.0, pose=(6.6, 3.3))    # 북쪽으로 본다
    assert zm.holders('cross') == ['amr_01', 'amr_02']
    [d] = zm.observe('amr_02', *WEST, 2.0)
    assert (d.robot_id, d.grant, d.request_id, d.holder_robot_id) == ('amr_02', GRANT_REVOKED, 7, 'amr_01')
    assert zm.holders('cross') == ['amr_01']
    # 들어간 로봇은 위치가 어디든 다시 보지 않는다
    assert zm.observe('amr_01', *SOUTH, 2.5) == []
    assert zm.entries('cross')['amr_01'].startswith('N')


def test_queued_robot_entry_follows_its_position():
    zm = make()
    zm.request('amr_01', 'cross', 1, 0.0, pose=NORTH)
    zm.request('amr_02', 'cross', 1, 0.5, pose=SOUTH)
    zm.observe('amr_02', *NORTH, 1.0)                          # 돌아서 북쪽 입구로 왔다
    assert zm.entries('cross')['amr_02'].startswith('N')


def test_inside_rects():
    assert inside_rects(CROSS, *INSIDE) and not inside_rects(CROSS, *NORTH)


def test_two_way_zone_keeps_old_rules():
    """one_way가 아니면 위치와 상관없이 정원만 본다 (물류센터 zones.yaml)."""
    zm = ZoneManager([ZoneSpec('z', 1, rects=CROSS)], lease_s=LEASE, release_timeout_s=30.0)
    zm.request('amr_01', 'z', 1, 0.0, pose=NORTH)
    assert zm.request('amr_02', 'z', 1, 0.5, pose=NORTH)[0].grant == GRANT_QUEUED
    assert zm.observe('amr_02', *WEST, 1.0) == []
