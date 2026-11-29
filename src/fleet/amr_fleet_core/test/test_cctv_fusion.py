"""다중 카메라 합치기 (BT05)와 시야 비율. ROS 없이 돈다."""

import pytest

from amr_fleet_core.cctv_fusion import Observation, coverage_fraction, distance_to_polygon, fuse, point_in_polygon


def test_same_person_seen_by_two_cameras_counts_once():
    obs = [Observation('a', 1.0, (0.0, 0.0)), Observation('b', 1.05, (0.2, 0.1))]
    people = fuse(obs, distance_m=0.4, time_window_s=0.2)
    assert len(people) == 1 and people[0].cameras == {'a', 'b'}
    assert people[0].xy == (0.1, 0.05)


def test_two_close_people_in_one_camera_stay_two():
    obs = [Observation('a', 1.0, (0.0, 0.0)), Observation('a', 1.0, (0.3, 0.0))]
    assert len(fuse(obs, 0.4, 0.2)) == 2


def test_no_chain_merging_and_one_to_one():
    # a의 두 사람(0.0, 0.35)과 b의 두 사람(0.1, 0.45): 가까운 짝끼리 일대일 → 2명 (사슬로 1명이 되지 않는다)
    obs = [Observation('a', 1.0, (0.0, 0.0)), Observation('a', 1.0, (0.35, 0.0)),
           Observation('b', 1.0, (0.1, 0.0)), Observation('b', 1.0, (0.45, 0.0))]
    people = fuse(obs, 0.4, 0.2)
    assert len(people) == 2 and all(p.cameras == {'a', 'b'} for p in people)
    # 세 카메라가 차례로 0.3 m씩 떨어져 보면 대표점에서 0.6 m인 c는 합치지 않는다
    chain = [Observation('a', 1.0, (0.0, 0.0)), Observation('b', 1.0, (0.3, 0.0)), Observation('c', 1.0, (0.6, 0.0))]
    assert len(fuse(chain, 0.4, 0.2)) == 2


def test_time_window_and_coverage():
    late = [Observation('a', 1.0, (0.0, 0.0)), Observation('b', 1.5, (0.0, 0.0))]
    assert len(fuse(late, 0.4, 0.2)) == 2                     # 시각 차이가 크면 합치지 않는다
    cover = {'a': [(-5, -5), (5, -5), (5, 5), (-5, 5)], 'b': [(1, 1), (5, 1), (5, 5), (1, 5)]}
    obs = [Observation('a', 1.0, (1.2, 1.2)), Observation('b', 1.0, (1.3, 1.3))]
    assert len(fuse(obs, 0.4, 0.2, cover)) == 1
    # #378 리뷰: 위치 오차로 b 시야 경계 바로 밖(0.14 m)에 찍힌 a의 관측도 b가 본 같은 사람이다 (시야를 distance_m만큼 넓힘)
    obs = [Observation('a', 1.0, (0.9, 0.9)), Observation('b', 1.0, (1.1, 1.1))]
    assert len(fuse(obs, 0.4, 0.2, cover)) == 1
    # 넓혀도 자기 시야보다 훨씬 밖에 찍힌 관측(b의 먼 오검출)은 그 근처 a의 사람과 합치지 않는다
    obs = [Observation('a', 1.0, (-3.0, -3.0)), Observation('b', 1.0, (-3.2, -3.0))]
    assert len(fuse(obs, 0.4, 0.2, cover)) == 2


def test_distance_to_polygon():
    square = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]
    assert distance_to_polygon((1.0, 1.0), square) == 0.0
    assert distance_to_polygon((3.0, 1.0), square) == pytest.approx(1.0)
    assert distance_to_polygon((3.0, 3.0), square) == pytest.approx(2 ** 0.5)


def test_one_inference_cycle_pairs_overlapping_cameras_and_skewed_batches_do_not():
    # #378 리뷰 1: 식당 값(1.2 m, 0.6 s). 카페 손님 2명을 se·ne가 같이 본다. 한 주기에 영상을 한꺼번에 꺼내면 시각 차이는 영상
    # 한 장(0.2 s) 안이라 2명. 예전처럼 카메라마다 꺼내 추론(한 장 0.6 s, se 3번째·ne 5번째)하면 1.2 s 벌어져 4명으로 셌다
    guests = [(8.0, -2.0), (10.0, -1.0)]
    err = [(0.3, -0.2), (-0.4, 0.3)]                          # ne 위치 오차
    for ne_stamp, want in ((100.2, 2), (101.2, 4)):
        obs = [Observation('cctv_se', 100.0, g) for g in guests]
        obs += [Observation('cctv_ne', ne_stamp, (g[0] + e[0], g[1] + e[1])) for g, e in zip(guests, err)]
        assert len(fuse(obs, 1.2, 0.6)) == want


def test_coverage_fraction():
    square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    assert coverage_fraction((1.0, 3.0, 1.0, 3.0), [square]) == 1.0
    assert coverage_fraction((8.0, 12.0, 1.0, 3.0), [square]) == pytest.approx(0.5)
    assert coverage_fraction((8.0, 12.0, 1.0, 3.0), [square, [(10, 0), (20, 0), (20, 10), (10, 10)]]) == 1.0
    assert coverage_fraction((1.0, 3.0, 1.0, 3.0), []) == 0.0
    assert point_in_polygon((5.0, 5.0), square) and not point_in_polygon((11.0, 5.0), square)
