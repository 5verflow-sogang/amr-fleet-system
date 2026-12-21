"""경로 시간 비용 route_time (C.2, CT02). ROS 없이 돈다."""

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from amr_fleet_core.assignment import RobotInfo, TaskInfo, assign_nearest
from amr_fleet_core.assignment.route import RoutePlanner, make_route_time_cost, occupied_step
from amr_fleet_core.walkable import OccupancyMap

REPO = Path(__file__).resolve().parents[4]


def corridor(width_m=20.0, height_m=4.0, res=0.05, walls=()):
    free = np.ones((int(height_m / res), int(width_m / res)), dtype=bool)
    for x0, x1, y0, y1 in walls:
        free[int(y0 / res):int(y1 / res), int(x0 / res):int(x1 / res)] = False
    return OccupancyMap(res, (0.0, 0.0), free)


def planner(grid, **kw):
    return RoutePlanner(grid, clearance_m=0.3, cell_m=0.2, speed_mps=0.5, snap_m=1.0, **kw)


def robot(rid, xy):
    return RobotInfo(robot_id=rid, xy=xy, battery_percent=90.0, mode=0)


def test_straight_time_and_detour_around_wall():
    p = planner(corridor())
    # 10 m / 0.5 m/s (시작·끝을 0.2 m 격자 칸에 맞추는 만큼 조금 더)
    assert p.travel_s((2.0, 2.0), (12.0, 2.0)) == pytest.approx(20.0, abs=1.0)
    # 가운데 벽(아래쪽이 막힘): 위로 돌아가야 해 직선보다 오래 걸린다
    walled = planner(corridor(walls=[(9.8, 10.2, 0.0, 3.0)]))
    t = walled.travel_s((8.0, 1.0), (12.0, 1.0))
    assert t > 4.0 / 0.5 + 2.0
    # 막힌 방(가는 길이 없음)은 inf → 후보에서 뺀다
    closed = planner(corridor(walls=[(9.8, 10.2, 0.0, 4.0)]))
    assert math.isinf(closed.travel_s((8.0, 2.0), (12.0, 2.0)))


def test_ct02_short_crowded_route_loses_to_long_clear_route():
    # 통로 20 x 4 m. A(2, 2)는 픽업(10, 2)까지 8 m지만 그 사이 x 3~9가 혼잡, B(19, 2)는 9 m이고 혼잡이 없다
    p = planner(corridor())
    task = TaskInfo(task_id='t', task_type=0, dropoff_xy=(10.0, 0.5), pickup_xy=(10.0, 2.0), priority=0, created=0.0)
    robots = [robot('A', (2.0, 2.0)), robot('B', (19.0, 2.0))]
    cost, feasible = make_route_time_cost(p)
    assert assign_nearest([task], robots, cost, feasible).assignments == {'t': 'A'}      # 혼잡 없음: 가까운 A
    p.set_congestion([((3.0, 9.0, 0.0, 4.0), 1.0)])
    cost, feasible = make_route_time_cost(p)
    assert cost(robots[0], task) > cost(robots[1], task)
    assert assign_nearest([task], robots, cost, feasible).assignments == {'t': 'B'}      # 혼잡: 오래 걸리는 A 대신 B
    # 픽업 → 배달 구간도 비용에 들어간다 (두 로봇에게 같다)
    leg = p.travel_s((10.0, 2.0), (10.0, 0.5))
    assert cost(robots[1], task) == pytest.approx(p.travel_s((19.0, 2.0), (10.0, 2.0)) + leg)


def test_cache_invalidation_ttl_and_budget_fallback():
    p = planner(corridor(), ttl_s=5.0, quantum=0.1)
    p.travel_s((2.0, 2.0), (12.0, 2.0), now=0.0)
    v = p.version
    assert p.set_congestion([((3.0, 9.0, 0.0, 4.0), 0.52)]) is True and p.version == v + 1
    assert p.set_congestion([((3.0, 9.0, 0.0, 4.0), 0.49)]) is False         # 0.1 단위로 같으면 그대로
    # 계산 한도를 다 쓰면 새 시간 지도를 구하지 않고 None → 비용은 직선 시간으로 대신하고 fallbacks에 센다
    p.begin(0.0)
    assert p.travel_s((2.0, 2.0), (15.0, 2.0)) is None
    cost, feasible = make_route_time_cost(p)
    task = TaskInfo(task_id='t', task_type=2, dropoff_xy=(15.0, 2.0), priority=0, created=0.0)
    assert cost(robot('A', (2.0, 2.0)), task) == pytest.approx(13.0 / 0.5) and feasible(robot('A', (2.0, 2.0)), task)
    assert p.fallbacks >= 1
    p.begin(1.0)
    assert p.travel_s((2.0, 2.0), (15.0, 2.0)) is not None


def test_stations_off_the_walkable_area_snap_within_range():
    p = planner(corridor(walls=[(9.0, 11.0, 0.0, 1.5)]))
    # 테이블 바로 옆(통행 칸 밖) 정차 자세도 1 m 안 통행 칸에서 잰다
    assert math.isfinite(p.travel_s((2.0, 2.0), (10.0, 1.7)))
    assert p.node_of((10.0, 0.5)) is None                                      # 1 m 안에 통행 칸 없음
    assert math.isinf(p.travel_s((2.0, 2.0), (10.0, 0.5)))


def test_bad_robot_position_is_unreachable_not_a_crash():
    # 위치 보고가 NaN·inf·아주 큰 값으로 와도 예외 없이 "붙을 칸 없음" → 그 로봇은 후보에서 빠진다 (#379 리뷰)
    p = planner(corridor())
    task = TaskInfo(task_id='t', task_type=0, dropoff_xy=(10.0, 2.0), pickup_xy=None, priority=0, created=0.0)
    cost, feasible = make_route_time_cost(p)
    for xy in [(math.nan, 2.0), (2.0, math.inf), (-math.inf, 2.0), (1e308, 2.0), (2.0, -1e308)]:
        assert p.attach(xy) == (None, math.inf)
        assert math.isinf(p.travel_s(xy, (10.0, 2.0)))
        assert not feasible(robot('A', xy), task)
    # 지도 바로 밖(snap_m 안)은 전처럼 붙는다
    assert p.attach((-0.4, 2.0))[0] is not None and p.attach((20.2, 2.0))[0] is not None
    assert p.attach((-1.5, 2.0)) == (None, math.inf)


def test_disconnected_pairs_stay_unreachable_even_when_budget_is_used_up():
    # 벽으로 나뉜 두 덩어리: 덩어리 비교라 시간 지도 없이 안다. 계산 한도를 다 써도 직선 시간으로 살리지 않는다
    p = planner(corridor(walls=[(9.8, 10.2, 0.0, 4.0)]))
    assert p.components == 2
    assert p.reachable((2.0, 2.0), (8.0, 2.0)) and not p.reachable((2.0, 2.0), (12.0, 2.0))
    p.begin(0.0)
    assert math.isinf(p.travel_s((2.0, 2.0), (12.0, 2.0)))
    assert p.travel_s((2.0, 2.0), (8.0, 2.0)) is None                  # 같은 덩어리는 한도 초과 → 호출 측 대체
    cost, feasible = make_route_time_cost(p)
    far = TaskInfo(task_id='far', task_type=2, dropoff_xy=(12.0, 2.0), priority=0, created=0.0)
    assert not feasible(robot('A', (2.0, 2.0)), far) and p.fallbacks == 0
    # 혼잡도는 속도만 줄이고 길을 막지 않는다 (min_speed_mps)
    p.set_congestion([((0.0, 9.0, 0.0, 4.0), 1.0)])
    assert p.reachable((2.0, 2.0), (8.0, 2.0))


def test_no_walkable_cell_fails_at_construction():
    with pytest.raises(ValueError, match='통행 칸이 없다'):
        planner(corridor(width_m=2.0, height_m=0.5))                  # 폭 0.5 m: clearance 0.3 m로는 설 곳이 없다


def test_check_stops_reports_off_graph_and_side_pocket_stops():
    # 왼쪽 18 m가 본 덩어리, 오른쪽 끝 1.6 m는 벽으로 막힌 작은 덩어리
    p = planner(corridor(walls=[(18.0, 18.4, 0.0, 4.0)]))
    assert p.components == 2 and p.main_nodes > p.nodes // 2
    assert p.check_stops({'stall': (2.0, 2.0), 'table': (10.0, 3.9)}) == []        # 벽 옆도 1 m 안 칸에 붙는다
    problems = p.check_stops({'ok': (2.0, 2.0), 'pocket': (19.2, 2.0), 'wall': (18.2, 2.0)})
    assert len(problems) == 2
    assert problems[0].startswith('pocket (19.20, 2.00): 본 덩어리')
    # 벽 한가운데(18.2)는 더 가까운 오른쪽 작은 덩어리 칸(0.5 m)에 붙는다 - 본 덩어리(0.7 m)가 1 m 안에 있어도 알린다
    assert problems[1].startswith('wall (18.20, 2.00): ')
    assert '통행 칸이 없다' in p.check_stops({'far': (10.0, 30.0)})[0]


def test_restaurant_stops_attach_to_main_component():
    # 식당 정답 지도(서빙 로봇 clearance 0.32 m, 0.2 m 격자)에서 스테이션 전부가 본 덩어리에 0.2 m 안으로 붙는다.
    # 작은 덩어리는 매장 뒤 주방 칸들(통로와 안 이어짐) - 지도·clearance_m을 바꾸면 이 시험과 노드 시작 경고가 알린다
    p = RoutePlanner(OccupancyMap.from_yaml(str(REPO / 'src/localization/amr_mapping/maps/restaurant_gt.yaml')))
    stations = yaml.safe_load((REPO / 'src/fleet/amr_fleet_manager/config/stations_restaurant.yaml').read_text(
        encoding='utf-8'))['stations']
    stops = {name: (pose[0], pose[1]) for name, pose in stations.items()}
    assert len(stops) >= 38 and p.check_stops(stops) == []
    assert max(p.attach(xy)[1] for xy in stops.values()) < 0.2
    assert p.main_nodes > 0.9 * p.nodes


def test_occupied_step_makes_one_person_count_as_full_only_in_listed_zones():
    zones = [('aisle_3', (3.0, 9.0, 0.0, 4.0), 1, 0.33),     # 통로에 1명: 계단 구역이라 1.0
             ('aisle_1', (10.0, 12.0, 0.0, 4.0), 0, 0.17),   # 사람은 나갔고 평활 꼬리만 남음: 그대로
             ('cafe', (13.0, 19.0, 0.0, 4.0), 2, 0.5)]       # 목록에 없는 구역: 혼잡도 그대로
    assert occupied_step(zones, {'aisle_3', 'aisle_1'}) == [
        ((3.0, 9.0, 0.0, 4.0), 1.0), ((10.0, 12.0, 0.0, 4.0), 0.17), ((13.0, 19.0, 0.0, 4.0), 0.5)]
    # 목록이 비면 지금과 똑같다
    assert occupied_step(zones, ()) == [((3.0, 9.0, 0.0, 4.0), 0.33), ((10.0, 12.0, 0.0, 4.0), 0.17),
                                        ((13.0, 19.0, 0.0, 4.0), 0.5)]


def test_one_person_in_step_zone_costs_like_measured_delay():
    """6 m 구역을 지나는 시간: 정원 3 혼잡도(1명 0.33)는 1.18배, 계단(1.0)은 1.82배 (실측 1.71배)."""
    p = planner(corridor())
    zone = ('aisle', (3.0, 9.0, 0.0, 4.0), 1, 1 / 3)
    free = p.travel_s((3.0, 2.0), (9.0, 2.0))
    p.set_congestion(occupied_step([zone], ()))
    linear = p.travel_s((3.0, 2.0), (9.0, 2.0))
    p.set_congestion(occupied_step([zone], {'aisle'}))
    step = p.travel_s((3.0, 2.0), (9.0, 2.0))
    assert linear / free == pytest.approx(1 / (1 - 0.45 * 0.3), rel=0.05)    # quantum 0.1로 0.33 → 0.3
    assert step / free == pytest.approx(1 / (1 - 0.45), rel=0.05)
