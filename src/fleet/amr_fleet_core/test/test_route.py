"""경로 시간 비용 route_time (C.2, CT02). ROS 없이 돈다."""

import math

import numpy as np
import pytest

from amr_fleet_core.assignment import RobotInfo, TaskInfo, assign_nearest
from amr_fleet_core.assignment.route import RoutePlanner, make_route_time_cost
from amr_fleet_core.walkable import OccupancyMap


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
