"""식당 시연 1-1·1-2의 장면 전제를 지도에서 확인한다 (ROS·Gazebo 없이, 지도 최단 경로).

배정 비용(직선 거리, 혼잡도)은 test_demo_scene.py가 본다. 여기서는 그 비교가 뜻이 있으려면 지도 위 길이 어때야 하는지를 본다:
- 1-1: 끔이 고르는 1호의 길은 몰림 구역을 지나고, 켬이 고르는 3호의 길은 몰림 구역을 지나지 않는다
- 1-2: 1호에게 서쪽 통로가 지름길(몰림)이고, 몰림을 피하는 우회로가 있으며, 1호가 몰림 구역 안에서 출발하지 않는다

몰림 구역 = 혼잡도 시연 손님 파일(_routine_peak)에서 첫 단계에 오래(LONG_DWELL_S 이상) 머무는 손님이 정원 이상 서 있는
구역 (congestion_zones_restaurant.yaml). 장면을 찍는 동안 그 손님들이 그 자리에 있다.
경로 = restaurant_gt 위 8방향 A*, 벽·가구에서 CLEARANCE_M 이상 떨어진 칸만 (손님 경로용 GridMap.plan과 달리 멀리 돌기
가중치가 없는 최단 길). 지도가 바뀌어 전제가 깨지면 여기서 먼저 걸린다 (11/30: v3 지도에서 1-2 목표가 매장 5가 되며 우회
통로가 서쪽 통로보다 짧아져, 끔도 우회해 1-2 켬·끔 비교가 뜻을 잃었는데 측정 20쌍 뒤에야 알았다).
"""

import heapq
import math
import sys
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'src' / 'simulation' / 'amr_gazebo'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from amr_gazebo.guest_routes import GridMap  # noqa: E402

import demo_scene as ds  # noqa: E402

CONFIG = REPO / 'src' / 'fleet' / 'amr_fleet_manager' / 'config'
BRINGUP = REPO / 'src' / 'bringup' / 'amr_bringup' / 'config'
MAP = REPO / 'src' / 'localization' / 'amr_mapping' / 'maps' / 'restaurant_gt.yaml'
GUESTS = REPO / 'src' / 'simulation' / 'amr_gazebo' / 'config' / 'dynamic_obstacles_restaurant_routine_peak.yaml'
TASKS = Path(__file__).resolve().parents[1] / 'tasks'
# 로봇 중심이 벽·가구에서 떨어져야 하는 거리 [m]. 서빙 로봇 몸 0.565 x 0.537 m의 반폭 0.27 m + 여유
CLEARANCE_M = 0.3
# 이만큼 머무는 첫 단계면 장면 내내 서 있는 손님으로 본다 [s] (몰림 손님 540~600 s, 2차 측정 녹화 0초 + 360 s)
LONG_DWELL_S = 300.0
# 몰림 구역을 막은 길이 막지 않은 최단 길의 이 배수 이상이어야 그 구역이 "지름길"이다 (끔이 그리로 간다).
# 12/4 지도 값: 1-1 1호 → 매장 6 1.41, 1-2 1호 → 매장 5 1.05(깨짐), 매장 6이면 1.31
SHORTCUT_MIN_RATIO = 1.2
# 그 배수 넘게 길면 우회가 뜻이 없다 (켬이 끔을 이길 수 없다)
DETOUR_MAX_RATIO = 1.8
# 길이 구역 안을 이만큼 [m] 넘게 지나야 "지난다"로 본다 (모서리를 스치는 것은 빼려고)
PASS_M = 1.0
DIRS8 = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


@pytest.fixture(scope='module')
def grid():
    return GridMap.load(str(MAP))


@pytest.fixture(scope='module')
def zones():
    return yaml.safe_load((CONFIG / 'congestion_zones_restaurant.yaml').read_text(encoding='utf-8'))['zones']


@pytest.fixture(scope='module')
def stations():
    return yaml.safe_load((CONFIG / 'stations_restaurant.yaml').read_text(encoding='utf-8'))['stations']


def robots(name):
    data = yaml.safe_load((BRINGUP / name).read_text(encoding='utf-8'))['robots']
    return {k: (float(v[0]), float(v[1])) for k, v in data.items()}


def zone_of(zones, p):
    hit = [z['id'] for z in zones if z['area'][0] <= p[0] <= z['area'][1] and z['area'][2] <= p[1] <= z['area'][3]]
    return hit[0] if hit else None


def crowded_zones(zones):
    """첫 단계에 LONG_DWELL_S 이상 머무는 손님이 정원 이상 서 있는 구역."""
    obstacles = yaml.safe_load(GUESTS.read_text(encoding='utf-8'))['obstacles']
    count = {}
    for o in obstacles:
        steps = o.get('steps') or []
        if steps and float(steps[0]['wait_s'][0]) >= LONG_DWELL_S:
            z = zone_of(zones, (o['spawn']['x'], o['spawn']['y']))
            count[z] = count.get(z, 0) + 1
    return {z['id'] for z in zones if count.get(z['id'], 0) >= z['capacity']}


def shortest(grid, a, b, blocked=()):
    """a → b 최단 길 (길이 m, 지나는 점들). blocked 구역 칸은 지나지 않는다. 길이 없으면 (inf, [])."""
    a, b = grid.snap(a, CLEARANCE_M), grid.snap(b, CLEARANCE_M)
    start, goal = grid.cell(a), grid.cell(b)
    res = grid.resolution

    def ok(c):
        if not grid.inside(c) or grid.clearance[c[1]][c[0]] < CLEARANCE_M:
            return False
        p = grid.point(c)
        return not any(z[0] <= p[0] <= z[1] and z[2] <= p[1] <= z[3] for z in blocked)

    g, came, open_ = {start: 0.0}, {}, [(0.0, 0.0, start)]
    while open_:
        _, gc, c = heapq.heappop(open_)
        if c == goal:
            break
        if gc > g[c]:
            continue
        for dx, dy in DIRS8:
            n = (c[0] + dx, c[1] + dy)
            if not ok(n):
                continue
            ng = gc + res * math.hypot(dx, dy)
            if ng < g.get(n, math.inf):
                g[n], came[n] = ng, c
                heapq.heappush(open_, (ng + res * math.dist(n, goal), ng, n))
    if goal not in g:
        return math.inf, []
    cells = [goal]
    while cells[-1] != start:
        cells.append(came[cells[-1]])
    return g[goal], [grid.point(c) for c in reversed(cells)]


def zones_on(zones, path):
    """길이 PASS_M 넘게 지나는 구역."""
    run = {}
    for p, q in zip(path, path[1:]):
        z = zone_of(zones, p)
        if z and z == zone_of(zones, q):
            run[z] = run.get(z, 0.0) + math.dist(p, q)
    return {z for z, m in run.items() if m > PASS_M}


def area(zones, zone_id):
    return next(z['area'] for z in zones if z['id'] == zone_id)


def key_pickup(scene_file):
    """장면 파일에서 0초(/demo/t0) 작업의 픽업 자리."""
    core = [s for s in ds.load_scene(TASKS / scene_file) if s.t0]
    assert len(core) == 1 and len(core[0].tasks) == 1
    return core[0].tasks[0].pickup


def test_crowded_zones_are_the_west_aisle_and_south_aisle(zones):
    # 몰림 손님 서쪽 통로 4명(정원 3), 남쪽 통로 서쪽 3명(정원 3). 손님 파일·구역 파일이 바뀌면 아래 전제를 다시 본다
    assert crowded_zones(zones) == {'west_aisle', 'south_west'}


# ---------------------------------------------------------------- 1-1 (demo_s11)
def test_scene11_off_robot_route_crosses_a_crowded_zone(grid, zones, stations):
    # 끔(직선 거리)이 고르는 1호의 길이 몰림 구역(서쪽 통로)을 지나야 켬(혼잡도)이 3호를 골라 얻는 것이 있다
    goal = tuple(stations[key_pickup('demo_s11.yaml')][:2])
    start = robots('robots_restaurant_s11.yaml')['amr_01']
    direct, path = shortest(grid, start, goal)
    assert 'west_aisle' in zones_on(zones, path) & crowded_zones(zones), sorted(zones_on(zones, path))
    around, _ = shortest(grid, start, goal, blocked=[area(zones, 'west_aisle')])
    assert around >= SHORTCUT_MIN_RATIO * direct, (direct, around)


def test_scene11_on_robot_route_avoids_crowded_zones(grid, zones, stations):
    goal = tuple(stations[key_pickup('demo_s11.yaml')][:2])
    length, path = shortest(grid, robots('robots_restaurant_s11.yaml')['amr_03'], goal)
    assert math.isfinite(length)
    assert not zones_on(zones, path) & crowded_zones(zones), sorted(zones_on(zones, path))


# ---------------------------------------------------------------- 1-2 (demo_s12)
# 11/30 2차 측정에서 깨진 것으로 확인한 전제 (experiments/restaurant_demo/results/remeasure2_1130). 장면을 고치면
# strict xfail이 XPASS로 실패하니 그때 표시를 뗀다
S12_BROKEN = 'v3 지도에서 1-2 목표가 매장 5가 되며 깨짐 (11/30 2차 측정, #390·#392 논의). 장면을 고치면 표시를 뗀다'


@pytest.mark.xfail(strict=True, reason=S12_BROKEN)
def test_scene12_west_aisle_is_a_real_shortcut(grid, zones, stations):
    # 끔(필터 없음)은 최단 길로 간다. 서쪽 통로(몰림)가 확실한 지름길이어야 끔이 그리로 가고 켬(keepout)이 피해 갈 것이
    # 있다. 매장 5면 서쪽 통로를 막아도 1.05배라 끔도 우회 통로로 갔다 (11/30 20회 모두)
    goal = tuple(stations[key_pickup('demo_s12.yaml')][:2])
    start = robots('robots_restaurant_s12.yaml')['amr_01']
    direct, path = shortest(grid, start, goal)
    around, _ = shortest(grid, start, goal, blocked=[area(zones, 'west_aisle')])
    assert 'west_aisle' in zones_on(zones, path), sorted(zones_on(zones, path))
    assert around >= SHORTCUT_MIN_RATIO * direct, (direct, around)


def test_scene12_detour_around_the_west_aisle_exists(grid, zones, stations):
    goal = tuple(stations[key_pickup('demo_s12.yaml')][:2])
    start = robots('robots_restaurant_s12.yaml')['amr_01']
    direct, _ = shortest(grid, start, goal)
    detour, path = shortest(grid, start, goal, blocked=[area(zones, 'west_aisle')])
    assert math.isfinite(detour) and detour <= DETOUR_MAX_RATIO * direct, (direct, detour)
    assert 'aisle_1' in zones_on(zones, path)


@pytest.mark.xfail(strict=True, reason=S12_BROKEN)
def test_scene12_robot_does_not_start_inside_a_crowded_zone(zones):
    # 몰림 구역 안에서 출발하면 keepout 비용을 벗어나려고 가구 옆 틈으로 길을 낸다 (11/30: 20회 중 16회 t11 옆에서 섬)
    start = robots('robots_restaurant_s12.yaml')['amr_01']
    assert zone_of(zones, start) not in crowded_zones(zones), zone_of(zones, start)
