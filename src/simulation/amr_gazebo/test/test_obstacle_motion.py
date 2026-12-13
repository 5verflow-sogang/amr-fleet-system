"""obstacle_motion 단위 테스트 (rclpy 없이). 실제 yaml로 오래 굴려 경로·속도 범위를 확인한다."""

import math
import os
import random

import pytest
import yaml

from amr_gazebo.obstacle_motion import (
    ROBOT_LENGTH, ROBOT_WIDTH, YIELD_DISTANCE, YIELD_PATIENCE_S, YIELD_SIDE_MARGIN, ObstacleMotion, blocks_path,
    body_twist,
    catmull_rom, height_hold, segment_box_distance)

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'dynamic_obstacles.yaml')
DT = 0.05


def _specs():
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)['obstacles']


def _simulate(spec, seconds, seed=1):
    """이상적인 추종 (명령 속도를 그대로 적분)으로 굴려 위치·속도 기록을 돌려준다."""
    m = ObstacleMotion(spec, random.Random(seed))
    xy = (spec['spawn']['x'], spec['spawn']['y'])
    trace, speeds = [xy], []
    for _ in range(int(seconds / DT)):
        vx, vy = m.step(xy)
        speeds.append(math.hypot(vx, vy))
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        trace.append(xy)
    return m, trace, speeds


def test_yaml_meets_spec():
    """원 명세: 5개 이상, 0.3~1.5 m/s, 직선·곡선·무작위."""
    specs = _specs()
    assert len(specs) >= 5
    assert {s['pattern'] for s in specs} == {'straight', 'curve', 'random'}
    for s in specs:
        lo, hi = s['speed_range_mps']
        assert 0.3 <= lo <= hi <= 1.5, s['id']
        assert (s['spawn']['x'], s['spawn']['y']) == (s['waypoints'][0]['x'], s['waypoints'][0]['y']), s['id']


@pytest.mark.parametrize('spec', _specs(), ids=lambda s: s['id'])
def test_speed_within_range(spec):
    _, _, speeds = _simulate(spec, 300)
    lo, hi = spec['speed_range_mps']
    assert lo - 1e-9 <= min(speeds) and max(speeds) <= hi + 1e-9


@pytest.mark.parametrize('spec', [s for s in _specs() if s['pattern'] == 'straight'], ids=lambda s: s['id'])
def test_straight_shuttles_between_ends(spec):
    _, trace, _ = _simulate(spec, 400)
    a, b = spec['waypoints'][0], spec['waypoints'][-1]
    length = math.dist((a['x'], a['y']), (b['x'], b['y']))
    # 직선 위에만 있다
    for x, y in trace:
        cross = (b['x'] - a['x']) * (y - a['y']) - (b['y'] - a['y']) * (x - a['x'])
        assert abs(cross) / length < 1e-6
    # 반대쪽 끝에 닿고 다시 출발점 근처로 돌아온다 (왕복)
    far = max(range(len(trace)), key=lambda i: math.dist(trace[i], (a['x'], a['y'])))
    assert math.dist(trace[far], (b['x'], b['y'])) < 0.2
    assert min(math.dist(p, (a['x'], a['y'])) for p in trace[far:]) < 0.2


@pytest.mark.parametrize('spec', [s for s in _specs() if s['pattern'] == 'curve'], ids=lambda s: s['id'])
def test_curve_passes_all_waypoints(spec):
    _, trace, _ = _simulate(spec, 400)
    for w in spec['waypoints']:
        assert min(math.dist(p, (w['x'], w['y'])) for p in trace) < 0.2, (spec['id'], w)


@pytest.mark.parametrize('spec', [s for s in _specs() if s['pattern'] == 'random'], ids=lambda s: s['id'])
def test_random_stays_in_area_and_changes_goal(spec):
    m, trace, _ = _simulate(spec, 300)
    x0, x1, y0, y1 = m.area
    for x, y in trace:
        assert x0 - 0.2 <= x <= x1 + 0.2 and y0 - 0.2 <= y <= y1 + 0.2
    # 무작위 목표가 여러 번 바뀌어 영역 대부분을 돌아다닌다 (네 사분면 모두 방문)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    assert len({(x > cx, y > cy) for x, y in trace}) == 4


def test_same_seed_same_motion():
    spec = next(s for s in _specs() if s['pattern'] == 'random')
    assert _simulate(spec, 60, seed=7)[1] == _simulate(spec, 60, seed=7)[1]
    assert _simulate(spec, 60, seed=7)[1] != _simulate(spec, 60, seed=8)[1]


def test_catmull_rom_hits_points_and_spacing():
    pts = [(0.0, 0.0), (4.0, 2.0), (8.0, 0.0)]
    curve = catmull_rom(pts, spacing=0.5)
    for p in pts:
        assert min(math.dist(p, c) for c in curve) < 1e-9
    gaps = [math.dist(a, b) for a, b in zip(curve, curve[1:])]
    assert max(gaps) < 0.7


def test_height_hold_pulls_a_lifted_or_sunk_body_back_to_its_first_height():
    # 손님끼리 부딪혀 0.40 m 뜬 몸은 내려오고, 가라앉은 몸은 올라오고, 제자리면 0 (속도는 0.3 m/s로 자름)
    assert height_hold(0.40, 0.0) == pytest.approx(-0.3)
    assert height_hold(-0.05, 0.0) == pytest.approx(0.1)
    assert height_hold(0.02, 0.02) == 0.0


def test_body_twist():
    # 동쪽(+x)으로 가는데 몸체가 북쪽(yaw 90°)을 보면, 몸체 기준으로는 오른쪽(−y)으로 가고 시계 방향으로 돈다
    bx, by, wz = body_twist(1.0, 0.0, math.pi / 2)
    assert bx == pytest.approx(0.0, abs=1e-9) and by == pytest.approx(-1.0)
    assert wz < 0
    assert body_twist(0.0, 0.0, 1.0) == (0.0, 0.0, 0.0)


def test_rejects_bad_spec():
    base = {'id': 'x', 'pattern': 'straight', 'speed_range_mps': [0.5, 1.0],
            'waypoints': [{'x': 0, 'y': 0}, {'x': 1, 'y': 0}]}
    with pytest.raises(ValueError):
        ObstacleMotion({**base, 'pattern': 'zigzag'}, random.Random(0))
    with pytest.raises(ValueError):
        ObstacleMotion({**base, 'speed_range_mps': [1.0, 0.5]}, random.Random(0))
    with pytest.raises(ValueError):
        ObstacleMotion({**base, 'waypoints': [{'x': 0, 'y': 0}]}, random.Random(0))


# --- yield_to_robots: 멈춘 로봇 앞에서 선다 ---

HL, HW = 0.5 * ROBOT_LENGTH, 0.5 * ROBOT_WIDTH
CLEAR = 0.25 + YIELD_SIDE_MARGIN        # 작업자 반지름 + 옆 여유
# I17처럼 x = 3에서 남쪽으로 1.0 m/s로 건너는 작업자. 로봇은 그 선 위 (3, 1.5)에서 동쪽을 본다
WORKER = {'id': 'worker_cross', 'type': 'worker', 'pattern': 'straight', 'speed_range_mps': [1.0, 1.0],
          'spawn': {'x': 3.0, 'y': 4.0}, 'waypoints': [{'x': 3.0, 'y': 4.0}, {'x': 3.0, 'y': 0.8}],
          'yield_to_robots': ['amr_01']}


def _box_clearance(xy, robot):
    """작업자 몸(원 r 0.25)과 로봇 차체 사이 거리 (avoidance_eval footprint_clearance와 같은 계산)."""
    x, y, yaw, _ = robot
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (xy[0] - x) + s * (xy[1] - y), -s * (xy[0] - x) + c * (xy[1] - y)
    return math.hypot(max(abs(lx) - HL, 0.0), max(abs(ly) - HW, 0.0)) - 0.25


def _walk(robot_at, seconds, spec=WORKER, name='amr_01', clock=True, motion=None):
    """robot_at(t) → RobotState인 로봇 옆을 걷게 한다. (시각, 위치, 서 있는지) 기록을 돌려준다.

    clock=False면 시각을 주지 않는다 (돌아서지 않고 계속 기다린다).
    """
    m = motion or ObstacleMotion(spec, random.Random(1))
    xy, log = (spec['spawn']['x'], spec['spawn']['y']), []
    for k in range(int(seconds / DT)):
        t = k * DT
        vx, vy = m.step(xy, {name: robot_at(t)}, t if clock else None)
        log.append((t, xy, m.waiting))
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
    return log


def test_segment_box_distance_cases():
    assert segment_box_distance(-1.0, 0.0, 1.0, 0.0, HL, HW) == 0.0                    # 가로지름
    assert segment_box_distance(-0.1, 0.0, 0.1, 0.05, HL, HW) == 0.0                   # 안에 있음
    assert segment_box_distance(-1.0, 0.5, 1.0, 0.5, HL, HW) == pytest.approx(0.3)     # 옆으로 나란히
    assert segment_box_distance(0.5, -1.0, 0.5, 1.0, HL, HW) == pytest.approx(0.2)     # 축과 나란하고 바깥
    assert segment_box_distance(1.0, 0.0, 0.5, 0.0, HL, HW) == pytest.approx(0.2)      # 끝점이 가장 가까움
    # 꼭짓점 (0.3, 0.2)이 선분 x + y = 0.6에 가장 가깝다
    assert segment_box_distance(0.0, 0.6, 0.6, 0.0, HL, HW) == pytest.approx(0.1 / math.sqrt(2))
    assert segment_box_distance(1.0, 1.0, 1.0, 1.0, HL, HW) == pytest.approx(math.hypot(0.7, 0.8))  # 점


def test_segment_box_distance_matches_sampling():
    """무작위 선분 300개: 선분을 촘촘히 찍어 잰 거리와 같다 (찍은 간격만큼만 크다)."""
    rng = random.Random(3)
    for _ in range(300):
        ax, ay, bx, by = (rng.uniform(-1.5, 1.5) for _ in range(4))
        exact = segment_box_distance(ax, ay, bx, by, HL, HW)
        n = 2000
        sampled = min(math.hypot(max(abs(ax + (bx - ax) * k / n) - HL, 0.0),
                                 max(abs(ay + (by - ay) * k / n) - HW, 0.0)) for k in range(n + 1))
        step = math.hypot(bx - ax, by - ay) / n
        assert exact - 1e-12 <= sampled <= exact + step


def test_blocks_path_only_when_approaching():
    robot = (3.0, 1.5, 0.0, 0.0)          # 차체 y 1.3~1.7
    assert blocks_path((3.0, 2.4), (0.0, -1.0), YIELD_DISTANCE, robot, CLEAR)          # 0.5 m 가면 0.2 m
    assert not blocks_path((3.0, 2.6), (0.0, -1.0), YIELD_DISTANCE, robot, CLEAR)      # 0.5 m 가도 0.4 m
    # 이미 지나쳐 붙어 있어도 멀어지는 쪽으로는 간다. 되돌아오면 막힌다
    assert not blocks_path((3.0, 1.0), (0.0, -1.0), YIELD_DISTANCE, robot, CLEAR)
    assert blocks_path((3.0, 1.0), (0.0, 1.0), YIELD_DISTANCE, robot, CLEAR)
    # 옆으로 나란히 지나가는 길: 가장 가까운 점 쪽으로 가지 않는다
    assert not blocks_path((3.0, 1.95), (1.0, 0.0), YIELD_DISTANCE, robot, CLEAR)
    # 옆 여유: 차체 옆 끝(x 3.3)에서 0.25 m인 선은 막히고 0.35 m인 선은 막히지 않는다
    assert blocks_path((3.55, 2.0), (0.0, -1.0), YIELD_DISTANCE, robot, CLEAR)
    assert not blocks_path((3.65, 2.0), (0.0, -1.0), YIELD_DISTANCE, robot, CLEAR)


def test_stops_before_stopped_robot_and_keeps_distance():
    robot = (3.0, 1.5, 0.0, 0.0)
    log = _walk(lambda t: robot, 15.0, clock=False)
    stop = next(i for i, (_, _, waiting) in enumerate(log) if waiting)
    gap = _box_clearance(log[stop][1], robot)
    # 몸이 0.5 m 더 가면 0.05 m 안으로 닿는 곳에서 선다: 몸과 차체 사이 0.55 m 앞 한 주기(1.0 m/s × 0.05 s) 안
    limit = YIELD_DISTANCE + YIELD_SIDE_MARGIN
    assert limit - 0.05 - 1e-9 <= gap <= limit + 1e-9
    # 로봇이 서 있는 동안 계속 서 있고, 닿지 않는다
    assert all(waiting for _, _, waiting in log[stop:])
    assert log[-1][1] == log[stop][1]
    assert min(_box_clearance(xy, robot) for _, xy, _ in log) == pytest.approx(gap)


def test_robot_heading_changes_stop_point():
    """차체가 남북으로 서 있으면 (yaw 90°) 위쪽 변이 0.1 m 더 높아 0.1 m 먼저 선다."""
    stop_y = {}
    for yaw in (0.0, math.pi / 2):
        log = _walk(lambda t, yaw=yaw: (3.0, 1.5, yaw, 0.0), 6.0)
        stop_y[yaw] = next(xy for _, xy, waiting in log if waiting)[1]
    assert stop_y[math.pi / 2] - stop_y[0.0] == pytest.approx(0.1, abs=0.05 + 1e-9)
    # 옆으로 비낀 로봇: 동서로 서면 길을 막고 (x 3.22~), 남북으로 서면 막지 않는다 (x 3.32~)
    assert any(w for _, _, w in _walk(lambda t: (3.52, 1.5, 0.0, 0.0), 6.0))
    assert not any(w for _, _, w in _walk(lambda t: (3.52, 1.5, math.pi / 2, 0.0), 6.0))


def test_does_not_yield_to_moving_robot():
    """움직이는 로봇에는 비키지 않는다 (로봇이 피해야 하는 시험). 0.06 m/s로 기어가도 마찬가지."""
    for speed in (0.06, 0.5):
        log = _walk(lambda t, v=speed: (3.0 + v * (t - 1.5), 1.5, 0.0, v), 6.0)
        assert not any(waiting for _, _, waiting in log)


def test_waits_until_robot_leaves_path_even_after_it_starts():
    """5 s까지 서 있던 로봇이 0.1 m/s로 동쪽으로 떠난다. 차체가 길(x 3 ± 0.3)에서 비킬 때까지 기다린다."""
    def robot(t):
        x = 3.0 if t < 5.0 else 3.0 + 0.1 * (t - 5.0)
        return (x, 1.5, 0.0, 0.0 if t < 5.0 else 0.1)

    log = _walk(robot, 20.0)
    waiting_t = [t for t, _, waiting in log if waiting]
    # 차체 왼쪽 끝 x − 0.3이 3.3을 넘는 x 3.6, 즉 t = 11 s까지 기다린다
    assert waiting_t[0] < 2.0 and waiting_t[-1] == pytest.approx(11.0, abs=DT + 1e-9)
    assert all(t > 11.0 - DT for t, _, waiting in log if not waiting and t > waiting_t[0])
    # 다시 걸어 남쪽 끝까지 가고, 떠나는 로봇 뒤로 옆 여유보다 멀리 지나간다
    assert min(xy[1] for t, xy, _ in log if t > 11.0) < 1.0
    assert min(_box_clearance(xy, robot(t)) for t, xy, _ in log) > YIELD_SIDE_MARGIN


def test_ignores_other_robots_and_specs_without_yield():
    stopped = (3.0, 1.5, 0.0, 0.0)
    assert not any(w for _, _, w in _walk(lambda t: stopped, 6.0, name='amr_02'))
    plain = {k: v for k, v in WORKER.items() if k != 'yield_to_robots'}
    assert not any(w for _, _, w in _walk(lambda t: stopped, 6.0, spec=plain))
    # 기존처럼 로봇 없이 불러도 된다
    assert ObstacleMotion(WORKER, random.Random(0)).step((3.0, 4.0)) == pytest.approx((0.0, -1.0))


def test_turns_back_when_robot_stays_stopped():
    """로봇이 계속 멈춰 있으면 YIELD_PATIENCE_S 뒤 온 쪽(북쪽)으로 돌아선다. 다시 와도 같은 자리에서 선다."""
    robot = (3.0, 1.5, 0.0, 0.0)
    m = ObstacleMotion(WORKER, random.Random(1))
    log = _walk(lambda t: robot, 20.0, motion=m)
    stop = next(i for i, (_, _, w) in enumerate(log) if w)
    walk = next(i for i in range(stop, len(log)) if not log[i][2])
    assert log[walk][0] - log[stop][0] == pytest.approx(YIELD_PATIENCE_S, abs=DT + 1e-9)
    assert m.turn_backs >= 1
    assert log[walk + 10][1][1] > log[walk][1][1] + 0.4                  # 북쪽으로 걷는다
    # 북쪽 끝(4.0)에서 다시 내려와 같은 간격에서 또 선다. 닿지 않는다
    again = next(i for i in range(walk, len(log)) if log[i][2])
    assert log[again][1] == pytest.approx(log[stop][1], abs=1e-6)
    assert min(_box_clearance(xy, robot) for _, xy, _ in log) == pytest.approx(_box_clearance(log[stop][1], robot))


def test_patience_restarts_when_robot_moves():
    """5~6 s에 길 위에서 조금 움직이고 다시 서면, 다시 선 6 s부터 YIELD_PATIENCE_S를 센다."""
    def robot(t):
        x = 3.0 + 0.1 * min(max(t - 5.0, 0.0), 1.0)
        return (x, 1.5, 0.0, 0.1 if 5.0 <= t < 6.0 else 0.0)

    m = ObstacleMotion(WORKER, random.Random(1))
    log = _walk(robot, 14.0, motion=m)
    stop = next(i for i, (_, _, w) in enumerate(log) if w)
    walk = next(i for i in range(stop, len(log)) if not log[i][2])
    assert log[stop][0] < 2.0
    assert log[walk][0] == pytest.approx(6.0 + YIELD_PATIENCE_S, abs=DT + 1e-9) and m.turn_backs == 1


def test_robot_stopping_next_to_worker_does_not_deadlock():
    """로봇이 작업자가 이미 0.07 m 옆까지 왔을 때 선다 (검수 지적). 작업자 몸이 로봇 앞 긴급정지 띠 안이고
    로봇은 후진하지 않으므로, 작업자가 서기만 하면 둘 다 멈춘 채로 남는다. YIELD_PATIENCE_S 뒤 돌아선다."""
    spec = {**WORKER, 'spawn': {'x': 3.15, 'y': 4.0}, 'waypoints': [{'x': 3.15, 'y': 4.0}, {'x': 3.15, 'y': 0.8}]}

    def robot(t):          # 동쪽으로 0.5 m/s, 2.04 s 뒤 x 2.65(앞면 2.95)에서 선다
        moving = t < 2.04
        return (1.625 + 0.5 * min(t, 2.05), 1.5, 0.0, 0.5 if moving else 0.0)

    m = ObstacleMotion(spec, random.Random(1))
    log = _walk(robot, 10.0, spec=spec, motion=m)
    stop = next(i for i, (_, _, w) in enumerate(log) if w)
    assert _box_clearance(log[stop][1], robot(log[stop][0])) < 0.1          # 바로 옆에서 선다
    walk = next(i for i in range(stop, len(log)) if not log[i][2])
    assert log[walk][0] - log[stop][0] == pytest.approx(YIELD_PATIENCE_S, abs=DT + 1e-9) and m.turn_backs == 1
    assert max(xy[1] for _, xy, _ in log[walk:]) > log[stop][1][1] + 1.0    # 북쪽으로 떠났다
    assert min(_box_clearance(xy, robot(t)) for t, xy, _ in log) > 0.0


def test_rejects_bad_yield_config():
    with pytest.raises(ValueError):          # 몸 크기를 모른다
        ObstacleMotion({k: v for k, v in WORKER.items() if k != 'type'}, random.Random(0))
    with pytest.raises(ValueError):          # 목록이 아니라 글자 하나하나가 로봇 이름이 된다
        ObstacleMotion({**WORKER, 'yield_to_robots': 'amr_01'}, random.Random(0))
    with pytest.raises(ValueError):          # curve는 구간이 짧아 앞을 못 본다
        ObstacleMotion({**WORKER, 'pattern': 'curve'}, random.Random(0))


def test_rejects_bad_robot_size():
    for size in ([0.565], [0.565, 0.0], [-0.5, 0.5]):
        with pytest.raises(ValueError):
            ObstacleMotion({**WORKER, 'yield_robot_size': size}, random.Random(0))


def test_customer_yields_to_serving_robot_size():
    """식당 손님(customer, r 0.25)도 멈춘 로봇 앞에서 선다. 서빙 로봇(0.565 x 0.537 m)은 AMR보다 폭이 넓어
    옆으로 0.27 m 떨어진 선도 막는다 (AMR 크기로 보면 막히지 않는다)."""
    customer = {**WORKER, 'id': 'customer_cross', 'type': 'customer'}
    # 로봇(3, 1.5, 동쪽)의 오른쪽(동쪽) 변에서 옆으로: AMR 반길이 0.3 / 서빙 0.2825는 x 방향이라 북쪽을 보게 돌려 반폭이 x로 오게 한다
    robot = (3.0, 1.5, math.pi / 2, 0.0)
    line_x = 3.0 + 0.2685 + 0.25          # 서빙 로봇 옆 끝에서 손님 몸 반지름만큼 = 닿는 선
    spec = {**customer, 'spawn': {'x': line_x, 'y': 4.0},
            'waypoints': [{'x': line_x, 'y': 4.0}, {'x': line_x, 'y': 0.8}]}
    assert not any(w for _, _, w in _walk(lambda t: robot, 6.0, spec=spec, clock=False))
    serving = {**spec, 'yield_robot_size': [0.565, 0.537]}
    log = _walk(lambda t: robot, 6.0, spec=serving, clock=False)
    assert any(w for _, _, w in log)


# 식당 손님 파일 → 손님 수: 기본은 일과 손님 10명, 혼잡도 시연 1-1·1-2는 몰림 손님 10명을 더한 20명, 시연 각본(_demo)은
# peak와 같은 20명, 시연 3(_demo3)은 기본 10명 + 주문한 테이블 일행 12명. 모두 일과(routine)가 있다
RESTAURANT_GUESTS = {'dynamic_obstacles_restaurant_routine.yaml': 10, 'dynamic_obstacles_restaurant_routine_peak.yaml': 20,
                     'dynamic_obstacles_restaurant_routine_demo.yaml': 20,
                     'dynamic_obstacles_restaurant_routine_demo3.yaml': 22}


def _restaurant_guests(name):
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)['obstacles']


@pytest.mark.parametrize('name', sorted(RESTAURANT_GUESTS))
def test_restaurant_guests_have_routines_and_yield_to_serving_robots(name):
    specs = _restaurant_guests(name)
    assert len(specs) == RESTAURANT_GUESTS[name]
    for s in specs:
        assert ObstacleMotion(s, random.Random(0)).pattern == 'routine', s['id']      # 설정이 받아들여진다
        if not s['id'].startswith('party_'):                                          # 시연 3 일행은 음식을 받을 때까지
            assert len({st['name'] for st in s['steps']}) >= 2, s['id']               # 자리를 지킨다 (장면표 W3)
        else:                                                                           # 나머지는 한 자리에만 있지 않는다
            assert all(st.get('seated') for st in s['steps']), s['id']
        assert s['yield_to_robots'] == ['amr_01', 'amr_02', 'amr_03', 'amr_04', 'amr_05'], s['id']
        assert s['yield_robot_size'] == [0.565, 0.537], s['id']
        assert (s['yield_patience_s'], s['yield_progress_m']) == (3.0, 0.1), s['id']  # 멈춘 로봇 앞에서 3 s 기다리고 비켜 간다


def test_restaurant_has_no_scripted_walkers_or_standing_guests_left():
    # 예전 걷는 손님(통로 직선 왕복·곡선·무작위)과 서 있기만 하던 손님 파일은 지웠다. 식당 손님은 일과 손님뿐이고,
    # 직원(_staff.yaml, 칸막이 안 주방 왕복)만 straight로 남는다.
    # 장면 전용 파일(_avoid*.yaml: 돌발 손님 회피 장면 nav_avoidance_restaurant, #366)은 식당 손님이 아니라 그 장면에서만
    # 띄우는 대본 손님이라 세지 않는다
    config_dir = os.path.join(os.path.dirname(__file__), '..', 'config')
    files = sorted(n for n in os.listdir(config_dir) if n.startswith('dynamic_obstacles_restaurant')
                   and not n.startswith('dynamic_obstacles_restaurant_avoid'))
    assert files == sorted(RESTAURANT_GUESTS) + ['dynamic_obstacles_restaurant_staff.yaml']


def test_peak_guests_are_the_default_guests_plus_a_crowd_that_holds_the_west_aisle():
    # 몰림 파일 = 식당 기본 손님 10명(일과 그대로) + 몰림 손님 10명. 한 파일이라 20명 모두 혼잡도에 센다
    base, peak = (_restaurant_guests(n) for n in ('dynamic_obstacles_restaurant_routine.yaml',
                                                   'dynamic_obstacles_restaurant_routine_peak.yaml'))
    assert [g['id'] for g in peak[:10]] == [g['id'] for g in base]
    for b, p in zip(base, peak):
        assert [(s['name'], s['wait_s']) for s in b['steps']] == [(s['name'], s['wait_s']) for s in p['steps']]
    crowd = peak[10:]
    assert [g['id'] for g in crowd] == [f'crowd_{i:02d}' for i in range(1, 11)]
    zones = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config',
                         'congestion_zones_restaurant.yaml')
    with open(zones, encoding='utf-8') as f:
        zones = {z['id']: z for z in yaml.safe_load(f)['zones']}

    def inside(zone, p):
        x0, x1, y0, y1 = zones[zone]['area']
        return x0 <= p[0] <= x1 and y0 <= p[1] <= y1

    # 처음 자리에서 510 s 넘게 머문다: 0초(약 150 s [가정]) + 2차 측정 녹화 360 s 동안 몰림이 그대로다
    for g in crowd:
        first = g['steps'][0]
        assert first['path'] == [[g['spawn']['x'], g['spawn']['y']]] and first['wait_s'][0] >= 510.0, g['id']
        assert first['evade_dirs'], g['id']                                          # 로봇이 오면 비킬 곳이 있다
    start = [(g['spawn']['x'], g['spawn']['y']) for g in crowd]
    assert sum(inside('west_aisle', p) for p in start) == 4 > zones['west_aisle']['capacity']   # 혼잡도 1.0
    assert sum(inside('stall_east', p) for p in start) == 1                          # 1-1 켬 3호 비용 13.29 (1/3, 12구역)
    assert not any(inside('buffet_line', p) for p in start)
    # 1-2 우회 통로(aisle_1)는 비어 있다: 몰림 손님이 처음에 서지 않고, 기본 손님이 그 통로 쪽 자리에 앉지 않는다.
    # 전에는 crowd_07 + 앉은 손님 셋으로 3.3명(정원 3)이라 서쪽 통로와 우회로가 같이 막혔다 (#370 민지)
    assert not any(inside('aisle_1', p) for p in start)
    # 우회 통로 남쪽 입구 모퉁이(1-2 켬 로봇이 남쪽 통로에서 북쪽으로 꺾는 곳)에도 서지 않는다: 몰림 손님은 녹화 내내
    # 제자리라 여기 서면 로봇이 입구에 낀다 (1차 측정, #382 리뷰)
    assert min(math.dist(p, (-7.275, -5.6)) for p in start) > 1.2
    assert sum(inside('south_west', p) for p in start) == 3          # crowd_02·03·06: 구역 인원은 그대로
    assert not [(g['id'], s['name']) for g in base for s in g['steps'] if inside('aisle_1', s['path'][-1])]
    # 기본 손님은 처음에 서쪽 통로·매장 앞에 없다 (1-1 0초의 혼잡도는 몰림 손님이 정한다)
    assert not [g['id'] for g in base for z in ('west_aisle', 'stall_west', 'stall_east', 'buffet_line')
                if inside(z, (g['spawn']['x'], g['spawn']['y']))]


# 제자리에서 도는 로봇: 위치는 그대로인데 속력이 0과 0.1 m/s를 오간다 (식당 리허설에서 손님과 서로 기다림)
def _jittering(t):
    return (3.0, 1.5, 0.0, 0.1 if int(t * 2) % 2 else 0.0)


def test_default_patience_keeps_waiting_for_a_jittering_robot():
    log = _walk(_jittering, 12.0)
    stop = next(i for i, (_, _, waiting) in enumerate(log) if waiting)
    assert all(waiting for _, _, waiting in log[stop:])


def test_progress_patience_walks_again_when_the_robot_does_not_move():
    spec = {**WORKER, 'yield_patience_s': 3.0, 'yield_progress_m': 0.1}
    m = ObstacleMotion(spec, random.Random(1))
    log = _walk(_jittering, 12.0, spec=spec, motion=m)
    stop = next(i for i, (_, _, waiting) in enumerate(log) if waiting)
    walk = next(i for i in range(stop, len(log)) if not log[i][2])
    assert log[walk][0] - log[stop][0] == pytest.approx(3.0, abs=2 * DT)
    assert m.turn_backs >= 1
    assert max(xy[1] for _, xy, _ in log[walk:]) > log[stop][1][1] + 1.0    # 북쪽으로 떠났다


def test_progress_patience_restarts_when_the_robot_moves():
    spec = {**WORKER, 'yield_patience_s': 3.0, 'yield_progress_m': 0.1}

    def creeping(t):    # 2 s마다 0.15 m씩 동쪽으로 간다 (7.5 s까지 길은 계속 막고 있다)
        return (3.0 + 0.15 * int(t / 2.0), 1.5, 0.0, 0.0)

    m = ObstacleMotion(spec, random.Random(1))
    log = _walk(creeping, 7.5, spec=spec, motion=m)
    assert any(waiting for _, _, waiting in log)
    assert m.turn_backs == 0                   # 3 s 안에 0.1 m 넘게 움직여 타이머가 다시 시작된다


def test_rejects_bad_patience():
    for extra in ({'yield_patience_s': 0.0}, {'yield_progress_m': -0.1}):
        with pytest.raises(ValueError):
            ObstacleMotion({**WORKER, **extra}, random.Random(0))


# ---- keep_away_m: 로봇 근처면 손님이 선다 (움직이는 로봇 포함) ----

def _line(x0=0.0, x1=10.0, pattern='straight'):
    pts = [{'x': x0, 'y': 0.0}, {'x': x1, 'y': 0.0}]
    if pattern == 'curve':
        pts.insert(1, {'x': 0.5 * (x0 + x1), 'y': 0.5})
    return {'id': 'g', 'type': 'customer', 'pattern': pattern, 'speed_range_mps': [0.5, 0.5],
            'spawn': {'x': x0, 'y': 0.0}, 'waypoints': pts}


def test_keep_away_off_by_default_walks_into_robot():
    m = ObstacleMotion(_line(), random.Random(0))
    assert m.step((2.0, 0.0), {'amr_01': (2.5, 0.0, 0.0, 0.5)}, 0.0) != (0.0, 0.0)


@pytest.mark.parametrize('pattern', ['straight', 'curve'])
def test_keep_away_stops_before_robot_ahead_even_if_moving(pattern):
    # 출발점(0, 0)에서 +x로 걷는다. 마주 오는 로봇이 1.0 m 앞
    m = ObstacleMotion(_line(pattern=pattern), random.Random(0), keep_away_m=1.2)
    assert m.step((0.0, 0.0), {'amr_01': (1.0, 0.0, math.pi, 0.5)}, 0.0) == (0.0, 0.0) and m.keeping_away
    # 로봇이 반경 밖(2.0 m)이면 걷는다
    assert m.step((0.0, 0.0), {'amr_01': (2.0, 0.0, math.pi, 0.5)}, 0.1) != (0.0, 0.0) and not m.keeping_away


def test_keep_away_walks_when_robot_behind_is_parked_or_going_away():
    # 로봇이 등 뒤(걷는 방향 반대쪽)에 서 있거나 멀어지는 중이면 계속 걷는다
    m = ObstacleMotion(_line(), random.Random(0), keep_away_m=1.2)
    for robot in [(1.5, 0.0, 0.0, 0.0), (1.5, 0.0, math.pi, 0.5)]:
        vx, vy = m.step((2.0, 0.0), {'amr_01': robot}, 0.0)
        assert vx > 0 and vy == 0 and not m.keeping_away


def test_keep_away_steps_aside_for_robot_coming_from_behind():
    # 같은 쪽(+x)으로 오는 로봇이 등 뒤 0.5 m: 앞에서 걸으면 로봇이 손님 속도로 따라오므로 진행선 옆으로 비킨다
    from amr_gazebo.obstacle_motion import EVADE_SPEED
    m = ObstacleMotion(_line(), random.Random(0), keep_away_m=1.2)
    vx, vy = m.step((2.0, 0.1), {'amr_01': (1.5, 0.0, 0.0, 0.5)}, 0.0)
    assert vx == pytest.approx(0.0, abs=1e-9) and vy == pytest.approx(EVADE_SPEED)   # 손님이 왼쪽(+y)이라 왼쪽으로
    vx, vy = m.step((2.0, -0.1), {'amr_01': (1.5, 0.0, 0.0, 0.5)}, 0.1)
    assert vy == pytest.approx(-EVADE_SPEED)


def test_keep_away_steps_aside_for_robot_walking_alongside():
    # 로봇이 바로 옆(0.7 m)에서 같은 쪽으로 간다: 나란히 걷지 않고 옆으로 비킨다 (11/17 1-2 켬)
    m = ObstacleMotion(_line(), random.Random(0), keep_away_m=1.2)
    vx, vy = m.step((2.0, 0.0), {'amr_01': (2.0, -0.7, 0.0, 0.5)}, 0.0)
    assert vx == pytest.approx(0.0, abs=1e-9) and vy > 0


def test_keep_away_alongside_guest_gets_out_and_walks_on():
    # 나란히 가는 로봇(+x 0.5 m/s, y -0.6)에서 1.2 m 밖으로 비킨 뒤 원래 길로 간다
    m = ObstacleMotion(_line(x1=30.0), random.Random(0), keep_away_m=1.2)
    xy, t, robot = (2.0, 0.0), 0.0, [2.0, -0.6]
    for _ in range(int(10 / DT)):
        vx, vy = m.step(xy, {'amr_01': (robot[0], robot[1], 0.0, 0.5)}, t)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        robot[0] += 0.5 * DT
        t += DT
    assert math.dist(xy, robot) >= 1.2 - 0.6 * DT and xy[0] > 2.5


def test_keep_away_step_aside_is_capped_then_guest_lets_the_robot_pass():
    # 로봇이 등 뒤에서 손님 속도(0.5 m/s)보다 느리게 따라온다 (좁은 통로): 옆으로 MAKE_WAY_M까지만 가고 선다.
    # 전에는 로봇 1.2 m 밖으로 나갈 때까지 계속 옆으로 가서 통로 옆 테이블·벽 안으로 들어갔다 (#370 리뷰)
    from amr_gazebo.obstacle_motion import MAKE_WAY_M
    m = ObstacleMotion(_line(x1=30.0), random.Random(0), keep_away_m=1.2)
    xy, t, robot, side, stood = (2.0, 0.05), 0.0, [1.5, 0.0], 0.0, False
    for _ in range(int(12 / DT)):
        vx, vy = m.step(xy, {'amr_01': (robot[0], robot[1], 0.0, 0.3)}, t)
        stood = stood or (vx, vy) == (0.0, 0.0)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        side = max(side, abs(xy[1]))
        robot[0] += 0.3 * DT
        t += DT
    assert stood and side <= 0.05 + MAKE_WAY_M + 0.6 * DT
    assert robot[0] > xy[0] or xy[0] > 2.5          # 로봇이 지나갔거나, 지나간 뒤 손님이 다시 걷는다


def test_keep_away_step_aside_cap_survives_a_robot_that_pauses():
    # 따라오던 로봇이 잠깐 멈췄다 다시 가도(반경 안) 기준점이 그대로라 MAKE_WAY_M을 또 가지 않는다
    from amr_gazebo.obstacle_motion import MAKE_WAY_M
    m = ObstacleMotion(_line(x1=30.0), random.Random(0), keep_away_m=1.2)
    xy, t = (2.0, 0.05), 0.0
    for i in range(int(6 / DT)):
        speed = 0.0 if int(t) % 2 else 0.3            # 1 s마다 멈췄다 간다, 자리는 손님 바로 뒤 그대로
        vx, vy = m.step(xy, {'amr_01': (xy[0] - 0.5, 0.0, 0.0, speed)}, t)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        t += DT
        assert abs(xy[1]) <= 0.05 + MAKE_WAY_M + 0.6 * DT


def test_keep_away_stands_instead_of_stepping_aside_into_a_wall():
    # 비킬 쪽(+y)이 y 0.3부터 막혔다 (테이블): 거기까지만 비키고 선다. 반대쪽으로 로봇 진행선을 건너가지도 않는다
    def side_clear(a, b):
        return b[1] <= 0.3

    m = ObstacleMotion(_line(x1=30.0), random.Random(0), keep_away_m=1.2, side_clear=side_clear)
    xy, t = (2.0, 0.05), 0.0
    for _ in range(int(3 / DT)):
        vx, vy = m.step(xy, {'amr_01': (xy[0] - 0.5, 0.0, 0.0, 0.3)}, t)   # 등 뒤 0.5 m에서 계속 따라온다
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        t += DT
    assert 0.05 <= xy[1] <= 0.3 and (vx, vy) == (0.0, 0.0)
    # 로봇이 지나가 반경 밖으로 나가면 원래 길로 걷는다
    vx, vy = m.step(xy, {'amr_01': (xy[0] + 2.0, 0.0, 0.0, 0.3)}, t)
    assert vx > 0


def test_side_clear_on_the_restaurant_map_blocks_a_table_and_allows_an_aisle():
    # 노드가 쓰는 것과 같은 확인(GridMap.segment_clear, 몸 반지름 여유): 통로 가운데에서는 비킬 수 있고 테이블 옆에서는 못 비킨다
    from amr_gazebo.guest_routes import EVADE_CLEARANCE_M, GridMap
    from amr_gazebo.obstacle_motion import MAKE_WAY_LOOK_M
    maps = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'localization', 'amr_mapping', 'maps')
    grid = GridMap.load(os.path.join(maps, 'restaurant_gt.yaml'))
    aisle = (-7.275, -3.8)                               # 세로 통로 x -7.275 가운데, 양옆이 테이블 (1-2 우회 통로, 폭 1.61 m)
    assert grid.segment_clear(aisle, (aisle[0] + MAKE_WAY_LOOK_M, aisle[1]), EVADE_CLEARANCE_M)
    x = aisle[0]
    while grid.clear_at((x, aisle[1])) >= EVADE_CLEARANCE_M:      # 동쪽 테이블에 몸이 닿는 데까지
        x += 0.05
    assert 0.3 < x - aisle[0] < 0.8                      # 0.8 m를 다 가기 전에 막힌다: 지도 없이는 테이블 안으로 간다
    assert not grid.segment_clear((x - 0.05, aisle[1]), (x - 0.05 + MAKE_WAY_LOOK_M, aisle[1]), EVADE_CLEARANCE_M)


def test_keep_away_resumes_when_robot_leaves():
    m = ObstacleMotion(_line(), random.Random(0), keep_away_m=1.2)
    assert m.step((2.0, 0.0), {'amr_01': (2.8, 0.0, 0.0, 0.0)}, 0.0) == (0.0, 0.0)
    assert m.step((2.0, 0.0), {'amr_01': (2.8, 3.0, 0.0, 0.5)}, 1.0) != (0.0, 0.0)
    assert m.turn_backs == 0


def test_keep_away_turns_back_after_patience():
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    m = ObstacleMotion(_line(), random.Random(0), keep_away_m=1.2)
    parked = {'amr_01': (2.8, 0.0, 0.0, 0.0)}
    assert m.step((2.0, 0.0), parked, 0.0) == (0.0, 0.0)
    assert m.step((2.0, 0.0), parked, KEEP_AWAY_PATIENCE_S - 0.1) == (0.0, 0.0)
    vx, _ = m.step((2.0, 0.0), parked, KEEP_AWAY_PATIENCE_S + 0.1)
    assert m.turn_backs == 1 and vx < 0          # 온 쪽(로봇 반대쪽)으로 걷는다
    vx, _ = m.step((1.98, 0.0), parked, KEEP_AWAY_PATIENCE_S + 0.2)
    assert vx < 0 and not m.keeping_away


def test_keep_away_simulated_guest_never_enters_radius_of_parked_robot():
    # 길 한가운데 멈춘 로봇: 손님은 1.2 m 안으로 들어가지 않고 돌아서 왕복한다
    m = ObstacleMotion(_line(), random.Random(0), keep_away_m=1.2)
    robot = {'amr_01': (6.0, 0.0, 0.0, 0.0)}
    xy, t, closest = (0.0, 0.0), 0.0, 99.0
    for _ in range(int(60 / DT)):
        vx, vy = m.step(xy, robot, t)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        t += DT
        closest = min(closest, math.dist(xy, (6.0, 0.0)))
    assert closest >= 1.2 - 0.5 * DT and m.turn_backs >= 2


SERVING = (0.565, 0.537)     # 서빙 로봇 차체 (zone_pass 손님의 yield_robot_size)


def _aisle(seed):
    # zone_pass west_aisle 손님과 같은 설정 (experiments/zone_capacity/make_configs.py): 폭 1.15 m, 길이 6.6 m 세로 통로 안
    # 무작위, 서빙 로봇 차체, 멈춘 amr_01에 양보
    spec = {'id': 'g', 'type': 'customer', 'pattern': 'random', 'speed_range_mps': [0.4, 0.8],
            'spawn': {'x': 0.0, 'y': 3.0},
            'waypoints': [{'x': -0.575, 'y': 0.0}, {'x': 0.575, 'y': 0.0},
                          {'x': 0.575, 'y': 6.6}, {'x': -0.575, 'y': 6.6}],
            'yield_to_robots': ['amr_01'], 'yield_robot_size': list(SERVING), 'yield_patience_s': 3.0,
            'yield_progress_m': 0.1}
    return ObstacleMotion(spec, random.Random(seed), keep_away_m=1.2)


def _body_gap(guest, robot):
    """손님 중심에서 로봇 차체(서빙)까지 거리 [m]. 손님 몸 반지름 0.25보다 크면 안 닿는다."""
    x, y, yaw = robot[0], robot[1], robot[2]
    c, s_ = math.cos(-yaw), math.sin(-yaw)
    lx = c * (guest[0] - x) - s_ * (guest[1] - y)
    ly = s_ * (guest[0] - x) + c * (guest[1] - y)
    return segment_box_distance(lx, ly, lx, ly, SERVING[0] / 2, SERVING[1] / 2)


@pytest.mark.parametrize('seed', range(200))
def test_keep_away_random_turns_away_from_robot(seed):
    # 북쪽으로 걷던 손님 앞 1.0 m에 로봇이 거의 멈춰 있다. 돌아서면 로봇 쪽이 아닌 목표로 바로 걸어야 한다
    # (전에는 무작위 새 목표가 다시 로봇 너머면 0.05 s 만에 또 서서 손님이 120 s 넘게 그 자리에 있었다)
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    m = _aisle(seed)
    m._goal = (0.0, 6.0)
    robot = {'amr_01': (0.3, 4.0, -math.pi / 2, 0.01)}
    xy = (0.0, 3.0)
    assert m.step(xy, robot, 0.0) == (0.0, 0.0)
    t = KEEP_AWAY_PATIENCE_S + 0.1
    for _ in range(int(0.5 / DT)):          # 돌아선 뒤 0.5 s
        vx, vy = m.step(xy, robot, t)
        assert (vx, vy) != (0.0, 0.0) and not m.keeping_away
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
    assert m.turn_backs == 1
    assert math.dist(xy, (0.3, 4.0)) > math.dist((0.0, 3.0), (0.3, 4.0))   # 로봇에서 멀어졌다


@pytest.mark.parametrize('seed', range(20))
def test_keep_away_random_guest_does_not_freeze_in_aisle(seed):
    # 통로 가운데 거의 멈춘 로봇: 30 s 동안 돌아선 직후(0.5 s 안) 다시 서는 일이 없다
    m = _aisle(seed)
    robot = {'amr_01': (0.2, 3.3, math.pi / 2, 0.01)}
    xy, t = (0.0, 1.0), 0.0
    turned_at, restops = None, 0
    for _ in range(int(30 / DT)):
        before, keeping = m.turn_backs, m.keeping_away
        vx, vy = m.step(xy, robot, t)
        if m.turn_backs > before:
            turned_at = t
        elif m.keeping_away and not keeping and turned_at is not None and t - turned_at < 0.5:
            restops += 1
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
    assert restops == 0


CORNER_GUEST = (-0.545, 0.12)
CORNER_ROBOT = (0.125, 1.1, -1.47)


@pytest.mark.parametrize('robot_speed', [0.0, 0.2, 0.4])
@pytest.mark.parametrize('seed', range(50))
def test_keep_away_cornered_guest_slips_past_robot(seed, robot_speed):
    # 통로 끝 구석에 몰린 손님 앞 1.0 m로 로봇이 그 끝을 향해 와 거의 멈춤 (zone_pass 디버그 기록과 같은 배치).
    # 로봇 반대쪽은 0.1 m뿐이라 전에는 닿자마자 다시 로봇 쪽 목표를 골라 또 섰다. 이제 차체에 안 닿게 옆으로 지나간다.
    # robot_speed: 지나가기 시작한 뒤 로봇이 그 끝으로 계속 온다 (통로 끝 0.6 m 앞에서 선다)
    m = _aisle(seed)
    m._goal = (0.3, 5.0)
    rx, ry, yaw = CORNER_ROBOT
    xy, t, closest, escaped = CORNER_GUEST, 0.0, 99.0, False
    turned_at, restops = None, 0
    for _ in range(int(30 / DT)):
        moving = robot_speed > 0 and m._passing and ry > 0.6
        robot = {'amr_01': (rx, ry, yaw, robot_speed if moving else 0.01)}
        before, keeping = m.turn_backs, m.keeping_away
        vx, vy = m.step(xy, robot, t)
        if m.turn_backs > before:
            turned_at = t
        elif m.keeping_away and not keeping and turned_at is not None and t - turned_at < 0.5:
            restops += 1
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
        if moving:
            rx, ry = rx + robot_speed * DT * math.cos(yaw), ry + robot_speed * DT * math.sin(yaw)
        closest = min(closest, _body_gap(xy, (rx, ry, yaw)))
        escaped = escaped or (xy[1] > ry and math.dist(xy, (rx, ry)) > 1.2)
    assert restops == 0 and escaped
    # 서빙 차체까지가 손님 몸 반지름 0.25보다 멀다 (옆으로 지나가도 안 닿는다)
    assert closest > 0.25


def _start_passing(seed):
    """구석 배치에서 손님이 로봇 옆으로 지나가기 시작할 때까지 돌린다 → (손님, 위치, 시각, 로봇)."""
    m = _aisle(seed)
    m._goal = (0.3, 5.0)
    robot = {'amr_01': (*CORNER_ROBOT, 0.01)}
    xy, t = CORNER_GUEST, 0.0
    while not m._passing:
        vx, vy = m.step(xy, robot, t)
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
        assert t < 10.0
    return m, xy, t, robot


@pytest.mark.parametrize('seed', range(50))
def test_passing_ends_when_the_guest_turns_back_for_another_reason(seed):
    # 지나가는 중에 다른 손님에 막혀 돌아서면 지나가기를 끝낸다. 안 그러면 새 목표가 로봇 쪽이어도 keep_away_m을 안 봐
    # 움직이는 로봇에 걸어 들어갔다 (#371 지수·예연 리뷰: 200번 중 99번 서빙 차체에 닿음)
    m, xy, t, robot = _start_passing(seed)
    ahead = (xy[0] + 0.4 * (m.goal[0] - xy[0]) / math.dist(xy, m.goal),
             xy[1] + 0.4 * (m.goal[1] - xy[1]) / math.dist(xy, m.goal))
    while m.peer_turn_backs == 0:
        m.step(xy, robot, t, peers=[ahead])
        t += DT
        assert t < 20.0
    assert not m._passing
    # 이제 로봇 쪽 목표로는 다시 선다
    m._goal = (robot['amr_01'][0], robot['amr_01'][1])
    assert m.step(xy, robot, t) == (0.0, 0.0) and m.keeping_away


@pytest.mark.parametrize('seed', range(50))
def test_passing_guest_still_stops_for_a_second_robot_ahead(seed):
    # 지나가는 동안 빼는 것은 그때 가까웠던 로봇뿐이다. 앞 1.0 m에서 0.3 m/s로 오는 두 번째 로봇에는 선다
    m, xy, t, robot = _start_passing(seed)
    u = ((m.goal[0] - xy[0]) / math.dist(xy, m.goal), (m.goal[1] - xy[1]) / math.dist(xy, m.goal))
    other = (xy[0] + 1.0 * u[0], xy[1] + 1.0 * u[1])
    heading = math.atan2(-u[1], -u[0])
    stopped = False
    for _ in range(int(3 / DT)):
        robots = {**robot, 'amr_02': (*other, heading, 0.3)}
        vx, vy = m.step(xy, robots, t)
        stopped = stopped or (vx, vy) == (0.0, 0.0)
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
        other = (other[0] - 0.3 * DT * u[0], other[1] - 0.3 * DT * u[1])
        if stopped:
            break
    assert stopped and m.keeping_away


def test_guest_with_nowhere_to_go_stands_and_tries_again():
    # 영역이 로봇 바로 옆 작은 칸뿐이라 로봇에서 1.7 m 밖인 목표가 없다: 돌아서지 않고 그 자리에 서 있다가 다시 찾는다.
    # 전에는 영역 끝(제자리 0.15 m 안)을 목표로 해 다음 걸음에 무작위 목표로 바뀌어 바로 다시 섰다
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    spec = {'id': 'g', 'type': 'customer', 'pattern': 'random', 'speed_range_mps': [0.5, 0.5],
            'spawn': {'x': 0.0, 'y': 0.0},
            'waypoints': [{'x': -0.2, 'y': -0.2}, {'x': 0.2, 'y': -0.2}, {'x': 0.2, 'y': 0.2}, {'x': -0.2, 'y': 0.2}]}
    m = ObstacleMotion(spec, random.Random(0), keep_away_m=1.2)
    m._goal = (0.2, 0.0)
    robot = {'amr_01': (0.9, 0.0, math.pi, 0.0)}
    xy, t = (0.0, 0.0), 0.0
    for _ in range(int(3 * KEEP_AWAY_PATIENCE_S / DT)):
        assert m.step(xy, robot, t) == (0.0, 0.0)
        t += DT
    assert m.goal == (0.2, 0.0) and m.keeping_away and not m._passing
    assert m.turn_backs == 0          # 서 있기만 했다 (돌아선 것으로 세지 않아 노드가 "돌아선다"를 찍지 않는다)


def test_negative_keep_away_rejected():
    with pytest.raises(ValueError):
        ObstacleMotion(_line(), random.Random(0), keep_away_m=-1.0)


# ---- peers: 손님끼리 본다 (식당 시연, 손님이 한 점에 뭉치지 않게) ----

def _stand(gid, x, y, dirs=((0, 1), (0, -1), (1, 0), (-1, 0))):
    return {'id': gid, 'type': 'customer', 'pattern': 'stand', 'speed_range_mps': [0.02, 0.05],
            'spawn': {'x': x, 'y': y}, 'waypoints': [{'x': x - 0.2, 'y': y}, {'x': x + 0.2, 'y': y}],
            'evade_dirs': [list(d) for d in dirs]}


def test_peers_off_by_default_walks_into_guest():
    m = ObstacleMotion(_line(), random.Random(0))
    assert m.step((2.0, 0.0), {}, 0.0) != (0.0, 0.0)
    assert m.step((2.0, 0.0), {}, 0.0, peers=[]) != (0.0, 0.0)


def test_stops_for_guest_ahead_but_not_beside_or_behind():
    m = ObstacleMotion(_line(), random.Random(0))
    assert m.step((2.0, 0.0), {}, 0.0, peers=[(2.5, 0.1)]) == (0.0, 0.0) and m.peer_waiting
    m = ObstacleMotion(_line(), random.Random(0))
    assert m.step((2.0, 0.0), {}, 0.0, peers=[(2.5, 0.8)]) != (0.0, 0.0)     # 옆으로 0.8 m: 지나간다
    assert m.step((2.0, 0.0), {}, 0.0, peers=[(1.6, 0.0)]) != (0.0, 0.0)     # 등 뒤
    assert m.step((2.0, 0.0), {}, 0.0, peers=[(3.0, 0.0)]) != (0.0, 0.0)     # 1 m 앞: 아직 멀다


def test_walks_again_when_guest_ahead_leaves():
    m = ObstacleMotion(_line(), random.Random(0))
    assert m.step((2.0, 0.0), {}, 0.0, peers=[(2.5, 0.0)]) == (0.0, 0.0)
    vx, _ = m.step((2.0, 0.0), {}, 0.5, peers=[(2.5, 1.0)])
    assert vx > 0 and not m.peer_waiting and m.peer_turn_backs == 0


def test_turns_back_when_guest_ahead_stays():
    from amr_gazebo.obstacle_motion import PEER_PATIENCE_S
    m = ObstacleMotion(_line(), random.Random(0))
    still = [(2.5, 0.0)]
    assert m.step((2.0, 0.0), {}, 0.0, peers=still) == (0.0, 0.0)
    assert m.step((2.0, 0.0), {}, 0.5 * PEER_PATIENCE_S - 0.01, peers=still) == (0.0, 0.0)
    vx, _ = m.step((2.0, 0.0), {}, 1.5 * PEER_PATIENCE_S + 0.01, peers=still)
    assert m.peer_turn_backs == 1 and vx < 0


@pytest.mark.parametrize('seed', range(5))
def test_two_guests_walking_head_on_never_overlap(seed):
    # 같은 직선을 마주 보고 왕복하는 두 손님: 서로 보고 서거나 돌아서, 몸(반지름 0.25)이 겹치지 않는다
    rng = random.Random(seed)
    a = ObstacleMotion(_line(0.0, 6.0), random.Random(rng.random()))
    b = ObstacleMotion({**_line(6.0, 0.0), 'id': 'h'}, random.Random(rng.random()))
    pa, pb, t, closest = (0.0, 0.0), (6.0, 0.0), 0.0, 99.0
    for _ in range(int(60 / DT)):
        va = a.step(pa, {}, t, peers=[pb])
        vb = b.step(pb, {}, t, peers=[pa])
        pa = (pa[0] + va[0] * DT, pa[1] + va[1] * DT)
        pb = (pb[0] + vb[0] * DT, pb[1] + vb[1] * DT)
        t += DT
        closest = min(closest, math.dist(pa, pb))
    assert closest > 0.5 and a.peer_turn_backs + b.peer_turn_backs >= 2


def test_stand_evade_skips_spot_taken_by_another_guest():
    # 로봇이 +x로 다가온다. 위(+y)와 아래(-y)가 똑같이 진행선에서 멀다
    robot = {'amr_01': (-1.0, 0.0, 0.0, 0.5)}
    m = ObstacleMotion(_stand('g', 0.0, 0.0, dirs=((0, 1), (0, -1))), random.Random(0))
    vx, vy = m.step((0.0, 0.0), robot, 0.0, peers=[(0.0, 0.8)])     # 위 자리에 손님이 서 있다
    assert m.evading and m.claimed[1] < 0 and vy < 0
    m = ObstacleMotion(_stand('g', 0.0, 0.0, dirs=((0, 1), (0, -1))), random.Random(0))
    m.step((0.0, 0.0), robot, 0.0, peers=[(0.0, -0.8)])
    assert m.claimed[1] > 0


def test_stand_kiosk_queue_guests_evade_to_different_spots():
    # 키오스크 줄처럼 0.55 m 간격으로 앞뒤로 선 두 손님. 둘 다 같은 쪽이 가장 좋아도 겹치지 않게 비킨다
    robot = {'amr_01': (-1.2, -0.3, 0.0, 0.5)}
    a = ObstacleMotion(_stand('a', 0.0, 0.0), random.Random(0))
    b = ObstacleMotion(_stand('b', 0.0, -0.55), random.Random(1))
    a.step((0.0, 0.0), robot, 0.0, peers=[(0.0, -0.55)])
    b.step((0.0, -0.55), robot, 0.0, peers=[(0.0, 0.0), a.claimed])
    assert a.claimed and b.claimed and math.dist(a.claimed, b.claimed) >= 0.6


def test_stand_returning_home_waits_for_guest_in_the_way():
    m = ObstacleMotion(_stand('g', 0.0, 0.0), random.Random(0))
    m.step((0.0, 0.0), {'amr_01': (-1.0, 0.0, 0.0, 0.5)}, 0.0)
    assert m.evading
    far = {'amr_01': (-9.0, 0.0, 0.0, 0.5)}
    away = m.claimed
    assert m.step(away, far, 1.0) != (0.0, 0.0) and m.returning
    mid = (0.5 * away[0], 0.5 * away[1])
    assert m.step(away, far, 1.1, peers=[mid]) == (0.0, 0.0)
    # 오래 막히면 (둘 다 제자리로 가는 길) 그냥 간다
    assert m.step(away, far, 10.0, peers=[mid]) != (0.0, 0.0)


# ---- routine: 정해진 일과 (가서 머물기를 차례로, loop_from부터 되풀이) ----

def _routine(**kw):
    spec = {'id': 'r', 'type': 'customer', 'pattern': 'routine', 'speed_range_mps': [0.5, 0.5],
            'spawn': {'x': 0.0, 'y': 0.0},
            'steps': [{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [2.0, 2.0]},
                      {'name': 'water', 'path': [[2.0, 0.0], [2.0, 2.0]], 'wait_s': [1.0, 1.0],
                       'evade_dirs': [[1, 0], [-1, 0]]},
                      {'name': 'seat', 'path': [[2.0, 0.0], [0.0, 0.0]], 'wait_s': [3.0, 3.0]}],
            'loop_from': 1}
    spec.update(kw)
    return spec


def _run_routine(m, seconds, robots=None, xy=(0.0, 0.0)):
    t, names = 0.0, []
    for _ in range(int(seconds / DT)):
        vx, vy = m.step(xy, robots or {}, t)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        t += DT
        if not names or names[-1] != (m.step_name, m.dwelling):
            names.append((m.step_name, m.dwelling))
    return xy, names


def test_routine_walks_steps_in_order_and_loops():
    m = ObstacleMotion(_routine(), random.Random(0))
    _, names = _run_routine(m, 40.0)
    dwelt = [n for n, d in names if d]
    # seat(2 s) → water → seat → (loop_from 1) water → seat ...
    assert dwelt[:5] == ['seat', 'water', 'seat', 'water', 'seat']


def test_routine_stays_for_wait_s():
    m = ObstacleMotion(_routine(), random.Random(0))
    xy = (0.0, 0.0)
    assert m.step(xy, {}, 0.0) == (0.0, 0.0) and m.dwelling      # 첫 자리에 이미 있다
    assert m.step(xy, {}, 1.9) == (0.0, 0.0)
    vx, _ = m.step(xy, {}, 2.1)
    assert vx > 0 and not m.dwelling and m.step_name == 'water'


def test_routine_follows_path_points():
    m = ObstacleMotion(_routine(), random.Random(0))
    xy, _ = _run_routine(m, 2.1 + 2.0 / 0.5 + 0.5)               # 2 s 머문 뒤 (2, 0)까지 4 s 걷는다
    # 첫 경유점 (2, 0)을 꺾어 (2, 2) 쪽으로 걷는 중 (대각선으로 질러가지 않는다)
    assert abs(xy[0] - 2.0) < 0.15 and 0.0 < xy[1] < 1.0 and m.goal == (2.0, 2.0)


def test_routine_dwell_evades_robot_and_comes_back():
    m = ObstacleMotion(_routine(steps=[{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [100.0, 100.0],
                                        'evade_dirs': [[0, 1], [0, -1]]}], loop_from=0), random.Random(0))
    xy = (0.0, 0.0)
    assert m.step(xy, {}, 0.0) == (0.0, 0.0)
    coming = {'amr_01': (-1.0, 0.0, 0.0, 0.5)}
    vx, vy = m.step(xy, coming, 0.1)
    assert m.evading and abs(vy) > 0 and abs(vx) < 1e-9
    away = m.claimed
    far = {'amr_01': (-9.0, 0.0, 0.0, 0.5)}
    m.step(away, far, 0.2)
    assert m.returning and m.dwelling
    vx, vy = m.step(away, far, 0.3)
    assert math.hypot(vx, vy) > 0


def test_routine_seated_dwell_does_not_evade():
    # 의자에 앉은 손님(seated)은 로봇이 와도 일어나 비키지 않는다 (12/3 v3: 앉은 손님 = 가구, 로봇이 옆을 지난다)
    m = ObstacleMotion(_routine(steps=[{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [100.0, 100.0],
                                        'evade_dirs': [], 'seated': True}], loop_from=0), random.Random(0))
    xy = (0.0, 0.0)
    assert m.step(xy, {}, 0.0) == (0.0, 0.0)
    coming = {'amr_01': (-1.0, 0.0, 0.0, 0.5)}
    for k in range(1, 20):
        assert m.step(xy, coming, 0.1 * k) == (0.0, 0.0)
    assert not m.evading and m.evades == 0 and m.dwelling


def test_seated_guest_holds_its_seat_against_table_push():
    # 식탁 위판에 밀리는 앉은 손님 몸(12/5 0.5 m 의자: 평형 약 10 cm 뒤로)을 seat_hold가 의자 자리 1 cm 안에 둔다.
    # 자리는 seated 단계의 마지막 경유점이고, 앉아 있지 않으면 None (걷는 손님은 그대로 걷는다)
    from amr_gazebo.obstacle_motion import seat_hold
    m = ObstacleMotion(_routine(steps=[{'name': 'seat', 'path': [[1.0, 0.0], [0.0, 0.0]], 'wait_s': [5.0, 5.0],
                                        'evade_dirs': [], 'seated': True},
                                       {'name': 'go', 'path': [[2.0, 0.0]], 'wait_s': [1.0, 1.0],
                                        'evade_dirs': []}], loop_from=0), random.Random(0))
    assert m.step((2.0, 0.0), {}, 0.0) != (0.0, 0.0) and m.seat is None
    m.step((1.0, 0.0), {}, 0.1)
    assert m.step((0.0, 0.0), {}, 0.2) == (0.0, 0.0) and m.seat == (0.0, 0.0)
    xy, dt, push = [0.0, 0.0], 0.05, (-0.08, 0.0)     # 위판이 뒤(-x)로 미는 속도
    for _ in range(int(40 / dt)):
        vx, vy = seat_hold(tuple(xy), m.seat)
        xy[0] += (vx + push[0]) * dt
        xy[1] += (vy + push[1]) * dt
    assert math.hypot(*xy) < 0.025         # 밀기 0.08 m/s ÷ 이득 4/s = 2 cm (Gazebo 판에서 실제로 잰다)
    assert seat_hold((0.0, 0.001), (0.0, 0.0)) == (0.0, 0.0)          # 3 mm 안은 가만히
    assert math.hypot(*seat_hold((-1.0, 0.0), (0.0, 0.0))) == pytest.approx(0.3)   # 최고 0.3 m/s
    m.step((0.0, 0.0), {}, 5.3)
    assert not m.seated and m.seat is None


def test_routine_stops_for_robot_and_peer_while_walking():
    # 다 머물고 water로 걷기 시작한 뒤 (로봇이 1.5 m 안에 있으면 걷기 전에 먼저 비킨다)
    m = ObstacleMotion(_routine(), random.Random(0), keep_away_m=1.2)
    m.step((0.0, 0.0), {}, 0.0)
    assert m.step((0.0, 0.0), {}, 2.1) != (0.0, 0.0)
    assert m.step((0.1, 0.0), {'amr_01': (1.2, 0.0, math.pi, 0.0)}, 2.2) == (0.0, 0.0) and m.keeping_away
    m = ObstacleMotion(_routine(), random.Random(0))
    m.step((0.0, 0.0), {}, 0.0)
    assert m.step((0.0, 0.0), {}, 2.1) != (0.0, 0.0)
    assert m.step((0.1, 0.0), {}, 2.2, peers=[(0.6, 0.0)]) == (0.0, 0.0) and m.peer_waiting


def test_routine_turn_back_steps_to_previous_point():
    from amr_gazebo.obstacle_motion import PEER_PATIENCE_S
    m = ObstacleMotion(_routine(), random.Random(0))
    m.step((0.0, 0.0), {}, 0.0)
    m.step((0.0, 0.0), {}, 2.1)                                 # water 단계로 걷기 시작
    xy = (2.0, 0.05)                                            # 첫 경유점 (2, 0)에 닿았다
    m.step(xy, {}, 3.0)
    assert m.goal == (2.0, 2.0)
    still = [(2.0, 0.6)]
    assert m.step(xy, {}, 3.1, peers=still) == (0.0, 0.0)
    m.step(xy, {}, 3.1 + 1.5 * PEER_PATIENCE_S + 0.1, peers=still)
    assert m.peer_turn_backs == 1 and m.goal == (2.0, 0.0)


def _walking_routine(path):
    """첫 자리(0, 0)에서 path를 따라 걸어 마지막 경유점으로 가기 시작한 일과 손님 (keep_away_m 1.2).
    (손님, 위치, 시각). 위치는 끝에서 두 번째 경유점을 막 지난 자리다."""
    m = ObstacleMotion(_routine(steps=[{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [0.1, 0.1]},
                                       {'name': 'go', 'path': path, 'wait_s': [100.0, 100.0]}], loop_from=1),
                       random.Random(0), keep_away_m=1.2)
    xy, t = (0.0, 0.0), 0.0
    while not (m.step_name == 'go' and m._pi == len(path) - 1):
        vx, vy = m.step(xy, {}, t)
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
    return m, xy, t


def _walk_to(m, xy, t, robots, seconds):
    """seconds 동안 걷고 (위치, 시각, 돌아선 뒤 0.5 s 안에 다시 선 횟수)."""
    restops, last_turn, turns = 0, None, m.turn_backs
    for _ in range(int(seconds / DT)):
        r = robots(t) if callable(robots) else robots
        vx, vy = m.step(xy, r, t)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
        t += DT
        if m.turn_backs != turns:
            turns, last_turn = m.turn_backs, t
        elif m.keeping_away and last_turn is not None and t - last_turn < 0.5:
            restops, last_turn = restops + 1, None
    return xy, t, restops


def test_routine_retreat_from_robot_does_not_stop_again():
    # 11/30 1-2 켬 seed 101 (routine_10): 경유점을 막 지나 로봇과 마주 서면, 직전 경유점이 0.15 m 안이라 돌아서기가
    # 바로 끝나 다시 로봇 쪽으로 서기를 5 s마다 되풀이했다 (18번 중 17번, 로봇 70 s 정지)
    from amr_gazebo.obstacle_motion import KEEP_AWAY_CLEAR_M, KEEP_AWAY_PATIENCE_S
    m, xy, t = _walking_routine([[2.0, 0.0], [4.0, 0.0], [6.0, 0.0]])
    assert math.dist(xy, (4.0, 0.0)) < 0.2
    robot = {'amr_01': (xy[0] + 0.88, 0.0, math.pi, 0.0)}        # 손님 앞 0.88 m에 선 로봇
    xy, t, restops = _walk_to(m, xy, t, robot, KEEP_AWAY_PATIENCE_S + 10.0)
    assert m.turn_backs == 1 and restops == 0
    assert math.dist(xy, robot['amr_01'][:2]) >= 1.2 + KEEP_AWAY_CLEAR_M - 0.05
    # 로봇이 그대로면 다시 걸어가 또 서지 않고 물러난 자리에서 기다린다
    xy2, t, _ = _walk_to(m, xy, t, robot, 10.0)
    assert math.dist(xy, xy2) < 0.05 and m.turn_backs == 1


def test_routine_resumes_after_robot_passes():
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    m, xy, t = _walking_routine([[2.0, 0.0], [4.0, 0.0], [6.0, 0.0]])
    t_pass, x0 = t + KEEP_AWAY_PATIENCE_S + 10.0, xy[0] + 0.88

    def robot(tt):                                               # 서 있다가 손님 옆(서쪽)으로 지나가 멀어진다
        if tt < t_pass:
            return {'amr_01': (x0, 0.0, math.pi, 0.0)}
        return {'amr_01': (x0 - 0.4 * (tt - t_pass), 0.6, math.pi, 0.4)}
    xy, t, _ = _walk_to(m, xy, t, robot, 60.0)
    assert m.dwelling and m.step_name == 'go' and math.dist(xy, (6.0, 0.0)) < 0.2


def test_routine_resumes_when_robot_shuttles_far_down_the_long_leg():
    # 12/11 정원 실험 rndw01·02: 걷는 손님이 통로 북쪽 끝에서 로봇에게 물러난 뒤, 다시 갈 길(통로 8 m)을 로봇이 계속
    # 왕복해 늘 1.2 m 안이라 실행 끝까지(300 s 넘게) 서 있었다. 다시 갈 길은 앞 RESUME_AHEAD_M만 본다
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    m, xy, t = _walking_routine([[2.0, 0.0], [4.0, 0.0], [4.0, -10.0]])
    robot = {'amr_01': (4.0, xy[1] - 0.88, math.pi / 2, 0.0)}    # 긴 구간 들머리, 손님 앞 0.88 m에 선 로봇
    xy, t, _ = _walk_to(m, xy, t, robot, KEEP_AWAY_PATIENCE_S + 10.0)
    assert m.turn_backs == 1
    spot, t0 = xy, t

    def shuttle(tt):                                              # 길 옆 0.3 m로 y -4 ~ -9를 0.4 m/s로 왕복한다
        k = (0.4 * (tt - t0)) % 10.0
        y = -4.0 - (k if k < 5.0 else 10.0 - k)
        return {'amr_01': (4.3, y, -math.pi / 2 if k < 5.0 else math.pi / 2, 0.4)}
    xy, t, _ = _walk_to(m, xy, t, shuttle, 20.0)
    assert math.dist(xy, spot) > 1.0                              # 물러난 자리에 서 있지 않고 다시 걷는다


def test_routine_still_waits_for_robot_parked_just_ahead_on_the_way_back():
    # 로봇이 다시 갈 길 바로 앞(3 m 안)에 서 있으면 지금처럼 물러난 자리에서 기다린다
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    m, xy, t = _walking_routine([[2.0, 0.0], [4.0, 0.0], [4.0, -10.0]])
    robot = {'amr_01': (4.0, xy[1] - 0.88, math.pi / 2, 0.0)}
    xy, t, _ = _walk_to(m, xy, t, robot, KEEP_AWAY_PATIENCE_S + 10.0)
    xy2, t, _ = _walk_to(m, xy, t, robot, 20.0)
    assert math.dist(xy, xy2) < 0.05 and m.turn_backs == 1


def test_path_head_cuts_polyline_at_length():
    from amr_gazebo.obstacle_motion import _path_head
    assert _path_head([(0.0, 0.0), (2.0, 0.0), (2.0, -10.0)], 3.0) == [(0.0, 0.0), (2.0, 0.0), (2.0, -1.0)]
    assert _path_head([(0.0, 0.0), (1.0, 0.0)], 3.0) == [(0.0, 0.0), (1.0, 0.0)]


def test_routine_retreat_stops_short_on_long_leg():
    # 경유점 사이가 길어도(식당 경로는 8 m 구간이 있다) 끝까지 되돌아가지 않고 로봇에서 1.7 m 밖에서 선다
    from amr_gazebo.obstacle_motion import KEEP_AWAY_CLEAR_M, KEEP_AWAY_PATIENCE_S
    m, xy, t = _walking_routine([[-8.0, 0.0], [4.0, 0.0], [6.0, 0.0]])
    robot = {'amr_01': (xy[0] + 0.88, 0.0, math.pi, 0.0)}
    xy, t, _ = _walk_to(m, xy, t, robot, KEEP_AWAY_PATIENCE_S + 15.0)
    assert 1.2 + KEEP_AWAY_CLEAR_M - 0.05 <= math.dist(xy, robot['amr_01'][:2]) < 1.2 + KEEP_AWAY_CLEAR_M + 0.3


def test_rejects_bad_routine():
    for bad in ({'steps': []}, {'loop_from': 3},
                {'steps': [{'name': 'a', 'path': [], 'wait_s': [1, 2]}]},
                {'steps': [{'name': 'a', 'path': [[0, 0]], 'wait_s': [3, 1]}]}):
        with pytest.raises(ValueError):
            ObstacleMotion(_routine(**bad), random.Random(0))


@pytest.mark.parametrize('spec_name, out_name', [
    ('guest_routines_restaurant.yaml', 'dynamic_obstacles_restaurant_routine.yaml'),
    ('guest_routines_restaurant_peak.yaml', 'dynamic_obstacles_restaurant_routine_peak.yaml'),
    ('guest_routines_restaurant_demo.yaml', 'dynamic_obstacles_restaurant_routine_demo.yaml'),
    ('guest_routines_restaurant_demo3.yaml', 'dynamic_obstacles_restaurant_routine_demo3.yaml')])
def test_restaurant_routine_files_are_up_to_date_and_valid(spec_name, out_name):
    # 생성 파일이 설정·지도와 맞는지 (설정을 고치고 다시 안 만든 것을 잡는다), 경유점 사이가 몸 여유를 지키는지
    from amr_gazebo.guest_routes import GridMap, build_obstacles, load_spec
    here = os.path.dirname(__file__)
    spec = load_spec(os.path.join(here, '..', 'config', spec_name))
    grid = GridMap.load(os.path.join(here, '..', '..', '..', 'localization', 'amr_mapping', 'maps',
                                     'restaurant_gt.yaml'))
    with open(os.path.join(here, '..', 'config', out_name), encoding='utf-8') as f:
        generated = yaml.safe_load(f)['obstacles']
    want = build_obstacles(spec, grid)
    assert [o['id'] for o in generated] == [o['id'] for o in want]
    for g, w in zip(generated, want):
        assert g['steps'] == w['steps'] and g['spawn'] == w['spawn'], g['id']
        assert ObstacleMotion(g, random.Random(0)).pattern == 'routine'
        # 의자 위 자리(seated 단계의 마지막 점)로 들어가고 나오는 한 걸음은 칠한 의자 칸이라 몸 여유 검사에서 뺀다
        prev = (g['spawn']['x'], g['spawn']['y'])
        on_seat = any(st.get('seated') and st['path'][-1] == [g['spawn']['x'], g['spawn']['y']]
                      for st in g['steps'])
        for st in g['steps']:
            last = len(st['path']) - 1
            for i, p in enumerate(st['path']):
                hop = (i == 0 and on_seat) or (i == last and st.get('seated'))
                assert hop or grid.segment_clear(prev, tuple(p), 0.3), (g['id'], st['name'], prev, p)
                prev = tuple(p)
            on_seat = bool(st.get('seated'))


# ---- start_trigger: 로봇이 다가오면 걷기 시작 / once: 한 번만 걷고 선다 ----

TRIGGER = {'robot': 'amr_01', 'x': 5.0, 'y': 0.0, 'within_m': 2.0}


def test_trigger_stands_until_robot_enters_then_keeps_walking():
    m = ObstacleMotion({**_line(), 'start_trigger': TRIGGER}, random.Random(0))
    assert m.step((0.0, 0.0), {}, 0.0) == (0.0, 0.0) and not m.started            # 로봇 GT가 아직 없다
    assert m.step((0.0, 0.0), {'amr_01': (7.1, 0.0, math.pi, 0.5)}, 0.1) == (0.0, 0.0)   # 2.1 m: 밖
    assert m.step((0.0, 0.0), {'amr_01': (6.9, 0.0, math.pi, 0.5)}, 0.2)[0] > 0 and m.started
    # 한번 걷기 시작하면 로봇이 멀어지거나 GT가 끊겨도 계속 걷는다
    assert m.step((0.1, 0.0), {'amr_01': (20.0, 0.0, math.pi, 0.5)}, 0.3)[0] > 0
    assert m.step((0.2, 0.0), {}, 0.4)[0] > 0


def test_trigger_ignores_other_robots():
    m = ObstacleMotion({**_line(), 'start_trigger': TRIGGER}, random.Random(0))
    assert m.step((0.0, 0.0), {'amr_02': (5.0, 0.0, 0.0, 0.5)}, 0.0) == (0.0, 0.0) and not m.started


@pytest.mark.parametrize('pattern', ['straight', 'curve'])
def test_once_stops_at_the_end(pattern):
    m = ObstacleMotion({**_line(x1=3.0, pattern=pattern), 'once': True}, random.Random(0))
    xy = (0.0, 0.0)
    for _ in range(int(30 / DT)):
        vx, vy = m.step(xy)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
    assert m.finished and math.dist(xy, (3.0, 0.0)) < 0.15 + 0.5 * DT
    assert m.step(xy) == (0.0, 0.0)


def test_once_after_turn_back_stops_at_the_start():
    # 멈춘 로봇이 길을 막아 돌아서면 처음 점에서 선다 (다시 로봇 쪽으로 가지 않는다)
    spec = {**_line(), 'once': True, 'yield_to_robots': ['amr_01'], 'yield_patience_s': 1.0}
    m = ObstacleMotion(spec, random.Random(0))
    parked = {'amr_01': (3.0, 0.0, 0.0, 0.0)}
    xy, t = (0.0, 0.0), 0.0
    for _ in range(int(40 / DT)):
        vx, vy = m.step(xy, parked, t)
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
    assert m.turn_backs == 1 and m.finished and math.dist(xy, (0.0, 0.0)) < 0.15 + 0.5 * DT


def test_without_once_still_shuttles():
    m = ObstacleMotion(_line(x1=3.0), random.Random(0))
    xy = (0.0, 0.0)
    for _ in range(int(9 / DT)):           # 3 m / 0.5 m/s = 6 s 뒤 되돌아온다
        vx, vy = m.step(xy)
        xy = (xy[0] + vx * DT, xy[1] + vy * DT)
    assert not m.finished and xy[0] < 2.0


@pytest.mark.parametrize('bad', [
    {'robot': 'amr_01', 'x': 0.0, 'y': 0.0},                                  # within_m 없음
    {'robot': 'amr_01', 'x': 0.0, 'y': 0.0, 'within_m': 0.0},
    {'robot': '', 'x': 0.0, 'y': 0.0, 'within_m': 1.0},
    {'robot': 'amr_01', 'x': 0.0, 'y': 0.0, 'within_m': 1.0, 'delay_s': 2.0},  # 모르는 키
    'amr_01',
])
def test_rejects_bad_trigger(bad):
    with pytest.raises(ValueError):
        ObstacleMotion({**_line(), 'start_trigger': bad}, random.Random(0))


@pytest.mark.parametrize('spec', [
    {**_line(), 'once': 'yes'},
    {'id': 'g', 'type': 'customer', 'pattern': 'random', 'speed_range_mps': [0.5, 0.5], 'once': True,
     'spawn': {'x': 0.0, 'y': 0.0}, 'waypoints': [{'x': 0.0, 'y': 0.0}, {'x': 2.0, 'y': 2.0}]},
    {**_stand('s', 0.0, 0.0), 'once': True},       # straight·curve만 (stand·routine은 받아 놓고 무시하지 않게 거부)
    {**_routine(), 'once': True},
])
def test_rejects_bad_once(spec):
    with pytest.raises(ValueError):
        ObstacleMotion(spec, random.Random(0))


@pytest.mark.parametrize('spec', [
    {**_stand('s', 0.0, 0.0), 'start_trigger': {**TRIGGER, 'x': 0.0}},
    {**_routine(), 'start_trigger': {**TRIGGER, 'x': 0.0}},
], ids=['stand', 'routine'])
def test_trigger_holds_stand_and_routine_too(spec):
    # 출발 신호는 stand·routine 분기보다 먼저 본다 (뒤에 두면 그 패턴은 신호 전에도 걷는다)
    m = ObstacleMotion(spec, random.Random(0))
    xy = (-1.0, 0.0)
    assert m.step(xy, {'amr_01': (3.0, 0.0, math.pi, 0.5)}, 0.0) == (0.0, 0.0)       # 신호 점에서 3 m: 밖
    assert not m.started and not m.dwelling and m.evades == 0
    assert m.step(xy, {'amr_01': (1.5, 0.0, math.pi, 0.5)}, 0.1)[0] > 0 and m.started


# ---- yield_on: 로봇에 길을 내주는지 (12/3 v3 운용 손님 섞기) ----

def _parked_in_front(spec_kw, hear_at=None, seconds=40.0):
    """+x로 걷는 손님 앞 1.0 m에 로봇이 계속 서 있다. 손님이 처음 돌아서 걷기 시작한 시각 (없으면 None)."""
    m = ObstacleMotion({**_line(), **spec_kw}, random.Random(0), keep_away_m=1.2)
    parked = {'amr_01': (3.0, 0.0, math.pi, 0.0)}
    xy, t = (2.0, 0.0), 0.0
    while t < seconds:
        if hear_at is not None and abs(t - hear_at) < DT / 2:
            m.hear(t)
        vx, _ = m.step(xy, parked, t)
        if vx < 0:
            return m, t
        assert vx <= 0                                   # 로봇 쪽으로 걸어 들어가지는 않는다
        t += DT
    return m, None


def test_yield_on_patience_is_the_default_behavior():
    from amr_gazebo.obstacle_motion import KEEP_AWAY_PATIENCE_S
    m, turned = _parked_in_front({})
    assert m.yield_on == 'patience' and turned == pytest.approx(KEEP_AWAY_PATIENCE_S, abs=DT + 1e-9)


def test_yield_on_never_stands_until_stubborn_s():
    m, turned = _parked_in_front({'yield_on': 'never'})
    assert turned is None and m.keeping_away
    _, turned = _parked_in_front({'yield_on': 'never', 'stubborn_s': 30.0})
    assert turned == pytest.approx(30.0, abs=DT + 1e-9)


def test_yield_on_announce_turns_only_after_hearing():
    from amr_gazebo.obstacle_motion import ANNOUNCE_HEED_S
    _, turned = _parked_in_front({'yield_on': 'announce'})
    assert turned is None
    m, turned = _parked_in_front({'yield_on': 'announce'}, hear_at=12.0)
    assert turned == pytest.approx(12.0, abs=DT + 1e-9) and m.heard == 1
    # 들은 지 ANNOUNCE_HEED_S가 지나 다시 막히면 또 안 비킨다
    assert m._heeds(12.0 + ANNOUNCE_HEED_S + 0.1, None) is False


def test_yield_on_never_does_not_step_aside_for_a_moving_robot():
    m = ObstacleMotion({**_line(), 'yield_on': 'never'}, random.Random(0), keep_away_m=1.2)
    # 등 뒤에서 오는 로봇: patience 손님은 옆으로 비키지만(test_keep_away_steps_aside_for_robot_coming_from_behind)
    # never 손님은 자기 길을 그대로 걷는다
    vx, vy = m.step((2.0, 0.1), {'amr_01': (1.5, 0.0, 0.0, 0.5)}, 0.0)
    assert vx == pytest.approx(0.5, abs=1e-3) and abs(vy) < 0.01


def test_yield_on_dwelling_guest_holds_until_heard():
    steps = [{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [100.0, 100.0], 'evade_dirs': [[0, 1], [0, -1]]}]
    m = ObstacleMotion(_routine(steps=steps, loop_from=0, yield_on='announce'), random.Random(0))
    xy, coming = (0.0, 0.0), {'amr_01': (-1.0, 0.0, 0.0, 0.0)}
    assert m.step(xy, {}, 0.0) == (0.0, 0.0)
    for k in range(1, 50):
        assert m.step(xy, coming, 0.1 * k) == (0.0, 0.0)
    assert not m.evading and m.evades == 0
    m.hear(5.0)
    m.step(xy, coming, 5.0)
    assert m.evading and m.evades == 1


def test_yield_on_rejects_bad_values():
    with pytest.raises(ValueError):
        ObstacleMotion({**_line(), 'yield_on': 'sometimes'}, random.Random(0))
    with pytest.raises(ValueError):
        ObstacleMotion({**_line(), 'yield_on': 'never', 'stubborn_s': 0}, random.Random(0))


def test_parse_yield_overrides():
    from amr_gazebo.obstacle_motion import parse_yield_overrides
    assert parse_yield_overrides('') == {}
    assert parse_yield_overrides(' routine_03=announce, routine_07=never:120 ') == {
        'routine_03': {'yield_on': 'announce'}, 'routine_07': {'yield_on': 'never', 'stubborn_s': 120.0}}
    for bad in ('routine_03', 'routine_03=maybe', '=never'):
        with pytest.raises(ValueError):
            parse_yield_overrides(bad)


def test_yield_on_announce_guest_stops_on_the_way_home_when_a_robot_comes_back():
    # 알림 듣고 비켰다가 제자리로 돌아가는 길, 들은 지 오래라 다시 안 비키는 때에도 로봇 쪽으로 걷지 않고 선다 (12/3 새 눈 검토)
    steps = [{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [100.0, 100.0], 'evade_dirs': [[0, 1], [0, -1]]}]
    m = ObstacleMotion(_routine(steps=steps, loop_from=0, yield_on='announce'), random.Random(0))
    xy = (0.0, 0.0)
    m.step(xy, {}, 0.0)
    m.hear(1.0)
    m.step(xy, {'amr_01': (-1.0, 0.0, 0.0, 0.5)}, 1.0)
    assert m.evading
    away = m.claimed
    m.step(away, {'amr_01': (-9.0, 0.0, 0.0, 0.5)}, 2.0)
    assert m.returning
    assert m.step(away, {'amr_01': (-1.0, 0.0, 0.0, 0.5)}, 30.0) == (0.0, 0.0)


def test_yield_on_never_stand_guest_stops_instead_of_walking_on():
    spec = {'id': 's', 'type': 'customer', 'pattern': 'stand', 'speed_range_mps': [0.5, 0.5],
            'spawn': {'x': 0.0, 'y': 0.0}, 'waypoints': [{'x': 0.0, 'y': 0.0}, {'x': 0.5, 'y': 0.0}],
            'yield_on': 'never'}
    m = ObstacleMotion(spec, random.Random(0))
    assert m.step((0.0, 0.0), {'amr_01': (0.8, 0.0, math.pi, 0.0)}, 0.0) == (0.0, 0.0)
    assert m.evades == 0


def test_yield_on_stubborn_clock_survives_a_short_blink():
    steps = [{'name': 'seat', 'path': [[0.0, 0.0]], 'wait_s': [100.0, 100.0], 'evade_dirs': [[0, 1], [0, -1]]}]
    m = ObstacleMotion(_routine(steps=steps, loop_from=0, yield_on='never', stubborn_s=10.0), random.Random(0))
    xy, coming, gone = (0.0, 0.0), {'amr_01': (-1.0, 0.0, 0.0, 0.0)}, {'amr_01': (-9.0, 0.0, 0.0, 0.0)}
    m.step(xy, {}, 0.0)
    for k in range(1, 60):
        m.step(xy, gone if 50 <= k < 60 else coming, 0.1 * k)     # 5~6 s에 1 s 안 보임
    assert not m.evading
    m.step(xy, coming, 10.2)
    assert m.evading                                                # 처음 본 0.1 s부터 10 s


def test_demo3_guests_keep_off_robot_stops_and_start_seated():
    # 12/5 총괄: 시연 3 손님 길(경유점 사이 선분)은 로봇 정차 자리에서 0.6 m 넘게 떨어져 지나고(영상·교착),
    # 판 시작에 앉아 있는 손님은 다가갈 점까지 나갔다 오지 않는다 (stay_seated)
    from amr_gazebo.guest_routes import _seg_point_dist
    here = os.path.dirname(__file__)
    with open(os.path.join(here, '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config', 'stations_restaurant.yaml'),
              encoding='utf-8') as f:
        stops = [(v[0], v[1]) for v in yaml.safe_load(f)['stations'].values()]
    with open(os.path.join(here, '..', 'config', 'dynamic_obstacles_restaurant_routine_demo3.yaml'), encoding='utf-8') as f:
        guests = yaml.safe_load(f)['obstacles']
    for g in guests:
        prev = (g['spawn']['x'], g['spawn']['y'])
        first = g['steps'][0]
        if first.get('seated') and first['path'][-1] == list(prev):
            assert first['path'] == [list(prev)], g['id']
        for st in g['steps']:
            for p in st['path']:
                p = tuple(p)
                if p != prev:
                    near = min(_seg_point_dist(prev, p, s) for s in stops)
                    assert near >= 0.6 - 1e-9, (g['id'], st['name'], prev, p, round(near, 2))
                prev = p


# ---------------------------------------------------------------- clear_way: 멈춘 로봇의 길을 비켜 준다 (plans)
SERVING = [0.565, 0.537]


def _clear_need():
    from amr_gazebo.obstacle_motion import CLEAR_GUEST_BAND_M, CLEAR_MARGIN_M
    return 0.5 * SERVING[1] + CLEAR_GUEST_BAND_M + CLEAR_MARGIN_M


def _plan_dist(plan, robot_xy, p, length=3.0):
    from amr_gazebo.obstacle_motion import _plan_ahead, _polyline_distance
    return _polyline_distance(_plan_ahead(plan, robot_xy, length), p)


def _standing_guest(at, **kw):
    """at에 오래 머무는 일과 손님 (무작위 장면의 서 있는 손님과 같은 꼴, 서빙 로봇 크기)."""
    spec = _routine(spawn={'x': at[0], 'y': at[1]}, yield_robot_size=SERVING, yield_patience_s=3.0,
                    yield_progress_m=0.1, yield_to_robots=['amr_01'],
                    steps=[{'name': 'seat', 'path': [list(at)], 'wait_s': [1000.0, 1000.0],
                            'evade_dirs': [[1, 0], [0, 1], [0, -1], [1, 1], [1, -1]]}], loop_from=0)
    spec.update(kw)
    return ObstacleMotion(spec, random.Random(0), keep_away_m=1.2)


def _run_plans(m, xy, t, robots, plans, seconds):
    for _ in range(int(seconds / DT)):
        r = robots(t) if callable(robots) else robots
        p = plans(t) if callable(plans) else plans
        vx, vy = m.step(xy, r, t, (), p)
        xy, t = (xy[0] + vx * DT, xy[1] + vy * DT), t + DT
    return xy, t


# 12/11 MPPI 판 rndw01: 남쪽으로 가던 로봇이 통로 입구 앞 (-0.64, -3.34)에서 섰고, 서 있던 손님이 그 입구 (-1.41, -3.32)에
# 비켜 서 있어 남은 폭 0.64 m < MPPI가 쓰는 0.74 m. 판 끝까지 둘 다 그대로였다
MOUTH_ROBOT = (-0.64, -3.34, -math.pi / 2, 0.0)
# 그때 로봇 전역 경로 (rosbag /amr_01/plan, t 73~196 s 같은 경로): 손님 중심에서 0.53 m
MOUTH_PLAN = [(-0.65, -3.3), (-0.79, -3.37), (-0.89, -3.48), (-0.96, -3.61), (-1.02, -3.75), (-1.06, -3.89),
              (-1.11, -4.03), (-1.16, -4.18), (-1.2, -4.48), (-1.2, -5.5)]


HOME_RND01 = (-1.41, -2.52)              # 그 손님이 원래 서 있던 자리 (무작위 장면 rndw01 guest_3)
WHOLE_PLAN = [(-0.8, 0.0), (-0.7, -2.0)] + MOUTH_PLAN


def _coming_south(tt):
    """북쪽에서 0.5 m/s로 내려와 6.6 s에 통로 입구 앞에서 서는 로봇 (그 판 2번째 통과)."""
    if tt < 6.6:
        k = tt / 6.6
        return {'amr_01': (-0.8 + 0.15 * k, -3.3 * k, -math.pi / 2, 0.5)}
    return {'amr_01': MOUTH_ROBOT}


def test_clear_way_off_reproduces_the_guest_parked_in_the_aisle_mouth():
    m = _standing_guest(HOME_RND01)
    xy, t = _run_plans(m, HOME_RND01, 0.0, _coming_south, {}, 40.0)
    assert _plan_dist(MOUTH_PLAN, MOUTH_ROBOT[:2], xy) < _clear_need()            # 로봇 길 위에 비켜 서서 그대로


def test_clear_way_standing_guest_leaves_the_aisle_mouth_then_goes_home():
    m = _standing_guest(HOME_RND01)
    plans = {'amr_01': WHOLE_PLAN}
    xy, t = _run_plans(m, HOME_RND01, 0.0, _coming_south, plans, 9.0)
    assert m.clears == 0                                                          # 로봇이 선 지 3 s 전에는 안 비킨다
    xy, t = _run_plans(m, xy, t, _coming_south, plans, 10.0)
    assert m.clears == 1
    assert _plan_dist(MOUTH_PLAN, MOUTH_ROBOT[:2], xy, 6.0) >= _clear_need()        # 로봇 길에서 벗어났다
    assert math.dist(xy, MOUTH_ROBOT[:2]) > 0.7                                   # 로봇에 붙지 않았다

    def leaving(tt):                                                              # 로봇이 경로대로 남쪽으로 빠진다
        return {'amr_01': (-1.0, max(-5.5, -3.34 - 0.5 * (tt - t)), -math.pi / 2, 0.5)}
    xy, t = _run_plans(m, xy, t, leaving, plans, 15.0)
    assert math.dist(xy, HOME_RND01) < 0.1 and m.dwelling                         # 원래 자리로 돌아와 머문다


def test_clear_way_walking_guest_steps_off_the_robot_path_instead_of_creeping_back():
    # 12/11 DWB 판 rndw01 4번째 통과: 마주친 손님이 로봇 반경 밖까지만 조금씩 물러나다 뒤가 막혀 서로 90 s 기다렸다
    m, xy, t = _walking_routine([[2.0, 0.0], [4.0, 0.0], [4.0, -10.0]])
    xy, t = _run_plans(m, xy, t, {}, {}, 2.0)                                    # 긴 구간을 조금 걸어 들어간다
    robot_xy = (4.0, xy[1] - 0.9)
    robots = {'amr_01': (*robot_xy, math.pi / 2, 0.0)}                           # 손님 앞 0.9 m에 북쪽을 보고 선 로봇
    plan = [robot_xy, (4.0, 6.0)]
    start = xy
    xy, t = _run_plans(m, xy, t, robots, {'amr_01': plan}, 10.0)
    assert m.clears == 1
    assert _plan_dist(plan, robot_xy, xy, 6.0) >= m._clear_need()                 # 로봇 앞길에서 벗어났다 (물류 로봇 크기)
    assert math.dist(xy, start) < 2.0                                            # 멀리 물러나지 않았다

    def passing(tt):                                                             # 로봇이 북쪽으로 지나간다
        return {'amr_01': (4.0, robot_xy[1] + 0.5 * (tt - t), math.pi / 2, 0.5)}
    xy, t = _run_plans(m, xy, t, passing, {'amr_01': plan}, 12.0)
    xy, t = _run_plans(m, xy, t, {}, {}, 10.0)
    assert xy[1] < start[1] - 3.0                                                # 원래 가던 남쪽으로 간다


def test_clear_way_guest_going_home_does_not_wait_on_the_path_when_the_robot_comes_back():
    # 작은 닫힌 고리 rndw12: 비켰다 돌아가던 손님이 다시 온 로봇 길 위에서 서서 기다려 로봇과 300 s 서로 막았다
    home = (-1.2, 0.0)
    m = _standing_guest(home)
    plans = {'amr_01': [(-1.2, -5.0), (-1.2, 5.0)]}
    near = {'amr_01': (-1.2, -1.5, math.pi / 2, 0.0)}
    xy, t = _run_plans(m, home, 0.0, near, plans, 8.0)
    assert m.clears == 1
    xy, t = _run_plans(m, xy, t, {'amr_01': (-1.2, -5.0, math.pi / 2, 0.0)}, plans, 0.6)   # 로봇이 멀어져 돌아가기 시작
    xy, t = _run_plans(m, xy, t, near, plans, 6.0)                                          # 로봇이 다시 와서 선다
    assert _plan_dist(plans['amr_01'], near['amr_01'][:2], xy) >= _clear_need()


def test_clear_way_guest_inside_the_robots_guest_band_steps_further_off():
    # 12/12 MPPI 스모크 rndw02: 경로에서 0.68 m에 선 손님을 로봇 탈출 노드는 "손님 대기"로 봤다 (띠 0.719 m)
    home = (-1.2 - 0.68, 0.0)
    m = _standing_guest(home)
    plans = {'amr_01': [(-1.2, -5.0), (-1.2, 5.0)]}
    xy, _ = _run_plans(m, home, 0.0, {'amr_01': (-1.2, -1.5, math.pi / 2, 0.0)}, plans, 10.0)
    assert m.clears == 1 and abs(xy[0] + 1.2) >= 0.5 * SERVING[1] + 0.45


def test_clear_way_ignores_moving_robots_and_guests_off_the_path():
    mouth = (-1.41, -3.32)
    moving = {'amr_01': (*MOUTH_ROBOT[:3], 0.3)}
    m = _standing_guest(mouth, steps=[{'name': 'seat', 'path': [list(mouth)], 'wait_s': [1000.0, 1000.0]}])
    _run_plans(m, mouth, 0.0, moving, {'amr_01': MOUTH_PLAN}, 10.0)
    assert m.clears == 0
    far = (-2.4, -3.32)                                                           # 경로에서 1 m 넘게 떨어진 손님
    m = _standing_guest(far)
    _run_plans(m, far, 0.0, {'amr_01': MOUTH_ROBOT}, {'amr_01': MOUTH_PLAN}, 10.0)
    assert m.clears == 0


def test_clear_way_off_for_guests_that_do_not_yield():
    m = _standing_guest(HOME_RND01, yield_on='never')
    _run_plans(m, HOME_RND01, 0.0, _coming_south, {'amr_01': WHOLE_PLAN}, 30.0)
    assert m.clears == 0


def test_clear_way_uses_the_map_to_pick_a_reachable_spot():
    # 지도에서 서쪽(x < -1.51)만 비었으면 그쪽으로 비킨다
    mouth = (-1.41, -3.32)
    spec = _routine(spawn={'x': mouth[0], 'y': mouth[1]}, yield_robot_size=SERVING,
                    steps=[{'name': 'seat', 'path': [list(mouth)], 'wait_s': [1000.0, 1000.0]}], loop_from=0)
    free_west = lambda a, b: b[0] < mouth[0] - 0.1                               # noqa: E731
    m = ObstacleMotion(spec, random.Random(0), keep_away_m=1.2, side_clear=free_west)
    route = m._pick_clear(mouth, MOUTH_ROBOT, MOUTH_PLAN, ())
    assert route and route[-1][0] < mouth[0] - 0.1
    assert all(free_west(a, b) for a, b in zip([mouth] + route, route))
    assert _plan_dist(MOUTH_PLAN, MOUTH_ROBOT[:2], route[-1], 6.0) >= _clear_need()
    m = ObstacleMotion(spec, random.Random(0), keep_away_m=1.2, side_clear=lambda a, b: False)
    assert m._pick_clear(mouth, MOUTH_ROBOT, MOUTH_PLAN, ()) is None              # 갈 데가 없으면 비키지 않는다


def test_plan_ahead_starts_at_the_robot_and_skips_the_path_behind_it():
    from amr_gazebo.obstacle_motion import _plan_ahead, _polyline_distance
    plan = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (10.0, 0.0)]
    ahead = _plan_ahead(plan, (2.1, 0.1), 3.0)
    assert ahead[0] == (2.1, 0.1) and math.isclose(ahead[-1][0], 3.0 + (3.0 - math.hypot(0.9, 0.1)), abs_tol=1e-6)
    assert _polyline_distance(ahead, (0.5, 0.0)) > 1.0                          # 로봇 뒤 경로는 안 본다
    assert _polyline_distance([], (0.0, 0.0)) == math.inf


def _restaurant_grid():
    from amr_gazebo.guest_routes import GridMap
    maps = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'localization', 'amr_mapping', 'maps')
    return GridMap.load(os.path.join(maps, 'restaurant_gt.yaml'))


# 12/12 MPPI 본측정: 서 있던 손님이 원래 비키기(evade_dirs +x 0.8 m)로 테이블 옆에 붙어 섰고, 그 자리는 지도 여유 0.25 m 안이라
# side_clear로는 거기서 나가는 길이 모두 막혀 보였다. 손님은 그대로 서고 로봇은 그 손님을 기다려 판 끝까지 섰다
# (rndw18 200 s 넘게·통과 3번 실패, rndw05 300 s 시간 초과). 로봇 경로는 그 판 rosbag /amr_01/plan
TABLE_SIDE_CASES = [
    ('rndw18', (-0.55, -4.47), (-1.29, -4.641, -math.pi / 2, 0.0),
     [(-1.3, -4.65), (-1.29, -5.05), (-1.25, -5.45), (-1.18, -5.5)]),
    ('rndw05', (-1.721, -1.059), (-0.89, -0.53, -math.pi / 2, 0.0),
     [(-0.9, -0.55), (-1.05, -0.93), (-1.08, -1.36), (-1.17, -1.77), (-1.24, -2.19), (-1.39, -2.59), (-1.35, -3.01),
      (-1.21, -3.4), (-1.2, -3.82), (-1.2, -4.22), (-1.2, -4.62), (-1.2, -5.02), (-1.2, -5.45), (-1.18, -5.5)]),
]


@pytest.mark.parametrize('scene,guest,robot,plan', TABLE_SIDE_CASES, ids=[c[0] for c in TABLE_SIDE_CASES])
def test_clear_way_steps_off_from_a_spot_beside_a_table(scene, guest, robot, plan):
    from amr_gazebo.guest_routes import EVADE_CLEARANCE_M
    from amr_gazebo.obstacle_motion import CLEAR_MAP_M
    grid = _restaurant_grid()

    def side_clear(a, b):
        return grid.segment_clear(a, b, EVADE_CLEARANCE_M)

    assert grid.clear_at(guest) < CLEAR_MAP_M                  # 테이블 옆: 참·거짓 지도 확인으로는 못 나간다
    m = _standing_guest(guest)
    m._side_clear = side_clear
    assert m._in_robot_way(guest, robot, plan)
    assert m._pick_clear(guest, robot, plan, ()) is None       # 고치기 전 (지도 여유 없이 참·거짓만 볼 때)
    m._clear_at = grid.clear_at
    route = m._pick_clear(guest, robot, plan, ())
    assert route
    assert _plan_dist(plan, robot[:2], route[-1], 6.0) >= m._clear_need()
    assert grid.clear_at(route[-1]) >= CLEAR_MAP_M             # 비킨 자리는 제대로 빈 자리
    pts = [guest] + route
    for a, b in zip(pts, pts[1:]):                            # 지금보다 테이블 쪽으로 파고들지 않는다
        for k in range(1, 41):
            p = (a[0] + (b[0] - a[0]) * k / 40, a[1] + (b[1] - a[1]) * k / 40)
            assert grid.clear_at(p) >= min(CLEAR_MAP_M, grid.clear_at(guest)) - 0.02
    # 로봇 경로를 가로질러 건너편으로 가지 않는다 (로봇 진행 방향의 옆에서 같은 쪽에 남는다)
    side = lambda p: (p[0] - robot[0]) * math.sin(robot[2]) - (p[1] - robot[1]) * math.cos(robot[2])   # noqa: E731
    assert side(route[-1]) * side(guest) > 0


def test_clear_way_counts_the_lidar_track_bias_toward_the_robot():
    # 12/12 rndw03: 경로에서 0.84 m에 비켜 선 손님 (손님 띠 0.719 m 밖)을 로봇은 보이는 쪽 점 평균(중심보다 약 0.16 m 가까움)으로
    # 띠 안에 보고 116 s 기다렸다. 그 거리는 아직 길 위로 봐서 더 비킨다
    plan = [(-0.7, 0.53), (-1.2, 1.0), (-1.2, 3.4)]
    m = _standing_guest((-1.388, 0.009))
    robot = (-0.7, 0.53, math.pi / 2, 0.0)
    d = _plan_dist(plan, robot[:2], (-1.388, 0.009), 3.0)
    band = SERVING[1] / 2 + 0.45
    assert band < d < band + 0.16 + 0.05
    assert m._in_robot_way((-1.388, 0.009), robot, plan)


def test_clear_way_picks_a_new_spot_when_the_last_one_is_on_the_robots_new_path():
    # 12/12 재측정 rndw01: 비켜 섰던 손님이 제자리(-1.036, -3.055)로 돌아가려는데 로봇이 옮겨 서서 그 손님 자리가 새 경로에서
    # 0.83 m (길 위)가 됐다. 예전엔 "비켰던 자리로 간다"만 해서 그 자리에 선 채 로봇과 판 끝까지 서로 기다렸다
    home, spot = (-1.036, -3.055), (-1.885, -2.206)
    robot = (-1.06, -2.08, math.pi / 2, 0.0)
    plan = [(-1.05, -2.1), (-1.17, -1.6), (-1.2, -1.07), (-1.2, -0.55), (-1.2, -0.05), (-1.2, 0.45), (-1.2, 0.95),
            (-1.2, 1.45), (-1.2, 1.95), (-1.2, 2.45), (-1.2, 3.4)]
    m = _standing_guest(home)
    m.step(home, {}, 0.0, (), {})
    m._clear_back, m._clear_last = home, spot
    assert m._in_robot_way(spot, robot, plan)
    xy, _ = _run_plans(m, spot, 1.0, {'amr_01': robot}, {'amr_01': plan}, 15.0)
    assert m.clears == 1
    assert _plan_dist(plan, robot[:2], xy, 6.0) >= m._clear_need()
