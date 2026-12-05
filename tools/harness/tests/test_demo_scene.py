"""식당 시연 장면 스크립트 (tools/harness/demo_scene.py) 단계 진행과 장면 2 장면 파일. ROS 없이 가짜 시계·작업표로 돈다."""

import math
import sys
from pathlib import Path

import pytest
import yaml

HARNESS = Path(__file__).resolve().parents[1]
REPO = HARNESS.parents[1]
sys.path.insert(0, str(HARNESS))

import demo_scene as ds  # noqa: E402

TASKS = HARNESS / 'tasks'
STATIONS = REPO / 'src' / 'fleet' / 'amr_fleet_manager' / 'config' / 'stations_restaurant.yaml'
ROBOTS = REPO / 'src' / 'bringup' / 'amr_bringup' / 'config' / 'robots_restaurant.yaml'


def stations():
    return {k: tuple(v) for k, v in yaml.safe_load(STATIONS.read_text(encoding='utf-8'))['stations'].items()}


def run_scene(steps, events, robots_at=None):
    """가짜 시계로 돌린다. events = {시각: 작업표 갱신 함수(sent, table)}, robots_at(t) = 로봇 자세 {robot: (x, y)}.
    0.5 s마다 tick, 낸 것을 [(시각, 종류, id)]로."""
    scene = ds.Scene(steps, {k: v[:2] for k, v in stations().items()})
    table, out, t = {}, [], 0.0
    while not scene.done and t < 400:
        for when, update in events.items():
            if abs(t - when) < 1e-9:
                update(scene.sent, table)
        for action in scene.tick(t, table, robots_at(t) if robots_at else {}):
            out.append((t, action[0], action[1].task_id if action[0] == 'task' else action[2]))
        t = round(t + 0.5, 3)
    return scene, out


def assign_all(sent, table):
    for task_id in sent:
        table[task_id] = 'amr_x'


# ---------------------------------------------------------------- 단계 진행
def at_station_after(name, t_arrive, robot='amr_x'):
    """t_arrive부터 robot이 그 자리에 있다 (after.near 시험용)."""
    xy = stations()[name][:2]
    return lambda t: {robot: xy} if t >= t_arrive else {robot: (xy[0] + 10.0, xy[1])}


def test_act1_order_and_times_with_fake_clock():
    steps = ds.load_scene(TASKS / 'demo_s2a.yaml', {'collect_priority': '200'})
    # 4 s에 busy 5건이 모두 할당된다. queue 4건은 계속 대기. 2호(a_busy_c01)는 20 s에 하역 자리에 온다
    scene, out = run_scene(steps, {4.0: assign_all}, at_station_after('c01', 20.0))
    busy = [o for o in out if o[2].startswith('a_busy')]
    queue = [o for o in out if o[2].startswith('a_wait')]
    assert [o[0] for o in busy] == [0.0, 0.5, 1.0, 1.5, 2.0]        # 0.5 s 간격 (배정 순서를 못 박는다)
    assert [o[0] for o in queue] == [4.0] * 4                      # 할당 확인 즉시
    assert [o[2] for o in queue] == ['a_wait_t09', 'a_wait_t15', 'a_wait_t04', 'a_wait_t02']
    # 대기 4건 + 3 s(7 s)로는 아직이고, 2호가 하역 1 m 앞에 온 20 s에 /demo/t0과 회수 호출 (t0이 먼저)
    assert out[-2:] == [(20.0, 't0', 'a_collect_t03'), (20.0, 'task', 'a_collect_t03')]
    assert scene.t0 == 20.0
    assert [s.tasks[0].priority for s in steps if s.t0] == [200]


def test_act1_off_fills_collect_priority_100():
    steps = ds.load_scene(TASKS / 'demo_s2a.yaml', {'collect_priority': '100'})
    collect = [t for s in steps for t in s.tasks if t.type == 'collect']
    assert [(t.task_id, t.priority, t.dropoff) for t in collect] == [('a_collect_t03', 100, 'return_1')]
    assert all(t.priority == 100 for s in steps for t in s.tasks if t.type == 'delivery')


def test_act2_delivery_then_collects_after_60s_and_when_robot_4_is_near():
    steps = ds.load_scene(TASKS / 'demo_s2b.yaml')
    # 4호 시작 작업 0 s → 할당 확인(3 s) → 2인석 배달(3 s, 할당 뒤 1 s 조건은 이미 지남) → 60 s 뒤(63 s)에도 4호가 멀어 기다림
    # → 4호(b_busy_t03)가 하역 2 m 앞에 온 69.5 s(배달 뒤 66.5 s, 11/10 on_v3은 66.7 s)에 0초, 회수 5건 2 s 간격
    scene, out = run_scene(steps, {3.0: assign_all}, at_station_after('t03', 69.5))
    assert [o for o in out if o[2] == 'b_wait_c01'] == [(3.0, 'task', 'b_wait_c01')]
    collects = [o for o in out if o[1] == 'task' and o[2].startswith('b_collect')]
    assert [o[0] for o in collects] == [69.5, 71.5, 73.5, 75.5, 77.5]
    assert [o[2] for o in collects] == ['b_collect_t01', 'b_collect_t06', 'b_collect_t08', 'b_collect_t12',
                                        'b_collect_t14']
    assert (69.5, 't0', 'b_collect_t01') in out and scene.t0 == 69.5 and scene.t0_by == 'near'
    assert {'t': 69.5, 'ev': 't0', 'step': 'collects', 'by': 'near'} in scene.log
    assert {t.priority for s in steps for t in s.tasks if t.type == 'collect'} == {200}
    # 4호가 일찍 와도 배달이 60 s 기다리기 전에는 0초가 아니다
    scene, out = run_scene(steps, {3.0: assign_all}, at_station_after('t03', 10.0))
    assert scene.t0 == 63.0 and scene.t0_by == 'near'


def test_act2_second_zero_falls_back_to_70s_after_the_delivery_if_robot_4_is_stuck():
    # 11/10 off_v3: 4호가 가운데 통로 손님 사이에 갇혀 near가 끝까지 안 맞았고, 150 s에 5호가 배달을 가져갔다.
    # 배달 요청(3 s) 뒤 70 s(73 s)에 0초로 하고 회수를 낸다
    steps = ds.load_scene(TASKS / 'demo_s2b.yaml')
    scene, out = run_scene(steps, {3.0: assign_all}, at_station_after('t03', 1e9))
    collects = [o[0] for o in out if o[1] == 'task' and o[2].startswith('b_collect')]
    assert collects == [73.0, 75.0, 77.0, 79.0, 81.0]
    assert scene.t0 == 73.0 and scene.t0_by == 'timeout'
    assert {'t': 73.0, 'ev': 't0', 'step': 'collects', 'by': 'timeout'} in scene.log


def test_act2_does_not_send_collects_if_the_delivery_got_assigned():
    # 배달이 0초 전에 할당되면(로봇이 일찍 빔) 기다리다 시간 제한(배달 뒤 70 s)에 보내고 scene.json에 timeout을 남긴다
    steps = ds.load_scene(TASKS / 'demo_s2b.yaml')
    scene, out = run_scene(steps, {3.0: assign_all, 10.0: assign_all}, at_station_after('t03', 69.5))
    first = next(o[0] for o in out if o[2] == 'b_collect_t01')
    assert first == 3.0 + 70.0
    assert {'t': 73.0, 'ev': 'step', 'step': 'collects', 'why': 'timeout'} in scene.log


def test_act1_second_zero_by_near_or_70s_after_the_queue():
    # 1막도 같은 대비: 2호가 막히면 대기 배달(4 s) 뒤 70 s(74 s)에 0초
    steps = ds.load_scene(TASKS / 'demo_s2a.yaml', {'collect_priority': '200'})
    scene, _ = run_scene(steps, {4.0: assign_all}, at_station_after('c01', 1e9))
    assert scene.t0 == 74.0 and scene.t0_by == 'timeout'
    scene, _ = run_scene(steps, {4.0: assign_all}, at_station_after('c01', 40.0))
    assert scene.t0 == 40.0 and scene.t0_by == 'near'


def test_scene12_second_zero_is_ok_without_a_position_condition():
    scene, _ = run_scene(ds.load_scene(TASKS / 'demo_s12.yaml'), {3.0: assign_all})
    assert scene.t0 == 3.5 and scene.t0_by == 'ok'


def test_condition_timeout_sends_anyway_and_logs_it():
    steps = ds.load_scene(TASKS / 'demo_s2a.yaml', {'collect_priority': '200'})
    scene, out = run_scene(steps, {})                 # 아무것도 할당되지 않는다
    queue_at = next(o[0] for o in out if o[2] == 'a_wait_t09')
    assert queue_at == 2.0 + 60.0                    # 마지막 busy 작업(2.0 s) 뒤 60 s
    assert any(e.get('step') == 'queue' and e['why'] == 'timeout' for e in scene.log)
    assert scene.done


@pytest.mark.parametrize('bad, message', [
    ({'type': 'teleport'}, 'type'), ({'priority': 300}, 'priority'), ({'id': 'x1'}, '중복')])
def test_load_scene_rejects_bad_tasks(tmp_path, bad, message):
    task = {'id': 'x2', 'type': 'delivery', 'pickup': 'stall_1', 'dropoff': 't01', **bad}
    path = tmp_path / 's.yaml'
    path.write_text(yaml.safe_dump({'steps': [{'name': 'a', 'tasks': [
        {'id': 'x1', 'type': 'delivery', 'pickup': 'stall_1', 'dropoff': 't02'}, task]}]}), encoding='utf-8')
    with pytest.raises(ValueError, match=message):
        ds.load_scene(path)


def test_load_scene_allows_one_t0_step(tmp_path):
    path = tmp_path / 's.yaml'
    step = {'tasks': [{'id': 'x', 'type': 'collect', 'pickup': 't01', 'dropoff': 'return_1'}], 't0': True}
    path.write_text(yaml.safe_dump({'steps': [{'name': 'a', **step},
                                              {'name': 'b', **step, 'tasks': [{**step['tasks'][0], 'id': 'y'}]}]}),
                    encoding='utf-8')
    with pytest.raises(ValueError, match='t0'):
        ds.load_scene(path)


# ---------------------------------------------------------------- 장면 2 장면 파일과 식당 자리
@pytest.mark.parametrize('scene', ['demo_s2a.yaml', 'demo_s2b.yaml'])
def test_scene_stations_exist_and_start_tasks_avoid_the_key_request(scene):
    st = stations()
    steps = ds.load_scene(TASKS / scene, {'collect_priority': '200'})
    names = {n for s in steps for t in s.tasks for n in (t.pickup, t.dropoff)}
    assert names <= set(st), names - set(st)
    core = {n for s in steps if s.t0 for t in s.tasks for n in (t.pickup, t.dropoff)}
    start = {n for s in steps if not s.t0 for t in s.tasks for n in (t.pickup, t.dropoff)}
    # 시작 작업은 핵심 요청과 같은 자리·스테이션 예약 1 m 안을 쓰지 않는다
    near = sorted((a, b) for a in start for b in core if ds.stations_near(st, a, b))
    assert near == []


def _busy_owners(scene, robots_file=ROBOTS):
    """nearest(로봇 → 픽업 직선 거리, 탐욕)로 busy 작업을 낸 순서대로 배정했을 때 {로봇: (작업 id, 직선 거리 합, path_m)}."""
    st = stations()
    robots = {k: tuple(v[:2]) for k, v in yaml.safe_load(robots_file.read_text(encoding='utf-8'))['robots'].items()}
    raw = yaml.safe_load((TASKS / scene).read_text(encoding='utf-8'))['steps'][0]['tasks']
    idle, owners = dict(robots), {}
    for task in raw:
        pickup = st[task['pickup']][:2]
        robot = min(idle, key=lambda r: (math.dist(idle[r], pickup), r))
        straight = math.dist(idle.pop(robot), pickup) + math.dist(pickup, st[task['dropoff']][:2])
        owners[robot] = (task['id'], straight, task.get('path_m'))
    return owners


ORDER = ['amr_05', 'amr_04', 'amr_03', 'amr_02', 'amr_01']


def _check_first_to_finish(scene, first):
    owners = _busy_owners(scene)
    raw = yaml.safe_load((TASKS / scene).read_text(encoding='utf-8'))['steps'][0]['tasks']
    assert [owners[r][0] for r in ORDER] == [t['id'] for t in raw]          # 낸 순서대로 05, 04, 03, 02, 01
    path = {r: v[2] for r, v in owners.items()}
    straight = {r: v[1] for r, v in owners.items()}
    # A* 경로 길이: 먼저 끝날 로봇이 가장 짧고 다음 로봇과 10 m 넘게 차이 난다
    assert min(v for r, v in path.items() if r != first) >= path[first] + 10.0
    # 직선 거리로도 가장 짧다 (적어 둔 path_m이 엉뚱하지 않은지)
    assert min(straight, key=straight.get) == first
    return path


# 대기 자리가 북동쪽 대기 구역으로 옮겨져(11/29, #381) demo_s2a.yaml의 시작 작업 배정 순서와 path_m이 맞지 않는다.
# 장면을 새 대기 자리 기준으로 다시 짜면 이 표시를 지운다 (strict라 장면이 맞아지면 이 표시 때문에 실패해 알려 준다)
@pytest.mark.xfail(strict=True, reason='demo_s2a 시작 작업이 옛 대기 줄(동쪽 벽 x 11.2) 기준이다. 새 대기 자리로 다시 짜야 한다 (#381)')
def test_act1_robot_2_finishes_first_by_more_than_10m():
    # 연우 시나리오: 켬이면 다음에 일을 마친 2호가 회수에 바로 배정된다
    _check_first_to_finish('demo_s2a.yaml', 'amr_02')
    raw = yaml.safe_load((TASKS / 'demo_s2a.yaml').read_text(encoding='utf-8'))['steps'][0]['tasks']
    assert len({t['pickup'] for t in raw}) == 5                             # 픽업 예약으로 기다리지 않는다


def test_act2_robot_4_is_the_only_one_working():
    # 11/12 off_v7: 쉬는 4대가 돌아다니다 서로 막혔다. 1·2·3·5호는 장면 내내 할당에서 빼고(hold) 4호만 시작 작업을 받는다.
    # 켬이면 0초 직후 빈 4호가 2인석 배달에, 끔이면 회수에 배정된다 (장면 파일 머리말)
    data = yaml.safe_load((TASKS / 'demo_s2b.yaml').read_text(encoding='utf-8'))
    plan, steps = data['plan'], data['steps']
    assert ds.load_hold(TASKS / 'demo_s2b.yaml') == ['amr_01', 'amr_02', 'amr_03', 'amr_05']
    busy = steps[0]['tasks']
    assert [(t['pickup'], t['dropoff'], t['path_m']) for t in busy] == [('t09', 't03', plan['first_m'])]
    assert steps[1]['after']['assigned'] == 1
    # 4호 작업은 관측 평균보다 빠른 속도로도 0초 하한(배달 60 s 대기) 뒤 10 s 넘게 남는다 - 먼저 끝나면 배달을 가져간다
    assert plan['first_m'] / plan['speed_check_mps'] + 2 * plan['dwell_s'] >= plan['t0_min_s'] + 10.0
    scene, _ = run_scene(ds.load_scene(TASKS / 'demo_s2b.yaml'), {3.0: assign_all}, at_station_after('t03', 0.0))
    assert scene.t0 <= plan['t0_min_s']                                            # 0초 하한 계산이 맞다
    # 0초는 4호 작업 하역 2 m 앞 (실제 속도와 상관없이 0초 직후 4호가 빈다)
    core = steps[-1]
    assert core['after']['near'] == {'task': 'b_busy_t03', 'within_m': 2.0} and core.get('t0')
    # 1-2·2막 핵심 자리와 그 1 m 안은 시작 작업에 쓰지 않는다
    st = stations()
    core_names = ['stall_5', 't11', 'c01', 't01', 't06', 't08', 't12', 't14', 'return_1', 'return_2']
    start = [n for t in busy for n in (t['pickup'], t['dropoff'])]
    assert not [(a, b) for a in start for b in core_names if ds.stations_near(st, a, b)]


def test_act2_held_robots_stand_off_robot_4_stops():
    # 묶어 둔 4대는 시작 자리(동쪽 벽 대기 줄)에 선다. 4호가 서는 자리(t09, t03, stall_2, c01)에서 4 m 넘게 떨어진다
    # (경로와의 거리는 scene_plan/README.md 2막 표, A* 기준 1 m 넘게)
    st = stations()
    robots = {k: tuple(v[:2]) for k, v in yaml.safe_load(ROBOTS.read_text(encoding='utf-8'))['robots'].items()}
    for r in ds.load_hold(TASKS / 'demo_s2b.yaml'):
        assert min(math.dist(robots[r], st[n][:2]) for n in ('t09', 't03', 'stall_2', 'c01')) > 4.0, r


def test_hold_waits_for_mode_error_and_rejects_duplicates(tmp_path):
    assert ds.held(['amr_01', 'amr_02'], {'amr_01': ds.MODE_ERROR, 'amr_02': ds.MODE_ERROR, 'amr_04': 0})
    assert not ds.held(['amr_01', 'amr_02'], {'amr_01': ds.MODE_ERROR, 'amr_02': 0})
    assert not ds.held(['amr_01'], {})
    assert ds.load_hold(TASKS / 'demo_s2a.yaml') == []
    path = tmp_path / 's.yaml'
    path.write_text(yaml.safe_dump({'hold': ['amr_01', 'amr_01'], 'steps': []}), encoding='utf-8')
    with pytest.raises(ValueError, match='중복'):
        ds.load_hold(path)


# ---------------------------------------------------------------- 1-2 (demo_s12)
S12_ROBOTS = REPO / 'src' / 'bringup' / 'amr_bringup' / 'config' / 'robots_restaurant_s12.yaml'


def test_scene12_start_tasks_go_to_robots_4_and_5_and_the_request_to_robot_1():
    owners = _busy_owners('demo_s12.yaml', S12_ROBOTS)
    # 북동쪽 픽업(stall_4, L02)이라 1호(가운데 통로 남쪽)보다 대기 구역 서쪽 끝의 2·3호가 가깝다
    assert [owners[r][0] for r in ('amr_02', 'amr_03')] == ['s12_busy_c01', 's12_busy_L04'] and len(owners) == 2
    # 핵심 요청 픽업(stall_2, 가운데 통로 북쪽 끝)은 남은 로봇 중 1호가 가장 가깝다
    st = stations()
    robots = {k: tuple(v[:2]) for k, v in yaml.safe_load(S12_ROBOTS.read_text(encoding='utf-8'))['robots'].items()}
    idle = {k: v for k, v in robots.items() if k not in owners}
    assert min(idle, key=lambda r: math.dist(idle[r], st['stall_2'][:2])) == 'amr_01'
    steps = ds.load_scene(TASKS / 'demo_s12.yaml')
    core = [s for s in steps if s.t0]
    assert len(core) == 1
    assert [(t.task_id, t.type, t.pickup, t.dropoff) for t in core[0].tasks] == [
        ('s12_buffet2_t11', 'delivery', 'stall_2', 't11')]


def test_scene12_request_is_sent_with_t0_after_the_two_start_tasks_are_assigned():
    steps = ds.load_scene(TASKS / 'demo_s12.yaml')
    scene, out = run_scene(steps, {3.0: assign_all})
    # 마지막 시작 작업(0.5 s) 뒤 3 s, 그 전에(3.0 s) 둘 다 할당됐다
    assert (3.5, 't0', 's12_buffet2_t11') in out and (3.5, 'task', 's12_buffet2_t11') in out
    assert [o[0] for o in out if o[2].startswith('s12_busy')] == [0.0, 0.5]


# ---------------------------------------------------------------- 1-1 (demo_s11)
S11_ROBOTS = REPO / 'src' / 'bringup' / 'amr_bringup' / 'config' / 'robots_restaurant_s11.yaml'
ZONES = REPO / 'src' / 'fleet' / 'amr_fleet_manager' / 'config' / 'congestion_zones_restaurant.yaml'


def _in_rect(a, b, area):
    """선분 a→b 중 사각형 [x_min, x_max, y_min, y_max] 안 길이 (amr_fleet_core cost.segment_length_in_rect와 같은 식.
    그 패키지는 scipy를 불러 하네스 CI에서 못 쓴다)."""
    x0, x1, y0, y1 = area
    dx, dy = b[0] - a[0], b[1] - a[1]
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
        if p == 0.0:
            if q < 0.0:
                return 0.0
            continue
        t = q / p
        t0, t1 = (max(t0, t), t1) if p < 0.0 else (t0, min(t1, t))
        if t0 > t1:
            return 0.0
    return (t1 - t0) * math.hypot(dx, dy)


def _congestion_cost(values, weight=3.0):
    """cost_fn congestion: 직선 + weight × Σ(구역 혼잡도 × 로봇 → 픽업 선분이 그 구역 안을 지나는 길이)."""
    zones = {z['id']: z['area'] for z in yaml.safe_load(ZONES.read_text(encoding='utf-8'))['zones']}
    return lambda r, st: math.dist(r, st) + weight * sum(v * _in_rect(r, st, zones[k]) for k, v in values.items())


def test_scene11_start_tasks_go_to_robots_2_4_5_and_leave_1_and_3_idle():
    owners = _busy_owners('demo_s11.yaml', S11_ROBOTS)
    assert {r: v[0] for r, v in owners.items()} == {
        'amr_04': 's11_busy_l02', 'amr_02': 's11_busy_l01', 'amr_05': 's11_busy_b02'}
    steps = ds.load_scene(TASKS / 'demo_s11.yaml')
    core = [s for s in steps if s.t0]
    assert [(t.task_id, t.type, t.pickup, t.dropoff) for t in core[0].tasks] == [
        ('s11_buffet1_t01', 'delivery', 'stall_6', 't01')]
    scene, out = run_scene(steps, {2.0: assign_all})
    assert (4.0, 't0', 's11_buffet1_t01') in out                 # 마지막 시작 작업(1.0 s) 뒤 3 s
    # 시작 작업 자리는 핵심 요청 자리와 스테이션 예약 1 m 안을 쓰지 않는다
    st = stations()
    start = {n for s in steps if not s.t0 for t in s.tasks for n in (t.pickup, t.dropoff)}
    assert not [(a, b) for a in start for b in ('stall_6', 't01') if ds.stations_near(st, a, b)]
    # 시작 작업끼리도 자리가 겹치지 않는다: 겹치면 앞 작업이 끝날 때까지 배정이 밀려 0초가 타임아웃으로 나간다 (11/10 녹화)
    busy = [t for s in steps if not s.t0 for t in s.tasks]
    assert not [(a.task_id, b.task_id) for i, a in enumerate(busy) for b in busy[i + 1:]
                if any(ds.stations_near(st, x, y) for x in (a.pickup, a.dropoff) for y in (b.pickup, b.dropoff))]


def test_scene11_off_sends_robot_1_and_on_sends_robot_3():
    st = stations()
    robots = {k: tuple(v[:2]) for k, v in yaml.safe_load(S11_ROBOTS.read_text(encoding='utf-8'))['robots'].items()}
    buffet = st['stall_6'][:2]          # v3: 배식대 자리(buffet_1)가 매장 6으로 바뀌었다
    one, three = robots['amr_01'], robots['amr_03']
    # 끔(직선 거리): 1호가 가깝다(9.6 m < 12.0 m). 매장 5였다면 3호가 가까워 끔·켬이 같아진다
    assert math.dist(one, buffet) < math.dist(three, buffet)
    assert math.dist(three, st['stall_5'][:2]) < math.dist(one, st['stall_5'][:2])
    # 켬: 피크 몰림(서쪽 통로 1.0, 매장 3 앞 customer_1 한 명이 stall_east 정원 3명 중 1명, v3는 배식대 줄이 없어
    # buffet_line 0)이면 3호. 12구역(#367) 값 13.29. 7구역일 때는 stall_front 1/6으로 15.80 (11/15 로컬 녹화와 같은 값)
    peak = _congestion_cost({'west_aisle': 1.0, 'stall_east': 1 / 3})
    assert peak(three, buffet) == pytest.approx(13.29, abs=0.05)
    assert peak(three, buffet) + 5.0 < peak(one, buffet)
    # 서쪽 통로가 비면 1호로 돌아간다 - 몰림이 실제로 배정을 바꾼다
    thin = _congestion_cost({'west_aisle': 0.0, 'stall_east': 1 / 3})
    assert thin(one, buffet) < thin(three, buffet)
    # 평상시(손님 6명이 aisle_1 3.4명·aisle_2 2.2명)면 둘 다 그 구역을 안 지나 끔과 같다
    calm = _congestion_cost({'aisle_1': 1.0, 'aisle_2': 2.2 / 3})
    assert calm(one, buffet) < calm(three, buffet)
    # 시작 작업도 켬에서 같다: cafe 혼잡 1.0이어도 L01은 2호가 3호보다 싸다
    cafe = _congestion_cost({'cafe': 1.0})
    assert cafe(robots['amr_02'], st['L01'][:2]) < cafe(three, st['L01'][:2])


# ---------------------------------------------------------------- 서버 스테이션 예약과 작업표 상태
@pytest.mark.parametrize('scene', sorted(p.name for p in TASKS.glob('demo_*.yaml')))
def test_scene_files_have_no_station_conflicts(scene):
    # 서버는 맡긴 작업의 픽업·하역을 끝날 때까지 잡아 둔다 (station_clearance_m 1 m). 같이 잡힐 수 있는 작업끼리 자리가
    # 겹치면 둘째가 앞 작업이 끝날 때까지 할당되지 않는다 (11/8 녹화: 1-2 request, 2막 more 단계 시간 초과)
    steps = ds.load_scene(TASKS / scene, {'collect_priority': '200'})
    assert ds.station_conflicts(steps, stations()) == []


def test_station_conflicts_catches_shared_pickups_and_skips_the_t0_queue():
    st = stations()
    steps = [ds.Step('busy', [ds.SceneTask('a', 'delivery', 'stall_4', 'L01', 100),
                              ds.SceneTask('b', 'delivery', 'stall_3', 'b02', 100),
                              ds.SceneTask('c', 'delivery', 'stall_4', 'L02', 100)]),     # 11/8 1-2처럼 stall_4를 같이 씀
             ds.Step('core', [ds.SceneTask('x', 'collect', 't01', 'return_1', 200),
                              ds.SceneTask('y', 'collect', 't06', 'return_1', 200)], t0=True)]
    assert ds.station_conflicts(steps, st) == [('a', 'c', 'stall_4', 'stall_4')]   # 0초 단계 회수끼리 퇴식구는 뺀다
    steps[1].tasks.append(ds.SceneTask('z', 'delivery', 'L01', 't05', 100))
    assert ('a', 'z', 'L01', 'L01') in ds.station_conflicts(steps, st)


def _server_table(events):
    """서버 작업표를 흉내 낸다: {시각: {task_id: (assignee, state)}} → run_scene 이벤트 (Scene은 assignee만 본다)."""
    def update(changes):
        def apply(sent, table):
            for task_id, (assignee, _) in changes.items():
                table[task_id] = assignee
        return apply
    return {t: update(c) for t, c in events.items()}


def test_assigned_counts_tasks_already_in_progress_or_completed():
    # 표는 1 s마다라 할당(PENDING + assignee)을 못 보고 처음부터 IN_PROGRESS로, 또는 그새 끝나 COMPLETED로만 보일 수 있다.
    # 서버는 assignee를 끝까지 두므로 둘 다 할당으로 센다
    steps = ds.load_scene(TASKS / 'demo_s12.yaml')
    events = _server_table({1.0: {'s12_busy_c01': ('amr_05', 1)},          # 처음 보인 상태가 IN_PROGRESS
                            2.0: {'s12_busy_L04': ('amr_04', 2)}})         # 처음 보인 상태가 COMPLETED
    scene, out = run_scene(steps, events)
    assert (3.5, 't0', 's12_buffet2_t11') in out                           # 0.5 s + 3 s
    assert not any(e.get('why') == 'timeout' for e in scene.log)


def test_failed_task_back_in_queue_is_not_counted_until_reassigned():
    # 실패 뒤 다시 큐에 들어가면 서버가 assignee를 비운다 → 다시 할당될 때까지 기다린다
    steps = ds.load_scene(TASKS / 'demo_s12.yaml')
    events = _server_table({1.0: {'s12_busy_c01': ('amr_05', 1), 's12_busy_L04': ('amr_04', 1)},
                            1.5: {'s12_busy_L04': ('', 0)},                   # 실패 → PENDING
                            10.0: {'s12_busy_L04': ('amr_03', 1)}})           # 다시 할당
    scene, out = run_scene(steps, events)
    assert next(o[0] for o in out if o[1] == 't0') == 10.0                   # 지연 3 s는 이미 지났다


def test_table_counts_and_record():
    table = {'a': 'amr_01', 'b': '', 'c': 'amr_02'}
    states = {'a': 2, 'b': 0, 'c': 3}
    assert ds.table_counts(['a', 'b', 'c', 'd'], table, states) == {
        'sent': 4, 'assigned': 2, 'pending': 2, 'done': 1, 'failed': 1}
    scene = ds.Scene(ds.load_scene(TASKS / 'demo_s12.yaml'))
    scene.tick(0.0, {})
    scene.record(1.0, {'s12_busy_c01': 'amr_05'}, {'s12_busy_c01': 1})
    assert scene.log[-1] == {'t': 1.0, 'ev': 'count', 'sent': 1, 'assigned': 1, 'pending': 0, 'done': 0, 'failed': 0}


# ---------------------------------------------------------------- after.near (0초를 먼저 비는 로봇의 하역 직전에)
def _near_steps(within=2.0):
    return [ds.Step('busy', [ds.SceneTask('k', 'delivery', 'L01', 'L03', 100),
                             ds.SceneTask('o', 'delivery', 't02', 'L04', 100)], gap_s=0.5),
            ds.Step('core', [ds.SceneTask('c', 'collect', 't03', 'return_1', 200)],
                    after={'assigned': 2, 'near': {'task': 'k', 'within_m': within}, 'timeout_s': 300}, t0=True)]


def test_near_waits_for_the_assigned_robot_to_reach_the_dropoff():
    st = {k: v[:2] for k, v in stations().items()}
    scene = ds.Scene(_near_steps(), st)
    table = {'k': 'amr_04', 'o': 'amr_02'}
    far = {'amr_04': (st['L03'][0] + 5.0, st['L03'][1]), 'amr_02': st['L03']}   # 다른 로봇이 그 자리에 있어도 안 센다
    assert [a[0] for a in scene.tick(0.0, table, far)] == ['task']
    assert [a[0] for a in scene.tick(0.5, table, far)] == ['task']
    assert scene.tick(10.0, table, far) == []
    close = {'amr_04': (st['L03'][0] + 1.5, st['L03'][1])}
    out = scene.tick(20.0, table, close)
    assert [a[0] for a in out] == ['t0', 'task'] and scene.t0 == 20.0


def test_near_needs_the_task_to_be_assigned_and_times_out_otherwise():
    st = {k: v[:2] for k, v in stations().items()}
    scene = ds.Scene(_near_steps(), st)
    scene.tick(0.0, {}, {})
    scene.tick(0.5, {}, {})
    assert scene.tick(100.0, {'o': 'amr_02'}, {'amr_04': st['L03']}) == []         # k가 아직 할당 안 됨
    out = scene.tick(300.5, {'o': 'amr_02'}, {})
    assert out and out[0][0] == 't0'
    assert [e['why'] for e in scene.log if e['ev'] == 'step' and e['step'] == 'core'] == ['timeout']


def test_load_scene_rejects_near_on_an_unknown_task(tmp_path):
    path = tmp_path / 's.yaml'
    path.write_text(yaml.safe_dump({'steps': [
        {'name': 'a', 'tasks': [{'id': 'x', 'type': 'delivery', 'pickup': 'L01', 'dropoff': 'L03'}]},
        {'name': 'b', 'after': {'near': {'task': 'nope', 'within_m': 2}},
         'tasks': [{'id': 'y', 'type': 'collect', 'pickup': 't03', 'dropoff': 'return_1'}]}]}), encoding='utf-8')
    with pytest.raises(ValueError, match='near'):
        ds.load_scene(path)


# ---------------------------------------------------------------- 11/9 녹화: 부스·손님 근처 자리
def _guest_near(guest_file, radius=1.0):
    """손님이 머무는 곳에서 radius 안 스테이션. 서 있는 손님(stand)은 제자리, 일과 손님(routine)은 단계마다 머무는 자리
    (걸어서 지나가는 길은 치지 않는다 - 잠깐이고 걷는 손님은 로봇 앞에서 선다), 그 밖의 패턴은 경로·활동 범위."""
    st = stations()
    out = set()

    def seg(q, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = 0 if dx == dy == 0 else max(0, min(1, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        return math.dist(q, (a[0] + t * dx, a[1] + t * dy))
    for o in yaml.safe_load(guest_file.read_text(encoding='utf-8'))['obstacles']:
        pts = [(w['x'], w['y']) for w in o.get('waypoints', [])]
        stays = {'stand': [(o['spawn']['x'], o['spawn']['y'])],
                 'routine': [tuple(s['path'][-1]) for s in o.get('steps', [])]}.get(o['pattern'])
        for name, v in st.items():
            q = v[:2]
            if stays:
                d = min(math.dist(q, p) for p in stays)
            elif o['pattern'] == 'random':
                xs, ys = [a[0] for a in pts], [a[1] for a in pts]
                d = math.hypot(max(min(xs) - q[0], 0, q[0] - max(xs)), max(min(ys) - q[1], 0, q[1] - max(ys)))
            else:
                d = min(seg(q, a, b) for a, b in zip(pts, pts[1:]))
            if d <= radius:
                out.add(name)
    return out


GUESTS = REPO / 'src' / 'simulation' / 'amr_gazebo' / 'config'


ROUTINE, ROUTINE_PEAK = 'dynamic_obstacles_restaurant_routine.yaml', 'dynamic_obstacles_restaurant_routine_peak.yaml'
ROUTINE_S12 = 'dynamic_obstacles_restaurant_routine_s12.yaml'


@pytest.mark.parametrize('scene, guest_files', [
    ('demo_s2a.yaml', [ROUTINE]), ('demo_s2b.yaml', [ROUTINE]), ('demo_s12.yaml', [ROUTINE_S12])])
def test_start_tasks_avoid_booths_and_guest_spots(scene, guest_files):
    # 부스 b01~b03: 11/9 녹화에서 도착 실패로 재큐(1막 b02), 로컬 재현(추적·안전 켬)에서 부스 칸에서 못 빠져나옴.
    # 손님이 머무는 자리 1 m 안: 11/9 녹화에서 5호가 t06 손님 무리에 오래 머묾. 장면이 쓰는 손님 파일 기준
    # (식당 기본 일과 손님, 1-2는 몰림 손님을 더한 20명)
    steps = yaml.safe_load((TASKS / scene).read_text(encoding='utf-8'))['steps']
    start = {n for t in steps[0]['tasks'] for n in (t['pickup'], t['dropoff'])}
    assert not start & {'b01', 'b02', 'b03'}
    for guest_file in guest_files:
        assert not start & _guest_near(GUESTS / guest_file), (guest_file, start & _guest_near(GUESTS / guest_file))


def test_act2_keeps_off_the_south_east_corner():
    # 11/11 켬 녹화 on_v3·v5a·v5b: 남동쪽 구석(c01·c02 옆, t10~L03 사이 1 m 통로)에서 셋 다 막혔다.
    # 시작 작업과 2인석 배달은 t10·L03·L04·c02, c01 반경 3 m 안 자리를 쓰지 않고, 배달 픽업은 stall_2
    st = stations()
    steps = yaml.safe_load((TASKS / 'demo_s2b.yaml').read_text(encoding='utf-8'))['steps']
    start = {n for t in steps[0]['tasks'] for n in (t['pickup'], t['dropoff'])}
    assert not start & {'t10', 'L03', 'L04', 'c02'}
    assert not [n for n in start if math.dist(st[n][:2], st['c01'][:2]) <= 3.0]
    delivery = steps[1]['tasks'][0]
    assert (delivery['pickup'], delivery['dropoff']) == ('stall_2', 'c01')
    assert delivery['pickup'] not in start
