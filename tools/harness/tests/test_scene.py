"""문제 장면 재현 (scene.py·scene_draft.py·scenes.py) 계산 부분. ROS 없이 돈다."""

import json
import math
import random
import sys
from pathlib import Path

import pytest
import yaml

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS))
# 손님 파일을 실제 이동 패턴이 받는지 본다 (obstacle_motion은 rclpy를 안 쓴다)
sys.path.insert(0, str(HARNESS.parents[1] / 'src' / 'simulation' / 'amr_gazebo'))

import run  # noqa: E402
import scene  # noqa: E402
import scene_draft  # noqa: E402
import scenes  # noqa: E402
from amr_gazebo.obstacle_motion import ObstacleMotion  # noqa: E402
from harness.runner import render  # noqa: E402

SCENE_FILES = sorted((HARNESS / 'scenes').glob('*.yaml'))


def base_scene(**kw):
    s = {'robots': [{'pose': [1.0, 2.0, 0.0], 'goal': [3.0, 2.0, 1.57]}]}
    s.update(kw)
    return s


@pytest.mark.parametrize('path', SCENE_FILES, ids=lambda p: p.stem)
def test_scene_files_load(path):
    raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    s = scene.load_scene(raw, path.stem)
    assert s['name'] == path.stem
    assert s['robots'][0]['name'] == 'amr_01' and ('goal' in s['robots'][0] or 'task' in s['robots'][0])
    assert s['source'].get('run'), '장면은 어느 측정 사건인지 적는다'
    # 장면은 짧게 (3~5분 판정). 시간 상한을 넘기는 것 자체를 묻는 장면(BT 이동 300 s 상한)만 길게 둔다
    longest = 450 if path.stem == 'guest1_late_leave_task' else 180
    assert 30 <= s['time_limit_s'] <= longest, '장면은 짧게 (3~5분 판정)'


def test_scenes_and_expectations():
    expect = {p.stem: yaml.safe_load(p.read_text(encoding='utf-8'))['expect'] for p in SCENE_FILES}
    assert set(expect) == {'wait1_goal_angle', 'stall4_pickup_align', 'stall1_bench_gap_stuck',
                           'aisle1_headon', 'aisle1_headon_task', 'aisle2_zone_queue', 'guest1_block40', 'guest1_stay', 'guest1_stay_task',
                           'guest1_announce', 'guest1_late_leave_task', 'seated1_aisle', 'seated2_turn_standup',
                           'guest2_pass_opposite', 'guest2_follow_behind', 'speed1_rush_two',
                           'pick1_depart_cross', 'pick2_depart_meet', 'seated3_table_in_out',
                           'aisle3_headon_permit', 'aisle3_headon_free',
                           'load1_pass_behind', 'idle1_window_pass'}
    assert expect['wait1_goal_angle'] == 'pass' and expect['stall1_bench_gap_stuck'] == 'pass'
    # 끝까지 안 비키는 손님은 도착 못 함이 기대 (사람 손 = 관제 직원 호출), 나머지 v3 장면은 통과
    # guest1_stay_task는 도착 대신 행동(직원 호출 1·넘기기 0)으로 판정한다 (must_arrive false)
    assert expect['guest1_stay'] == 'fail'
    assert all(expect[n] == 'pass' for n in ('guest1_block40', 'guest1_announce', 'guest1_stay_task', 'aisle1_headon_task',
                                              'guest1_late_leave_task', 'seated1_aisle',
                                              'seated2_turn_standup', 'guest2_pass_opposite', 'guest2_follow_behind',
                                              'speed1_rush_two', 'pick1_depart_cross', 'pick2_depart_meet',
                                              'seated3_table_in_out', 'aisle3_headon_permit', 'aisle3_headon_free',
                                              'load1_pass_behind', 'idle1_window_pass'))


def test_design_scenes_use_fleet_zones_and_leaving_guest():
    load = {p.stem: scene.load_scene(yaml.safe_load(p.read_text(encoding='utf-8')), p.stem) for p in SCENE_FILES}
    headon, queue, guest = load['aisle1_headon'], load['aisle2_zone_queue'], load['guest1_block40']
    assert headon['fleet'] and headon['zones'] is None and len(headon['robots']) == 2
    assert queue['fleet'] and queue['zones'] == 'zones_restaurant.yaml' and len(queue['robots']) == 3
    assert queue['robots'][2]['goal_at_s'] == 2.0
    g = guest['guests'][0]
    assert g['mode'] == 'fixed' and g['leave']['after_s'] == 40.0 and g['leave']['to'][-1] == [-1.2, -2.8]
    # 장면 구역 파일 이름이 저장소에 있다
    cfg = HARNESS.parents[1] / 'src' / 'fleet' / 'amr_fleet_manager' / 'config'
    scene.resolve_zones(queue, HARNESS.parents[1], str(cfg))
    assert queue['zones_file'].endswith('config/zones_restaurant.yaml')


def test_load_scene_defaults_and_names():
    s = scene.load_scene(base_scene(robots=[{'pose': [0, 0, 0], 'goal': [1, 1]}, {'pose': [2, 2, 0]}]), 'x')
    assert [r['name'] for r in s['robots']] == ['amr_01', 'amr_02']
    assert s['robots'][0]['goal'] == [1.0, 1.0, 0.0] and 'goal' not in s['robots'][1]
    assert s['judge'] == scene.DEFAULT_JUDGE and s['fleet'] is False and s['localization'] == 'amcl'


@pytest.mark.parametrize('bad, msg', [
    ({'robots': []}, 'robots'),
    ({'robots': [{'pose': [0, 0, 0]}]}, '목표'),
    ({'robots': [{'pose': [0, 0, 0], 'goal': [1, 1], 'task': {'dropoff': 'a'}}]}, '하나만'),
    (base_scene(guests=[{'pose': [0, 0], 'mode': 'fly'}]), 'mode'),
    (base_scene(guests=[{'pose': [0, 0], 'mode': 'path', 'path': [[0, 0]]}]), 'path'),
    (base_scene(judge={'arrive': 3}), '모르는 키'),
    (base_scene(expect='maybe'), 'expect'),
    (base_scene(localization='off'), 'localization'),
    (base_scene(fleet=False, zones='z.yaml'), 'fleet: false'),
    (base_scene(guests=[{'pose': [0, 0], 'mode': 'stand', 'leave': {'after_s': 1, 'to': [1, 1]}}]), 'fixed 손님만'),
    (base_scene(guests=[{'pose': [0, 0], 'leave': {'to': [1, 1]}}]), 'after_s'),
    (base_scene(guests=[{'pose': [0, 0], 'leave': {'after_s': 1, 'to': [1, 1], 'on_announce': 1,
                                                   'trigger_within_m': 2}}]), '하나만'),
    (base_scene(guests=[{'pose': [0, 0], 'leave': {'after_s': 1, 'to': [1, 1], 'on_announce': -1}}]), '0 이상'),
])
def test_load_scene_rejects(bad, msg):
    with pytest.raises(ValueError, match=msg):
        scene.load_scene(bad)


def test_guests_yaml_is_accepted_by_obstacle_motion():
    s = scene.load_scene(base_scene(robots=[{'pose': [0, 0, 0], 'goal': [5, 0]}, {'pose': [2, 2, 0]}], guests=[
        {'pose': [1, 1], 'mode': 'fixed'},
        {'pose': [2, 1], 'mode': 'stand'},
        {'pose': [3, 1], 'mode': 'path', 'path': [[3, 1], [3, -2]], 'speed': 0.7, 'trigger_within_m': 2.5},
    ]))
    obs = scene.guests_yaml(s)['obstacles']
    motions = [ObstacleMotion(o, random.Random(1)) for o in obs]
    fixed, stand, path = motions
    assert fixed.pattern == 'stand' and not fixed.started   # 결코 안 오는 신호: 비키지도 않고 선다
    assert stand.pattern == 'stand' and stand.started
    assert path.pattern == 'straight' and path.once and not path.started
    assert obs[2]['start_trigger'] == {'robot': 'amr_01', 'x': 3.0, 'y': 1.0, 'within_m': 2.5}
    assert obs[0]['yield_to_robots'] == ['amr_01', 'amr_02']
    # 고정 손님은 로봇이 바로 옆에 와도 움직이지 않는다
    assert fixed.step((1.0, 1.0), robots={'amr_01': (1.4, 1.0, 0.0, 0.3)}, t=1.0) == (0.0, 0.0)


def test_path_guest_yield_on_passes_to_obstacle_motion():
    # 안 비키고 걸어오는 손님 (12/3 어려운 운용판 재현): yield_on·stubborn_s를 obstacle_motion까지 넘긴다
    s = scene.load_scene(base_scene(guests=[
        {'pose': [3, 1], 'mode': 'path', 'path': [[3, 1], [3, -2]], 'yield_on': 'never', 'stubborn_s': 90},
    ]))
    obs = scene.guests_yaml(s)['obstacles']
    assert (obs[0]['yield_on'], obs[0]['stubborn_s']) == ('never', 90.0)
    assert ObstacleMotion(obs[0], random.Random(1)).yield_on == 'never'
    with pytest.raises(ValueError, match='yield_on'):
        scene.load_scene(base_scene(guests=[{'pose': [3, 1], 'mode': 'path', 'path': [[3, 1], [3, 0]],
                                             'yield_on': 'sometimes'}]))


def test_launch_args_without_fleet_and_with_guests():
    s = scene.load_scene(base_scene(guests=[{'pose': [1, 1]}]))
    args = scene.launch_args(s, '/r/scene', 3, '/m/restaurant_gt.yaml')
    assert 'fleet:=false' in args and 'bt:=false' in args
    assert 'num_robots:=1' in args and 'seed:=3' in args and 'robots_file:=/r/scene/robots.yaml' in args
    assert 'dynamic_obstacles_file:=/r/scene/guests.yaml' in args and 'spawn_interval_s:=3' in args
    assert 'map_origin_in_world:=[0.0, 0.0, 0.0]' in args   # 한 줄에 하나라 공백이 있어도 된다 (mapfile)
    no_guest = scene.launch_args(scene.load_scene(base_scene()), '/r', 1, '/m.yaml')
    assert 'dynamic_obstacles:=false' in no_guest


def test_launch_args_extra():
    s = scene.load_scene(base_scene())
    plain = scene.launch_args(s, '/r', 1, '/m.yaml')
    args = scene.launch_args(s, '/r', 1, '/m.yaml', extra=' robot_status:=true  look:=realistic ')
    assert args == plain + ['robot_status:=true', 'look:=realistic']
    with pytest.raises(ValueError):
        scene.launch_args(s, '/r', 1, '/m.yaml', extra='look=realistic')


def test_launch_args_fleet_task_and_resolve():
    s = scene.load_scene({'robots': [{'pose': [0, 0, 0], 'task': {'pickup': 'stall_1', 'dropoff': 'L01'}}]})
    assert s['fleet']
    args = scene.launch_args(s, '/r', 1, '/m.yaml')
    assert 'fleet:=true' in args and 'charging:=false' in args and 'idle_return_s:=0.0' in args
    scene.resolve_tasks(s, {'stall_1': [-4.5, 4.0, 1.57], 'L01': [1, 2, 0]})
    assert s['robots'][0]['task']['pickup_pose'] == [-4.5, 4.0, 1.57]
    with pytest.raises(ValueError, match='L01'):
        scene.resolve_tasks(scene.load_scene({'robots': [{'pose': [0, 0, 0], 'task': {'dropoff': 'L01'}}]}), {})


def test_task_with_poses_skips_stations():
    s = scene.load_scene({'robots': [{'pose': [0, 0, 0], 'task': {'pickup': [0, 0, 1.57], 'dropoff': [1, 2, 0]}}]})
    t = s['robots'][0]['task']
    assert s['fleet'] and t['pickup'] == '' and t['dropoff'] == ''
    scene.resolve_tasks(s, {})   # 스테이션 파일에 없어도 된다
    assert t['pickup_pose'] == [0.0, 0.0, 1.57] and t['dropoff_pose'] == [1.0, 2.0, 0.0]
    with pytest.raises(ValueError, match='task.dropoff'):
        scene.load_scene({'robots': [{'pose': [0, 0, 0], 'task': {'dropoff': [1, 2]}}]})


def test_launch_args_fleet_without_task_and_zones():
    plain = scene.load_scene(base_scene(fleet=True))
    assert plain['fleet'] and plain['zones'] is None
    args = scene.launch_args(plain, '/r', 1, '/m.yaml')
    assert 'fleet:=true' in args and 'bt:=true' in args and 'zone_client:=true' in args
    assert f'zones_file:={scene.ZONES_NONE}' in args          # 전체 측정과 같이 허가 없음
    zoned = scene.load_scene(base_scene(zones='zones_restaurant.yaml'))
    assert zoned['fleet']                                      # 구역 허가는 관제 서버가 준다
    zoned['zones_file'] = '/share/config/zones_restaurant.yaml'
    args = scene.launch_args(zoned, '/r', 1, '/m.yaml')
    assert 'zones_file:=/share/config/zones_restaurant.yaml' in args
    assert sum(a.startswith('zones_file:=') for a in args) == 1


def test_resolve_zones(tmp_path):
    (tmp_path / 'cfg').mkdir()
    (tmp_path / 'cfg' / 'z.yaml').write_text('zones: []\n')
    (tmp_path / 'exp').mkdir()
    (tmp_path / 'exp' / 'z2.yaml').write_text('zones: []\n')
    s = scene.load_scene(base_scene(zones='z.yaml'))
    scene.resolve_zones(s, tmp_path, str(tmp_path / 'cfg'))
    assert s['zones_file'] == str(tmp_path / 'cfg' / 'z.yaml')
    s = scene.load_scene(base_scene(zones='exp/z2.yaml'))
    scene.resolve_zones(s, tmp_path, str(tmp_path / 'cfg'))
    assert s['zones_file'] == str(tmp_path / 'exp' / 'z2.yaml')
    with pytest.raises(ValueError, match='구역 파일'):
        scene.resolve_zones(scene.load_scene(base_scene(zones='none.yaml')), tmp_path, str(tmp_path / 'cfg'))
    plain = scene.load_scene(base_scene())
    scene.resolve_zones(plain, tmp_path, str(tmp_path / 'cfg'))
    assert 'zones_file' not in plain


def test_leaving_guest_is_fixed_until_driver_moves_it():
    s = scene.load_scene(base_scene(guests=[{'pose': [1, 1], 'leave': {'after_s': 40, 'to': [3, 1]}},
                                            {'pose': [2, 2], 'leave': {'after_s': 5, 'to': [[2, 3], [4, 3]],
                                                                       'trigger_within_m': 2.0, 'speed': 0.5}}]))
    a, b = s['guests']
    assert a['leave'] == {'after_s': 40.0, 'to': [[3.0, 1.0]], 'speed': 0.6, 'robot': 'amr_01',
                          'on_announce': 0, 'hear_m': 3.0}
    assert b['leave']['to'] == [[2.0, 3.0], [4.0, 3.0]] and b['leave']['trigger_within_m'] == 2.0
    obs = scene.guests_yaml(s)['obstacles']
    motion = ObstacleMotion(obs[0], random.Random(1))
    assert not motion.started and 'leave' not in obs[0]   # 이동 노드에는 그냥 고정 손님
    assert motion.step((1.0, 1.0), robots={'amr_01': (1.4, 1.0, 0.0, 0.3)}, t=50.0) == (0.0, 0.0)


def test_along_polyline():
    pts = [[0.0, 0.0], [2.0, 0.0], [2.0, 3.0]]
    assert scene.along(pts, 0.0) == (0.0, 0.0, 0.0, False)
    x, y, yaw, end = scene.along(pts, 3.0)
    assert (round(x, 6), round(y, 6), end) == (2.0, 1.0, False) and yaw == pytest.approx(math.pi / 2)
    assert scene.along(pts, 10.0)[:2] == (2.0, 3.0) and scene.along(pts, 10.0)[3]
    assert scene.along([[1.0, 1.0], [1.0, 1.0]], 0.5) == (1.0, 1.0, 0.0, True)


def test_zone_wait():
    ev = [(10.0, 'idle'), (12.0, 'approaching'), (13.0, 'waiting'), (25.0, 'approaching'), (26.0, 'inside'),
          (30.0, 'blocked'), (32.5, 'idle')]
    assert scene.zone_wait(ev, 40.0) == (14.5, 13.0)
    assert scene.zone_wait([(5.0, 'waiting')], 20.0) == (15.0, 5.0)   # 끝까지 기다림
    assert scene.zone_wait([(5.0, 'idle')], 20.0) == (0.0, None)


def test_robots_yaml():
    s = scene.load_scene(base_scene())
    assert scene.robots_yaml(s) == {'robots': {'amr_01': [1.0, 2.0, 0.0]}}


def test_scenario_renders_with_scene_params():
    s = run.load_scenario('restaurant_scene')
    params = {**s['params'], 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''}
    procs = render(s['processes'], params)
    assert '"${A[@]}"' in procs[0]['cmd']   # {{ }}가 bash 배열로
    assert '/repo/tools/harness/scenes/wait1_goal_angle.yaml' in procs[0]['cmd']
    assert 'scene.py drive /tmp/r/scene/scene.yaml' in render(s['driver'], params)['cmd']


def test_stuck_spans_counts_turning_in_place():
    # 0~5 s 직진(0.5 m/s), 5~20 s 제자리(회전만), 20~22 s 다시 감
    series = [(t * 0.5, t * 0.25, 0.0) for t in range(11)]
    series += [(5.0 + k * 0.5, 2.5, 0.0) for k in range(1, 31)]
    series += [(20.0 + k * 0.5, 2.5 + k * 0.25, 0.0) for k in range(1, 5)]
    spans = scene.stuck_spans(series, 0.25)
    longest = max(spans, key=lambda s: s[1] - s[0])
    assert longest[1] - longest[0] == pytest.approx(15.0, abs=0.6)


def test_person_gap_uses_guest_radius_and_time_match():
    robot = [(t * 0.1, 0.0, 0.0, 0.0) for t in range(20)]
    guest = {'g': [(t * 0.1, 1.0, 0.0, 0.0) for t in range(20)]}
    g = scene.person_gap(robot, guest)
    # 몸 앞면 0.2825, 손님 중심 1.0, 반지름 0.25
    assert g['min'] == pytest.approx(1.0 - 0.565 / 2 - scene.GUEST_RADIUS, abs=1e-6)
    far_in_time = {'g': [(100.0, 0.3, 0.0, 0.0)]}
    assert scene.person_gap(robot, far_in_time) is None


def _drive(arrived=True, stuck=False):
    gt = []
    for k in range(200):   # 20 s, 10 Hz
        t = 10.0 + k * 0.1
        x = 0.0 if (stuck and t > 12) else min(t - 10.0, 3.0) * 0.5
        gt.append((t, x, 0.0, 0.0))
    return {'start_t': 10.0, 'end_t': 30.0, 'sim_s': 20.0, 'ended_by': 'all_arrived' if arrived else 'time_limit',
            'gt': {'amr_01': gt}, 'guests': {}, 'safety': {'amr_01': []},
            'goals': {'amr_01': {'sent_t': 10.0, 'arrived_t': 18.0 if arrived else None, 'aborts': 0}}}


def _metrics(static_stop=0.0, static_gap=0.2):
    return {'robots': {'amr_01': {'static_gap': {'min': static_gap, 't': 12.0, 'x': 0, 'y': 0}}},
            'robot_gaps': {},
            'stops': {'robots': {'amr_01': {'critical_time': static_stop, 'progress_fail': 2, 'recovery': {'spin': 1},
                                            'by_cause': {'static': {'count': 1, 'time': static_stop}}
                                            if static_stop else {}}}}}


def test_judge_pass_and_failures():
    s = scene.load_scene(base_scene(judge={'arrive_s': 10, 'max_stuck_s': 6}))
    ok = scene.judge(s, _drive(), _metrics())
    assert ok['passed'] and ok['as_expected'] and ok['robots']['amr_01']['arrive_s'] == 8.0
    late = scene.judge(scene.load_scene(base_scene(judge={'arrive_s': 5})), _drive(), _metrics())
    assert not late['passed'] and [c['name'] for c in late['checks'] if not c['ok']] == ['amr_01 도착']
    stuck = scene.judge(s, _drive(arrived=False, stuck=True), _metrics())
    failed = {c['name'] for c in stuck['checks'] if not c['ok']}
    assert failed == {'amr_01 도착', 'amr_01 갇힘(못 움직인 최장)'}
    assert stuck['robots']['amr_01']['stuck_s'] > 15
    static = scene.judge(s, _drive(), _metrics(static_stop=2.0, static_gap=0.01))
    assert {c['name'] for c in static['checks'] if not c['ok']} == {'amr_01 정적 정지', 'amr_01 정적 간격'}
    # 재현 장면(expect fail)은 실패가 기대대로
    repro = scene.load_scene(base_scene(expect='fail', judge={'arrive_s': 5}))
    assert scene.judge(repro, _drive(), _metrics())['as_expected']
    # mppi_metrics가 없으면(후처리 실패) 통과로 치지 않는다
    assert not scene.judge(s, _drive(), None)['passed']
    md = scene.result_md(ok)
    assert '통과' in md and 'amr_01 | 8' in md


def test_judge_zone_wait_and_robot_gap():
    s = scene.load_scene(base_scene(fleet=True, judge={'arrive_s': 10, 'max_stuck_s': 6, 'max_zone_wait_s': 5}))
    d = _drive()
    d['zone'] = {'amr_01': [(10.0, 'idle'), (11.0, 'waiting'), (14.0, 'inside'), (17.0, 'idle')]}
    d['guest_events'] = [{'guest': 'g1', 'event': 'leave_start', 't': 50.0}]
    m = _metrics()
    m['robot_gaps'] = {'amr_01-amr_02': {'min': 0.12, 't': 15.0}, 'amr_01-amr_03': {'min': 0.4, 't': 15.0}}
    res = scene.judge(s, d, m)
    assert res['passed'] and res['robots']['amr_01']['zone_wait_s'] == 3.0
    assert res['robot_gap'] == {'pair': 'amr_01-amr_02', 'min': 0.12}
    assert 'amr_01 구역 기다림' in [c['name'] for c in res['checks']]
    d['zone']['amr_01'] = [(10.0, 'waiting'), (18.0, 'inside')]
    assert not scene.judge(s, d, m)['passed']
    md = scene.result_md(res)
    assert '로봇끼리 최소 간격 0.12' in md and 'g1 leave_start 50' in md
    # 기록만 (상한 없음)
    s2 = scene.load_scene(base_scene(fleet=True, judge={'arrive_s': 10, 'max_stuck_s': 6}))
    assert 'amr_01 구역 기다림' not in [c['name'] for c in scene.judge(s2, d, m)['checks']]


def test_draft_from_fake_bag():
    # 주인공: (0, 0)에서 동쪽으로 1 m/s, 5 s 뒤 (5, 0)에서 섬. 다른 로봇 하나는 (6, 1)에 서 있고 하나는 멀다
    hero = [(t * 0.1, min(t * 0.1, 5.0), 0.0, 0.0) for t in range(300)]
    gt = {'amr_03': hero, 'amr_01': [(t * 0.1, 6.0, 1.0, 1.57) for t in range(300)],
          'amr_02': [(t * 0.1, 20.0, 20.0, 0.0) for t in range(300)]}
    plans = {'amr_03': [(1.0, (9.0, 0.0, 0.0)), (4.0, (8.0, 0.1, 1.5708))]}
    # scan: 지도 벽(y 2) 점 + 고정 손님 (5.8, -0.9) 다리 둘 + 한 번만 보인 점
    wall = [(x * 0.1, 2.0) for x in range(40, 90)]
    occupied = list(wall)
    scans = []
    for k in range(30):
        t = k * 1.0
        pts = wall + [(5.75, -0.9), (5.85, -0.9), (5.8, -0.95)]
        if k == 6:
            pts += [(4.0, -1.5), (4.05, -1.5)]
        scans.append((t, pts))
    stations = {'b01': [8.05, 0.1, 1.57], 'far': [0, 9, 0]}
    s, notes = scene_draft.draft('x', '/res/run_00', 'amr_03', t=6.0, lead=4.0, window=20.0, gt=gt, plans=plans,
                                 scans=scans, stations=stations, occupied=occupied, radius=3.0)
    assert s['robots'][0]['pose'] == [2.0, 0.0, 0.0] and s['robots'][0]['goal'] == [8.0, 0.1, 1.5708]
    assert 'b01' in notes[1]
    assert [r['note'][:9] for r in s['robots'][1:]] == ['원래 amr_01']
    assert len(s['guests']) == 1 and s['guests'][0]['mode'] == 'fixed'
    gx, gy = s['guests'][0]['pose']
    assert math.hypot(gx - 5.8, gy + 0.92) < 0.1
    assert any('움직인 덩어리' in n for n in notes)
    # 초안이 그대로 장면으로 읽힌다
    assert scene.load_scene(s, 'x')['robots'][0]['name'] == 'amr_01'


def test_cluster_and_scan_world():
    pts = scene_draft.scan_world([1.0, 2.0, float('inf')], 0.0, math.pi / 2, (0.0, 0.0, 0.0))
    assert len(pts) == 2 and pts[0] == pytest.approx((1.15, 0.0)) and pts[1] == pytest.approx((0.15, 2.0))
    groups = scene_draft.cluster([(0, 0), (0.2, 0), (3, 3)])
    assert sorted(g[2] for g in groups) == [1, 2]


def test_scenes_table_from_result_dirs(tmp_path):
    d = tmp_path / 'restaurant_scene-a_1_00'
    d.mkdir()
    s = scene.load_scene(base_scene(expect='fail', judge={'arrive_s': 5}))
    (d / 'scene_result.json').write_text(json.dumps(scene.judge(s, _drive(), _metrics())), encoding='utf-8')
    (d / 'meta.json').write_text(json.dumps({'outcome': 'completed', 'real_time_factor': 0.8,
                                             'ready_s': {'stack': 60.0, 'rosbag': 63.0}}), encoding='utf-8')
    r = scenes.row('a', d, 200.0)
    assert r['verdict'] == '실패' and r['as_expected'] and r['ready_s'] == 63.0
    assert r['arrive_s'] == {'amr_01': 8.0}
    missing = scenes.row('b', tmp_path / 'none', 10.0)
    assert missing['verdict'].startswith('오류')
    text = scenes.table([r, missing])
    assert 'a | 실패 | fail' in text and 'b | 오류' in text and '구역 기다림 s' in text


def test_escape_events_from_stack_log():
    lines = ['[escape_node-9] [INFO] [1796228241.07] [amr_01.escape]: 탈출 사다리 1단계: 풀기 움직임\n',
             '[component_container-1] [ERROR] [1796228241.1] [amr_01.controller_server]: Failed to make progress\n',
             '[escape_node-9] [WARN] [1796228250.5] [amr_02.safety_escape]: 탈출 사다리 2단계: costmap 지우기\n']
    ev = scene.escape_events(lines)
    assert [(e['robot'], e['text']) for e in ev] == [('amr_01', '탈출 사다리 1단계: 풀기 움직임'),
                                                     ('amr_02', '탈출 사다리 2단계: costmap 지우기')]
    s = scene.load_scene(base_scene(judge={'arrive_s': 10, 'max_stuck_s': 6}))
    md = scene.result_md(scene.judge(s, _drive(), _metrics(), ev))
    assert '+9.4 amr_02 탈출 사다리 2단계' in md


def test_scene_clip_helpers(tmp_path):
    pytest.importorskip('numpy')        # CI 도구 시험 환경에는 numpy가 없다 (scene_clip.read_pgm이 쓴다)
    import scene_clip
    p = tmp_path / 'm.pgm'
    p.write_bytes(b'P5\n# c\n3 2\n255\n' + bytes([0, 128, 255, 255, 255, 0]))
    img = scene_clip.read_pgm(p)
    assert img.shape == (2, 3) and img[0, 1] == 128 and img[1, 2] == 0
    s = [(1.0, 0, 0, 0), (2.0, 1, 0, 0), (3.0, 2, 0, 0)]
    assert scene_clip.at(s, 0.5) is None and scene_clip.at(s, 2.5)[1] == 1 and scene_clip.at(s, 9)[1] == 2
    c = scene_clip.body_corners(1.0, 2.0, math.pi / 2, 0.6, 0.4)
    assert [(round(x, 6), round(y, 6)) for x, y in c] == [(0.8, 2.3), (1.2, 2.3), (1.2, 1.7), (0.8, 1.7)]


def test_leave_on_announce_parsed():
    s = scene.load_scene(base_scene(guests=[{'pose': [1, 1], 'leave': {'after_s': 1.5, 'to': [3, 1], 'on_announce': 2,
                                                                       'hear_m': 2.5}}]))
    lv = s['guests'][0]['leave']
    assert (lv['on_announce'], lv['hear_m'], lv['after_s']) == (2, 2.5, 1.5) and 'trigger_within_m' not in lv


def test_judge_fleet_events_and_announces():
    s = scene.load_scene(base_scene(fleet=True, judge={'arrive_s': 10, 'max_stuck_s': 6, 'staff_calls': 1,
                                                        'max_fleet_requeues': 0, 'min_announces': 1}))
    d = _drive()
    d['fleet_events'] = [{'t': 30.0, 'robot': 'amr_01', 'event': 'decide', 'action': 'wait', 'detail': 'no_alt_route'},
                         {'t': 70.0, 'robot': 'amr_01', 'event': 'staff_call', 'action': 'call', 'detail': 'timeout'}]
    d['announce'] = {'amr_01': [(12.0, 1), (20.0, 2)]}
    res = scene.judge(s, d, _metrics())
    assert res['passed'] and res['fleet']['staff_calls'] == 1 and res['fleet']['requeues'] == 0
    assert res['announces'] == {'amr_01': 2}
    md = scene.result_md(res)
    assert '직원 호출 1, 넘기기 0' in md and '손님 알림 수: amr_01 2' in md
    d['fleet_events'].append({'t': 31.0, 'robot': 'amr_01', 'event': 'decide', 'action': 'requeue', 'detail': ''})
    d['announce'] = {'amr_01': []}
    bad = scene.judge(s, d, _metrics())
    assert {c['name'] for c in bad['checks'] if not c['ok']} == {'관제 넘기기', '손님 알림'}
    # 관제 기록이 없는데 호출 수를 보라면 통과로 치지 않는다
    del d['fleet_events']
    assert '관제 사건 기록 있음' in {c['name'] for c in scene.judge(s, d, _metrics())['checks'] if not c['ok']}


def test_must_arrive_false_judges_behaviour_not_arrival():
    s = scene.load_scene(base_scene(fleet=True, judge={'must_arrive': False, 'staff_calls': 1, 'max_stuck_s': 30}))
    d = _drive(arrived=False)
    d['fleet_events'] = [{'t': 70.0, 'robot': 'amr_01', 'event': 'staff_call', 'action': 'call', 'detail': 'timeout'}]
    res = scene.judge(s, d, _metrics())
    assert res['passed'] and 'amr_01 도착' not in {c['name'] for c in res['checks']}
    d['fleet_events'] = []
    assert not scene.judge(s, d, _metrics())['passed']      # 호출이 안 나가면 실패


def test_stand_guest_sways_in_place_and_step_returns():
    """stand 손님: 두 점이 같으면 로봇이 안 보일 때 obstacle_motion이 끝없이 돌았다 (12/4). 0.4 m 오가며 매 걸음 돌아온다."""
    import signal
    s = scene.load_scene(base_scene(guests=[{'pose': [2, 1], 'mode': 'stand'}]))
    spec = scene.guests_yaml(s)['obstacles'][0]
    a, b = spec['waypoints']
    assert math.dist((a['x'], a['y']), (b['x'], b['y'])) > 2 * 0.15
    m = ObstacleMotion(spec, random.Random(1))
    signal.signal(signal.SIGALRM, lambda *_: (_ for _ in ()).throw(TimeoutError('stand 손님 step이 안 끝남')))
    signal.alarm(5)
    try:
        xy, ys = [2.0, 1.0], []
        for i in range(400):
            vx, vy = m.step(tuple(xy), robots={}, t=i * 0.1)
            xy[0] += vx * 0.1
            xy[1] += vy * 0.1
            ys.append(xy[1])
    finally:
        signal.alarm(0)
    assert max(ys) - min(ys) <= scene.STAND_SWAY_M + 0.05 and abs(xy[0] - 2.0) < 0.05
