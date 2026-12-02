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
    assert s['robots'][0]['name'] == 'amr_01' and 'goal' in s['robots'][0]
    assert s['source'].get('run'), '장면은 어느 측정 사건인지 적는다'
    assert 30 <= s['time_limit_s'] <= 180, '장면은 짧게 (3~5분 판정)'


def test_three_scenes_and_expectations():
    expect = {p.stem: yaml.safe_load(p.read_text(encoding='utf-8'))['expect'] for p in SCENE_FILES}
    assert expect == {'wait1_goal_angle': 'pass', 'stall4_pickup_align': 'pass', 'stall1_bench_gap_stuck': 'fail'}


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


def test_launch_args_without_fleet_and_with_guests():
    s = scene.load_scene(base_scene(guests=[{'pose': [1, 1]}]))
    args = scene.launch_args(s, '/r/scene', 3, '/m/restaurant_gt.yaml')
    assert 'fleet:=false' in args and 'bt:=false' in args
    assert 'num_robots:=1' in args and 'seed:=3' in args and 'robots_file:=/r/scene/robots.yaml' in args
    assert 'dynamic_obstacles_file:=/r/scene/guests.yaml' in args and 'spawn_interval_s:=3' in args
    assert 'map_origin_in_world:=[0.0, 0.0, 0.0]' in args   # 한 줄에 하나라 공백이 있어도 된다 (mapfile)
    no_guest = scene.launch_args(scene.load_scene(base_scene()), '/r', 1, '/m.yaml')
    assert 'dynamic_obstacles:=false' in no_guest


def test_launch_args_fleet_task_and_resolve():
    s = scene.load_scene({'robots': [{'pose': [0, 0, 0], 'task': {'pickup': 'stall_1', 'dropoff': 'L01'}}]})
    assert s['fleet']
    args = scene.launch_args(s, '/r', 1, '/m.yaml')
    assert 'fleet:=true' in args and 'charging:=false' in args and 'idle_return_s:=0.0' in args
    scene.resolve_tasks(s, {'stall_1': [-4.5, 4.0, 1.57], 'L01': [1, 2, 0]})
    assert s['robots'][0]['task']['pickup_pose'] == [-4.5, 4.0, 1.57]
    with pytest.raises(ValueError, match='L01'):
        scene.resolve_tasks(scene.load_scene({'robots': [{'pose': [0, 0, 0], 'task': {'dropoff': 'L01'}}]}), {})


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
    assert 'a | 실패 | fail' in text and 'b | 오류' in text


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
