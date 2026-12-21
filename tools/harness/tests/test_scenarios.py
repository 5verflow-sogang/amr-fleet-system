"""시나리오 파일 불러오기 (ROS 없이). extends로 물려받은 시나리오가 기반과 같은 프로세스를 쓰고 params만 바뀌는지 본다."""

import math
import sys
import subprocess
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import run  # noqa: E402
from harness.runner import apply_param_sets, enabled, render  # noqa: E402

SCENARIOS = sorted(p.stem for p in (Path(run.HERE) / 'scenarios').glob('*.yaml'))


@pytest.mark.parametrize('name', SCENARIOS)
def test_every_scenario_loads_and_renders(name):
    s = run.load_scenario(name)
    params = apply_param_sets(s, {**(s.get('params') or {}), 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''})
    # 명령 안의 {이름}이 모두 params로 채워져야 한다 (오타면 KeyError)
    procs = render(s['processes'], params)
    render(s['driver'], params)
    # 기본값으로 "이름:="(빈 값)이 나오면 ros2 launch가 기동을 거절한다 (12/4 bv3_long 첫 시도 min_in_service:=)
    import re
    for p in procs:
        cmd = p.get('cmd') or ''
        empty = re.findall(r'(?:^|\s)([A-Za-z_][\w.]*):=(?=\s|$)', cmd)
        assert not empty, f"{name}/{p['name']}: 빈 launch 인자 {empty}"


@pytest.mark.parametrize('name, origin', [('loc_kpi_b0025', '[-0.0562, 1.5317, 0.00009]'),
                                          ('loc_kpi_b005', '[-0.0571, 1.5167, 0.00013]')])
def test_kpi_scenarios_extend_loc_basic(name, origin):
    base, s = run.load_scenario('loc_basic'), run.load_scenario(name)
    assert s['name'] == name and 'extends' not in s
    assert s['processes'] == base['processes'] and s['driver'] == base['driver']
    assert s['params']['map_origin'] == origin
    # 초기 위치 = 스폰 world (0, 1.5)를 원점 기준 map 좌표로
    ox, oy, _ = (float(v) for v in origin.strip('[]').split(','))
    assert float(s['params']['initial_x']) == pytest.approx(0.0 - ox)
    assert float(s['params']['initial_y']) == pytest.approx(1.5 - oy)
    assert s['params']['dynamic_obstacles'] == base['params']['dynamic_obstacles']


@pytest.mark.parametrize('name', ['nav_avoidance', 'nav_avoidance_headon', 'nav_avoidance_restaurant'])
def test_nav_avoidance_stack_and_eval_share_map_origin(name):
    # 스택(지도·AMCL 초기 위치)과 회피 평가(기준 경로 map → world)가 같은 원점을 써야 경로 이탈에 원점 차이가 안 섞인다.
    # #249로 기본 지도가 v2가 됐을 때 평가만 v1 원점으로 남았다 (#262 이진 리뷰)
    s = run.load_scenario(name)
    params = apply_param_sets(s, {**s['params'], 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''})
    cmds = {p['name']: p['cmd'] for p in render(s['processes'], params)}
    origin = s['params']['map_origin']
    assert f'map:={s["params"]["map"]} map_origin_in_world:="{origin}"' in cmds['system']
    assert f'"map_origin_in_world:={origin}"' in cmds['avoidance_eval']


def test_nav_avoidance_headon_differs_from_crossing_only_in_worker_and_goal():
    # 정면 접근은 가로지르기를 복사한 시나리오다. 작업자 움직임(--mode headon, 원 명세 1.0 m/s)과 목표(map x 9 m, 작업자가
    # 첫 전역 경로에 끼지 않게) 말고는 스택·기록·평가·드라이버가 같아야 두 결과를 나란히 볼 수 있다
    base, s = run.load_scenario('nav_avoidance'), run.load_scenario('nav_avoidance_headon')
    params = apply_param_sets(s, {**s['params'], 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''})
    cmds = {p['name']: p['cmd'] for p in render(s['processes'], params)}
    assert '--mode headon --speed 1.0' in cmds['obstacles']
    assert float(s['params']['goal_x']) == 9.0
    others = [k for k in s['params'] if k not in ('goal_x', 'worker_speed')]
    assert {k: s['params'][k] for k in others} == {k: base['params'][k] for k in others}
    assert set(base['params']) == set(others) | {'goal_x'}
    rest = [p for p in s['processes'] if p['name'] != 'obstacles']
    assert rest == [p for p in base['processes'] if p['name'] != 'obstacles']
    assert s['driver'] == base['driver']


def test_nav_avoidance_restaurant_meets_the_scene_setup():
    # 식당 돌발 손님 장면: 식당 안전 설정(body:=serving → profile restaurant)·추적을 켜고, 목표는 t07, 손님은 1호가 다가올 때
    # 한 번 가로지른다. 손님이 로봇 근처에서 서는 guest_keep_away_m은 쓰지 않는다 (가로지르기가 안 된다)
    import yaml
    s = run.load_scenario('nav_avoidance_restaurant')
    params = apply_param_sets(s, {**s['params'], 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''})
    cmds = {p['name']: p['cmd'] for p in render(s['processes'], params)}
    for arg in ('world:=restaurant.sdf', 'body:=serving', 'tracking:=true', 'safety:=true', 'nav2:=true',
                'num_robots:=1', 'robots_restaurant_avoid.yaml'):
        assert arg in cmds['system'], arg
    assert 'guest_keep_away_m' not in cmds['system'] and 'keep_away' not in cmds['obstacles']
    repo = Path(run.HERE).parents[1]
    stations = yaml.safe_load((repo / 'src/fleet/amr_fleet_manager/config/stations_restaurant.yaml')
                              .read_text(encoding='utf-8'))['stations']
    x, y, yaw = stations['t07']
    assert (float(s['params']['goal_x']), float(s['params']['goal_y'])) == (x, y)
    qz, qw = float(s['params']['goal_qz']), float(s['params']['goal_qw'])
    assert 2 * math.atan2(qz, qw) == pytest.approx(yaw, abs=1e-6)
    # 장면마다 손님 파일과 손님 id가 맞고, 손님은 모두 1호를 출발 신호로 보고 한 번만 걷는다
    for scene in ('cross', 'headon_stall', 'two_stall'):
        base = {**s['params'], 'scene': scene, 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''}
        p = apply_param_sets(s, base, explicit=['scene'])
        guests = yaml.safe_load((repo / 'src/simulation/amr_gazebo/config' / p['guests'])
                                .read_text(encoding='utf-8'))['obstacles']
        assert p['guest_id'] in [g['id'] for g in guests], scene
        rendered = {q['name']: q for q in render(s['processes'], p)}
        assert rendered['obstacles']['ready_topic'] == f"/dynamic_obstacles/{p['guest_id']}/ground_truth/odom"
        assert p['guests'] in rendered['obstacles']['cmd']
        assert all(g['start_trigger']['robot'] == 'amr_01' and g['once'] is True for g in guests), scene


def test_config_patch_values_are_filled_from_params():
    # 규모 곡선 B안: 10대면 120건·5초
    sets = run.load_scenario('fleet_fake')['config_patch']['amr_fleet_manager/config/scenarios/basic.yaml']
    params = {**run.load_scenario('fleet_fake')['params'], 'task_count': '120', 'task_interval_s': '5.0'}
    assert run.render_patch(sets, params) == {'count': 120, 'interval_s': 5.0}
    assert run.render_patch({'a.b': 3, 'c': 'plain'}, {}) == {'a.b': 3, 'c': 'plain'}


def _fleet_fake_procs(allow_blocked=True, **sets):
    s = run.load_scenario('fleet_fake')
    params = apply_param_sets(s, {**s['params'], **sets, 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''},
                              explicit=sets, allow_blocked=allow_blocked)
    return {p['name']: p for p in render(s['processes'], params) if enabled(p)}


def test_resend_and_link_loss_policy_reach_processes():
    # 연구 1 원인·정책 비교: 재전송 한도는 서버로, 끊기면 멈춤은 가짜 로봇으로 간다. 기본은 지금 동작(5회, 계속 수행)
    procs = _fleet_fake_procs()
    assert 'max_resends:=5' in procs['fleet_manager']['cmd']
    assert 'pause_on_link_loss_s:=0' in procs['fake_robots']['cmd']
    procs = _fleet_fake_procs(max_resends='0', pause_on_link_loss_s='2', robot_speed_mps='3')
    assert 'max_resends:=0' in procs['fleet_manager']['cmd']
    assert 'resend_interval_s:=1.0' in procs['fleet_manager']['cmd']
    assert 'resend_interval_s:=3' in _fleet_fake_procs(resend_interval_s='3')['fleet_manager']['cmd']
    assert 'pause_on_link_loss_s:=2' in procs['fake_robots']['cmd']
    assert 'speed_mps:=3' in procs['fake_robots']['cmd']
    assert 'speed_mps:=1.0' in _fleet_fake_procs()['fake_robots']['cmd']
    assert 'pause_mode:=stop' in _fleet_fake_procs()['fake_robots']['cmd']
    assert 'pause_mode:=leg' in _fleet_fake_procs(pause_mode='leg')['fake_robots']['cmd']
    up = _fleet_fake_procs(relay_uplink='true')
    assert 'relay_uplink:=true' in up['fault_injector']['cmd'] and 'uplink_relayed:=true' in up['fake_robots']['cmd']
    assert 'uplink_relayed:=false' in _fleet_fake_procs()['fake_robots']['cmd']


def test_reclaim_and_fallback_timeouts_reach_processes():
    # 연구 1 회수 기준·하이브리드 전환 기준 비교. 기본은 지금 동작(회수 5초, 전환 2초)
    base = _fleet_fake_procs(fleet_mode='hybrid')
    assert 'reclaim_timeout_s:=5.0' in base['fleet_manager']['cmd']
    assert 'standoff:=false' in base['fleet_manager']['cmd']   # 가짜 로봇은 대치 양보를 못 따른다
    assert 'fallback_timeout_s:=2.0' in base['task_auctions']['cmd']
    sets = _fleet_fake_procs(fleet_mode='hybrid', reclaim_timeout_s='40', fallback_timeout_s='6')
    assert 'reclaim_timeout_s:=40' in sets['fleet_manager']['cmd']
    assert 'fallback_timeout_s:=6' in sets['task_auctions']['cmd']


def test_fleet_mode_processes():
    central = _fleet_fake_procs()
    assert 'task_auctions' not in central and 'fleet_manager' in central
    assert 'relay_auction:=false' in central['fault_injector']['cmd']
    assert 'server_node:=fleet_manager server_count:=1' in central['task_generator']['cmd']
    # 분산: 서버 없음, 작업 생성기는 경매 노드 N개를 기다린다 ({num_robots}가 param_sets 안에서 채워진다)
    dec = _fleet_fake_procs(fleet_mode='decentral', num_robots='7')
    assert 'fleet_manager' not in dec
    assert 'count:=7' in dec['task_auctions']['cmd'] and 'fleet_mode:=decentral' in dec['task_auctions']['cmd']
    assert 'relay_auction:=true' in dec['fault_injector']['cmd']
    assert 'server_node:=task_auction server_count:=7' in dec['task_generator']['cmd']
    # 하이브리드: 서버 + 경매 노드, 경매 노드에 fleet_mode:=hybrid
    hyb = _fleet_fake_procs(fleet_mode='hybrid')
    assert 'fleet_manager' in hyb and 'fleet_mode:=hybrid' in hyb['task_auctions']['cmd']
    assert 'server_node:=fleet_manager server_count:=1' in hyb['task_generator']['cmd']
    # --set으로 직접 준 값은 param_sets가 덮어쓰지 않는다
    assert 'relay_auction:=true' in _fleet_fake_procs(relay_auction='true')['fault_injector']['cmd']
    with pytest.raises(ValueError, match='fleet_mode=decentralized'):
        _fleet_fake_procs(fleet_mode='decentralized')


@pytest.mark.parametrize('mode', ['decentral', 'hybrid'])
def test_fleet_mode_runs_after_prerequisites_merge(mode):
    # 선행 PR(#213 작업 생성기 server_count, #215 경매 노드 fleet_mode·하이브리드 폴백)이 들어가 막지 않는다
    procs = _fleet_fake_procs(allow_blocked=False, fleet_mode=mode)
    assert f'fleet_mode:={mode}' in procs['task_auctions']['cmd']
    assert 'task_auctions' not in _fleet_fake_procs(allow_blocked=False)      # central은 그대로


# ---------------------------------------------------------------- 식당 시연 장면 2 (demo_s2a·demo_s2b)
def _demo_procs(name, **sets):
    s = run.load_scenario(name)
    params = apply_param_sets(s, {**s['params'], **sets, 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''},
                              explicit=sets)
    return {p['name']: p for p in render(s['processes'], params) if enabled(p)}


def _own_params(name):
    """Actions가 받는 이름: 장면 파일 자체의 params 절 (extends 값은 안 본다)."""
    import yaml
    return set(yaml.safe_load((Path(run.HERE) / 'scenarios' / f'{name}.yaml').read_text(encoding='utf-8'))['params'])


@pytest.mark.parametrize('name', ['demo_s2a', 'demo_s2b'])
def test_scene2_runs_the_scene_script_instead_of_the_task_generator(name):
    s = run.load_scenario(name)
    assert s['processes'] == run.load_scenario('demo_restaurant')['processes']   # 공통 프로세스 그대로
    procs = _demo_procs(name)
    assert 'task_generator' not in procs
    cmd = procs['scene']['cmd']
    assert cmd.startswith('python3 /repo/tools/harness/demo_scene.py ')
    assert f'/repo/tools/harness/tasks/{name}.yaml' in cmd and '--out /tmp/r/scene.json' in cmd
    assert '--num-robots 5' in cmd
    stack = procs['stack']['cmd']
    assert 'dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine.yaml' in stack     # 식당 기본: 일과 손님
    assert 'staff_file:=none' in stack and 'guest_avoid_peers:=true' in stack
    assert 'num_robots:=5' in stack and 'body:=serving' in stack
    # 측정 bag에 #326 측정 스크립트가 읽는 토픽과 /demo/t0
    for topic in ('/fleet/task_status', '/fleet/robot_states', '/fleet/task_table', '/demo/t0'):
        assert topic in procs['rosbag']['cmd']
    # Actions로 넘길 이름 (켬/끔, 위치추정)이 장면 파일 params에 있다
    assert {'collect_priority', 'fleet_params', 'localization'} <= _own_params(name)


@pytest.mark.parametrize('name', ['demo_s2a', 'demo_s2b'])
def test_scene2_scene_script_is_one_line_to_swap(name):
    # 연우 장면 스크립트로 바꿀 때 장면 파일의 scene_script 한 줄만 바꾼다 (같은 인자를 받는 명령)
    assert 'scene_script' in _own_params(name)
    cmd = _demo_procs(name, scene_script='python3 /repo/tools/harness/other_scene.py')['scene']['cmd']
    assert cmd.startswith(f'python3 /repo/tools/harness/other_scene.py /repo/tools/harness/tasks/{name}.yaml ')
    assert 'scene' not in _demo_procs(name, scene_script='')        # 비우면 안 띄운다


def _stack_launch_args(procs):
    # ros2를 대역 함수로 바꿔 실제 실행 없이 셸 확장 후 전달될 인자를 검사한다.
    stub = 'ros2() { if [ "$1" = pkg ]; then printf /mock; else printf "%s\\n" "$@"; fi; }; '
    return subprocess.check_output(['bash', '-c', stub + procs['stack']['cmd']], text=True).splitlines()


def test_scene2_act1_on_off_is_collect_priority_only():
    on, off = _demo_procs('demo_s2a', collect_priority='200'), _demo_procs('demo_s2a', collect_priority='100')
    assert '--set collect_priority=200' in on['scene']['cmd'] and '--set collect_priority=100' in off['scene']['cmd']
    assert on['stack']['cmd'] == off['stack']['cmd']
    assert not any(arg.startswith('fleet_params_file:=') for arg in _stack_launch_args(on))  # aging은 둘 다 끔


def test_scene2_act2_on_off_is_aging_only():
    on = _demo_procs('demo_s2b', fleet_params='fleet_manager_restaurant.yaml')
    off = _demo_procs('demo_s2b')
    assert 'fleet_params_file:=fleet_manager_restaurant.yaml' in _stack_launch_args(on)
    assert not any(arg.startswith('fleet_params_file:=') for arg in _stack_launch_args(off))
    assert on['scene']['cmd'] == off['scene']['cmd']


def test_scene2_localization_can_be_ground_truth():
    assert 'localization:=ground_truth' in _demo_procs('demo_s2a', localization='ground_truth')['stack']['cmd']
    assert 'localization:=amcl' in _demo_procs('demo_s2b')['stack']['cmd']


def test_restaurant_default_guests_follow_routines():
    # 식당 기본(demo_restaurant → 스모크, 장면 2): 일과 손님을 혼잡도에 세고, 세지 않는 사람은 띄우지 않는다
    for name in ('demo_restaurant', 'demo_smoke'):
        stack = _demo_procs(name)['stack']['cmd']
        assert 'dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine.yaml' in stack and 'staff_file:=none' in stack


def test_scene12_runs_its_scene_script_with_the_standing_crowd():
    procs = _demo_procs('demo_s12')
    assert 'task_generator' not in procs
    assert procs['scene']['cmd'].startswith(
        'python3 /repo/tools/harness/demo_scene.py /repo/tools/harness/tasks/demo_s12.yaml ')
    stack = procs['stack']['cmd']
    # 손님은 1-1과 같다: 일과 손님 20명(기본 10 + 몰림 10)을 한 파일로 띄워 모두 혼잡도에 센다
    assert 'dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine_peak.yaml' in stack
    assert 'staff_file:=none' in stack
    assert 'robots_restaurant_s12.yaml' in stack
    assert {'scene_script', 'congestion_filter', 'guests', 'staff', 'localization'} <= _own_params('demo_s12')
    on = _demo_procs('demo_s12', congestion_filter='keepout', localization='ground_truth')['stack']['cmd']
    assert 'congestion_filter:=keepout' in on and 'localization:=ground_truth' in on


def test_scene11_runs_its_scene_script_and_on_off_is_cost_fn_only():
    procs = _demo_procs('demo_s11')
    assert 'task_generator' not in procs
    assert procs['scene']['cmd'].startswith(
        'python3 /repo/tools/harness/demo_scene.py /repo/tools/harness/tasks/demo_s11.yaml ')
    stack = procs['stack']['cmd']
    assert 'robots_restaurant_s11.yaml' in stack and 'dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine_peak.yaml' in stack
    # 일과 손님 20명(기본 10 + 몰림 10)을 한 파일로 띄워 모두 혼잡도에 센다. 세지 않는 사람은 없다. 손님끼리도 본다
    assert 'staff_file:=none' in stack and 'guest_avoid_peers:=true' in stack
    assert 'localization:=ground_truth' in stack                    # 녹화 전용
    assert procs['cameras']['cmd'].endswith('cameras:=top_west')   # 눈높이 west·stalls는 가려져 뺐다 (#348)
    for topic in ('/fleet/task_table', '/fleet/robot_states', '/fleet/congestion', '/demo/t0'):
        assert topic in procs['rosbag']['cmd']                      # tools/demo/compose.py가 읽는 토픽
    assert {'scene_script', 'cost_fn', 'cameras', 'localization'} <= _own_params('demo_s11')
    on, off = _demo_procs('demo_s11', cost_fn='congestion'), _demo_procs('demo_s11', cost_fn='euclidean')
    assert 'cost_fn:=congestion' in on['stack']['cmd']
    assert on['stack']['cmd'].replace('cost_fn:=congestion', 'cost_fn:=euclidean') == off['stack']['cmd']
    assert on['scene']['cmd'] == off['scene']['cmd']


@pytest.mark.parametrize('name', ['demo_smoke'])
def test_other_demo_scenes_keep_the_task_generator(name):
    procs = _demo_procs(name)
    assert 'task_generator' in procs and 'scene' not in procs
    # 시연 설정 (12/4 연우 결정): 식당 aging + 수시 충전 + 대치 양보. demo_restaurant 기본은 끔이라 이 파일이 켠다
    assert 'fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml,fleet_manager_restaurant_standoff.yaml' in _stack_launch_args(procs)


def test_restaurant_soak_records_location_error_per_robot():
    # #403 리뷰: 4시간 운용에서 위치를 잃어 선 로봇을 주행 문제와 가르려고 로봇마다 amcl_pose를 정답과 견준다.
    # 정답을 0.1 s 간격으로만 받아 이 노드가 메모리 누수 판정을 흐리지 않게 한다
    s = run.load_scenario('restaurant_soak')
    params = {**s['params'], 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''}
    procs = {p['name']: p for p in render(s['processes'], params)}
    robots = [f'amr_{i:02d}' for i in range(1, int(s['params']['num_robots']) + 1)]
    for r in robots:
        p = procs[f'eval_amcl_{r}']
        for arg in (f'__ns:=/{r}', f'robot:={r}', 'estimate_topic:=amcl_pose', 'estimate_type:=pose',
                    'map_origin_in_world:=[0.0, 0.0, 0.0]', f'output_dir:=/tmp/r/{r}/eval_amcl',
                    'gt_min_interval_s:=0.1', 'max_gap:=0.15'):
            assert arg in p['cmd'], (r, arg)
        assert p['stop_first'] and p['wait_files'] == [f'/tmp/r/{r}/eval_amcl/localization_summary.json']
    # 보간 간격이 정답 간격보다 넓어야 짝이 지어진다
    assert float(s['params']['loc_max_gap_s']) > float(s['params']['loc_gt_interval_s'])
    assert s['params']['localization'] == 'amcl'


def test_restaurant_soak_mppi_records_mppi_measurement_topics():
    # MPPI 측정(12/2): restaurant_soak과 같은 스택을 짧게(300 s) 돌리고, bag 정규식이 평활 전·후 명령·정답 위치·
    # /fleet/robot_states를 잡는지 정규식을 직접 맞춰 본다 (ros2 bag record -e는 토픽 이름 전체에 regex search)
    import re
    import shlex
    s = run.load_scenario('restaurant_soak_mppi')
    params = apply_param_sets(s, {**s['params'], 'run_dir': '/tmp/r', 'seed': 1, 'repeat': 0, 'label': ''})
    procs = {p['name']: p for p in render(s['processes'], params)}
    assert int(s['params']['num_robots']) == 5 and int(s['params']['duration_s']) == 300
    stack = procs['stack']['cmd']
    for arg in ('num_robots:=5', 'localization:=amcl', 'body:=serving', 'world:=restaurant.sdf', 'nav2:=true'):
        assert arg in stack, arg
    # 기동 확인에 평활기(식당 MPPI 사슬)가 들어 있다
    assert any('velocity_smoother' in c for c in s['processes'][0]['ready_cmds'])
    argv = shlex.split(procs['rosbag']['cmd'])
    pattern = re.compile(argv[argv.index('-e') + 1])
    wanted = ['/fleet/robot_states', '/clock'] + [
        f'/amr_{i:02d}/{t}' for i in range(1, 6)
        for t in ('cmd_vel_controller', 'cmd_vel_nav', 'cmd_vel', 'ground_truth/odom', 'local_costmap/costmap',
                  'plan', 'scan', 'safety/status')]
    for topic in wanted:
        assert pattern.search(topic), topic
    for topic in ('/amr_01/odom', '/amr_01/camera/image_raw', '/amr_01/cmd_vel_zone_limited',
                  '/amr_01/local_costmap/costmap_updates', '/dynamic_obstacles/g1/ground_truth/odom'):
        assert not pattern.search(topic), topic


def test_demo_setting_switches_are_on_only_in_demo_and_kiosk_scenes():
    # 시연 설정(대치 양보 + 구역 클라이언트 + 배달 뒤 복귀·정차 자리 + 식당 스테이션)은 시연 3·키오스크·스모크만 켠다.
    # demo_restaurant 기본과 그것을 물려받는 혼잡도·우선순위 장면(1-1·1-2·2a·2b)은 끔: 기존 측정 조건 그대로
    for name in ('demo_s3', 'demo_s3_story', 'demo_s3_live', 'demo_smoke', 'kiosk_smoke', 'kiosk_handoff'):
        args = _stack_launch_args(_demo_procs(name))
        for want in ('zone_client:=true', 'zones_file:=/repo/experiments/restaurant_headon/zones_none.yaml',
                     'idle_return_s:=10.0', 'standing_radius_m:=0.5', 'stations_file:=stations_restaurant.yaml'):
            assert want in args, (name, want)
        assert any(a.startswith('fleet_params_file:=') and a.endswith('fleet_manager_restaurant_standoff.yaml')
                   for a in args), name
    for name in ('demo_restaurant', 'demo_s11', 'demo_s12', 'demo_s2a', 'demo_s2b'):
        args = _stack_launch_args(_demo_procs(name))
        for want in ('zone_client:=false', 'idle_return_s:=0', 'standing_radius_m:=0'):
            assert want in args, (name, want)
        assert not any('standoff' in a or a.startswith('stations_file:=') for a in args), name
    # 구역 허가를 켜면 구역 클라이언트도 켜지고 식당 구역 파일을 쓴다
    args = _stack_launch_args(_demo_procs('demo_restaurant', permit_zones='true'))
    assert 'zone_client:=true' in args and any(a.endswith('zones_restaurant.yaml') for a in args)


def test_scene3_story_on_off_is_fleet_params_only_and_story_switches_reach_stack():
    # GCP 워크플로는 장면 파일 자체 params만 받는다: 켬/끔을 바꾸는 fleet_params가 여기 있어야 한다 (12/5 새 눈)
    assert {'fleet_params', 'realism', 'bt_params', 'guests', 'look', 'robot_status', 'duration_s'} <= _own_params('demo_s3_story')
    on = _demo_procs('demo_s3_story', fleet_params='fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml,fleet_manager_restaurant_standoff.yaml')
    off = _demo_procs('demo_s3_story', fleet_params='fleet_manager_restaurant.yaml,fleet_manager_restaurant_standoff.yaml')
    args = _stack_launch_args(on)
    for want in ('realism:=handoff,staff,kiosk,staffidle=tidy', 'look:=realistic', 'robot_status:=true',
                 'bt_params_file:=amr_bt_battery_demo_s3.yaml,amr_bt_handoff.yaml',
                 'fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml,fleet_manager_restaurant_standoff.yaml'):
        assert want in args, want
    assert any('dynamic_obstacles_restaurant_routine_demo3.yaml' in a for a in args)
    off_args = _stack_launch_args(off)
    assert [a for a in args if not a.startswith('fleet_params_file:=')] == \
        [a for a in off_args if not a.startswith('fleet_params_file:=')]
    assert 'fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_restaurant_standoff.yaml' in off_args


def test_seated_guest_look_switches_are_off_except_scene3_story():
    # 앉은 손님 의자 자리 그리기(라이다 정강이 점 최대 약 11 cm 옮김)·lively는 기본 끔, 시연 3 이야기 판에서만 켠다
    # (12/5 총괄 안전 새 눈: handoff 판이면 저절로 켜지던 것 → 시연 스위치는 시나리오 한 곳)
    on = _stack_launch_args(_demo_procs('demo_s3_story'))
    assert 'guest_seat_snap:=true' in on and 'guest_lively:=true' in on
    for name in ('demo_restaurant', 'demo_s3'):
        args = _stack_launch_args(_demo_procs(name))
        assert 'guest_seat_snap:=false' in args and 'guest_lively:=false' in args, name


def test_live_demo_only_flips_the_live_switches():
    """실시간 시연(demo_s3_live)은 이야기 판에 실시간 스위치만 켠다 — 나머지 장면·설정은 같아야 한다 (12/06)."""
    story, live = _demo_procs('demo_s3_story'), _demo_procs('demo_s3_live')
    s_cmd, l_cmd = story['stack']['cmd'], live['stack']['cmd']
    assert 'gui:=false estop_button:=false $(test -n "" && echo physics_step:=)' in s_cmd   # 빈 값 = launch에 안 넘김
    assert 'gui:=true estop_button:=false $(test -n "0.002" && echo physics_step:=0.002)' in l_cmd
    assert l_cmd.replace('gui:=true', 'gui:=false').replace('"0.002" && echo physics_step:=0.002', '"" && echo physics_step:=') == s_cmd
    assert 'cameras' in story and 'cameras' not in live and 'camera_bag' not in live
    # RViz 1안(12/06 연우)과 그 화면 노드는 실시간 판에서만 같이 켜진다
    assert 'rviz' not in story and 'demo_panel' not in story
    assert live['rviz']['cmd'].startswith('rviz2 -d /repo/tools/demo/rviz/live_right.rviz ')
    assert live['demo_panel']['cmd'] == 'python3 /repo/tools/demo/live_panel.py'
    assert (Path(run.HERE).parents[1] / 'tools/demo/rviz/live_right.rviz').is_file()
    off = _demo_procs('demo_s3_live', rviz_config='')
    assert 'rviz' not in off and 'demo_panel' not in off
    assert set(story) - {'cameras', 'camera_bag'} == set(live) - {'rviz', 'demo_panel'}
    # docker_run.sh는 extends를 안 따라가고 이 파일의 packages: 줄만 읽는다
    assert 'packages: amr_bringup' in (Path(run.HERE) / 'scenarios/demo_s3_live.yaml').read_text()
