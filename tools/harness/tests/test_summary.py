"""실행 폴더 요약 (ROS 없이). 가짜 실행 폴더를 만들어 묶기·실패 제외·KPI 판정을 본다."""

import csv
import json
import shutil
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from harness.runner import fault_meta, render  # noqa: E402
from harness.summary import (avoidance_metrics, contact_metrics, detection_metrics, fleet_metrics,  # noqa: E402
                             kidnap_metrics, kpi_verdict, nav_kpi_metrics, nav_metrics, summarize, to_markdown,
                             tracking_metrics)


def make_run(root: Path, name: str, scenario='loc_basic', label='', outcome='completed', rmse=0.02):
    run = root / name
    (run / 'eval_ekf').mkdir(parents=True)
    (run / 'meta.json').write_text(json.dumps(
        {'scenario': scenario, 'label': label, 'outcome': outcome, 'real_time_factor': 1.0}))
    seg = {'n': 500, 'rmse': rmse, 'mean': rmse, 'max': rmse * 2}
    (run / 'eval_ekf' / 'localization_summary.json').write_text(json.dumps(
        {'robot': 'amr_01', 'segments': {'stationary': seg, 'straight': seg, 'rotation': None}}))
    return run


def test_groups_by_label_and_excludes_failed(tmp_path):
    runs = [make_run(tmp_path, f'a{i}', rmse=0.02 + 0.001 * i) for i in range(5)]
    runs += [make_run(tmp_path, f'b{i}', label='q01', rmse=0.04) for i in range(3)]
    runs.append(make_run(tmp_path, 'a_fail', outcome='timeout', rmse=9.0))
    s = summarize(runs)
    assert set(s) == {'loc_basic', 'loc_basic/q01'}
    a = s['loc_basic']
    assert len(a['runs']) == 5 and a['failed'] == [{'run_id': 'a_fail', 'outcome': 'timeout'}]
    m = a['metrics']['loc.amr_01.eval_ekf.stationary.rmse']
    assert m['n'] == 5 and m['mean'] == pytest.approx(0.022)
    assert m['kpi'] == 'PASS'
    # 0.04 m는 정지 KPI 3 cm를 넘고 직진 5 cm 안이다
    b = s['loc_basic/q01']['metrics']
    assert b['loc.amr_01.eval_ekf.stationary.rmse']['kpi'] == 'FAIL'
    assert b['loc.amr_01.eval_ekf.straight.rmse']['kpi'] == 'PASS'
    md = to_markdown(s)
    assert '## loc_basic/q01' in md and '실패 1회' in md


def test_kpi_verdict_marginal():
    # 평균은 기준 안이지만 CI 상한이 넘으면 MARGINAL
    assert kpi_verdict('loc.amr_01.est.stationary.rmse', 0.029, 0.033) == 'MARGINAL'
    assert kpi_verdict('loc.amr_01.est.stationary.max', 0.5, 0.6) is None


def test_fleet_metrics(tmp_path):
    with (tmp_path / 'fleet_latency.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['topic', 'robot', 'key', 'send_time', 'recv_time', 'latency_ms', 'delivered'])
        w.writerow(['heartbeat', 'amr_01', '1:0', '1.0', '1.2', '200.0', '1'])
        w.writerow(['heartbeat', 'amr_02', '1:0', '1.0', '', '', '0'])
        w.writerow(['heartbeat', 'amr_01', '1:9', '99.0', '', '', ''])   # 관측 마감 뒤: 판정 안 함
    with (tmp_path / 'response_time.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['cmd_time', 'response_time', 'latency_ms', 'robot', 'task_id', 'latency_sim_ms',
                    'assignment_id', 'ack_time', 'ack_rtt_ms', 'resends'])
        w.writerow(['1.0', '', '', 'amr_01', 't1', '', '1', '1.25', '250.0', '0'])
        w.writerow(['2.0', '', '', 'amr_02', 't2', '', '2', '', '', '5'])
    m = fleet_metrics(tmp_path)
    assert m['fleet.loss_rate'] == pytest.approx(0.5)
    assert m['fleet.latency_ms.mean'] == pytest.approx(200.0)
    assert m['fleet.ack_rate'] == pytest.approx(0.5)
    assert m['fleet.resends.mean'] == pytest.approx(2.5)
    assert 'fleet.response_ms.mean' not in m   # 가짜 로봇: odom 없음


def test_i12_verdict(tmp_path):
    def run(name, scenario, lost, latency, commands=True):
        d = tmp_path / name
        d.mkdir()
        (d / 'meta.json').write_text(json.dumps({'scenario': scenario, 'outcome': 'completed',
                                                 'fault': {'delay_ms': 100.0, 'loss_pct': 5.0}}))
        with (d / 'fleet_latency.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['topic', 'robot', 'key', 'send_time', 'recv_time', 'latency_ms', 'delivered'])
            for i in range(100):
                if i < lost:
                    w.writerow(['heartbeat', 'amr_01', f'1:{i}', '1.0', '', '', '0'])
                else:   # 재전송으로 늦게 닿은 하나가 평균을 끌어올려도 중앙값은 그대로
                    w.writerow(['heartbeat', 'amr_01', f'1:{i}', '1.0', '1.1', '3000.0' if i == 99 else latency, '1'])
        with (d / 'response_time.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['cmd_time', 'response_time', 'latency_ms', 'robot', 'task_id', 'latency_sim_ms',
                        'assignment_id', 'ack_time', 'ack_rtt_ms', 'resends'])
            if commands:
                w.writerow(['1.0', '', '', 'amr_01', 't1', '', '1', '1.25', '250.0', '1'])
        return d
    ok = summarize([run(f'ok{i}', 'fleet_i12', 5, '101.0') for i in range(3)])['fleet_i12']['metrics']
    assert ok['i12.loss_err_pp']['mean'] == pytest.approx(0.0)
    assert ok['i12.latency_err_ms']['mean'] == pytest.approx(1.0)
    assert all(ok[k]['kpi'] == 'PASS' for k in ('i12.loss_err_pp', 'i12.latency_err_ms', 'i12.ack_rate'))
    bad = summarize([run(f'bad{i}', 'fleet_i12', 10, '120.0') for i in range(3)])['fleet_i12']['metrics']
    assert bad['i12.loss_err_pp']['kpi'] == 'FAIL' and bad['i12.latency_err_ms']['kpi'] == 'FAIL'
    # 명령이 0건인 실행이 있으면 Ack 비율 0으로 FAIL (빼고 나머지로 PASS를 주지 않는다)
    runs = [run(f'ack{i}', 'fleet_i12', 5, '101.0', commands=i > 0) for i in range(3)]
    assert summarize(runs)['fleet_i12']['metrics']['i12.ack_rate']['kpi'] == 'FAIL'
    # 지연을 못 잰 실행이 있으면 보류, 모든 실행에서 못 재도 지표를 남겨 보류
    runs = [run(f'lat{i}', 'fleet_i12', 100 if i == 0 else 5, '101.0') for i in range(3)]
    lat = summarize(runs)['fleet_i12']['metrics']['i12.latency_err_ms']
    assert 'kpi' not in lat and lat['kpi_note'] == '보류 (값 없는 실행 1회)'
    lost = summarize([run(f'lost{i}', 'fleet_i12', 100, '101.0') for i in range(3)])['fleet_i12']['metrics']
    assert lost['i12.latency_err_ms'] == {'n': 0, 'mean': None, 'std': None, 'min': None, 'max': None,
                                          'ci_low': None, 'ci_high': None, 'kpi_note': '보류 (값 없는 실행 3회)'}
    assert '보류 (값 없는 실행 1회)' in to_markdown(summarize([run('lost9', 'fleet_i12', 100, '101.0')]))
    # 연구 1 fleet_fake 실행에는 I12 지표를 만들지 않는다
    other = summarize([run('fake0', 'fleet_fake', 5, '101.0')])['fleet_fake']['metrics']
    assert not any(k.startswith('i12.') for k in other)


def test_render_and_fault_meta():
    params = {'run_dir': '/r/x', 'seed': 3}
    assert render({'cmd': 'a {seed} {run_dir}/f', 'l': ['{seed}']}, params) == {'cmd': 'a 3 /r/x/f', 'l': ['3']}
    assert fault_meta({}) is None
    f = fault_meta({'delay_ms': '200', 'loss_pct': '5'})
    assert f == {'delay_ms': 200.0, 'loss_pct': 5.0, 'direction': 'server_to_robot',
                 'kill_at_s': -1.0, 'restart_after_s': -1.0, 'kill_robot': 'none', 'kill_robot_at_s': -1.0}
    f = fault_meta({'delay_ms': '0', 'kill_robot': 'amr_03', 'kill_robot_at_s': '120'})
    assert (f['kill_robot'], f['kill_robot_at_s']) == ('amr_03', 120.0)
    # 연구 1 비교군: fleet_fake fleet_mode·relay_auction (index.csv relay_auction 열). 'false' 문자열은 False
    f = fault_meta({'delay_ms': '0', 'fleet_mode': 'decentral', 'relay_auction': 'true'})
    assert (f['fleet_mode'], f['relay_auction']) == ('decentral', True)
    assert fault_meta({'delay_ms': '0', 'relay_auction': 'false'})['relay_auction'] is False


def test_fault_meta_extended_conditions():
    """확장 조건 params가 있는 시나리오(fleet_fake)만 allow_out_of_spec·blackout을 남긴다."""
    base = {'delay_ms': '100', 'loss_pct': '30', 'allow_out_of_spec': 'true', 'blackout_s': '0'}
    f = fault_meta(base)
    assert (f['loss_pct'], f['allow_out_of_spec']) == (30.0, True) and 'blackout' not in f
    f = fault_meta({**base, 'blackout_s': '3', 'blackout_at_s': '60', 'blackout_period_s': '120',
                    'blackout_robot': 'amr_03'})
    assert f['blackout'] == {'at_s': 60.0, 'duration_s': 3.0, 'period_s': 120.0, 'robot': 'amr_03', 'mode': 'delay'}
    # YAML false가 문자열 'False'로 렌더링돼도 거짓
    assert fault_meta({'delay_ms': '0', 'allow_out_of_spec': 'False'})['allow_out_of_spec'] is False


def test_fleet_task_and_recovery_metrics(tmp_path):
    run = tmp_path / 'r'
    run.mkdir()
    (run / 'task_outcomes.csv').write_text(
        'task_id,request_time,first_assign_time,robots,final_state,end_time\n'
        't1,0,1,amr_01,COMPLETED,8\nt2,10,11,amr_01 amr_02,COMPLETED,40\nt3,50,,,,\nt4,51,52,amr_03,,\n')
    m = fleet_metrics(run)
    assert (m['fleet.tasks_requested'], m['fleet.tasks_completed'], m['fleet.task_completion_rate']) == (4, 2, 0.5)
    assert m['fleet.throughput_per_min'] == pytest.approx(3.0)     # 완료 2건 / 첫 요청 0초~마지막 완료 40초
    assert 'fleet.reclaimed_tasks' not in m      # 로봇 장애 없는 실행
    assert 'fleet.duplicate_tasks' not in m      # runners 열이 없는 옛 결과
    # 시뮬레이션 시각 열이 있으면 처리량은 그 시계로 (RTF 0.5: 실제 40 s = 시뮬레이션 20 s → 2건/20 s)
    (run / 'task_outcomes.csv').write_text(
        'task_id,request_time,first_assign_time,robots,final_state,end_time,request_sim,end_sim\n'
        't1,0,1,amr_01,COMPLETED,8,0,4\nt2,10,11,amr_01,COMPLETED,40,5,20\n')
    assert fleet_metrics(run)['fleet.throughput_per_min'] == pytest.approx(6.0)

    (run / 'task_outcomes.csv').write_text(
        'task_id,request_time,first_assign_time,robots,final_state,end_time,runners\n'
        't1,0,1,amr_01,COMPLETED,8,amr_01\nt2,10,11,amr_02,COMPLETED,40,amr_03 amr_02\nt3,50,,,,,\n')
    assert fleet_metrics(run)['fleet.duplicate_tasks'] == 1
    assert 'fleet.fallbacks' not in fleet_metrics(run)

    (run / 'fleet_modes.csv').write_text(
        'robot,mode,start_time,end_time,duration_s\n'
        'amr_01,central,1,100,99.000\namr_03,central,1,40.5,39.500\namr_03,decentral,40.5,75,34.500\n'
        'amr_03,central,75,100,25.000\n')
    m = fleet_metrics(run)
    assert (m['fleet.fallbacks'], m['fleet.decentral_s']) == (1, 34.5)

    (run / 'recovery.csv').write_text(
        'robot,kill_time,task_id,reassign_time,reassigned_robot,recovery_s,completed\n'
        'amr_01,15,t2,21,amr_02,6.000,1\namr_01,15,t9,,,,0\n')
    m = fleet_metrics(run)
    assert m['fleet.reclaimed_tasks'] == 2
    assert (m['fleet.recovery_s.mean'], m['fleet.recovery_s.max']) == (6.0, 6.0)
    assert m['fleet.reclaimed_completed_rate'] == 0.5

    (run / 'recovery.csv').write_text('robot,kill_time,task_id,reassign_time,reassigned_robot,recovery_s,completed\n'
                                      'amr_03,15,,,,,\n')       # 놀던 로봇이 죽음
    m = fleet_metrics(run)
    assert m['fleet.reclaimed_tasks'] == 0 and 'fleet.recovery_s.mean' not in m

    (run / 'task_outcomes.csv').write_text('task_id,request_time,first_assign_time,robots,final_state,end_time\n'
                                           't1,0,1,amr_01,,\n')            # 끝난 작업이 없으면 처리량 없음
    assert 'fleet.throughput_per_min' not in fleet_metrics(run)


def write_nav(root: Path, name: str, **result) -> Path:
    run = root / name
    run.mkdir()
    (run / 'nav_result.json').write_text(json.dumps(result))
    return run


def test_nav_metrics(tmp_path):
    # 성공: 도착 시간이 arrival_s(성공만)·reached_s(Nav2 도착 모두) 둘 다. 값이 없는 지표는 뺀다
    ok = write_nav(tmp_path, 'ok', result='succeeded', success=True, collision=False, reached_s=12.5,
                   arrival_s=12.5, min_obstacle_m=None, path_length_m=3.4, cte_mean_m=0.02, cte_max_m=0.08)
    assert nav_metrics(ok) == {'nav.success': 1.0, 'nav.arrival_s': 12.5, 'nav.reached_s': 12.5,
                               'nav.path_length_m': 3.4, 'nav.cte_mean_m': 0.02, 'nav.cte_max_m': 0.08}
    # 충돌했지만 Nav2는 도착: reached_s만, arrival_s 평균에는 안 섞인다 (#145 민지 리뷰)
    hit = write_nav(tmp_path, 'hit', result='succeeded', success=False, collision=True, reached_s=39.5,
                    arrival_s=39.5, min_obstacle_m=0.0, path_length_m=4.4)
    m = nav_metrics(hit)
    assert m['nav.success'] == 0.0 and m['nav.reached_s'] == 39.5 and 'nav.arrival_s' not in m
    # reached_s가 없는 옛 결과: result가 succeeded면 arrival_s를 Nav2 도착 시간으로 본다
    old = write_nav(tmp_path, 'old', result='succeeded', success=False, arrival_s=7.2, min_obstacle_m=0.0)
    m = nav_metrics(old)
    assert m['nav.reached_s'] == 7.2 and 'nav.arrival_s' not in m
    # 도착 못 함
    bad = write_nav(tmp_path, 'bad', result='aborted', success=False, arrival_s=None, min_obstacle_m=0.12,
                    path_length_m=1.0)
    assert nav_metrics(bad) == {'nav.success': 0.0, 'nav.min_obstacle_m': 0.12, 'nav.path_length_m': 1.0}
    assert nav_metrics(tmp_path / 'none') == {}


def test_kidnap_metrics_success_rate(tmp_path):
    def trial(name, **k):
        run = tmp_path / name
        (run / 'kidnap').mkdir(parents=True)
        (run / 'meta.json').write_text(json.dumps({'scenario': 'kidnap', 'label': 'near', 'outcome': 'completed'}))
        (run / 'kidnap' / 'kidnap.json').write_text(json.dumps(k))
        return run

    ok = dict(error=None, success=True, detected=True, recovered=True, detect_s=1.5, recover_s=9.5, false_alarms=0)
    lost = dict(error=None, success=False, detected=True, recovered=False, detect_s=2.0, recover_s=None, false_alarms=0)
    runs = [trial('r0', **ok), trial('r1', **ok), trial('r2', **lost), trial('r3', error='set_pose 실패'),
            trial('r4', **{**ok, 'valid': False})]   # 순간 이동 때 이미 복구 중 → 분모에서 뺌
    assert kidnap_metrics(runs[0]) == {'kidnap.valid': 1.0, 'kidnap.success': 1.0, 'kidnap.detected': 1.0,
                                       'kidnap.recovered': 1.0, 'kidnap.late_recovered': 0.0,
                                       'kidnap.false_alarms': 0.0, 'kidnap.detect_s': 1.5, 'kidnap.recover_s': 9.5}
    assert 'kidnap.recover_s' not in kidnap_metrics(runs[2])
    assert kidnap_metrics(runs[3]) == {}   # 시험이 안 된 실행은 성공률 분모에서 뺀다
    assert kidnap_metrics(runs[4]) == {'kidnap.valid': 0.0}
    m = summarize(runs)['kidnap/near']['metrics']
    assert m['kidnap.success']['n'] == 3
    assert m['kidnap.success']['mean'] == pytest.approx(2 / 3)
    assert m['kidnap.recover_s']['n'] == 2


def _csv(path, header, rows):
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def test_fleet_stack_metrics(tmp_path):
    # 응답 시간 두 기준, 작업 시간·이동 거리, 구역 대기·교착, 정체 (fleet_stack 시나리오의 지표 파일)
    _csv(tmp_path / 'response_time.csv',
         ['cmd_time', 'response_time', 'latency_ms', 'robot', 'task_id', 'latency_sim_ms', 'assignment_id',
          'ack_time', 'ack_rtt_ms', 'resends', 'recv_time', 'latency_recv_ms'],
         [['1.0', '1.3', '300.0', 'amr_01', 't1', '', '1', '1.2', '200.0', '0', '1.1', '200.0'],
          ['2.0', '2.25', '250.0', 'amr_02', 't2', '', '2', '2.2', '200.0', '0', '2.1', '150.0']])
    _csv(tmp_path / 'task_outcomes.csv',
         ['task_id', 'request_time', 'first_assign_time', 'robots', 'final_state', 'end_time', 'task_time_s',
          'distance_m'],
         [['t1', '0', '1', 'amr_01', 'COMPLETED', '100', '100.0', '40.0'],
          ['t2', '0', '2', 'amr_02', 'COMPLETED', '60', '60.0', '20.0'],
          ['t3', '0', '', '', '', '', '', '']])
    _csv(tmp_path / 'zone_waits.csv',
         ['robot', 'zone', 'request_id', 'request_time', 'grant_time', 'wait_s', 'outcome', 'release_time'],
         [['amr_01', 'narrow_01', '1', '0', '5', '5.0', 'granted', '20'],
          ['amr_02', 'narrow_01', '1', '0', '', '45.0', 'waiting', ''],
          ['amr_03', 'narrow_02', '1', '0', '', '0.0', 'rejected', ''],
          ['amr_04', 'narrow_02', '2', '0', '1', '0.0', 'revoked', '9']])
    _csv(tmp_path / 'stalls.csv', ['robot', 'task_id', 'phase', 'start_time', 'end_time', 'duration_s', 'with'], [])
    m = fleet_metrics(tmp_path)
    assert m['fleet.response_ms.mean'] == pytest.approx(275.0)
    assert m['fleet.response_recv_ms.mean'] == pytest.approx(175.0)
    assert (m['fleet.task_time_s.mean'], m['fleet.distance_m.total']) == (pytest.approx(80.0), pytest.approx(60.0))
    assert (m['fleet.zone_requests'], m['fleet.zone_long_waits']) == (4, 1)
    assert (m['fleet.deadlock_rejects'], m['fleet.deadlock_revokes']) == (1, 1)
    assert m['fleet.stalls'] == 0 and m['fleet.stalls_paired'] == 0 and 'fleet.stall_s.max' not in m
    # 마주친 두 대 + 혼자 막힌 한 대
    _csv(tmp_path / 'stalls.csv', ['robot', 'task_id', 'phase', 'start_time', 'end_time', 'duration_s', 'with'],
         [['amr_02', 't9', 'move_to_dropoff', '0', '134', '134.0', 'amr_05'],
          ['amr_05', 't13', 'move_to_pickup', '1', '129', '128.0', 'amr_02'],
          ['amr_01', 't1', 'move_to_pickup', '0', '66', '66.0', '']])
    _csv(tmp_path / 'standoffs.csv', ['time', 'robot', 'direction', 'yield_to'],
         [['50', 'amr_05', 'back', 'amr_02'], ['73', 'amr_05', 'back', 'amr_02']])
    m2 = fleet_metrics(tmp_path)
    assert (m2['fleet.stalls'], m2['fleet.stalls_paired'], m2['fleet.stall_s.max']) == (3, 2, 134.0)
    assert m2['fleet.standoff_yields'] == 2 and 'fleet.standoff_yields' not in m
    # KPI: 시뮬레이션 시간 200 ms 안 (실제 시간 값은 판정하지 않는다, #274), 장기 대기 1건은 FAIL, 정체 0건은 PASS
    assert kpi_verdict('fleet.response_sim_ms.mean', 175.0, 190.0) == 'PASS'
    assert kpi_verdict('fleet.response_sim_ms.mean', 230.0, 250.0) == 'FAIL'
    assert kpi_verdict('fleet.response_ms.mean', 400.0, 450.0) is None
    assert kpi_verdict('fleet.response_recv_ms.mean', 300.0, 350.0) is None
    assert kpi_verdict('fleet.zone_long_waits', 1.0, 1.0) == 'FAIL'
    assert kpi_verdict('fleet.stalls', 0.0, 0.0) == 'PASS'
    # 교착을 일부러 만드는 시나리오에서는 판정하지 않는다
    assert kpi_verdict('fleet.zone_long_waits', 1.0, 1.0, scenario='fleet_deadlock') is None
    assert kpi_verdict('fleet.response_sim_ms.mean', 175.0, 190.0, scenario='fleet_deadlock') == 'PASS'


def _stack_run(root, name, n, latency_ms=150.0, scenario='fleet_stack'):
    """응답 시간 n건 (그중 1건은 명령 순간 움직이던 로봇) + 움직임을 못 찾은 명령 1건."""
    run = root / name
    run.mkdir()
    (run / 'meta.json').write_text(json.dumps({'scenario': scenario, 'label': '', 'outcome': 'completed'}))
    rows = [['1.0', '1.2', f'{latency_ms}', 'amr_01', f't{i}', '120.0', str(i), '', '', '0', '1.1',
             f'{latency_ms - 50}', '1' if i == 0 else '0'] for i in range(n)]
    rows.append(['9.0', '', '', 'amr_02', 'tx', '', '99', '', '', '0', '', '', ''])
    _csv(run / 'response_time.csv',
         ['cmd_time', 'response_time', 'latency_ms', 'robot', 'task_id', 'latency_sim_ms', 'assignment_id',
          'ack_time', 'ack_rtt_ms', 'resends', 'recv_time', 'latency_recv_ms', 'moving_at_cmd'], rows)
    return run


def test_response_extras_and_min_samples(tmp_path):
    m = fleet_metrics(_stack_run(tmp_path, 'one', 4))
    assert m['fleet.response_sim_ms.mean'] == pytest.approx(120.0)
    assert m['fleet.response_coverage'] == pytest.approx(4 / 5)
    assert m['fleet.response_moving_at_cmd'] == 1
    # 실행 3회 × 움직임 20건 = 60건이면 판정, 2회 × 20건 = 40건이면 보류 (명세서 "50회 이상")
    enough = summarize([_stack_run(tmp_path, f'a{i}', 20) for i in range(3)])['fleet_stack']['metrics']
    assert enough['fleet.response_sim_ms.mean']['kpi'] == 'PASS'
    assert 'kpi' not in enough['fleet.response_ms.mean']        # 실제 시간 150 ms도 판정 칸은 비운다
    short = summarize([_stack_run(tmp_path, f'b{i}', 20, scenario='fleet_short') for i in range(2)])
    d = short['fleet_short']['metrics']['fleet.response_sim_ms.mean']
    assert 'kpi' not in d and d['kpi_note'] == '보류 (n=40<50)'
    assert '보류 (n=40<50)' in to_markdown(short)


def test_nav_kpi_metrics_and_verdict(tmp_path):
    def run(name, cte_kpi, plan):
        d = tmp_path / name / 'nav_kpi'
        d.mkdir(parents=True)
        (tmp_path / name / 'meta.json').write_text(json.dumps({'scenario': 'nav_kpi', 'label': name[:-1],
                                                               'outcome': 'completed'}))
        (d / 'nav_kpi.json').write_text(json.dumps({
            'plan_success_rate': plan, 'nav_success_rate': 0.9, 'replan_p95_ms': 13.0, 'replan_max_ms': 39.0,
            'pred_err_mean': 0.055, 'pred_err_median': 0.05, 'pred_err_no_recovery_mean': float('nan'),
            'cte_straight_mean_m': 0.063, 'cte_curve_mean_m': 0.067, 'definition': {'cte_kpi': cte_kpi}}))
        return tmp_path / name
    pp = nav_kpi_metrics(run('pp0', True, 1.0))
    assert pp['navkpi.cte_straight_mean_m'] == 0.063 and 'navkpi.pred_err_no_recovery_mean' not in pp
    dwa = nav_kpi_metrics(run('dwa0', False, 1.0))
    assert 'navkpi.cte_straight_mean_m' not in dwa and dwa['navkpi.ref_cte_straight_mean_m'] == 0.063
    # 클수록 좋은 지표는 CI 하한으로
    assert kpi_verdict('navkpi.plan_success_rate', 1.0, 1.0, 0.99) == 'PASS'
    assert kpi_verdict('navkpi.plan_success_rate', 0.99, 1.0, 0.96) == 'MARGINAL'
    assert kpi_verdict('navkpi.plan_success_rate', 0.95, 0.97, 0.93) == 'FAIL'
    assert kpi_verdict('navkpi.cte_straight_mean_m', 0.063, 0.07, 0.05) == 'FAIL'
    assert kpi_verdict('navkpi.ref_cte_straight_mean_m', 0.063, 0.07, 0.05) is None
    m = summarize([run('pp1', True, 1.0), run('pp2', True, 1.0)])['nav_kpi/pp']['metrics']
    assert m['navkpi.replan_p95_ms']['kpi'] == 'PASS' and m['navkpi.cte_straight_mean_m']['kpi'] == 'FAIL'


def test_failure_causes_by_error_code(tmp_path):
    run = tmp_path / 'r'
    run.mkdir()
    (run / 'task_outcomes.csv').write_text(
        'task_id,request_time,first_assign_time,robots,final_state,end_time,error_code\n'
        't1,0,1,amr_01,COMPLETED,10,0\n'
        't2,0,1,amr_01,FAILED,10,203\n'
        't3,0,1,amr_02,FAILED,10,202\n'
        't4,0,1,amr_03,FAILED,10,904\n'
        't5,0,1,amr_04,FAILED,10,101\n'
        't6,0,1,amr_05,FAILED,10,0\n')
    m = fleet_metrics(run)
    assert m['fleet.tasks_failed_localization'] == 1 and m['fleet.tasks_failed_nav'] == 1
    assert m['fleet.tasks_failed_docking'] == 1 and m['fleet.tasks_failed_traffic'] == 0
    # 배터리 부족 거부(101)는 할당, 묶음에 없는 코드는 other로 센다 (실패 수 합 = FAILED 수)
    assert m['fleet.tasks_failed_assign'] == 1 and m['fleet.tasks_failed_other'] == 1
    assert sum(v for k, v in m.items() if k.startswith('fleet.tasks_failed_')) == 5
    # 열이 없던 예전 결과는 원인 지표를 내지 않는다
    (run / 'task_outcomes.csv').write_text('task_id,request_time,first_assign_time,robots,final_state,end_time\n'
                                           't1,0,1,amr_01,FAILED,10\n')
    assert not [k for k in fleet_metrics(run) if k.startswith('fleet.tasks_failed_')]


def test_avoidance_metrics(tmp_path):
    run = tmp_path / 'r'
    (run / 'avoidance').mkdir(parents=True)
    assert avoidance_metrics(run) == {}
    summary = run / 'avoidance' / 'avoidance_summary.json'
    # 유효 실행, 복귀 못 한 회피 1건: max_return_s는 비지만 unreturned로 최악 실행이 남는다
    summary.write_text(json.dumps({
        'robot': 'amr_01', 'collision': {'count': 0, 'min_clearance': 0.15},
        'deviation': {'max': 0.6}, 'avoidance': {'max_return_s': None, 'unreturned': 1},
        'kpi': {'valid': True, 'pass': False}}))
    m = avoidance_metrics(run)
    assert m == {'avoid.amr_01.collisions': 0, 'avoid.amr_01.unreturned': 1, 'avoid.amr_01.min_clearance': 0.15,
                 'avoid.amr_01.max_deviation': 0.6, 'avoid.amr_01.valid': 1.0, 'avoid.amr_01.pass': 0.0}
    assert kpi_verdict('avoid.amr_01.max_deviation', 0.6, 0.7) is None     # 판정은 avoidance_report
    # 무효 실행은 pass를 넣지 않는다 (합격률이 avoidance_report와 같아지게)
    summary.write_text(json.dumps({
        'robot': 'amr_01', 'collision': {'count': 1, 'min_clearance': 0.0},
        'deviation': {'max': None}, 'avoidance': {'max_return_s': None, 'unreturned': 0},
        'kpi': {'valid': False, 'pass': False}}))
    m = avoidance_metrics(run)
    assert m['avoid.amr_01.valid'] == 0.0 and 'avoid.amr_01.pass' not in m
    assert m['avoid.amr_01.collisions'] == 1


def track_summary(pred=0.2, hold=0.6, vel=0.1, vel_in=None, approach=None, false_safety=None):
    """tracking_eval summary.json에서 tracking_metrics가 읽는 부분만 (amr_perception_core.tracking_eval 형식)."""
    def st(rmse=None, mean=None, n=100, mx=None):
        return {'n': n if rmse is not None or mean is not None else 0, 'rmse': rmse, 'mean': mean,
                'median': mean, 'p95': mx, 'max': mx}
    overall = {'pos': st(0.15), 'vel': st(vel), 'speed': st(mean=-0.05), 'radial': st(mean=-0.1),
               'heading': st(mean=8.0), 'nees_pos': dict(st(mean=4.0), within_chi2_95=0.8),
               'nees_vel': dict(st(mean=3.0), within_chi2_95=0.9),
               'pred_1': st(pred), 'hold_1': st(hold), 'pred_2': st(0.5), 'hold_2': st(1.2),
               'match_rate_in_range': 0.95, 'id_switches': 2}
    if vel_in is not None:              # 센서 범위 안 짝 (P2). 전 평가 결과에는 없다
        overall['vel_in_range'] = st(vel_in)
    by_speed = {b: {'seen': 1, 'classified': 1, 'from_seen': st(mean=1.2)} for b in ('<0.6', '0.6-1.0', '>=1.0')}
    return {'overall': overall, 'false_dynamic_per_frame': 0.01, 'duplicate_dynamic_per_frame': 0.0,
            'latency': {'from_seen': st(mean=1.2, mx=2.0), 'not_classified': 0, 'by_speed': by_speed},
            'approach': approach, 'false_dynamic_safety': false_safety}


def make_track_run(root: Path, name: str, scenario: str, outcome='completed', **kw):
    run = root / name
    (run / 'tracking').mkdir(parents=True)
    (run / 'meta.json').write_text(json.dumps({'scenario': scenario, 'label': 'main', 'outcome': outcome}))
    (run / 'tracking' / 'summary.json').write_text(json.dumps(track_summary(**kw)))
    return run


def approach(ttc, dist=7.0, latency=1.7, late=False):
    """summary.json approach. ttc 0이면 판정 없음(late면 최근접 뒤 판정), None이면 잴 수 없음 (기록 시작 전부터)."""
    judged = bool(ttc) or late
    return {'gt_id': 'worker_approach', 'ttc_s': ttc, 'judged_before_closest': int(bool(ttc)),
            'dynamic_dist': dist if judged else None, 'latency_from_seen': latency if judged else None,
            'note': '' if ttc else '최근접 뒤 판정' if late else '판정 없음' if ttc == 0.0 else '첫 구간이 기록 시작 전부터'}


def test_tracking_metrics(tmp_path):
    run = tmp_path / 'r'
    run.mkdir()
    assert tracking_metrics(run) == {}
    run = make_track_run(tmp_path, 'a', 'tracking_kpi_a', pred=0.25, hold=0.65, vel=0.12)
    m = tracking_metrics(run)
    assert m['track.pred_gain_1s'] == pytest.approx(0.40) and m['track.pred_1s.n'] == 100
    assert m['track.vel.rmse'] == 0.12 and m['track.vel.n'] == 100
    assert 'track.vel_in_range.rmse' not in m                        # 전 평가 결과 (센서 범위 안 값 없음)
    m = tracking_metrics(make_track_run(tmp_path, 'a2', 'tracking_kpi_a', vel=0.3, vel_in=0.12))
    assert m['track.vel_in_range.rmse'] == 0.12 and m['track.vel_in_range.n'] == 100 and m['track.vel.rmse'] == 0.3
    m = tracking_metrics(run)
    assert m['track.radial.mean'] == -0.1 and m['track.nees_pos.within95'] == 0.8
    assert m['track.latency.ge1_0.mean'] == 1.2 and m['track.id_switches'] == 2
    assert not [k for k in m if k.startswith('track.d1_')]          # 물체가 여럿인 기록 (approach 없음)
    # 로봇 자세·속도가 없던 기록: 가짜 때문에 늘어난 감속·정지는 없다
    assert m['track.false_dynamic_per_frame'] == 0.01
    assert not [k for k in m if k.startswith(('track.false_limited', 'track.false_stop', 'track.false_min'))]
    fs = {'frames': 3000, 'duration_s': 299.9, 'limited_s': 6.0, 'limited_frac': 0.02, 'limited_events': 4,
          'stop_s': 1.2, 'stop_frac': 0.004, 'stop_events': 2, 'false_min_clearance': 0.35,
          'false_min_ttc': None}
    m = tracking_metrics(make_track_run(tmp_path, 'fs', 'tracking_kpi_e', false_safety=fs))
    assert m['track.false_limited_frac'] == 0.02 and m['track.false_stop_frac'] == 0.004
    assert m['track.false_stop_events'] == 2 and m['track.false_min_clearance'] == 0.35
    # 가짜가 없던 기록은 최소 거리가 비어 있어 넣지 않는다 (비율·횟수 0은 넣는다)
    m = tracking_metrics(make_track_run(tmp_path, 'fs0', 'tracking_kpi_e', false_safety=dict(
        fs, limited_s=0.0, limited_frac=0.0, limited_events=0, stop_s=0.0, stop_frac=0.0, stop_events=0,
        false_min_clearance=None)))
    assert m['track.false_stop_events'] == 0.0 and 'track.false_min_clearance' not in m
    # 움직이는 GT와 짝이 없으면 P1 값은 없고 표본 수 0이 남는다
    run = make_track_run(tmp_path, 'b', 'tracking_kpi_a', pred=None, hold=None)
    m = tracking_metrics(run)
    assert 'track.pred_gain_1s' not in m and m['track.pred_1s.n'] == 0
    # 장면 C: 판정 없이 최근접까지 오면 0, 잴 수 없으면 넣지 않는다
    m = tracking_metrics(make_track_run(tmp_path, 'c', 'tracking_kpi_c10', approach=approach(4.3)))
    assert m['track.d1_ttc_s'] == 4.3 and m['track.d1_dist_m'] == 7.0 and m['track.d1_latency_s'] == 1.7
    m = tracking_metrics(make_track_run(tmp_path, 'd', 'tracking_kpi_c10', approach=approach(0.0)))
    assert m['track.d1_ttc_s'] == 0.0 and 'track.d1_dist_m' not in m
    # 최근접 뒤 판정: 거리·지연은 있지만 인정된 판정이 아니라 참고 분포에 넣지 않는다
    m = tracking_metrics(make_track_run(tmp_path, 'late', 'tracking_kpi_c10',
                                        approach=approach(0.0, dist=6.1, latency=8.2, late=True)))
    assert m['track.d1_ttc_s'] == 0.0 and 'track.d1_dist_m' not in m and 'track.d1_latency_s' not in m
    m = tracking_metrics(make_track_run(tmp_path, 'e', 'tracking_kpi_c10',
                                        approach=dict(approach(None), dynamic_dist=3.9, latency_from_seen=1.7)))
    assert not [k for k in m if k.startswith('track.d1_')]


def test_tracking_p1_p2_verdict_only_in_scenes_abde(tmp_path):
    # P2는 센서 범위 안 짝으로 판정한다: 전체 거리 값이 기준을 넘어도 범위 안이 기준 안이면 PASS
    a = [make_track_run(tmp_path, f'a{i}', 'tracking_kpi_a', pred=0.2, hold=0.6 + 0.01 * i, vel=0.4 + 0.01 * i,
                        vel_in=0.1 + 0.01 * i) for i in range(10)]
    c = [make_track_run(tmp_path, f'c{i}', 'tracking_kpi_c10', approach=approach(4.0)) for i in range(10)]
    s = summarize(a + c)
    ma, mc = s['tracking_kpi_a/main']['metrics'], s['tracking_kpi_c10/main']['metrics']
    assert ma['track.pred_gain_1s']['kpi'] == 'PASS' and ma['track.vel_in_range.rmse']['kpi'] == 'PASS'
    assert 'kpi' not in ma['track.pos.rmse'] and 'kpi' not in ma['track.vel.rmse']   # 참고 지표
    assert 'kpi' not in mc['track.pred_gain_1s'] and 'kpi' not in mc['track.vel.rmse']
    # P1은 CI 하한이 0보다 커야 한다. 추정 속도가 0이면 예측 = 정지 가정이라 차가 정확히 0이다
    assert kpi_verdict('track.pred_gain_1s', 0.0, 0.0, 0.0, 'tracking_kpi_b') == 'FAIL'
    assert kpi_verdict('track.pred_gain_1s', 0.05, 0.1, -0.01, 'tracking_kpi_d') == 'MARGINAL'
    assert kpi_verdict('track.pred_gain_1s', -0.1, 0.0, -0.2, 'tracking_kpi_e') == 'FAIL'
    assert kpi_verdict('track.vel_in_range.rmse', 0.18, 0.22, 0.15, 'tracking_kpi_e') == 'MARGINAL'
    assert kpi_verdict('track.vel_in_range.rmse', 0.25, 0.3, 0.21, 'tracking_kpi_a') == 'FAIL'
    assert kpi_verdict('track.vel_in_range.rmse', 0.1, 0.12, 0.08, 'tracking_kpi') is None   # 공통 틀
    assert kpi_verdict('track.vel.rmse', 0.25, 0.3, 0.21, 'tracking_kpi_a') is None   # 전체 거리는 참고 지표


def test_kpi_holds_when_some_runs_have_no_value(tmp_path):
    # AMCL은 서 있으면 갱신하지 않아 정지 구간이 비는 실행이 있다. 잰 실행만으로 PASS를 주지 않는다
    runs = [make_run(tmp_path, f'a{i}') for i in range(3)]
    for run in runs[1:]:
        path = run / 'eval_ekf' / 'localization_summary.json'
        s = json.loads(path.read_text())
        s['segments']['stationary'] = None
        path.write_text(json.dumps(s))
    m = summarize(runs)['loc_basic']['metrics']
    assert 'kpi' not in m['loc.amr_01.eval_ekf.stationary.rmse']
    assert m['loc.amr_01.eval_ekf.stationary.rmse']['kpi_note'] == '보류 (값 없는 실행 2회)'
    assert m['loc.amr_01.eval_ekf.straight.rmse']['kpi'] == 'PASS'
    # 잰 실행만으로도 기준을 넘으면 FAIL은 그대로
    bad = [make_run(tmp_path / 'b', f'b{i}', rmse=0.05) for i in range(2)]
    (bad[1] / 'eval_ekf' / 'localization_summary.json').write_text(json.dumps({'robot': 'amr_01', 'segments': {}}))
    assert summarize(bad)['loc_basic']['metrics']['loc.amr_01.eval_ekf.stationary.rmse']['kpi'] == 'FAIL'


def test_tracking_p1_p2_hold_below_ten_runs(tmp_path):
    a = [make_track_run(tmp_path, f'a{i}', 'tracking_kpi_a', hold=0.6 + 0.01 * i, vel=0.3, vel_in=0.1 + 0.01 * i)
         for i in range(9)]
    m = summarize(a)['tracking_kpi_a/main']['metrics']
    # P2는 센서 범위 안 RMSE (#264). 전체 거리 track.vel.rmse는 참고 지표라 판정도 보류도 없다
    for metric in ('track.pred_gain_1s', 'track.vel_in_range.rmse'):
        assert 'kpi' not in m[metric] and m[metric]['kpi_note'] == '보류 (n=9<10)'
    assert 'kpi' not in m['track.vel.rmse'] and 'kpi_note' not in m['track.vel.rmse']


def test_tracking_d1_worst_case_verdict(tmp_path):
    def d1(name, ttcs, scenario='tracking_kpi_c10', failed=0):
        root = tmp_path / name
        runs = [make_track_run(root, f'r{i}', scenario, approach=approach(t)) for i, t in enumerate(ttcs)]
        runs += [make_track_run(root, f'f{i}', scenario, outcome='timeout') for i in range(failed)]
        g = summarize(runs)[f'{scenario}/main']
        return g['metrics'].get('track.d1_ttc_s', {}), to_markdown({'g': g})

    ok = [3.0 + 0.1 * i for i in range(10)]
    m, md = d1('pass', ok)
    assert m['kpi'] == 'PASS' and m['min'] == 3.0 and '최악값으로 판정' in md
    assert d1('pass15', ok, 'tracking_kpi_c15')[0]['kpi'] == 'PASS'
    # 한 번이라도 3 s 밑이면 평균이 높아도 FAIL. 판정 없이 최근접까지 온 실행(0)도 FAIL
    assert d1('one_low', ok[:9] + [2.9])[0]['kpi'] == 'FAIL'
    assert d1('unjudged', ok[:9] + [0.0])[0]['kpi'] == 'FAIL'
    # 재지 못한 실행이 있으면 보류 (빼고 PASS를 주지 않는다)
    m = d1('short', ok[:9])[0]
    assert 'kpi' not in m and m['kpi_note'] == '보류 (n=9<10)'
    m = d1('harness_fail', ok, failed=1)[0]
    assert 'kpi' not in m and m['kpi_note'] == '보류 (하네스 실패 1회)'
    m = d1('missing', ok + [None])[0]
    assert 'kpi' not in m and m['kpi_note'] == '보류 (값 없는 실행 1회)'
    assert d1('fail_first', ok[:9] + [2.0], failed=1)[0]['kpi'] == 'FAIL'   # 실패 실행이 있어도 FAIL은 FAIL
    # 0.5 m/s(c05)는 참고 속력이라 판정하지 않는다
    m = d1('c05', ok, 'tracking_kpi_c05')[0]
    assert 'kpi' not in m and 'kpi_note' not in m


def test_fleet_battery_metrics_and_server_tasks(tmp_path):
    # 배터리 실험 (배터리 인지 운영): 서버가 만든 충전·복귀 작업은 배송 지표에서 빼고 fleet.charges로 센다
    run = tmp_path / 'r'
    run.mkdir()
    (run / 'task_outcomes.csv').write_text(
        'task_id,request_time,first_assign_time,robots,final_state,end_time,task_time_s\n'
        't1,0,1,amr_01,COMPLETED,8,8\nt2,10,14,amr_02,COMPLETED,40,30\n'
        'charge_amr_03_0001,,20,amr_03,COMPLETED,60,\nreturn_amr_03_0002,,61,amr_03,COMPLETED,70,\n')
    # amr_02가 충전하러 가는 동안 amr_03이 충전 중 → 동시 충전 2대, 그때 서빙 가능 1대 (amr_01). amr_02는 0 %
    (run / 'robot_states.csv').write_text(
        'time,robot,x,y,mode,task_id,battery\n'
        '1,amr_01,0,0,0,,80\n1,amr_02,0,0,1,t2,25\n1,amr_03,0,0,2,charge_amr_03_0001,40\n'
        '2,amr_02,0,0,1,charge_amr_02_0004,0\n'
        '3,amr_03,0,0,1,return_amr_03_0002,100\n3,amr_02,0,0,1,charge_amr_02_0004,0\n')
    m = fleet_metrics(run)
    assert (m['fleet.tasks_requested'], m['fleet.tasks_completed'], m['fleet.charges']) == (2, 2, 1)
    assert m['fleet.assign_wait_s.mean'] == pytest.approx(2.5) and m['fleet.assign_wait_s.max'] == pytest.approx(4.0)
    assert m['fleet.tasks_never_assigned'] == 0
    assert m['fleet.task_time_s.p95'] == pytest.approx(30.0, abs=1.5)
    assert (m['fleet.battery_min'], m['fleet.battery_depleted']) == (0.0, 1)
    assert (m['fleet.charging_max'], m['fleet.serviceable_min']) == (2, 1)
    # 배터리 열이 없는 옛 결과는 배터리 지표를 내지 않는다
    (run / 'robot_states.csv').write_text('time,robot,x,y,mode,task_id\n1,amr_01,0,0,0,\n')
    assert 'fleet.battery_min' not in fleet_metrics(run)


def test_opportunity_charges_and_cancels_are_not_task_failures(tmp_path):
    # 수시 충전: 기회 충전(charge_opp_*) 수와 서버가 중단한 충전(FAILED + 103) 수를 따로 세고, 배송 실패에는 넣지 않는다
    run = tmp_path / 'r'
    run.mkdir()
    (run / 'task_outcomes.csv').write_text(
        'task_id,request_time,first_assign_time,robots,final_state,end_time,task_time_s,distance_m,error_code\n'
        't1,0,1,amr_01,COMPLETED,8,8,3,0\n'
        'charge_opp_amr_02_0001,,2,amr_02,FAILED,30,,4,103\n'
        'charge_opp_amr_03_0002,,2,amr_03,COMPLETED,90,,4,0\n'
        'charge_amr_04_0003,,5,amr_04,COMPLETED,99,,4,0\n')
    m = fleet_metrics(run)
    assert (m['fleet.charges'], m['fleet.charges_opportunity'], m['fleet.charge_cancels']) == (3, 2, 1)
    assert m['fleet.tasks_requested'] == 1 and m['fleet.tasks_completed'] == 1
    assert not any(k.startswith('fleet.tasks_failed_') and v for k, v in m.items())


def test_response_skips_commands_at_first_goal(tmp_path):
    # 명령 순간 첫 목표(픽업)에 서 있던 로봇은 싣기 대기 뒤에 움직여 7 s로 잡힌다 (11/2 station_resv). KPI에서 빼고 센다
    run = tmp_path / 'r'
    run.mkdir()
    header = ['cmd_time', 'response_time', 'latency_ms', 'robot', 'task_id', 'latency_sim_ms', 'assignment_id',
              'ack_time', 'ack_rtt_ms', 'resends', 'recv_time', 'latency_recv_ms', 'moving_at_cmd', 'at_goal_at_cmd']
    rows = [['1.0', '1.4', '400.0', 'amr_01', 't1', '200.0', '1', '', '', '0', '', '', '0', '0'],
            ['2.0', '9.0', '7000.0', 'amr_02', 't2', '3400.0', '2', '', '', '0', '', '', '0', '1']]
    _csv(run / 'response_time.csv', header, rows)
    m = fleet_metrics(run)
    assert m['fleet.response_ms.mean'] == pytest.approx(400.0) and m['fleet.response_sim_ms.mean'] == pytest.approx(200.0)
    assert m['fleet.response_at_goal'] == 1 and m['fleet.commands'] == 2


def test_detection_fps_metrics_and_verdict(tmp_path):
    def run(name, infer_fps_min, fps_mean=12.0, outcome='completed'):
        d = tmp_path / name / 'detection'
        d.mkdir(parents=True)
        (tmp_path / name / 'meta.json').write_text(json.dumps({'scenario': 'yolo_fps', 'label': 'smoke',
                                                               'outcome': outcome}))
        (d / 'fps.json').write_text(json.dumps({
            'windows': 23, 'frames': 1400, 'duration_s': 116.0, 'infer_fps_min': infer_fps_min, 'infer_fps_mean': 16.3,
            'empty_windows': 0, 'fps_mean': fps_mean, 'fps_min': fps_mean - 1.5, 'fps_max': fps_mean + 1.0,
            'infer_ms_mean': 61.2, 'latency_ms_mean': 98.4, 'objects_per_frame': 1.8, 'no_depth': 40, 'tf_fail': 0,
            'deferred': 120, 'tf_drop': 1, 'robots': ['amr_01']}))
        (tmp_path / name / 'cpu.csv').write_text('time,cores,allowed_cores,cpu_pct\n0,7.5,8,93.8\n1,7.5,8,93.8\n')
        return tmp_path / name

    m = detection_metrics(run('one', 11.2, 12.1))
    assert m['detect.infer_fps.min'] == 11.2 and m['detect.infer_fps.mean'] == 16.3
    assert m['detect.fps.mean'] == 12.1 and m['detect.fps.min'] == pytest.approx(10.6)
    assert m['detect.infer_ms.mean'] == 61.2 and m['detect.frames'] == 1400.0 and m['detect.tf_fail'] == 0.0
    assert (m['detect.empty_windows'], m['detect.deferred'], m['detect.tf_drop']) == (0.0, 120.0, 1.0)
    # 측정 구간이 없던 실행(값 None)은 추론 속도·FPS를 내지 않는다
    (tmp_path / 'one' / 'detection' / 'fps.json').write_text(json.dumps({'windows': 0, 'infer_fps_min': None,
                                                                         'fps_mean': None}))
    assert detection_metrics(tmp_path / 'one') == {'detect.windows': 0.0}
    assert detection_metrics(tmp_path / 'none') == {}
    # 처리 FPS는 참고 지표다 (#357 첫 측정의 판정 지표였다). 평균·CI 판정을 하지 않는다
    assert kpi_verdict('detect.fps.mean', 8.0, 9.0, 7.0) is None
    assert kpi_verdict('detect.infer_fps.min', 8.0, 9.0, 7.0) is None     # 최악값 판정만 한다 (아래)
    # yolo_fps는 CPU 80 % KPI를 판정하지 않는다 (다른 시나리오는 그대로)
    assert kpi_verdict('sys.cpu_pct.mean', 93.8, 93.8, 93.8, 'yolo_fps') is None
    assert kpi_verdict('sys.cpu_pct.mean', 93.8, 93.8, 93.8, 'task_cycle') == 'FAIL'

    def verdict(*values, failed=0):
        for path in tmp_path.iterdir():
            shutil.rmtree(path)
        runs = [run(f'r{i}', v) for i, v in enumerate(values)]
        runs += [run(f'f{i}', 15.0, outcome='timeout') for i in range(failed)]
        g = summarize(runs)['yolo_fps/smoke']['metrics']
        assert 'kpi' not in g['detect.fps.mean'] and 'kpi' not in g['sys.cpu_pct.mean']
        return g['detect.infer_fps.min'].get('kpi') or g['detect.infer_fps.min'].get('kpi_note')

    # "추론 속도 10 FPS 이상 유지": 3회 모두 가장 느린 구간이 10 이상이어야 PASS (10.0은 통과)
    assert verdict(12.0, 10.0, 11.5) == 'PASS'
    # 평균이 10을 넘어도 한 실행의 한 구간이라도 10 밑이면 FAIL (CI 하한 판정이었다면 MARGINAL)
    assert verdict(14.0, 13.0, 9.9) == 'FAIL'
    # 실행이 모자라거나 하네스 실패가 있으면 보류
    assert verdict(12.0, 11.0) == '보류 (n=2<3)'
    assert verdict(12.0, 11.0, 11.5, failed=1) == '보류 (하네스 실패 1회)'


def test_working_min_excludes_stalled_robots(tmp_path):
    """serviceable_min은 갇혀 선 로봇도 센다. working_min은 정체(stalls.csv) 중인 로봇을 뺀다."""
    (tmp_path / 'robot_states.csv').write_text(
        'time,robot,x,y,mode,task_id,battery\n'
        '1.0,amr_01,0,0,1,t1,80\n1.0,amr_02,5,0,1,t2,80\n1.0,amr_03,9,0,2,charge_amr_03_0001,40\n'
        '50.0,amr_01,0,0,1,t1,79\n50.0,amr_02,6,0,1,t2,79\n50.0,amr_03,9,0,2,charge_amr_03_0001,60\n')
    assert 'fleet.working_min' not in fleet_metrics(tmp_path)        # stalls.csv 없는 실행은 그대로
    (tmp_path / 'stalls.csv').write_text(
        'robot,task_id,phase,start_time,end_time,duration_s,with\namr_01,t1,move_to_pickup,10.0,90.0,80.0,\n')
    m = fleet_metrics(tmp_path)
    assert (m['fleet.serviceable_min'], m['fleet.working_min']) == (2, 1)


def test_robot_contacts_from_ground_truth(tmp_path):
    """정답 궤적에서 몸 사각형이 겹친 구간을 접촉으로 센다. 0.5 s 안에 다시 닿으면 같은 접촉."""
    def tum(robot, rows):
        d = tmp_path / robot / 'eval_amcl' / 'trajectories'
        d.mkdir(parents=True)
        (d / f'{robot}_gt.tum').write_text(''.join(f'{t:.1f} {x} {y} 0.0 0 0 0 1\n' for t, x, y in rows))

    assert contact_metrics(tmp_path, {}) == {}
    # amr_01은 원점에 서 있고, amr_02가 x 0.5(겹침, 몸 길이 0.565)와 2.0(안 겹침)을 오간다
    xs = [2.0, 0.5, 0.5, 0.5, 2.0, 0.5, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 0.5, 0.5]
    tum('amr_01', [(k * 0.1, 0.0, 0.0) for k in range(len(xs))])
    tum('amr_02', [(k * 0.1, x, 0.0) for k, x in enumerate(xs)])
    m = contact_metrics(tmp_path, {'params': {'body': 'serving'}})
    assert m['fleet.robot_contacts'] == 2
    assert m['fleet.robot_contact_s'] == pytest.approx(0.5 + 0.2)
    assert m['fleet.robot_contact_s.max'] == pytest.approx(0.5)
    # 몸이 다르면 판정도 다르다: 창고 몸(길이 0.6)은 0.5 m에서 겹치고, 옆으로 0.45 m는 폭 0.4라 안 겹친다
    tum('amr_03', [(k * 0.1, 0.0, 0.45) for k in range(len(xs))])
    assert contact_metrics(tmp_path, {})['fleet.robot_contacts'] == 2
