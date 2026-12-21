"""정지 이유 기록으로 K1(갇힘) 계산 (stop_reasons.py, scene.py 판정, mppi_metrics 요약). ROS 없이 돈다."""

import importlib.util
import sys
from pathlib import Path

import pytest

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS))

import mppi_metrics as mm  # noqa: E402
import scene  # noqa: E402
import stop_reasons as sr  # noqa: E402

REPO = HARNESS.parents[1]

# 손님 앞 40 s 기다림 → 다시 감 → 의자에 껴서 풀기·지우기 12 s → 넘김 → 새 목표 (시뮬 s, since·이유, 1 Hz 되풀이 포함)
EVENTS = [(10.0, 'MOVING'), (10.0, 'MOVING'), (15.0, 'WAIT_GUEST'), (15.0, 'WAIT_GUEST'), (55.0, 'MOVING'),
          (60.0, 'RECOVERING'), (66.0, 'RECOVERING'), (72.0, 'BLOCKED'), (80.0, 'MOVING'),
          (90.0, 'WAIT_ZONE'), (95.0, 'MOVING')]


def test_reason_times_folds_repeats_and_clips_window():
    t = sr.reason_times(EVENTS, end_t=100.0)
    assert t == {'MOVING': pytest.approx(5 + 5 + 10 + 5), 'WAIT_GUEST': 40.0, 'RECOVERING': 12.0,
                 'BLOCKED': 8.0, 'WAIT_ZONE': 5.0}
    clipped = sr.reason_times(EVENTS, end_t=70.0, start_t=20.0)
    assert clipped == {'WAIT_GUEST': 35.0, 'MOVING': 5.0, 'RECOVERING': 10.0}


def test_k1_counts_stuck_not_waiting():
    k = sr.k1(EVENTS, end_t=100.0)
    assert k['stuck_s'] == 20.0                     # 풀기·지우기 12 + 넘긴 뒤 8. 손님 대기 40 s는 갇힘이 아니다
    assert k['stuck_longest_s'] == 20.0 and k['stuck_from_t'] == 60.0    # RECOVERING → BLOCKED는 이어진 한 구간
    assert k['handoffs'] == 1
    assert k['wait_s'] == 45.0 and k['wait_by_reason'] == {'WAIT_ZONE': 5.0, 'WAIT_GUEST': 40.0}
    assert sr.k1([], 100.0) is None                 # 옛 bag (정지 이유 없음)


def test_k1_ignores_records_after_the_window_end():
    # 12/21 #426 리뷰: 도착(end_t 20) 뒤의 BLOCKED가 넘기기 1회·최장 갇힘 20 s로 잡혔다
    ev = [(0, 'MOVING'), (5, 'RECOVERING'), (8, 'MOVING'), (20, 'IDLE'), (30, 'BLOCKED'), (50, 'IDLE')]
    k = sr.k1(ev, end_t=20, start_t=0)
    assert (k['stuck_s'], k['handoffs'], k['stuck_longest_s'], k['stuck_from_t']) == (3.0, 0, 3.0, 5.0)
    k = sr.k1([(0, 'MOVING'), (15, 'BLOCKED'), (40, 'IDLE')], end_t=20, start_t=0)    # 걸친 머묾은 end_t에서 끊는다
    assert (k['stuck_s'], k['handoffs'], k['stuck_longest_s'], k['stuck_from_t']) == (5.0, 1, 5.0, 15.0)


def test_k1_unsorted_events_and_open_end():
    k = sr.k1([(5.0, 'RECOVERING'), (0.0, 'MOVING')], end_t=12.0)
    assert k['stuck_s'] == 7.0 and k['handoffs'] == 0


def test_reason_names_match_amr_safety():
    pytest.importorskip('numpy')
    path = REPO / 'src' / 'perception' / 'amr_safety' / 'amr_safety' / 'stop_reason.py'
    spec = importlib.util.spec_from_file_location('stop_reason_src', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert sr.REASONS == module.REASONS
    assert sr.STUCK_REASONS == module.STUCK_REASONS and sr.WAIT_REASONS == module.WAIT_REASONS


def _drive(stop_reason):
    gt = [(10.0 + k * 0.1, 0.0, 0.0, 0.0) for k in range(600)]           # 60 s 동안 한 자리 (손님 앞 대기)
    return {'start_t': 10.0, 'end_t': 70.0, 'sim_s': 60.0, 'ended_by': 'all_arrived',
            'gt': {'amr_01': gt}, 'guests': {}, 'safety': {'amr_01': []},
            'goals': {'amr_01': {'sent_t': 10.0, 'arrived_t': 69.0, 'aborts': 0}},
            'stop_reason': {'amr_01': stop_reason}}


def _metrics():
    return {'robots': {'amr_01': {'static_gap': {'min': 0.2, 't': 12.0, 'x': 0, 'y': 0}}}, 'robot_gaps': {},
            'stops': {'robots': {'amr_01': {'critical_time': 0.0, 'progress_fail': 0, 'recovery': {},
                                            'by_cause': {}}}}}


def test_scene_judge_uses_stop_reason_when_recorded():
    s = scene.load_scene({'robots': [{'pose': [0, 0, 0], 'goal': [3, 0, 0]}], 'judge': {'arrive_s': 70}})
    waited = [[10.0, 'MOVING', -1, '', ''], [12.0, 'WAIT_GUEST', 7, '', '경로 앞 0.9 m'], [62.0, 'MOVING', -1, '', '']]
    res = scene.judge(s, _drive(waited), _metrics())
    names = {c['name']: c for c in res['checks']}
    # 58 s 못 움직였지만 손님 대기라 갇힘 0 → 통과. 예전 판정은 기록만
    assert res['passed'] and 'amr_01 갇힘(못 움직인 최장)' not in names
    assert names['amr_01 갇힘(정지 이유 복구·넘김 합)']['value'] == 0.0
    assert res['robots']['amr_01']['stuck_s'] > 50 and res['robots']['amr_01']['k1']['wait_s'] == 50.0
    stuck = [[10.0, 'MOVING', -1, '', ''], [12.0, 'RECOVERING', -1, '', '풀기'], [40.0, 'BLOCKED', -1, '', ''],
             [45.0, 'MOVING', -1, '', '']]
    bad = scene.judge(s, _drive(stuck), _metrics())
    failed = {c['name'] for c in bad['checks'] if not c['ok']}
    assert failed == {'amr_01 갇힘(정지 이유 복구·넘김 합)', 'amr_01 넘기기'}
    md = scene.result_md(res)
    assert '50 (guest 50)' in md
    # 정지 이유가 없는 옛 실행은 예전 판정
    old = scene.judge(s, _drive([]), _metrics())
    assert 'amr_01 갇힘(못 움직인 최장)' in {c['name'] for c in old['checks']} and not old['passed']


def test_mppi_metrics_k1_section():
    data = {'cmd': {}, 'gt': {'amr_01': [(0.0, 0, 0, 0), (100.0, 0, 0, 0)]}, 'gt_speed': {}, 'states': [],
            'stop_reason': {'amr_01': EVENTS}}
    summary = mm.summarize(data)
    assert summary['robots']['amr_01']['k1']['stuck_s'] == 20.0
    text = mm.to_text(summary, {'total': 0, 'by_robot': {}})
    assert '## (f) 갇힘 K1' in text and 'amr_01 | 20.0 | 20.0 (60.0) | 1 | 45.0 | 5.0 | - | 40.0' in text
    old = mm.summarize({**data, 'stop_reason': {}})
    assert 'k1' not in old['robots']['amr_01'] and '(f)' not in mm.to_text(old, {'total': 0, 'by_robot': {}})


def test_record_topics_include_stop_reason():
    for name in ('restaurant_scene', 'restaurant_soak_mppi', 'restaurant_soak', 'restaurant_escape'):
        text = (HARNESS / 'scenarios' / f'{name}.yaml').read_text(encoding='utf-8')
        assert 'safety/status|stop_reason' in text, name
