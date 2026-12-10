"""2차 측정 집계 (aggregate.py) 가짜 결과 시험. 표준 라이브러리만 쓴다.

    python3 -m pytest experiments/restaurant_demo -q
"""

import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import aggregate as ag  # noqa: E402


def run(scene, mode, seed, arrive=None, lower=360.0, stops=1, started='2026-11-29T01:00:00+0000', dur=3000.0,
        invalid=None, sha='abc1234', outcome='completed', complete=True):
    """analyze.py results.json 한 줄. arrive가 None이면 녹화 끝까지 못 든 실행."""
    order = {'robot': 'amr_01', 'censored': arrive is None, 'request_to_arrive_s': arrive,
             'lower_bound_s': None if arrive is not None else lower, 'stops': stops, 'stop_s': 2.0 * stops,
             'stop_window_complete': complete}
    return {'run': f'demo_s{scene.replace("-", "")}-{mode}/{seed}_{started}', 'scene': scene, 'mode': mode,
            'scene_dir': f'demo_s{scene.replace("-", "")}-{mode}',
            'meta': {'seed': seed, 'scene_seed': seed, 'started_at': started, 'duration_wall_s': dur, 'git_sha': sha,
                     'outcome': outcome},
            'order': order, 'invalid': invalid}


# ---------------------------------------------------------------- 검정
def test_sign_test_matches_binomial():
    assert ag.sign_test(15, 5) == pytest.approx(0.04138947, abs=1e-6)    # 계획 3.2: 20번 중 15번이면 p < 0.05
    assert ag.sign_test(14, 6) == pytest.approx(0.1153183, abs=1e-6)
    assert ag.sign_test(0, 0) is None


def test_wilcoxon_exact_matches_known_values():
    # scipy.stats.wilcoxon(d, method='exact')와 같은 값 (같은 크기 없음)
    d = [1.83, 0.50, 1.62, 2.48, 1.68, 1.88, 1.55, 3.06, 1.30, -0.4]
    out = ag.wilcoxon(d)
    assert out['n'] == 10 and out['w_plus'] == pytest.approx(54.0)
    assert out['p'] == pytest.approx(0.003906, abs=1e-5)       # 2 · (1/1024 + 1/1024)... = 4/1024
    assert ag.wilcoxon([1.0, -1.0])['p'] == pytest.approx(1.0)
    assert ag.wilcoxon([0.0, 0.0]) is None


def test_wilcoxon_ties_use_average_ranks():
    # |d| = 1, 1, 2 → 순위 1.5, 1.5, 3. 양수 합 4.5 (1.5 + 3). 8가지 중 4.5 이상: {4.5, 4.5, 6} = 3 → 양측 p = min(1, 2·3/8)
    out = ag.wilcoxon([1.0, -1.0, 2.0])
    assert out['w_plus'] == pytest.approx(4.5)
    assert out['p'] == pytest.approx(0.75)


# ---------------------------------------------------------------- 값 비교
def test_median_puts_censored_last_and_marks_it():
    assert ag.median([(10, False), (30, False), (20, False)]) == (20, False)
    assert ag.median([(10, False), (300, True), (20, False)]) == (20, False)
    assert ag.median([(10, False), (250, True), (200, True)]) == (200, True)    # 하한끼리는 하한 순
    assert ag.median([(10, False), (20, False), (300, True), (40, False)]) == (30, False)
    assert ag.median([]) is None


@pytest.mark.parametrize('on, off, want', [
    ((10, False), (20, False), 1), ((20, False), (10, False), -1), ((10, False), (10, False), 0),
    ((10, False), (300, True), 1),           # 끔은 300 s 이상
    ((300, True), (10, False), -1),
    ((300, True), (360, True), 0),           # 둘 다 못 듦
    ((100, True), (200, False), 0),          # 켬은 100 s 넘게 걸렸다는 것만 안다 → 판정 불가
])
def test_compare(on, off, want):
    assert ag.compare(on, off) == want


# ---------------------------------------------------------------- 실행 고르기
def test_pick_uses_the_first_finished_valid_run_per_seed_and_lists_invalid():
    early = run('1-2', 'on', 101, 50.0, started='2026-11-29T02:00:00+0000', dur=100)
    late = run('1-2', 'on', 101, 70.0, started='2026-11-29T01:00:00+0000', dur=5000)   # 먼저 시작했지만 늦게 끝남
    bad = run('1-2', 'on', 102, 50.0, invalid='로봇 전체 이동 0 m (0.0 m)')
    other_scene = {'scene': '2', 'mode': 'on', 'scene2': {}}
    used, invalid, valid = ag.pick([late, early, bad, other_scene])
    assert used[('1-2', 'on', 101)] is early
    assert valid[('1-2', 'on', 101)] == [early, late]
    assert invalid == [bad]


def test_pick_without_finish_time_keeps_analyze_order():
    a = run('1-1', 'off', 101, 50.0, started=None)
    b = run('1-1', 'off', 101, 60.0, started=None)
    used, _, _ = ag.pick([a, b])
    assert used[('1-1', 'off', 101)] is a


# ---------------------------------------------------------------- 장면 요약
def test_scene_summary_pairs_kpi_and_unpaired_seed():
    rows = []
    for seed in range(101, 111):        # 켬 40 s, 끔 100 s → 60% 짧다, 10번 다 켬이 빠름
        rows += [run('1-1', 'on', seed, 40.0 + seed % 3), run('1-1', 'off', seed, 100.0 + seed % 5)]
    rows.append(run('1-1', 'off', 111, 90.0))     # 켬이 없는 seed
    used, _, _ = ag.pick(rows)
    sm = ag.scene_summary('1-1', used, gain=0.3)
    assert len(sm['pairs']) == 10 and sm['unpaired'] == [(111, 'off')]
    assert (sm['wins'], sm['losses'], sm['ties']) == (10, 0, 0)
    assert sm['reduction'] == pytest.approx(1 - 41.0 / 102.0)
    assert sm['sign_p'] == pytest.approx(2 / 1024)
    assert sm['wilcoxon']['p'] == pytest.approx(2 / 1024)
    assert sm['kpi'] is True


def test_kpi_fails_when_on_has_an_unreached_run_even_if_faster():
    rows = []
    for seed in range(101, 106):
        rows += [run('1-2', 'on', seed, 30.0), run('1-2', 'off', seed, 100.0)]
    rows += [run('1-2', 'on', 106, None), run('1-2', 'off', 106, 100.0)]
    used, _, _ = ag.pick(rows)
    sm = ag.scene_summary('1-2', used, gain=0.3)
    assert sm['on_censored'] == 1 and sm['losses'] == 1
    assert sm['reduction'] > 0.3 and sm['kpi'] is False


def test_summary_md_end_to_end(tmp_path):
    rows = [run('1-2', 'on', 101, 40.0), run('1-2', 'off', 101, None, outcome='timeout', complete=False),
            run('1-2', 'on', 102, 45.0), run('1-2', 'off', 102, 90.0),
            run('1-2', 'on', 102, 52.0, started='2026-11-29T05:00:00+0000'),        # 같은 seed 다시 → 흔들림
            run('1-2', 'off', 103, 80.0, invalid='주문이 안 들어감')]
    path = tmp_path / 'results.json'
    path.write_text(json.dumps(rows), encoding='utf-8')
    out = tmp_path / 'summary.md'
    assert ag.main([str(path), '--out', str(out)]) == 0
    md = out.read_text(encoding='utf-8')
    assert '커밋 abc1234' in md
    assert '| 101 | ≥ 360.0 | 40.0 | - | 켬 | 1 / 1 | 제한 시간에 끊김, 멈춤 구간 일부만 녹화, amr_01 / amr_01 |' in md
    assert '| 1-2 | on | 102 | 2 | 45.0, 52.0 | 7.0 |' in md
    assert '주문이 안 들어감' in md
    assert '## 1-1' not in md


def test_summary_warns_on_mixed_commits():
    rows = [run('1-1', 'on', 101, 40.0, sha='aaa1111'), run('1-1', 'off', 101, 90.0, sha='bbb2222')]
    assert '경고' in ag.summary_md(rows)


def test_notes_mark_runs_that_ended_with_an_error():
    r = run('1-1', 'on', 101, 40.0, outcome='error')
    assert ag.notes(r) == '오류로 끝남, amr_01'
    assert ag.notes(run('1-1', 'on', 101, 40.0)) == 'amr_01'


# ---------------------------------------------------------------- 장면 전제 확인
def test_premise_section_counts_runs_that_follow_the_scene_premise():
    def with_route(r, route, cong, issues):
        return {**r, 'route': {'route_m': route, 'congestion_at_request': cong, 'premise_issues': issues}}
    results = [
        with_route(run('1-2', 'off', 101, arrive=40.0), {'aisle_1': 9.0}, {'west_aisle': 1.0, 'aisle_1': 0.3},
                   ['west_aisle을 안 지남 (0.0 m)']),
        with_route(run('1-2', 'off', 102, arrive=45.0), {'west_aisle': 7.9}, {'west_aisle': 1.0, 'aisle_1': 0.1}, []),
        with_route(run('1-2', 'on', 101, arrive=60.0), {'aisle_1': 9.0}, {'west_aisle': 1.0}, []),
        run('1-1', 'on', 101, arrive=20.0),                            # route 없는 옛 결과는 이 표에서 빠진다
    ]
    md = ag.summary_md(results)
    assert '## 장면 전제 확인' in md
    assert '| 1-2 | 끔 | amr_01, west_aisle로 | 1/2 | aisle_1 1, west_aisle 1 | west_aisle 1.00, aisle_1 0.20 |' in md
    assert '| 1-2 | 켬 | amr_01, aisle_1로, west_aisle 피함 | 1/1 | aisle_1 1 | west_aisle 1.00 |' in md
    assert '- 1-2 끔 1/2회 west_aisle을 안 지남 (seed 101: 0.0 m)' in md
    assert '| 1-1 |' not in md.split('## 장면 전제 확인')[1].split('##')[0]
