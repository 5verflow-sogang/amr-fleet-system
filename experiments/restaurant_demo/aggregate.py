#!/usr/bin/env python3
"""식당 시연 2차 측정 집계 (11/16 재측정 계획 3장·7장): analyze.py의 results.json → 장면별 켬/끔 짝 비교 표.

    python3 experiments/restaurant_demo/analyze.py runs/ --out runs/results.md     # 컨테이너 (rosbag)
    python3 experiments/restaurant_demo/aggregate.py runs/results.json --out runs/summary.md   # 어디서나 (표준 라이브러리만)

1-1·1-2 실행(analyze.py의 order가 있는 것)만 본다. 규칙:
- 무효: analyze.py invalid (기동 실패, 로봇 전체 이동 0 m, 주문이 안 들어감). 무효만 목록에 따로 낸다
- 같은 장면·켬끔·seed에 유효 실행이 여럿이면 먼저 끝난 것(meta started_at + duration_wall_s)을 쓴다. 나머지는 흔들림 표에만
- 녹화 끝까지 1.5 m에 못 든 실행은 "녹화 끝 이상"(≥ 하한)으로 두고 중앙값·이긴 횟수·검정에 넣는다
- 짝: 같은 seed에 켬·끔이 다 있는 것. 이긴 쪽은 도착이 빠른 쪽, 둘 다 못 들었거나 하한끼리 비교가 안 되면 비김
- 검정: 윌콕슨 부호순위(정확 분포, 양측, 차이 0은 뺀다)와 부호검정(양측, 비김은 뺀다). 못 든 실행은 하한값으로 계산한다
- KPI: 켬 중앙값이 끔보다 --gain(기본 30%) 이상 짧고, 켬에서 못 든 실행이 0건
- 실행들이 서로 다른 git 커밋이면 경고한다 (본 측정은 dev 커밋 하나)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from datetime import datetime, timedelta
from pathlib import Path
from typing import Optional

SCENES = ('1-1', '1-2')
MODE_KO = {'off': '끔', 'on': '켬'}
# 주문 시점 혼잡도를 보일 구역 (1-1·1-2 전제에 나오는 구역과 1-2 출발 구역)
PREMISE_ZONES = ('west_aisle', 'aisle_1', 'south_west')


# ---------------------------------------------------------------- 값 (못 든 실행은 하한 + censored)
def arrival(run: dict) -> tuple[float, bool]:
    """(요청 → 1.5 m 시간 또는 하한, censored)."""
    o = run['order']
    return (o['lower_bound_s'], True) if o['censored'] else (o['request_to_arrive_s'], False)


def median(values: list[tuple[float, bool]]) -> Optional[tuple[float, bool]]:
    """못 든 값은 모든 도착보다 뒤로 놓고(하한끼리는 하한 순) 가운데를 고른다. 가운데에 못 든 값이 끼면 censored."""
    if not values:
        return None
    s = sorted(values, key=lambda v: (v[1], v[0]))
    n = len(s)
    mid = s[n // 2 - 1: n // 2 + 1] if n % 2 == 0 else [s[n // 2]]
    return sum(v for v, _ in mid) / len(mid), any(c for _, c in mid)


def compare(on: tuple[float, bool], off: tuple[float, bool]) -> int:
    """+1 켬이 빠름, -1 끔이 빠름, 0 비김(판정 불가 포함)."""
    (a, ca), (b, cb) = on, off
    if ca and cb:
        return 0
    if ca:      # 켬은 a 이상. 끔이 a보다 빨리 도착했으면 끔이 빠르다
        return -1 if b < a else 0
    if cb:
        return 1 if a < b else 0
    return (a < b) - (a > b)


# ---------------------------------------------------------------- 검정 (scipy 없이)
def sign_test(wins: int, losses: int) -> Optional[float]:
    """양측 부호검정 p. 비김은 뺀다."""
    n = wins + losses
    if n == 0:
        return None
    k = min(wins, losses)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def _ranks(values: list[float]) -> list[float]:
    order = sorted(range(len(values)), key=lambda i: values[i])
    ranks = [0.0] * len(values)
    i = 0
    while i < len(order):
        j = i
        while j + 1 < len(order) and values[order[j + 1]] == values[order[i]]:
            j += 1
        for k in range(i, j + 1):
            ranks[order[k]] = (i + j) / 2 + 1
        i = j + 1
    return ranks


def wilcoxon(diffs: list[float]) -> Optional[dict]:
    """윌콕슨 부호순위 정확 검정 (양측). diffs = 끔 − 켬 (양수면 켬이 빠름). 0은 뺀다, 같은 크기는 평균 순위."""
    d = [x for x in diffs if abs(x) > 1e-9]
    n = len(d)
    if n == 0:
        return None
    ranks = _ranks([abs(x) for x in d])
    # 평균 순위는 0.5 단위라 두 배 해서 정수로 센다
    r2 = [int(round(r * 2)) for r in ranks]
    w_plus = sum(r for r, x in zip(r2, d) if x > 0)
    total = sum(r2)
    counts = [0] * (total + 1)
    counts[0] = 1
    for r in r2:
        for s in range(total, r - 1, -1):
            counts[s] += counts[s - r]
    all_ = 2 ** n
    low = sum(counts[: w_plus + 1]) / all_
    high = sum(counts[w_plus:]) / all_
    return {'n': n, 'w_plus': w_plus / 2, 'p': min(1.0, 2 * min(low, high))}


# ---------------------------------------------------------------- 실행 고르기
def finished_at(run: dict) -> Optional[datetime]:
    meta = run.get('meta') or {}
    try:
        start = datetime.strptime(meta['started_at'], '%Y-%m-%dT%H:%M:%S%z')
    except (KeyError, TypeError, ValueError):
        return None
    return start + timedelta(seconds=float(meta.get('duration_wall_s') or 0))


def seed_of(run: dict) -> Optional[int]:
    meta = run.get('meta') or {}
    seed = meta.get('scene_seed', meta.get('seed'))
    return int(seed) if seed is not None else None


def pick(results: list[dict]) -> tuple[dict, list[dict], dict]:
    """→ (쓸 실행 {(장면, 켬끔, seed): 실행}, 무효 실행 목록, 유효 실행 전부 {(장면, 켬끔, seed): [실행]}).

    results는 analyze.py가 낸 순서(장면 폴더 안에서 오래된 것부터)다. 끝난 시각이 없으면 그 순서를 쓴다.
    """
    invalid, groups = [], defaultdict(list)
    for i, r in enumerate(results):
        if r.get('scene') not in SCENES or 'invalid' not in r:
            continue
        if r['invalid']:
            invalid.append(r)
            continue
        seed = seed_of(r)
        if seed is None:
            invalid.append({**r, 'invalid': 'meta.json에 seed 없음'})
            continue
        groups[(r['scene'], r['mode'], seed)].append((finished_at(r), i, r))
    used, valid = {}, {}
    for key, runs in groups.items():
        runs.sort(key=lambda x: (x[0] is None, x[0] or datetime.min.replace(tzinfo=None), x[1]))
        used[key] = runs[0][2]
        valid[key] = [r for _, _, r in runs]
    return used, invalid, valid


# ---------------------------------------------------------------- 장면 하나
def fmt_s(v: Optional[tuple[float, bool]]) -> str:
    if v is None:
        return '-'
    return f'≥ {v[0]:.1f}' if v[1] else f'{v[0]:.1f}'


def fmt_p(p: Optional[float]) -> str:
    return '-' if p is None else (f'{p:.4f}' if p >= 0.0001 else '< 0.0001')


def scene_summary(scene: str, used: dict, gain: float) -> dict:
    seeds = sorted({s for (sc, _, s) in used if sc == scene})
    pairs, unpaired = [], []
    for s in seeds:
        on, off = used.get((scene, 'on', s)), used.get((scene, 'off', s))
        if on and off:
            pairs.append((s, on, off))
        else:
            unpaired.append((s, 'on' if on else 'off'))
    on_v = [arrival(on) for _, on, _ in pairs]
    off_v = [arrival(off) for _, _, off in pairs]
    results = [compare(a, b) for a, b in zip(on_v, off_v)]
    wins, losses = results.count(1), results.count(-1)
    med_on, med_off = median(on_v), median(off_v)
    reduction = None if not (med_on and med_off) or med_off[0] <= 0 else 1 - med_on[0] / med_off[0]
    on_censored = sum(c for _, c in on_v)
    wx = wilcoxon([b[0] - a[0] for a, b in zip(on_v, off_v)])

    def stop_median(runs, key):
        vals = sorted(r['order'][key] for r in runs if key in r['order'])
        return None if not vals else (vals[(len(vals) - 1) // 2] + vals[len(vals) // 2]) / 2

    return {
        'scene': scene, 'pairs': pairs, 'unpaired': unpaired, 'results': results,
        'median_on': med_on, 'median_off': med_off, 'reduction': reduction,
        'wins': wins, 'losses': losses, 'ties': results.count(0),
        'sign_p': sign_test(wins, losses), 'wilcoxon': wx,
        'on_censored': on_censored, 'off_censored': sum(c for _, c in off_v),
        'kpi': (reduction is not None and reduction >= gain and on_censored == 0 and bool(pairs)),
        'kpi_bound': med_off is not None and med_off[1],
        'stops_on': stop_median([p[1] for p in pairs], 'stops'),
        'stops_off': stop_median([p[2] for p in pairs], 'stops'),
        'stop_s_on': stop_median([p[1] for p in pairs], 'stop_s'),
        'stop_s_off': stop_median([p[2] for p in pairs], 'stop_s'),
    }


def notes(run: dict) -> str:
    o, meta = run['order'], run.get('meta') or {}
    out = []
    if meta.get('outcome') == 'timeout':
        out.append('제한 시간에 끊김')
    elif meta.get('outcome') == 'error':
        out.append('오류로 끝남')     # 기동 뒤 오류(시뮬레이터 멈춤, 후처리 실패 등)는 무효 기준이 아니라 쓰되 표시만
    if not o.get('stop_window_complete', True):
        out.append('멈춤 구간 일부만 녹화')
    if o.get('robot'):
        out.append(o['robot'])
    return ', '.join(out)


def scene_md(sm: dict, gain: float) -> list[str]:
    s = sm['scene']
    lines = [f'## {s}', '']
    if not sm['pairs']:
        return lines + ['짝이 된 seed가 없다.', '']
    red = sm['reduction']
    red_s = '-' if red is None else f"{red:.0%}" + (' 이상' if sm['kpi_bound'] else '')
    wx = sm['wilcoxon']
    lines += [
        '| 항목 | 끔 | 켬 |', '|---|---|---|',
        f"| 요청 → 배식대 앞 1.5 m 중앙값 (s) | {fmt_s(sm['median_off'])} | {fmt_s(sm['median_on'])} |",
        f"| 녹화 끝까지 못 든 실행 | {sm['off_censored']} | {sm['on_censored']} |",
        f"| 멈춘 횟수 중앙값 (주문 → 도킹 시작) | {sm['stops_off']} | {sm['stops_on']} |",
        f"| 멈춘 시간 중앙값 (s) | {sm['stop_s_off']} | {sm['stop_s_on']} |",
        '',
        f"- 짝 {len(sm['pairs'])}개: 켬이 빠름 {sm['wins']}, 끔이 빠름 {sm['losses']}, 비김 {sm['ties']}",
        f"- 줄어든 비율 (1 − 켬/끔 중앙값): {red_s}",
        f"- 윌콕슨 부호순위 p = {fmt_p(wx['p'] if wx else None)} (n = {wx['n'] if wx else 0}), "
        f"부호검정 p = {fmt_p(sm['sign_p'])}",
        f"- KPI (켬이 {gain:.0%} 이상 짧고 켬에서 못 든 실행 0건): **{'달성' if sm['kpi'] else '미달'}**",
    ]
    if sm['unpaired']:
        lines.append('- 짝이 없는 seed: ' + ', '.join(f'{seed}({mode}만)' for seed, mode in sm['unpaired']))
    lines += ['', '| seed | 끔 (s) | 켬 (s) | 끔 − 켬 | 빠른 쪽 | 멈춘 횟수 끔 / 켬 | 비고 끔 / 켬 |',
              '|---|---|---|---|---|---|---|']
    for (seed, on, off), res in zip(sm['pairs'], sm['results']):
        a, b = arrival(on), arrival(off)
        diff = '-' if (a[1] or b[1]) else f'{b[0] - a[0]:+.1f}'
        who = {1: '켬', -1: '끔', 0: '비김'}[res]
        lines.append(f"| {seed} | {fmt_s(b)} | {fmt_s(a)} | {diff} | {who} | "
                     f"{off['order'].get('stops', '-')} / {on['order'].get('stops', '-')} | "
                     f"{notes(off)} / {notes(on)} |")
    return lines + ['']


def jitter_md(valid: dict) -> list[str]:
    rows = []
    for (scene, mode, seed), runs in sorted(valid.items()):
        if len(runs) < 2:
            continue
        vals = [arrival(r) for r in runs]
        got = [v for v, c in vals if not c]
        span = f'{max(got) - min(got):.1f}' if len(got) >= 2 else '-'
        rows.append(f"| {scene} | {mode} | {seed} | {len(runs)} | {', '.join(fmt_s(v) for v in vals)} | {span} |")
    if not rows:
        return []
    return ['## 같은 seed 반복 (흔들림)', '', '| 장면 | 켬끔 | seed | 실행 수 | 도착 (s, 끝난 순) | 범위 (s) |',
            '|---|---|---|---|---|---|', *rows, '']


def premise_md(used: dict) -> list[str]:
    """장면 전제 확인 (analyze.py route): 장면·켬끔마다 전제대로 간 실행 수, 자주 지난 구역, 주문 시점 혼잡도, 다른 실행."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import demo_metrics as dm
    rows, odd = [], []
    for scene in SCENES:
        for mode in ('off', 'on'):
            runs = [(k[2], r) for k, r in sorted(used.items()) if k[0] == scene and k[1] == mode and r.get('route')]
            if not runs:
                continue
            want = dm.PREMISE.get((scene, mode), {})
            expect = ', '.join(([want['robot']] if want.get('robot') else [])
                               + [f'{z}로' for z in want.get('via', ())] + [f'{z} 피함' for z in want.get('avoid', ())])
            passed = Counter(z for _, r in runs for z, m in r['route']['route_m'].items() if m > dm.PREMISE_PASS_M)
            cong = []
            for z in PREMISE_ZONES:
                vals = [r['route']['congestion_at_request'][z] for _, r in runs if z in r['route']['congestion_at_request']]
                if vals:
                    cong.append(f'{z} {sum(vals) / len(vals):.2f}')
            ok = sum(not r['route']['premise_issues'] for _, r in runs)
            rows.append(f"| {scene} | {MODE_KO[mode]} | {expect or '-'} | {ok}/{len(runs)} | "
                        f"{', '.join(f'{z} {n}' for z, n in passed.most_common(4))} | {', '.join(cong) or '-'} |")
            # 같은 이유(괄호 속 값 빼고)는 한 줄로: seed 목록과 값
            groups = defaultdict(list)
            for seed, r in runs:
                for issue in r['route']['premise_issues']:
                    head, _, value = issue.partition(' (')
                    groups[head].append((seed, value.rstrip(')')))
            for head, items in groups.items():
                values = ', '.join(f'{s}: {v}' if v else str(s) for s, v in items)
                odd.append(f'- {scene} {MODE_KO[mode]} {len(items)}/{len(runs)}회 {head} (seed {values})')
    if not rows:
        return []
    lines = ['## 장면 전제 확인', '',
             f'주문을 맡은 로봇이 요청부터 도착까지 간 길. 구역을 {dm.PREMISE_PASS_M:g} m 넘게 지나면 "지남"이다 '
             '(전제는 demo_metrics.PREMISE, 지도 위 같은 전제는 tools/harness/tests/test_scene_premise.py).', '',
             '| 장면 | 켬끔 | 전제 | 전제대로 | 지난 구역 (실행 수) | 주문 시점 혼잡도 평균 |', '|---|---|---|---|---|---|']
    lines += rows + ['']
    if odd:
        lines += ['전제와 다른 실행:', ''] + odd + ['']
    return lines


def summary_md(results: list[dict], gain: float = 0.3) -> str:
    used, invalid, valid = pick(results)
    lines = ['# 식당 시연 2차 측정 1-1·1-2 집계', '']
    shas = sorted({(r.get('meta') or {}).get('git_sha') or '?' for r in used.values()})
    if len(shas) > 1 or any(s.endswith('-dirty') or s == '?' for s in shas):
        lines += [f"> 경고: 쓴 실행의 git 커밋이 하나가 아니거나 확인되지 않는다: {', '.join(shas)}", '']
    else:
        lines += [f'커밋 {shas[0]}' if shas else '쓴 실행이 없다.', '']
    for scene in SCENES:
        if any(k[0] == scene for k in used):
            lines += scene_md(scene_summary(scene, used, gain), gain)
    lines += premise_md(used)
    lines += jitter_md(valid)
    if invalid:
        lines += ['## 무효 실행', '', '| 실행 | seed | 이유 |', '|---|---|---|']
        lines += [f"| {r['run']} | {seed_of(r) if seed_of(r) is not None else '-'} | {r['invalid']} |" for r in invalid]
        lines.append('')
    return '\n'.join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('results', nargs='+', help='analyze.py가 쓴 results.json (여러 개면 합친다)')
    ap.add_argument('--out', help='표(.md)')
    ap.add_argument('--gain', type=float, default=0.3, help='KPI: 켬 중앙값이 끔보다 이 비율 이상 짧다')
    a = ap.parse_args(argv)
    results = [r for path in a.results for r in json.loads(Path(path).read_text(encoding='utf-8'))]
    md = summary_md(results, a.gain)
    print(md)
    if a.out:
        Path(a.out).write_text(md, encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
