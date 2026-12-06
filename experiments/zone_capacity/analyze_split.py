#!/usr/bin/env python3
"""zone_split 실행 결과 → 구역 파일(A·B·C)별 이동 시간 비교.

    python3 experiments/zone_capacity/analyze_split.py tools/harness/results --label '^sp_' --out experiments/zone_capacity

통과마다: 출발~도착 시간(nav_pairs.csv actual_s, 시뮬레이션 s), 도착 여부, 재계획 횟수, 실제 이동 거리(gt_track.csv),
통로 구역 밖으로 돌아갔는지. 실행마다: 구역 값이 0.6 기준선을 넘나든 횟수(분당, guests.csv를 혼잡도 노드와 같은 계산으로 다시 돌린다).
쓰는 파일: split_results.md, split_results.json
"""

import argparse
import csv
import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path
from statistics import mean, median

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'src/fleet/amr_fleet_core'))
from amr_fleet_core.congestion import CongestionTracker, zones_from_dict  # noqa: E402

AISLE_X = (-2.70, 0.34)      # aisle_3 구역 x 범위 (세 구역 파일 공통)
THRESH = 0.6


def flips(run: Path, zones_name: str):
    """(분당 뒤집힘 횟수, aisle_3 쪽 구역 가운데 값이 기준선 위인 시간 비율)."""
    gc = run / 'guests.csv'
    if not gc.exists():
        return 0.0, 0.0
    zones = zones_from_dict(yaml.safe_load((HERE / 'zones' / f'{zones_name}.yaml').read_text(encoding='utf-8')))
    idx = [i for i, z in enumerate(zones) if z.zone_id.startswith('aisle_3')]
    by = defaultdict(list)
    for r in csv.DictReader(gc.open()):
        by[float(r['time'])].append((float(r['x']), float(r['y'])))
    tracker = CongestionTracker(zones, alpha=0.5)
    prev, n, hi, times = None, 0, 0, sorted(by)
    for t in times:
        vals = tracker.update(by[t])
        state = tuple(vals[i].value >= THRESH for i in idx)
        if prev is not None:
            n += sum(a != b for a, b in zip(state, prev))
        prev = state
        hi += any(state)
    dur = (times[-1] - times[0]) / 60 if len(times) > 1 else 1.0
    return n / dur, hi / len(times)


def load(roots, label_re):
    passes, runs = [], []
    for root in roots:
        for meta_path in sorted(Path(root).rglob('meta.json')):
            meta = json.loads(meta_path.read_text())
            p = meta.get('params') or {}
            if meta.get('scenario') != 'zone_split' or (label_re and not re.search(label_re, str(p.get('label', '')))):
                continue
            run = meta_path.parent
            # 우회 필터를 끈 실행은 구역 파일과 상관없으니 따로 '필터 끔'으로 묶는다
            zname = p['zones'] if p.get('filter', 'keepout') == 'keepout' else '필터 끔'
            if zname != '필터 끔' and str(p.get('mask_max', '90')) != '90':
                zname += f"·벌점{p['mask_max']}"
            # 12/4 09:45(UTC) 전의 지나가는 손님 실행은 손님이 3번째 통과 뒤로 서 버렸다 (retreat_ahead_m 전): 따로 묶는다
            gname = p['guests']
            if gname.startswith('walk') and re.search(r'_(\d{8}-\d{6})_', run.name).group(1) < '20261204-094500':
                gname += '(손님 멈춤)'
            pairs = run / 'nav_kpi' / 'nav_pairs.csv'
            if not pairs.exists():
                print(f'건너뜀 (nav_pairs.csv 없음): {run}', file=sys.stderr)
                continue
            track = defaultdict(list)
            for r in csv.DictReader((run / 'nav_kpi' / 'gt_track.csv').open()):
                track[int(r['pair'])].append((float(r['x']), float(r['y']), float(r['time'])))
            fl, hi = flips(run, p['zones'])
            runs.append({'zones': zname, 'guests': gname, 'seed': meta.get('seed'), 'run': meta.get('run_id'),
                         'flips_per_min': round(fl, 2), 'above': round(hi, 3)})
            for r in csv.DictReader(pairs.open()):
                pts = track[int(r['pair'])]
                dist = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
                # 실패(aborted)한 통과는 actual_s가 비어 있다: 그 통과에 쓴 시간(정답 위치 기록 길이)을 넣는다
                spent = float(r['actual_s']) if r['actual_s'] else (pts[-1][2] - pts[0][2] if pts else float('nan'))
                # 앞 통과가 실패하면 통로 끝이 아닌 곳에서 출발한다: 그런 통과는 표에서 뺀다
                at_end = bool(pts) and (pts[0][1] < -5.0 or pts[0][1] > 2.99)
                # 시작 직후 목표가 거부된 통과(rejected, Nav2가 덜 뜬 때)와 그 바람에 제자리 목표가 된 다음 통과는 뺀다
                if r['result'] == 'rejected' or float(r['path_len_m'] or 0) < 5.0:
                    at_end = False
                passes.append({'zones': zname, 'guests': gname, 'seed': meta.get('seed'),
                               'run': meta.get('run_id'), 'pair': int(r['pair']), 'ok': r['nav_success'] == '1',
                               'time_s': round(spent, 2), 'from_end': at_end, 'replan': int(float(r['replan_n'] or 0)),
                               'recoveries': int(float(r['recoveries'] or 0)), 'dist_m': round(dist, 2),
                               'detour': any(not (AISLE_X[0] <= p[0] <= AISLE_X[1]) for p in pts)})
    return passes, runs


def table(passes, runs):
    lines = ['| 손님 | 구역 | 통과 | 실패 | 이동 시간 중앙값 | 평균 | A 대비 | 재계획 중앙값 | 이동 거리 중앙값 | 옆 통로로 돌아감 | 뒤집힘/분 |',
             '| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    summary = {}
    for g in sorted({p['guests'] for p in passes}):
        base = None
        for zn in sorted({p['zones'] for p in passes if p['guests'] == g and p['from_end']}):
            q = [p for p in passes if p['guests'] == g and p['zones'] == zn and p['from_end']]
            ok = [p for p in q if p['ok']]
            # 실패한 통과도 걸린 시간(제한 시간)으로 넣는다: 빼면 막혀서 못 간 설정이 유리해진다
            med = median(p['time_s'] for p in q)
            if zn == 'A':
                base = med
            fl = [r['flips_per_min'] for r in runs if r['guests'] == g and r['zones'] == zn]
            s = {'passes': len(q), 'failed': len(q) - len(ok), 'median_s': med, 'mean_s': mean(p['time_s'] for p in q),
                 'vs_A': med / base if base else None, 'replan': median(p['replan'] for p in q),
                 'dist_m': median(p['dist_m'] for p in q), 'detour': sum(p['detour'] for p in q),
                 'flips_per_min': mean(fl) if fl else 0.0, 'seeds': sorted({p['seed'] for p in q})}
            summary[f'{g}/{zn}'] = s
            vs = f"{(s['vs_A'] - 1) * 100:+.0f} %" if s['vs_A'] else '-'
            lines.append(f"| {g} | {zn} | {s['passes']} | {s['failed']} | {med:.1f} s | {s['mean_s']:.1f} s | {vs} | "
                         f"{s['replan']:.0f} | {s['dist_m']:.1f} m | {s['detour']} | {s['flips_per_min']:.2f} |")
    return lines, summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('roots', nargs='+')
    ap.add_argument('--label', default=None)
    ap.add_argument('--out', default=str(HERE))
    a = ap.parse_args()
    passes, runs = load(a.roots, a.label)
    if not passes:
        sys.exit('zone_split 실행이 없다')
    lines, summary = table(passes, runs)
    text = '# 구역 분할 비교 결과 (zone_split)\n\n이동 시간은 출발부터 도착까지(시뮬레이션 s). 실패한 통과는 제한 시간까지 걸린 시간으로 넣었다.\n\n' \
        + '\n'.join(lines) + '\n'
    out = Path(a.out)
    (out / 'split_results.md').write_text(text)
    (out / 'split_results.json').write_text(json.dumps({'summary': summary, 'runs': runs, 'passes': passes},
                                                       ensure_ascii=False, indent=1))
    print(text)


if __name__ == '__main__':
    main()
