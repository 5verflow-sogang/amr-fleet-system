#!/usr/bin/env python3
"""손님끼리 엉킴 관문 (gt_poses.jsonl만 본다, ROS 없음).

    python3 tools/harness/guest_crowd_gate.py <판 결과>/gt_poses.jsonl --guests <손님 obstacles yaml> [--json out.json] [--events]

재는 것 (12/5 총괄 끝 조건, 손님 = crowd_·routine_·party_ 등 gt의 guests 전부. 직원 staff_*는 뺀다):
  overlap      걷는 손님(한쪽이라도 걷는 중)끼리 몸 겹침: 중심 거리 < OVERLAP_M. 사건 수 (붙은 줄 묶음)
  deadlock     서로 길을 막고 둘 다 3 s 넘게 멈춤: 둘 다 머무는 자리가 아닌 곳(steps 끝점 밖)에서 멈춰 있고 거리 < BLOCK_M
  pass         마주 오다 엇갈림 (진행 방향이 서로 반대, 가장 가까울 때 < PASS_NEAR_M). needed = 2 s 전 옆 간격이 0.75 m보다
               좁아 비켜야 했던 엇갈림, 그중 오른쪽으로 비킨 수(pass_needed_right). headon = 2 s 전 옆 간격이 HEADON_M보다
               좁은 정면 엇갈림(어느 쪽으로 비킬지 정해지지 않은 경우, 우측 통행은 여기서 본다: pass_headon_right).
               switched = 이미 한쪽에 있다가 상대 앞을 가로질러 반대쪽으로 지나감(부자연스러움, 0이어야 좋음).
               lateral_2s_before는 부호 있음(+ = 상대가 내 왼쪽, 이미 오른쪽 통행 자리). turn_at_m = 옆으로 틀기 시작한 거리(어림)
  jitter       같은 자리 제자리걸음·왔다갔다: 4 s 동안 옮긴 거리 < 0.3 m인데 걸은 길 > 1.0 m. 그동안 로봇이 ROBOT_NEAR_M 안에
               있었으면 jitter_robot으로 따로 센다 (손님이 로봇을 비키는 규칙 yield_to_robots·keep_away는 이 관문 대상이 아니다)
  crab         옆걸음(몸과 진행 방향 60~120°)·뒷걸음(>120°)이 1 s 넘게: 속력 > 0.25 m/s일 때 (몸 = gt yaw)
관문: overlap 0 · deadlock 0 · jitter 0 · crab 0 (pass·jitter_robot은 숫자만 낸다).
"""

import argparse
import json
import math
from collections import defaultdict

import yaml

OVERLAP_M = 0.45
BLOCK_M = 1.2
BLOCK_S = 3.0
DWELL_R = 0.45          # steps 끝점(머무는 자리)·처음 자리에서 이 거리 안이면 머무는 중으로 본다
WALK_V = 0.15           # 이 속력 넘으면 걷는 중
STOP_V = 0.05
PASS_NEAR_M = 1.5
HEADON_M = 0.25        # 2 s 전 옆 간격이 이보다 좁으면 정면 (어느 쪽으로 비킬지 열린 엇갈림)
CRAB_V = 0.25
CRAB_S = 1.0
SKIP = ('staff', 'hall_staff')
ROBOT_NEAR_M = 1.6


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load(gt_path):
    rows = [json.loads(line) for line in open(gt_path) if line.strip()]
    ids = sorted({g for r in rows for g in r['guests'] if not g.startswith(SKIP)})
    return rows, ids


def dwell_points(path):
    if not path:
        return {}
    out = defaultdict(list)
    for s in yaml.safe_load(open(path))['obstacles']:
        if 'spawn' in s:
            out[s['id']].append((s['spawn']['x'], s['spawn']['y']))
        for st in s.get('steps') or []:
            out[s['id']].append(tuple(st['path'][-1][:2]))
        for w in s.get('waypoints') or []:
            out[s['id']].append((w['x'], w['y']))
    return out


def tracks(rows, ids):
    """id → 시각별 (t, x, y, yaw, vx, vy). 속도는 앞뒤 0.5 s 차분."""
    tr = {g: [] for g in ids}
    for r in rows:
        for g in ids:
            v = r['guests'].get(g)
            if v is not None:
                tr[g].append((r['t'], v[0], v[1], v[2]))
    out = {}
    for g, a in tr.items():
        n = len(a)
        res = []
        for i in range(n):
            j0, j1 = max(0, i - 5), min(n - 1, i + 5)
            dt = a[j1][0] - a[j0][0]
            vx = (a[j1][1] - a[j0][1]) / dt if dt > 0 else 0.0
            vy = (a[j1][2] - a[j0][2]) / dt if dt > 0 else 0.0
            res.append((a[i][0], a[i][1], a[i][2], a[i][3], vx, vy))
        out[g] = res
    return out


def _episodes(flags, times, min_s=0.0, gap_s=0.5):
    """참인 줄을 묶은 (시작, 끝) 목록. gap_s 안의 끊김은 잇는다."""
    eps = []
    start = last = None
    for f, t in zip(flags, times):
        if f:
            if start is None or t - last > gap_s:
                if start is not None and last - start >= min_s:
                    eps.append((start, last))
                start = t
            last = t
    if start is not None and last - start >= min_s:
        eps.append((start, last))
    return eps


def analyse(rows, ids, dwell):
    T = tracks(rows, ids)
    times = [r['t'] for r in rows]
    n = min(len(v) for v in T.values()) if T else 0
    sp = {g: [math.hypot(p[4], p[5]) for p in T[g]] for g in ids}

    def at_dwell(g, i):
        x, y = T[g][i][1], T[g][i][2]
        return any(math.dist((x, y), d) < DWELL_R for d in dwell.get(g, []))

    ev = defaultdict(list)
    for ai, a in enumerate(ids):
        for b in ids[ai + 1:]:
            ov, dl, near = [], [], []
            for i in range(n):
                pa, pb = T[a][i], T[b][i]
                d = math.dist(pa[1:3], pb[1:3])
                walking = sp[a][i] > WALK_V or sp[b][i] > WALK_V
                ov.append(d < OVERLAP_M and walking)
                dl.append(d < BLOCK_M and sp[a][i] < STOP_V and sp[b][i] < STOP_V
                          and not at_dwell(a, i) and not at_dwell(b, i))
                near.append(d)
            tt = times[:n]
            for s, e in _episodes(ov, tt):
                i = tt.index(s)
                ev['overlap'].append({'t': s, 'dur': round(e - s, 1), 'a': a, 'b': b,
                                      'xy': [round(T[a][i][1], 2), round(T[a][i][2], 2)],
                                      'd': round(min(near[i:tt.index(e) + 1]), 2)})
            for s, e in _episodes(dl, tt, min_s=BLOCK_S):
                i = tt.index(s)
                ev['deadlock'].append({'t': s, 'dur': round(e - s, 1), 'a': a, 'b': b,
                                       'xy': [round(T[a][i][1], 2), round(T[a][i][2], 2)]})
            # 엇갈림: 가장 가까운 순간을 찾고 그때 둘 다 걷고 진행 방향이 반대
            i = 1
            while i < n - 1:
                if near[i] < PASS_NEAR_M and near[i] <= near[i - 1] and near[i] < near[i + 1]:
                    va, vb = T[a][i][4:6], T[b][i][4:6]
                    if sp[a][i] > WALK_V and sp[b][i] > WALK_V:
                        cos = (va[0] * vb[0] + va[1] * vb[1]) / (sp[a][i] * sp[b][i])
                        if cos < -0.5:
                            ev['pass'].append(_pass_info(T, a, b, i, times, near))
                    i += 20
                i += 1
    for g in ids:
        tt = [p[0] for p in T[g]]
        # 제자리걸음·왔다갔다
        flags = []
        for i in range(len(T[g])):
            j = i
            while j + 1 < len(T[g]) and T[g][j + 1][0] - T[g][i][0] <= 4.0:
                j += 1
            disp = math.dist(T[g][i][1:3], T[g][j][1:3])
            walked = sum(math.dist(T[g][k][1:3], T[g][k + 1][1:3]) for k in range(i, j))
            flags.append(walked > 1.0 and disp < 0.3)
        for s, e in _episodes(flags, tt):
            i = tt.index(s)
            win = [r for r in rows if s - 1.0 <= r['t'] <= e + 4.0]
            rnear = min((math.dist((r['guests'][g][0], r['guests'][g][1]), v[:2]) for r in win if g in r['guests']
                         for v in r.get('robots', {}).values()), default=99.0)
            ev['jitter_robot' if rnear < ROBOT_NEAR_M else 'jitter'].append({'t': s, 'dur': round(e - s + 4.0, 1), 'a': g,
                                 'xy': [round(T[g][i][1], 2), round(T[g][i][2], 2)]})
        # 옆걸음·뒷걸음
        for kind, lo, hi in (('crab_side', math.radians(60), math.radians(120)), ('crab_back', math.radians(120), 9)):
            fl = []
            for i, p in enumerate(T[g]):
                v = sp[g][i]
                if v <= CRAB_V:
                    fl.append(False)
                    continue
                off = abs(_wrap(math.atan2(p[5], p[4]) - p[3]))
                fl.append(lo <= off < hi)
            for s, e in _episodes(fl, tt, min_s=CRAB_S, gap_s=0.2):
                i = tt.index(s)
                ev[kind].append({'t': s, 'dur': round(e - s, 1), 'a': g,
                                 'xy': [round(T[g][i][1], 2), round(T[g][i][2], 2)]})
    return ev


def _pass_info(T, a, b, i, times, near):
    """엇갈림 한 번: 오른쪽으로 비켰나(서로 상대가 왼쪽에 있나), 옆 간격, 옆으로 틀기 시작한 거리."""
    pa, pb = T[a][i], T[b][i]
    ha = math.atan2(pa[5], pa[4])
    # a 진행 방향 기준 b의 옆 위치 (+ = 왼쪽)
    lat = -math.sin(ha) * (pb[1] - pa[1]) + math.cos(ha) * (pb[2] - pa[2])
    right = lat > 0          # 상대가 내 왼쪽 = 내가 오른쪽으로 지나감
    # 옆으로 틀기 시작한 거리: 가장 가까운 순간 전, a 또는 b의 진행 방향이 3 s 전 방향에서 15° 넘게 처음 바뀐 때의 거리
    start_d = None
    for k in range(i, max(0, i - 40), -1):
        for g in (a, b):
            p0, p1 = T[g][max(0, i - 40)], T[g][k]
            h0, h1 = math.atan2(p0[5], p0[4]), math.atan2(p1[5], p1[4])
            if math.hypot(p0[4], p0[5]) > WALK_V and abs(_wrap(h1 - h0)) > math.radians(15):
                start_d = near[k]
    # 비켜야 했던 엇갈림인가: 2 s 전 두 사람의 옆 간격(a 진행 방향 기준)이 편한 간격보다 좁았다
    j = max(0, i - 20)
    qa, qb = T[a][j], T[b][j]
    lat0_s = -math.sin(ha) * (qb[1] - qa[1]) + math.cos(ha) * (qb[2] - qa[2])
    lat0 = abs(lat0_s)
    return {'t': times[i], 'a': a, 'b': b, 'min_d': round(near[i], 2), 'right': right,
            'needed': lat0 < 0.75, 'headon': lat0 < HEADON_M,
            'switched': lat0 >= HEADON_M and (lat0_s > 0) != right, 'lateral_2s_before': round(lat0_s, 2),
            'lateral': round(abs(lat), 2), 'turn_at_m': None if start_d is None else round(start_d, 2),
            'xy': [round(pa[1], 2), round(pa[2], 2)]}


def summary(ev):
    passes = ev.get('pass', [])
    turned = [p['turn_at_m'] for p in passes if p['turn_at_m'] is not None]
    s = {
        'overlap': len(ev.get('overlap', [])),
        'deadlock': len(ev.get('deadlock', [])),
        'jitter': len(ev.get('jitter', [])),
        'jitter_robot': len(ev.get('jitter_robot', [])),
        'crab_side': len(ev.get('crab_side', [])),
        'crab_back': len(ev.get('crab_back', [])),
        'pass': len(passes),
        'pass_needed': sum(p['needed'] for p in passes),
        'pass_needed_right': sum(p['right'] for p in passes if p['needed']),
        'pass_headon': sum(p['headon'] for p in passes),
        'pass_headon_right': sum(p['right'] for p in passes if p['headon']),
        'pass_switched': sum(p['switched'] for p in passes),
        'pass_turn_m_median': sorted(turned)[len(turned) // 2] if turned else None,
    }
    s['gate'] = 'PASS' if all(s[k] == 0 for k in ('overlap', 'deadlock', 'jitter', 'crab_side', 'crab_back')) else 'FAIL'
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('gt')
    ap.add_argument('--guests', help='손님 obstacles yaml (머무는 자리를 막힘에서 뺀다)')
    ap.add_argument('--json')
    ap.add_argument('--events', action='store_true')
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=1e9)
    a = ap.parse_args()
    rows, ids = load(a.gt)
    rows = [r for r in rows if a.t0 <= r['t'] <= a.t1]
    ev = analyse(rows, ids, dwell_points(a.guests))
    s = summary(ev)
    print(json.dumps(s, ensure_ascii=False))
    if a.events:
        for k in ('overlap', 'deadlock', 'jitter', 'jitter_robot', 'crab_side', 'crab_back', 'pass'):
            for e in sorted(ev.get(k, []), key=lambda e: e['t']):
                print(k, json.dumps(e, ensure_ascii=False))
    if a.json:
        json.dump({'summary': s, 'events': ev}, open(a.json, 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
