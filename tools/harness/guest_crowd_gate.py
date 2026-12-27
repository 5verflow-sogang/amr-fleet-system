#!/usr/bin/env python3
"""손님끼리 엉킴 관문 (gt_poses.jsonl만 본다, ROS 없음).

    python3 tools/harness/guest_crowd_gate.py <판 결과>/gt_poses.jsonl --guests <손님 obstacles yaml> [--json out.json] [--events]
    python3 tools/harness/guest_crowd_gate.py --run <판 결과 폴더>      # 판 후처리: 손님 파일은 meta.json에서, <폴더>/guest_crowd_gate.json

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
  flicker      서기·걷기 떨림: 2 s 안에 서기(0.1 s 속력 < 0.05)와 걷기(> 0.2) 사이를 FLICKER_N번 넘게 오감 (12/5 GCP
               '가까워 선다 / 멀어져 다시 걷는다' 0.1~0.2 s마다 번갈아 10~14번)
  freeze       머무는 자리가 아닌 곳에서 FREEZE_S 넘게 서 있음 (로봇·손님 앞 기다림 포함. 사람은 2~5 s 뒤 돌아가거나 다른 일).
               로봇 2 m 안이면 freeze_robot, 1 m 안 다른 손님이 자기 머무는 자리에 있으면 줄 서기 freeze_queue(관문 아님).
               freeze_3s = 3 s 넘게 선 모든 횟수(참고)
  start_turn   걷기 시작할 때(서 있다 0.5 s 안) 몸과 진행 방향 차이 > 45° (사람은 몸을 먼저 돌리고 걷는다).
               자기 자리 HANDOFF_REACH_M 안에서 시작한 것(음식 받고 의자로 물러나기, handoff_story 대본)은 start_turn_handoff로 따로
  walk_s       걷는(속력 > WALK_V) 손님·초 합, encounter_s = 한쪽이라도 걷는 손님 둘이 ENCOUNTER_M 안에 있던 쌍·초 합.
               판마다 걷는 양이 달라 켬/끔은 건수가 아니라 이것으로 나눈 비율로 견준다
  robot_min_m  손님 중심 ↔ 로봇 중심 가장 가까운 거리 (모든 손님·로봇, 앉은 손님 옆에 로봇이 오는 것 포함 — 참고)
  robot_close  손님이 로봇 쪽으로 걸어(로봇 방향 속도 > WALK_V) 중심 거리 < ROBOT_CLOSE_M(0.39 로봇 반 길이 + 0.25 몸 + 0.15)
               안에 든 사건 수 (12/5 총괄 안전 검토: 옆·뒤로 비키다 멈춘 로봇에 닿음). 로봇이 다가온 것, 머무는 자리
               HANDOFF_REACH_M 안(앉은 손님이 음식 받으러 로봇 쪽으로 다가감, handoff_story 정한 동작)은 세지 않는다
관문: overlap 0 · deadlock 0 · jitter 0 · crab 0 · flicker 0 · freeze 0 · freeze_robot 0 · start_turn 0
(pass·jitter_robot·freeze_queue·freeze_3s·start_turn_handoff·robot_min_m·robot_close는 숫자만 낸다 — 켬/끔 비교용).
"""

import argparse
import json
import math
import os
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
FLICKER_N = 4           # 2 s 안에 서기↔걷기를 이보다 많이 바꾸면 떨림
FREEZE_S = 5.0
START_TURN = math.radians(45.0)
ROBOT_CLOSE_M = 0.39 + 0.25 + 0.15
ENCOUNTER_M = 1.2        # 한쪽이라도 걷는 손님 둘이 이 안 = 마주침 노출 (encounter_s, 켬/끔 비율의 분모)
HANDOFF_REACH_M = 0.7    # 머무는 자리에서 이 안 = 자리 근처(음식 받으러 다가감) → robot_close에서 뺀다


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
    rob_at = {r['t']: r.get('robots', {}) for r in rows}
    rmin = [99.0]

    def at_dwell(g, i):
        x, y = T[g][i][1], T[g][i][2]
        return any(math.dist((x, y), d) < DWELL_R for d in dwell.get(g, []))

    def near_home(g, i):
        # 음식 받기: 앉은 손님이 자리에서 로봇 쪽으로 0.5 m 남짓 다가가 받는다 (handoff_story, 정한 동작) — 걷는 손님만 센다
        x, y = T[g][i][1], T[g][i][2]
        return any(math.dist((x, y), d) < HANDOFF_REACH_M for d in dwell.get(g, []))

    ev = defaultdict(list)
    ev['_near_s'] = [0.0]
    ev['_walk_s'] = [sum(T[g][i][0] - T[g][i - 1][0] for i in range(1, len(T[g]))
                         if sp[g][i] > WALK_V and T[g][i][0] - T[g][i - 1][0] < 1.0) for g in ids]
    for ai, a in enumerate(ids):
        for b in ids[ai + 1:]:
            ov, dl, near = [], [], []
            for i in range(n):
                pa, pb = T[a][i], T[b][i]
                d = math.dist(pa[1:3], pb[1:3])
                walking = sp[a][i] > WALK_V or sp[b][i] > WALK_V
                ov.append(d < OVERLAP_M and walking)
                if walking and d < ENCOUNTER_M and i > 0:
                    ev['_near_s'][0] += times[i] - times[i - 1] if times[i] - times[i - 1] < 1.0 else 0.0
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
        raw = [p[1:4] for p in T[g]]
        inst = [0.0] + [math.dist(raw[k][:2], raw[k - 1][:2]) / max(tt[k] - tt[k - 1], 1e-6) for k in range(1, len(raw))]
        # 서기·걷기 떨림: 0.1 s 속력으로 상태(서기 0 / 걷기 1, 사이는 앞 상태 유지)가 바뀐 시각
        state, flips = None, []
        for k, v in enumerate(inst):
            ns = 0 if v < STOP_V else (1 if v > 0.2 else state)
            if state is not None and ns != state:
                flips.append(tt[k])
            state = ns
        k0 = 0
        flag_t = []
        for k in range(len(flips)):
            while flips[k] - flips[k0] > 2.0:
                k0 += 1
            if k - k0 + 1 > FLICKER_N:
                flag_t.append(flips[k])
        for s_, e_ in _episodes([True] * len(flag_t), flag_t, gap_s=2.0):
            i = tt.index(s_)
            ev['flicker'].append({'t': round(s_, 1), 'dur': round(e_ - s_, 1), 'a': g,
                                  'flips': sum(1 for f in flips if s_ - 2.0 <= f <= e_),
                                  'xy': [round(T[g][i][1], 2), round(T[g][i][2], 2)]})
        # 서서 굳음: 0.5 s 속력 < STOP_V, 머무는 자리 밖
        still = [sp[g][i] < STOP_V and not at_dwell(g, i) for i in range(len(T[g]))]
        for s_, e_ in _episodes(still, tt, min_s=3.0, gap_s=0.3):
            i = tt.index(s_)
            r = min(rows, key=lambda r: abs(r['t'] - s_))
            here = (T[g][i][1], T[g][i][2])
            rn = min(((math.dist(here, v[:2]), n) for n, v in r['robots'].items()), default=(None, None))
            # 줄 서기: 1 m 안의 다른 손님이 자기 머무는 자리에 있다 (반납대·자판기 앞 차례 기다림, 사람도 그렇게 선다)
            queue = any(math.dist(here, (T[o][i][1], T[o][i][2])) < 1.0 and at_dwell(o, i)
                        for o in ids if o != g and i < len(T[o]))
            kind = 'freeze_3s' if e_ - s_ <= FREEZE_S else (
                'freeze_queue' if queue else 'freeze_robot' if rn[0] is not None and rn[0] < 2.0 else 'freeze')
            ev[kind].append(
                {'t': round(s_, 1), 'dur': round(e_ - s_, 1), 'a': g, 'xy': [round(T[g][i][1], 2), round(T[g][i][2], 2)],
                 'robot': rn[1], 'robot_d': None if rn[0] is None else round(rn[0], 2)})
        # 걷기 시작할 때 몸 방향: 서 있다가(0.5 s 속력 < STOP_V) 걷기(> WALK_V)로 넘어간 뒤 0.5 s 동안 몸-진행 차이 최대
        i = 1
        while i < len(T[g]):
            if sp[g][i - 1] < STOP_V and sp[g][i] >= STOP_V:
                k = i
                while k < len(T[g]) and sp[g][k] <= WALK_V and tt[k] - tt[i] < 1.5:
                    k += 1
                if k < len(T[g]) and sp[g][k] > WALK_V:
                    worst = 0.0
                    for m in range(k, len(T[g])):
                        if tt[m] - tt[k] > 0.5:
                            break
                        # 0.2 s 차분 속도 (0.5 s 평균은 몸이 곡선으로 돌 때 진행 방향이 늦게 따라와 차이를 부풀린다)
                        m0, m1 = max(0, m - 1), min(len(T[g]) - 1, m + 1)
                        wx, wy = T[g][m1][1] - T[g][m0][1], T[g][m1][2] - T[g][m0][2]
                        if sp[g][m] > WALK_V and math.hypot(wx, wy) > 0.02:
                            worst = max(worst, abs(_wrap(math.atan2(wy, wx) - T[g][m][3])))
                    if worst > START_TURN:
                        # 자리 HANDOFF_REACH_M 안 = 음식 받고 의자로 물러남 (handoff_story GUEST step_back, 로봇을 보며
                        # 뒤로 반걸음 — 걷기 규칙이 아니라 주고받기 대본) → 따로 센다
                        ev['start_turn_handoff' if near_home(g, k) else 'start_turn'].append({'t': round(tt[k], 1), 'a': g, 'deg': round(math.degrees(worst)),
                                                 'xy': [round(T[g][k][1], 2), round(T[g][k][2], 2)]})
                i = k + 1
                continue
            i += 1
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
        # 로봇 쪽으로 걸어 들어감 (같은 시각 줄의 로봇 위치)
        fl = []
        for i, p in enumerate(T[g]):
            hit = False
            for v in rob_at.get(p[0], {}).values():
                dx, dy = v[0] - p[1], v[1] - p[2]
                d = math.hypot(dx, dy)
                rmin[0] = min(rmin[0], d)
                if 1e-6 < d < ROBOT_CLOSE_M and (p[4] * dx + p[5] * dy) / d > WALK_V and not near_home(g, i):
                    hit = True
            fl.append(hit)
        for s, e in _episodes(fl, tt, gap_s=0.5):
            i = tt.index(s)
            ev['robot_close'].append({'t': s, 'dur': round(e - s, 1), 'a': g,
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
    ev['robot_min_m'] = [round(rmin[0], 2)]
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
        'flicker': len(ev.get('flicker', [])),
        'freeze': len(ev.get('freeze', [])),
        'freeze_robot': len(ev.get('freeze_robot', [])),
        'freeze_queue': len(ev.get('freeze_queue', [])),
        'freeze_3s': sum(len(ev.get(k, [])) for k in ('freeze_3s', 'freeze', 'freeze_robot', 'freeze_queue')),
        'start_turn': len(ev.get('start_turn', [])),
        'walk_s': round(sum(ev.get('_walk_s', [])), 1),
        'encounter_s': round((ev.get('_near_s') or [0.0])[0], 1),
        'start_turn_handoff': len(ev.get('start_turn_handoff', [])),
        'robot_min_m': (ev.get('robot_min_m') or [None])[0],
        'robot_close': len(ev.get('robot_close', [])),
        'pass': len(passes),
        'pass_needed': sum(p['needed'] for p in passes),
        'pass_needed_right': sum(p['right'] for p in passes if p['needed']),
        'pass_headon': sum(p['headon'] for p in passes),
        'pass_headon_right': sum(p['right'] for p in passes if p['headon']),
        'pass_switched': sum(p['switched'] for p in passes),
        'pass_turn_m_median': sorted(turned)[len(turned) // 2] if turned else None,
    }
    s['gate'] = 'PASS' if all(s[k] == 0 for k in ('overlap', 'deadlock', 'jitter', 'crab_side', 'crab_back',
                                                         'flicker', 'freeze', 'freeze_robot', 'start_turn')) else 'FAIL'
    return s


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('gt', nargs='?', help='gt_poses.jsonl (--run이면 생략)')
    ap.add_argument('--run', help='판 결과 폴더: gt_poses.jsonl·meta.json params.guests(amr_gazebo/config)를 읽고 '
                                  '<run>/guest_crowd_gate.json에 쓴다 (통합 판 후처리용)')
    ap.add_argument('--guests', help='손님 obstacles yaml (머무는 자리를 막힘에서 뺀다)')
    ap.add_argument('--json')
    ap.add_argument('--events', action='store_true')
    ap.add_argument('--t0', type=float, default=0.0)
    ap.add_argument('--t1', type=float, default=1e9)
    a = ap.parse_args()
    if a.run:
        meta = json.load(open(f'{a.run}/meta.json'))
        cfg = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'simulation', 'amr_gazebo', 'config')
        a.gt = a.gt or f'{a.run}/gt_poses.jsonl'
        a.guests = a.guests or os.path.join(cfg, meta['params']['guests'])
        a.json = a.json or f'{a.run}/guest_crowd_gate.json'
    if not a.gt:
        ap.error('gt_poses.jsonl 또는 --run')
    rows, ids = load(a.gt)
    rows = [r for r in rows if a.t0 <= r['t'] <= a.t1]
    ev = analyse(rows, ids, dwell_points(a.guests))
    s = summary(ev)
    print(json.dumps(s, ensure_ascii=False))
    if a.events:
        for k in ('overlap', 'deadlock', 'jitter', 'jitter_robot', 'crab_side', 'crab_back', 'flicker', 'freeze', 'freeze_robot', 'freeze_queue', 'freeze_3s',
                  'start_turn', 'start_turn_handoff', 'robot_close', 'pass'):
            for e in sorted(ev.get(k, []), key=lambda e: e['t']):
                print(k, json.dumps(e, ensure_ascii=False))
    if a.json:
        json.dump({'summary': s, 'events': ev}, open(a.json, 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
