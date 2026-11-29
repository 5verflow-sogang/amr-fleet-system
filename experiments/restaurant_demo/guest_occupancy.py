#!/usr/bin/env python3
"""식당 손님 파일만 로봇 없이 돌려 혼잡 구역 인원·혼잡도와 1-1 켬 배정을 본다. ROS·Gazebo 없이 돈다 (pyyaml만).

    python3 experiments/restaurant_demo/guest_occupancy.py                    # _routine_peak, seed 101~120, 360 s
    python3 experiments/restaurant_demo/guest_occupancy.py --window 60 220 --who aisle_1
    python3 experiments/restaurant_demo/guest_occupancy.py --guests <손님 yaml> --seeds 101-105 --every 20

손님 장면을 고칠 때 Gazebo 스모크 전에 구역 인원을 같은 방법으로 비교하려고 만들었다 (#370 aisle_1 건, 11/29).

돌리는 방법은 amr_gazebo dynamic_obstacles_node와 같다:
- seed → random.Random(seed) → 손님마다 random.Random(master.random()) (노드 seed 파라미터 = 하네스 seed)
- ObstacleMotion(keep_away_m 1.2, side_clear = 식당 지도 GridMap.segment_clear), 20 Hz, peers = 다른 손님 위치 + claimed
- 혼잡도: congestion_node처럼 2 Hz로 세어 min(1, 인원 / 정원)을 alpha 0.5로 평활 (CongestionTracker)
다른 점: 몸은 낸 속도를 그대로 적분한다(물리·충돌체 없음). 로봇이 없어 로봇 앞에서 서거나 비키는 일이 없다.
시각 0은 손님 노드가 뜬 때(= 시뮬레이션 시작)다. 장면의 0초(/demo/t0)는 로봇 준비 뒤라 그보다 늦다.

1-1 배정: 각 시각의 혼잡도로 cost_fn congestion(직선 + weight × Σ 혼잡도 × 구역 안 선분 길이, tools/harness/tests/
test_demo_scene.py `_congestion_cost`와 같은 식) 1호·3호 → stall_6 비용을 비교해 켬에서 1호가 받는 seed 수를 낸다.
"""

from __future__ import annotations

import argparse
import math
import random
import sys
from collections import Counter
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src/simulation/amr_gazebo'))
from amr_gazebo.guest_routes import EVADE_CLEARANCE_M, GridMap  # noqa: E402
from amr_gazebo.obstacle_motion import ObstacleMotion  # noqa: E402

GUESTS = REPO / 'src/simulation/amr_gazebo/config/dynamic_obstacles_restaurant_routine_peak.yaml'
ZONES = REPO / 'src/fleet/amr_fleet_manager/config/congestion_zones_restaurant.yaml'
STATIONS = REPO / 'src/fleet/amr_fleet_manager/config/stations_restaurant.yaml'
ROBOTS_S11 = REPO / 'src/bringup/amr_bringup/config/robots_restaurant_s11.yaml'
MAP = REPO / 'src/localization/amr_mapping/maps/restaurant_gt.yaml'
KEEP_AWAY_M = 1.2         # demo_restaurant guest_keep_away_m
RATE_HZ = 20.0            # dynamic_obstacles control_rate_hz
COUNT_HZ = 2.0            # congestion_node rate_hz
ALPHA = 0.5               # congestion_node alpha
SHOW = ('west_aisle', 'aisle_1', 'aisle_2', 'buffet_line', 'stall_east')


def in_rect(a, b, area) -> float:
    """선분 a→b 중 사각형 [x_min, x_max, y_min, y_max] 안 길이 (amr_fleet_core cost.segment_length_in_rect와 같은 식)."""
    x0, x1, y0, y1 = area
    dx, dy = b[0] - a[0], b[1] - a[1]
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, a[0] - x0), (dx, x1 - a[0]), (-dy, a[1] - y0), (dy, y1 - a[1])):
        if p == 0.0:
            if q < 0.0:
                return 0.0
            continue
        t = q / p
        t0, t1 = (max(t0, t), t1) if p < 0.0 else (t0, min(t1, t))
        if t0 > t1:
            return 0.0
    return (t1 - t0) * math.hypot(dx, dy)


def inside(area, p) -> bool:
    return area[0] <= p[0] <= area[1] and area[2] <= p[1] <= area[3]


def simulate(specs, zones, seed, duration_s, side_clear=None):
    """→ [(t, {id: 위치}, {id: 머무는 중}, {구역: 인원}, {구역: 혼잡도})] (COUNT_HZ마다)."""
    master = random.Random(seed)
    motions = {s['id']: ObstacleMotion(s, random.Random(master.random()), keep_away_m=KEEP_AWAY_M,
                                       side_clear=side_clear) for s in specs}
    pos = {s['id']: (float(s['spawn']['x']), float(s['spawn']['y'])) for s in specs}
    dt = 1.0 / RATE_HZ
    every = int(round(RATE_HZ / COUNT_HZ))
    values, out = None, []
    for k in range(int(round(duration_s * RATE_HZ)) + 1):
        t = k * dt
        if k % every == 0:
            counts = {z['id']: sum(inside(z['area'], p) for p in pos.values()) for z in zones}
            raw = {z['id']: min(1.0, counts[z['id']] / z['capacity']) for z in zones}
            values = raw if values is None else {i: ALPHA * raw[i] + (1 - ALPHA) * values[i] for i in raw}
            out.append((round(t, 2), dict(pos), {i: m.dwelling for i, m in motions.items()}, counts, values))
        for oid, m in motions.items():
            peers = [p for o, p in pos.items() if o != oid] + \
                [mm.claimed for o, mm in motions.items() if o != oid and mm.claimed is not None]
            vx, vy = m.step(pos[oid], {}, t, peers)
            pos[oid] = (pos[oid][0] + vx * dt, pos[oid][1] + vy * dt)
    return out


def congestion_cost(zones, robot, station, values, weight=3.0) -> float:
    return math.dist(robot, station) + weight * sum(values[z['id']] * in_rect(robot, station, z['area']) for z in zones)


def parse_seeds(text):
    lo, _, hi = text.partition('-')
    return list(range(int(lo), int(hi or lo) + 1))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--guests', type=Path, default=GUESTS)
    ap.add_argument('--zones', type=Path, default=ZONES)
    ap.add_argument('--seeds', default='101-120', help='seed 범위 (2차 측정 101-120)')
    ap.add_argument('--duration', type=float, default=360.0, help='돌릴 시간 [s, 손님 노드 시작부터]')
    ap.add_argument('--every', type=float, default=20.0, help='시간표 간격 [s]')
    ap.add_argument('--window', nargs=2, type=float, metavar=('START', 'END'), default=(60.0, 220.0),
                    help='구역 요약 구간 [s]')
    ap.add_argument('--who', metavar='ZONE', help='구간 안 그 구역에 세어진 손님과 단계 (머묾·걷는 중)')
    ap.add_argument('--no-map', action='store_true', help='지도(side_clear)를 안 쓴다 (빠르지만 노드와 다르다)')
    a = ap.parse_args(argv)

    specs = yaml.safe_load(a.guests.read_text(encoding='utf-8'))['obstacles']
    zones = yaml.safe_load(a.zones.read_text(encoding='utf-8'))['zones']
    stations = yaml.safe_load(STATIONS.read_text(encoding='utf-8'))['stations']
    robots = yaml.safe_load(ROBOTS_S11.read_text(encoding='utf-8'))['robots']
    one, three, buffet = tuple(robots['amr_01'][:2]), tuple(robots['amr_03'][:2]), tuple(stations['stall_6'][:2])
    side_clear = None
    if not a.no_map:
        grid = GridMap.load(str(MAP))
        side_clear = lambda p, q: grid.segment_clear(p, q, EVADE_CLEARANCE_M)   # noqa: E731

    seeds = parse_seeds(a.seeds)
    runs = {s: simulate(specs, zones, s, a.duration, side_clear) for s in seeds}
    print(f'손님 {len(specs)}명 ({a.guests.name}), seed {a.seeds}, 구역 {a.zones.name}. 시각은 손님 노드 시작부터 [s]')
    print()
    print('| 시각 | ' + ' | '.join(f'{z} 인원' for z in SHOW) + ' | west_aisle 1.0 | aisle_1 1.0 | 1-1 켬 1호 |')
    print('|' + '---|' * (len(SHOW) + 4))
    t = 0.0
    while t <= a.duration + 1e-9:
        rows = [min(series, key=lambda r: abs(r[0] - t)) for series in runs.values()]
        mean = {z: sum(r[3][z] for r in rows) / len(rows) for z in SHOW}
        full = {z: sum(r[4][z] >= 0.99 for r in rows) / len(rows) for z in ('west_aisle', 'aisle_1')}
        to_one = sum(congestion_cost(zones, one, buffet, r[4]) < congestion_cost(zones, three, buffet, r[4])
                     for r in rows)
        print(f'| {t:.0f} | ' + ' | '.join(f'{mean[z]:.1f}' for z in SHOW)
              + f" | {full['west_aisle']:.0%} | {full['aisle_1']:.0%} | {to_one}/{len(rows)} |")
        t += a.every

    w0, w1 = a.window
    samples = [r for series in runs.values() for r in series if w0 <= r[0] <= w1]
    print()
    print(f'{w0:.0f}~{w1:.0f} s 구역 요약 (표본 {len(samples)}개)')
    print()
    print('| 구역 | 정원 | 평균 인원 | 정원 이상인 시간 |')
    print('|---|---|---|---|')
    for z in zones:
        n = [r[3][z['id']] for r in samples]
        full = sum(c >= z['capacity'] for c in n) / len(n)
        print(f"| {z['id']} | {z['capacity']} | {sum(n) / len(n):.2f} | {full:.0%} |")

    if a.who:
        area = next(z['area'] for z in zones if z['id'] == a.who)
        who, state = Counter(), Counter()
        steps = {s['id']: s for s in specs}
        for r in samples:
            for oid, p in r[1].items():
                if inside(area, p):
                    who[oid] += 1
                    state['머묾' if r[2][oid] else '걷는 중'] += 1
        print()
        print(f'{a.who} 안 손님 (구간 평균 인원)')
        for k, v in state.most_common():
            print(f'- {k}: {v / len(samples):.2f}')
        for oid, v in who.most_common(10):
            note = steps[oid].get('note', '')
            print(f'- {oid}: {v / len(samples):.2f}  {note}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
