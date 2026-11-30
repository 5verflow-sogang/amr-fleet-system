#!/usr/bin/env python3
"""식당 사람 정면 접근(restaurant_avoidance) 작업자 설정: amr_safety avoidance_obstacles --mode headon을 식당 통로로 옮긴다.

amr_safety의 headon 작업자(물류센터 통로 y 1.5, x 10~11 출발)를 그대로 받아 출발·끝 위치만 식당 통로 좌표로 바꾼다.
같은 시드면 exp/restaurant-headon(11/18 30회 측정)의 avoidance_obstacles --path-y --spawn-x --end-x와 같은 값이다
(난수를 같은 순서로 뽑는다: 출발 x, 옆 이탈 y).

    python3 restaurant_headon_obstacles.py --seed 2101 --speed 1.0 --path-y 3.45 --spawn-x 4.0,4.8 --end-x -11 --out obstacles.yaml
"""

import argparse
import math
import random

import yaml
from amr_safety.avoidance_eval.obstacles import HEADON_OFFSET, make_obstacles


def restaurant_headon(seed, speed, path_y, spawn_x, end_x):
    if not end_x < min(spawn_x):
        raise ValueError(f'작업자는 서쪽으로 걷는다: end_x {end_x} < spawn_x {spawn_x}')
    config = make_obstacles(seed, 'headon', speed)
    rng = random.Random(seed)
    x = round(rng.uniform(*spawn_x), 3)
    y = round(path_y + rng.uniform(-HEADON_OFFSET, HEADON_OFFSET), 3)
    o = config['obstacles'][0]
    o['spawn'] = {'x': x, 'y': y, 'yaw': round(math.pi, 4)}
    o['waypoints'] = [{'x': x, 'y': y}, {'x': end_x, 'y': y}]
    o['note'] = f'restaurant_headon_obstacles seed {seed}: x = {x}에서 서쪽으로 {speed} m/s, y = {y}'
    return config


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--speed', type=float, default=1.0)
    ap.add_argument('--path-y', type=float, required=True)
    ap.add_argument('--spawn-x', required=True, help='"최소,최대" [m]')
    ap.add_argument('--end-x', type=float, required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    lo, hi = map(float, a.spawn_x.split(','))
    config = restaurant_headon(a.seed, a.speed, a.path_y, (lo, hi), a.end_x)
    with open(a.out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(config, f, allow_unicode=True, sort_keys=False)
    print(config['obstacles'][0]['note'])


if __name__ == '__main__':
    main()
