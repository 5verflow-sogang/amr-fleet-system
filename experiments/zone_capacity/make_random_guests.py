#!/usr/bin/env python3
"""무작위 손님 장면을 만든다 (구역 배치 × 정원 후보를 여러 상황에서 비교, 민지 12/8).

손으로 고른 조건(lineN·blockN·…)은 극단적인 경우라, 손님 수·위치·종류를 무작위로 뽑은 장면에서
후보 조합의 평균 이동 시간을 본다. 장면 번호가 곧 난수 씨앗이라 다시 만들어도 같은 파일이 나온다.

    python3 experiments/zone_capacity/make_random_guests.py --count 10
    → guests/aisle_3_rnd01.yaml … rnd10.yaml  (zone_split에 --set guests=rnd01 로 쓴다)

    python3 experiments/zone_capacity/make_random_guests.py --walkers 1 2 --standing 0 2 \
        --prefix rndw --seed-base 100 --count 20
    → guests/aisle_3_rndw01.yaml … rndw20.yaml  (씨앗 101~120. 걷는 손님 1~2명을 꼭 넣고 서 있는 손님 0~2명,
      걷는 손님이 마주 올 때와 같은 방향일 때의 지연 비교용, 12/11)

장면 규칙: 가운데 통로(aisle_3)에 손님 1~4명. 한 명마다 70 %는 서 있고(통로 폭 안 아무 데나),
30 %는 통로를 왕복해 걷는다(walk4의 경로 4개 중 하나). 서 있는 손님끼리는 0.6 m 이상 떨어진다.
"""
import argparse
import copy
import random
from pathlib import Path

import yaml

HERE = Path(__file__).parent
# 통로 안에서 손님이 설 수 있는 범위 (통로 빈 폭은 x -1.85 ~ -0.50, 손님 반지름만큼 안쪽)
X_RANGE = (-1.6, -0.75)
Y_RANGE = (-4.6, 2.6)
AISLE_X = -1.175
MIN_GAP_M = 0.6
P_WALK = 0.3


def scene(seed: int, stand_tpl: dict, walk_tpls: list) -> list:
    rng = random.Random(seed)
    n = rng.randint(1, 4)
    routes = list(range(len(walk_tpls)))
    rng.shuffle(routes)
    guests, placed = [], []
    for i in range(1, n + 1):
        if rng.random() < P_WALK and routes:
            g = copy.deepcopy(walk_tpls[routes.pop()])
            g['note'] = '무작위 장면: 지나가는 손님'
        else:
            for _ in range(1000):
                x = round(rng.uniform(*X_RANGE), 3)
                y = round(rng.uniform(*Y_RANGE), 3)
                if all((x - px) ** 2 + (y - py) ** 2 >= MIN_GAP_M ** 2 for px, py in placed):
                    break
            else:
                raise RuntimeError(f'장면 {seed}: 손님 자리를 못 찾음')
            placed.append((x, y))
            g = copy.deepcopy(stand_tpl)
            g['spawn'].update(x=x, y=y)
            step = g['steps'][0]
            step['path'] = [[x, y]]
            # 비키는 방향은 기존 손님 파일(stand4·lineN)과 같은 규칙: 서쪽에 선 손님은 +x, 동쪽은 -x부터
            sx = 1 if x < AISLE_X else -1
            step['evade_dirs'] = [[sx, 0], [0, 1], [0, -1], [sx, 1], [sx, -1]]
            g['note'] = '무작위 장면: 서 있는 손님'
        g['id'] = f'guest_{i}'
        guests.append(g)
    return guests


def place_standing(rng, stand_tpl: dict, placed: list) -> dict:
    for _ in range(1000):
        x = round(rng.uniform(*X_RANGE), 3)
        y = round(rng.uniform(*Y_RANGE), 3)
        if all((x - px) ** 2 + (y - py) ** 2 >= MIN_GAP_M ** 2 for px, py in placed):
            break
    else:
        raise RuntimeError('손님 자리를 못 찾음')
    placed.append((x, y))
    g = copy.deepcopy(stand_tpl)
    g['spawn'].update(x=x, y=y)
    step = g['steps'][0]
    step['path'] = [[x, y]]
    sx = 1 if x < AISLE_X else -1
    step['evade_dirs'] = [[sx, 0], [0, 1], [0, -1], [sx, 1], [sx, -1]]
    g['note'] = '무작위 장면: 서 있는 손님'
    return g


def scene_walkers(seed: int, stand_tpl: dict, walk_tpls: list, walkers: tuple, standing: tuple) -> list:
    """걷는 손님 수와 서 있는 손님 수를 따로 뽑는다 (걷는 손님은 walk4 경로 중 서로 다른 것)."""
    rng = random.Random(seed)
    nw = rng.randint(*walkers)
    ns = rng.randint(*standing)
    routes = list(range(len(walk_tpls)))
    rng.shuffle(routes)
    guests, placed = [], []
    for _ in range(nw):
        g = copy.deepcopy(walk_tpls[routes.pop()])
        g['note'] = '무작위 장면: 지나가는 손님'
        guests.append(g)
    for _ in range(ns):
        guests.append(place_standing(rng, stand_tpl, placed))
    for i, g in enumerate(guests, 1):
        g['id'] = f'guest_{i}'
    return guests


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--count', type=int, default=10)
    ap.add_argument('--zone', default='aisle_3')
    ap.add_argument('--prefix', default='rnd')
    ap.add_argument('--seed-base', type=int, default=0, help='장면 k의 씨앗 = seed_base + k')
    ap.add_argument('--walkers', type=int, nargs=2, metavar=('MIN', 'MAX'),
                    help='걷는 손님 수를 따로 정한다 (주면 --standing과 같이 쓰고, 30 %% 규칙은 안 쓴다)')
    ap.add_argument('--standing', type=int, nargs=2, metavar=('MIN', 'MAX'), default=(0, 2))
    args = ap.parse_args()
    stand_tpl = yaml.safe_load((HERE / 'guests' / f'{args.zone}_lineN.yaml').read_text())['obstacles'][0]
    walk_tpls = yaml.safe_load((HERE / 'guests' / f'{args.zone}_walk4.yaml').read_text())['obstacles']
    for k in range(1, args.count + 1):
        seed = args.seed_base + k
        if args.walkers:
            gs = scene_walkers(seed, stand_tpl, walk_tpls, tuple(args.walkers), tuple(args.standing))
        else:
            gs = scene(seed, stand_tpl, walk_tpls)
        out = HERE / 'guests' / f'{args.zone}_{args.prefix}{k:02d}.yaml'
        out.write_text(f'# make_random_guests.py가 만든다 (무작위 손님 장면, 씨앗 {seed})\n'
                       + yaml.safe_dump({'obstacles': gs}, allow_unicode=True, sort_keys=False))
        kinds = ['걷기' if 'loop_from' in g else f"서있음({g['spawn']['x']:.2f}, {g['spawn']['y']:.2f})" for g in gs]
        print(out.name, len(gs), '명:', ', '.join(kinds))


if __name__ == '__main__':
    main()
