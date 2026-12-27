#!/usr/bin/env python3
"""MPPI 제어 한 주기 계산 시간 비교표 (Gazebo 없이).

amr_bringup nav2_profile.py가 식당에 넣는 실제 값(FollowPath = 회전 shim + MPPI + SafetyBandCritic, 로컬 footprint
몸 ⊕ 0.10 12각형, 팽창 0.55)으로 yaml을 만들고, 변형(아래 VARIANTS)마다 한 값만 바꿔 amr_nav2_plugins의
mppi_cycle_bench(test/bench/mppi_cycle_bench.cpp)를 장면별로 부른다. 결과는 JSON 줄과 마크다운 표.

docker 안에서 (amr_nav2_plugins를 BUILD_TESTING으로 빌드한 뒤):
    source install/setup.bash
    python3 tools/dev/mppi_cycle_bench.py --bench build/amr_nav2_plugins/mppi_cycle_bench \
        --variants all --scenes open,aisle,crowd,goal --cycles 300 --out /tmp/mppi_bench.jsonl

CPU를 오래 쓰므로(변형 × 장면 × 300주기) 다른 측정이 도는 동안에는 --cycles를 줄여 짧게만 점검한다.
"""

import argparse
import copy
import json
import math
import os
import subprocess
import sys
import tempfile

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'bringup', 'amr_bringup'))
from amr_bringup import nav2_profile  # noqa: E402

NAV2_PARAMS = os.path.join(REPO, 'src', 'bringup', 'amr_bringup', 'config', 'nav2_params.yaml')
MAP_YAML = os.path.join(REPO, 'src', 'localization', 'amr_mapping', 'maps', 'restaurant_gt.yaml')


def _footprint_str(points):
    return '[' + ', '.join(f'[{x:.4f}, {y:.4f}]' for x, y in points) + ']'


def outer_octagon(hl, hw, c):
    """몸 사각형 ⊕ 원(c)을 바깥에서 감싸는 8각형: 모서리 원호의 45° 접선으로 자른다 (어디서도 몸 ⊕ c 안으로 안 들어감)."""
    t = c * (math.sqrt(2.0) - 1.0)
    return [(hl + c, hw + t), (hl + c, -(hw + t)), (hl + t, -(hw + c)), (-(hl + t), -(hw + c)),
            (-(hl + c), -(hw + t)), (-(hl + c), hw + t), (-(hl + t), hw + c), (hl + t, hw + c)]


def outer_rect(hl, hw, c):
    """몸 ⊕ c를 감싸는 사각형 (모서리가 c·(√2 − 1) ≈ 4 cm 더 나간다)."""
    return [(hl + c, hw + c), (hl + c, -(hw + c)), (-(hl + c), -(hw + c)), (-(hl + c), hw + c)]


def base_config():
    """식당 프로필이 controller_server·local_costmap에 실제로 넣는 값 (nav2.launch.py와 같은 합치기)."""
    with open(NAV2_PARAMS) as f:
        nav2 = yaml.safe_load(f)
    over = nav2_profile.build_overrides(nav2, 'restaurant', 'none', 'odom')
    server = nav2['controller_server']['ros__parameters']
    follow = copy.deepcopy(over['controller_server']['ros__parameters']['FollowPath'])
    local = nav2_profile._deep_update(
        copy.deepcopy(nav2['local_costmap']['local_costmap']['ros__parameters']),
        over['local_costmap']['local_costmap']['ros__parameters'])
    return {
        'follow': follow,
        'goal_checker': copy.deepcopy(server['general_goal_checker']),
        'controller_frequency': float(server['controller_frequency']),
        'local': local,
    }


def _no_safety_band(cfg):
    cfg['follow']['critics'] = [c for c in cfg['follow']['critics'] if c != 'SafetyBandCritic']


def _obstacles_name(cfg):
    return next(c for c in cfg['follow']['critics'] if c in ('ObstaclesCritic', 'FootprintObstaclesCritic'))


def _circle(cfg):
    cfg['follow'][_obstacles_name(cfg)]['consider_footprint'] = False


def _nav2_obstacles(cfg):
    # 식당 프로필의 FootprintObstaclesCritic(같은 비용, 할당 없음)을 Nav2 원본 ObstaclesCritic으로 되돌린다 (integ1 때)
    name = _obstacles_name(cfg)
    follow = cfg['follow']
    follow['ObstaclesCritic'] = copy.deepcopy(follow[name])
    follow['critics'] = ['ObstaclesCritic' if c == name else c for c in follow['critics']]


def _no_shim(cfg):
    # shim 안의 MPPI 값은 같은 FollowPath.* 이름이라 plugin만 바꾸면 MPPI 단독이 된다
    cfg['follow']['plugin'] = cfg['follow']['primary_controller']


def _footprint(points):
    def apply(cfg):
        cfg['local']['footprint'] = _footprint_str(points)
    return apply


def _set(path, value):
    def apply(cfg):
        d = cfg['follow']
        for k in path[:-1]:
            d = d.setdefault(k, {})
        d[path[-1]] = value
    return apply


def _all(*fns):
    def apply(cfg):
        for fn in fns:
            fn(cfg)
    return apply


HL = nav2_profile.RESTAURANT_HALF_LENGTH
HW = nav2_profile.RESTAURANT_HALF_WIDTH
CL = nav2_profile.RESTAURANT_BODY_CLEARANCE

# 이름 -> (설명, 바꾸는 함수). 'base'가 이 브랜치 식당 값(FootprintObstaclesCritic), 'integ1'이 Nav2 원본 critic
def _hz(freq):
    """controller_frequency를 낮춘다. Humble MPPI는 제어 주기 = model_dt여야 해서(optimizer.cpp setOffset, 주기 > model_dt면
    예외) model_dt를 같이 키우고, 예측 시간(time_steps × model_dt = 2.8 s)은 그대로 두려고 time_steps를 줄인다.
    SafetyBandCritic 스텝 수도 원본 규칙(반응 t까지)으로 다시 계산한다"""
    def apply(cfg):
        horizon = cfg['follow']['time_steps'] * cfg['follow']['model_dt']
        dt = 1.0 / freq
        cfg['controller_frequency'] = float(freq)
        cfg['follow']['model_dt'] = dt
        cfg['follow']['time_steps'] = int(round(horizon / dt))
        if 'SafetyBandCritic' in cfg['follow']:
            enabled = cfg['follow']['SafetyBandCritic'].get('enabled', True)
            cfg['follow']['SafetyBandCritic'] = nav2_profile.safety_band_critic(dt)
            cfg['follow']['SafetyBandCritic']['enabled'] = enabled
    return apply


# 이름 -> (설명, 바꾸는 함수). 'base'가 통합 브랜치 식당 값(FootprintObstaclesCritic), 'integ1'이 Nav2 원본 critic
VARIANTS = {
    'base': ('통합 브랜치 지금 (shim + MPPI 2000×56 @20 Hz + 12각형 몸 검사(할당 없음) + SafetyBand)', lambda cfg: None),
    'integ1': ('Nav2 ObstaclesCritic 몸 검사 (7e2036c 전)', _nav2_obstacles),
    'no_safety_band': ('SafetyBandCritic 끔', _no_safety_band),
    'sb_1step': ('SafetyBandCritic 지금 스텝(0 s)만', _set(['SafetyBandCritic', 'check_steps'], 1)),
    'circle': ('consider_footprint 끔 (중심 칸 + 내접 원)', _circle),
    'octagon': ('바깥 8각형 footprint (몸 ⊕ 0.10 감쌈)', _footprint(outer_octagon(HL, HW, CL))),
    'rect': ('바깥 사각형 footprint (모서리 +4 cm)', _footprint(outer_rect(HL, HW, CL))),
    'batch1000': ('batch_size 1000', _set(['batch_size'], 1000)),
    'batch500': ('batch_size 500', _set(['batch_size'], 500)),
    'steps40': ('time_steps 40 (예측 2.0 s)', _set(['time_steps'], 40)),
    'hz15': ('15 Hz (model_dt 0.067, 42 스텝 = 2.8 s)', _hz(15)),
    'hz10': ('10 Hz (model_dt 0.1, 28 스텝 = 2.8 s)', _hz(10)),
    'hz15_batch1000': ('15 Hz + batch 1000', _all(_hz(15), _set(['batch_size'], 1000))),
    'batch1000_octagon': ('batch 1000 + 바깥 8각형', _all(_set(['batch_size'], 1000),
                                                     _footprint(outer_octagon(HL, HW, CL)))),
    'no_shim': ('회전 shim 없이 MPPI만', _no_shim),
    'before_1202': ('12/2 측정 때 (shim·몸 검사·SafetyBand 없음)', _all(_no_shim, _nav2_obstacles, _circle,
                                                              _no_safety_band)),
    # 순항 속도 (12/5 영상 느림): 최고 0.8인데 0.5~0.6에서 머무는 원인 나누기. --accel 1.0 --vcap 0.8로 평활기를 흉내 낸다
    'gamma0': ('MPPI gamma 0 (제어 비용 항 끔)', _set(['gamma'], 0.0)),
    'gamma0.01': ('MPPI gamma 0.01 (σ 0.2 그대로, 제어 비용 세기 σ 0.3과 비슷)', _set(['gamma'], 0.01)),
    'std0.1': ('vx_std 0.1 (샘플 잡음 절반)', _set(['vx_std'], 0.1)),
    'std0.3': ('vx_std 0.3 (샘플 잡음 1.5배)', _set(['vx_std'], 0.3)),
    'pf7': ('PathFollowCritic 가중치 7', _set(['PathFollowCritic', 'cost_weight'], 7.0)),
    'pf8': ('PathFollowCritic 가중치 8', _set(['PathFollowCritic', 'cost_weight'], 8.0)),
    'pf10': ('PathFollowCritic 가중치 10', _set(['PathFollowCritic', 'cost_weight'], 10.0)),
    'align7': ('PathAlignCritic 가중치 7', _set(['PathAlignCritic', 'cost_weight'], 7.0)),
    'vx1.0': ('MPPI vx_max 1.0 (실제 상한은 --vcap)', _set(['vx_max'], 1.0)),
}


def write_params(cfg, path, map_info):
    local = copy.deepcopy(cfg['local'])
    # 벤치 costmap = 지도 전체(정적), 팽창 레이어만 (값은 bench가 지도에서 채운다)
    local.update({
        'use_sim_time': False,
        'global_frame': 'map',
        'rolling_window': False,
        'width': int(round(map_info['width_m'])),
        'height': int(round(map_info['height_m'])),
        'origin_x': float(map_info['origin'][0]),
        'origin_y': float(map_info['origin'][1]),
        'resolution': float(map_info['resolution']),
        'plugins': ['inflation_layer'],
    })
    for k in ('static_layer', 'obstacle_layer', 'fleet_peer_layer', 'filters'):
        local.pop(k, None)
    doc = {
        'controller_server': {'ros__parameters': {
            'use_sim_time': False,
            'controller_frequency': cfg['controller_frequency'],
            'FollowPath': cfg['follow'],
            'general_goal_checker': cfg['goal_checker'],
        }},
        'local_costmap': {'local_costmap': {'ros__parameters': local}},
    }
    with open(path, 'w') as f:
        yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=False)


def map_info():
    with open(MAP_YAML) as f:
        m = yaml.safe_load(f)
    pgm = os.path.join(os.path.dirname(MAP_YAML), m['image'])
    with open(pgm, 'rb') as f:
        head = f.read(64).split()
    width, height = int(head[1]), int(head[2])
    return {
        'pgm': pgm, 'resolution': m['resolution'], 'origin': m['origin'],
        'width_m': width * m['resolution'], 'height_m': height * m['resolution'],
    }


def run_one(bench, variant, scene, cycles, warmup, info, accel=0.0, vcap=0.0):
    cfg = base_config()
    VARIANTS[variant][1](cfg)
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as tmp:
        params = tmp.name
    write_params(cfg, params, info)
    cmd = [bench, '--scene', scene, '--map', info['pgm'], '--resolution', str(info['resolution']),
           '--origin-x', str(info['origin'][0]), '--origin-y', str(info['origin'][1]),
           '--cycles', str(cycles), '--warmup', str(warmup), '--dt', repr(1.0 / cfg['controller_frequency']),
           '--accel', repr(accel), '--vcap', repr(vcap),
           '--ros-args', '--params-file', params, '--log-level', 'error']
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
    finally:
        os.unlink(params)
    lines = [ln for ln in out.stdout.splitlines() if ln.startswith('{')]
    if out.returncode != 0 or not lines:
        raise RuntimeError(f'{variant}/{scene} 실패 (코드 {out.returncode}):\n{out.stderr[-2000:]}')
    result = json.loads(lines[-1])
    result['variant'] = variant
    return result


def table(results):
    """CPU 코어 % = 한 주기 CPU 평균 × 주기 수(초당) - 로봇 하나의 제어 스레드가 코어 하나를 얼마나 쓰는가"""
    rows = ['| 변형 | 장면 | CPU 평균 ms | CPU p95 ms | 벽시계 p95 ms | 코어 % | 평균 속도 m/s | 몸–장애물 최소 m '
            '| 여유 0.10 안 비율 | 경로 오차 평균 m | 도착/실패 | vx p50 / p95 m/s |',
            '| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |']
    for r in results:
        core = r['cpu_ms']['mean'] / (r['dt'] * 1000.0) * 100.0
        rows.append(
            f"| {r['variant']} | {r['scene']} | {r['cpu_ms']['mean']:.1f} | {r['cpu_ms']['p95']:.1f} | "
            f"{r['wall_ms']['p95']:.1f} | {core:.0f} | {r['mean_speed']:.2f} | {r['clearance_min']:.3f} | "
            f"{r['below_margin_frac']:.3f} | {r['path_error']['mean']:.3f} | {r['goals']}/{r['fails']} | "
            f"{r.get('vx', {}).get('p50', 0):.2f} / {r.get('vx', {}).get('p95', 0):.2f} |")
    return '\n'.join(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bench', default=os.path.join(REPO, 'build', 'amr_nav2_plugins', 'mppi_cycle_bench'))
    ap.add_argument('--variants', default='base', help='쉼표로, 또는 all. 이름: ' + ', '.join(VARIANTS))
    ap.add_argument('--scenes', default='aisle', help='open,aisle,crowd,goal,route')
    ap.add_argument('--cycles', type=int, default=300)
    ap.add_argument('--warmup', type=int, default=30)
    ap.add_argument('--out', help='JSON 줄을 덧붙일 파일')
    ap.add_argument('--accel', type=float, default=0.0, help='실제 속도 가속 한계 [m/s²] (평활기 흉내, 0이면 명령 그대로)')
    ap.add_argument('--vcap', type=float, default=0.0, help='실제 속도 상한 [m/s] (평활기 max_velocity 흉내, 0이면 없음)')
    args = ap.parse_args()
    variants = list(VARIANTS) if args.variants == 'all' else args.variants.split(',')
    for v in variants:
        if v not in VARIANTS:
            ap.error(f'모르는 변형 {v!r}')
    info = map_info()
    results = []
    for v in variants:
        for scene in args.scenes.split(','):
            r = run_one(args.bench, v, scene, args.cycles, args.warmup, info, args.accel, args.vcap)
            results.append(r)
            print(json.dumps(r, ensure_ascii=False), flush=True)
            if args.out:
                with open(args.out, 'a') as f:
                    f.write(json.dumps(r, ensure_ascii=False) + '\n')
    print()
    print(table(results))


if __name__ == '__main__':
    main()
