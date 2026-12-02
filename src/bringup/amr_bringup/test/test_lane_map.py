"""식당 길 지도 (amr_bringup.lane_map): 마스크 생성·폭·연결·NavFn 흉내 경로, 그리고 저장소 식당 길 지도 검사. ROS 없이 돈다."""

import math
import os

import numpy as np
import pytest
import yaml

from amr_bringup import lane_map as lm
from amr_bringup import nav2_profile
from amr_bringup.nav2_profile import (
    RESTAURANT_BODY_CLEARANCE, RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH, RESTAURANT_LANE_LAYER, RESTAURANT_LANE_MASK,
    RESTAURANT_SINGLE_LANE_WIDTH, RESTAURANT_TWO_LANE_WIDTH, build_overrides)

PKG = os.path.join(os.path.dirname(__file__), '..')
PARAMS = os.path.join(PKG, 'config', 'nav2_params.yaml')


@pytest.fixture(scope='module')
def nav2_params():
    with open(PARAMS) as f:
        return yaml.safe_load(f)


# ---------------------------------------------------------------- 기준 숫자

def test_lane_widths_come_from_restaurant_geometry(nav2_params):
    body = 2 * RESTAURANT_HALF_WIDTH + 2 * RESTAURANT_BODY_CLEARANCE
    assert body == pytest.approx(0.737)
    # 0.737 + 5° 비틀림(0.565·sin 5°) + 따라가기 ±0.05 + 칸 0.05 ≈ 0.94
    assert RESTAURANT_SINGLE_LANE_WIDTH == pytest.approx(
        body + 2 * RESTAURANT_HALF_LENGTH * math.sin(math.radians(5)) + 0.10 + 0.05)
    assert RESTAURANT_SINGLE_LANE_WIDTH == pytest.approx(0.94, abs=0.005)
    assert RESTAURANT_TWO_LANE_WIDTH == pytest.approx(1.474)
    # 칸 몫 = 전역 costmap 해상도
    assert nav2_profile.RESTAURANT_LANE_CELL == nav2_params['global_costmap']['global_costmap']['ros__parameters'][
        'resolution']


# ---------------------------------------------------------------- 작은 가짜 지도

def _write_map(folder, name, blocked, resolution=0.05, origin=(0.0, 0.0)):
    """blocked: 행 0이 아래쪽인 bool 배열 → map_server 꼴 pgm + yaml."""
    img = np.where(blocked, 0, 254).astype(np.uint8)[::-1]
    with open(os.path.join(folder, name + '.pgm'), 'wb') as f:
        f.write(f'P5\n{img.shape[1]} {img.shape[0]}\n255\n'.encode() + img.tobytes())
    with open(os.path.join(folder, name + '.yaml'), 'w') as f:
        yaml.safe_dump({'image': name + '.pgm', 'mode': 'trinary', 'resolution': resolution,
                        'origin': [origin[0], origin[1], 0.0], 'negate': 0, 'occupied_thresh': 0.65,
                        'free_thresh': 0.25}, f)


def _room(size_m=6.0, res=0.05):
    n = int(round(size_m / res))
    blocked = np.zeros((n, n), bool)
    blocked[:2, :] = blocked[-2:, :] = blocked[:, :2] = blocked[:, -2:] = True
    return blocked


def _inputs(tmp_path, blocked, lanes, stations, off_lane_cost=40, ramp=0.3, tube=10.0):
    folder = str(tmp_path)
    _write_map(folder, 'room', blocked)
    with open(os.path.join(folder, 'lanes.yaml'), 'w') as f:
        yaml.safe_dump({'mask': {'grid_map': 'room', 'ramp': ramp, 'off_lane_cost': off_lane_cost, 'narrow_cost': 252,
                                 'tube_half_width': tube},
                        'default_width': 0.3, 'lanes': lanes}, f)
    with open(os.path.join(folder, 'stations.yaml'), 'w') as f:
        yaml.safe_dump({'stations': {k: [v[0], v[1], 0.0] for k, v in stations.items()}}, f)
    paths = {'lanes': os.path.join(folder, 'lanes.yaml'), 'maps': folder,
             'stations': os.path.join(folder, 'stations.yaml'), 'nav2_params': PARAMS}
    return lm.load_inputs(paths, ['room'])


def _cost_at(inp, mask, x, y):
    i, j = inp['grid'].cell_of(x, y)
    return int(mask[j, i])


# ---------------------------------------------------------------- 마스크

def test_mask_values_lane_zero_ramp_off_lane_and_narrow(tmp_path):
    lanes = [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}]
    inp = _inputs(tmp_path, _room(), lanes, {'a': (1.0, 3.0), 'b': (5.0, 3.0)})
    mask = lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])
    assert _cost_at(inp, mask, 3.0, 3.0) == 0              # 가운데 선
    assert _cost_at(inp, mask, 3.0, 3.12) == 0             # 띠 반폭 0.15 안
    assert 0 < _cost_at(inp, mask, 3.0, 3.32) < 40         # ramp 중간
    assert _cost_at(inp, mask, 3.0, 4.5) == 40             # 길 밖 바닥
    # 벽(안쪽 끝 0.1 m)에서 한 대 폭 반(0.47 m) 안 = 로봇 중심이 여기 있으면 0.94 m 슬롯이 안 들어간다
    assert _cost_at(inp, mask, 3.0, 0.4) == 252
    assert _cost_at(inp, mask, 3.0, 0.65) == 40
    assert mask.max() <= lm.INSCRIBED - 1                  # lethal·내접은 쓰지 않는다


def test_mask_narrow_outside_tube(tmp_path):
    """12/3 행동 1: 가운데 선에서 tube_half_width(0.8) 밖 바닥은 narrow(252, NavFn이 피한다), 안은 길 밖 비용."""
    lanes = [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}]
    inp = _inputs(tmp_path, _room(), lanes, {'a': (1.0, 3.0)}, tube=0.8)
    mask = lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])
    assert _cost_at(inp, mask, 3.0, 3.75) == 40
    assert _cost_at(inp, mask, 3.0, 3.9) == 252 and _cost_at(inp, mask, 3.0, 2.1) == 252


def test_tube_must_fit_rotating_body(tmp_path):
    inp = _inputs(tmp_path, _room(), [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}], {'a': (1.0, 3.0)})
    inp['lane_cfg']['mask']['tube_half_width'] = 0.4
    with pytest.raises(ValueError):
        lm.tube_half_width(inp['lane_cfg'])


def test_mask_rejects_lethal_values(tmp_path):
    inp = _inputs(tmp_path, _room(), [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}], {'a': (1.0, 3.0)},
                  off_lane_cost=253)
    with pytest.raises(ValueError):
        lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])


def test_write_mask_is_deterministic_and_marks_generated(tmp_path):
    inp = _inputs(tmp_path, _room(), [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}], {'a': (2.0, 2.0)})
    mask = lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])
    meta = {'width_maps': ['room'], 'files': inp['files']}
    blobs = []
    for k in range(2):
        out = str(tmp_path / f'out{k}.yaml')
        lm.write_mask(lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps']), inp['grid'],
                      out, meta, inp['lane_cfg'])
        with open(out, 'rb') as f:
            text = f.read()
        with open(out[:-5] + '.pgm', 'rb') as f:
            blobs.append((text.replace(f'out{k}'.encode(), b'out'), f.read()))
    assert blobs[0] == blobs[1]
    assert '손으로 고치지 않는다' in blobs[0][0].decode()
    meta_yaml = yaml.safe_load(blobs[0][0])
    assert meta_yaml['mode'] == 'raw'
    # 다시 읽으면 같은 값 (행 방향 포함)
    back = lm.read_pgm(str(tmp_path / 'out0.pgm'))[::-1]
    assert np.array_equal(back, mask)


def test_connectors_drop_perpendicular_to_nearest_lane(tmp_path):
    lanes = [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}, {'name': 'side', 'points': [[5.0, 1.0], [5.0, 5.0]]}]
    inp = _inputs(tmp_path, _room(), lanes, {'a': (2.0, 2.2), 'b': (4.4, 4.0)})
    conns = {c['station']: c for c in lm.connectors(inp['stations'], inp['lane_cfg']['lanes'], 0.3)}
    assert conns['a']['lane'] == 'mid'
    assert conns['a']['points'][1] == pytest.approx([2.0, 3.0])
    assert conns['b']['lane'] == 'side'
    assert conns['b']['points'][1] == pytest.approx([5.0, 4.0])


# ---------------------------------------------------------------- 검사 (a) 폭 (b) 연결

@pytest.mark.parametrize('gap,expected', [(0.80, 'blocked'), (1.20, 'single'), (2.00, 'two_way')])
def test_width_is_measured_perpendicular_to_lane(tmp_path, gap, expected):
    blocked = _room()
    res = 0.05
    lo = int(round((3.0 - gap / 2) / res))
    hi = int(round((3.0 + gap / 2) / res))
    blocked[:lo, 40:80] = True    # x 2~4 m 사이만 좁은 통로
    blocked[hi:, 40:80] = True
    inp = _inputs(tmp_path, blocked, [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}], {'a': (1.0, 3.0)})
    widths = [w for w in lm.lane_widths(inp['lane_cfg']['lanes'], inp['width_maps']) if w['lane'] == 'mid']
    assert widths[0]['min_width'] == pytest.approx(gap, abs=0.03)
    assert lm.width_class(widths[0]['min_width']) == expected


def test_width_uses_narrower_of_width_sources(tmp_path):
    wide = _room()
    narrow = _room()
    narrow[:int(round(2.5 / 0.05)), 40:80] = True
    narrow[int(round(3.5 / 0.05)):, 40:80] = True
    folder = str(tmp_path)
    _write_map(folder, 'eye', narrow)
    inp = _inputs(tmp_path, wide, [{'name': 'mid', 'points': [[1.0, 3.0], [5.0, 3.0]]}], {'a': (1.0, 3.0)})
    inp['width_maps'].append(lm.GridMap(os.path.join(folder, 'eye.yaml')))
    w = lm.lane_widths(inp['lane_cfg']['lanes'], inp['width_maps'])[0]
    assert w['per_map']['room'] > 4.0
    assert w['min_width'] == pytest.approx(1.0, abs=0.03)


def test_components_split_when_lanes_do_not_touch(tmp_path):
    lanes = [{'name': 'a', 'points': [[1.0, 1.0], [2.0, 1.0]]}, {'name': 'b', 'points': [[2.0, 1.0], [2.0, 3.0]]},
             {'name': 'c', 'points': [[4.0, 4.0], [5.0, 4.0]]}]
    inp = _inputs(tmp_path, _room(), lanes, {'s': (1.5, 1.5)})
    comps = lm.lane_components(inp['lane_cfg']['lanes'])
    assert comps == [['a', 'b'], ['c']]


# ---------------------------------------------------------------- 검사 (c) NavFn 흉내

def test_navfn_cell_cost_matches_navfn_set_costmap():
    cost = lm.navfn_cell_cost(np.array([0, 40, 252, 253, 254]))
    assert cost[:3] == pytest.approx([50.0, 82.0, 251.6])
    assert np.isinf(cost[3]) and np.isinf(cost[4])


@pytest.mark.parametrize('off_lane_cost,follows', [(10, False), (40, True)])
def test_off_lane_cost_above_sqrt2_ratio_keeps_navfn_on_corner(tmp_path, off_lane_cost, follows):
    """ㄱ자 길: 길 밖 비용 비율 r = (50 + 0.8c)/50이 √2보다 작으면(c < 26) 빈 바닥에서 모서리를 대각선으로 자른다."""
    lanes = [{'name': 'l', 'points': [[1.0, 1.0], [5.0, 1.0], [5.0, 5.0]]}]
    inp = _inputs(tmp_path, _room(), lanes, {'a': (1.0, 1.0), 'b': (5.0, 5.0)}, off_lane_cost=off_lane_cost)
    mask = lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])
    stats = lm.route_stats(inp, mask)
    assert (stats['mean_follow'] > 0.9) == follows
    assert stats['base_mean_follow'] < 0.5   # 길 비용이 없으면 대각선


# ---------------------------------------------------------------- 저장소 식당 길 지도

@pytest.fixture(scope='module')
def restaurant():
    inp = lm.load_inputs(lm.default_paths())
    mask = lm.build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])
    return inp, mask


def test_committed_mask_matches_regenerated(restaurant, tmp_path):
    """저장소 마스크 = 지금 길 파일·지도·정차 자리로 다시 만든 것 (손으로 고치지 않았고, 원본을 고친 뒤 build를 돌렸다)."""
    inp, mask = restaurant
    out = str(tmp_path / 'restaurant_lane_mask.yaml')
    lm.write_mask(mask, inp['grid'], out, {'width_maps': [m.name for m in inp['width_maps']], 'files': inp['files']},
                  inp['lane_cfg'])
    committed = lm.default_paths()['out']
    for suffix in ('.yaml', '.pgm'):
        with open(out[:-5] + suffix, 'rb') as f, open(committed[:-5] + suffix, 'rb') as g:
            assert f.read() == g.read(), f'{committed[:-5] + suffix}: ros2 run amr_bringup lane_map build 로 다시 만든다'


def test_restaurant_lane_check_passes(restaurant):
    """오프라인 검사: 모든 길 폭 ≥ 한 대 폭, 39개 정차 자리가 한 길망, 길 비용으로 늘어나는 경로 길이가 상한 안."""
    inp, mask = restaurant
    s = lm.summary(lm.run_check(inp, mask))
    assert lm.check_passes(s) == []
    assert s['stations'] == 39 and s['stations_connected'] and s['pairs'] == 39 * 38 // 2
    # 길을 따르는 몫이 길 비용 없을 때보다 뚜렷이 크다
    assert s['mean_follow'] > s['base_mean_follow'] + 0.2
    # 정차 자리는 모두 한 대 폭 슬롯 안 (마스크 narrow_cost 밖)
    assert s['min_station_clearance'][1] >= RESTAURANT_SINGLE_LANE_WIDTH / 2
    # 한 대 폭 구간: 6인석 사이 십자 통로(1.0 m)는 반드시 들어간다 - 구역 허가가 맡을 곳
    singles = {w['lane'] for w in s['single_lane_segments']}
    assert {'six_mid', 'six_cross'} <= singles


def test_restaurant_lane_file_is_sane(restaurant):
    inp, mask = restaurant
    cfg = inp['lane_cfg']
    assert cfg['mask']['grid_map'] == 'restaurant_gt'
    assert 0 < cfg['mask']['off_lane_cost'] < cfg['mask']['narrow_cost'] <= lm.INSCRIBED - 1
    # 길 밖 비용 비율이 √2를 넘는다 (ㄱ자 모서리를 자르지 않는다)
    assert (lm.NAVFN_NEUTRAL + lm.NAVFN_FACTOR * cfg['mask']['off_lane_cost']) / lm.NAVFN_NEUTRAL > math.sqrt(2)
    assert mask.shape == (inp['grid'].height, inp['grid'].width)


# ---------------------------------------------------------------- nav2 프로필

def test_lane_layer_only_on_restaurant_global_costmap(nav2_params):
    base = nav2_params['global_costmap']['global_costmap']['ros__parameters']['plugins']
    for choice in ('none', 'keepout', 'speed'):
        gc = build_overrides(nav2_params, 'restaurant', choice, 'odometry/local')['global_costmap']['global_costmap'][
            'ros__parameters']
        plugins = gc['plugins']
        # 기본 층 다음, 필터 앞 (필터를 붙여도 길 층이 빠지지 않는다)
        assert plugins[:len(base)] == base
        assert plugins[len(base)] == RESTAURANT_LANE_LAYER
        assert plugins.count(RESTAURANT_LANE_LAYER) == 1
        assert len(plugins) == len(base) + (1 if choice == 'none' else 2)
        layer = gc[RESTAURANT_LANE_LAYER]
        assert layer['plugin'] == 'amr_nav2_plugins::LaneCostLayer'
        assert layer['enabled'] is True
        assert layer['mask_yaml'] == RESTAURANT_LANE_MASK
        lc = build_overrides(nav2_params, 'restaurant', choice, 'odometry/local')['local_costmap']['local_costmap'][
            'ros__parameters']
        assert RESTAURANT_LANE_LAYER not in lc and RESTAURANT_LANE_LAYER not in lc.get('plugins', [])
        wh = build_overrides(nav2_params, 'warehouse', choice, 'odometry/local')['global_costmap']['global_costmap'][
            'ros__parameters']
        assert RESTAURANT_LANE_LAYER not in wh.get('plugins', []) and RESTAURANT_LANE_LAYER not in wh


def test_lane_mask_package_path_points_at_installed_lanes_folder():
    # package://amr_bringup/lanes/... = setup.py가 lanes/*를 share/amr_bringup/lanes에 설치
    prefix = 'package://amr_bringup/'
    assert RESTAURANT_LANE_MASK.startswith(prefix)
    assert os.path.exists(os.path.join(PKG, RESTAURANT_LANE_MASK[len(prefix):]))
    with open(os.path.join(PKG, 'setup.py')) as f:
        assert "glob('lanes/*')" in f.read()
