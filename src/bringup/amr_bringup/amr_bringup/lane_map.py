"""식당 "다닐 길 지도": 길 파일(선 + 폭) → 전역 costmap 길 비용 마스크, 그리고 오프라인 검사 (ROS 없이 돈다).

    ros2 run amr_bringup lane_map build                      # lanes/restaurant_lane_mask.{yaml,pgm} 다시 만들기
    ros2 run amr_bringup lane_map check [--png 그림.png] [--sweep]   # 폭·연결·경로 길이 검사 (초 단위)

12/3 주행 설계 v2: "검사한 길로 다니고, 한 대만 지나갈 곳은 순서대로, 막힘은 예외". 전역 NavFn이 아무 빈 바닥이 아니라
검사한 길을 따르게, 길 파일에서 비용 마스크를 만들어 planner_server 안 costmap 층(amr_nav2_plugins LaneCostLayer)이
전역 costmap에 max로 더한다 (새 프로세스 0).

마스크 값 (Nav2 costmap 값, lethal은 쓰지 않는다 - 다른 길이 없으면 지나갈 수 있어야 한다):
- 길 띠(가운데 선에서 폭/2 안) 0, 띠 밖 ramp [m] 동안 off_lane_cost까지 곧게 오른다, 그 밖 바닥은 off_lane_cost
- "한 대 폭 미만" 자리는 narrow_cost(≤ 252): 로봇 중심이 여기 있으면 양옆 RESTAURANT_SINGLE_LANE_WIDTH / 2 안에 장애물이
  있는 자리 (폭 소스 지도들의 장애물 합집합까지 거리). 통로 전체가 그렇다면 그 통로가 한 대 폭보다 좁다는 뜻이다

폭은 로봇 눈(LiDAR 높이 기하)으로 잰다: 기본 폭 소스 = restaurant_gt(경로 지도, 충돌 상자 통째) + restaurant_loc(LiDAR
높이 0.37~0.39 m 단면)의 장애물 합집합 - 둘 중 좁은 쪽. 경로 지도는 문제 통로에서 로컬 costmap보다 넓게 보인다는 보고가 있어
(narrow-aisle 조사 중) 폭 소스는 --width-map으로 바꿀 수 있다.

NavFn 흉내: 칸 비용 = COST_NEUTRAL 50 + COST_FACTOR 0.8 × costmap 값, 253 이상은 막힘 (nav2_navfn_planner navfn.cpp
setCostmap). 정적 지도 + 팽창(식당 전역 0.85, nav2_params 전역 cost_scaling_factor·footprint) 위에 마스크를 max로 얹고
8방향 Dijkstra(간선 = 거리 × 두 칸 비용 평균)로 정차 자리 모든 쌍의 최단 경로를 구한다. NavFn은 4방향 파면 + 보간이라
길이는 조금 다르지만, 같은 근사로 "길 비용 있음/없음"을 비교하므로 늘어난 비율은 비교할 만하다.
"""

import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np
import yaml

from amr_bringup.nav2_profile import (
    RESTAURANT_BODY_CLEARANCE, RESTAURANT_CIRCUMSCRIBED_RADIUS, RESTAURANT_GLOBAL_INFLATION_RADIUS, RESTAURANT_HALF_WIDTH,
    RESTAURANT_SINGLE_LANE_WIDTH, RESTAURANT_TWO_LANE_WIDTH)

# Nav2 costmap 값 (nav2_costmap_2d cost_values.hpp)
LETHAL = 254
INSCRIBED = 253
# NavFn 칸 비용 (nav2_navfn_planner navfn.hpp COST_NEUTRAL·COST_FACTOR, costmap 253 이상 = 막힘)
NAVFN_NEUTRAL = 50.0
NAVFN_FACTOR = 0.8

# 경로가 "길을 따른다"고 보는 가운데 선과의 거리 [m] (띠 반폭 0.15 + NavFn 경로 굴곡·칸 여유)
LANE_FOLLOW_TOL = 0.25
# 폭을 잴 때 한쪽으로 보는 최대 거리 [m] (넓은 홀에서 무한히 재지 않게)
WIDTH_RAY_CAP = 3.0
# 길 선을 따라 폭을 재는 간격 [m]
WIDTH_SAMPLE_STEP = 0.05
# 선분끼리 "이어졌다"고 보는 거리 [m]
JOIN_TOL = 0.02
# 검사 문턱: 길 비용을 넣어 늘어나는 최단 경로 길이 (설계 7절 "경로 길이 증가 상한").
# 평균 비율, 쌍 하나의 추가 거리 [m] (0.8 m/s로 5 s), 길지 않은 쌍(LONG_PAIR 미만)을 뺀 쌍 하나의 비율.
# 짧은 쌍(퇴식구 둘 2.5 m 등)은 길로 나갔다 들어오는 1~2 m가 비율로는 크게 보여 비율 대신 추가 거리로 본다.
# 긴 쌍 비율 35 %: 길 비용과 상관없이 1.37 m 세로 통로(전역 팽창 0.85로 가운데도 비용 약 74)보다 넓은 통로로 돌아가는 쌍이
# 있다 (12/3 off_lane_cost 20~40에서 return_1 → t12 8.1 → 10.5 m, 28~29 %)
MAX_MEAN_INCREASE = 0.05
MAX_EXTRA_M = 4.0
LONG_PAIR = 5.0
MAX_LONG_PAIR_INCREASE = 0.35
# 길 밖 비용 고르기 후보 (--sweep)
SWEEP_COSTS = (0, 10, 20, 26, 30, 40, 50, 60, 80, 120)

_PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


# ---------------------------------------------------------------- 입력

def default_paths() -> dict:
    """저장소 안(src/bringup/amr_bringup)에서 돌면 원본 파일, 설치본이면 share 폴더."""
    src_root = os.path.normpath(os.path.join(_PKG_DIR, '..', '..'))
    source = {
        'lanes': os.path.join(_PKG_DIR, 'lanes', 'restaurant_lanes.yaml'),
        'out': os.path.join(_PKG_DIR, 'lanes', 'restaurant_lane_mask.yaml'),
        'maps': os.path.join(src_root, 'localization', 'amr_mapping', 'maps'),
        'stations': os.path.join(src_root, 'fleet', 'amr_fleet_manager', 'config', 'stations_restaurant.yaml'),
        'nav2_params': os.path.join(_PKG_DIR, 'config', 'nav2_params.yaml'),
    }
    if os.path.exists(source['lanes']) and os.path.isdir(source['maps']):
        return source
    from ament_index_python.packages import get_package_share_directory
    bringup = get_package_share_directory('amr_bringup')
    return {
        'lanes': os.path.join(bringup, 'lanes', 'restaurant_lanes.yaml'),
        'out': os.path.join(bringup, 'lanes', 'restaurant_lane_mask.yaml'),
        'maps': os.path.join(get_package_share_directory('amr_mapping'), 'maps'),
        'stations': os.path.join(get_package_share_directory('amr_fleet_manager'), 'config', 'stations_restaurant.yaml'),
        'nav2_params': os.path.join(bringup, 'config', 'nav2_params.yaml'),
    }


class GridMap:
    """map_server 지도 하나. blocked/occupied 배열은 행 0이 아래쪽(y 작은 쪽), 열 0이 x 작은 쪽."""

    def __init__(self, yaml_path: str):
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        self.path = yaml_path
        self.name = os.path.splitext(os.path.basename(yaml_path))[0]
        self.resolution = float(meta['resolution'])
        self.origin = (float(meta['origin'][0]), float(meta['origin'][1]))
        pixels = read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
        img = pixels[::-1]
        # 점유(0) = 장애물. 지도 밖(205, 외벽 바깥)도 폭을 잴 때는 막힌 곳으로 본다. 빈 칸 = 254
        self.occupied = img < 128
        self.blocked = img < 250
        self.height, self.width = img.shape

    def cell_of(self, x, y):
        i = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int)
        j = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int)
        return i, j

    def centers(self):
        xs = self.origin[0] + (np.arange(self.width) + 0.5) * self.resolution
        ys = self.origin[1] + (np.arange(self.height) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)

    def blocked_at(self, x, y):
        i, j = self.cell_of(x, y)
        inside = (i >= 0) & (i < self.width) & (j >= 0) & (j < self.height)
        out = np.ones(np.shape(i), bool)
        out[inside] = self.blocked[j[inside], i[inside]]
        return out


def read_pgm(path: str) -> np.ndarray:
    """P5 PGM(8비트, 머리말 주석 허용) → 행 0이 위쪽인 uint8 배열."""
    with open(path, 'rb') as f:
        data = f.read()
    fields, pos = [], 0
    while len(fields) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(data[pos:end])
        pos = end
    if fields[0] != b'P5' or int(fields[3]) > 255:
        raise ValueError(f'{path}: 8비트 P5 PGM만 읽는다')
    width, height = int(fields[1]), int(fields[2])
    pos += 1
    return np.frombuffer(data[pos:pos + width * height], np.uint8).reshape(height, width).copy()


def load_lanes(path: str) -> dict:
    with open(path) as f:
        cfg = yaml.safe_load(f)
    default_width = float(cfg.get('default_width', 0.3))
    lanes = []
    for lane in cfg['lanes']:
        pts = np.asarray(lane['points'], float)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 2:
            raise ValueError(f'길 {lane.get("name")}: points는 [[x, y], ...] 두 점 이상')
        lanes.append({'name': str(lane['name']), 'points': pts, 'width': float(lane.get('width', default_width)),
                      'kind': 'lane'})
    names = [ln['name'] for ln in lanes]
    if len(set(names)) != len(names):
        raise ValueError('길 이름이 겹친다')
    return {'mask': dict(cfg['mask']), 'default_width': default_width, 'lanes': lanes}


def load_stations(path: str) -> dict:
    with open(path) as f:
        st = yaml.safe_load(f)['stations']
    return {name: (float(v[0]), float(v[1])) for name, v in sorted(st.items())}


# ---------------------------------------------------------------- 기하

def segments(lines: list) -> list:
    out = []
    for ln in lines:
        for k in range(len(ln['points']) - 1):
            out.append((ln, ln['points'][k], ln['points'][k + 1]))
    return out


def point_segment(px, py, a, b):
    """점(배열 가능) → 선분 ab 거리와 발."""
    d = b - a
    length2 = float(d @ d)
    t = np.clip(((px - a[0]) * d[0] + (py - a[1]) * d[1]) / length2, 0.0, 1.0) if length2 > 0 else 0.0 * px
    fx, fy = a[0] + t * d[0], a[1] + t * d[1]
    return np.hypot(px - fx, py - fy), fx, fy


def connectors(stations: dict, lanes: list, width: float) -> list:
    """정차 자리마다 가장 가까운 길 선분에 수직으로 내린 짧은 연결 (자리 → 발). 같은 거리면 길 파일 앞쪽 길."""
    segs = segments(lanes)
    out = []
    for name, (x, y) in stations.items():
        best = None
        for ln, a, b in segs:
            dist, fx, fy = point_segment(x, y, a, b)
            if best is None or float(dist) < best[0] - 1e-9:
                best = (float(dist), float(fx), float(fy), ln['name'])
        out.append({'name': f'to_{name}', 'station': name, 'lane': best[3], 'length': best[0], 'kind': 'connector',
                    'width': width, 'points': np.array([[x, y], [best[1], best[2]]])})
    return out


def distance_to_lines(grid: GridMap, lines: list):
    """칸 중심마다 (가운데 선까지 거리 - 띠 반폭)의 최솟값과 가운데 선까지 거리의 최솟값."""
    gx, gy = grid.centers()
    edge = np.full(gx.shape, np.inf)
    center = np.full(gx.shape, np.inf)
    for ln, a, b in segments(lines):
        if np.allclose(a, b):
            continue
        dist, _, _ = point_segment(gx, gy, a, b)
        edge = np.minimum(edge, dist - ln['width'] / 2)
        center = np.minimum(center, dist)
    return edge, center


def _edge_cells(m: GridMap):
    """막힌 칸 중 빈 칸과 맞닿은 칸의 중심 좌표 (점에서 장애물까지 가장 가까운 곳은 늘 이 칸들 중 하나)."""
    b = m.blocked
    pad = np.pad(b, 1, constant_values=True)
    free_nb = ~pad[:-2, 1:-1] | ~pad[2:, 1:-1] | ~pad[1:-1, :-2] | ~pad[1:-1, 2:]
    jj, ii = np.nonzero(b & free_nb)
    return np.column_stack([m.origin[0] + (ii + 0.5) * m.resolution, m.origin[1] + (jj + 0.5) * m.resolution])


def point_clearance(px, py, width_maps: list) -> np.ndarray:
    """점에서 폭 소스 지도들의 장애물(합집합) 칸 경계까지 거리 [m] (칸을 정사각형으로 보고 정확히)."""
    from scipy.spatial import cKDTree
    pts = np.column_stack([np.ravel(px), np.ravel(py)])
    out = np.full(len(pts), np.inf)
    for m in width_maps:
        edges = _edge_cells(m)
        if not len(edges):
            continue
        k = min(8, len(edges))
        _, idx = cKDTree(edges).query(pts, k=k)
        idx = idx.reshape(len(pts), k)
        h = m.resolution / 2
        dx = np.maximum(np.abs(pts[:, 0:1] - edges[idx, 0]) - h, 0.0)
        dy = np.maximum(np.abs(pts[:, 1:2] - edges[idx, 1]) - h, 0.0)
        out = np.minimum(out, np.hypot(dx, dy).min(axis=1))
        out[m.blocked_at(pts[:, 0], pts[:, 1])] = 0.0
    return out.reshape(np.shape(px))


# 칸 안 여러 점 중 가장 큰 여유를 칸 여유로 (5 x 5)
_CELL_SUBSAMPLES = 5


def clearance(grid: GridMap, width_maps: list, cell_max: bool = True) -> np.ndarray:
    """grid 칸마다 장애물(폭 소스 합집합)까지 여유 [m].

    cell_max: 칸 안 어딘가(5 x 5 점)에 로봇 중심을 둘 때 가장 큰 여유. 한 대 폭 기준에 칸 한 칸(0.05)이 이미 들어 있어,
    1.0 m 통로처럼 기준보다 몇 cm 넓은 곳이 칸 중심 위치 운에 따라 막히지 않게 한다 (12/3 칸 중심만 보았을 때 6인석 사이
    1.0 m 통로 가운데 칸까지 narrow_cost가 되어, 폭 검사는 통과인데 NavFn은 그 통로를 5배 비용으로 보았다).
    cell_max False면 칸 중심 한 점의 여유.
    """
    from scipy import ndimage
    gx, gy = grid.centers()
    # 거친 값: 칸 중심 거리 변환 (중심끼리 거리 - 반 칸, 보수적). 문턱 근처 칸만 정확히 다시 잰다
    rough = np.full(gx.shape, np.inf)
    for m in width_maps:
        edt = ndimage.distance_transform_edt(~m.blocked) * m.resolution - m.resolution / 2
        i, j = m.cell_of(gx, gy)
        inside = (i >= 0) & (i < m.width) & (j >= 0) & (j < m.height)
        sampled = np.zeros(gx.shape)
        sampled[inside] = edt[j[inside], i[inside]]
        rough = np.minimum(rough, np.maximum(sampled, 0.0))
    if not cell_max:
        return point_clearance(gx, gy, width_maps)
    half = RESTAURANT_SINGLE_LANE_WIDTH / 2
    slack = grid.resolution * 1.5 + max(m.resolution for m in width_maps)
    near = (rough > half - slack) & (rough < half + slack)
    out = rough.copy()
    if near.any():
        offs = (np.arange(_CELL_SUBSAMPLES) + 0.5) / _CELL_SUBSAMPLES - 0.5
        ox, oy = np.meshgrid(offs * grid.resolution, offs * grid.resolution)
        sx = gx[near][:, None] + ox.ravel()[None, :]
        sy = gy[near][:, None] + oy.ravel()[None, :]
        out[near] = point_clearance(sx, sy, width_maps).max(axis=1)
    return out


# ---------------------------------------------------------------- 마스크

def build_mask(lane_cfg: dict, stations: dict, grid: GridMap, width_maps: list, off_lane_cost=None) -> np.ndarray:
    """길 비용 마스크 (uint8, 행 0이 아래쪽). off_lane_cost를 주면 길 파일 값 대신 쓴다 (--sweep)."""
    mask_cfg = lane_cfg['mask']
    off = float(mask_cfg['off_lane_cost'] if off_lane_cost is None else off_lane_cost)
    ramp = float(mask_cfg['ramp'])
    narrow = int(mask_cfg['narrow_cost'])
    if not 0 <= off <= INSCRIBED - 1 or not 0 <= narrow <= INSCRIBED - 1:
        raise ValueError(f'마스크 값은 0~{INSCRIBED - 1} (lethal·내접은 쓰지 않는다)')
    lines = lane_cfg['lanes'] + connectors(stations, lane_cfg['lanes'], lane_cfg['default_width'])
    edge, center = distance_to_lines(grid, lines)
    frac = np.clip(edge / ramp, 0.0, 1.0) if ramp > 0 else (edge > 0).astype(float)
    lane_cost = np.rint(frac * off)
    narrow_cells = clearance(grid, width_maps) < RESTAURANT_SINGLE_LANE_WIDTH / 2
    # 길 관 밖(가운데 선에서 tube_half_width 넘게)은 narrow_cost: NavFn이 길에서 멀리 떨어진 빈 바닥으로 경로를 내지 않게
    # (12/3 운용 개념 행동 1 "정해진 길만"). lethal이 아니라 관 밖에서 출발해도(위치 튐) 경로는 나온다.
    # 로컬 costmap에는 벽을 두지 않는다 (12/3 검토: 로컬은 odom 프레임이라 지도 마스크를 그대로 못 얹고, MPPI 몸 검사가
    # 테두리만 봐 몸이 한 번 걸치면 모든 궤적이 충돌로 얼어붙는다. guest1 비집기는 관 안(0.5 m)이라 벽으로 막지도 못했다)
    outside = center > tube_half_width(lane_cfg)
    return np.maximum(lane_cost, np.where(narrow_cells | outside, narrow, 0)).astype(np.uint8)


def tube_half_width(lane_cfg: dict) -> float:
    """길 관 반폭 [m]: 전역 경로(로봇 중심)가 낼 수 있는 띠는 가운데 선 ± 이 값 (운용 개념 12/3 행동 1 "정해진 길만")."""
    value = float(lane_cfg['mask']['tube_half_width'])
    # 아래 한계: 키운 몸 외접. 이보다 좁으면 길 꺾는 곳에서 NavFn이 몸이 도는 자리조차 관 밖(252)으로 본다
    need = RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE
    if value < need:
        raise ValueError(f'tube_half_width {value} < 키운 몸 외접 {need:.3f} (관 안에서 못 돈다)')
    return value


def _sha256(path: str) -> str:
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def write_mask(mask: np.ndarray, grid: GridMap, out_yaml: str, inputs: dict, lane_cfg: dict) -> None:
    """마스크를 PGM(P5, 픽셀 = costmap 값) + map_server 꼴 yaml(mode raw)로. 시각 등 바뀌는 값은 넣지 않는다 (같은 입력 → 같은 바이트)."""
    base = os.path.splitext(out_yaml)[0]
    pgm = base + '.pgm'
    note = '생성물: 손으로 고치지 않는다. 원본 lanes/restaurant_lanes.yaml, 다시 만들기: ros2 run amr_bringup lane_map build'
    header = f'P5\n# {note}\n{grid.width} {grid.height}\n255\n'.encode('utf-8')
    with open(pgm, 'wb') as f:
        f.write(header + np.ascontiguousarray(mask[::-1]).tobytes())
    m = lane_cfg['mask']
    lines = [
        f'# {note}',
        '# 식당 전역 costmap 길 비용 마스크 (amr_nav2_plugins LaneCostLayer가 읽어 전역 costmap과 max로 합친다).',
        '# 픽셀 값 = Nav2 costmap 값 그대로 (mode raw): 길 위 0, 길 밖 off_lane_cost, 한 대 폭 미만·길 관 밖 narrow_cost. '
        'lethal 없음',
        f'image: {os.path.basename(pgm)}',
        'mode: raw',
        f'resolution: {grid.resolution}',
        f'origin: [{grid.origin[0]}, {grid.origin[1]}, 0.0]',
        'negate: 0',
        'occupied_thresh: 0.65',
        'free_thresh: 0.25',
        'lane_mask:',
        f'  grid_map: {grid.name}',
        f'  width_maps: [{", ".join(sorted(inputs["width_maps"]))}]',
        f'  single_lane_width: {RESTAURANT_SINGLE_LANE_WIDTH:.4f}',
        f'  off_lane_cost: {m["off_lane_cost"]}',
        f'  ramp: {m["ramp"]}',
        f'  narrow_cost: {m["narrow_cost"]}',
        f'  tube_half_width: {m["tube_half_width"]}',
        '  inputs_sha256:',
    ]
    for key in sorted(inputs['files']):
        lines.append(f'    {key}: {_sha256(inputs["files"][key])}')
    with open(out_yaml, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')


# ---------------------------------------------------------------- 검사 (a) 폭

def lane_widths(lines: list, width_maps: list) -> list:
    """길 선분마다 가운데 선에서 수직으로 양쪽 장애물까지 잰 폭 (폭 소스 중 좁은 쪽, 한쪽 최대 WIDTH_RAY_CAP)."""
    out = []
    for ln, a, b in segments(lines):
        d = b - a
        length = float(np.hypot(*d))
        if length < 1e-9:
            continue
        u = d / length
        n = np.array([-u[1], u[0]])
        s = np.linspace(0.0, length, max(2, int(math.ceil(length / WIDTH_SAMPLE_STEP)) + 1))
        px = a[0] + s * u[0]
        py = a[1] + s * u[1]
        widths = np.full(s.shape, np.inf)
        per_map = {}
        for m in width_maps:
            t = np.arange(0.0, WIDTH_RAY_CAP + 1e-9, m.resolution / 2)
            side = []
            for sign in (1.0, -1.0):
                rx = px[:, None] + sign * t[None, :] * n[0]
                ry = py[:, None] + sign * t[None, :] * n[1]
                hit = m.blocked_at(rx, ry)
                first = np.where(hit.any(axis=1), hit.argmax(axis=1), len(t) - 1)
                side.append(t[first])
            w = side[0] + side[1]
            w[m.blocked_at(px, py)] = 0.0
            per_map[m.name] = float(w.min())
            widths = np.minimum(widths, w)
        k = int(widths.argmin())
        out.append({'lane': ln['name'], 'kind': ln['kind'], 'from': a.tolist(), 'to': b.tolist(), 'length': length,
                    'min_width': float(widths[k]), 'at': [float(px[k]), float(py[k])], 'per_map': per_map})
    return out


def width_class(width: float) -> str:
    if width < RESTAURANT_SINGLE_LANE_WIDTH:
        return 'blocked'
    if width < RESTAURANT_TWO_LANE_WIDTH:
        return 'single'
    return 'two_way'


# ---------------------------------------------------------------- 검사 (b) 연결

def _seg_dist(a, b, c, d) -> float:
    def ccw(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    if ccw(a, b, c) * ccw(a, b, d) < 0 and ccw(c, d, a) * ccw(c, d, b) < 0:
        return 0.0
    return float(min(point_segment(c[0], c[1], a, b)[0], point_segment(d[0], d[1], a, b)[0],
                     point_segment(a[0], a[1], c, d)[0], point_segment(b[0], b[1], c, d)[0]))


def lane_components(lines: list) -> list:
    """서로 닿는 선분끼리 묶은 덩어리 (길 이름 집합 목록)."""
    segs = segments(lines)
    parent = list(range(len(segs)))

    def find(k):
        while parent[k] != k:
            parent[k] = parent[parent[k]]
            k = parent[k]
        return k
    for p in range(len(segs)):
        for q in range(p + 1, len(segs)):
            if segs[p][0] is segs[q][0] or _seg_dist(segs[p][1], segs[p][2], segs[q][1], segs[q][2]) <= JOIN_TOL:
                parent[find(p)] = find(q)
    groups = {}
    for k, (ln, _, _) in enumerate(segs):
        groups.setdefault(find(k), set()).add(ln['name'])
    return sorted((sorted(g) for g in groups.values()), key=lambda g: g[0])


# ---------------------------------------------------------------- 검사 (c) NavFn 흉내 최단 경로

def inflated_costmap(grid: GridMap, nav2_params: dict) -> np.ndarray:
    """정적 층 + 팽창 층 (식당 전역: 반경 RESTAURANT_GLOBAL_INFLATION_RADIUS, nav2_params 전역 cost_scaling_factor·padding)."""
    from scipy import ndimage
    params = nav2_params['global_costmap']['global_costmap']['ros__parameters']
    scaling = float(params['inflation_layer']['cost_scaling_factor'])
    inscribed = RESTAURANT_HALF_WIDTH + float(params['footprint_padding'])
    dist = ndimage.distance_transform_edt(~grid.occupied) * grid.resolution
    cost = np.where(dist <= RESTAURANT_GLOBAL_INFLATION_RADIUS,
                    np.floor((INSCRIBED - 1) * np.exp(-scaling * (dist - inscribed))), 0.0)
    cost = np.where(dist <= inscribed, INSCRIBED, cost)
    return np.where(grid.occupied, LETHAL, cost).astype(np.int32)


def navfn_cell_cost(costmap: np.ndarray) -> np.ndarray:
    """NavFn setCostmap: 253 이상 = 막힘(inf), 그 밖은 50 + 0.8 × 값 (253 미만으로 자름)."""
    cost = np.minimum(NAVFN_NEUTRAL + NAVFN_FACTOR * costmap, LETHAL - 1.0)
    return np.where(costmap >= INSCRIBED, np.inf, cost)


def _graph(cell_cost: np.ndarray):
    from scipy import sparse
    h, w = cell_cost.shape
    idx = np.arange(h * w).reshape(h, w)
    free = np.isfinite(cell_cost)
    rows, cols, vals = [], [], []
    for dj, di in ((0, 1), (1, 0), (1, 1), (1, -1)):
        step = math.hypot(di, dj)
        j0, j1 = max(0, -dj), h - max(0, dj)
        i0, i1 = max(0, -di), w - max(0, di)
        a = (slice(j0, j1), slice(i0, i1))
        b = (slice(j0 + dj, j1 + dj), slice(i0 + di, i1 + di))
        ok = free[a] & free[b]
        weight = step * (cell_cost[a] + cell_cost[b]) / 2
        for p, q in ((a, b), (b, a)):
            rows.append(idx[p][ok])
            cols.append(idx[q][ok])
            vals.append(weight[ok])
    return sparse.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(h * w, h * w))


def shortest_paths(cell_cost: np.ndarray, starts: list) -> dict:
    """정차 자리 칸 모든 쌍 (i < j) → 칸 경로 (행 j, 열 i 목록). 닿지 않으면 None."""
    from scipy.sparse import csgraph
    h, w = cell_cost.shape
    src = [j * w + i for i, j in starts]
    _, pred = csgraph.dijkstra(_graph(cell_cost), indices=src, return_predecessors=True)
    paths = {}
    for p in range(len(src)):
        for q in range(p + 1, len(src)):
            node, path = src[q], []
            while node >= 0 and node != src[p]:
                path.append(node)
                node = pred[p, node]
            paths[(p, q)] = None if node < 0 else [src[p]] + path[::-1]
    return paths


def path_length(path: list, w: int, resolution: float) -> float:
    cells = np.asarray(path)
    jj, ii = cells // w, cells % w
    return float(np.hypot(np.diff(ii), np.diff(jj)).sum() * resolution)


def path_follow(path: list, w: int, resolution: float, center_dist: np.ndarray) -> float:
    """경로 길이 중 길 가운데 선(연결 포함)에서 LANE_FOLLOW_TOL 안에 있는 몫."""
    cells = np.asarray(path)
    jj, ii = cells // w, cells % w
    step = np.hypot(np.diff(ii), np.diff(jj))
    on = center_dist[jj, ii] <= LANE_FOLLOW_TOL
    seg_on = (on[:-1] & on[1:]).astype(float) + 0.5 * (on[:-1] ^ on[1:])
    total = step.sum()
    return float((step * seg_on).sum() / total) if total > 0 else 1.0


# ---------------------------------------------------------------- 검사 묶음

def load_inputs(paths: dict, width_map_names=None) -> dict:
    lane_cfg = load_lanes(paths['lanes'])
    grid = GridMap(os.path.join(paths['maps'], lane_cfg['mask']['grid_map'] + '.yaml'))
    names = list(width_map_names) if width_map_names else ['restaurant_gt', 'restaurant_loc']
    width_maps = [GridMap(n if n.endswith('.yaml') else os.path.join(paths['maps'], n + '.yaml')) for n in names]
    with open(paths['nav2_params']) as f:
        nav2_params = yaml.safe_load(f)
    stations = load_stations(paths['stations'])
    files = {'lanes': paths['lanes'], 'stations': paths['stations'], grid.name: grid.path}
    for m in width_maps:
        files[m.name] = m.path
        files[m.name + '_image'] = os.path.join(os.path.dirname(m.path), _image_name(m.path))
    files[grid.name + '_image'] = os.path.join(os.path.dirname(grid.path), _image_name(grid.path))
    return {'lane_cfg': lane_cfg, 'grid': grid, 'width_maps': width_maps, 'nav2_params': nav2_params,
            'stations': stations, 'files': files}


def _image_name(yaml_path: str) -> str:
    with open(yaml_path) as f:
        return yaml.safe_load(f)['image']


def route_stats(inp: dict, mask, base_cost=None, base_paths=None) -> dict:
    grid = inp['grid']
    lines = inp['lane_cfg']['lanes'] + connectors(inp['stations'], inp['lane_cfg']['lanes'],
                                                  inp['lane_cfg']['default_width'])
    _, center = distance_to_lines(grid, lines)
    if base_cost is None:
        base_cost = inflated_costmap(grid, inp['nav2_params'])
    names = list(inp['stations'])
    starts = [tuple(int(v) for v in grid.cell_of(*inp['stations'][n])) for n in names]
    if base_paths is None:
        base_paths = shortest_paths(navfn_cell_cost(base_cost), starts)
    lane_paths = shortest_paths(navfn_cell_cost(np.maximum(base_cost, mask.astype(np.int32))), starts)
    rows = []
    for (p, q), path in lane_paths.items():
        base = base_paths[(p, q)]
        if path is None or base is None:
            rows.append({'from': names[p], 'to': names[q], 'reachable': False})
            continue
        l0 = path_length(base, grid.width, grid.resolution)
        l1 = path_length(path, grid.width, grid.resolution)
        rows.append({'from': names[p], 'to': names[q], 'reachable': True, 'base_length': l0, 'lane_length': l1,
                     'increase': (l1 - l0) / l0 if l0 > 0 else 0.0,
                     'follow': path_follow(path, grid.width, grid.resolution, center),
                     'base_follow': path_follow(base, grid.width, grid.resolution, center),
                     'path': path, 'base_path': base})
    ok = [r for r in rows if r['reachable']]
    inc = np.array([r['increase'] for r in ok]) if ok else np.zeros(1)
    fol = np.array([r['follow'] for r in ok]) if ok else np.zeros(1)
    worst = max(ok, key=lambda r: r['increase']) if ok else None
    worst_extra = max(ok, key=lambda r: r['lane_length'] - r['base_length']) if ok else None
    long_inc = [r['increase'] for r in ok if r['base_length'] >= LONG_PAIR]
    return {'pairs': len(rows), 'unreachable': [(r['from'], r['to']) for r in rows if not r['reachable']],
            'mean_increase': float(inc.mean()), 'max_increase': float(inc.max()),
            'max_long_increase': float(max(long_inc, default=0.0)),
            'max_extra_m': float(max((r['lane_length'] - r['base_length'] for r in ok), default=0.0)),
            'worst': worst, 'worst_extra': worst_extra, 'mean_follow': float(fol.mean()), 'min_follow': float(fol.min()),
            'base_mean_follow': float(np.mean([r['base_follow'] for r in ok])) if ok else 0.0,
            'rows': rows, 'base_cost': base_cost, 'base_paths': base_paths}


def run_check(inp: dict, mask: np.ndarray) -> dict:
    lane_cfg = inp['lane_cfg']
    conns = connectors(inp['stations'], lane_cfg['lanes'], lane_cfg['default_width'])
    widths = lane_widths(lane_cfg['lanes'] + conns, inp['width_maps'])
    comps = lane_components(lane_cfg['lanes'] + conns)
    station_comp = {}
    for c in conns:
        for k, g in enumerate(comps):
            if c['name'] in g:
                station_comp[c['station']] = k
    routes = route_stats(inp, mask)
    names = list(inp['stations'])
    xy = np.array([inp['stations'][n] for n in names])
    clear = point_clearance(xy[:, 0], xy[:, 1], inp['width_maps'])
    station_clear = {n: float(c) for n, c in zip(names, clear)}
    return {
        'widths': widths,
        'width_fail': [w for w in widths if width_class(w['min_width']) == 'blocked'],
        'single': [w for w in widths if width_class(w['min_width']) == 'single'],
        'components': comps,
        'stations_connected': len(set(station_comp.values())) == 1 and len(station_comp) == len(inp['stations']),
        'station_count': len(inp['stations']),
        'station_clearance': station_clear,
        'connectors': conns,
        'routes': routes,
    }


def sweep(inp: dict, costs=SWEEP_COSTS) -> list:
    base_cost = inflated_costmap(inp['grid'], inp['nav2_params'])
    out, base_paths = [], None
    for c in costs:
        mask = build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'], off_lane_cost=c)
        r = route_stats(inp, mask, base_cost=base_cost, base_paths=base_paths)
        base_paths = r['base_paths']
        out.append({'off_lane_cost': c, 'navfn_ratio': (NAVFN_NEUTRAL + NAVFN_FACTOR * c) / NAVFN_NEUTRAL,
                    'mean_increase': r['mean_increase'], 'max_increase': r['max_increase'],
                    'max_long_increase': r['max_long_increase'],
                    'max_extra_m': r['max_extra_m'], 'mean_follow': r['mean_follow'], 'min_follow': r['min_follow'],
                    'base_mean_follow': r['base_mean_follow'],
                    'worst': (r['worst']['from'], r['worst']['to']) if r['worst'] else None})
    return out


# ---------------------------------------------------------------- 검토 그림 (d)

def render_png(inp: dict, mask: np.ndarray, result: dict, path: str, scale: int = 3) -> None:
    from PIL import Image, ImageDraw
    grid = inp['grid']
    off = max(1, int(inp['lane_cfg']['mask']['off_lane_cost']))
    narrow = int(inp['lane_cfg']['mask']['narrow_cost'])
    rgb = np.zeros((grid.height, grid.width, 3), np.uint8)
    t = np.clip(mask.astype(float) / off, 0, 1)[..., None]
    lane_col, floor_col = np.array([190, 235, 190]), np.array([250, 250, 250])
    rgb[:] = (lane_col * (1 - t) + floor_col * t).astype(np.uint8)
    rgb[mask >= narrow] = (255, 205, 150)
    rgb[grid.occupied] = (40, 40, 40)
    img = Image.fromarray(rgb[::-1]).resize((grid.width * scale, grid.height * scale), Image.NEAREST)
    draw = ImageDraw.Draw(img)

    def px(x, y):
        return ((x - grid.origin[0]) / grid.resolution * scale,
                (grid.height - (y - grid.origin[1]) / grid.resolution) * scale)

    def cell_px(node):
        j, i = divmod(int(node), grid.width)
        return ((i + 0.5) * scale, (grid.height - j - 0.5) * scale)
    worst = result['routes']['worst']
    shown = [x for x in (worst, result['routes']['worst_extra']) if x]
    for x in shown:
        draw.line([cell_px(n) for n in x['base_path']], fill=(150, 80, 200), width=2)
        draw.line([cell_px(n) for n in x['path']], fill=(0, 120, 60), width=2)
    for w in result['widths']:
        cls = width_class(w['min_width'])
        color = {'two_way': (40, 90, 220), 'single': (230, 40, 40), 'blocked': (255, 0, 255)}[cls]
        if w['kind'] == 'connector':
            color = (120, 150, 200)
        draw.line([px(*w['from']), px(*w['to'])], fill=color, width=3 if w['kind'] == 'lane' else 2)
        if cls != 'two_way' and w['kind'] == 'lane':
            ax, ay = px(*w['at'])
            draw.text((ax + 4, ay + 2), f'{w["min_width"]:.2f}', fill=(200, 0, 0))
    for name, (x, y) in inp['stations'].items():
        cx, cy = px(x, y)
        draw.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], outline=(200, 0, 0), width=2)
        draw.text((cx + 5, cy - 12), name, fill=(150, 0, 0))
    r = result['routes']
    legend = [
        f'lanes: blue = two-way (>= {RESTAURANT_TWO_LANE_WIDTH:.2f} m), red = single ({RESTAURANT_SINGLE_LANE_WIDTH:.2f}'
        f'~{RESTAURANT_TWO_LANE_WIDTH:.2f} m, min width labelled), grey-blue = station connector',
        f'mask: green = lane 0, white = off-lane {inp["lane_cfg"]["mask"]["off_lane_cost"]}, orange = narrower than '
        f'single lane ({narrow})',
        f'widths from: {", ".join(m.name for m in inp["width_maps"])} (narrower of both)',
        f'NavFn-like routes, {r["pairs"]} station pairs: length +{r["mean_increase"] * 100:.1f}% mean, '
        f'+{r["max_increase"] * 100:.1f}% max; on-lane {r["mean_follow"] * 100:.0f}% (without lanes '
        f'{r["base_mean_follow"] * 100:.0f}%)',
    ]
    for x, what in zip(shown, ('largest % increase', 'largest extra metres')):
        legend.append(f'{what}: {x["from"]} -> {x["to"]}: green = with lanes {x["lane_length"]:.1f} m, '
                      f'purple = without {x["base_length"]:.1f} m')
    for k, line in enumerate(legend):
        draw.text((10, 10 + 14 * k), line, fill=(0, 0, 0))
    img.save(path)


# ---------------------------------------------------------------- 보고

def summary(result: dict) -> dict:
    r = result['routes']
    return {
        'single_lane_width': round(RESTAURANT_SINGLE_LANE_WIDTH, 4),
        'two_lane_width': round(RESTAURANT_TWO_LANE_WIDTH, 4),
        'width_pass': not result['width_fail'],
        'width_fail': [(w['lane'], round(w['min_width'], 3), [round(v, 2) for v in w['at']]) for w in result['width_fail']],
        'single_lane_segments': [
            {'lane': w['lane'], 'kind': w['kind'], 'from': w['from'], 'to': w['to'], 'min_width': round(w['min_width'], 3),
             'at': [round(v, 2) for v in w['at']], 'per_map': {k: round(v, 3) for k, v in w['per_map'].items()}}
            for w in result['single']],
        'components': len(result['components']),
        'stations_connected': result['stations_connected'],
        'stations': result['station_count'],
        'unreachable_pairs': r['unreachable'],
        'pairs': r['pairs'],
        'mean_increase': round(r['mean_increase'], 4),
        'max_increase': round(r['max_increase'], 4),
        'max_long_increase': round(r['max_long_increase'], 4),
        'max_extra_m': round(r['max_extra_m'], 2),
        'worst_pair': [r['worst']['from'], r['worst']['to'], round(r['worst']['base_length'], 2),
                       round(r['worst']['lane_length'], 2)] if r['worst'] else None,
        'top_extra': [(x['from'], x['to'], round(x['base_length'], 2), round(x['lane_length'], 2))
                      for x in sorted((x for x in r['rows'] if x['reachable']),
                                      key=lambda x: x['base_length'] - x['lane_length'])[:5]],
        'low_follow': [(x['from'], x['to'], round(x['follow'], 2))
                       for x in sorted((x for x in r['rows'] if x['reachable']), key=lambda x: x['follow'])[:5]],
        'mean_follow': round(r['mean_follow'], 3),
        'min_follow': round(r['min_follow'], 3),
        'base_mean_follow': round(r['base_mean_follow'], 3),
        'min_station_clearance': min(result['station_clearance'].items(), key=lambda kv: kv[1]),
        'longest_connector': max(((c['station'], round(c['length'], 2)) for c in result['connectors']),
                                 key=lambda kv: kv[1]),
    }


def check_passes(s: dict) -> list:
    """검사 실패 이유 목록 (비면 통과)."""
    problems = []
    if not s['width_pass']:
        problems.append(f'한 대 폭 미만 구간: {s["width_fail"]}')
    if not s['stations_connected']:
        problems.append(f'길 덩어리 {s["components"]}개 - 정차 자리가 한 길망에 다 이어지지 않았다')
    if s['unreachable_pairs']:
        problems.append(f'경로 없는 쌍: {s["unreachable_pairs"][:5]}')
    if s['mean_increase'] > MAX_MEAN_INCREASE:
        problems.append(f'경로 길이 증가 평균 {s["mean_increase"]:.3f} > {MAX_MEAN_INCREASE}')
    if s['max_extra_m'] > MAX_EXTRA_M:
        problems.append(f'쌍 하나의 경로 추가 거리 {s["max_extra_m"]:.2f} m > {MAX_EXTRA_M}')
    if s['max_long_increase'] > MAX_LONG_PAIR_INCREASE:
        problems.append(f'{LONG_PAIR} m 이상 쌍의 경로 길이 증가 최대 {s["max_long_increase"]:.3f} > {MAX_LONG_PAIR_INCREASE}')
    return problems


def main(argv=None) -> int:
    paths = default_paths()
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('command', choices=('build', 'check'))
    parser.add_argument('--lanes', default=paths['lanes'])
    parser.add_argument('--maps', default=paths['maps'], help='지도 폴더 (grid_map·폭 소스 이름을 여기서 찾는다)')
    parser.add_argument('--width-map', action='append', default=None,
                        help='폭 소스 지도 이름 또는 yaml 경로 (여러 번: 장애물 합집합). 기본 restaurant_gt + restaurant_loc')
    parser.add_argument('--stations', default=paths['stations'])
    parser.add_argument('--nav2-params', default=paths['nav2_params'])
    parser.add_argument('--out', default=paths['out'], help='build: 마스크 yaml 경로 (pgm은 옆에)')
    parser.add_argument('--png', default='', help='check: 검토 그림 경로')
    parser.add_argument('--sweep', action='store_true', help='check: 길 밖 비용 후보별 경로 길이·길 따르기 표')
    parser.add_argument('--json', default='', help='check: 결과 요약 JSON 경로')
    args = parser.parse_args(argv)
    paths.update({'lanes': args.lanes, 'maps': args.maps, 'stations': args.stations, 'nav2_params': args.nav2_params})
    inp = load_inputs(paths, args.width_map)
    mask = build_mask(inp['lane_cfg'], inp['stations'], inp['grid'], inp['width_maps'])
    if args.command == 'build':
        write_mask(mask, inp['grid'], args.out, {'width_maps': [m.name for m in inp['width_maps']],
                                                 'files': inp['files']}, inp['lane_cfg'])
        print(f'마스크: {args.out} ({inp["grid"].width} x {inp["grid"].height}, 값 {sorted(set(np.unique(mask).tolist()))[:6]}...)')
        return 0
    result = run_check(inp, mask)
    s = summary(result)
    print(json.dumps(s, ensure_ascii=False, indent=1))
    if args.sweep:
        print(f'off_lane_cost  NavFn배  증가평균  증가최대  {LONG_PAIR:.0f}m+최대  최대추가m  길따름평균  길따름최소  최악쌍')
        for row in sweep(inp):
            print(f'{row["off_lane_cost"]:>12}  {row["navfn_ratio"]:.2f}  {row["mean_increase"] * 100:7.2f}%  '
                  f'{row["max_increase"] * 100:7.2f}%  {row["max_long_increase"] * 100:7.2f}%  {row["max_extra_m"]:8.2f}  '
                  f'{row["mean_follow"] * 100:9.1f}%  {row["min_follow"] * 100:9.1f}%  {row["worst"]}')
    if args.png:
        render_png(inp, mask, result, args.png)
        print(f'그림: {args.png}')
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump(s, f, ensure_ascii=False, indent=1)
    problems = check_passes(s)
    for p in problems:
        print('실패:', p)
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
