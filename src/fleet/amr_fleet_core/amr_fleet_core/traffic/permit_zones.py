"""지도에서 한 대 폭 통로를 찾아 구역 허가(한 방향) 구역을 통로 구간마다 만든다. ROS 비의존.

    PYTHONPATH=src/fleet/amr_fleet_core python3 -m amr_fleet_core.traffic.permit_zones \\
        src/localization/amr_mapping/maps/restaurant_gt.yaml \\
        src/fleet/amr_fleet_manager/config/stations_restaurant.yaml \\
        -o src/fleet/amr_fleet_manager/config/zones_restaurant.yaml \\
        --png src/fleet/amr_fleet_manager/config/zones_restaurant.png

상용 서빙·물류 로봇은 설치 기사가 지도에 "한 대만 들어가는 구역"을 손으로 그린다. 여기서는 후보를 지도에서 뽑고
사람은 그림(--png)으로 확인만 한다. 결과 파일은 config/zones.yaml 형식이다.

12/3 다시 설계 (길 지도 설계안 4절 ①): 전에는 지름 1.42 m 원이 못 들어가는 칸을 좁은 칸으로 보아, 1.0 m 통로 두 개가
만나는 교차점(원 지름 약 1.36 m)까지 좁은 칸이 되었다. 그래서 + 자 통로 세 구간이 한 구역(8.2 m², 11/29에는 블록 전체
한 구역 정원 1)으로 이어져, 한 대가 들어가면 덩어리 전체가 다른 방향에 잠겼다. 지금은

1. 폭 = 칸을 지나는 동서·남북 연속 빈 칸 줄 중 짧은 쪽 (_axis_runs). 통로 안 칸은 통로 폭, 교차점 칸은 두 줄이 다 길어서
   넓은 칸이 된다 - 교차점은 구역에 들어가지 않는다(기다리는 자리). 식당 통로는 모두 동서·남북으로 나 있다
2. 등급 (기준 숫자는 아래 상수, amr_bringup nav2_profile 원본과 값 일치 테스트):
   폭 ≥ TWO_LANE_WIDTH_M(1.47): 두 대가 엇갈린다 → 구역 없음
   ONE_LANE_WIDTH_M(0.94) ≤ 폭 < 1.47: 한 대 폭 → 구역 (같은 방향만 함께)
   폭 < 0.94: 못 지나간다 → 구역 없음 (전역 costmap이 비싸게 한다, 그림에만 표시)
3. 폭은 로봇 눈으로 잰다 (width_source). 경로 지도(restaurant_gt)는 로봇 키 아래 물체를 다 칠한 지도이고, 위치추정 지도
   (restaurant_loc)는 LiDAR 높이(0.37~0.39 m) 단면이다. 'both'(기본)는 두 지도 중 하나라도 막힌 곳을 막힌 것으로 본다:
   LiDAR가 보는 의자·벤치 다리 + 몸에 닿는 테이블 상판. 위치추정 지도 칸(0.025 m)에서 재서 경로 지도 칸(0.05 m)에 옮긴다
4. 통로 구간 = 한 대 폭 칸 중 남북 통로·동서 통로 각각의 연결 요소. 같은 통로가 몸 길이보다 짧은 넓은 틈으로 갈리면
   잇는다(4인석 사이 통로는 의자 쌍마다 0.4 m씩만 좁다). 길이가 min_length_m(몸 길이) 미만이면 문턱이라 뺀다
5. 로봇이 다니는 곳만: 정차 자리 모든 쌍의 최단 경로(경로 지도, 로봇 반폭만큼 벽에서 떨어진 칸, 8방향)가 지나거나,
   양 끝이 다 넓은 곳으로 열린 지나가는 통로. 막다른 틈·방 구석은 빠진다
6. 통로 구간마다 구역 하나, 사각형 하나. 옆으로는 로봇 중심이 설 수 있는 칸만, 길이 방향 양 끝에 end_margin_m(몸 반길이
   + 위치 오차: 나오는 로봇 몸이 다 빠진 뒤 반납). 끝 여유는 교차점·넓은 곳 쪽으로 나가지만 이웃 구간 사각형과 겹치기
   전에서 멈춘다
7. 정차 자리가 들어가면 그 자리가 빠지도록 사각형 한 변을 줄인다. 일을 마친 로봇은 내린 자리에 그대로 서 있어서
   (11/28 restaurant_headon) 구역 안이면 허가를 계속 쥐고, 다른 로봇이 못 들어간다
8. 같은 방향 정원 = 구역 길이에 따라가는 로봇이 몇 대 들어가나 (ONE_WAY_CAPACITY 상한). 짧은 구간은 1

알려진 한계: 식당 6인석 + 자 교차점은 1.0 x 1.0 m라 로봇(0.565 m)이 정지선(zone_stop_margin_m 1.0)을 지켜 서 있을 수
없다. 남북으로 곧장 지나는 로봇은 남쪽 구간을 쥔 채 북쪽 구간을 기다리게 되어, 마주 오는 로봇과 서로 기다리면 서버가
허가를 회수(REVOKED → 후진)해서 푼다 (traffic/zones.py 교착 해소)

shortcut: map = world 지도만 다룬다 (식당 restaurant_gt, map_origin_in_world [0, 0, 0]). 다른 지도에 쓰려면
area_world로 바꾸는 world ← map 변환을 더한다.
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

Rect = Tuple[float, float, float, float]   # x_min, x_max, y_min, y_max (m)

# --- 기준 숫자. 원본은 amr_bringup nav2_profile (RESTAURANT_HALF_*, RESTAURANT_BODY_CLEARANCE, restaurant_passable_width).
# amr_fleet_core는 amr_bringup을 import할 수 없어 같은 식으로 계산하고, amr_bringup test_permit_zone_widths가 값을 비교한다
BODY_LENGTH_M = 0.565           # 서빙 로봇 몸 (body:=serving)
BODY_WIDTH_M = 0.537
POSE_ERROR_M = 0.05             # 위치 오차 e (식당 amcl p95 3~5 cm, 12/2 공통 약속)
SAFETY_GAP_M = 0.05             # 안전선 s (안전 노드 side_margin)
# MPPI가 충돌 검사에 쓰는 키운 몸 폭 = 몸 ⊕ (e + s)
MPPI_BODY_WIDTH_M = BODY_WIDTH_M + 2 * (POSE_ERROR_M + SAFETY_GAP_M)                 # 0.737
YAW_WOBBLE_M = 0.05             # 몸이 5° 틀어지면 옆으로 더 차지하는 폭 (몸 길이 0.565 x sin 5° = 0.049)
TRACKING_ERROR_M = 0.10         # 경로 따라가기 오차 ±0.05
COSTMAP_CELL_M = 0.05           # 로컬 costmap 한 칸 (LiDAR 점이 든 칸 전체가 장애물)
# 한 대가 지나갈 폭: 이보다 좁으면 못 지나간다 (구역 대상 아님)
ONE_LANE_WIDTH_M = MPPI_BODY_WIDTH_M + YAW_WOBBLE_M + TRACKING_ERROR_M + COSTMAP_CELL_M   # 0.937
# 두 대가 엇갈릴 폭: 키운 몸 두 개. 이보다 좁으면 한 번에 한 방향만 지나간다
TWO_LANE_WIDTH_M = 2 * MPPI_BODY_WIDTH_M                                               # 1.474
ROBOT_HALF_WIDTH_M = BODY_WIDTH_M / 2

# 같은 방향 정원 상한. 정원이 크면 반대쪽은 그만큼 오래 비기를 기다린다(줄이 다 나가는 시간). 5대 중 같은 방향 2대가
# 겹치는 경우(매장에서 연달아 같은 테이블 블록으로)를 받는 2로 둔다. 구간이 짧으면 실제 정원은 더 작다 (capacity_for)
ONE_WAY_CAPACITY = 2
# 따라가는 로봇 한 대가 차지하는 길이: 몸 길이 + 안전 노드 정지 거리 0.3 m + 앞뒤 위치 오차
FOLLOW_SLOT_M = BODY_LENGTH_M + 0.3 + 2 * POSE_ERROR_M                                 # 0.965
# 이보다 짧은 좁은 곳은 구역이 아니다(문턱). 몸 길이 이상이면 마주 온 두 대가 통로 안에서 코를 맞댈 수 있다.
# 전에는 1.0 m였는데 4인석 사이 1.0 m 통로가 의자 쌍마다 0.4 m 조각으로 갈려 빠졌다
MIN_LENGTH_M = BODY_LENGTH_M
# 길이 방향 양 끝 여유: 나오는 로봇 몸(반길이 0.2825)이 다 빠지고(+ 위치 오차) 반납한다 (11/16 restaurant_headon: 몸을 다
# 빼기 전에 반납하면 기다리던 로봇이 입구에서 막힌다). 0.2825 + 0.05 = 0.33을 칸(0.05)으로 올림. 전에는 0.6 m였는데
# 교차점(1.0 m)을 넘어 이웃 구간까지 덮었다
END_MARGIN_M = 0.35
SNAP_MAX_M = 0.5                # 정차 자리에서 이보다 멀리 있는 칸으로만 갈 수 있으면 지도·정차 자리가 어긋난 것
FREE_MIN = 250                  # 빈 칸(254)만. 미관측(205)은 벽 밖이다 (amr_mapping tools/restaurant_map.py)
WIDTH_SOURCES = ('both', 'loc', 'gt')


@dataclass
class Grid:
    free: np.ndarray            # bool, [행 = y(남→북), 열 = x]
    resolution: float
    origin: Tuple[float, float]

    def cell_center(self, rows, cols):
        return (self.origin[0] + (np.asarray(cols) + 0.5) * self.resolution,
                self.origin[1] + (np.asarray(rows) + 0.5) * self.resolution)


@dataclass
class Widths:
    """경로 지도 칸마다 로봇 눈으로 잰 동서·남북 연속 빈 칸 길이 (m). 막힌 칸은 0."""
    run_x: np.ndarray
    run_y: np.ndarray
    source: str

    @property
    def width(self) -> np.ndarray:
        return np.minimum(self.run_x, self.run_y)


@dataclass
class Zone:
    rect: Rect
    along_y: bool               # 남북 통로
    width_min_m: float          # 구간 안(최단 경로가 지나는 칸) 폭 최솟값·최댓값
    width_max_m: float
    capacity: int
    stations: List[str]

    @property
    def rects(self) -> List[Rect]:
        return [self.rect]

    @property
    def bbox(self) -> Rect:
        return self.rect

    @property
    def length_m(self) -> float:
        r = self.rect
        return r[3] - r[2] if self.along_y else r[1] - r[0]

    @property
    def area_m2(self) -> float:
        r = self.rect
        return (r[1] - r[0]) * (r[3] - r[2])


def read_pgm(path: Path) -> np.ndarray:
    """P5(8비트) PGM. 주석 줄(#)을 건너뛴다."""
    data = path.read_bytes()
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
    w, h = int(fields[1]), int(fields[2])
    return np.frombuffer(data, np.uint8, w * h, pos + 1).reshape(h, w)


def read_map(map_yaml: Path) -> Grid:
    meta = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))
    if meta.get('negate', 0):
        raise ValueError(f'{map_yaml}: negate 0 지도만 다룬다')
    img = read_pgm(map_yaml.parent / meta['image'])[::-1]     # PGM 첫 줄이 북쪽 끝
    return Grid(img >= FREE_MIN, float(meta['resolution']), (float(meta['origin'][0]), float(meta['origin'][1])))


def loc_map_for(map_yaml: Path) -> Path:
    """경로 지도 옆 위치추정 지도 (restaurant_gt → restaurant_loc, system.launch localization_map:=auto와 같은 규칙)."""
    return map_yaml.with_name(map_yaml.name.replace('_gt', '_loc'))


def read_stations(path: Path) -> Dict[str, Tuple[float, float]]:
    data = yaml.safe_load(path.read_text(encoding='utf-8'))['stations']
    return {str(k): (float(v[0]), float(v[1])) for k, v in data.items()}


def _clearance(grid: Grid) -> np.ndarray:
    """칸 중심에서 가장 가까운 막힌 칸 가장자리까지 (m). 폭 1.0 m 통로 가운데가 0.475다(가운데 칸이 없다)."""
    return ndimage.distance_transform_edt(grid.free) * grid.resolution - grid.resolution / 2


def _run_lengths(free: np.ndarray, axis: int) -> np.ndarray:
    """빈 칸마다 그 칸이 속한 연속 빈 칸 줄의 길이 (칸 수). axis=1이면 동서 줄, 0이면 남북 줄."""
    f = free if axis == 1 else free.T
    out = np.zeros(f.shape, int)
    for r, row in enumerate(f):
        edges = np.flatnonzero(np.diff(np.concatenate(([0], row.astype(np.int8), [0]))))
        for a, b in zip(edges[::2], edges[1::2]):
            out[r, a:b] = b - a
    return out if axis == 1 else out.T


def _fine_to_coarse(fine: np.ndarray, k: int, shape) -> np.ndarray:
    """k x k 작은 칸 값 중 최댓값을 큰 칸에 (막힌 작은 칸은 0이라 빈 작은 칸 값이 남는다)."""
    h, w = shape
    return fine[:h * k, :w * k].reshape(h, k, w, k).max(axis=(1, 3))


def measure_widths(path_grid: Grid, loc_grid: Optional[Grid] = None, source: str = 'both') -> Widths:
    """로봇 눈 폭 (모듈 설명 1·3). source: 'gt' 경로 지도만, 'loc' 위치추정 지도만, 'both' 둘 다 빈 곳만."""
    if source not in WIDTH_SOURCES:
        raise ValueError(f'폭 소스는 {WIDTH_SOURCES} 중 하나: {source}')
    if source == 'gt' or loc_grid is None:
        if source != 'gt':
            raise ValueError(f"폭 소스 '{source}'에는 위치추정 지도가 필요하다")
        res, free = path_grid.resolution, path_grid.free
        return Widths(_run_lengths(free, 1) * res, _run_lengths(free, 0) * res, source)
    ratio = path_grid.resolution / loc_grid.resolution
    k = int(round(ratio))
    if abs(ratio - k) > 1e-6 or k < 1 or any(abs(a - b) > 1e-6 for a, b in zip(path_grid.origin, loc_grid.origin)):
        raise ValueError('위치추정 지도는 경로 지도와 원점이 같고 칸 크기가 정수배로 작아야 한다')
    h, w = path_grid.free.shape
    if loc_grid.free.shape[0] < h * k or loc_grid.free.shape[1] < w * k:
        raise ValueError('위치추정 지도가 경로 지도보다 작다')
    free = loc_grid.free[:h * k, :w * k].copy()
    if source == 'both':
        free &= np.repeat(np.repeat(path_grid.free, k, axis=0), k, axis=1)
    res = loc_grid.resolution
    run_x = np.where(free, _run_lengths(free, 1) * res, 0.0)
    run_y = np.where(free, _run_lengths(free, 0) * res, 0.0)
    return Widths(_fine_to_coarse(run_x, k, (h, w)), _fine_to_coarse(run_y, k, (h, w)), source)


def _on_shortest_paths(grid: Grid, traversable: np.ndarray, stations: Dict[str, Tuple[float, float]],
                       pairs: bool = False):
    """정차 자리 모든 쌍의 최단 경로 위 칸 (같은 길이 경로가 여럿이면 모두).

    pairs=True면 (칸 bool 배열, 쌍마다 경로 칸 목록 {(a, b): [(r, c), ...]}, 길이 {(a, b): m})도 돌려준다 (추정용).
    """
    n = int(traversable.sum())
    idx = np.full(traversable.shape, -1)
    idx[traversable] = np.arange(n)
    h, w = traversable.shape
    rows, cols, wts = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = idx[0:h - dy, max(0, -dx):w - max(0, dx)]
        b = idx[dy:h, max(0, dx):w - max(0, -dx)]
        m = (a >= 0) & (b >= 0)
        rows.append(a[m])
        cols.append(b[m])
        wts.append(np.full(int(m.sum()), grid.resolution * math.hypot(dx, dy)))
    graph = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsr()

    tr, tc = np.nonzero(traversable)
    tx, ty = grid.cell_center(tr, tc)
    names, sources = list(stations), []
    for name in names:
        x, y = stations[name]
        d2 = (tx - x) ** 2 + (ty - y) ** 2
        j = int(np.argmin(d2))
        if d2[j] > SNAP_MAX_M ** 2:
            raise ValueError(f'정차 자리 {name} ({x}, {y}) 근처 {SNAP_MAX_M} m 안에 로봇이 설 칸이 없다')
        sources.append(idx[tr[j], tc[j]])
    dist, pred = dijkstra(graph, directed=False, indices=sources, return_predecessors=True)
    on = np.zeros(n, bool)
    routes, lengths = {}, {}
    for i in range(len(sources)):
        for j in range(i + 1, len(sources)):
            d = dist[i, sources[j]]
            if not np.isfinite(d):
                continue
            on |= np.abs(dist[i] + dist[j] - d) < 1e-6
            if pairs:
                cells, v = [], sources[j]
                while v != sources[i] and v >= 0:
                    cells.append(v)
                    v = pred[i, v]
                cells.append(sources[i])
                routes[(names[i], names[j])] = [(int(tr[c]), int(tc[c])) for c in reversed(cells)]
                lengths[(names[i], names[j])] = float(d)
    out = np.zeros(traversable.shape, bool)
    out[traversable] = on
    return (out, routes, lengths) if pairs else out


def _bbox_cells(mask: np.ndarray) -> Tuple[int, int, int, int]:
    r, c = np.nonzero(mask)
    return int(c.min()), int(c.max()) + 1, int(r.min()), int(r.max()) + 1


def _overlap(a: Rect, b: Rect) -> bool:
    """넓이가 있게 겹치나 (변이 맞닿는 것은 겹침이 아니다)."""
    return a[0] < b[1] - 1e-9 and b[0] < a[1] - 1e-9 and a[2] < b[3] - 1e-9 and b[2] < a[3] - 1e-9


def _inside(rect: Rect, p: Tuple[float, float]) -> bool:
    return rect[0] <= p[0] <= rect[1] and rect[2] <= p[1] <= rect[3]


def _clip_out(rect: Rect, p: Tuple[float, float], eps: float, res: float, keep: np.ndarray) -> Optional[Rect]:
    """p(와 eps 여유)가 빠지도록 한 변을 칸 경계로 옮긴다. 덮던 좁은 통로 칸(keep, [N, 2] 좌표)을 가장 적게 잃는 변,
    같으면 넓이가 가장 많이 남는 변. 어느 변을 옮겨도 남는 게 없으면 None."""
    x0, x1, y0, y1 = rect
    lo = lambda v: math.floor(round(v / res, 6)) * res     # noqa: E731
    hi = lambda v: math.ceil(round(v / res, 6)) * res      # noqa: E731
    options = [(hi(p[0] + eps), x1, y0, y1), (x0, lo(p[0] - eps), y0, y1),
               (x0, x1, hi(p[1] + eps), y1), (x0, x1, y0, lo(p[1] - eps))]

    def score(r):
        x, y = keep[:, 0], keep[:, 1]
        kept = int(np.count_nonzero((x >= r[0]) & (x <= r[1]) & (y >= r[2]) & (y <= r[3])))
        return kept, (r[1] - r[0]) * (r[3] - r[2])

    options = [r for r in options if r[0] < r[1] and r[2] < r[3]]
    return max(options, key=score) if options else None


def capacity_for(length_m: float, max_capacity: int = ONE_WAY_CAPACITY) -> int:
    """같은 방향 정원: 구역 사각형 안에 로봇 중심이 FOLLOW_SLOT_M 간격으로 몇 개 서나 (상한 max_capacity)."""
    return max(1, min(max_capacity, int(length_m // FOLLOW_SLOT_M) + 1))


def classify(widths: Widths, free: np.ndarray, one_lane_m: float = ONE_LANE_WIDTH_M,
             two_lane_m: float = TWO_LANE_WIDTH_M) -> Tuple[np.ndarray, np.ndarray]:
    """(한 대 폭 칸, 못 지나갈 칸). 경로 지도에서 빈 칸만 본다."""
    w = widths.width
    seen = free & (w > 0)
    return seen & (w >= one_lane_m) & (w < two_lane_m), seen & (w < one_lane_m)


def permit_zones(grid: Grid, stations: Dict[str, Tuple[float, float]], widths: Optional[Widths] = None, *,
                 one_lane_m: float = ONE_LANE_WIDTH_M, two_lane_m: float = TWO_LANE_WIDTH_M,
                 robot_half_width_m: float = ROBOT_HALF_WIDTH_M, min_length_m: float = MIN_LENGTH_M,
                 end_margin_m: float = END_MARGIN_M, max_capacity: int = ONE_WAY_CAPACITY,
                 debug: Optional[dict] = None) -> List[Zone]:
    """grid는 경로 지도(최단 경로·로봇 중심 칸), widths는 로봇 눈 폭 (없으면 경로 지도로 잰다)."""
    if widths is None:
        widths = measure_widths(grid, source='gt')
    res, (ox, oy) = grid.resolution, grid.origin
    clear = _clearance(grid)
    traversable = clear >= robot_half_width_m
    one_lane, too_narrow = classify(widths, grid.free, one_lane_m, two_lane_m)
    on_path = _on_shortest_paths(grid, traversable, stations)
    # 동서로 더 좁으면 남북 통로. 교차점 칸은 두 방향 다 길어 one_lane이 아니므로 남북·동서 구간이 교차점에서 끊긴다
    north_south = widths.run_x <= widths.run_y

    pieces = []     # (along_y, 사각형 칸 [c0, c1, r0, r1], 경로 칸 mask)
    # 같은 통로가 몸 길이보다 짧은 넓은 틈으로 갈리면 하나로 잇는다: 그 틈에는 로봇이 서서 기다릴 수 없다. 4인석 사이 통로는
    # 양쪽 의자 두 쌍 사이(0.4 m씩)만 좁고 가운데 0.2 m는 테이블 끝까지라 넓다 (12/2 소크 대치 대부분이 이 통로, #397).
    # 교차점(1.0 m)은 몸 길이보다 길어 잇지 않는다. 틈은 로봇 중심이 설 수 있는 칸으로만 잇는다 - 가운데에 물체가 있는
    # 막다른 두 주머니(바깥쪽 4인석 사이)를 하나로 이으면 지나가는 통로로 잘못 본다
    half = int(BODY_LENGTH_M / res / 2)
    for along_y, part in ((True, one_lane & north_south), (False, one_lane & ~north_south)):
        bridge = np.ones((2 * half + 1, 1) if along_y else (1, 2 * half + 1), bool)
        labels, count = ndimage.label(ndimage.binary_dilation(part, bridge) & (part | traversable))
        for k in range(1, count + 1):
            comp = (labels == k) & part
            if not (comp & traversable).any():
                continue
            # 옆으로는 로봇 중심이 설 수 있는 칸만, 길이 방향은 구간 전체 (옆으로 늘리면 테이블·옆 통로까지 덮는다)
            c0, c1, r0, r1 = _bbox_cells(comp & traversable)
            if ((r1 - r0) if along_y else (c1 - c0)) * res + 1e-9 < min_length_m:
                continue
            # 로봇이 다니는 곳: 정차 자리 사이 최단 경로가 지나거나, 양 끝이 다 넓은 곳으로 열린 지나가는 통로.
            # NavFn은 팽창 비용 경로라 최단 경로와 다른 통로를 고를 수 있다(4인석 사이 통로는 모양이 다 같다).
            # 막다른 틈·방 구석은 빠진다
            if not (comp & on_path).any() and not _open_both_ends((c0, c1, r0, r1), along_y, traversable & ~one_lane,
                                                                  half):
                continue
            pieces.append((along_y, [c0, c1, r0, r1], comp & traversable))

    # 길이 방향 양 끝 여유: 모든 끝을 한 칸씩 돌아가며 늘리고, 다른 구간 사각형(지금 크기)과 겹치게 되는 끝은 멈춘다.
    # 교차점에서 만나는 남북·동서 구간은 여유를 나눠 갖는다
    m_cells = int(math.ceil(end_margin_m / res - 1e-6))
    ends = [(i, end, step) for i, (along_y, _, _) in enumerate(pieces)
            for end, step in (((2, -1), (3, 1)) if along_y else ((0, -1), (1, 1)))]
    stopped = set()
    for _ in range(m_cells):
        for i, end, step in ends:
            if (i, end) in stopped:
                continue
            cells = pieces[i][1]
            trial = list(cells)
            trial[end] += step
            if any(j != i and _cells_overlap(trial, pieces[j][1]) for j in range(len(pieces))):
                stopped.add((i, end))
                continue
            cells[:] = trial

    kept = np.zeros(grid.free.shape, bool)
    for _, _, used in pieces:
        kept |= used
    keep_xy = np.column_stack(grid.cell_center(*np.nonzero(kept)))
    w = widths.width
    zones = []
    for along_y, (c0, c1, r0, r1), used in pieces:
        rect: Optional[Rect] = (ox + c0 * res, ox + c1 * res, oy + r0 * res, oy + r1 * res)
        # 정차 자리는 모두 뺀다. 일을 마친 로봇은 내린 자리에 그대로 서 있어서(11/28 restaurant_headon) 구역 안이면
        # 허가를 계속 쥔다
        for p in stations.values():
            if rect is not None and _inside(rect, p):
                rect = _clip_out(rect, p, robot_half_width_m, res, keep_xy)
        if rect is None:
            continue
        rect = tuple(round(float(v), 3) for v in rect)
        length = rect[3] - rect[2] if along_y else rect[1] - rect[0]
        zones.append(Zone(rect, along_y, round(float(w[used].min()), 3), round(float(w[used].max()), 3),
                          capacity_for(length, max_capacity),
                          sorted(n for n, p in stations.items() if _inside(rect, p))))
    zones.sort(key=lambda z: (round(z.rect[0], 2), round(z.rect[2], 2)))
    if debug is not None:
        debug.update(one_lane=one_lane, too_narrow=too_narrow, on_path=on_path, kept=kept)
    return zones


def _open_both_ends(cells, along_y: bool, wide: np.ndarray, reach: int) -> bool:
    """통로(로봇 중심 칸 [c0, c1, r0, r1]) 길이 방향 양 끝 너머 reach칸 안에 넓은 칸(로봇 중심이 서는, 한 대 폭이 아닌)이 있나."""
    c0, c1, r0, r1 = cells
    h, w = wide.shape
    if along_y:
        ends = (wide[max(0, r0 - reach):r0, c0:c1], wide[r1:min(h, r1 + reach), c0:c1])
    else:
        ends = (wide[r0:r1, max(0, c0 - reach):c0], wide[r0:r1, c1:min(w, c1 + reach)])
    return all(e.any() for e in ends)


def _cells_overlap(a, b) -> bool:
    return a[0] < b[1] and b[0] < a[1] and a[2] < b[3] and b[2] < a[3]


def zone_ids(zones: List[Zone]) -> List[str]:
    """lane_ns_01, lane_ew_01 … (남북·동서 따로, 서→동·남→북 순)."""
    out, count = [], {True: 0, False: 0}
    for z in zones:
        count[z.along_y] += 1
        out.append(f"lane_{'ns' if z.along_y else 'ew'}_{count[z.along_y]:02d}")
    return out


def to_yaml(zones: List[Zone], header: str) -> str:
    """구역마다 one_way: true (같은 입구로 들어온 로봇끼리 capacity대까지, amr_fleet_core traffic/zones.py)."""
    lines = [f'# {line}' if line else '#' for line in header.splitlines()] + ['zones:']
    if not zones:
        lines[-1] = 'zones: []'
    for zid, z in zip(zone_ids(zones), zones):
        r = z.rect
        where = ', '.join(z.stations) if z.stations else '없음'
        lines += [f'  - id: {zid}', '    one_way: true', f'    capacity: {z.capacity}',
                  f'    area_world: [{r[0]:g}, {r[1]:g}, {r[2]:g}, {r[3]:g}]',
                  f"    description: {'남북' if z.along_y else '동서'} 통로 폭 {z.width_min_m:.2f}~{z.width_max_m:.2f} m, "
                  f'길이 {z.length_m:.2f} m, {z.area_m2:.2f} m². 안의 정차 자리 {where}']
    return '\n'.join(lines) + '\n'


def draw_png(path: Path, grid: Grid, zones: List[Zone], stations: Dict[str, Tuple[float, float]], debug: dict,
             scale: int = 3, crop: Optional[Rect] = None) -> None:
    from PIL import Image, ImageDraw   # 검토 그림에만 쓴다

    rgb = np.where(grid.free[..., None], 255, 40).repeat(3, axis=2).astype(np.uint8)
    rgb[debug['on_path']] = (190, 210, 250)
    rgb[debug['one_lane']] = (250, 210, 170)
    rgb[debug['one_lane'] & debug['on_path']] = (230, 120, 40)
    rgb[debug['too_narrow']] = (250, 190, 190)
    rgb[debug['too_narrow'] & debug['on_path']] = (200, 30, 30)
    h, w = grid.free.shape
    img = Image.fromarray(rgb[::-1]).resize((w * scale, h * scale), Image.NEAREST)
    draw = ImageDraw.Draw(img)
    res, (ox, oy) = grid.resolution, grid.origin

    def px(x, y):
        return (x - ox) / res * scale, (h - (y - oy) / res) * scale

    for zid, z in zip(zone_ids(zones), zones):
        r = z.rect
        (a, b), (c, d) = px(r[0], r[3]), px(r[1], r[2])
        draw.rectangle([a, b, c, d], outline=(30, 60, 220), width=2)
        draw.text((c + 3, (b + d) / 2 - 5) if z.along_y else (a, d + 2), f'{zid[5:]} c{z.capacity}', fill=(30, 60, 220))
    for name, (x, y) in stations.items():
        a, b = px(x, y)
        draw.ellipse([a - 3, b - 3, a + 3, b + 3], fill=(20, 140, 60))
    legend = [((230, 120, 40), 'one-lane width, on a station-to-station path'), ((250, 210, 170), 'one-lane width'),
              ((200, 30, 30), 'too narrow (< one lane), on a path'), ((250, 190, 190), 'too narrow'),
              ((190, 210, 250), 'shortest paths'), ((30, 60, 220), 'permit zone  <id> c<capacity>'),
              ((20, 140, 60), 'station')]
    for k, (color, text) in enumerate(legend):
        draw.rectangle([8, 8 + 14 * k, 18, 18 + 14 * k], fill=color)
        draw.text((24, 7 + 14 * k), text, fill=(0, 0, 0))
    if crop is not None:
        (a, b), (c, d) = px(crop[0], crop[3]), px(crop[1], crop[2])
        img = img.crop((int(a), int(b), int(c), int(d)))
    img.save(path)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('map_yaml', type=Path, help='경로 지도 (최단 경로·로봇 중심 칸)')
    p.add_argument('stations_yaml', type=Path)
    p.add_argument('-o', '--out', type=Path, required=True, help='config/zones.yaml 형식 출력')
    p.add_argument('--png', type=Path, help='검토 그림 (PIL 필요)')
    p.add_argument('--width-source', choices=WIDTH_SOURCES, default='both',
                   help="폭을 잴 지도: both(경로 지도와 위치추정 지도 중 하나라도 막힌 곳, 기본), loc, gt")
    p.add_argument('--loc-map', type=Path, help='위치추정 지도 yaml (기본: 경로 지도 이름의 _gt → _loc)')
    p.add_argument('--min-length', type=float, default=MIN_LENGTH_M)
    p.add_argument('--end-margin', type=float, default=END_MARGIN_M)
    p.add_argument('--capacity', type=int, default=ONE_WAY_CAPACITY, help='한 방향 구역의 같은 방향 정원 상한')
    a = p.parse_args(argv)

    grid, stations = read_map(a.map_yaml), read_stations(a.stations_yaml)
    loc_path = a.loc_map or loc_map_for(a.map_yaml)
    loc = read_map(loc_path) if a.width_source != 'gt' else None
    widths = measure_widths(grid, loc, a.width_source)
    debug: dict = {}
    zones = permit_zones(grid, stations, widths, min_length_m=a.min_length, end_margin_m=a.end_margin,
                         max_capacity=a.capacity, debug=debug)
    a.out.write_text(to_yaml(zones, header(a.map_yaml.name, loc_path.name if loc else '', a.stations_yaml.name,
                                           a.width_source, a.min_length, a.end_margin, a.capacity)), encoding='utf-8')
    if a.png:
        draw_png(a.png, grid, zones, stations, debug)
    for zid, z in zip(zone_ids(zones), zones):
        print(f'{zid} {z.rect} 폭 {z.width_min_m}~{z.width_max_m} m 길이 {z.length_m:.2f} m {z.area_m2:.2f} m² '
              f'정원 {z.capacity} 정차 자리 {z.stations}')
    return 0


def header(map_name: str, loc_name: str, stations_name: str, width_source: str = 'both',
           min_length: float = MIN_LENGTH_M, end_margin: float = END_MARGIN_M, capacity: int = ONE_WAY_CAPACITY) -> str:
    eye = {'both': f'{map_name} + {loc_name} (둘 중 하나라도 막힌 곳)', 'loc': loc_name, 'gt': map_name}[width_source]
    return HEADER.format(map=map_name, stations=stations_name, eye=eye, one=ONE_LANE_WIDTH_M, two=TWO_LANE_WIDTH_M,
                         min_length=min_length, end_margin=end_margin, capacity=capacity, slot=FOLLOW_SLOT_M)


HEADER = """구역 허가(ZoneRequest/ZoneGrant) 대상 구역, 식당. 한 대 폭 통로 구간마다 한 방향 구역: 같은 입구로 들어온 로봇끼리
capacity대까지 같이 들어가고, 다른 입구로 온 로봇은 구역이 빌 때까지 기다린다 (amr_fleet_core traffic/zones.py 'one_way').
교차점과 넓은 통로는 허가 없음 (교차점은 두 방향 연속 빈 칸이 다 길어 한 대 폭 칸이 아니다).
자동 생성: amr_fleet_core.traffic.permit_zones ({map}, {stations}). 손으로 고치지 말고 다시 만든다.
기준: 로봇 눈 폭({eye}) {one:.3f} m 이상 {two:.3f} m 미만
(한 대 = MPPI 키운 몸 0.737 + 5° 비틀림 0.05 + 따라가기 ±0.05 + costmap 한 칸 0.05, 두 대 = 2 x 0.737; amr_bringup nav2_profile과
값 일치 테스트), 길이 {min_length:g} m 이상, 정차 자리 사이 최단 경로가 지나거나 양 끝이 넓은 곳으로 열린 통로,
길이 방향 양 끝 여유 {end_margin:g} m(이웃 구간과 겹치기 전까지), 정차 자리는 뺀다, 정원 = 구역 길이에 {slot:.3f} m 간격으로
서는 대수(상한 {capacity}).
검토 그림: 같은 이름의 .png (--png로 다시 그린다)

area_world: [x_min, x_max, y_min, y_max] (m, Gazebo world 좌표 = 식당 map 좌표). 로봇 측 규칙은 zones.yaml과 같다."""

if __name__ == '__main__':
    raise SystemExit(main())
