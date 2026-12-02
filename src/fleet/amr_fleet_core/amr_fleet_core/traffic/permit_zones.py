"""지도에서 좁은 통로를 찾아 구역 허가(한 방향) 구역을 만든다. ROS 비의존.

    PYTHONPATH=src/fleet/amr_fleet_core python3 -m amr_fleet_core.traffic.permit_zones \\
        src/localization/amr_mapping/maps/restaurant_gt.yaml \\
        src/fleet/amr_fleet_manager/config/stations_restaurant.yaml \\
        -o src/fleet/amr_fleet_manager/config/zones_restaurant.yaml \\
        --png src/fleet/amr_fleet_manager/config/zones_restaurant.png

상용 서빙·물류 로봇은 설치 기사가 지도에 "한 대만 들어가는 구역"을 손으로 그린다. 여기서는 후보를 지도에서 뽑고
사람은 그림(--png)으로 확인만 한다. 결과 파일은 config/zones.yaml 형식이다(사각형 여러 개면 areas_world).

1. 좁은 칸: 지름 max_width_m 원이 들어가지 못하는 빈 칸 (통로 폭 < max_width_m: 서빙 로봇 두 대가 마주 지나갈 최소 폭,
   MAX_WIDTH_M 근거). 구역은 한 방향 허가(one_way)로 낸다 - 같은 방향으로 따라가는 로봇은 같이 들어간다
2. 남북 통로와 동서 통로로 나눈다(칸마다 동서·남북 연속 빈 칸 줄 중 짧은 쪽이 폭 방향). 테이블 사이 '#'자 통로망을
   한 덩어리로 두면 감싸는 사각형이 테이블과 정차 자리까지 덮는다(11/28, 51 m²)
3. 로봇이 다니는 곳만: 정차 자리 모든 쌍의 최단 경로(로봇 반폭만큼 벽에서 떨어진 칸, 8방향)가 min_length_m 이상
   지나는 통로. 방 구석·조리대 옆처럼 원이 못 들어가지만 아무도 안 가는 곳이 빠진다
4. 통로마다 사각형 하나: 옆으로는 로봇 중심이 설 수 있는 칸만, 길이 방향 양 끝에 end_margin_m. 나오는 로봇이 몸을 다
   빼기 전에 반납하면 기다리던 로봇이 들어와 입구에서 막힌다 (11/16 restaurant_headon)
5. 겹치는 사각형은 한 구역으로 묶되 모양은 사각형 여러 개로 둔다: 교차로로 이어진 통로를 따로 두면 두 대가 서로
   다른 팔로 들어와 교차로에서 만난다. 교차로는 통로보다 넓어 좁은 칸이 아니지만 4의 여유가 교차로를 덮어 겹친다
6. 정차 자리가 들어가면 그 자리가 빠지도록 사각형 한 변을 줄인다. 일을 마친 로봇은 내린 자리에 그대로 서 있어서
   (11/28 restaurant_headon) 구역 안이면 허가를 계속 쥐고, 다른 로봇이 못 들어간다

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

ROBOT_HALF_WIDTH_M = 0.2685     # 서빙 로봇 반폭 (amr_bringup nav2_profile, body:=serving)
POSE_ERROR_M = 0.05             # 위치 오차 (식당 amcl p95 3~5 cm, 12/2 공통 약속)
SAFETY_GAP_M = 0.05             # 안전선 (안전 노드 side_margin, 12/2 공통 약속)
# 두 대가 마주 지나갈 수 있는 최소 폭: 로봇마다 몸 폭 + 양옆 위치 오차, 벽-로봇·로봇-로봇·로봇-벽 세 틈에 안전선
#   2 x (0.537 + 2 x 0.05) + 3 x 0.05 = 1.424 m. 이보다 좁으면 한 번에 한 방향만 지나간다 (12/2, 전에는 1.3 m:
#   BellaBot 두 대 1.07 m + 여유). 식당 교차점(1.36 m)이 이 기준에서 좁은 칸이 되어 동서 통로가 한 덩어리로 이어진다
MAX_WIDTH_M = round(2 * (2 * ROBOT_HALF_WIDTH_M + 2 * POSE_ERROR_M) + 3 * SAFETY_GAP_M, 2)
# 한 방향 구역의 같은 방향 정원. 몸 길이 0.565 m + 따라가는 간격이면 식당 남북 통로(구역 5.65 m)에 4대까지 줄 서지만,
# 정원이 크면 반대쪽은 그만큼 오래 비기를 기다린다(줄이 다 나가는 시간). 5대 중 같은 방향 2대가 겹치는 경우(매장에서
# 연달아 남쪽으로)를 받는 2로 둔다
ONE_WAY_CAPACITY = 2
MIN_LENGTH_M = 1.0
END_MARGIN_M = 0.6
SNAP_MAX_M = 0.5                # 정차 자리에서 이보다 멀리 있는 칸으로만 갈 수 있으면 지도·정차 자리가 어긋난 것
FREE_MIN = 250                  # 빈 칸(254)만. 미관측(205)은 벽 밖이다 (amr_mapping tools/restaurant_map.py)


@dataclass
class Grid:
    free: np.ndarray            # bool, [행 = y(남→북), 열 = x]
    resolution: float
    origin: Tuple[float, float]

    def cell_center(self, rows, cols):
        return (self.origin[0] + (np.asarray(cols) + 0.5) * self.resolution,
                self.origin[1] + (np.asarray(rows) + 0.5) * self.resolution)


@dataclass
class Zone:
    rects: List[Rect]           # 통로 구간마다 사각형 하나. 하나라도 안이면 구역 안
    width_m: float              # 가장 좁은 곳이 아니라 덩어리 안 통로 폭의 최댓값 (묶인 통로 중 가장 넓은 것)
    stations: List[str]

    @property
    def bbox(self) -> Rect:
        return (min(r[0] for r in self.rects), max(r[1] for r in self.rects),
                min(r[2] for r in self.rects), max(r[3] for r in self.rects))

    @property
    def area_m2(self) -> float:
        """사각형 넓이의 합 (겹치는 곳은 두 번 센다)."""
        return sum((r[1] - r[0]) * (r[3] - r[2]) for r in self.rects)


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


def read_stations(path: Path) -> Dict[str, Tuple[float, float]]:
    data = yaml.safe_load(path.read_text(encoding='utf-8'))['stations']
    return {str(k): (float(v[0]), float(v[1])) for k, v in data.items()}


def _clearance(grid: Grid) -> np.ndarray:
    """칸 중심에서 가장 가까운 막힌 칸 가장자리까지 (m). 폭 1.0 m 통로 가운데가 0.5다."""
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


def _narrow(grid: Grid, clear: np.ndarray, max_width_m: float) -> np.ndarray:
    """지름 max_width_m 원이 어떤 자리에서도 덮지 못하는 빈 칸."""
    r = max_width_m / 2
    covered = ndimage.distance_transform_edt(~(clear >= r)) * grid.resolution <= r
    return grid.free & ~covered


def _on_shortest_paths(grid: Grid, traversable: np.ndarray, stations: Dict[str, Tuple[float, float]]) -> np.ndarray:
    """정차 자리 모든 쌍의 최단 경로 위 칸 (같은 길이 경로가 여럿이면 모두)."""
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
    sources = []
    for name, (x, y) in stations.items():
        d2 = (tx - x) ** 2 + (ty - y) ** 2
        j = int(np.argmin(d2))
        if d2[j] > SNAP_MAX_M ** 2:
            raise ValueError(f'정차 자리 {name} ({x}, {y}) 근처 {SNAP_MAX_M} m 안에 로봇이 설 칸이 없다')
        sources.append(idx[tr[j], tc[j]])
    dist = dijkstra(graph, directed=False, indices=sources)
    on = np.zeros(n, bool)
    for i in range(len(sources)):
        for j in range(i + 1, len(sources)):
            d = dist[i, sources[j]]
            if np.isfinite(d):
                on |= np.abs(dist[i] + dist[j] - d) < 1e-6
    out = np.zeros(traversable.shape, bool)
    out[traversable] = on
    return out


def _bbox(grid: Grid, mask: np.ndarray) -> Rect:
    r, c = np.nonzero(mask)
    res, (ox, oy) = grid.resolution, grid.origin
    return (ox + c.min() * res, ox + (c.max() + 1) * res, oy + r.min() * res, oy + (r.max() + 1) * res)


def _overlap(a: Rect, b: Rect) -> bool:
    return a[0] <= b[1] and b[0] <= a[1] and a[2] <= b[3] and b[2] <= a[3]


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


def permit_zones(grid: Grid, stations: Dict[str, Tuple[float, float]], *, max_width_m: float = MAX_WIDTH_M,
                 robot_half_width_m: float = ROBOT_HALF_WIDTH_M, min_length_m: float = MIN_LENGTH_M,
                 end_margin_m: float = END_MARGIN_M, debug: Optional[dict] = None) -> List[Zone]:
    clear = _clearance(grid)
    traversable = clear >= robot_half_width_m
    narrow = _narrow(grid, clear, max_width_m)
    on_path = _on_shortest_paths(grid, traversable, stations)
    # 동서로 더 좁으면 남북 통로. 교차하는 통로를 따로 떼어 각자 얇은 사각형으로 만든다
    north_south = narrow & (_run_lengths(grid.free, 1) <= _run_lengths(grid.free, 0))

    pieces: List[Tuple[Rect, float]] = []
    kept = np.zeros(narrow.shape, bool)
    for along_y, part in ((True, north_south), (False, narrow & ~north_south)):
        labels, count = ndimage.label(part)
        for k in range(1, count + 1):
            comp = labels == k
            used = comp & on_path
            if not used.any():
                continue
            x0, x1, y0, y1 = _bbox(grid, used)
            if (y1 - y0 if along_y else x1 - x0) < min_length_m:
                continue
            kept |= used
            # 옆으로는 로봇 중심이 설 수 있는 칸만, 길이 방향 양 끝에만 여유 (옆으로 늘리면 테이블·옆 통로까지 덮는다)
            x0, x1, y0, y1 = _bbox(grid, comp & traversable)
            m = end_margin_m
            rect = (x0, x1, y0 - m, y1 + m) if along_y else (x0 - m, x1 + m, y0, y1)
            pieces.append((rect, 2 * float(clear[comp].max())))

    # 겹치는 구간은 한 구역(정원 1)으로 묶는다. 교차로로 이어진 통로를 따로 두면 두 대가 서로 다른 팔로 들어와
    # 교차로에서 만난다. 모양은 큰 사각형으로 합치지 않고 구간 사각형을 그대로 둔다
    group = list(range(len(pieces)))

    def root(i):
        while group[i] != i:
            i = group[i]
        return i
    for i in range(len(pieces)):
        for j in range(i + 1, len(pieces)):
            if _overlap(pieces[i][0], pieces[j][0]):
                group[root(j)] = root(i)

    keep_xy = np.column_stack(grid.cell_center(*np.nonzero(kept)))
    zones = []
    for g in sorted({root(i) for i in range(len(pieces))}):
        rects = []
        for i in (i for i in range(len(pieces)) if root(i) == g):
            rect = pieces[i][0]
            # 정차 자리는 모두 뺀다. 일을 마친 로봇은 내린 자리에 그대로 서 있어서(11/28 restaurant_headon) 구역 안이면
            # 허가를 계속 쥔다
            for p in stations.values():
                if rect is not None and _inside(rect, p):
                    rect = _clip_out(rect, p, robot_half_width_m, grid.resolution, keep_xy)
            if rect is not None:
                rects.append(tuple(round(float(v), 3) for v in rect))
        if rects:
            width = max(pieces[i][1] for i in range(len(pieces)) if root(i) == g)
            rects.sort()
            zones.append(Zone(rects, round(width, 2),
                              sorted(n for n, p in stations.items() if any(_inside(r, p) for r in rects))))
    zones.sort(key=lambda z: (z.bbox[0], z.bbox[2]))
    if debug is not None:
        debug.update(narrow=narrow, on_path=on_path)
    return zones


def to_yaml(zones: List[Zone], header: str, capacity: int = ONE_WAY_CAPACITY) -> str:
    """구역마다 one_way: true (같은 입구로 들어온 로봇끼리 capacity대까지, amr_fleet_core traffic/zones.py)."""
    lines = [f'# {line}' if line else '#' for line in header.splitlines()] + ['zones:']
    if not zones:
        lines[-1] = 'zones: []'
    fmt = lambda r: f'[{r[0]:g}, {r[1]:g}, {r[2]:g}, {r[3]:g}]'     # noqa: E731
    for i, z in enumerate(zones, 1):
        where = ', '.join(z.stations) if z.stations else '없음'
        lines += [f'  - id: narrow_{i:02d}', '    one_way: true', f'    capacity: {capacity}']
        if len(z.rects) == 1:
            lines.append(f'    area_world: {fmt(z.rects[0])}')
        else:
            lines.append('    areas_world:')
            lines += [f'      - {fmt(r)}' for r in z.rects]
        lines.append(f'    description: 통로 폭 {z.width_m:.2f} m 이하, 통로 {len(z.rects)}구간 {z.area_m2:.1f} m². '
                     f'안의 정차 자리 {where}')
    return '\n'.join(lines) + '\n'


def draw_png(path: Path, grid: Grid, zones: List[Zone], stations: Dict[str, Tuple[float, float]], debug: dict,
             scale: int = 3) -> None:
    from PIL import Image, ImageDraw   # 검토 그림에만 쓴다

    rgb = np.where(grid.free[..., None], 255, 40).repeat(3, axis=2).astype(np.uint8)
    rgb[debug['on_path'] & ~debug['narrow']] = (190, 210, 250)
    rgb[debug['narrow']] = (250, 190, 190)
    rgb[debug['narrow'] & debug['on_path']] = (215, 60, 60)
    h, w = grid.free.shape
    img = Image.fromarray(rgb[::-1]).resize((w * scale, h * scale), Image.NEAREST)
    draw = ImageDraw.Draw(img)
    res, (ox, oy) = grid.resolution, grid.origin

    def px(x, y):
        return (x - ox) / res * scale, (h - (y - oy) / res) * scale

    for i, z in enumerate(zones, 1):
        for r in z.rects:
            (a, b), (c, d) = px(r[0], r[3]), px(r[1], r[2])
            draw.rectangle([a, b, c, d], outline=(30, 60, 220), width=3)
        a, b = px(z.bbox[0], z.bbox[3])
        draw.text((a + 4, b - 14), f'narrow_{i:02d}', fill=(30, 60, 220))
    for (x, y) in stations.values():
        a, b = px(x, y)
        draw.ellipse([a - 3, b - 3, a + 3, b + 3], fill=(20, 140, 60))
    img.save(path)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('map_yaml', type=Path)
    p.add_argument('stations_yaml', type=Path)
    p.add_argument('-o', '--out', type=Path, required=True, help='config/zones.yaml 형식 출력')
    p.add_argument('--png', type=Path, help='검토 그림 (PIL 필요)')
    p.add_argument('--max-width', type=float, default=MAX_WIDTH_M)
    p.add_argument('--min-length', type=float, default=MIN_LENGTH_M)
    p.add_argument('--end-margin', type=float, default=END_MARGIN_M)
    p.add_argument('--capacity', type=int, default=ONE_WAY_CAPACITY, help='한 방향 구역의 같은 방향 정원')
    a = p.parse_args(argv)

    grid, stations = read_map(a.map_yaml), read_stations(a.stations_yaml)
    debug: dict = {}
    zones = permit_zones(grid, stations, max_width_m=a.max_width, min_length_m=a.min_length,
                         end_margin_m=a.end_margin, debug=debug)
    header = HEADER.format(map=a.map_yaml.name, stations=a.stations_yaml.name, max_width=a.max_width,
                           min_length=a.min_length, end_margin=a.end_margin, capacity=a.capacity)
    a.out.write_text(to_yaml(zones, header, a.capacity), encoding='utf-8')
    if a.png:
        draw_png(a.png, grid, zones, stations, debug)
    for i, z in enumerate(zones, 1):
        print(f'narrow_{i:02d} {len(z.rects)}구간 {z.area_m2:.1f} m² {z.rects} 폭 {z.width_m} m, 정차 자리 {z.stations}')
    return 0


HEADER = """구역 허가(ZoneRequest/ZoneGrant) 대상 구역, 식당. 한 방향 구역: 같은 입구로 들어온 로봇끼리 {capacity}대까지 같이
들어가고, 다른 입구로 온 로봇은 구역이 빌 때까지 기다린다 (amr_fleet_core traffic/zones.py 'one_way'). 넓은 통로는 허가 없음.
자동 생성: amr_fleet_core.traffic.permit_zones ({map}, {stations}). 손으로 고치지 말고 다시 만든다.
기준: 통로 폭 < {max_width:g} m (두 대가 마주 지나갈 최소 폭: 2 x (몸 폭 0.537 + 위치 오차 2 x 0.05) + 안전선 3 x 0.05),
정차 자리 사이 최단 경로가 {min_length:g} m 이상 지나는 곳, 긴 방향 양 끝 여유 {end_margin:g} m,
남북·동서 통로 구간마다 사각형 하나, 겹치는 구간은 한 구역으로, 정차 자리는 뺀다. 검토 그림: 같은 이름의 .png (--png로 다시 그린다)

area_world: [x_min, x_max, y_min, y_max] (m, Gazebo world 좌표 = 식당 map 좌표). 로봇 측 규칙은 zones.yaml과 같다.
areas_world: 사각형 여러 개로 된 구역. 로봇이 하나라도 안에 있으면 구역 안이다 (amr_zone_client)."""

if __name__ == '__main__':
    raise SystemExit(main())
