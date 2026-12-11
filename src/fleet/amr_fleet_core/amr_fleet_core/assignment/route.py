"""경로 시간 비용 route_time (기능 개선 명세 C.2). ROS 비의존.

정적 지도(walkable.OccupancyMap)를 cell_m 격자로 줄여 로봇 중심이 설 수 있는 칸(clearance_m)만 남기고, 8방향 이웃을
잇는다(모서리를 비스듬히 자르지 않게 두 옆 칸도 비어야 한다). 칸의 예상 속도는 혼잡도로 줄인다:

    v(칸) = max(min_speed_mps, speed_mps × (1 − slowdown × 혼잡도))     slowdown 0.45 = 속도 필터(혼잡도 1 → 55 %)와 같다
    간선 시간 = 길이 × (1/v(a) + 1/v(b)) / 2                           (양방향 같음)

비용 [s] = 시간(로봇 → 시작점) + 시간(픽업 → 배달지, 픽업 작업만) + service_s (+ 호출 측이 더하는 출차 시간).
Nav2 액션을 부르지 않는다: scipy 최단 경로(Dijkstra)로 목표점에서의 시간 지도를 한 번 구해 캐시한다. 캐시 키는
(목표 칸, 혼잡도 버전). 혼잡도를 quantum 단위로 반올림한 값이 바뀌면 버전이 오른다 (ttl_s가 지나도 다시 구하지만 그래프가
버전에만 달려 같은 값이 나온다).

- 경로 없음(물리적 unreachable): 시간 inf → 그 (로봇, 작업)을 후보에서 뺀다 (feasible False). 칸 속도는 min_speed_mps 밑으로
  내려가지 않아 혼잡도는 길을 막지 않는다: 경로 없음 = 두 칸이 그래프의 다른 덩어리(연결 성분)다. 덩어리는 시작할 때 한 번
  구해 두고(reachable), 시간 지도를 구하기 전에 본다 - 계산 한도를 넘어도 다른 덩어리 짝을 직선 시간으로 살리지 않는다.
- 계산 시간 초과(budget_s, 한 번 배정에서 새로 구하는 시간 합): 그 짝은 직선 시간(거리 / speed_mps)으로 대신하고
  fallbacks에 센다. 물리적 unreachable과 섞지 않는다.
- 로봇·스테이션이 통행 칸 밖(테이블 앞 정차 자세 등)이면 snap_m 안의 가장 가까운 통행 칸에서 잰다. 그 안에 없으면 unreachable.
  check_stops는 정차 자리들이 가장 큰 덩어리(본 덩어리)에 붙는지 본다 (노드가 시작할 때 경고).
"""

from __future__ import annotations

import math
import time
from typing import Callable, Collection, Iterable, Mapping, Optional, Sequence

import numpy as np

from ..walkable import OccupancyMap
from .types import CostFn, Point, RobotInfo, TaskInfo

CongestedArea = tuple[tuple[float, float, float, float], float]

# (구역 이름, 범위 [x_min, x_max, y_min, y_max], 사람 수, 혼잡도). amr_msgs/ZoneCongestion 한 개와 같은 내용
ZoneReading = tuple[str, Sequence[float], int, float]


def occupied_step(zones: Iterable[ZoneReading], step_zones: Collection[str]) -> list[CongestedArea]:
    """route_time에 넣을 구역 혼잡도. step_zones에 든 구역은 사람이 1명이라도 있으면 1.0, 나머지는 혼잡도 그대로.

    좁은 통로는 지연이 인원에 비례하지 않고 1명부터 계단처럼 뛴다 (12/9~11 무작위 손님 장면, aisle_3 폭 1.37 m, 필터 끔,
    80번 통과): 빈 통로 평균 26.4 s, 통로 안 손님 1·2·3명 이상에서 1.71·1.76·1.66배. 늘어난 시간은 거의 멈춘 시간이다
    (움직인 시간은 약 25 s로 일정). 정원 3의 혼잡도(1명 = 0.33)로는 1 / (1 − 0.45 × 0.33) = 1.18배라 지연을 크게 낮춰
    잡는다. 1.0이면 1 / (1 − slowdown 0.45) = 1.82배로 실측에 가깝다. 정원은 keepout·속도 필터도 같이 쓰므로 바꾸지 않고
    배정 비용에서만 계단으로 본다.

    사람 수는 혼잡도 노드의 people_count(평활 전)다. metric walkable이면 통로(통행 칸)에 닿는 사람만 센다. metric count면
    구역 안 테이블에 앉은 손님도 세어 늘 1.0이 될 수 있으니 walkable과 같이 쓴다.
    """
    step = set(step_zones)
    return [(tuple(float(v) for v in area), 1.0 if zone_id in step and people >= 1 else float(value))
            for zone_id, area, people, value in zones]


class RoutePlanner:

    def __init__(self, grid: OccupancyMap, clearance_m: float = 0.32, cell_m: float = 0.2,
                 speed_mps: float = 0.5, min_speed_mps: float = 0.1, slowdown: float = 0.45,
                 snap_m: float = 1.0, quantum: float = 0.1, ttl_s: float = 5.0):
        if not (cell_m > 0 and speed_mps > 0 and 0 < min_speed_mps <= speed_mps and 0 <= slowdown < 1
                and snap_m >= 0 and quantum > 0 and ttl_s > 0):
            raise ValueError('cell_m·speed_mps·ttl_s·quantum > 0, 0 < min_speed_mps <= speed_mps, 0 <= slowdown < 1')
        self.speed, self.min_speed, self.slowdown = speed_mps, min_speed_mps, slowdown
        self.quantum, self.ttl_s = quantum, ttl_s
        walk = grid.walkable(clearance_m)
        step = max(1, round(cell_m / grid.resolution))
        self.cell = step * grid.resolution
        # 굵은 칸 (r, c)의 중심이 놓인 지도 칸이 통행 가능하면 그 칸을 쓴다
        rows = (np.arange(0, walk.shape[0] - step + 1, step) + step // 2)
        cols = (np.arange(0, walk.shape[1] - step + 1, step) + step // 2)
        coarse = walk[np.ix_(rows, cols)]
        self.origin = (grid.origin[0], grid.origin[1])
        self.shape = coarse.shape
        self._index = -np.ones(coarse.shape, dtype=np.int64)
        rr, cc = np.nonzero(coarse)
        self._index[rr, cc] = np.arange(len(rr))
        self._rc = np.stack([rr, cc], axis=1)
        self.xy = np.stack([self.origin[0] + (cc + 0.5) * self.cell, self.origin[1] + (rr + 0.5) * self.cell], axis=1)
        src, dst, length = [], [], []
        for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
            r2, c2 = rr + dr, cc + dc
            ok = (r2 >= 0) & (r2 < coarse.shape[0]) & (c2 >= 0) & (c2 < coarse.shape[1])
            ok[ok] &= coarse[r2[ok], c2[ok]]
            if dr and dc:
                # 대각선은 두 옆 칸도 비어야 한다 (모서리 자르기 금지)
                ok[ok] &= coarse[rr[ok] + dr, cc[ok]] & coarse[rr[ok], cc[ok] + dc]
            src.append(self._index[rr[ok], cc[ok]])
            dst.append(self._index[r2[ok], c2[ok]])
            length.append(np.full(ok.sum(), self.cell * math.hypot(dr, dc)))
        self._src, self._dst = np.concatenate(src), np.concatenate(dst)
        self._len = np.concatenate(length)
        if self.nodes == 0:
            raise ValueError(f'통행 칸이 없다 (clearance_m {clearance_m:g} m, cell_m {cell_m:g} m): 지도·clearance_m 확인')
        # 연결 성분 (경로 없음 판정, 정차 자리 점검). 본 덩어리 = 칸이 가장 많은 덩어리
        from scipy.sparse import coo_matrix
        from scipy.sparse.csgraph import connected_components
        adjacency = coo_matrix((np.ones(len(self._src)), (self._src, self._dst)), shape=(self.nodes, self.nodes))
        components, self._comp = connected_components(adjacency, directed=False)
        self.components = int(components)
        sizes = np.bincount(self._comp)
        self.main = int(np.argmax(sizes))
        self.main_nodes = int(sizes[self.main])
        self._snap_cells = int(math.ceil(snap_m / self.cell))
        self._areas: tuple = ()
        self.version = 0
        self._graph = None
        self._fields: dict[int, tuple[int, float, np.ndarray]] = {}
        self._budget_left = math.inf
        self.fallbacks = 0

    @property
    def nodes(self) -> int:
        return len(self.xy)

    def set_congestion(self, areas: Sequence[CongestedArea], now: float = 0.0) -> bool:
        """구역 혼잡도. quantum 단위로 반올림한 값이 바뀌었을 때만 버전을 올리고 캐시를 비운다. 바뀌었으면 True."""
        q = tuple((tuple(float(v) for v in a), round(float(value) / self.quantum) * self.quantum)
                  for a, value in areas if value > 0.0)
        q = tuple(sorted((a, v) for a, v in q if v > 0.0))
        if q == self._areas:
            return False
        self._areas = q
        self.version += 1
        self._graph = None
        self._fields.clear()
        return True

    def begin(self, budget_s: float) -> None:
        """한 번 배정의 시작: 새 시간 지도를 구하는 데 쓸 시간 한도 [s]."""
        self._budget_left = budget_s

    @property
    def snap_m(self) -> float:
        """통행 칸 밖 점을 붙이는 거리 [m] (snap_m을 칸 크기로 올린 값)."""
        return self._snap_cells * self.cell

    def attach(self, xy: Point) -> tuple[Optional[int], float]:
        """xy에 가장 가까운 통행 칸과 그 칸 중심까지 거리 [m] (snap_m 안). 없으면 (None, inf)."""
        fc = (xy[0] - self.origin[0]) / self.cell
        fr = (xy[1] - self.origin[1]) / self.cell
        k = self._snap_cells
        # 격자에서 k칸보다 먼 점(NaN·inf·아주 큰 값 포함)은 붙을 칸이 없다. 위치 보고 하나가 잘못 와도
        # int(floor) 예외로 배정 타이머가 죽지 않게 먼저 거른다 (#379 리뷰). NaN은 비교가 모두 거짓이라 여기서 걸린다
        if not (-k <= fc < self.shape[1] + k and -k <= fr < self.shape[0] + k):
            return None, math.inf
        c, r = int(math.floor(fc)), int(math.floor(fr))
        best, best_d = None, math.inf
        for rr in range(max(0, r - k), min(self.shape[0], r + k + 1)):
            for cc in range(max(0, c - k), min(self.shape[1], c + k + 1)):
                n = self._index[rr, cc]
                if n < 0:
                    continue
                d = math.dist(xy, self.xy[n])
                if d < best_d:
                    best, best_d = int(n), d
        return (best, best_d) if best is not None and best_d <= self.snap_m + 1e-9 else (None, math.inf)

    def node_of(self, xy: Point) -> Optional[int]:
        """xy에 가장 가까운 통행 칸 (snap_m 안). 없으면 None."""
        return self.attach(xy)[0]

    def reachable(self, a: Point, b: Point) -> bool:
        """a → b 경로가 있는지 (두 점이 통행 칸에 붙고 같은 덩어리). 혼잡도와 상관없고 시간 지도를 구하지 않는다."""
        na, nb = self.node_of(a), self.node_of(b)
        return na is not None and nb is not None and self._comp[na] == self._comp[nb]

    def check_stops(self, stops: Mapping[str, Point]) -> list[str]:
        """정차 자리(이름 → map 좌표)가 본 덩어리에 붙는지. 문제 있는 자리마다 한 줄 (없으면 빈 목록).

        지도나 clearance_m이 바뀌어 통로가 끊기면 그 자리로 가는 작업이 조용히 배정되지 않는다 (#379 리뷰 5).
        """
        problems = []
        for name, xy in stops.items():
            n, d = self.attach(xy)
            where = f'{name} ({xy[0]:.2f}, {xy[1]:.2f})'
            if n is None:
                problems.append(f'{where}: {self.snap_m:g} m 안에 통행 칸이 없다')
            elif self._comp[n] != self.main:
                size = int(np.count_nonzero(self._comp == self._comp[n]))
                problems.append(f'{where}: 본 덩어리({self.main_nodes}칸) 밖 {size}칸짜리 덩어리에 붙는다 ({d:.2f} m)')
        return problems

    def travel_s(self, a: Point, b: Point, now: float = 0.0) -> Optional[float]:
        """a → b 예상 시간 [s]. 경로 없음(또는 통행 칸 밖)이면 inf. 시간 한도를 넘어 못 구했으면 None (호출 측이 대신한다)."""
        na, nb = self.node_of(a), self.node_of(b)
        if na is None or nb is None or self._comp[na] != self._comp[nb]:
            return math.inf
        field = self._field(nb, now)
        if field is None:
            return None
        # 칸 중심에서 실제 점까지의 짧은 거리는 평소 속도로 더한다
        return float(field[na]) + (math.dist(a, self.xy[na]) + math.dist(b, self.xy[nb])) / self.speed

    def _field(self, goal: int, now: float) -> Optional[np.ndarray]:
        cached = self._fields.get(goal)
        if cached is not None and cached[0] == self.version and now - cached[1] <= self.ttl_s:
            return cached[2]
        if self._budget_left <= 0.0:
            return None
        from scipy.sparse.csgraph import dijkstra
        t0 = time.monotonic()
        field = dijkstra(self._csr(), directed=False, indices=goal)
        self._budget_left -= time.monotonic() - t0
        self._fields[goal] = (self.version, now, field)
        return field

    def _csr(self):
        if self._graph is None:
            from scipy.sparse import coo_matrix
            v = np.full(self.nodes, self.speed)
            for (x0, x1, y0, y1), value in self._areas:
                inside = (self.xy[:, 0] >= x0) & (self.xy[:, 0] <= x1) & (self.xy[:, 1] >= y0) & (self.xy[:, 1] <= y1)
                v[inside] = np.minimum(v[inside], max(self.min_speed, self.speed * (1.0 - self.slowdown * value)))
            w = self._len * (1.0 / v[self._src] + 1.0 / v[self._dst]) / 2.0
            self._graph = coo_matrix((w, (self._src, self._dst)), shape=(self.nodes, self.nodes)).tocsr()
        return self._graph


def make_route_time_cost(planner: RoutePlanner, service_s: float = 0.0,
                         extra_s: Optional[Callable[[RobotInfo], float]] = None,
                         now: float = 0.0) -> tuple[CostFn, Callable[[RobotInfo, TaskInfo], bool]]:
    """(cost, feasible). cost [s]. feasible은 경로가 있는 짝만 True (계산 시간 초과로 대신한 짝은 True)."""
    cache: dict[tuple, float] = {}

    def leg(a: Point, b: Point) -> float:
        key = (a, b)
        if key not in cache:
            t = planner.travel_s(a, b, now)
            if t is None:
                planner.fallbacks += 1
                t = math.dist(a, b) / planner.speed
            cache[key] = t
        return cache[key]

    def cost(robot: RobotInfo, task: TaskInfo) -> float:
        t = leg(robot.xy, task.start_xy)
        if task.pickup_xy is not None:
            t += leg(task.pickup_xy, task.dropoff_xy)
        return t + service_s + (extra_s(robot) if extra_s is not None else 0.0)

    def feasible(robot: RobotInfo, task: TaskInfo) -> bool:
        return math.isfinite(cost(robot, task))

    return cost, feasible
