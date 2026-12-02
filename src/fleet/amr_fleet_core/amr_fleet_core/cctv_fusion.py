"""여러 고정 카메라(CCTV)의 사람 관측을 합친다 (ROS 비의존). 기능 개선 명세 B.5. 혼잡도 노드(source:=cctv)가 쓴다.

- 같은 카메라의 서로 다른 사람은 합치지 않는다 (한 사람 묶음에 카메라마다 최대 한 명).
- 다른 카메라끼리만, 시각 차이가 time_window_s 이하이고 map 거리가 distance_m 이하인 짝을 가까운 순으로 일대일로 고른다.
  묶음 대표점(처음 넣은 관측)과의 거리만 보므로 가까이 선 여러 사람이 사슬처럼 한 사람으로 이어지지 않는다
  (transitive clustering 금지).
- 두 카메라가 실제로 함께 보는 곳(coverage)의 관측만 합친다. 한 카메라 시야 밖의 사람은 그 카메라와 겹칠 수 없다.
  시야는 distance_m만큼 넓혀서 본다: 위치 오차(p90 약 0.6 m)로 같은 사람이 시야 경계 바로 밖에 찍히면 짝을 못 지어 두 번
  셌다 (#378 리뷰). 넓혀도 자기 시야보다 훨씬 밖에 찍힌 관측(먼 오검출)은 다른 카메라 사람과 합치지 않는다.
- 시각 창은 같은 인식 주기 묶음을 짝짓는 데 쓴다. 인식 노드(amr_cctv_perception)가 한 주기 영상을 한꺼번에 꺼내므로 같은
  주기 묶음의 시각 차이는 영상 한 장 간격 안이다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

Point2 = tuple[float, float]


@dataclass(frozen=True)
class Observation:
    camera_id: str
    stamp: float
    xy: Point2
    confidence: float = 1.0


@dataclass
class FusedPerson:
    xy: Point2
    members: list[Observation] = field(default_factory=list)

    @property
    def cameras(self) -> set[str]:
        return {m.camera_id for m in self.members}


def fuse(observations: Sequence[Observation], distance_m: float, time_window_s: float,
         coverage: Optional[dict[str, Sequence[Point2]]] = None) -> list[FusedPerson]:
    """관측 → 사람 목록 (카메라 한 대면 그대로). 위치는 묶음 관측의 평균."""
    if distance_m < 0 or time_window_s < 0:
        raise ValueError(f'distance_m·time_window_s는 0 이상: {distance_m}, {time_window_s}')
    cameras = sorted({o.camera_id for o in observations})
    people: list[FusedPerson] = []
    for cam in cameras:
        mine = [o for o in observations if o.camera_id == cam]
        pairs = []
        for i, o in enumerate(mine):
            for j, p in enumerate(people):
                if cam in p.cameras:
                    continue
                rep = p.members[0]
                if abs(rep.stamp - o.stamp) > time_window_s:
                    continue
                # 서로의 시야(distance_m만큼 넓힘) 안에 있어야 같은 사람일 수 있다
                if coverage is not None and not (_seen(coverage, cam, rep.xy, distance_m)
                                                 and _seen(coverage, rep.camera_id, o.xy, distance_m)):
                    continue
                d = math.dist(rep.xy, o.xy)
                if d <= distance_m:
                    pairs.append((d, i, j))
        used_o, used_p = set(), set()
        for _, i, j in sorted(pairs):
            if i in used_o or j in used_p:
                continue
            used_o.add(i)
            used_p.add(j)
            people[j].members.append(mine[i])
        for i, o in enumerate(mine):
            if i not in used_o:
                people.append(FusedPerson(o.xy, [o]))
    for p in people:
        n = len(p.members)
        p.xy = (sum(m.xy[0] for m in p.members) / n, sum(m.xy[1] for m in p.members) / n)
    return people


def _seen(coverage: dict[str, Sequence[Point2]], camera_id: str, xy: Point2, margin: float = 0.0) -> bool:
    polygon = coverage.get(camera_id)
    return polygon is None or distance_to_polygon(xy, polygon) <= margin


def distance_to_polygon(p: Point2, polygon: Sequence[Point2]) -> float:
    """점에서 다각형까지 거리 [m]. 안이면 0."""
    if point_in_polygon(p, polygon):
        return 0.0
    n = len(polygon)
    return min(_segment_distance(p, polygon[i], polygon[(i + 1) % n]) for i in range(n))


def _segment_distance(p: Point2, a: Point2, b: Point2) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))


def point_in_polygon(p: Point2, polygon: Sequence[Point2]) -> bool:
    """짝수-홀수 규칙 (경계 근처는 어느 쪽이어도 된다)."""
    x, y = p
    inside = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x <= x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


def coverage_fraction(area: Sequence[float], polygons: Sequence[Sequence[Point2]], step: float = 0.25) -> float:
    """구역 사각형 [x_min, x_max, y_min, y_max] 중 다각형들(카메라 시야)의 합집합이 덮는 비율 (격자 표본, step m)."""
    if not polygons:
        return 0.0
    x0, x1, y0, y1 = area
    nx, ny = max(1, round((x1 - x0) / step)), max(1, round((y1 - y0) / step))
    inside = total = 0
    for i in range(nx):
        for j in range(ny):
            p = (x0 + (i + 0.5) * (x1 - x0) / nx, y0 + (j + 0.5) * (y1 - y0) / ny)
            total += 1
            inside += any(point_in_polygon(p, poly) for poly in polygons)
    return inside / total
