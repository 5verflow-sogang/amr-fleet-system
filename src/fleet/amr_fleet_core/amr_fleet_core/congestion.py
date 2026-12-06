"""구역별 혼잡도와 Nav2 costmap 마스크. 정의는 docs/api.md 4-5절 (D1).

- 원시 값: min(1, 구역 안 사람 수 / capacity). 사람 중심점이 구역 사각형 안(경계 포함)이면 센다. 구역이 겹치면 양쪽에 다 센다.
- 혼잡도: 지수 평활 value = α × raw + (1 − α) × 직전 value. 첫 갱신은 평활 없이 raw다(0에서 천천히 올라오지 않게).
- 마스크: 모든 구역을 덮는 사각형에 둘레 padding을 더해 resolution 격자로 나누고, 칸 중심이 구역 안이면
  round(value × max_value). 구역 밖은 0, 겹치면 큰 값. 행은 아래(y 작은 쪽)부터다 (nav_msgs/OccupancyGrid와 같은 순서).
  padding: Nav2 Humble 속도 필터는 로봇이 마스크 밖에 있으면 마지막 제한을 그대로 둔다. 혼잡 구역에서 곧바로 마스크
  밖으로 나가면 감속이 안 풀리므로, 구역 둘레를 값 0(제한 없음) 칸으로 감싼다.
- 로봇별 풀기(release_zones): 로봇이 이미 들어가 있는 구역과 가는 목적지가 든 구역은 그 로봇의 마스크에서 값 0으로 둔다.
  keepout 필터는 로봇이 금지 구역 안에서 출발하면 가장 가까운 경계를 따라 빠져나가려 해 테이블에 붙어 갇혔다
  (11/30 1-2 켬 seed 101: 출발 자리가 가득 찬 south_west 안이라 t11 남쪽 끝 8 cm 옆 경로, 216 s 정지). 목적지가 금지
  구역 안이어도 같다. 그 로봇에게만 풀고 다른 로봇에게는 그대로 금지다.

좌표는 모두 map 기준 m다.

관측 불가 구역 (CCTV 입력, CongestionTracker.update의 observed): 카메라가 끊기거나 시야가 그 구역을 충분히 덮지 못하면
그 구역은 unknown이다. 0명으로 세지 않고 max(마지막 정상 값, unknown_value)를 평활 없이 바로 쓴다 (보수적 감속·비용).
사람 수(people_count)도 그 값에 맞춘 추정 인원 round(value × capacity)로 낸다 (실제로 본 사람이 더 많으면 그 수).
본 사람 수(대개 0)를 그대로 내면 대시보드가 혼잡도 0.7인 구역에 "혼잡 0명"을 띄웠다 (#378 리뷰). 실제로 본 수는 seen_count.
다시 보이면 첫 새 값(raw)으로 다시 시작한다 - 장애 전 값과 섞으면 지금 혼잡을 늦게 따라간다 (첫 갱신 규칙과 같다).
observed를 주지 않으면 지금과 똑같다 (정답 위치 입력, 모든 구역 관측).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence

Point = tuple[float, float]


@dataclass(frozen=True)
class CongestionZone:
    zone_id: str
    # [x_min, x_max, y_min, y_max]
    area: tuple[float, float, float, float]
    # 이 인원이면 혼잡도 1.0
    capacity: int
    # 구역에서 빼는 사각형들 (같은 순서). 그 안의 사람은 세지 않고 마스크도 칠하지 않는다 (테이블 사이 틈: 옆 통로로 빠지는 길)
    exclude: tuple[tuple[float, float, float, float], ...] = ()
    # 이 구역이 혼잡하면 마스크에서 같이 칠하는 구역 id들 (옆으로 빠질 길이 없는 끝 토막: 막히면 통로 전체가 막힌 것).
    # 혼잡도 값(/fleet/congestion)은 그대로다
    spread_to: tuple[str, ...] = ()

    def __post_init__(self):
        x0, x1, y0, y1 = self.area
        if not (x0 < x1 and y0 < y1):
            raise ValueError(f'{self.zone_id}: area는 [x_min, x_max, y_min, y_max] 순서여야 한다: {self.area}')
        for ex in self.exclude:
            if len(ex) != 4 or not (ex[0] < ex[1] and ex[2] < ex[3]):
                raise ValueError(f'{self.zone_id}: exclude는 [x_min, x_max, y_min, y_max] 순서여야 한다: {ex}')
        if self.capacity < 1:
            raise ValueError(f'{self.zone_id}: capacity는 1 이상이어야 한다: {self.capacity}')

    def contains(self, p: Point) -> bool:
        x0, x1, y0, y1 = self.area
        if not (x0 <= p[0] <= x1 and y0 <= p[1] <= y1):
            return False
        return not any(ex[0] <= p[0] <= ex[1] and ex[2] <= p[1] <= ex[3] for ex in self.exclude)


ZONE_VALID = 'valid'
ZONE_UNKNOWN = 'unknown'


@dataclass(frozen=True)
class ZoneValue:
    """ZoneCongestion 1건. health·seen_count는 ZoneCongestion에 없어 따로 알린다 (혼잡도 노드 /fleet/congestion_health)."""

    zone_id: str
    # unknown 구역은 value에 맞춘 추정 인원 (CongestionTracker.update)
    people_count: int
    value: float
    health: str = ZONE_VALID
    # 구역 안에서 실제로 센 사람 수 (observed를 줄 때만. unknown 구역은 시야 안 일부만 센 수라 people_count와 다를 수 있다)
    seen_count: Optional[int] = None


@dataclass(frozen=True)
class Mask:
    """OccupancyGrid 한 장. data는 width × height, 아래 행부터."""

    origin: Point
    resolution: float
    width: int
    height: int
    data: list[int]


def zones_from_dict(data: dict) -> list[CongestionZone]:
    """혼잡도 구역 파일(yaml을 읽은 dict) → 구역 목록. id가 겹치면 ValueError."""
    zones = [CongestionZone(str(z['id']), tuple(float(v) for v in z['area']), int(z['capacity']),
                            tuple(tuple(float(v) for v in ex) for ex in z.get('exclude') or ()),
                            tuple(str(i) for i in z.get('spread_to') or ()))
             for z in (data or {}).get('zones') or []]
    ids = [z.zone_id for z in zones]
    dup = sorted({i for i in ids if ids.count(i) > 1})
    if dup:
        raise ValueError(f'구역 id가 겹친다: {dup}')
    for z in zones:
        missing = sorted(set(z.spread_to) - set(ids))
        if missing:
            raise ValueError(f'{z.zone_id}: spread_to에 없는 구역 id가 있다: {missing}')
    return zones


def release_zones(zones: Sequence[CongestionZone], values: Sequence[float],
                  points: Iterable[Point]) -> list[float]:
    """points(로봇 위치·목적지) 중 하나라도 든 구역의 값을 0으로 바꾼 목록 (로봇 한 대의 keepout 마스크용)."""
    points = list(points)
    return [0.0 if any(z.contains(p) for p in points) else v for z, v in zip(zones, values)]


def count_people(zones: Sequence[CongestionZone], people: Iterable[Point]) -> list[int]:
    people = list(people)
    return [sum(z.contains(p) for p in people) for z in zones]


class CongestionTracker:
    """구역별 혼잡도를 평활하며 갱신한다.

    rater를 주면 원시 값을 그것으로 잰다 (rater.rate(people) → (구역별 사람 수, 구역별 raw), 예: walkable.WalkableCongestion).
    없으면 min(1, 구역 안 사람 수 / capacity) (기본, 지금과 같음).
    """

    def __init__(self, zones: Sequence[CongestionZone], alpha: float = 0.5, rater=None):
        if not 0.0 < alpha <= 1.0:
            raise ValueError(f'alpha는 (0, 1] 범위여야 한다: {alpha}')
        self.zones = list(zones)
        self.alpha = alpha
        self.rater = rater
        self._values: Optional[list[float]] = None
        # 구역별 마지막 정상(관측된) 평활 값. 아직 관측한 적 없으면 None (observed를 줄 때만 쓴다)
        self._valid: list[Optional[float]] = [None] * len(self.zones)
        # 구역별 마지막 갱신이 unknown이었는지 (다시 보이면 raw로 다시 시작)
        self._unknown: list[bool] = [False] * len(self.zones)

    def update(self, people: Iterable[Point], observed: Optional[Sequence[bool]] = None,
               unknown_value: float = 0.7) -> list[ZoneValue]:
        """사람 위치로 구역별 혼잡도를 갱신한다. observed(구역별 관측 여부)를 주면 관측 못 한 구역은 unknown."""
        if self.rater is not None:
            counts, raw = self.rater.rate(people)
        else:
            counts = count_people(self.zones, people)
            raw = [min(1.0, n / z.capacity) for n, z in zip(counts, self.zones)]
        if observed is None:
            if self._values is None:
                self._values = raw
            else:
                a = self.alpha
                self._values = [a * r + (1.0 - a) * v for r, v in zip(raw, self._values)]
            return [ZoneValue(z.zone_id, n, v) for z, n, v in zip(self.zones, counts, self._values)]
        if len(observed) != len(self.zones):
            raise ValueError(f'observed는 구역 수({len(self.zones)})만큼: {len(observed)}')
        if not 0.0 <= unknown_value <= 1.0:
            raise ValueError(f'unknown_value는 0~1: {unknown_value}')
        out = []
        values = []
        for i, (z, n, r, seen) in enumerate(zip(self.zones, counts, raw, observed)):
            if seen:
                prev = self._valid[i]
                # 처음이거나 unknown에서 돌아오면 raw로 다시 시작 (그동안의 값과 섞지 않는다)
                v = r if prev is None or self._unknown[i] else self.alpha * r + (1.0 - self.alpha) * prev
                self._valid[i] = v
                out.append(ZoneValue(z.zone_id, n, v, ZONE_VALID, n))
            else:
                v = max(self._valid[i] or 0.0, unknown_value)
                # 사람 수도 보수 값에 맞춘다 (반올림, 0.7 × 정원 4 = 2.8 → 3명). 본 사람이 더 많으면 그 수
                out.append(ZoneValue(z.zone_id, max(n, math.floor(v * z.capacity + 0.5)), v, ZONE_UNKNOWN, n))
            values.append(v)
            self._unknown[i] = not seen
        self._values = values
        return out


def make_mask(zones: Sequence[CongestionZone], values: Sequence[float], resolution: float = 0.1,
              max_value: int = 90, padding: float = 0.0) -> Optional[Mask]:
    """구역별 혼잡도 → 마스크. 구역이 없으면 None."""
    if resolution <= 0.0:
        raise ValueError(f'resolution은 0보다 커야 한다: {resolution}')
    if not 0 <= max_value <= 100:
        raise ValueError(f'max_value는 0~100이어야 한다: {max_value}')
    if padding < 0.0:
        raise ValueError(f'padding은 0 이상이어야 한다: {padding}')
    if not zones:
        return None
    x0 = min(z.area[0] for z in zones) - padding
    x1 = max(z.area[1] for z in zones) + padding
    y0 = min(z.area[2] for z in zones) - padding
    y1 = max(z.area[3] for z in zones) + padding
    # 부동소수 오차로 칸 하나가 더 붙지 않게 조금 깎고 올린다
    width = max(1, math.ceil((x1 - x0) / resolution - 1e-9))
    height = max(1, math.ceil((y1 - y0) / resolution - 1e-9))
    data = [0] * (width * height)
    # spread_to: 받는 구역은 자기 값과 퍼뜨리는 구역 값 중 큰 값으로 칠한다
    paint = {z.zone_id: v for z, v in zip(zones, values)}
    for z, v in zip(zones, values):
        for target in z.spread_to:
            if target in paint and paint[target] < v:
                paint[target] = v
    for z in zones:
        v = paint[z.zone_id]
        cell = round(min(1.0, max(0.0, v)) * max_value)
        if cell == 0:
            continue
        zx0, zx1, zy0, zy1 = z.area
        # 칸 중심이 구역 안인 칸 범위
        i0 = max(0, math.ceil((zx0 - x0) / resolution - 0.5))
        i1 = min(width - 1, math.floor((zx1 - x0) / resolution - 0.5))
        j0 = max(0, math.ceil((zy0 - y0) / resolution - 0.5))
        j1 = min(height - 1, math.floor((zy1 - y0) / resolution - 0.5))
        for j in range(j0, j1 + 1):
            row = j * width
            cy = y0 + (j + 0.5) * resolution
            for i in range(i0, i1 + 1):
                if z.exclude and not z.contains((x0 + (i + 0.5) * resolution, cy)):
                    continue
                if data[row + i] < cell:
                    data[row + i] = cell
    return Mask((x0, y0), resolution, width, height, data)
