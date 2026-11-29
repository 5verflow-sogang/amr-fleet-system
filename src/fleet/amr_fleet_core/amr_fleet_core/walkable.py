"""정적 지도의 통행 가능 영역 (ROS 비의존). 기능 개선 명세 C.1(통행 영역 혼잡도)·C.2(경로 시간 비용)가 쓴다.

통행 가능 = 지도에서 빈 칸(map_server trinary 규칙)이고, 가장 가까운 막힌 칸(테이블·의자·벽)까지 clearance_m 이상인 칸
(로봇 중심이 설 수 있는 곳, 로봇 반폭 + 여유). 지도는 nav2 map_server yaml + PGM(P5)이다.

통행 영역 혼잡도 (WalkableCongestion, metric 'walkable'): 기존 12개 구역은 그대로 두고 구역 안의 통행 가능 칸만 본다.
사람은 반경 person_radius_m 원으로 본다 (관측 오차 + 몸 크기).

    D = clamp(통행 칸에 원이 닿는 사람 수 / capacity, 0, 1)
    B = clamp(사람 원들이 덮는 통행 칸 / 구역의 통행 칸, 0, 1)
    raw = clamp(w_density × D + w_occupancy × B, 0, 1)       (가중치 합 1, 기본 0.7 / 0.3)

착석한 사람도 원이 통로에 닿으면 센다. 통행 칸이 없는 구역은 설정 오류(ValueError)다. 구역을 폐쇄(통행 불가)로 보지는
않는다 - 폭이 모자라 실제로 못 지나가는지는 경로 계획(route_time, Nav2)이 따로 본다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np
import yaml

from .congestion import CongestionZone

Point = tuple[float, float]


@dataclass(frozen=True)
class OccupancyMap:
    """격자 지도. free[j, i]: 칸 (i, j)가 비었는지. j = 0이 아래(y 작은 쪽) 행 (OccupancyGrid와 같은 순서)."""

    resolution: float
    origin: Point
    free: np.ndarray

    @classmethod
    def from_yaml(cls, path: str) -> 'OccupancyMap':
        """nav2 map_server 형식 (image·resolution·origin·negate·occupied_thresh·free_thresh, PGM P5)."""
        meta = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
        image = Path(path).parent / meta['image']
        pixels = read_pgm(image)
        p = pixels.astype(float) / 255.0
        occ = p if int(meta.get('negate', 0)) else 1.0 - p
        free = occ < float(meta.get('free_thresh', 0.25))
        # 영상은 위 행부터, 격자는 아래 행부터
        return cls(float(meta['resolution']), (float(meta['origin'][0]), float(meta['origin'][1])), free[::-1].copy())

    @property
    def shape(self) -> tuple[int, int]:
        return self.free.shape

    def cell_center(self, i: int, j: int) -> Point:
        return (self.origin[0] + (i + 0.5) * self.resolution, self.origin[1] + (j + 0.5) * self.resolution)

    def walkable(self, clearance_m: float) -> np.ndarray:
        """빈 칸 중 막힌 칸(지도 밖 포함)의 모서리까지 clearance_m보다 멀리 떨어진 칸 (칸 중심 기준)."""
        if clearance_m < 0:
            raise ValueError(f'clearance_m은 0 이상: {clearance_m}')
        from scipy.ndimage import distance_transform_edt
        padded = np.pad(self.free, 1, constant_values=False)
        # 칸 중심끼리 거리에서 반 칸을 빼 막힌 칸 모서리까지로 본다
        dist = distance_transform_edt(padded)[1:-1, 1:-1] * self.resolution - self.resolution / 2.0
        return self.free & (dist > clearance_m + 1e-9)


def read_pgm(path: Path) -> np.ndarray:
    """바이너리 PGM(P5, 8비트) → (행, 열) uint8. 주석(#) 줄은 건너뛴다."""
    data = Path(path).read_bytes()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    if tokens[0] != b'P5' or int(tokens[3]) > 255:
        raise ValueError(f'8비트 바이너리 PGM(P5)만 읽는다: {path}')
    w, h = int(tokens[1]), int(tokens[2])
    return np.frombuffer(data, dtype=np.uint8, count=w * h, offset=pos + 1).reshape(h, w)


class WalkableCongestion:
    """구역별 통행 칸 표본을 미리 뽑아 두고, 사람 위치로 (사람 수, raw)를 낸다 (CongestionTracker rater)."""

    def __init__(self, zones: Sequence[CongestionZone], grid: OccupancyMap, clearance_m: float = 0.32,
                 person_radius_m: float = 0.3, w_density: float = 0.7, w_occupancy: float = 0.3,
                 sample_m: float = 0.1):
        if not person_radius_m > 0 or not sample_m > 0:
            raise ValueError(f'person_radius_m·sample_m은 0보다 커야 한다: {person_radius_m}, {sample_m}')
        if w_density < 0 or w_occupancy < 0 or not math.isclose(w_density + w_occupancy, 1.0, abs_tol=1e-6):
            raise ValueError(f'가중치는 0 이상이고 합이 1: {w_density} + {w_occupancy}')
        self.zones = list(zones)
        self.radius = person_radius_m
        self.w_density, self.w_occupancy = w_density, w_occupancy
        walk = grid.walkable(clearance_m)
        step = max(1, round(sample_m / grid.resolution))
        rows, cols = np.nonzero(walk[::step, ::step])
        xs = grid.origin[0] + (cols * step + 0.5) * grid.resolution
        ys = grid.origin[1] + (rows * step + 0.5) * grid.resolution
        self.samples: list[np.ndarray] = []
        for z in self.zones:
            x0, x1, y0, y1 = z.area
            inside = (xs >= x0) & (xs <= x1) & (ys >= y0) & (ys <= y1)
            pts = np.stack([xs[inside], ys[inside]], axis=1)
            if len(pts) == 0:
                raise ValueError(f'{z.zone_id}: 통행 가능 영역이 없는 구역이다 (구역·지도·clearance_m 확인)')
            self.samples.append(pts)

    def walkable_area_m2(self, k: int, sample_m: float = 0.1) -> float:
        return len(self.samples[k]) * sample_m * sample_m

    def rate(self, people: Iterable[Point]) -> tuple[list[int], list[float]]:
        people = np.array([tuple(p) for p in people], dtype=float).reshape(-1, 2)
        counts, raws = [], []
        r2 = self.radius * self.radius
        for z, pts in zip(self.zones, self.samples):
            if len(people) == 0:
                counts.append(0)
                raws.append(0.0)
                continue
            near = ((pts[:, None, :] - people[None, :, :]) ** 2).sum(axis=2) <= r2      # (칸, 사람)
            n = int(near.any(axis=0).sum())
            d = min(1.0, n / z.capacity)
            b = float(near.any(axis=1).mean())
            counts.append(n)
            raws.append(min(1.0, max(0.0, self.w_density * d + self.w_occupancy * b)))
        return counts, raws
