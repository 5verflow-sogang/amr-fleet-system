"""좌석 띠 속도 (식당 시연, 12/5 연우 결정 "(가) 지도 띠로"). ROS 비의존.

왜: 앉아 있는 손님은 추적기가 3 s 뒤 정적으로 내리고(tracking.yaml dynamic_release_frames), 정적 트랙은 안전 노드
느림 원(움직이는 트랙만)과 people 층(정적 지도 0.15 m 안 비사람 트랙 뺌)에서 모두 빠진다. 그래서 좌석 옆을 0.6~0.8 m/s로
25 cm 옆까지 지나갔다 (12/5 GCP 이야기 판). 인식은 그대로 두고, 좌석이 있는 곳(지도에 고정)에서 속도를 낮춘다.

규칙 (한 줄): 로봇 옆면에서 좌석 바깥선까지 틈(gap)에서, 앉은 사람이 내밀 수 있는 거리(reach)를 뺀 거리 안에 설 수 있는
속도까지만 낸다.
    정지 거리 d(v) = latency·v + v²/(2·decel) + margin      (속도_근거_1205.md와 같은 식: 0.3 s, 1.0 m/s², 0.05 m)
    허용 속도 v(gap) = d⁻¹(gap − reach). floor 아래로는 안 내린다(그보다 좁은 곳은 어차피 천천히 선다), ceiling 넘으면 제한 없음
허용 속도가 거리에 따라 이어져 있어(띠 바깥 0.75 → 안쪽 0.4까지 약 0.4 m) 줄이는 데 드는 감속은 약 0.5 m/s²로 정지 식
1.0 m/s² 안이다. 다만 상한이 컨트롤러에 닿아 실제로 줄기까지 늦음(이 노드 10 Hz + MPPI + 바퀴)이 있어, 진행 방향 ahead_m
앞 자리까지 같이 본다 (12/5 맥 seated3 켬: 앞을 안 보면 0.4 자리에서 0.55~0.67 m/s까지 나왔다).

일어서거나 걷는 사람은 움직이는 트랙이라 원래 안전 노드 느림 원이 맡는다. 여기 reach는 앉은 채 내미는 팔꿈치·몸 기울임·가방.

좌석 사각형(world 좌표)은 config/seat_areas_restaurant.yaml (restaurant.sdf 의자·부스 자리에서 만든 값, 시험이 맞는지 본다).
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence

from .geometry import Point, Rect, distance_to_rects


def load_seat_areas(path: str) -> List[Rect]:
    """seat_areas: [{id, area_world: [x_min, x_max, y_min, y_max]}, ...]. 경로가 비면 빈 목록(끔)."""
    if not path:
        return []
    import yaml
    from pathlib import Path
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    return [tuple(float(v) for v in a['area_world']) for a in data.get('seat_areas') or []]


def stop_distance(v: float, latency_s: float, decel_mps2: float, margin_m: float) -> float:
    return latency_s * v + v * v / (2.0 * decel_mps2) + margin_m


def speed_for_room(room_m: float, latency_s: float, decel_mps2: float, margin_m: float) -> float:
    """stop_distance(v) = room_m인 v (room이 margin 이하면 0)."""
    r = room_m - margin_m
    if r <= 0.0:
        return 0.0
    # v²/(2a) + L·v − r = 0  →  v = a·(−L + √(L² + 2r/a))
    a, lat = decel_mps2, latency_s
    return a * (-lat + math.sqrt(lat * lat + 2.0 * r / a))


class SeatSpeed:
    """좌석 띠 속도 상한. update(robot_xy) → 상한[m/s] 또는 None(제한 없음)."""

    def __init__(self, areas: Sequence[Rect], *, half_width_m: float, reach_m: float = 0.30,
                 floor_mps: float = 0.4, ceiling_mps: float = 0.75, step_mps: float = 0.05,
                 latency_s: float = 0.3, decel_mps2: float = 1.0, margin_m: float = 0.05, ahead_m: float = 0.3):
        self.areas = list(areas)
        self.half_width_m = half_width_m
        self.reach_m = reach_m
        self.floor_mps = floor_mps
        self.ceiling_mps = ceiling_mps
        self.step_mps = step_mps
        self.latency_s = latency_s
        self.decel_mps2 = decel_mps2
        self.margin_m = margin_m
        self.ahead_m = ahead_m

    @property
    def enabled(self) -> bool:
        return bool(self.areas)

    def allowed_at(self, xy: Point) -> float:
        """이 자리에서 낼 수 있는 속도 (floor 아래로 안 내림, 제한 없음은 inf)."""
        gap = distance_to_rects(xy, self.areas) - self.half_width_m
        v = speed_for_room(gap - self.reach_m, self.latency_s, self.decel_mps2, self.margin_m)
        return math.inf if v >= self.ceiling_mps else max(self.floor_mps, v)

    def update(self, robot_xy: Optional[Point], yaw: Optional[float] = None) -> Optional[float]:
        """속도 상한[m/s], 제한 없음이면 None. yaw가 있으면 진행 방향 ahead_m 앞(절반·끝 두 점)도 본다.
        잦은 발행을 막으려고 step으로 아래로 끊는다 (안전 쪽)."""
        if not self.areas or robot_xy is None:
            return None
        cap = self.allowed_at(robot_xy)
        if yaw is not None and self.ahead_m > 0.0:
            for k in (0.5, 1.0):
                d = k * self.ahead_m
                cap = min(cap, self.allowed_at((robot_xy[0] + d * math.cos(yaw), robot_xy[1] + d * math.sin(yaw))))
        if not math.isfinite(cap):
            return None
        return max(self.floor_mps, math.floor(cap / self.step_mps + 1e-9) * self.step_mps)
