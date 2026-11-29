"""고정 카메라 한 대의 프레임 처리 (ROS 비의존): 프레임 검사 → 검출 → map 투영 → 추적 → 이번 프레임 사람 목록.

검출기는 밖에서 주입한다 (detect(bgr) → [(xyxy, confidence)]). 노드는 amr_detection YoloDetector를 넣고, 시험은
가짜 검출을 넣는다. 결과(FrameResult)는 CctvPeople 한 장과 같다: valid=false면 이번 관측은 믿을 수 없다(0명이 아니다).

- 영상 변환: Gazebo는 rgb8, 검출기(ultralytics)는 BGR을 본다 → to_bgr가 바꾼다. bgr8은 그대로. 그 밖은 invalid.
- 같은 시각 프레임은 다시 처리하지 않는다 (duplicate). 시각이 거꾸로 가면(시뮬레이션 리셋) 추적기를 비우고 새로 시작한다.
- 화면 밖·평면과 안 만나는 상자·지도 밖 점·카메라 바로 아래에서 max_range_m보다 먼 점(먼 사람은 검출·위치가 부정확하다)은 버린다.
- 추적(amr_perception_core MultiTargetTracker, map 좌표): confirm_hits번 이어 본 사람만 낸다 (한 프레임 오검출 거름).
  한 프레임에 한 트랙은 측정 하나와만 짝지어지므로 같은 사람을 두 번 세지 않는다.
- 이번 프레임에 안 보인 확정 트랙은 hold_s(기본 0 = 안 냄)까지 **마지막 실제 관측 위치**로 내고 age_s(놓친 시간)를
  붙인다. 추적기 예측 위치는 쓰지 않는다. 한 프레임 검출률이 낮은(Gazebo 손님 약 0.55) 경우 잠깐 놓친 사람을 0명으로
  세지 않게 하려는 것이다. 소비자(혼잡도 노드)가 age_s로 실제 관측과 구분한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Optional, Sequence, Tuple

import numpy as np
from amr_perception_core.kalman import KalmanConfig
from amr_perception_core.tracker import MultiTargetTracker, TrackerConfig

from .projection import Point2, ground_point

Box = Tuple[Tuple[float, float, float, float], float]
Detect = Callable[[np.ndarray], Sequence[Box]]

DUPLICATE = 'duplicate'


@dataclass(frozen=True)
class Person:
    track_id: int
    xy: Point2
    confidence: float
    # 마지막 실제 관측 뒤 지난 시간 [s] (0: 이번 프레임에 보임)
    age_s: float = 0.0


@dataclass
class FrameResult:
    stamp: float
    valid: bool
    people: list[Person] = field(default_factory=list)
    # valid=false 이유 또는 DUPLICATE(처리 안 함, 발행하지 않는다)
    reason: str = ''
    detections: int = 0
    latency_s: float = 0.0


def to_bgr(data: bytes, width: int, height: int, step: int, encoding: str) -> np.ndarray:
    """sensor_msgs/Image 버퍼 → BGR uint8 (H, W, 3). rgb8·bgr8·rgba8·bgra8만. 그 밖이면 ValueError."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(encoding)
    if channels is None:
        raise ValueError(f'지원하지 않는 영상 형식: {encoding}')
    if width <= 0 or height <= 0 or step < width * channels or len(data) < step * height:
        raise ValueError(f'영상 버퍼 크기가 맞지 않는다: {width}x{height} step {step}, {len(data)} B')
    rows = np.frombuffer(data, dtype=np.uint8, count=step * height).reshape(height, step)
    img = rows[:, :width * channels].reshape(height, width, channels)[:, :, :3]
    return np.ascontiguousarray(img[:, :, ::-1] if encoding.startswith('rgb') else img)


@dataclass(frozen=True)
class PipelineConfig:
    # 대표점 방식 nadir/oblique (projection.ground_point)과 투영 평면 높이 [m]
    view: str = 'nadir'
    plane_height_m: float = 0.8
    # 이 밖의 점은 버린다 [x_min, x_max, y_min, y_max] (map). 비면 안 본다
    map_bounds: Tuple[float, ...] = ()
    # 이 확신도 밑 검출은 버린다 (검출기 자체 conf와 별도로 한 번 더)
    min_confidence: float = 0.0
    confirm_hits: int = 2
    max_coast_time: float = 1.0
    # 투영 오차(사람 키·자세)를 반영한 측정 잡음 [m]
    measurement_noise_std: float = 0.3
    # 이번 프레임에 안 보인 확정 트랙을 마지막 관측 위치로 낼 시간 [s]. 0이면 실제로 보인 사람만 (max_coast_time 이하)
    hold_s: float = 0.0
    # 카메라 바로 아래(바닥)에서 이보다 먼 사람은 버린다 [m] (자세·화각 보정만, 무한이면 안 본다)
    max_range_m: float = math.inf


class CameraPipeline:
    def __init__(self, camera_id: str, model, config: PipelineConfig = PipelineConfig()):
        if config.view not in ('nadir', 'oblique'):
            raise ValueError(f'view는 nadir 또는 oblique: {config.view}')
        if config.map_bounds and len(config.map_bounds) != 4:
            raise ValueError(f'map_bounds는 [x_min, x_max, y_min, y_max]: {config.map_bounds}')
        if not 0.0 <= config.hold_s <= config.max_coast_time:
            raise ValueError(f'hold_s는 0~max_coast_time: {config.hold_s} (max_coast_time {config.max_coast_time})')
        self.camera_id = camera_id
        self.model = model
        self.config = config
        self.tracker = MultiTargetTracker(TrackerConfig(
            kalman=KalmanConfig(measurement_noise_std=config.measurement_noise_std),
            confirm_hits=config.confirm_hits, max_coast_time=config.max_coast_time))
        self.last_stamp: Optional[float] = None
        self.resets = 0
        # 트랙별 마지막 실제 관측의 확신도
        self._conf: dict[int, float] = {}

    def process(self, stamp: float, bgr: Optional[np.ndarray], detect: Detect) -> FrameResult:
        if self.last_stamp is not None and stamp == self.last_stamp:
            return FrameResult(stamp, False, reason=DUPLICATE)
        if self.last_stamp is not None and stamp < self.last_stamp:
            # 시뮬레이션 리셋 등: 지난 트랙을 버린다 (잘못된 캐시를 이어 쓰지 않는다)
            self.tracker.reset()
            self.resets += 1
        self.last_stamp = stamp
        if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
            return FrameResult(stamp, False, reason='bad_image')
        if bgr.shape[1] != self.model.width or bgr.shape[0] != self.model.height:
            return FrameResult(stamp, False, reason=f'resolution {bgr.shape[1]}x{bgr.shape[0]} != 보정 '
                                                     f'{self.model.width}x{self.model.height}')
        try:
            boxes = list(detect(bgr))
        except Exception as e:  # noqa: BLE001 - 추론 실패는 이번 관측을 invalid로 알린다
            return FrameResult(stamp, False, reason=f'inference: {type(e).__name__}: {e}')
        measurements, confidences = [], []
        for xyxy, conf in boxes:
            if conf < self.config.min_confidence:
                continue
            u, v = ground_point(xyxy, self.config.view)
            if not self.model.in_image(u, v):
                continue
            xy = self.model.pixel_to_plane(u, v, self.config.plane_height_m if self.config.view == 'nadir' else 0.0)
            if xy is None or not all(math.isfinite(c) for c in xy) or not self._in_bounds(xy):
                continue
            origin = getattr(self.model, 'origin', None)
            if origin is not None and math.dist(xy, origin[:2]) > self.config.max_range_m:
                continue
            measurements.append(xy)
            confidences.append(float(conf))
        confirmed = self.tracker.step(stamp, measurements)
        people = []
        for track in confirmed:
            if track.last_z is None:
                continue
            age = stamp - track.last_update
            if age > self.config.hold_s + 1e-9:
                continue                      # 이번 프레임에 안 보였고 유지 시간도 지났다 (예측 위치는 쓰지 않는다)
            xy = (float(track.last_z[0]), float(track.last_z[1]))
            if age <= 0.0:
                conf = next((c for m, c in zip(measurements, confidences) if m == xy), 0.0)
                self._conf[track.track_id] = conf
            people.append(Person(track.track_id, xy, self._conf.get(track.track_id, 0.0), max(0.0, age)))
        alive = {t.track_id for t in self.tracker.tracks}
        self._conf = {k: v for k, v in self._conf.items() if k in alive}
        return FrameResult(stamp, True, people, detections=len(boxes))

    def reset(self) -> None:
        self.tracker.reset()
        self.last_stamp = None
        self._conf.clear()

    def _in_bounds(self, xy: Point2) -> bool:
        b = self.config.map_bounds
        return not b or (b[0] <= xy[0] <= b[1] and b[2] <= xy[1] <= b[3])
