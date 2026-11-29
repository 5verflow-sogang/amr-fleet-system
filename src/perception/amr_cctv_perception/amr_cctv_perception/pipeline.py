"""고정 카메라 한 대의 프레임 처리 (ROS 비의존): 프레임 검사 → 검출 → map 투영 → 추적 → 이번 프레임 사람 목록.

검출기는 밖에서 주입한다 (detect(bgr) → [(xyxy, confidence)]). 노드는 amr_detection YoloDetector를 넣고, 시험은
가짜 검출을 넣는다. 결과(FrameResult)는 CctvPeople 한 장과 같다: valid=false면 이번 관측은 믿을 수 없다(0명이 아니다).

- 영상 변환: Gazebo는 rgb8, 검출기(ultralytics)는 BGR을 본다 → to_bgr가 바꾼다. bgr8은 그대로. 그 밖은 invalid.
- 같은 시각 프레임은 다시 처리하지 않는다 (duplicate). 시각이 거꾸로 가면(시뮬레이션 리셋) 추적기를 비우고 새로 시작한다.
- 화면 밖·평면과 안 만나는 상자·지도 밖 점·카메라 바로 아래에서 max_range_m보다 먼 점(먼 사람은 검출·위치가 부정확하다)은 버린다.
  거리는 자세·화각 보정이든 homography 보정(camera_xy)이든 카메라 바로 아래 바닥 점(model.nadir_xy)에서 잰다.
- 추적(amr_perception_core MultiTargetTracker, map 좌표): confirm_hits번 이어 본 사람만 낸다 (한 프레임 오검출 거름).
  한 프레임에 한 트랙은 측정 하나와만 짝지어지므로 같은 사람을 두 번 세지 않는다.
- 트랙 유지·삭제는 시간이 아니라 **이 카메라 프레임 수**로 센다. 카메라 한 대의 처리 간격(한 바퀴)은 카메라 수·추론 속도·
  RTF에 따라 바뀐다 (11/29 통합 실행 bag: 시뮬레이션 시간으로 중앙값 1.0 s, p90 1.6~2.2 s, 가장 길 때 3.4 s. 실제 시간으로는
  4~8 s). 초로 잡으면 느린 기계에서 한 번만 놓쳐도 사람이 빠지고 트랙이 지워졌다 (#378 리뷰: 유지 1 s·삭제 3 s에서
  맞음·맞음·놓침·맞음이 주기 2.5 s면 [0,1,0,1], 3.2 s면 [0,1,0,0]).
  - 이번 프레임에 안 보인 확정 트랙은 hold_frames(기본 0 = 안 냄)프레임까지 **마지막 실제 관측 위치**로 내고 age_s(마지막
    실제 관측 뒤 시간 [s])를 붙인다. 추적기 예측 위치는 쓰지 않는다. 한 프레임 검출률이 낮은(Gazebo 손님 약 0.55) 경우
    잠깐 놓친 사람을 0명으로 세지 않게 하려는 것이다. 소비자(혼잡도 노드)가 age_s로 실제 관측과 구분한다.
  - coast_frames프레임 넘게 이어서 놓친 트랙은 지운다 (다시 보이면 새 트랙, confirm_hits부터).
  - 처리 못 한 프레임(invalid)은 놓친 프레임으로 세지 않는다.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace
from typing import Callable, Optional, Sequence, Tuple

import numpy as np
from amr_perception_core.kalman import KalmanConfig
from amr_perception_core.tracker import MultiTargetTracker, TrackerConfig

from .projection import Point2, ground_point

Box = Tuple[Tuple[float, float, float, float], float]
Detect = Callable[[np.ndarray], Sequence[Box]]

DUPLICATE = 'duplicate'
# 추적기 삭제 시간 '제한 없음' (TrackerConfig.max_coast_time은 유한한 양수만 받는다). 삭제는 프레임 수로 한다
_NO_COAST_LIMIT = 1e9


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
    # 이 카메라 프레임을 이만큼 넘게 이어서 놓치면 트랙을 지운다 [프레임] (1 이상)
    coast_frames: int = 3
    # 투영 오차(사람 키·자세)를 반영한 측정 잡음 [m]
    measurement_noise_std: float = 0.3
    # 이번 프레임에 안 보인 확정 트랙을 마지막 관측 위치로 낼 프레임 수. 0이면 실제로 보인 사람만 (coast_frames 이하)
    hold_frames: int = 0
    # 카메라 바로 아래(바닥, model.nadir_xy)에서 이보다 먼 사람은 버린다 [m] (무한이면 안 본다)
    max_range_m: float = math.inf


class CameraPipeline:
    def __init__(self, camera_id: str, model, config: PipelineConfig = PipelineConfig()):
        if config.view not in ('nadir', 'oblique'):
            raise ValueError(f'view는 nadir 또는 oblique: {config.view}')
        if config.map_bounds and len(config.map_bounds) != 4:
            raise ValueError(f'map_bounds는 [x_min, x_max, y_min, y_max]: {config.map_bounds}')
        if int(config.coast_frames) != config.coast_frames or config.coast_frames < 1:
            raise ValueError(f'coast_frames는 1 이상의 정수: {config.coast_frames}')
        if int(config.hold_frames) != config.hold_frames or not 0 <= config.hold_frames <= config.coast_frames:
            raise ValueError(f'hold_frames는 0~coast_frames 정수: {config.hold_frames} '
                             f'(coast_frames {config.coast_frames})')
        if math.isfinite(config.max_range_m) and model.nadir_xy is None:
            raise ValueError(f'{camera_id}: max_range_m {config.max_range_m:g} m를 쓰려면 카메라 바로 아래 바닥 점이 필요하다 '
                             '(homography 보정 파일의 camera_xy, 아니면 그 카메라 max_range_m: 0)')
        self.camera_id = camera_id
        self.model = model
        self.config = config
        self.tracker = MultiTargetTracker(TrackerConfig(
            kalman=KalmanConfig(measurement_noise_std=config.measurement_noise_std),
            confirm_hits=config.confirm_hits, max_coast_time=_NO_COAST_LIMIT))
        self.last_stamp: Optional[float] = None
        self.resets = 0
        # 트랙별 마지막 실제 관측의 확신도
        self._conf: dict[int, float] = {}
        # 추적기에 넣은 지난 프레임 시각 (최근 coast_frames개, 새 것이 뒤). 놓친 프레임 수를 센다
        self._recent: deque[float] = deque(maxlen=int(config.coast_frames))

    def process(self, stamp: float, bgr: Optional[np.ndarray], detect: Detect) -> FrameResult:
        if self.last_stamp is not None and stamp == self.last_stamp:
            return FrameResult(stamp, False, reason=DUPLICATE)
        if self.last_stamp is not None and stamp < self.last_stamp:
            # 시뮬레이션 리셋 등: 지난 트랙을 버린다 (잘못된 캐시를 이어 쓰지 않는다)
            self.tracker.reset()
            self._recent.clear()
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
            if math.isfinite(self.config.max_range_m) and math.dist(xy, self.model.nadir_xy) > self.config.max_range_m:
                continue
            measurements.append(xy)
            confidences.append(float(conf))
        # 추적기는 시간으로 지운다 (t − 마지막 관측 > max_coast_time). coast_frames번째 앞 프레임까지의 시간을 넣으면 그
        # 프레임 뒤로 이어서 놓친 트랙(놓친 프레임 > coast_frames)만 넘는다 → 프레임 수로 지운다. 추적기는 그대로 둔다
        coast = stamp - self._recent[0] if len(self._recent) == self.config.coast_frames else _NO_COAST_LIMIT
        self.tracker.config = replace(self.tracker.config, max_coast_time=coast)
        confirmed = self.tracker.step(stamp, measurements)
        frames = [*self._recent, stamp]
        self._recent.append(stamp)
        people = []
        for track in confirmed:
            if track.last_z is None:
                continue
            missed = sum(1 for t in frames if t > track.last_update)    # 마지막 실제 관측 뒤 놓친 프레임 (이번 포함)
            if missed > self.config.hold_frames:
                continue                      # 이번 프레임에 안 보였고 유지 프레임도 지났다 (예측 위치는 쓰지 않는다)
            age = stamp - track.last_update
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
        self._recent.clear()

    def _in_bounds(self, xy: Point2) -> bool:
        b = self.config.map_bounds
        return not b or (b[0] <= xy[0] <= b[1] and b[2] <= xy[1] <= b[3])


def run_cycle(latest: dict, camera_ids: Sequence[str],
              process: Callable[[str, object], FrameResult]) -> list[tuple[str, object, FrameResult]]:
    """인식 한 주기: 모든 카메라의 최신 영상을 **먼저 한꺼번에** 꺼낸 뒤 차례로 처리하고, 결과를 다 모아 돌려준다.

    카메라마다 꺼내자마자 추론하면, 앞 카메라를 추론하는 동안(맥 CPU 한 장 0.5~0.7 s) 뒤 카메라 영상이 계속 새로 들어와
    k번째 카메라 영상 시각이 첫 카메라 + k × 추론 시간으로 벌어진다. 순서 [sw, s, se, nw, ne]에서 가장 많이 겹치는
    sw–nw는 3장, se–ne는 2장 차이(RTF 1이면 1.5~2.1 s, 1.0~1.4 s)라 혼잡도 노드 합치기(시각 창 0.6 s)가 같은 사람을 짝짓지
    못하고 두 번 셌다 (#378 리뷰). 카메라마다 바로 발행하면 혼잡도 노드에는 앞 카메라는 이번 주기, 뒤 카메라는 지난 주기
    묶음이 섞여 한 바퀴만큼 더 벌어진다. 11/29 맥 통합 실행 bag(RTF가 낮아 시뮬레이션 시간 차이는 작다)에서도 혼잡도 틱의
    16~20 %에서 두 쌍의 시각 차이가 0.6 s를 넘었다. 추론이 빠른 기계(GPU)에서는 다 합쳐져 숫자가 기계마다 달랐다.
    한꺼번에 꺼내면 한 주기 영상의 시각 차이는 카메라 영상 한 장 간격(5 Hz면 0.2 s) 안이고, 결과를 다 모은 뒤 노드가 이어서
    발행하므로 혼잡도 노드는 같은 주기 묶음끼리 합친다.

    latest: 카메라 → 최신 영상 (꺼낸 칸은 비운다, 영상 구독 스레드가 채운다). process(cam, frame) → FrameResult.
    처리하지 않은 같은 프레임(DUPLICATE)은 뺀다.
    """
    frames = [(cam, latest.pop(cam, None)) for cam in camera_ids]
    out = []
    for cam, frame in frames:
        if frame is None:
            continue
        result = process(cam, frame)
        if result.reason != DUPLICATE:
            out.append((cam, frame, result))
    return out
