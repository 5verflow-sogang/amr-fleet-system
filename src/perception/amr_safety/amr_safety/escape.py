"""식당 갇힘 풀기 후보·판정 (ROS 비의존). 진행 감시 사다리(progress_ladder.Unlocker)가 쓴다.

12/3 구조 정리: 예전에는 이 파일에 2 s 탈출 상태 기계(EscapeSupervisor: 안전 노드 진행 경로 정지 2 s → 짧은 움직임,
같은 자리 실패 → costmap 지우기 → 포기)가 있었다. 사다리 풀기(3 s)·Nav2 BT 복구와 같은 일을 겹쳐 해 서로 끼어들어서 뺐다.
남은 것은 후보와 안전 노드와 같은 판정뿐이다.

후보: 조금 앞·조금 뒤·좌우 제자리 회전·앞/뒤 + 회전 (0.05 m/s·0.3 rad/s, 1.5 s). 원시 LiDAR 점으로 안전 노드와 같은
규칙(collision.path_hazard stopping_band, 띠는 정지 중 hysteresis까지 더한 넓은 쪽)에 걸리지 않는 것만 남긴다.
후보 시간 전체를 내다본다 (안전 노드 0.5 s보다 길게 = 더 엄격). 그래서 고른 명령은 안전 노드가 막지 않는다.
choose_escape: 그 움직임 끝 자세에서 몸–장애물 최소 여유(footprint_clearance)가 가장 많이 늘어나는 것 (사다리가 안전 정지
중에 쓴다). 같으면 후진이 아닌 것.

한계 (안전 노드 규칙을 그대로 따르므로): 긴 벽이 몸 옆 side_margin(0.05 m) 안이면 어떤 후보도 통과하지 못한다
(단위 테스트 test_side_wall_within_side_margin_blocks_everything). 그때는 사다리가 지우기·넘기기로 올려 보낸다.

여유 재기와 안전 판정을 나눈다: 시뮬레이션 LiDAR 빔 잡음이 σ 0.03 m(amr_description sensors.yaml)라, 카운터 면처럼
빔 100개 넘게 맞는 면에서 원시 점의 최솟값은 실제보다 수 cm 작게 나온다(가우시안 100개 최솟값 ≈ −2.5σ). 그래서
- 후보가 안전 노드에 막히는지(candidate_hazard)는 원시 점 그대로 (안전 노드와 같은 입력)
- 여유·늘어난 양은 이웃 빔 평균(smooth_scan_ranges, 앞뒤 4빔 = 9빔, 같은 면만)으로 σ를 1/3로 줄인 점으로

숫자 근거: 몸 0.565 × 0.537 m. 0.05 m/s × 1.5 s = 7.5 cm, 이 속도의 앞 띠는 d(0.05) = 0.066 m(+정지 중 0.03).
0.3 rad/s × 1.5 s = 0.45 rad(26°): 몸 모서리(외접 0.390 m)가 최대 약 0.12 m 옮겨 간다.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from amr_perception_core.collision import band_horizon, footprint_clearance, path_hazard
from amr_perception_core.safety import SafetyConfig


# ---------------------------------------------------------------------- 안전 노드와 같은 판정
# 안전 노드 파라미터(safety.yaml 이름 그대로) 중 진행 경로 판정에 쓰는 것. safety.launch.py가 안전 노드와 같은 파일에서
# 이 값들을 읽어 탈출 노드에 넘긴다 (기준 하나)
SAFETY_CONFIG_KEYS = ('critical_distance', 'front_band_enabled', 'front_band_reaction_time',
                      'front_band_decel', 'front_band_stop_margin', 'front_band_minimum',
                      'front_band_hysteresis')
RULE_KEYS = SAFETY_CONFIG_KEYS + ('robot_length', 'robot_width', 'side_margin', 'reaction_time',
                                  'decel', 'path_horizon_min', 'base_frame', 'cmd_timeout',
                                  'scan_timeout')

@dataclass(frozen=True)
class BodyRule:
    """안전 노드 진행 경로 판정 입력 (safety_node.SafetyNode.evaluate와 같은 값).

    safety.yaml(+ safety_restaurant.yaml)을 그대로 읽어 만든다 (escape_node). 따로 적으면 두 노드 기준이 갈라진다.
    """
    config: SafetyConfig
    length: float
    width: float
    side_margin: float = 0.05
    reaction_time: float = 0.2      # 고정 띠(물류센터)의 내다보는 시간 (gate.path_horizon)
    decel: float = 1.0
    path_horizon_min: float = 0.5

    def front_margin(self, linear_x: float) -> float:
        # 탈출은 늘 진행 경로 정지 중에 시작하므로 정지 중 띠(hysteresis 더함)로 본다. 안전 노드보다 넓거나 같다
        return self.config.front_margin(linear_x, path_stopped=True)

    def horizon(self, linear_x: float) -> float:
        """안전 노드가 이 명령을 내다보는 시간 [s] (safety_node.evaluate와 같은 분기)."""
        c = self.config
        if c.front_band_enabled:
            return band_horizon(linear_x, c.front_band_reaction_time, c.front_band_decel,
                                self.path_horizon_min)
        return max(self.path_horizon_min, self.reaction_time + abs(linear_x) / self.decel)


@dataclass(frozen=True)
class Candidate:
    name: str
    linear_x: float     # [m/s]
    angular_z: float    # [rad/s]
    duration: float     # [s]

    @property
    def reverse(self) -> bool:
        return self.linear_x < -1e-6


def default_candidates(linear: float = 0.05, angular: float = 0.3,
                       duration: float = 1.5) -> Tuple[Candidate, ...]:
    """짧은 후보 8개: 앞·뒤·좌우 제자리 회전·앞/뒤 + 좌/우 회전."""
    if not (linear > 0.0 and angular > 0.0 and duration > 0.0):
        raise ValueError(f'후보 속도·시간은 양수여야 한다: v={linear}, w={angular}, t={duration}')
    v, w, t = linear, angular, duration
    return (
        Candidate('앞', v, 0.0, t), Candidate('뒤', -v, 0.0, t),
        Candidate('왼쪽 회전', 0.0, w, t), Candidate('오른쪽 회전', 0.0, -w, t),
        Candidate('앞+왼쪽', v, w, t), Candidate('앞+오른쪽', v, -w, t),
        Candidate('뒤+왼쪽', -v, w, t), Candidate('뒤+오른쪽', -v, -w, t),
    )


def end_pose(linear_x: float, angular_z: float, t: float) -> Tuple[float, float, float]:
    """등속 원호(차동 구동)로 t 동안 움직인 뒤 자세 (x, y, θ), 지금 몸체 좌표."""
    theta = angular_z * t
    if abs(angular_z) < 1e-6:
        return linear_x * t, 0.0, theta
    r = linear_x / angular_z
    return r * math.sin(theta), r * (1.0 - math.cos(theta)), theta


def points_after(points: np.ndarray, linear_x: float, angular_z: float, t: float) -> np.ndarray:
    """지금 몸체 좌표의 (고정된) 점들을 t 뒤 몸체 좌표로 옮긴 것 (N, 2)."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    x, y, theta = end_pose(linear_x, angular_z, t)
    c, s = math.cos(theta), math.sin(theta)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy))


def smooth_scan_ranges(ranges: Sequence[float], half_window: int = 4,
                       max_jump: float = 0.10) -> np.ndarray:
    """빔 거리 이웃 평균 (같은 면만). 앞뒤 half_window 빔 중 이 빔과 max_jump 안인 유한한 값만 평균한다.

    모서리·물체 경계에서 다른 면의 빔을 섞지 않는다. 같은 면 두 빔의 차이는 잡음만으로 σ√2 = 0.042 m라 max_jump 0.10 m
    (그 2.4배)면 같은 면 빔은 약 98 %가 남는다 (0.05 m면 76 %만 남아 σ가 2/3로밖에 안 줄었다, 단위 테스트).
    무한·NaN 빔은 그대로 둔다. 360° 스캔이라도 양 끝은 잇지 않는다 (끝 빔 몇 개만 평균 폭이 줄어든다).
    """
    r = np.asarray(ranges, dtype=float)
    out = r.copy()
    finite = np.isfinite(r)
    n = r.shape[0]
    total, count = np.zeros(n), np.zeros(n)
    for k in range(-half_window, half_window + 1):
        lo, hi = max(0, -k), min(n, n - k)        # i 범위: 0 <= i + k < n
        if lo >= hi:
            continue
        idx = np.arange(lo, hi)
        other = r[idx + k]
        ok = finite[idx] & np.isfinite(other)
        with np.errstate(invalid='ignore'):
            ok &= np.abs(other - r[idx]) <= max_jump
        total[idx] += np.where(ok, other, 0.0)
        count[idx] += ok
    has = finite & (count > 0)
    out[has] = total[has] / count[has]
    return out


def min_clearance(points: np.ndarray, length: float, width: float) -> float:
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if pts.shape[0] == 0:
        return math.inf
    return float(np.min(footprint_clearance(pts, length, width)))


def candidate_hazard(points: np.ndarray, cand: Candidate, rule: BodyRule,
                     duration: Optional[float] = None) -> Optional[float]:
    """이 후보를 안전 노드 규칙으로 막히는지 (path_hazard 반환과 같다: 막히면 거리, 아니면 None).

    내다보는 시간 = max(안전 노드 시간, 후보 남은 시간): 안전 노드는 0.5 s만 보지만, 고른 뒤 끝까지 내므로 끝까지 본다.
    시간이 길어도 각 시각의 판정 영역은 같아(stopping_band는 τ 뒤 남은 띠만 본다) 안전 노드보다 엄격하기만 하다.
    """
    t = cand.duration if duration is None else duration
    horizon = max(rule.horizon(cand.linear_x), t)
    return path_hazard(points, cand.linear_x, cand.angular_z, rule.length, rule.width,
                       rule.front_margin(cand.linear_x), rule.side_margin, horizon,
                       stopping_band=rule.config.front_band_enabled)


@dataclass(frozen=True)
class CandidateResult:
    candidate: Candidate
    passes: bool                 # 안전 노드 규칙(내다보는 시간 = 후보 시간)에 안 걸림
    hazard: Optional[float]      # 걸렸으면 걸린 점까지 거리 [m]
    clearance_now: float         # 지금 최소 여유 [m]
    clearance_end: float         # 후보 끝 자세의 최소 여유 [m]

    @property
    def gain(self) -> float:
        return self.clearance_end - self.clearance_now


def _finite(points) -> np.ndarray:
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    return pts[np.all(np.isfinite(pts), axis=1)]


def evaluate_candidates(points: np.ndarray, rule: BodyRule, candidates: Sequence[Candidate],
                        measure: Optional[np.ndarray] = None) -> List[CandidateResult]:
    """points: 원시 점 (안전 노드 판정), measure: 여유를 잴 점 (매끈하게 한 스캔, 없으면 points)."""
    pts = _finite(points)
    meas = pts if measure is None else _finite(measure)
    now = min_clearance(meas, rule.length, rule.width)
    out = []
    for cand in candidates:
        hazard = candidate_hazard(pts, cand, rule)
        end = min_clearance(points_after(meas, cand.linear_x, cand.angular_z, cand.duration),
                            rule.length, rule.width)
        out.append(CandidateResult(cand, hazard is None, hazard, now, end))
    return out


def choose_escape(points: np.ndarray, rule: BodyRule, candidates: Sequence[Candidate],
                  min_gain: float = 0.005, reverse_penalty: float = 0.01,
                  measure: Optional[np.ndarray] = None) -> Optional[CandidateResult]:
    """통과하는 후보 중 최소 여유가 가장 많이 늘어나는 것. 늘어나는 것이 없으면(min_gain 미만) None.

    후진은 reverse_penalty [m]만큼 덜 쳐준다: 뒤는 LiDAR 점만 보고(카메라·추적 없음) 손님이 뒤에서 다가올 수 있어,
    거의 같으면 앞·회전이 낫다. 0.01 m는 LiDAR 잡음(σ 0.03 m)보다 작아 확실히 나은 후진은 그대로 고른다.
    같은 점수면 후보 목록 순서(앞, 뒤, 회전, ...)를 따른다.
    """
    best, best_score = None, -math.inf
    for result in evaluate_candidates(points, rule, candidates, measure):
        if not result.passes or not math.isfinite(result.clearance_end):
            continue
        if result.gain < min_gain:
            continue
        score = result.gain - (reverse_penalty if result.candidate.reverse else 0.0)
        if score > best_score + 1e-9:
            best, best_score = result, score
    return best


# ---------------------------------------------------------------------- 풀기 후보 값
@dataclass(frozen=True)
class EscapeParams:
    """사다리 풀기(progress_ladder.Unlocker)가 쓰는 후보 값. 12/3 구조 정리로 2 s 탈출 상태 기계(EscapeSupervisor)는 뺐다:
    사다리 풀기·Nav2 BT 복구와 같은 "갇힘 풀기"를 겹쳐 해 서로 끼어들었다. 갇힘 풀기는 이제 사다리 하나만 한다."""
    linear: float = 0.05              # 후보 선속도 [m/s]
    angular: float = 0.3              # 후보 각속도 [rad/s]
    step_s: float = 1.5               # 후보 하나를 내는 시간 [s] (끝나면 다시 고른다)
    attempt_s: float = 4.0            # 한 번 풀기의 상한 [s]
    reverse_penalty: float = 0.01     # [m] (choose_escape: 거의 같으면 후진보다 앞·회전)

    def __post_init__(self):
        for name in ('linear', 'angular', 'step_s', 'attempt_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name}는 양수여야 한다: {value}')
        if not (math.isfinite(self.reverse_penalty) and self.reverse_penalty >= 0.0):
            raise ValueError(f'reverse_penalty는 0 이상이어야 한다: {self.reverse_penalty}')

    def candidates(self) -> Tuple[Candidate, ...]:
        return default_candidates(self.linear, self.angular, self.step_s)
