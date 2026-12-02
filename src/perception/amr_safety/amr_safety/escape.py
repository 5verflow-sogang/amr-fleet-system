"""식당 탈출 동작 판정·후보 선택 (ROS 비의존). amr_safety escape_node가 매 주기 EscapeSupervisor.update()를 부른다.

왜 필요한가 (실측):
- Nav2 기본 복구는 고정 순서(costmap 지우기 → 90° 회전 → 5 s → 0.3 m 후진)이고, 진행 실패(0.5 m/10 s) 뒤에야 시작한다.
  11/30 4시간 운용에서 후진 복구가 3,416번 거부되고 78번만 성공했다("Collision Ahead"), 의자·테이블에 2~8 cm 붙은 로봇이
  몇 시간 섰다. 12/2에는 픽업 자리에서 진행 실패 27 s×4 뒤 회전 복구로 겨우 풀렸다.
- dev #395 DWA 탈출(dwa.cpp computeEscapeCommand)은 DWA 안에만 있어 식당 MPPI에서는 돌지 않는다.

그래서 순서가 아니라 "지금 멀어지는 움직임"을 찾는다 (설계 원칙 5):
1. 시작: 안전 노드가 진행 경로 정지(CRITICAL·REASON_OBSTACLE_PROXIMITY)를 trigger_s(2 s) 이어서 내고, 그동안 이동 명령이
   있을 때. 진행 실패 10 s를 기다리지 않는다. 명령이 없으면(목표 도착·취소) 시작하지 않는다
2. 후보: 조금 앞·조금 뒤·좌우 제자리 회전·앞/뒤 + 회전 (0.05 m/s·0.3 rad/s, 1.5 s). 원시 LiDAR 점으로 안전 노드와 같은
   규칙(collision.path_hazard stopping_band, 띠는 정지 중 hysteresis까지 더한 넓은 쪽)에 걸리지 않는 것만 남긴다.
   후보 시간 전체를 내다본다 (안전 노드 0.5 s보다 길게 = 더 엄격). 그래서 고른 명령은 안전 노드가 막지 않는다
3. 고르기: 그 움직임 끝 자세에서 몸–장애물 최소 여유(footprint_clearance)가 가장 많이 늘어나는 것. 같으면 후진이 아닌 것
   (후진은 탈출에서만, 뒤는 LiDAR로만 본다)
4. 끝: 최소 여유가 목표(e+s = 0.10 m, 이미 그 밖이면 지금 + 0.05 m) 밖이 되면 성공. attempt_s(4 s)가 지나거나 더 늘리는
   후보가 없을 때, 시작보다 min_progress(0.02 m) 이상 늘었으면 부분 성공(시도로만 센다), 아니면 실패.
   부분 성공이 필요한 이유: 옆 벽이 몸에서 7 cm인 통로에서는 앞 장애물에서 아무리 물러나도 최소 여유가 0.07에 묶여 0.10에
   못 닿는다 (단위 테스트 좁은 통로). 물러난 것 자체가 MPPI가 다시 움직일 자리를 만든다
5. 올려 보내기 (같은 자리 = 1 m 안·60 s 안, #395와 같은 기준): 실패 3번 또는 시도 5번 → costmap 지우기 요청(Nav2 1 s 재계획
   BT가 새 costmap으로 다시 계획) 뒤 한 번 더(실패 2번·시도 3번까지) → 그래도 안 되면 그 자리에서 탈출을 give_up_s(60 s) 멈춘다.
   그러면 Nav2 진행 실패 → BT 복구가 돌고, 관제 갇힘 판정(stall_s 60 s, 0.5 m 안에 머묾)이 대기 자리·작업 회수로 넘긴다.
   탈출은 한 번에 몇 cm라 같은 자리 반복이 0.5 m를 넘지 않아 관제 판정을 늦추지 않는다

한계 (안전 노드 규칙을 그대로 따르므로): 긴 벽이 몸 옆 side_margin(0.05 m) 안이면 어떤 후보도 통과하지 못한다.
직진하면 모서리 바로 앞·뒤의 벽 점이 비스듬히 가까워지고(옆 여유 안에서 가까워짐 = 위험), 돌면 앞이나 뒤 모서리가 벽으로
간다 (단위 테스트 test_side_wall_within_side_margin_blocks_everything). 이때는 실패를 세어 올려 보낸다. 안전 노드 규칙을
"몸 전체 최소 여유가 지금보다 줄지 않는 움직임은 허락"처럼 바꾸는 것은 안전 노드 쪽 결정이라 여기서는 하지 않았다.

여유 재기와 안전 판정을 나눈다: 시뮬레이션 LiDAR 빔 잡음이 σ 0.03 m(amr_description sensors.yaml)라, 카운터 면처럼
빔 100개 넘게 맞는 면에서 원시 점의 최솟값은 실제보다 수 cm 작게 나온다(가우시안 100개 최솟값 ≈ −2.5σ). 그러면 2~7 cm
늘었는지를 잡음이 정한다. 그래서
- 후보가 안전 노드에 막히는지(candidate_hazard)는 원시 점 그대로 (안전 노드와 같은 입력)
- 여유·늘어난 양·성공 판정은 이웃 빔 평균(smooth_scan_ranges, 앞뒤 4빔 = 9빔, 같은 면만)으로 σ를 1/3로 줄인 점으로
  (0.025 m 앞 9빔 폭은 약 2.4 cm라 의자 다리 2~4 cm보다 좁다)

숫자 근거: 몸 0.565 × 0.537 m, 위치 오차 e 0.05, 안전선 s 0.05 (주행 층 공통 값). 0.05 m/s × 1.5 s = 7.5 cm로 붙은 2~8 cm를
목표 0.10 m 밖으로 한 번에 낼 수 있고, 이 속도의 앞 띠는 d(0.05) = 0.066 m(+정지 중 0.03)라 몸 길이 방향 여유가 0.10 m
안팎인 자리에서도 후보가 남는다. 0.3 rad/s × 1.5 s = 0.45 rad(26°): 몸 모서리(외접 0.390 m)가 최대 약 0.12 m 옮겨 간다.
속도가 작아 가속 제한(1.0 m/s²) 안에서 0.05 s 만에 닿는다.
"""

from dataclasses import dataclass, field, replace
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


# ---------------------------------------------------------------------- 상태 기계
@dataclass(frozen=True)
class EscapeParams:
    trigger_s: float = 2.0            # 진행 경로 정지가 이만큼 이어지면 시작 [s]
    linear: float = 0.05              # 후보 선속도 [m/s]
    angular: float = 0.3              # 후보 각속도 [rad/s]
    step_s: float = 1.5               # 후보 하나를 내는 시간 [s] (끝나면 다시 고른다)
    attempt_s: float = 4.0            # 한 번 탈출의 상한 [s]
    target_clearance: float = 0.10    # 성공 여유 [m] = e + s
    target_gain: float = 0.05         # 이미 target_clearance 밖에서 시작하면 지금보다 이만큼 [m]
    min_progress: float = 0.02        # 목표에 못 닿아도 이만큼 늘었으면 부분 성공 [m] (여유는 매끈하게 한 스캔으로 잰다)
    min_gain: float = 0.005           # 이보다 덜 늘어나는 후보는 버린다 [m]
    reverse_penalty: float = 0.01     # [m] (choose_escape)
    spot_radius: float = 1.0          # 같은 자리 [m] (#395 반복 상한과 같다)
    spot_window_s: float = 60.0       # 같은 자리로 묶는 시간 [s]
    max_failures: int = 3             # 같은 자리 실패 → costmap 지우기 요청
    max_attempts: int = 5             # 같은 자리 시도(성공 포함) → costmap 지우기 요청
    replan_failures: int = 2          # 지우기 뒤 실패 → 포기
    replan_attempts: int = 3          # 지우기 뒤 시도 → 포기
    give_up_s: float = 60.0           # 포기한 자리에서 탈출을 멈추는 시간 [s] (관제 stall_s와 같다)

    def __post_init__(self):
        for name in ('trigger_s', 'linear', 'angular', 'step_s', 'attempt_s', 'target_clearance',
                     'spot_radius', 'spot_window_s', 'give_up_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name}는 양수여야 한다: {value}')
        for name in ('target_gain', 'min_progress', 'min_gain', 'reverse_penalty'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'{name}는 0 이상이어야 한다: {value}')
        for name in ('max_failures', 'max_attempts', 'replan_failures', 'replan_attempts'):
            if getattr(self, name) < 1:
                raise ValueError(f'{name}는 1 이상이어야 한다: {getattr(self, name)}')

    def candidates(self) -> Tuple[Candidate, ...]:
        return default_candidates(self.linear, self.angular, self.step_s)

    def target(self, start_clearance: float) -> float:
        """성공 여유 [m]: e+s 밖, 이미 밖이면 지금 + target_gain (빠르게 다가가다 선 경우)."""
        if start_clearance < self.target_clearance:
            return self.target_clearance
        return start_clearance + self.target_gain


# 같은 자리 단계
STAGE_ESCAPE, STAGE_REPLANNED, STAGE_GAVE_UP = 0, 1, 2

# 이벤트 (escape_node가 로그·escape/status로 낸다)
EV_START, EV_SUCCESS, EV_PARTIAL, EV_FAIL, EV_ABORT = 'start', 'success', 'partial', 'fail', 'abort'
EV_CLEAR_COSTMAPS, EV_GIVE_UP = 'clear_costmaps', 'give_up'


@dataclass
class Spot:
    x: float
    y: float
    last_t: float
    stage: int = STAGE_ESCAPE
    attempts: int = 0
    failures: int = 0
    give_up_until: float = -math.inf


@dataclass(frozen=True)
class Decision:
    """command가 None이면 입력 명령을 그대로 넘긴다 (탈출 중이 아님)."""
    command: Optional[Tuple[float, float]]
    events: Tuple[Tuple[str, str], ...] = ()   # (이벤트, 설명)

    @property
    def escaping(self) -> bool:
        return self.command is not None


@dataclass
class _Attempt:
    start_t: float
    start_clearance: float
    target: float
    spot: Spot
    choice: Optional[Candidate] = None
    step_t: float = 0.0
    moves: List[str] = field(default_factory=list)


class EscapeSupervisor:
    """탈출 시작·후보 선택·끝·같은 자리 올려 보내기 (ROS 비의존, 시각은 호출자가 준다)."""

    def __init__(self, rule: BodyRule, params: EscapeParams = EscapeParams()):
        self.rule = rule
        self.params = params
        self.candidates = params.candidates()
        self.spots: List[Spot] = []
        self._stop_since: Optional[float] = None
        self._attempt: Optional[_Attempt] = None

    @property
    def escaping(self) -> bool:
        return self._attempt is not None

    def update(self, now: float, moving_command: bool, path_stopped: bool, blocked: bool,
               points: Optional[np.ndarray], position: Optional[Tuple[float, float]],
               measure: Optional[np.ndarray] = None) -> Decision:
        """한 주기.

        moving_command: 사슬 앞(Nav2)에서 이동 명령이 지금 오고 있는지 (끊겼거나 0이면 False)
        path_stopped: 안전 노드 상태가 지금 CRITICAL·REASON_OBSTACLE_PROXIMITY인지
        blocked: E-Stop·센서 고장 등 탈출하면 안 되는 상태
        points: 몸체 좌표 원시 LiDAR 점 (N, 2), 없으면 None
        position: 같은 자리 판정용 위치 (odom 등 고정 좌표), 없으면 None (모두 한 자리로 본다)
        measure: 여유를 잴 점 (smooth_scan_ranges로 매끈하게 한 같은 스캔), 없으면 points
        """
        if measure is None:
            measure = points
        if self._attempt is not None:
            return self._continue(now, moving_command, blocked, points, measure)
        if not (moving_command and path_stopped) or blocked:
            self._stop_since = None
            return Decision(None)
        if self._stop_since is None:
            self._stop_since = now
        if now - self._stop_since < self.params.trigger_s - 1e-9 or points is None:
            return Decision(None)
        return self._start(now, points, position, measure)

    # ------------------------------------------------------------------ 내부
    def _spot(self, now: float, position) -> Spot:
        p = self.params
        x, y = position if position is not None else (math.nan, math.nan)
        # 오래된 자리는 버린다 (포기 중인 자리는 포기 시간이 끝날 때까지 둔다)
        self.spots = [s for s in self.spots
                      if now - s.last_t <= p.spot_window_s or now < s.give_up_until]
        for spot in self.spots:
            same = (position is None and math.isnan(spot.x)) or (
                position is not None and not math.isnan(spot.x)
                and math.hypot(spot.x - x, spot.y - y) <= p.spot_radius)
            if same:
                return spot
        spot = Spot(x, y, now)
        self.spots.append(spot)
        return spot

    def _start(self, now, points, position, measure) -> Decision:
        p = self.params
        self._stop_since = None
        spot = self._spot(now, position)
        if spot.stage == STAGE_GAVE_UP:
            if now < spot.give_up_until:
                return Decision(None)       # 이 자리는 Nav2 복구·관제에 맡겼다
            spot.stage, spot.attempts, spot.failures = STAGE_ESCAPE, 0, 0
        spot.last_t = now
        start = min_clearance(measure, self.rule.length, self.rule.width)
        self._attempt = _Attempt(now, start, p.target(start), spot)
        events = [(EV_START, f'진행 경로 정지 {p.trigger_s:.1f} s, 최소 여유 {start:.3f} m → '
                             f'목표 {self._attempt.target:.3f} m (자리 시도 {spot.attempts + 1})')]
        decision = self._continue(now, True, False, points, measure)
        return replace(decision, events=tuple(events) + decision.events)

    def _continue(self, now, moving_command, blocked, points, measure) -> Decision:
        a, p = self._attempt, self.params
        if not moving_command or blocked or points is None:
            why = '이동 명령 없음' if not moving_command else ('정지 상태' if blocked else '스캔 없음')
            self._attempt = None
            return Decision((0.0, 0.0), ((EV_ABORT, f'탈출 중단: {why}'),))
        clearance = min_clearance(measure, self.rule.length, self.rule.width)
        summary = (f'최소 여유 {a.start_clearance:.3f} → {clearance:.3f} m (목표 {a.target:.3f}, '
                   f'{now - a.start_t:.1f} s, {"·".join(a.moves) or "움직임 없음"})')
        if clearance >= a.target - 1e-9:
            return self._finish(now, EV_SUCCESS, summary)
        if now - a.start_t >= p.attempt_s - 1e-9:
            return self._finish(now, self._partial_or_fail(clearance), f'{p.attempt_s:.1f} s 상한, {summary}')
        expired = a.choice is None or now - a.step_t >= a.choice.duration - 1e-9
        unsafe = False
        if not expired:
            remaining = a.choice.duration - (now - a.step_t)
            unsafe = candidate_hazard(points, a.choice, self.rule, remaining) is not None
        if expired or unsafe:
            result = choose_escape(points, self.rule, self.candidates, p.min_gain, p.reverse_penalty,
                                   measure)
            if result is None:
                return self._finish(now, self._partial_or_fail(clearance), f'더 멀어지는 후보 없음, {summary}')
            a.choice, a.step_t = result.candidate, now
            a.moves.append(result.candidate.name)
        return Decision((a.choice.linear_x, a.choice.angular_z))

    def _partial_or_fail(self, clearance: float) -> str:
        gained = clearance - self._attempt.start_clearance
        return EV_PARTIAL if gained >= self.params.min_progress - 1e-9 else EV_FAIL

    def _finish(self, now, outcome: str, detail: str) -> Decision:
        a, p = self._attempt, self.params
        self._attempt = None
        spot = a.spot
        spot.last_t = now
        spot.attempts += 1
        if outcome == EV_FAIL:
            spot.failures += 1
        events = [(outcome, detail)]
        if spot.stage == STAGE_ESCAPE and (spot.failures >= p.max_failures
                                           or spot.attempts >= p.max_attempts):
            spot.stage, spot.attempts, spot.failures = STAGE_REPLANNED, 0, 0
            events.append((EV_CLEAR_COSTMAPS, f'같은 자리 탈출 실패 {p.max_failures}번 또는 시도 '
                                              f'{p.max_attempts}번 → costmap 지우고 재계획'))
        elif spot.stage == STAGE_REPLANNED and (spot.failures >= p.replan_failures
                                                or spot.attempts >= p.replan_attempts):
            spot.stage, spot.give_up_until = STAGE_GAVE_UP, now + p.give_up_s
            events.append((EV_GIVE_UP, f'재계획 뒤에도 같은 자리 → {p.give_up_s:.0f} s 동안 탈출 멈춤 '
                                       '(Nav2 복구·관제 갇힘 판정에 넘김)'))
        return Decision((0.0, 0.0), tuple(events))
