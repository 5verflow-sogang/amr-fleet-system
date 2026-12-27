"""자동 충전 배정 (배터리 인지 운영 1단계). ROS 비의존.

놀고 있는 로봇의 배터리가 low_percent 밑이면 빈 충전기 중 가장 가까운 곳으로 보낸다. 운영 중인 로봇이 최소
min_in_service대 아래로 떨어지지 않게 동시 충전 대수를 (살아 있는 로봇 수 − min_in_service)로 묶는다. 자리가 없으면
기다리고(대기열), 기다리는 동안에도 할당 하한(min_battery_percent) 위면 작업을 계속 받는다. 배터리가 가장 낮은
로봇부터 보낸다. 일하는 중인 로봇은 작업을 끝낸 뒤 본다 (작업 중 배터리 부족 대응은 3단계).

피크 대비 (4단계, peaks를 줄 때): 시각 t는 호출 측이 정한 일정 시계(서버 시작부터 s)다.
- 피크 pre_peak_s 전부터 피크 시작까지: pre_peak_percent 밑인 놀고 있는 로봇도 충전하러 보낸다 (미리 채움)
- 피크 중: 동시 충전을 peak_max_charging대로 더 묶고(0이면 그대로), 충전은 peak_target_percent까지만 (호출 측이
  그 배터리에 닿은 충전 작업을 끝낸다)

수시 충전 (policy='opportunity', 푸드코트 프로필): 위 규칙(legacy)과 따로 돈다. 필수 충전(low_percent 밑)은 빈 충전기만
있으면 보내고, 일반 업무를 먼저 맡긴 뒤 남는 유휴 로봇을 opportunity_start_percent 밑이면 충전한다. 몇 대까지 충전에
쓸지는 수요로 정한다 (required_robots). 수요가 늘면 기회 충전 로봇만 업무로 되돌린다. 순서·회수는 호출 측(Dispatcher)이
하고, 여기에는 ROS 없이 시험할 수 있는 계산만 둔다 (DemandEstimator, required_robots, predicted_idle_s, recall_key).
opportunity에서는 고정 피크(peaks)를 쓰지 않는다 (두 규칙이 동시 충전 대수를 따로 묶어 겹치지 않게).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Mapping, Optional, Sequence, Tuple

from .assignment.types import Point, RobotInfo

POLICY_LEGACY = 'legacy'
POLICY_OPPORTUNITY = 'opportunity'
POLICIES = (POLICY_LEGACY, POLICY_OPPORTUNITY)

# 서버 충전 장부의 충전 이유. 필수(배터리 부족)는 자동으로 취소하지 않는다
REASON_REQUIRED = 'required'
REASON_OPPORTUNITY = 'opportunity'

# 충전 작업 단계. 숫자가 작을수록 업무로 빨리 돌아온다 (회수 순서 recall_key)
PHASE_RESERVED = 'reserved'        # 작업을 만들었고 아직 보내지 않음 (지우면 끝)
PHASE_GO_CHARGE = 'go_charge'      # 보냈고 충전기로 가는 중
PHASE_DOCKING = 'docking'          # 로봇 TaskStatus.phase가 docking
PHASE_CHARGING = 'charging'        # phase charging 또는 RobotState MODE_CHARGING
PHASE_CANCEL_PENDING = 'cancel_pending'   # 취소를 보냈고 최종 보고(FAILED·COMPLETED)를 아직 못 받음
PHASE_RANK = {PHASE_RESERVED: 0, PHASE_GO_CHARGE: 1, PHASE_DOCKING: 2, PHASE_CHARGING: 3}


@dataclass(frozen=True)
class ChargeConfig:
    # 이보다 낮으면 충전하러 보낸다 (%). 할당 하한(min_battery_percent 20)보다 높게 둬 일을 못 받기 전에 보낸다
    low_percent: float = 30.0
    # 운영 중(충전하러 가거나 충전 중이 아닌) 로봇을 최소 이만큼 남긴다. 0이면 충전기 수로만 묶는다
    min_in_service: int = 0
    # 충전기에서 이 거리 [m] 안에 예약하지 않은 로봇이 서 있으면 그 충전기는 쓰지 않는다
    occupied_radius_m: float = 0.5
    # 피크 시간대 [(시작 s, 끝 s), ...] (일정 시계). 비면 피크 대비를 끈다
    peaks: Tuple[Tuple[float, float], ...] = ()
    # 피크 시작 이만큼 전부터 pre_peak_percent 밑이면 미리 충전하러 보낸다 (s, 0이면 끔)
    pre_peak_s: float = 0.0
    pre_peak_percent: float = 80.0
    # 피크 중 동시 충전 상한 (최소 운영 대수 규칙과 둘 중 작은 쪽). 0이면 더 묶지 않는다
    peak_max_charging: int = 0
    # 피크 중 충전 목표 (%). 100이면 로봇 기본(끝까지)
    peak_target_percent: float = 100.0
    # 충전 정책: legacy(위 규칙, 기본) / opportunity(수시 충전). 아래 값은 opportunity에서만 쓴다.
    # SOC는 %, 변화량은 %p, 시간은 노드 시계 s
    policy: str = POLICY_LEGACY
    # 유휴 로봇이 이 값 밑이면 기회 충전을 시작한다 (low_percent 초과, 충전 목표 이하)
    opportunity_start_percent: float = 85.0
    # 돌발 주문용 예비 대수. 수요 추정(λ·T̄)에만 더한다 (min_in_service와 겹쳐 더하지 않는다)
    reserve_robots: int = 1
    # 작업 발생률 λ를 잴 창 [s]
    demand_window_s: float = 120.0
    # 완료한 작업이 없을 때 쓰는 평균 업무 시간 [s] (실측 전 임시값)
    service_time_default_s: float = 60.0
    # 수요 대비 여유: 필요 대수 = ceil(λ × T̄ / target_utilization) + reserve_robots. (0, 1]
    target_utilization: float = 0.8
    # 마지막 업무를 끝내고 이만큼 놀아야 기회 충전을 시작한다 [s]
    min_idle_s: float = 5.0
    # 기회 충전을 시작하면 이만큼은 유지한다 [s]. 실제 대기 작업·필수 충전 자리 부족이면 예외 (소프트 제약)
    min_charge_s: float = 10.0
    # 기회 충전을 취소한 로봇은 이만큼 다시 기회 충전에 들어가지 않는다 [s]. 필수 충전은 예외
    cooldown_s: float = 15.0
    # 예상 순충전 이득이 이보다 작으면 충전기로 가지 않는다 [%p]. 필수 충전에는 적용하지 않는다
    min_net_gain_percent: float = 2.0
    # 수요·충전 계획을 이벤트가 없어도 이 주기로 다시 본다 [s]
    plan_period_s: float = 1.0
    # 순이득 계산용 도킹·출차 시간 [s] (로봇 BT에 출차 단계는 없다: 다음 이동이 곧 출차)
    dock_s: float = 5.0
    exit_s: float = 5.0
    # 예상 유휴 시간 상한 [s]. 작업이 없을 때(λ = 0)도 무한대로 보지 않는다
    idle_horizon_s: float = 300.0
    # 실제 대기 작업 없이 예측만으로 회수할 때 기회 충전 로봇에게 요구하는 배터리 (%)
    recall_min_percent: float = 35.0
    # 바쁠 때 필수 충전 끝내기 (%). 맡을 대기 작업이 있는데 일하지 않는 로봇이 모자라면, 이 배터리 이상 충전한 필수 충전도
    # 회수한다 (기회 충전을 먼저 부른 뒤). 몰림이 길면 다섯 대가 같이 내려가 필수 충전 세 대가 충전기를 100 %까지(약 140 s)
    # 잡고, 남은 로봇은 충전기를 기다리다 할당 하한 밑으로 내려가 일할 로봇이 0대가 됐다. 0이면 끔 (늘 충전 목표까지)
    busy_target_percent: float = 0.0
    # 출차 기다림 한도 [s]. 충전을 끝내고 대기 위치로 가거나 일을 받아 떠나는 중인 로봇의 충전기를 "곧 빔"으로 세는 시간.
    # 세지 않으면 필수 충전 로봇이 그 2~3 s를 못 기다리고 기회 충전을 하나 더 끊어, 끊긴 로봇은 쿨다운에 들어가고 그
    # 충전기는 비었다 (11/30 정책 점검 2번). 한도 없이 세면 못 떠나는 로봇(막힘·고장)을 끝없이 기다리므로, 이 시간이
    # 지나면 그 충전기는 잡힌 것으로 보고 다른 기회 충전을 비킨다 (설계안 v1 C3). 0이면 예전처럼 필수 충전에 비켜 준
    # 로봇만 한도 없이 센다
    exit_timeout_s: float = 30.0
    # 회수 순서 여유 [%p]. 배터리가 low_percent + 이 값 밑인 기회 충전 로봇은 단계(이동 중 등)와 상관없이 회수 순서
    # 뒤로 보낸다. 단계를 배터리보다 먼저 봐서 30 %대로 충전기에 가는 로봇을 80 % 충전 중 로봇보다 먼저 일에 썼고, 그
    # 로봇은 일을 끝내자마자 필수 충전으로 돌아와 충전기 왕복만 늘었다 (11/30 정책 점검 3번). 0이면 예전 순서
    recall_low_margin_percent: float = 10.0

    def __post_init__(self):
        if not 0.0 <= self.low_percent <= 100.0:
            raise ValueError(f'low_percent는 0~100: {self.low_percent}')
        if self.min_in_service < 0:
            raise ValueError(f'min_in_service는 0 이상: {self.min_in_service}')
        if not self.occupied_radius_m >= 0.0:
            raise ValueError(f'occupied_radius_m는 0 이상: {self.occupied_radius_m}')
        for start, end in self.peaks:
            if not start < end:
                raise ValueError(f'피크는 (시작, 끝)이고 시작 < 끝: {self.peaks}')
        if self.pre_peak_s < 0 or self.peak_max_charging < 0:
            raise ValueError(f'pre_peak_s·peak_max_charging은 0 이상: {self.pre_peak_s}, {self.peak_max_charging}')
        if self.pre_peak_s > 0 and not self.low_percent <= self.pre_peak_percent <= 100.0:
            raise ValueError(f'pre_peak_percent는 low_percent~100: {self.pre_peak_percent}')
        if self.peaks and not self.low_percent < self.peak_target_percent <= 100.0:
            raise ValueError(f'peak_target_percent는 low_percent 초과 100 이하: {self.peak_target_percent}')
        if self.policy not in POLICIES:
            raise ValueError(f'알 수 없는 충전 정책: {self.policy} (가능: {list(POLICIES)})')
        if self.policy == POLICY_OPPORTUNITY:
            self._check_opportunity()

    def _check_opportunity(self):
        """수시 충전 설정 검사. legacy 설정은 지금처럼 위 검사만 받는다."""
        if self.peaks:
            raise ValueError('opportunity 정책에서는 peaks(고정 피크)를 쓰지 않는다 (동시 충전을 두 규칙이 따로 묶는다)')
        if not self.low_percent < self.opportunity_start_percent <= 100.0:
            raise ValueError(f'opportunity_start_percent는 low_percent({self.low_percent}) 초과 100 이하: '
                             f'{self.opportunity_start_percent}')
        if not 0.0 < self.target_utilization <= 1.0:
            raise ValueError(f'target_utilization은 (0, 1]: {self.target_utilization}')
        if self.reserve_robots < 0:
            raise ValueError(f'reserve_robots는 0 이상: {self.reserve_robots}')
        for name in ('demand_window_s', 'service_time_default_s', 'plan_period_s', 'idle_horizon_s'):
            if not getattr(self, name) > 0.0:
                raise ValueError(f'{name}는 0보다 커야 한다: {getattr(self, name)}')
        for name in ('min_idle_s', 'min_charge_s', 'cooldown_s', 'min_net_gain_percent', 'dock_s', 'exit_s',
                     'exit_timeout_s', 'recall_low_margin_percent'):
            if not getattr(self, name) >= 0.0:
                raise ValueError(f'{name}는 0 이상: {getattr(self, name)}')
        if not self.low_percent <= self.recall_min_percent <= 100.0:
            raise ValueError(f'recall_min_percent는 low_percent~100: {self.recall_min_percent}')
        if self.busy_target_percent and not self.low_percent < self.busy_target_percent <= 100.0:
            raise ValueError(f'busy_target_percent는 0(끔) 또는 low_percent 초과 100 이하: {self.busy_target_percent}')


@dataclass(frozen=True)
class Station:
    """충전기·대기 위치 1곳 (map 좌표)."""

    name: str
    xy: Point


@dataclass(frozen=True)
class ChargeOrder:
    robot_id: str
    station: str


@dataclass
class ChargePlan:
    # 이번에 충전하러 보낼 로봇
    orders: list[ChargeOrder] = field(default_factory=list)
    # 충전이 필요하지만 자리(최소 운영 대수·빈 충전기)가 없어 기다리는 로봇 (배터리 낮은 순)
    waiting: list[str] = field(default_factory=list)


PEAK = 'peak'
PRE_PEAK = 'pre_peak'


def peak_phase(t: Optional[float], config: ChargeConfig) -> str:
    """일정 시각 t가 피크 중(PEAK), 피크 직전 미리 충전 구간(PRE_PEAK), 아니면 ''."""
    if t is None:
        return ''
    if any(start <= t < end for start, end in config.peaks):
        return PEAK
    if config.pre_peak_s > 0 and any(start - config.pre_peak_s <= t < start for start, _ in config.peaks):
        return PRE_PEAK
    return ''


def charge_threshold(t: Optional[float], config: ChargeConfig) -> float:
    """이보다 낮은 놀고 있는 로봇을 충전하러 보낸다. 피크 직전이면 pre_peak_percent."""
    return config.pre_peak_percent if peak_phase(t, config) == PRE_PEAK else config.low_percent


def charge_target(t: Optional[float], config: ChargeConfig) -> Optional[float]:
    """지금 충전을 끝낼 배터리 (%). None이면 로봇 기본(끝까지). 피크 중에만 peak_target_percent."""
    if peak_phase(t, config) == PEAK and config.peak_target_percent < 100.0:
        return config.peak_target_percent
    return None


def max_charging(alive: int, config: ChargeConfig, t: Optional[float] = None) -> int:
    """동시에 충전(하러 가는 것 포함)할 수 있는 대수. min_in_service가 0이면 제한 없음(충전기 수로만 묶인다).

    피크 중이면 peak_max_charging(0이 아니면)으로 더 묶는다.
    """
    limit = alive if config.min_in_service <= 0 else max(0, alive - config.min_in_service)
    if peak_phase(t, config) == PEAK and config.peak_max_charging > 0:
        limit = min(limit, config.peak_max_charging)
    return limit


def nearest_free(xy: Point, stations: Sequence[Station], taken: set[str]) -> Optional[Station]:
    """taken에 없는 곳 중 가장 가까운 곳. 거리가 같으면 이름 순. 없으면 None."""
    free = [s for s in stations if s.name not in taken]
    if not free:
        return None
    return min(free, key=lambda s: (math.dist(xy, s.xy), s.name))


def plan_charging(
    alive: Sequence[RobotInfo],
    free_ids: set[str],
    charging: Mapping[str, str],
    chargers: Sequence[Station],
    config: ChargeConfig,
    t: Optional[float] = None,
) -> ChargePlan:
    """누구를 어느 충전기로 보낼지.

    alive: 살아 있는 로봇 전부 (충전 중 포함). free_ids: 그중 맡은 작업이 없어 지금 보낼 수 있는 로봇.
    charging: 이미 충전 작업을 맡은 로봇 → 충전기 이름 (이동 중·충전 중 모두). t: 일정 시각 (피크 대비, 없으면 끔).
    """
    plan = ChargePlan()
    slots = max_charging(len(alive), config, t) - len(charging)
    threshold = charge_threshold(t, config)
    taken = set(charging.values())
    # 예약 없이 충전기 위에 서 있는 로봇 (충전을 마치고 일을 기다리는 로봇 등). 그 로봇 자신은 그 자리를 쓸 수 있다
    standing = {r.robot_id: {s.name for s in chargers if math.dist(r.xy, s.xy) <= config.occupied_radius_m}
                for r in alive if r.robot_id not in charging}
    need = sorted((r for r in alive if r.robot_id not in charging and r.battery_percent < threshold),
                  key=lambda r: (r.battery_percent, r.robot_id))
    for r in need:
        station = None
        if slots > 0 and r.robot_id in free_ids:
            blocked = {name for other, names in standing.items() if other != r.robot_id for name in names}
            station = nearest_free(r.xy, chargers, taken | blocked)
        if station is None:
            plan.waiting.append(r.robot_id)
            continue
        plan.orders.append(ChargeOrder(r.robot_id, station.name))
        taken.add(station.name)
        slots -= 1
    return plan


# ---- 수시 충전 (policy='opportunity') ----


class DemandEstimator:
    """작업 발생률 λ와 평균 업무 시간 T̄.

    λ = 최근 window_s 동안 처음 들어온 일반 작업 수 / window_s. 같은 작업의 재시도·중복 요청·충전·복귀는 호출 측이
    넣지 않는다. T̄ = 완료한 일반 작업 수행 시간(배정 → 완료, 큐 대기 제외)의 최근 samples건 평균. 표본이 없으면
    default_service_s. 시각이 거꾸로 가면(시뮬레이션 리셋) 지난 도착 기록을 버린다.
    """

    def __init__(self, window_s: float, default_service_s: float, samples: int = 20):
        if not window_s > 0 or not default_service_s > 0 or samples < 1:
            raise ValueError(f'window_s·default_service_s는 0보다 크고 samples는 1 이상: '
                             f'{window_s}, {default_service_s}, {samples}')
        self.window_s = window_s
        self.default_service_s = default_service_s
        self._arrivals: deque = deque()
        self._service: deque = deque(maxlen=samples)

    def arrival(self, t: float) -> None:
        if self._arrivals and t < self._arrivals[-1]:
            self._arrivals.clear()
        self._arrivals.append(t)

    def completed(self, service_s: float) -> None:
        if service_s > 0.0:
            self._service.append(service_s)

    def rate(self, now: float) -> float:
        """λ [건/s]."""
        if self._arrivals and now < self._arrivals[-1]:
            self._arrivals.clear()
        while self._arrivals and self._arrivals[0] < now - self.window_s:
            self._arrivals.popleft()
        return len(self._arrivals) / self.window_s

    def mean_service_s(self) -> float:
        return sum(self._service) / len(self._service) if self._service else self.default_service_s


def required_robots(operable: int, busy: int, queued: int, rate: float, mean_service_s: float,
                    config: ChargeConfig) -> int:
    """운영에 필요한 대수 (진행 중인 업무 로봇 포함).

        required = clamp(max(min_in_service, busy + queued, ceil(rate × mean_service_s / target_utilization)
                             + reserve_robots), 0, operable)

    operable: 업무에 쓸 수 있는 정상 로봇 수 (배터리 하한 밑·필수 충전·오류 로봇 제외, 기회 충전 로봇 포함).
    min_in_service가 operable보다 크면 operable로 묶인다 (호출 측이 경고한다).
    """
    predicted = math.ceil(rate * mean_service_s / config.target_utilization - 1e-9) + config.reserve_robots
    need = max(config.min_in_service, busy + queued, predicted)
    return max(0, min(need, operable))


def predicted_idle_s(rate: float, spare: int, config: ChargeConfig) -> float:
    """충전하러 보낼 로봇이 업무 없이 쉴 것으로 보는 시간 [s] (보수적 추정).

    spare: 이 로봇을 빼고도 필요 대수(required)보다 더 남는 가용 로봇 수 (0 이상). 새 작업이 spare + 1건 들어와야
    이 로봇 차례가 온다고 보고 (spare + 1) / λ를 쓰되 idle_horizon_s를 넘기지 않는다. 작업이 없으면(λ = 0) 상한.
    """
    if rate <= 0.0:
        return config.idle_horizon_s
    return min(config.idle_horizon_s, (max(0, spare) + 1) / rate)


def recall_key(robot_id: str, battery_percent: float, phase: str, can_take_work: bool,
               keep_charging: bool = False) -> tuple:
    """기회 충전 회수 순서 (작은 쪽 먼저): 대기 작업을 맡을 수 있는 로봇 → 배터리가 낮아 충전을 이어 가야 할 로봇은 뒤
    (keep_charging, ChargeConfig.recall_low_margin_percent) → 업무에 빨리 돌아오는 단계 (예약 < 이동 < 도킹 < 충전,
    충전 중이면 출차까지 걸린다) → 배터리 높은 순 → robot_id.

    keep_charging은 빼지 않고 뒤로만 보낸다: 그 로봇밖에 없으면 그래도 회수한다 (에너지 검사는 can_take_work가 이미 봤다).
    """
    return (not can_take_work, keep_charging, PHASE_RANK.get(phase, len(PHASE_RANK)), -battery_percent, robot_id)
