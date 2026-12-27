"""안전 단계 판정 (ROS 비의존). amr_safety 노드가 매 주기 update()를 부른다.

원 명세 7장 안전 시스템: 긴급정지 0.3 m, Safety Zone(Warning/Critical), E-Stop, 센서 고장 → 정지·저속.
단계와 speed_limit 값은 amr_msgs/SafetyStatus 규칙(#70)을 따른다: NORMAL inf, WARNING 0.6
(움직이는 트랙이 dynamic_slow_distance 안이면 dynamic_slow_speed_limit), 정지 0.0.

단계와 조건 (하나라도 맞으면):
- ESTOP: E-Stop 요청이 걸려 있음 (해제 요청 전까지 유지)
- CRITICAL: 지금 명령의 진행 경로에 LiDAR 점이 걸림 (collision.path_hazard)
  - 앞 띠는 front_band_enabled=False(물류센터 기본)면 critical_distance 고정 0.3 m, True(식당)면 지금 명령 속도의
    정지 거리 d(v) = |v|·t + v²/(2a) + s (collision.front_band, SafetyConfig.front_margin).
    그래서 식당의 SafetyStatus CRITICAL·REASON_OBSTACLE_PROXIMITY는 '0.3 m 안'이 아니라 '지금 속도로 멈추면 안전선 s
    안까지 들어갈 점이 진행 경로에 있음'을 뜻한다 (0.05 m/s면 0.066 m, 0.8 m/s면 0.61 m). 아주 느린 전진은 0.3 m보다
    가까이 갈 수 있고, 빠른 전진은 0.3 m보다 먼저 선다. speed_limit 0.0·min_obstacle_distance 뜻은 그대로다
  / 지금 움직이는 트랙의 TTC ≤ ttc_critical / 스캔 끊김
- WARNING: 진행 경로 밖이지만 LiDAR 점이 차체에서 critical_distance 이내 (속도별 띠를 켜도 0.3 m 그대로)
  / 지금 움직이는 트랙의 TTC ≤ ttc_warning / 동적 트랙이 dynamic_warning_distance 이내 / 추적·odom 끊김
  ('지금 움직이는' = 동적 트랙 중 추정 속력이 moving_min_speed 이상. 바깥 원은 멈춘 동적 트랙에도 건다)
  - 움직이는 트랙이 dynamic_slow_distance 이내면 speed_limit을 dynamic_slow_speed_limit으로 더 낮춘다.
    진행 방향과 상관없다: 바로 옆에서 멀어지던 사람이 돌아서면 추적 속도가 따라오는 동안(약 0.5 s) TTC가
    무한으로 남아, 그 사이 출발·가속한 로봇에 부딪혔다 (I17 시드 1019·1029, 사람이 차체 0.2~0.3 m 옆에서 돌아섬)
- NORMAL: 그 밖

- 긴급정지는 추적이 아니라 LiDAR 점으로 본다. 트랙은 확정까지 몇 프레임 걸리고, 동적 판정이 틀릴 수 있다.
- 긴급정지는 진행 방향만 본다 (Nav2 collision_monitor approach, 속도별 안전 스캐너 영역과 같은 방식).
  사방 0.3 m로 막으면 벽 앞에 선 뒤 후진도 막혀 갇히고(Gazebo 실검증), 0.6 m 좁은 통로(옆 여유 0.1 m)에
  들어갈 수 없다. 가까운데 진행 방향이 아니면 WARNING(저속)으로 둔다.
- TTC와 "가까우면 저속"은 움직이는 트랙에만 건다. 정적 장애물에 TTC를 걸면 벽·랙을 향해 가기만 해도
  1 s 앞(0.5 m/s면 0.5 m)에서 서서 작업 위치에 다가갈 수 없다. 정적 장애물은 진행 경로 판정이 지킨다.
- 위험해질 때는 바로 올라가고, 내려갈 때는 조건이 release_hold_s 동안 계속 풀려 있어야 내려온다 (깜빡임 방지).
  예외: 진행 경로 정지(CRITICAL·장애물 근접)는 바로 내린다. 경로 판정은 명령에 따라 바뀌므로 멀어지는 명령
  (벽 앞에서 후진)이 오면 위험이 없고, 다시 다가가는 명령이 오면 그 즉시 다시 정지하기 때문이다.
  기다리게 하면 정지 뒤 후진이 0.5 s 늦게 풀렸다 (Gazebo 실검증).
  근접 저속은 걸릴 때 바로, 풀릴 때(WARNING 0.6으로 올라갈 때)도 release_hold_s를 기다린다. 이 기다림은 단계
  판정과 따로 센다 (_hold_slow): WARNING → NORMAL 기다림은 그대로다.
"""

from dataclasses import dataclass, replace
import math
from typing import List, Optional, Sequence

from .collision import front_band

_TIME_EPS = 1e-9   # 시각 뺄셈의 부동소수점 오차 (0.7 − 0.2 = 0.4999…)

LEVEL_NORMAL, LEVEL_WARNING, LEVEL_CRITICAL, LEVEL_ESTOP = 0, 1, 2, 3
REASON_NONE, REASON_OBSTACLE_PROXIMITY, REASON_COLLISION_RISK = 0, 1, 2
REASON_ESTOP_REQUEST, REASON_SENSOR_FAULT = 3, 4
LEVEL_NAMES = {LEVEL_NORMAL: 'NORMAL', LEVEL_WARNING: 'WARNING', LEVEL_CRITICAL: 'CRITICAL',
               LEVEL_ESTOP: 'ESTOP'}
# 같은 단계에서 원인이 여럿이면 앞쪽을 보고한다 (센서 고장은 detail에 함께 적는다)
_REASON_ORDER = [REASON_ESTOP_REQUEST, REASON_OBSTACLE_PROXIMITY, REASON_COLLISION_RISK,
                 REASON_SENSOR_FAULT]


@dataclass(frozen=True)
class SafetyConfig:
    # 원 명세 긴급정지 거리 [m]. 진행 방향 차체 앞 띠 (collision.path_hazard front_margin)이자,
    # 진행 방향이 아닌 점의 WARNING 거리
    critical_distance: float = 0.3
    # 속도별 앞 띠 (설계 원칙: 모든 층이 같은 기준값에서 계산). 켜면 진행 경로 앞 띠가 critical_distance 대신
    # d(v) = |v|·t + v²/(2a) + s, 최소 minimum (collision.front_band). 끄면(물류센터 기본) 지금처럼 0.3 m 고정
    front_band_enabled: bool = False
    front_band_reaction_time: float = 0.3   # t [s] = 반응 0.2 + 명령 지연 0.1
    front_band_decel: float = 1.0           # a [m/s²]
    front_band_stop_margin: float = 0.05    # s [m] 멈춘 뒤 남길 안전선
    front_band_minimum: float = 0.05        # [m]
    # 진행 경로로 멈춰 있는 동안 띠에 더하는 여유 [m] (풀릴 때만 넓은 띠, 걸릴 때는 d(v) 그대로).
    # 띠가 명령 속도에 따라 움직여 경계에서 정지·해제가 반복될 수 있다: LiDAR 빔 잡음 σ 0.03 m(sensors.yaml)로 가까운 점이
    # 프레임마다 ±0.03 m 흔들리고, MPPI 명령이 ±0.05 m/s 흔들리면 d(v)가 약 ±0.02 m 움직인다. 0.03 m면 풀린 뒤 다시
    # 걸리려면 점이 빔 잡음 1σ 넘게 다가와야 한다. 저속(0.05 m/s)에서 띠 0.066 → 0.096 m라 카운터 0.25 m 앞 픽업 자리는 그대로 연다.
    # 멀어지는 명령(후진)은 띠와 상관없이 바로 풀린다 (path_hazard는 가까워지는 점만 본다)
    front_band_hysteresis: float = 0.03
    # TTC 임계 [s]. CRITICAL: 0.6 m/s에서 반응 0.2 s + 1.0 m/s² 정지 0.6 s ≈ 0.8 s에 여유.
    # WARNING: 최고속 2.0 m/s에서 0.6까지 줄이는 반응 0.2 s + 1.4 s ≈ 1.6 s에 여유.
    # 3 s 미만은 DWA 회피 모드가 먼저 맡는다 (명세서 8장 TTC 역할 분담)
    ttc_critical: float = 1.0
    ttc_warning: float = 2.0
    # 움직이는 트랙(사람·지게차)이 차체에서 이 거리 [m] 안이면 미리 저속
    dynamic_warning_distance: float = 1.5
    # TTC 규칙은 추정 속력이 이 값 [m/s] 이상인 동적 트랙에만 건다 (0이면 동적이면 다). 동적 표시는 '움직인 적 있음'이라
    # 멈춰 선 사람이나 가짜 동적 물체에도 남는데, TTC는 로봇 자기 속도로도 줄어든다: 거의 멈춘(0.0~0.04 m/s) 가짜 동적
    # 테이블에 다가가기만 해도 TTC 0.2 s 정지가 10번 났다 (식당 녹화 11/17). 멈춘 물체는 진행 경로 판정이 지킨다.
    # 바깥 경고 원(dynamic_warning_distance)과 안쪽 근접 저속(dynamic_slow_distance)은 속력과 상관없이 그대로다.
    # 바깥 원은 '곧 다시 움직일 수 있는' 멈춘 사람 옆을 미리 늦게 지나가게 하는 유일한 규칙이다: 원까지 속력 조건을 걸면
    # 걸어와서 선 사람이 다시 걸을 때 TTC가 걸리는 시각(약 0.4 s)은 같은데 로봇이 0.8 m/s 그대로라 제동 거리가 0.18 m
    # 길어져, 경로로 들어오는 사람과의 최소 간격이 줄었다 (모의 시험 test_start_walking, #361 리뷰)
    moving_min_speed: float = 0.0
    # WARNING의 speed_limit [m/s] (#70: 반응 0.2 s + 1.0 m/s²로 0.3 m 안에 서는 최대 속도)
    warning_speed_limit: float = 0.6
    # 움직이는 트랙이 차체에서 이 거리 [m] 안이면 방향과 상관없이 dynamic_slow_speed_limit [m/s]까지 (0이면 끔).
    # 0.15: 바로 옆 사람이 돌아서도 추적 속도가 따라오는 0.5 s + 반응 0.2 s + 1.0 m/s² 정지 동안
    # 로봇이 0.15×0.7 + 0.15²/2 ≈ 0.12 m만 간다 (0.6 m/s면 0.6 m)
    dynamic_slow_distance: float = 0.5
    dynamic_slow_speed_limit: float = 0.15
    # 근접 저속에서 '차체 뒤 끝보다 뒤에 있고 로봇보다 뒤쪽으로 움직이는' 트랙은 뺀다 (ObstacleInfo.receding_behind).
    # 마주 오던 사람을 비켜 지나친 뒤 그 사람이 0.5 m 안에 남아 있는 동안 0.15 m/s에 묶여 처음 경로로 늦게
    # 돌아왔다(정면 접근 시험 11/4, 원 명세 '복귀 5초'). 앞으로 가는 로봇과 멀어지는 뒤쪽 물체는 부딪치지 않는다.
    # 옆·앞에서 돌아서는 사람(근접 저속을 넣은 이유, 11/2 I17)은 그대로 저속이다
    dynamic_slow_skip_receding_behind: bool = False
    # 아직 동적으로 확정되지 않은 트랙도 추정 속력이 이 값 [m/s] 이상이면 근접 저속을 건다 (0이면 끔, TTC 정지는 동적만).
    # 돌아선 작업자가 새 트랙으로 잡혀 1.2 m/s로 오는데 0.6 s 동안 정적이라 저속이 안 걸려 옆구리에 닿았다
    # (정면 접근 작업 중 I17 가로지르기 로컬 시드 1004, 11/4)
    dynamic_slow_unconfirmed_speed: float = 0.0
    # 그중 사람 크기·속력만: 반경이 이보다 크거나(벽·랙 조각, 0.28~0.78 m) 이보다 빠르면(가짜 동적 1.6~3.5 m/s, 1-2-1)
    # 뺀다. 로봇이 움직이면 옆 벽 조각이 1.5~2.5 m/s로 보여 저속이 3.5 s 걸렸다(정면 접근 시험 11/4)
    dynamic_slow_unconfirmed_max_radius: float = 0.35
    dynamic_slow_unconfirmed_max_speed: float = 1.8
    # 단계를 내릴 때 조건이 풀린 채 유지돼야 하는 시간 [s]
    release_hold_s: float = 0.5
    # 센서 끊김 판정 [s]. 스캔(10 Hz)이 끊기면 정지, 추적·odom이 끊기면 저속
    scan_timeout_s: float = 0.5
    tracks_timeout_s: float = 1.0
    odom_timeout_s: float = 1.0
    # 추적이 끊겼을 때(또는 장애물 TF 실패) WARNING 상한 [m/s]. 0이면 warning_speed_limit (옛 동작).
    # 사람 위치를 모르면 사람 옆 상한(dynamic_slow_speed_limit)이 사라진다 → 식당은 0.3 (12/3 v3 안전 검토)
    tracks_fault_speed_limit: float = 0.0

    def __post_init__(self):
        for name in ('critical_distance', 'ttc_critical', 'ttc_warning',
                     'dynamic_warning_distance', 'warning_speed_limit', 'dynamic_slow_speed_limit',
                     'scan_timeout_s', 'tracks_timeout_s', 'odom_timeout_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name}는 양수여야 한다: {value}')
        for name in ('release_hold_s', 'dynamic_slow_distance', 'dynamic_slow_unconfirmed_speed',
                     'moving_min_speed'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'{name}는 0 이상이어야 한다: {value}')
        if not (math.isfinite(self.front_band_decel) and self.front_band_decel > 0.0):
            raise ValueError(f'front_band_decel은 양수여야 한다: {self.front_band_decel}')
        for name in ('front_band_reaction_time', 'front_band_stop_margin', 'front_band_minimum',
                     'front_band_hysteresis'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'{name}는 0 이상이어야 한다: {value}')
        if self.ttc_critical > self.ttc_warning:
            raise ValueError('ttc_critical은 ttc_warning 이하여야 한다')
        if self.dynamic_slow_distance > self.dynamic_warning_distance:
            raise ValueError('dynamic_slow_distance는 dynamic_warning_distance 이하여야 한다')
        if self.dynamic_slow_speed_limit > self.warning_speed_limit:
            raise ValueError('dynamic_slow_speed_limit은 warning_speed_limit 이하여야 한다')
        if not (math.isfinite(self.tracks_fault_speed_limit)
                and 0.0 <= self.tracks_fault_speed_limit <= self.warning_speed_limit):
            raise ValueError(f'tracks_fault_speed_limit은 0 이상 warning_speed_limit 이하여야 한다: '
                             f'{self.tracks_fault_speed_limit}')

    def front_margin(self, linear_x: float, path_stopped: bool = False) -> float:
        """진행 경로 앞 띠 [m] (collision.path_hazard front_margin).

        끄면 critical_distance 고정. 켜면 d(v), 진행 경로로 멈춰 있으면(path_stopped) front_band_hysteresis를 더한다.
        """
        if not self.front_band_enabled:
            return self.critical_distance
        band = front_band(linear_x, self.front_band_reaction_time, self.front_band_decel,
                          self.front_band_stop_margin, self.front_band_minimum)
        return band + (self.front_band_hysteresis if path_stopped else 0.0)


@dataclass(frozen=True)
class ObstacleInfo:
    """추적 장애물 하나의 안전 판정 입력."""
    track_id: int
    clearance: float      # 차체에서 장애물 표면까지 [m] (장애물 반경을 뺀 값)
    ttc: float            # [s], 충돌 경로가 아니면 inf
    is_dynamic: bool
    # 차체 뒤 끝보다 뒤에 있고 로봇에 대한 상대 속도가 뒤쪽(멀어짐)이다 (safety_node.obstacle_infos)
    receding_behind: bool = False
    # 추정 속력 [m/s] (동적 확정 전 트랙의 근접 저속, dynamic_slow_unconfirmed_speed)
    speed: float = 0.0
    radius: float = 0.0   # 트랙 반경 [m] (동적 확정 전 트랙의 근접 저속)


@dataclass(frozen=True)
class SafetyState:
    level: int
    reason: int
    speed_limit: float
    detail: str
    related_track_id: int          # 장애물과 무관하면 -1
    min_obstacle_distance: float   # 차체에서 가장 가까운 장애물까지 [m], 없으면 inf

    @property
    def level_name(self) -> str:
        return LEVEL_NAMES[self.level]


@dataclass(frozen=True)
class _Cause:
    level: int
    reason: int
    detail: str
    track_id: int = -1
    speed_limit: Optional[float] = None   # None이면 단계 기본값 (SafetyMonitor.speed_limit_for)


def _stale(age: Optional[float], timeout: float) -> bool:
    """한 번도 못 받았거나(None) timeout보다 오래됐는지."""
    return age is None or age > timeout


class SafetyMonitor:

    def __init__(self, config: SafetyConfig = SafetyConfig()):
        self.config = config
        self._estop = False
        self._state: Optional[SafetyState] = None
        self._below_since: Optional[float] = None
        # 근접 저속(dynamic_slow_distance) 유지: 걸려 있거나 풀린 지 release_hold_s가 안 됐는지, 풀린 시각
        self._slow_held = False
        self._slow_clear_since: Optional[float] = None

    @property
    def estop(self) -> bool:
        return self._estop

    @property
    def path_stopped(self) -> bool:
        """지금 진행 경로 정지(CRITICAL·장애물 근접) 중인지 (속도별 띠 hysteresis 입력)."""
        return self._state is not None and (self._state.level, self._state.reason) == (
            LEVEL_CRITICAL, REASON_OBSTACLE_PROXIMITY)

    def set_estop(self, active: bool) -> None:
        """E-Stop 걸기·해제. 해제 요청이 올 때까지 ESTOP을 유지한다."""
        self._estop = bool(active)

    def speed_limit_for(self, level: int) -> float:
        if level == LEVEL_NORMAL:
            return math.inf
        if level == LEVEL_WARNING:
            return self.config.warning_speed_limit
        return 0.0

    def update(self, now: float, scan_min_clearance: Optional[float],
               obstacles: Sequence[ObstacleInfo], scan_age: Optional[float],
               tracks_age: Optional[float], odom_age: Optional[float],
               path_clearance: Optional[float] = None) -> SafetyState:
        """now [s]의 입력으로 안전 단계를 정한다.

        scan_min_clearance: 차체에서 가장 가까운 LiDAR 점까지 [m] (점이 없으면 None 또는 inf).
        path_clearance: 지금 명령의 진행 경로에 걸린 점까지 거리 [m] (collision.path_hazard), 없으면 None.
        *_age: 마지막 메시지 뒤 지난 시간 [s], 한 번도 못 받았으면 None.
        """
        c = self.config
        causes: List[_Cause] = []
        faults = []
        if self._estop:
            causes.append(_Cause(LEVEL_ESTOP, REASON_ESTOP_REQUEST, 'E-Stop 요청'))
        if _stale(scan_age, c.scan_timeout_s):
            faults.append('scan 끊김')
            causes.append(_Cause(LEVEL_CRITICAL, REASON_SENSOR_FAULT, 'scan 끊김'))
        elif path_clearance is not None:
            causes.append(_Cause(LEVEL_CRITICAL, REASON_OBSTACLE_PROXIMITY,
                                 f'진행 경로에 장애물 {path_clearance:.2f} m'))
        elif scan_min_clearance is not None and scan_min_clearance <= c.critical_distance:
            causes.append(_Cause(LEVEL_WARNING, REASON_OBSTACLE_PROXIMITY,
                                 f'근접 {scan_min_clearance:.2f} m (진행 경로 밖)'))
        for name, age, timeout in (('추적', tracks_age, c.tracks_timeout_s),
                                   ('odom', odom_age, c.odom_timeout_s)):
            if _stale(age, timeout):
                faults.append(f'{name} 끊김')
                limit = (c.tracks_fault_speed_limit
                         if name == '추적' and c.tracks_fault_speed_limit > 0.0 else None)
                causes.append(_Cause(LEVEL_WARNING, REASON_SENSOR_FAULT, f'{name} 끊김', speed_limit=limit))
        for obs in obstacles:
            if not obs.is_dynamic:
                # 동적 확정 전이어도 빠르게 움직이면 바로 옆에서는 저속 (TTC·1.5 m 경고는 동적만)
                if (c.dynamic_slow_unconfirmed_speed > 0.0 and c.dynamic_slow_distance > 0.0
                        and c.dynamic_slow_unconfirmed_speed <= obs.speed
                        <= c.dynamic_slow_unconfirmed_max_speed
                        and obs.radius <= c.dynamic_slow_unconfirmed_max_radius
                        and obs.clearance <= c.dynamic_slow_distance):
                    causes.append(_Cause(LEVEL_WARNING, REASON_OBSTACLE_PROXIMITY,
                                         f'움직이는 물체(확정 전) {obs.clearance:.2f} m, 저속 '
                                         f'{c.dynamic_slow_speed_limit:.2f} m/s (track {obs.track_id})',
                                         obs.track_id, c.dynamic_slow_speed_limit))
                continue
            # 지금 움직이는가 (moving_min_speed). 멈춘 동적 트랙은 TTC만 빼고 바깥 원·안쪽 근접 저속은 건다
            moving = obs.speed >= c.moving_min_speed
            if moving and obs.ttc <= c.ttc_critical:
                causes.append(_Cause(LEVEL_CRITICAL, REASON_COLLISION_RISK,
                                     f'TTC {obs.ttc:.1f} s (track {obs.track_id})', obs.track_id))
            elif moving and obs.ttc <= c.ttc_warning:
                causes.append(_Cause(LEVEL_WARNING, REASON_COLLISION_RISK,
                                     f'TTC {obs.ttc:.1f} s (track {obs.track_id})', obs.track_id))
            slow = c.dynamic_slow_distance > 0.0 and obs.clearance <= c.dynamic_slow_distance
            if slow and c.dynamic_slow_skip_receding_behind and obs.receding_behind:
                slow = False
            if slow:
                causes.append(_Cause(LEVEL_WARNING, REASON_OBSTACLE_PROXIMITY,
                                     f'움직이는 장애물 {obs.clearance:.2f} m, 저속 '
                                     f'{c.dynamic_slow_speed_limit:.2f} m/s (track {obs.track_id})',
                                     obs.track_id, c.dynamic_slow_speed_limit))
            elif obs.clearance <= c.dynamic_warning_distance:
                causes.append(_Cause(LEVEL_WARNING, REASON_OBSTACLE_PROXIMITY,
                                     f'움직이는 장애물 {obs.clearance:.2f} m (track {obs.track_id})',
                                     obs.track_id))

        distances = [d for d in [scan_min_clearance] + [o.clearance for o in obstacles]
                     if d is not None and math.isfinite(d)]
        min_distance = max(0.0, min(distances)) if distances else math.inf
        raw = self._pick(causes, faults, min_distance)
        state = self._apply_hysteresis(now, raw)
        return self._hold_slow(now, state, any(cause.speed_limit is not None for cause in causes))

    def _hold_slow(self, now: float, state: SafetyState, slow_now: bool) -> SafetyState:
        """근접 저속은 풀린 뒤에도 release_hold_s 동안 WARNING 상한을 dynamic_slow_speed_limit으로 둔다.

        단계 판정(_apply_hysteresis)과 따로 둔다: 같은 WARNING 안에서 0.15 ↔ 0.6이 깜빡이지 않게 하되,
        WARNING → NORMAL로 내려가는 기다림은 그대로 둔다.
        """
        c = self.config
        if slow_now:
            self._slow_held, self._slow_clear_since = True, None
        elif self._slow_held:
            if self._slow_clear_since is None:
                self._slow_clear_since = now
            if now - self._slow_clear_since >= c.release_hold_s - _TIME_EPS:
                self._slow_held, self._slow_clear_since = False, None
        if (not slow_now and self._slow_held and state.level == LEVEL_WARNING
                and state.speed_limit > c.dynamic_slow_speed_limit):
            state = replace(state, speed_limit=c.dynamic_slow_speed_limit,
                            detail=state.detail + ' (근접 저속 유지)')
            self._state = state
        return state

    def _pick(self, causes: List[_Cause], faults: List[str], min_distance: float) -> SafetyState:
        if not causes:
            return SafetyState(LEVEL_NORMAL, REASON_NONE, math.inf, '', -1, min_distance)
        top = max(cause.level for cause in causes)

        def limit(cause):
            return self.speed_limit_for(top) if cause.speed_limit is None else cause.speed_limit

        # 같은 원인 종류끼리는 속도를 더 낮추는 쪽을 보고한다 (detail이 speed_limit을 설명하게)
        best = min((cause for cause in causes if cause.level == top),
                   key=lambda cause: (_REASON_ORDER.index(cause.reason), limit(cause)))
        detail = best.detail
        if faults and best.reason != REASON_SENSOR_FAULT:
            detail += ' / 센서: ' + ', '.join(faults)   # SafetyStatus.msg: 센서 고장은 detail에 함께
        speed_limit = min(limit(cause) for cause in causes if cause.level == top)
        return SafetyState(top, best.reason, speed_limit, detail, best.track_id, min_distance)

    def _apply_hysteresis(self, now: float, raw: SafetyState) -> SafetyState:
        current = self._state
        path_stop = current is not None and (current.level, current.reason) == (
            LEVEL_CRITICAL, REASON_OBSTACLE_PROXIMITY)
        if (current is None or raw.level >= current.level or raw.level == LEVEL_ESTOP
                or path_stop):
            self._state, self._below_since = raw, None
            return raw
        # 내려가는 중: 조건이 release_hold_s 동안 계속 풀려 있어야 내린다
        if self._below_since is None:
            self._below_since = now
        if now - self._below_since >= self.config.release_hold_s - _TIME_EPS:
            self._state, self._below_since = raw, None
            return raw
        held = SafetyState(current.level, current.reason, current.speed_limit, current.detail,
                           current.related_track_id, raw.min_obstacle_distance)
        self._state = held
        return held
