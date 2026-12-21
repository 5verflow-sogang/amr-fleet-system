"""정지 이유 판정 (ROS 비의존). escape_node가 매 주기 부르고, 결과를 stop_reason 토픽(amr_msgs/StopReason)으로 낸다.

왜 필요한가: "막힘"의 정의가 넷이었다 (진행 감시 사다리의 정상 대기, 관제 갇힘 stall_s, 장면 판정 "못 움직인 최장",
4시간 지표). 손님 무리 앞에서 기다린 로봇과 의자에 낀 로봇을 가를 수 없었고, 사다리는 서 있는 손님을 대기로 안 봤다
(안전 노드 _pick은 정적 점을 먼저 골라 트랙이 안 붙는다). 그래서 로봇마다 "지금 왜 서 있나"를 여기서 한 번만 정하고
사다리·관제·측정이 모두 이 값을 쓴다 (최종설계_로직_1203 U8).

규칙 (위에서부터 먼저 맞는 것. 같은 단계에서 여럿이면 트랙이 있는 쪽):
  1 ESTOP / SENSOR   안전 노드 E-Stop·E-Stop 요청·관제 E-Stop 모드 / 센서 고장·안전 상태 끊김
  2 LOCALIZATION     kidnap_recovery/state가 tracking이 아님 (위치 건강 나쁨)
  3 WAIT_ZONE        구역 클라이언트가 관제에 세워짐 (허가 대기·후진·대치 양보·막힘·실패)
  -- 여기까지는 움직여도 그 이유다 (구역 후진은 움직이는 대기). 아래는 몸이 움직이면(사다리·탈출이 낸 움직임은 빼고) MOVING
  4 WAIT_ROBOT       경로 앞 peer_ahead(2.0 m) 안 구간에서 중심이 peer_radius(0.7 m) 안인 다른 로봇
  5 WAIT_GUEST       경로 앞 guest_ahead(2.0 m) 안, 경로에서 몸 반폭 + guest_margin(0.45) 안인 사람 트랙 (서 있든
                     움직이든), 또는 안전 노드가 트랙 때문에 감속·정지 중 (TTC·움직이는 물체 근접)
  6 SAFETY_STOP      사람·로봇 없이 안전 노드가 세움 (CRITICAL, 트랙 없음 = 정적: 바깥 층 버그 신호)
  7 RECOVERING       사다리 단계 (멈춤 3 s 넘음·풀기·지우기) 또는 탈출 움직임
  8 BLOCKED          사다리가 목표를 취소해 관제에 넘김 (새 목표가 오거나 blocked_hold_s까지)
  9 DOCKING / MOVING / CHARGING / IDLE
4~6은 목표(또는 도킹)가 있을 때만 본다 (일 없이 서 있는 로봇은 무엇을 기다리는 것이 아니다).

사람 트랙 고르기는 사람 층(amr_nav2_plugins PeopleLayer)과 같은 규칙이다: 클래스가 비었거나 unknown·person, 반경
max_guest_radius(0.40 m) 이하, 다른 로봇 중심 peer_exclusion(0.4 m) 안이 아님(LiDAR가 본 다른 로봇 몸), person이 아니면 정적 지도
점유 칸 static_match(0.15 m) 안이 아님(의자·테이블 다리). 띠 0.45 = 사람 층 벽(손님 몸 0.25 + 추적 오차 0.10) + MPPI 키운 몸 여유 0.10 = 사람 층 때문에 로봇이 막히는 거리.

사다리는 wait_reason()(1~5, 움직임과 상관없음)이 대기 이유를 주면 시계를 최대 wait_cap_s(30 s) 멈춘다.
"""

from dataclasses import dataclass, field
import math
from typing import Optional, Sequence, Tuple

import numpy as np

# amr_msgs/StopReason 상수 (ROS 없이 쓰려고 문자열로, test_stop_reason이 메시지 정의와 같은지 본다)
ESTOP, SENSOR, LOCALIZATION = 'ESTOP', 'SENSOR', 'LOCALIZATION'
WAIT_ZONE, WAIT_ROBOT, WAIT_GUEST = 'WAIT_ZONE', 'WAIT_ROBOT', 'WAIT_GUEST'
SAFETY_STOP, RECOVERING, BLOCKED = 'SAFETY_STOP', 'RECOVERING', 'BLOCKED'
MOVING, DOCKING, CHARGING, IDLE = 'MOVING', 'DOCKING', 'CHARGING', 'IDLE'
REASONS = (ESTOP, SENSOR, LOCALIZATION, WAIT_ZONE, WAIT_ROBOT, WAIT_GUEST, SAFETY_STOP, RECOVERING, BLOCKED,
           MOVING, DOCKING, CHARGING, IDLE)
WAIT_REASONS = (WAIT_ZONE, WAIT_ROBOT, WAIT_GUEST)
# 갇힘(K1)으로 세는 이유
STUCK_REASONS = (RECOVERING, BLOCKED)
# 사다리 시계를 멈추는 이유: 대기 + 사다리 몫이 아닌 정지 (E-Stop·센서·위치 잃음 중에는 풀기 움직임을 내지 않는다)
LADDER_HOLD_REASONS = (ESTOP, SENSOR, LOCALIZATION) + WAIT_REASONS

# amr_msgs/SafetyStatus 값 (test_stop_reason이 메시지 정의와 같은지 본다)
SAFETY_LEVEL_WARNING, SAFETY_LEVEL_CRITICAL, SAFETY_LEVEL_ESTOP = 1, 2, 3
SAFETY_REASON_COLLISION_RISK, SAFETY_REASON_ESTOP_REQUEST, SAFETY_REASON_SENSOR_FAULT = 2, 3, 4
# amr_msgs/RobotState 값
ROBOT_MODE_CHARGING, ROBOT_MODE_ESTOP = 2, 4

# 구역 클라이언트 상태 중 관제가 세워 둔 것 (amr_zone_client core._STATE_PRIORITY): 허가 대기·후진·대치 양보(backing)·막힘·실패
ZONE_WAIT_STATES = ('waiting', 'backing', 'blocked', 'failed')
# 위치 건강 좋음 (kidnap_recovery/state)
LOCALIZATION_OK = 'tracking'
# 사람으로 볼 수 있는 트랙 클래스 (사람 층과 같다: 카메라가 다른 클래스로 붙인 트랙은 사람이 아니다)
GUEST_CLASSES = ('', 'unknown', 'person')

# 사다리 단계 → RECOVERING detail
STAGE_NAMES = {'stall': '멈춤', 'unlock': '풀기', 'clear': '지우기'}


@dataclass(frozen=True)
class StopReasonParams:
    body_half_length: float = 0.565 / 2   # 몸 [m] (escape_node가 안전 노드와 같은 robot_length·robot_width로 덮는다)
    body_half_width: float = 0.537 / 2
    peer_ahead: float = 2.0         # 경로 앞 이 안 구간에서 [m]
    peer_radius: float = 0.7        # 다른 로봇 중심이 이 안 [m] (몸 반폭 0.27 × 2 + 여유: 상대 몸이 내 경로 띠에 걸친다)
    guest_ahead: float = 2.0        # 경로 앞 이 안 구간에서 [m]
    guest_margin: float = 0.45      # 띠 반폭 = 몸 반폭 + 이 값 [m] (사람 층 벽 0.35 + MPPI 키운 몸 여유 0.10 = 막히는 거리)
    max_guest_radius: float = 0.40  # 이보다 큰 트랙은 사람이 아니다 [m] (사람 층과 같다)
    peer_exclusion: float = 0.4     # 다른 로봇 중심 이 안의 트랙은 그 로봇 몸 [m] (사람 층과 같다)
    static_match: float = 0.15      # person이 아닌 트랙이 정적 지도 점유 칸 이 안이면 가구 [m] (사람 층과 같다)
    moving_speed: float = 0.05      # 몸이 이보다 빠르면 움직이는 중 [m/s]
    moving_turn: float = 0.15       # 또는 이보다 빨리 돌면 [rad/s]
    blocked_hold_s: float = 15.0    # 넘기기 뒤 새 목표가 안 와도 이만큼 BLOCKED [s] (관제가 다시 맡기는 시간)

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'{name}는 0 이상이어야 한다: {value}')
        if self.body_half_width <= 0.0 or self.peer_ahead <= 0.0 or self.guest_ahead <= 0.0:
            raise ValueError('몸 반폭·peer_ahead·guest_ahead는 양수여야 한다')

    @property
    def guest_band(self) -> float:
        return self.body_half_width + self.guest_margin


@dataclass(frozen=True)
class GuestTrack:
    """사람 후보 트랙 (map 좌표)."""
    track_id: int
    x: float
    y: float
    radius: float = 0.25
    class_name: str = ''


class StaticMap:
    """정적 지도 점유 칸 찾기 (OccupancyGrid 값 그대로, 원점 회전 없음)."""

    def __init__(self, data, width: int, height: int, resolution: float, origin: Tuple[float, float],
                 occupied: int = 65):
        grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.occupied = grid >= occupied
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))

    def near(self, x: float, y: float, radius: float) -> bool:
        """(x, y) 둘레 radius 안에 점유 칸 중심이 있나."""
        r = self.resolution
        h, w = self.occupied.shape
        c0 = int(math.floor((x - radius - self.origin[0]) / r))
        c1 = int(math.floor((x + radius - self.origin[0]) / r))
        r0 = int(math.floor((y - radius - self.origin[1]) / r))
        r1 = int(math.floor((y + radius - self.origin[1]) / r))
        c0, r0, c1, r1 = max(c0, 0), max(r0, 0), min(c1, w - 1), min(r1, h - 1)
        if c0 > c1 or r0 > r1:
            return False
        rows, cols = np.nonzero(self.occupied[r0:r1 + 1, c0:c1 + 1])
        if rows.size == 0:
            return False
        cx = self.origin[0] + (cols + c0 + 0.5) * r
        cy = self.origin[1] + (rows + r0 + 0.5) * r
        return bool(np.min(np.hypot(cx - x, cy - y)) <= radius + 1e-9)


# ---------------------------------------------------------------------- 경로 앞 구간
def path_front(path_xy, robot_xy: Optional[Tuple[float, float]], ahead: float) -> np.ndarray:
    """경로 중 로봇에서 가장 가까운 점부터 ahead [m]까지 (끝은 잘라 맞춘다). 로봇 자리를 모르면 경로 시작부터.
    1 Hz 재계획 경로는 최대 몇 초 전 것이라 시작 점이 로봇 자리가 아닐 수 있다."""
    p = np.asarray(path_xy, dtype=float).reshape(-1, 2)
    if p.shape[0] == 0:
        return p
    if robot_xy is not None and p.shape[0] > 1:
        k = int(np.argmin(np.hypot(p[:, 0] - robot_xy[0], p[:, 1] - robot_xy[1])))
        p = p[k:]
    if p.shape[0] < 2:
        return p
    seg = np.hypot(*np.diff(p, axis=0).T)
    cum = np.concatenate(([0.0], np.cumsum(seg)))
    n = int(np.searchsorted(cum, ahead, side='right'))
    if n >= p.shape[0]:
        return p
    u = (ahead - cum[n - 1]) / max(seg[n - 1], 1e-12)
    end = p[n - 1] + u * (p[n] - p[n - 1])
    return np.vstack((p[:n], end))


def along_path(front: np.ndarray, x: float, y: float) -> Tuple[float, float, float]:
    """점 (x, y)에서 꺾은선 front까지 (옆 거리, 그 자리까지 경로 거리, 첫 구간 연장선 위 앞뒤 위치).
    세 번째 값이 음수면 점이 경로 시작(로봇)보다 뒤에 있다."""
    if front.shape[0] == 1:
        d = math.hypot(x - front[0, 0], y - front[0, 1])
        return d, 0.0, 0.0
    a, d = front[:-1], np.diff(front, axis=0)
    dd = np.maximum(np.sum(d * d, axis=1), 1e-12)
    rel = np.array([x, y]) - a
    u_raw = np.sum(rel * d, axis=1) / dd
    u = np.clip(u_raw, 0.0, 1.0)
    gap = rel - u[:, None] * d
    dist = np.hypot(gap[:, 0], gap[:, 1])
    k = int(np.argmin(dist))
    seg = np.sqrt(dd)
    cum = np.concatenate(([0.0], np.cumsum(seg)))
    return float(dist[k]), float(cum[k] + u[k] * seg[k]), float(u_raw[0] * seg[0])


def peer_on_path(path_xy, peers: Sequence[Tuple[str, float, float]], robot_xy=None,
                 ahead: float = 2.0, radius: float = 0.7) -> Optional[Tuple[str, float]]:
    """경로 앞 ahead [m] 안 구간에서 중심이 radius [m] 안인 다른 로봇 중 경로로 가장 가까운 것 (이름, 경로 거리) 또는 None.
    그런 로봇과 마주 선 것은 관제 대치 양보(standoff) 몫이라 사다리가 끼어들지 않는다."""
    front = path_front(path_xy, robot_xy, ahead)
    if front.shape[0] == 0:
        return None
    best = None
    for rid, px, py in peers:
        if not (math.isfinite(px) and math.isfinite(py)):
            continue
        side, s, _ = along_path(front, px, py)
        if side <= radius + 1e-9 and (best is None or s < best[1]):
            best = (rid, s)
    return best


def is_guest(track: GuestTrack, peers_xy: Sequence[Tuple[float, float]], p: StopReasonParams,
             static: Optional[StaticMap] = None) -> bool:
    """사람 층과 같은 규칙으로 이 트랙을 사람으로 보나."""
    if not (math.isfinite(track.x) and math.isfinite(track.y)):
        return False
    cls = track.class_name or ''
    if cls not in GUEST_CLASSES or track.radius > p.max_guest_radius:
        return False
    if any(math.hypot(track.x - px, track.y - py) <= p.peer_exclusion for px, py in peers_xy):
        return False
    if cls != 'person' and static is not None and static.near(track.x, track.y, p.static_match):
        return False
    return True


def safety_track_peer(track_id: int, tracks: Sequence[GuestTrack], peers: Sequence[Tuple[str, float, float]],
                      p: StopReasonParams) -> Optional[str]:
    """안전 노드 원인 트랙(track_id)이 다른 로봇 중심 peer_exclusion 안이면 가장 가까운 그 로봇 이름 (is_guest와 같은 규칙).
    트랙을 못 찾거나 로봇이 없으면 None (사람으로 본다 - 모를 때는 사람 쪽이 안전하다)."""
    if track_id < 0:
        return None
    t = next((t for t in tracks if int(t.track_id) == int(track_id)), None)
    if t is None or not (math.isfinite(t.x) and math.isfinite(t.y)):
        return None
    best = None
    for rid, px, py in peers:
        d = math.hypot(t.x - px, t.y - py)
        if d <= p.peer_exclusion and (best is None or d < best[1]):
            best = (rid, d)
    return None if best is None else best[0]


def guest_on_path(path_xy, tracks: Sequence[GuestTrack], p: StopReasonParams, robot_xy=None,
                  peers_xy: Sequence[Tuple[float, float]] = (), static: Optional[StaticMap] = None
                  ) -> Optional[Tuple[GuestTrack, float, float]]:
    """경로 앞 guest_ahead 안, 경로에서 몸 반폭 + guest_margin 안인 사람 트랙 중 경로로 가장 가까운 것
    (트랙, 경로 거리, 옆 거리) 또는 None. 앞 끝은 둥글다 (끝점에서 띠 반폭 안도 넣는다: 다른 로봇 0.7 m와 같은 방식).
    몸 뒤(경로 시작보다 몸 반길이 넘게 뒤)는 뺀다."""
    front = path_front(path_xy, robot_xy, p.guest_ahead)
    if front.shape[0] == 0:
        return None
    best = None
    for t in tracks:
        if not is_guest(t, peers_xy, p, static):
            continue
        side, s, lon = along_path(front, t.x, t.y)
        if side > p.guest_band + 1e-9 or (s <= 1e-9 and lon < -p.body_half_length):
            continue
        if best is None or s < best[1]:
            best = (t, s, side)
    return best


# ---------------------------------------------------------------------- 판정
@dataclass(frozen=True)
class StopInput:
    """한 주기 입력. None = 모름(끊김)."""
    safety: Optional[Tuple[int, int, int]] = None      # (level, reason, related_track_id), 끊겼으면 None
    robot_mode: Optional[int] = None                   # 관제가 본 내 RobotState.mode (없으면 None)
    localization: Optional[str] = None                 # kidnap_recovery/state (없거나 오래되면 None = 좋음으로 본다)
    zone: Optional[str] = None                         # zone_client/state (없거나 오래되면 None)
    has_goal: bool = False                             # Nav2 목표 수행 중
    docking: bool = False                              # 도킹 동작 수행 중
    speed: float = 0.0                                 # 몸 선속도 [m/s] (odom)
    turn: float = 0.0                                  # 몸 각속도 [rad/s]
    peer: Optional[Tuple[str, float]] = None           # peer_on_path 결과
    guest: Optional[Tuple[GuestTrack, float, float]] = None   # guest_on_path 결과
    safety_peer: Optional[str] = None                  # 안전 노드 원인 트랙이 다른 로봇 몸이면 그 로봇 (safety_track_peer)
    stage: Optional[str] = None                        # 사다리 단계 (STAGE_NAMES 키) 또는 None
    acting: bool = False                               # 사다리 풀기·탈출이 명령을 내는 중
    handed_off: bool = False                           # 사다리가 넘긴 뒤 (blocked_hold_s 안)


@dataclass(frozen=True)
class Verdict:
    reason: str
    track_id: int = -1
    peer_id: str = ''
    detail: str = ''

    @property
    def key(self) -> Tuple[str, int, str]:
        """바뀌면 바로 내는 기준 (detail은 빼고)."""
        return self.reason, self.track_id, self.peer_id


def _fmt_level(level: int) -> str:
    return {SAFETY_LEVEL_WARNING: '감속', SAFETY_LEVEL_CRITICAL: '정지'}.get(level, str(level))


def wait_reason(obs: StopInput, p: StopReasonParams = StopReasonParams()) -> Optional[Verdict]:
    """규칙 1~5 (움직임과 상관없음). 사다리가 시계를 멈출지 정하는 데 쓴다 (LADDER_HOLD_REASONS)."""
    if obs.safety is None:
        return Verdict(SENSOR, detail='안전 상태 끊김')
    level, reason, track = obs.safety
    if level >= SAFETY_LEVEL_ESTOP or reason == SAFETY_REASON_ESTOP_REQUEST:
        return Verdict(ESTOP, detail='안전 노드 E-Stop')
    if obs.robot_mode == ROBOT_MODE_ESTOP:
        return Verdict(ESTOP, detail='관제 E-Stop 모드')
    if reason == SAFETY_REASON_SENSOR_FAULT:
        return Verdict(SENSOR, detail='센서 고장')
    if obs.localization is not None and obs.localization != LOCALIZATION_OK:
        return Verdict(LOCALIZATION, detail=f'위치 {obs.localization}')
    if obs.zone in ZONE_WAIT_STATES:
        return Verdict(WAIT_ZONE, detail=f'구역 {obs.zone}')
    if not (obs.has_goal or obs.docking):
        return None
    if obs.peer is not None:
        return Verdict(WAIT_ROBOT, peer_id=obs.peer[0], detail=f'경로 앞 {obs.peer[1]:.1f} m')
    # 같은 단계에서는 트랙이 있는 쪽: 경로 띠 안 사람이 먼저, 그다음 안전 노드가 트랙 때문에 감속·정지
    if obs.guest is not None:
        t, s, side = obs.guest
        return Verdict(WAIT_GUEST, track_id=int(t.track_id), detail=f'경로 앞 {s:.1f} m, 옆 {side:.2f} m')
    if track >= 0 and (reason == SAFETY_REASON_COLLISION_RISK or level >= SAFETY_LEVEL_WARNING):
        why = 'TTC' if reason == SAFETY_REASON_COLLISION_RISK else '근접'
        if obs.safety_peer:
            # 안전 노드가 고른 트랙이 다른 로봇 몸(서빙 탑): 사람 대기가 아니라 로봇 대기 - 관제가 대치 양보로 받는다
            # (12/3 B-v3 첫 운용판: 로봇끼리 TTC 정지 5번이 손님 대기로 기록돼 60 s 직원 호출 시계를 돌렸다)
            return Verdict(WAIT_ROBOT, peer_id=obs.safety_peer, detail=f'안전 노드 {why} {_fmt_level(level)}')
        return Verdict(WAIT_GUEST, track_id=int(track), detail=f'안전 노드 {why} {_fmt_level(level)}')
    return None


def decide(obs: StopInput, p: StopReasonParams = StopReasonParams()) -> Verdict:
    """규칙 1~9 (머리말). 같은 입력이면 같은 답 (시각은 호출자가 since로 붙인다)."""
    first = wait_reason(obs, p)
    if first is not None and first.reason not in (WAIT_ROBOT, WAIT_GUEST):
        return first                                   # 1~3: 움직여도 그 이유
    active = obs.has_goal or obs.docking
    moving = abs(obs.speed) >= p.moving_speed or abs(obs.turn) >= p.moving_turn
    if moving and not obs.acting:
        return Verdict(DOCKING if obs.docking else MOVING)
    if first is not None:
        return first                                   # 4·5
    if active and obs.safety is not None and obs.safety[0] >= SAFETY_LEVEL_CRITICAL:
        return Verdict(SAFETY_STOP, detail='정적 장애물 (트랙 없음)')
    if obs.stage is not None:
        return Verdict(RECOVERING, detail=STAGE_NAMES.get(obs.stage, obs.stage))
    if obs.handed_off:
        return Verdict(BLOCKED, detail='사다리 넘기기 (목표 취소)')
    if obs.docking:
        return Verdict(DOCKING)
    if obs.has_goal:
        return Verdict(MOVING, detail='목표 중 잠깐 섬')
    if obs.robot_mode == ROBOT_MODE_CHARGING:
        return Verdict(CHARGING)
    return Verdict(IDLE)


@dataclass
class StopReasonTracker:
    """판정을 since·발행 시점과 묶는다: 바뀌면(이유·트랙·로봇) 바로, 아니면 period마다."""
    period: float = 1.0
    current: Optional[Verdict] = None
    since: float = 0.0
    last_pub: float = -math.inf
    changes: int = field(default=0)

    def update(self, now: float, verdict: Verdict) -> bool:
        """이번에 낼지."""
        changed = self.current is None or verdict.key != self.current.key
        if self.current is None or verdict.reason != self.current.reason:
            self.since = now
        if changed:
            self.changes += 1
        self.current = verdict
        if changed or now - self.last_pub >= self.period - 1e-9:
            self.last_pub = now
            return True
        return False
