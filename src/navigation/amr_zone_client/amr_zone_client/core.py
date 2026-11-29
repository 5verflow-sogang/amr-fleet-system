"""로봇 측 구역 진입 처리 (ZoneRequest/ZoneGrant). ROS 비의존.

진입
- 경로상 구역 경계 trigger_distance_m(3 m) 앞에서 ACCESS 요청. 유효한 허가(GRANTED, lease 안 지남) 전에는
  경계 stop_margin_m 앞에 서도록 decel_mps2로 감속한다. 허가 없이 경계를 넘어도 INSIDE가 되지 않고 상한 0을 유지한다.
- 새 진입마다 request_id +1. 재전송·연장(대기 중·구역 안)은 같은 id. 대기(QUEUED) 중엔 서버가 GRANTED를 줄 때까지 기다린다.
- 구역 밖에서 lease가 지나면 정지선 감속을 다시 건다. 구역 안에서 지나면 멈추지 않고 빠져나가 반납한다(서버도 반납까지 쥔다).
- REJECTED면 진입하지 않고, 경로에 구역이 남아 있으면 retry_period_s 뒤 새 id로 재시도한다.
- 허가를 받고 enter_timeout_s 안에 못 들어가면(입구 앞에서 막힘) 반납하고 retry_period_s 뒤 새 id로 줄 뒤에 다시 선다.
  허가를 쥔 채 서 있으면 기다리는 로봇 전부가 멈춘다 (11/29 5대 블록 집중: 950~1,100 s)
- 사각형 여러 개(areas)로 된 구역은 하나라도 안이면 구역 안이다. 사각형 사이 틈(교차로 등)으로 잠깐 나와도
  경로가 lookahead_m 안에서 같은 구역으로 다시 들어가면 반납하지 않는다.

통로망 묶음 예약 (group이 같은 구역들: 식당 통로 구간·교차점)
- 통로망 밖에서는 경로가 지나갈 group 구역(통로망 입구에서 group 크기만큼 안)을 한꺼번에 요청하고, 하나라도 허가가
  없으면 통로망 입구 정지선에서 선다. 구간을 하나씩 받으며 들어가면 서로 다른 구간의 두 로봇이 상대 구간을 기다리며
  통로 안에서 막힌다 (11/29 5대 블록 집중, 구역 끔: 서가로·중앙북 두 로봇이 각각 530 s).
- 통로망 안에서는 구역마다 자기 경계로 본다. 지나간 구역은 나가는 즉시 반납한다.
- 진입 시간 초과는 묶음이 다 허가된 뒤 통로망 밖에 있는 동안만 센다. 넘으면 묶음 전체를 반납한다.
- 묶음끼리 서로 기다리면(교착) 서버가 한쪽 허가를 회수하고, 그 로봇은 묶음을 다 반납했다가 retry_period_s 뒤 다시 요청한다.

경로 이탈
- 아직 안 들어간 구역(APPROACHING·BLOCKED)이 경로(lookahead_m 안)에서 빠져도, 로봇이 trigger_distance_m(직선) 안이고
  drop_grace_s가 안 지났으면 요청과 정지 상한(직선 거리 기준)을 유지한다. Nav2가 잠깐 낸 우회 경로로 허가 없이
  들어가는 것을 막는다. 그 뒤 반납·IDLE.
- 남은 거리는 로봇과 가장 가까운 경로 점부터 잰다 (geometry.remaining_distance_to_rect).

교착 해소 (REVOKED)
- APPROACHING이면 들어가지 않고 반납, retry_period_s 뒤 재시도(BLOCKED). 응답 전에 이미 경계를 넘었으면 BACKING.
- INSIDE면 BACKING: cmd_vel_nav를 무시하고 backing_speed_mps로 후진, 경계 밖 backing_margin_m에서 서서 반납.
  안전 노드 상한(크기 기준)을 따른다. backing_max_distance_m·backing_timeout_s를 넘으면 FAILED(멈춰서 수동 확인 대기).
- 복구가 끝날 때까지 다른 구역의 대기 요청은 반납하고 새 요청도 안 보낸다.

대치 양보 (zone_id 'standoff:back'·'standoff:forward'의 REVOKED): 구역과 무관하게 그 방향으로 yield_distance_m 움직이고
yield_hold_s 서 있는다. 막히면(yield_blocked·시간 초과) 그 자리에서 서 있기로. 구역 BACKING·FAILED 중엔 무시한다.

속도 상한 = min(구역 상한, SafetyStatus.speed_limit). speed_limit이 낮아질 때는 decel_mps2로 따라간다 (ramp_cap_down).

상태 토픽: idle / approaching / waiting / blocked / inside / backing / failed. waiting은 허가 없이 정지점 근처
(stop_margin_m + waiting_margin_m 안)일 때만. 구역이 여럿이면 failed > backing > blocked > waiting > inside > approaching > idle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple

from .geometry import (
    Point, Rect, combine_caps, distance, distance_to_rects, point_in_rects, ramp_cap_down, ramp_speed,
    remaining_distance_to_rects, speed_cap_for_stop,
)

# amr_msgs/msg/ZoneRequest.TYPE_*
TYPE_ACCESS = 0
TYPE_RELEASE = 1

# amr_msgs/msg/ZoneGrant.GRANT_*
GRANT_GRANTED = 0
GRANT_QUEUED = 1
GRANT_REJECTED = 2
GRANT_REVOKED = 3

# 대치 양보 지시의 zone_id (amr_fleet_manager STANDOFF_ZONE_*)
STANDOFF_ZONE_BACK = 'standoff:back'
STANDOFF_ZONE_FORWARD = 'standoff:forward'


class Phase(Enum):
    IDLE = 'idle'                  # 트리거 거리 밖
    APPROACHING = 'approaching'    # 요청함, 아직 구역 밖
    INSIDE = 'inside'              # 구역 안, 반납 전
    BLOCKED = 'blocked'            # REJECTED·REVOKED(밖). 재시도만
    BACKING = 'backing'            # REVOKED(안). 후진해 나가는 중
    FAILED = 'failed'              # 후진 안전 한도 초과. 멈춰서 수동 확인 대기


@dataclass(frozen=True)
class ZoneConfig:
    zone_id: str
    area: Rect
    extra_areas: Tuple[Rect, ...] = ()     # areas_world의 나머지 사각형
    group: str = ''                        # 같은 통로망 (묶음 예약). 비우면 혼자 다룬다

    @property
    def areas(self) -> Tuple[Rect, ...]:
        return (self.area,) + self.extra_areas


@dataclass(frozen=True)
class OutgoingRequest:
    zone_id: str
    request_id: int
    type: int


@dataclass
class _ZoneState:
    phase: Phase = Phase.IDLE
    request_id: Optional[int] = None
    grant: Optional[int] = None
    lease_expiry: Optional[float] = None
    last_sent: Optional[float] = None
    last_remaining: Optional[float] = None     # 이번 틱 경계까지 남은 거리 (waiting 판정)
    off_path_since: Optional[float] = None     # 경로에서 빠지기 시작한 시각 (drop_grace_s)
    pending_release: bool = False              # REVOKED(밖)·진입 시간 초과 뒤 다음 틱에 보낼 RELEASE
    granted_at: Optional[float] = None         # 밖에서 허가를 받은 시각 (enter_timeout_s)
    # BACKING 진행 상태. on_grant는 위치를 몰라 phase만 바꾸고 첫 틱에 채운다
    backing_start_xy: Optional[Point] = None
    backing_since: Optional[float] = None
    backing_exit_xy: Optional[Point] = None
    backing_speed_effective: float = 0.0
    backing_last_t: Optional[float] = None


@dataclass
class _Yield:
    """대치 양보 진행 상태."""
    direction: float                       # -1 뒤, +1 앞
    yield_to: str
    start_xy: Optional[Point] = None
    since: Optional[float] = None
    stopped_at: Optional[float] = None     # 다 움직였거나 시간 초과로 서기 시작한 시각
    speed_effective: float = 0.0
    last_t: Optional[float] = None


# lookahead_m을 안 주면 trigger_distance_m + 이 여유까지만 경로를 본다
_DEFAULT_LOOKAHEAD_MARGIN_M = 2.0


@dataclass(frozen=True)
class ZoneClientConfig:
    robot_id: str
    zones: Sequence[ZoneConfig] = field(default_factory=list)
    trigger_distance_m: float = 3.0
    stop_margin_m: float = 0.5
    waiting_margin_m: float = 0.15         # 정지점에서 이만큼 안이면 'waiting' (그 전엔 감속 중이라 'approaching')
    decel_mps2: float = 1.0
    resend_period_s: float = 1.0
    retry_period_s: float = 5.0            # REJECTED·REVOKED·진입 시간 초과 뒤 재시도 간격
    enter_timeout_s: float = 30.0          # 허가를 받고 이만큼 못 들어가면 반납. 0이면 끔
    drop_grace_s: float = 3.0              # 경로에서 빠진 구역을 놓기 전 기다리는 시간
    lookahead_m: Optional[float] = None    # 구역 검사 거리. None이면 trigger_distance_m + 2 m
    max_linear_velocity_mps: float = 2.0   # "제한 없음" 기준값 (nav2 max_vel_x와 같게)
    backing_speed_mps: float = 0.15
    backing_margin_m: float = 0.3          # 경계 밖 이만큼에서 서서 반납
    backing_max_distance_m: float = 6.0    # 가장 긴 구역(5 m) + margin. 넘으면 FAILED
    backing_timeout_s: float = 45.0        # 5 m / 0.15 m/s ≈ 33 s + 여유. 넘으면 FAILED
    yield_distance_m: float = 0.6          # 차체 길이만큼 비켜 상대가 지나갈 틈을 낸다
    yield_hold_s: float = 8.0
    yield_timeout_s: float = 10.0          # 이 안에 다 못 가면 그 자리에서 서 있기로


class ZoneClientCore:

    def __init__(self, config: ZoneClientConfig):
        self._config = config
        self._zones: Dict[str, ZoneConfig] = {z.zone_id: z for z in config.zones}
        self._state: Dict[str, _ZoneState] = {z.zone_id: _ZoneState() for z in config.zones}
        self._next_request_id = 1
        self._lookahead_m = (
            config.lookahead_m if config.lookahead_m is not None
            else config.trigger_distance_m + _DEFAULT_LOOKAHEAD_MARGIN_M)
        self._safety_cap_effective: Optional[float] = None
        self._safety_cap_last_t: Optional[float] = None
        self._last_robot_xy: Optional[Point] = None     # on_grant(REVOKED)가 "이미 안인지" 판단에 쓴다
        self._revoked_zone_id: Optional[str] = None     # 복구 중인 구역. 그동안 다른 구역은 건드리지 않는다
        self._yield: Optional[_Yield] = None
        # 통로망 group → 구역 id, group 크기(모든 사각형을 감싸는 상자의 대각선, 묶음 범위·경로 검사 거리)
        self._groups: Dict[str, List[str]] = {}
        for z in config.zones:
            if z.group:
                self._groups.setdefault(z.group, []).append(z.zone_id)
        self._group_extent: Dict[str, float] = {}
        for g, ids in self._groups.items():
            rects = [r for i in ids for r in self._zones[i].areas]
            self._group_extent[g] = math.hypot(max(r[1] for r in rects) - min(r[0] for r in rects),
                                               max(r[3] for r in rects) - min(r[2] for r in rects))

    @property
    def zone_ids(self) -> List[str]:
        return list(self._zones)

    @property
    def lookahead_m(self) -> float:
        return self._lookahead_m

    def phase(self, zone_id: str) -> Phase:
        return self._state[zone_id].phase

    def grant(self, zone_id: str) -> Optional[int]:
        return self._state[zone_id].grant

    def request_id(self, zone_id: str) -> Optional[int]:
        return self._state[zone_id].request_id

    _STATE_PRIORITY = ('failed', 'backing', 'blocked', 'waiting', 'inside', 'approaching', 'idle')

    def _zone_label(self, state: _ZoneState, now: float) -> str:
        if state.phase is Phase.APPROACHING and not self._has_valid_grant(state, now) \
                and state.last_remaining is not None \
                and state.last_remaining <= self._config.stop_margin_m + self._config.waiting_margin_m:
            return 'waiting'
        return state.phase.value

    def state_label(self, now: float) -> str:
        best = 'backing' if self._yield is not None else 'idle'
        for state in self._state.values():
            label = self._zone_label(state, now)
            if self._STATE_PRIORITY.index(label) < self._STATE_PRIORITY.index(best):
                best = label
        return best

    @property
    def yield_direction(self) -> Optional[float]:
        """대치 양보로 움직이는 중이면 방향(-1 뒤, +1 앞). 노드가 스캔으로 그쪽을 확인한다."""
        return None if self._yield is None or self._yield.stopped_at is not None else self._yield.direction

    def update(
        self, now: float, path_xy: Sequence[Point], robot_xy: Point,
        safety_speed_limit_mps: Optional[float] = None, current_speed_mps: Optional[float] = None,
        yield_blocked: bool = False,
    ):
        """한 틱 처리.

        safety_speed_limit_mps: SafetyStatus.speed_limit. 끊겼으면(노드 판단) None, inf도 제한 없음.
        current_speed_mps: 마지막으로 낸 cmd_vel.linear.x. 상한이 낮아질 때 램프 시작점을 여기까지 낮춘다.
        yield_blocked: 대치 양보 방향이 스캔에 막혔으면 True.

        반환: (보낼 요청, 선속도 상한 또는 None, 직접 낼 선속도(BACKING·양보) 또는 None, ERROR 메시지 목록).
        """
        self._last_robot_xy = robot_xy
        if safety_speed_limit_mps is not None and math.isinf(safety_speed_limit_mps):
            safety_speed_limit_mps = None
        # 구역 루프 전에 구한다 (_update_backing이 이번 틱 값을 쓴다)
        dt = 0.0 if self._safety_cap_last_t is None else max(0.0, now - self._safety_cap_last_t)
        safety_cap = ramp_cap_down(
            safety_speed_limit_mps, self._safety_cap_effective, dt, self._config.decel_mps2,
            self._config.max_linear_velocity_mps, current_speed_mps)
        self._safety_cap_effective = safety_cap
        self._safety_cap_last_t = now

        outgoing: List[OutgoingRequest] = []
        revoked_zone = self._revoked_zone_id
        if revoked_zone is not None:
            # 복구 중: 다른 구역의 대기 요청은 한 번 반납하고 IDLE로
            for other_id, other_state in self._state.items():
                if other_id == revoked_zone or other_state.phase is Phase.IDLE:
                    continue
                outgoing.append(OutgoingRequest(other_id, other_state.request_id, TYPE_RELEASE))
                self._state[other_id] = _ZoneState()

        speed_cap: Optional[float] = None
        backing_linear_x: Optional[float] = None
        errors: List[str] = []
        # lookahead_m 밖은 "경로에 없음". 멀리 다시 지나는 곳까지 찾으면 drop_grace_s 카운트가 영영 시작되지 않는다.
        # 통로망 구역은 묶음을 정하려고 group 크기만큼 더 본다
        remaining_of = {
            zone_id: remaining_distance_to_rects(
                path_xy, robot_xy, spec.areas, self._lookahead_m + self._group_extent.get(spec.group, 0.0))
            for zone_id, spec in self._zones.items()}
        views = self._group_views(robot_xy, remaining_of)
        for zone_id, spec in self._zones.items():
            state = self._state[zone_id]
            if revoked_zone is not None and zone_id != revoked_zone and state.phase is Phase.IDLE:
                continue
            remaining = self._effective_remaining(zone_id, spec, remaining_of, views)
            zone_outgoing, zone_cap, zone_backing, zone_errors = self._update_zone(
                zone_id, spec, state, now, remaining, robot_xy, safety_cap)
            outgoing.extend(zone_outgoing)
            errors.extend(zone_errors)
            if zone_cap is not None:
                speed_cap = zone_cap if speed_cap is None else min(speed_cap, zone_cap)
            if zone_backing is not None:
                backing_linear_x = zone_backing

        errors += self._bundle_enter_timeout(now, views)

        if revoked_zone is not None:
            phase = self._state[revoked_zone].phase
            # 통로망 구역은 다시 요청하면(재시도) 풀어서 묶음의 다른 구역도 다시 요청하게 한다
            if phase is Phase.IDLE or (self._zones[revoked_zone].group and phase is Phase.APPROACHING):
                self._revoked_zone_id = None

        if self._yield is not None:
            if backing_linear_x is not None:
                self._yield = None  # 구역 후진이 먼저
            else:
                backing_linear_x = self._update_yield(now, robot_xy, safety_cap, yield_blocked)

        return outgoing, combine_caps(speed_cap, safety_cap), backing_linear_x, errors

    def _group_views(self, robot_xy: Point, remaining_of: Dict[str, Optional[float]]) -> dict:
        """group → (통로망 안인지, 통로망 입구까지 남은 거리(안이면 0, 경로에 없으면 None), 묶음으로 필요한 구역)."""
        views = {}
        for g, ids in self._groups.items():
            inside = any(point_in_rects(robot_xy, self._zones[z].areas) for z in ids)
            hits = [remaining_of[z] for z in ids if remaining_of[z] is not None]
            entry = 0.0 if inside else (min(hits) if hits else None)
            needed = set() if entry is None else {
                z for z in ids if remaining_of[z] is not None and remaining_of[z] <= entry + self._group_extent[g]}
            views[g] = (inside, entry, needed)
        return views

    def _effective_remaining(self, zone_id: str, spec: ZoneConfig, remaining_of: Dict[str, Optional[float]],
                             views: dict) -> Optional[float]:
        """구역 상태 기계에 넘길 남은 거리. 통로망 밖이면 묶음의 모든 구역이 통로망 입구 거리를 쓴다
        (함께 요청하고, 하나라도 허가가 없으면 입구에서 선다). 묶음에 없는 구역은 경로에 없는 것으로 본다."""
        if not spec.group:
            return remaining_of[zone_id]
        inside, entry, needed = views[spec.group]
        if zone_id not in needed:
            return None
        return remaining_of[zone_id] if inside else entry

    def _bundle_enter_timeout(self, now: float, views: dict) -> List[str]:
        """묶음이 다 허가됐는데 통로망 밖에서 enter_timeout_s를 넘기면 묶음 전체를 반납하고 줄 뒤로."""
        errors: List[str] = []
        if self._config.enter_timeout_s <= 0:
            return errors
        for g, (inside, _, needed) in views.items():
            states = [self._state[z] for z in sorted(needed)]
            if inside or not states or not all(
                    st.phase is Phase.APPROACHING and st.granted_at is not None and self._has_valid_grant(st, now)
                    for st in states):
                continue
            waited = now - max(st.granted_at for st in states)
            if waited <= self._config.enter_timeout_s:
                continue
            for st in states:
                st.phase = Phase.BLOCKED
                st.pending_release = True
                st.grant = st.lease_expiry = st.granted_at = None
                st.last_sent = now
            errors.append(f'통로망 {g} 묶음({", ".join(sorted(needed))})을 받고 {waited:.0f} s 동안 못 들어감 - '
                          f'반납하고 {self._config.retry_period_s:g} s 뒤 다시 요청')
        return errors

    def _update_yield(self, now: float, robot_xy: Point, safety_cap: Optional[float],
                      blocked: bool) -> Optional[float]:
        """대치 양보 한 틱. 낼 선속도(뒤면 음수), 끝났으면 None."""
        y = self._yield
        if y.start_xy is None:
            y.start_xy, y.since, y.last_t = robot_xy, now, now
        moved = distance(robot_xy, y.start_xy)
        cfg = self._config
        if y.stopped_at is None and (blocked or moved >= cfg.yield_distance_m or now - y.since > cfg.yield_timeout_s):
            y.stopped_at = now
        if y.stopped_at is None:
            target = min(cfg.backing_speed_mps,
                         speed_cap_for_stop(cfg.yield_distance_m - moved, 0.0, cfg.decel_mps2))
        else:
            target = 0.0
        if safety_cap is not None:
            target = min(target, safety_cap)
        y.speed_effective = ramp_speed(y.speed_effective, target, max(0.0, now - y.last_t), cfg.decel_mps2)
        y.last_t = now
        if y.stopped_at is not None and y.speed_effective == 0.0 and now - y.stopped_at >= cfg.yield_hold_s:
            self._yield = None
            return None
        return y.direction * y.speed_effective

    def _has_valid_grant(self, state: _ZoneState, now: float) -> bool:
        return (state.grant == GRANT_GRANTED and state.lease_expiry is not None
                and now < state.lease_expiry)

    def _resend_access(self, zone_id: str, state: _ZoneState, now: float) -> List[OutgoingRequest]:
        """BACKING·FAILED 중에도 ACCESS를 재전송해 서버가 구역을 다른 로봇에 넘기지 않게 한다 (답은 on_grant가 무시)."""
        if now - state.last_sent >= self._config.resend_period_s:
            state.last_sent = now
            return [OutgoingRequest(zone_id, state.request_id, TYPE_ACCESS)]
        return []

    def _update_zone(self, zone_id: str, spec: ZoneConfig, state: _ZoneState, now: float,
                      remaining: Optional[float], robot_xy: Point, safety_cap: Optional[float]):
        outgoing: List[OutgoingRequest] = []
        errors: List[str] = []
        inside = point_in_rects(robot_xy, spec.areas)
        dropped_from_path = remaining is None and not inside
        detouring = False
        if state.phase in (Phase.APPROACHING, Phase.BLOCKED):
            if dropped_from_path:
                # 가까이 있는 동안은 drop_grace_s까지 유지, 남은 거리는 직선 거리(보수적)로
                if state.off_path_since is None:
                    state.off_path_since = now
                straight = distance_to_rects(robot_xy, spec.areas)
                if (straight <= self._config.trigger_distance_m
                        and now - state.off_path_since <= self._config.drop_grace_s):
                    dropped_from_path = False
                    detouring = True
                    remaining = straight
            else:
                state.off_path_since = None
        state.last_remaining = remaining

        if state.phase is Phase.IDLE:
            if remaining is not None and remaining <= self._config.trigger_distance_m:
                state.phase = Phase.APPROACHING
                state.request_id = self._next_request_id
                self._next_request_id += 1
                state.grant = None
                state.lease_expiry = None
                state.last_sent = now
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_ACCESS))

        elif state.phase is Phase.APPROACHING:
            if dropped_from_path:
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_RELEASE))
                self._state[zone_id] = _ZoneState()
                return outgoing, None, None, []
            if inside and self._has_valid_grant(state, now):
                state.phase = Phase.INSIDE
            elif (self._config.enter_timeout_s > 0 and not spec.group and state.granted_at is not None
                    and now - state.granted_at > self._config.enter_timeout_s):
                # 허가를 쥐고 입구 앞에서 막혔다: 반납하고 줄 뒤로 (BLOCKED → retry_period_s 뒤 새 id)
                waited = now - state.granted_at
                state.phase = Phase.BLOCKED
                state.pending_release = True
                state.grant = None
                state.lease_expiry = None
                state.granted_at = None
                state.last_sent = now
                errors.append(f'구역 {zone_id} 허가를 받고 {waited:.0f} s 동안 못 들어감 - 반납하고 '
                              f'{self._config.retry_period_s:g} s 뒤 다시 요청')
            elif now - state.last_sent >= self._config.resend_period_s:
                # 허가 없이 경계를 넘었어도 같은 id로 계속 요청 (상한은 remaining=0이라 0)
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_ACCESS))
                state.last_sent = now

        elif state.phase is Phase.BLOCKED:
            if state.pending_release:
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_RELEASE))
                state.pending_release = False
            if dropped_from_path:
                self._state[zone_id] = _ZoneState()
                return outgoing, None, None, []
            if not detouring and now - state.last_sent >= self._config.retry_period_s:
                state.request_id = self._next_request_id
                self._next_request_id += 1
                state.grant = None
                state.lease_expiry = None
                state.last_sent = now
                state.phase = Phase.APPROACHING
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_ACCESS))

        elif state.phase is Phase.INSIDE:
            # 사각형 여러 개면 틈을 지나는 중일 수 있다: 경로가 곧 다시 들어가면 쥐고 있는다
            between_parts = len(spec.areas) > 1 and remaining is not None
            if not inside and not between_parts:
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_RELEASE))
                self._state[zone_id] = _ZoneState()
                return outgoing, None, None, []
            if now - state.last_sent >= self._config.resend_period_s:
                outgoing.append(OutgoingRequest(zone_id, state.request_id, TYPE_ACCESS))
                state.last_sent = now

        elif state.phase is Phase.BACKING:
            return self._update_backing(zone_id, state, now, inside, robot_xy, safety_cap)

        elif state.phase is Phase.FAILED:
            return self._resend_access(zone_id, state, now), None, 0.0, []

        speed_cap = None
        if state.phase in (Phase.APPROACHING, Phase.BLOCKED) and not self._has_valid_grant(state, now) \
                and remaining is not None:
            speed_cap = speed_cap_for_stop(remaining, self._config.stop_margin_m, self._config.decel_mps2)
        return outgoing, speed_cap, None, errors

    def _update_backing(self, zone_id: str, state: _ZoneState, now: float, inside: bool,
                         robot_xy: Point, safety_cap: Optional[float]):
        """후진 한 틱. 반환은 _update_zone과 같다. safety_cap은 램프 목표를 낮춰 적용한다(풀릴 때 급발진하지 않게)."""
        if state.backing_start_xy is None:
            state.backing_start_xy = robot_xy
            state.backing_since = now
            state.backing_last_t = now

        total_backed = distance(robot_xy, state.backing_start_xy)
        elapsed = now - state.backing_since
        if total_backed > self._config.backing_max_distance_m or elapsed > self._config.backing_timeout_s:
            # fail-closed: 반납·재시도 없이 멈춘다. 다음 틱부터 FAILED 분기라 메시지는 한 번만
            state.phase = Phase.FAILED
            return self._resend_access(zone_id, state, now), None, 0.0, [
                f'구역 {zone_id} 후진 안전 한도 초과(이동 {total_backed:.2f} m, 경과 {elapsed:.1f} s) '
                '- 정지 (fail-closed, 수동 확인 필요)']

        if not inside and state.backing_exit_xy is None:
            state.backing_exit_xy = robot_xy
        if state.backing_exit_xy is not None:
            past = distance(robot_xy, state.backing_exit_xy)
            if past >= self._config.backing_margin_m:
                outgoing = [OutgoingRequest(zone_id, state.request_id, TYPE_RELEASE)]
                self._state[zone_id] = _ZoneState()
                return outgoing, None, 0.0, []
            target = min(
                self._config.backing_speed_mps,
                speed_cap_for_stop(self._config.backing_margin_m - past, 0.0, self._config.decel_mps2))
        else:
            target = self._config.backing_speed_mps
        if safety_cap is not None:
            target = min(target, safety_cap)

        dt = max(0.0, now - state.backing_last_t)
        state.backing_speed_effective = ramp_speed(
            state.backing_speed_effective, target, dt, self._config.decel_mps2)
        state.backing_last_t = now
        return self._resend_access(zone_id, state, now), None, -state.backing_speed_effective, []

    def _on_standoff(self, zone_id: str, grant: int, holder_robot_id: str) -> Optional[str]:
        if grant != GRANT_REVOKED or self._yield is not None:
            return None
        if any(st.phase in (Phase.BACKING, Phase.FAILED) for st in self._state.values()):
            return None
        direction = -1.0 if zone_id == STANDOFF_ZONE_BACK else 1.0
        self._yield = _Yield(direction=direction, yield_to=holder_robot_id)
        return (f'대치 양보: {holder_robot_id or "-"}에게 {"뒤로" if direction < 0 else "앞으로"} '
                f'{self._config.yield_distance_m} m 비키고 {self._config.yield_hold_s} s 대기')

    def on_grant(self, now: float, robot_id: str, zone_id: str, request_id: int, grant: int,
                 lease_expiry: Optional[float], reason: int, holder_robot_id: str) -> Optional[str]:
        """ZoneGrant 수신. 다른 로봇 것·지금 기다리는 id가 아닌 것은 무시. REJECTED·REVOKED 전환 때만 경고 문구를 돌려준다."""
        if robot_id != self._config.robot_id:
            return None
        if zone_id in (STANDOFF_ZONE_BACK, STANDOFF_ZONE_FORWARD):
            return self._on_standoff(zone_id, grant, holder_robot_id)
        state = self._state.get(zone_id)
        if state is None or state.phase not in (Phase.APPROACHING, Phase.INSIDE):
            return None
        if state.request_id != request_id:
            return None
        state.grant = grant
        state.lease_expiry = lease_expiry
        if grant == GRANT_GRANTED and state.phase is Phase.APPROACHING and state.granted_at is None:
            state.granted_at = now
        if grant == GRANT_REJECTED and state.phase is Phase.APPROACHING:
            state.phase = Phase.BLOCKED
            state.last_sent = now
            return (f'구역 {zone_id} 진입 거부 (reason={reason}, '
                    f'holder={holder_robot_id or "-"}) → 진입하지 않음, {self._config.retry_period_s}초 뒤 재시도')
        if grant == GRANT_REVOKED:
            # REVOKED의 holder_robot_id는 "양보받는 로봇"이다
            self._revoked_zone_id = zone_id
            if state.phase is Phase.APPROACHING:
                already_inside = (self._last_robot_xy is not None
                                   and point_in_rects(self._last_robot_xy, self._zones[zone_id].areas))
                if already_inside:
                    state.phase = Phase.BACKING
                    return (f'구역 {zone_id} 허가 회수(교착 해소, reason={reason}, '
                            f'yield_to={holder_robot_id or "-"}) → 응답 전에 이미 구역 안 - 후진 시작')
                state.phase = Phase.BLOCKED
                state.last_sent = now
                state.pending_release = True
                return (f'구역 {zone_id} 허가 회수(교착 해소, reason={reason}, '
                        f'yield_to={holder_robot_id or "-"}) → 진입하지 않고 반납, '
                        f'{self._config.retry_period_s}초 뒤 재시도')
            state.phase = Phase.BACKING
            return (f'구역 {zone_id} 허가 회수(교착 해소, reason={reason}, '
                    f'yield_to={holder_robot_id or "-"}) → 후진 시작')
        return None
