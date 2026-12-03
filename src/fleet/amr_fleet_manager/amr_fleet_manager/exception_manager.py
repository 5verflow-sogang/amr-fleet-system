"""관제 예외 관리: "막힌 뒤 무엇을 하나"를 한 곳에서 에피소드 시계 하나로 정한다 (시스템구조_v3_설계.md '관제 — 예외 관리 하나').

ROS 없이 도는 순수 모듈이다. 노드가 1 s마다 (지금 시각, 로봇 스냅숏)을 넣고, 나온 행동(Action)을 실행·방송한다.
시계는 넣어 주는 now 하나다 (노드 시계 = use_sim_time이면 시뮬레이션 시간).

에피소드 (로봇마다 하나)
- 시작: 작업을 든 로봇이 이동 단계에서 still_m(0.5 m) 안에 still_s(3 s) 넘게 머문다. 시작 시각은 멈춘 때다.
  구역 허가 줄서기(WAIT_ZONE, 구역 대기열)는 시작으로 보지 않는다 (교통이 따로 맡는다).
  작업 실패 보고(on_failure)도 그 자리에서 에피소드를 연다.
- 끝: 에피소드 시작점에서 release_m(1 m) 넘게 나아갈 때. 정지 이유가 바뀌어도(WAIT_GUEST ↔ RECOVERING) 시계는 그대로다.
  막힌 작업이 풀린 경우도 끝으로 본다: 도킹·싣기·내리기 단계에 들어감(자리에 닿음), 또는 다른 일반 작업을 받음.
  넘기기 뒤 서버가 낸 복귀·충전으로 바뀌는 것은 같은 에피소드다 (60 s 시계를 되돌리지 않는다).
- decide_s(20 s)부터 판단한다. 행동이 정해지면(넘기기·기다림) 그 에피소드에서 끝이다.
    WAIT_ROBOT·WAIT_ZONE → 대치 양보·구역 교통에 맡김 (행동 없음, 기록 한 번). 판단을 닫지 않는다: 상대가 떠났는데도
      서 있으면(정지 이유가 교통이 아니게 되면) 그때 아래대로 다시 판단한다
    서버가 낸 충전·복귀 작업 → 넘길 수 없음, 기다림
    짐을 안 실은 로봇 → 작업 취소·큐로 되돌림(넘기기), 로봇은 대기 자리로
    짐을 실은 로봇 → 다른 길이 아직 없다(Task에 경유점 없음) → 그 자리에서 기다림 (no_alt_route)
- call_s(60 s, 판단과 상관없이 에피소드 시작부터) 또는 막힘 + 배터리 low_battery_percent 이하: 직원 호출 1회 (KPI).

짐 실은 채 실패한 작업 (붙잡기, 12/3 연우 결정: 막은 원인이 풀렸을 때만 새 명령 번호로 한 번 다시)
- 목표가 없는 로봇의 정지 이유는 IDLE이라 "대기가 끝났나"를 로봇 쪽에서 볼 수 없다. 그래서 실패 직전 마지막 막힘
  원인(정지 이유·막던 로봇)을 적어 두고, 아래 중 하나일 때만 다시 낸다 (HOLD_CLEARED/RESEND):
    막던 로봇(WAIT_ROBOT peer)이 실패 때 자리에서 release_m 넘게 떠남 → peer_left
    직원 확인(staff_ack) → staff_ack
    로봇이 에피소드 시작점에서 나아감 → 에피소드 끝 (노드가 붙잡기를 푼다)
- 손님·알 수 없는 원인은 관제가 풀림을 못 보므로 직원 확인만 기다린다 (60 s 직원 호출은 그대로 나간다).
- 다시 낸 뒤 또 실패하면 새 원인을 적고 새로 풀림을 기다린다 (같은 원인 그대로 덮어놓고 다시 보내지 않는다).
- 기다림 시간 초과(로봇 BT의 구역 허가 60 s·이동 300 s 초과)는 막힘이 아니라 아직 기다리는 중이다: 붙잡지 않고
  같은 로봇에게 새 번호로 바로 이어 가게 한다(RESEND wait_timeout). 에피소드·직원 호출 시계는 그대로 (호출은 한 번).
  붙잡으면 구역이 비어도·손님이 떠나도 직원 확인 전까지 다시 가지 않는다 (12/3 새 눈 검토).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Optional

# 정지 이유 (amr_msgs/StopReason.msg 상수와 같은 문자열. 이 모듈은 메시지 패키지 없이 돈다)
WAIT_ROBOT = 'WAIT_ROBOT'
WAIT_ZONE = 'WAIT_ZONE'
TRAFFIC_REASONS = (WAIT_ROBOT, WAIT_ZONE)

# Action.event
EPISODE_START = 'episode_start'
DECIDE = 'decide'
FAILURE = 'failure'
STAFF_CALL = 'staff_call'
EPISODE_END = 'episode_end'

# Action.action
NONE = 'none'
LEAVE_TO_TRAFFIC = 'leave_to_traffic'    # 대치 양보·구역 교통이 푼다
REQUEUE = 'requeue'                      # 작업 취소·큐로, 로봇은 대기 자리로
WAIT = 'wait'                            # 그 자리에서 기다림
HOLD = 'hold'                            # 짐 실은 작업 실패: 같은 목표를 다시 보내지 않고 그 자리에서 기다림
CALL = 'call'                            # 직원 호출
RESEND = 'resend'                        # 붙잡은 실은 작업을 같은 로봇에게 새 명령 번호로 다시

# Action.event (붙잡기)
HOLD_CLEARED = 'hold_cleared'
STAFF_ACK = 'staff_ack'

# 막힘의 결과로 뒤따르는 정지 이유: 이미 적힌 원인(예: 막던 로봇)을 덮지 않는다 (사다리 취소 → BLOCKED, 목표 없음 → IDLE)
CONSEQUENCE_REASONS = ('BLOCKED', 'RECOVERING', 'IDLE')


@dataclass(frozen=True)
class ExceptionConfig:
    enabled: bool = False
    # 멈춤 판정: 이 거리 [m] 안에 이 시간 [s] 넘게 있으면 에피소드 시작
    still_m: float = 0.5
    still_s: float = 3.0
    # 에피소드 끝: 시작점에서 이 거리 [m] 넘게 나아감
    release_m: float = 1.0
    # 에피소드 시작부터 판단 [s]
    decide_s: float = 20.0
    # 에피소드 시작부터 직원 호출 [s] (판단으로 되돌리지 않는다)
    call_s: float = 60.0
    # 막힌 로봇의 배터리가 이 값 [%] 이하면 바로 직원 호출. 0 이하면 끈다
    low_battery_percent: float = 30.0

    def __post_init__(self):
        if not 0 < self.still_m < self.release_m:
            raise ValueError(f'0 < still_m({self.still_m}) < release_m({self.release_m})이어야 한다')
        if not 0 <= self.still_s:
            raise ValueError(f'still_s는 0 이상: {self.still_s}')
        if not 0 < self.decide_s <= self.call_s:
            raise ValueError(f'0 < decide_s({self.decide_s}) <= call_s({self.call_s})이어야 한다')


@dataclass(frozen=True)
class RobotSnapshot:
    """로봇 한 대의 지금 모습 (노드가 dispatcher·정지 이유·구역 대기열에서 모은다)."""
    robot_id: str
    xy: tuple[float, float]
    # 든 작업 (짐을 실은 채 실패해 붙잡아 둔 작업 포함). 없으면 빈 문자열
    task_id: str = ''
    # 움직여야 하는 단계인가 (이동 단계·수락 직후). 도킹·싣기·내리기·충전은 서 있는 게 정상이다
    moving_phase: bool = True
    # 짐을 실었나 (취소하면 로봇이 거절한다)
    loaded: bool = False
    # 서버가 낸 충전·복귀 작업인가 (넘길 곳이 없다)
    server_task: bool = False
    # 짐을 실은 채 실패해 관제가 붙잡아 둔 작업인가 (로봇은 그 자리에서 기다린다)
    held: bool = False
    battery_percent: float = 100.0
    # 새 정지 이유 (오래된 값이면 노드가 빈 문자열로 넣는다)
    stop_reason: str = ''
    # 구역 허가 대기열에 서 있나
    zone_waiting: bool = False
    # WAIT_ROBOT의 막던 로봇 (StopReason.peer_id). 없으면 빈 문자열
    peer_id: str = ''


@dataclass(frozen=True)
class Action:
    robot_id: str
    event: str
    action: str
    episode_start: float
    t: float
    reason: str = ''
    task_id: str = ''
    detail: str = ''
    numbers: dict = field(default_factory=dict)

    def to_json(self) -> str:
        """/fleet/events 한 줄 (std_msgs/String). 새 메시지 형식을 만들지 않는다."""
        return json.dumps({
            'robot': self.robot_id, 'event': self.event, 'action': self.action,
            'episode_start': round(self.episode_start, 3), 't': round(self.t, 3),
            'reason': self.reason, 'task_id': self.task_id, 'detail': self.detail, 'numbers': self.numbers,
        }, ensure_ascii=False, sort_keys=True)


@dataclass
class _Episode:
    start: float
    xy: tuple[float, float]
    decided: bool = False
    called: bool = False
    # 판단 시각에 교통(대치 양보·구역)에 맡겼다고 적었나 (기록은 한 번, 판단은 열어 둔다)
    left_to_traffic: bool = False
    # 에피소드를 연 일반 작업 (서버 작업이면 빈 값)
    task_id: str = ''


@dataclass
class _Hold:
    """짐 실은 채 실패해 붙잡은 작업과, 실패 직전 막은 원인."""
    task_id: str
    reason: str                       # 실패 직전 막힘 정지 이유 (모르면 빈 값)
    peer: str = ''                    # WAIT_ROBOT이면 막던 로봇
    peer_xy: Optional[tuple[float, float]] = None   # 실패 때 그 로봇 위치


class ExceptionManager:
    """로봇별 에피소드 시계. update()·on_failure()가 행동 목록을 돌려준다 (실행은 노드)."""

    def __init__(self, config: ExceptionConfig):
        self.config = config
        # 로봇 → (머물기 시작한 위치, 시각). 에피소드를 열 후보
        self._anchor: dict[str, tuple[tuple[float, float], float]] = {}
        self._episodes: dict[str, _Episode] = {}
        self.staff_calls = 0
        # 붙잡기 원인 판단용: 로봇별 마지막 위치, 마지막 막힘 원인 (정지 이유, 막던 로봇), 붙잡은 작업
        self._xy: dict[str, tuple[float, float]] = {}
        self._cause: dict[str, tuple[str, str]] = {}
        self._holds: dict[str, _Hold] = {}

    def episode(self, robot_id: str) -> Optional[_Episode]:
        return self._episodes.get(robot_id)

    def update(self, now: float, robots: list[RobotSnapshot]) -> list[Action]:
        if not self.config.enabled:
            return []
        out: list[Action] = []
        for snap in robots:
            self._xy[snap.robot_id] = snap.xy
            self._note_cause(snap)
        for snap in robots:
            out += self._update_one(now, snap)
            out += self._check_hold(now, snap)
        return out

    def has_hold(self, robot_id: str) -> bool:
        return robot_id in self._holds

    def _note_cause(self, snap: RobotSnapshot) -> None:
        """막힘 원인 기록: 마지막 원인 정지 이유(WAIT_ROBOT이면 막던 로봇까지). 붙잡힌 뒤에는 바꾸지 않는다."""
        rid, reason = snap.robot_id, snap.stop_reason
        if snap.held or not reason:
            return                                        # 붙잡힌 로봇(IDLE)·오래된 정지 이유는 원인이 아니다
        if reason == 'MOVING':
            self._cause.pop(rid, None)                    # 다시 가기 시작했다: 옛 원인은 끝
        elif reason in CONSEQUENCE_REASONS:
            self._cause.setdefault(rid, (reason, ''))     # 앞선 원인이 있으면 그대로
        else:
            self._cause[rid] = (reason, snap.peer_id if reason == 'WAIT_ROBOT' else '')

    def _resend(self, now: float, snap: RobotSnapshot, ep: Optional[_Episode], hold: _Hold, detail: str):
        """붙잡기 풀림 → 새 번호로 한 번 다시. 에피소드도 끝낸다: 또 실패하면 새 시계로 다시 직원 호출이 나간다."""
        ep = ep or _Episode(now, snap.xy)
        out = [self._action(snap, ep, now, HOLD_CLEARED, RESEND, task_id=hold.task_id, detail=detail),
               self._action(snap, ep, now, EPISODE_END, NONE, detail='resent')]
        self._episodes.pop(snap.robot_id, None)
        self._anchor.pop(snap.robot_id, None)
        return out

    def staff_ack(self, now: float, snap: RobotSnapshot) -> list[Action]:
        """직원 확인 (관제 화면·버튼). 붙잡은 실은 작업이 있으면 새 번호로 한 번 다시 낸다."""
        if not self.config.enabled:
            return []
        ep = self._episodes.get(snap.robot_id)
        out = [self._action(snap, ep or _Episode(now, snap.xy), now, STAFF_ACK, NONE)]
        hold = self._holds.pop(snap.robot_id, None)
        if hold is not None:
            out += self._resend(now, snap, ep, hold, 'staff_ack')
        return out

    def _check_hold(self, now: float, snap: RobotSnapshot) -> list[Action]:
        hold = self._holds.get(snap.robot_id)
        if hold is None:
            return []
        if not snap.held:
            # 장부에서 붙잡기가 풀렸다 (로봇이 나아감·로봇 죽음 등): 따라 지운다
            del self._holds[snap.robot_id]
            return []
        if hold.peer and hold.peer_xy is not None and hold.peer in self._xy \
                and math.dist(self._xy[hold.peer], hold.peer_xy) > self.config.release_m:
            del self._holds[snap.robot_id]
            return self._resend(now, snap, self._episodes.get(snap.robot_id), hold, 'peer_left')
        return []

    def on_failure(self, now: float, snap: RobotSnapshot, task_id: str, loaded: bool,
                   wait_timeout: bool = False) -> list[Action]:
        """작업 실패 보고 (TaskStatus FAILED, 취소 아님). 실패는 판단 한 번으로 친다.

        짐을 안 실었으면 큐로 되돌린다(로봇은 대기 자리로). 짐을 실었으면 같은 목표를 다시 보내지 않고 그 자리에서
        기다린다(에피소드는 이어진다). 에피소드가 없으면 그 자리에서 연다 (실패 = 막힘).
        """
        if not self.config.enabled:
            return []
        out = []
        ep = self._episodes.get(snap.robot_id)
        if ep is not None and math.dist(snap.xy, ep.xy) > self.config.release_m:
            # 지난 에피소드 자리에서 이미 나아간 뒤의 실패: 지금 자리에서 새로 연다 (옛 자리 기준으로 바로 끝나 풀리지 않게)
            out.append(self._action(snap, ep, now, EPISODE_END, NONE, detail='advanced'))
            ep = None
        if ep is None:
            ep = self._episodes[snap.robot_id] = _Episode(now, snap.xy, task_id=task_id)
            out.append(self._action(snap, ep, now, EPISODE_START, NONE, detail='failure'))
        ep.decided = True
        if loaded and wait_timeout:
            # 기다림 시간 초과: 아직 기다리는 중 → 같은 로봇이 새 번호로 이어 간다 (에피소드·호출 시계 그대로)
            self._cause.pop(snap.robot_id, None)
            out.append(self._action(snap, ep, now, FAILURE, RESEND, task_id=task_id, detail='wait_timeout'))
            out += self._maybe_call(now, snap, ep, task_id=task_id)
            return out
        if loaded:
            reason, peer = self._cause.pop(snap.robot_id, ('', ''))
            self._holds[snap.robot_id] = _Hold(task_id, reason, peer if reason == 'WAIT_ROBOT' else '',
                                               self._xy.get(peer) if reason == 'WAIT_ROBOT' and peer else None)
        out.append(self._action(snap, ep, now, FAILURE, HOLD if loaded else REQUEUE, task_id=task_id,
                                detail='no_alt_route' if loaded else 'unloaded'))
        out += self._maybe_call(now, snap, ep, task_id=task_id)
        return out

    # ---- 안쪽 ----

    def _update_one(self, now: float, snap: RobotSnapshot) -> list[Action]:
        cfg = self.config
        rid = snap.robot_id
        out: list[Action] = []
        ep = self._episodes.get(rid)
        end = ''
        if ep is not None:
            if math.dist(snap.xy, ep.xy) > cfg.release_m:
                end = 'advanced'
            elif snap.task_id and not snap.held and not snap.moving_phase:
                end = 'station'            # 도킹·싣기·내리기: 자리에 닿았다
            elif snap.task_id and not snap.server_task and not snap.held and snap.task_id != ep.task_id:
                end = 'new_task'           # 다른 일을 받았다 (막힌 일은 끝났다)
        if end == 'advanced' and rid in self._holds and snap.held:
            # 붙잡힌 로봇이 1 m 넘게 옮겨졌다(직원·대치 양보): 자리가 바뀌었으니 새 번호로 한 번 다시
            out += self._resend(now, snap, ep, self._holds.pop(rid), 'advanced')
            self._anchor[rid] = (snap.xy, now)
            return out
        if end:
            out.append(self._action(snap, ep, now, EPISODE_END, NONE, detail=end))
            del self._episodes[rid]
            self._anchor[rid] = (snap.xy, now)
            ep = None
        if ep is None:
            # 에피소드를 열 후보: 작업을 들고 이동 단계인데, 구역 줄서기가 아닌 로봇
            eligible = (bool(snap.task_id) and snap.moving_phase and not snap.zone_waiting
                        and snap.stop_reason != WAIT_ZONE)
            anchor = self._anchor.get(rid)
            if not eligible:
                self._anchor.pop(rid, None)
                return out
            if anchor is None or math.dist(snap.xy, anchor[0]) > cfg.still_m:
                self._anchor[rid] = (snap.xy, now)
                return out
            if now - anchor[1] < cfg.still_s:
                return out
            ep = self._episodes[rid] = _Episode(anchor[1], anchor[0],
                                                task_id='' if snap.server_task else snap.task_id)
            out.append(self._action(snap, ep, now, EPISODE_START, NONE))
        if not ep.decided and snap.task_id and now - ep.start >= cfg.decide_s:
            act = self._decide(now, snap, ep)
            if act.action != LEAVE_TO_TRAFFIC:
                ep.decided = True
                out.append(act)
            elif not ep.left_to_traffic:
                ep.left_to_traffic = True
                out.append(act)
        out += self._maybe_call(now, snap, ep)
        return out

    def _decide(self, now: float, snap: RobotSnapshot, ep: _Episode) -> Action:
        if snap.stop_reason in TRAFFIC_REASONS:
            return self._action(snap, ep, now, DECIDE, LEAVE_TO_TRAFFIC, detail='traffic')
        if snap.server_task:
            return self._action(snap, ep, now, DECIDE, WAIT, detail='server_task')
        if snap.loaded:
            # 다른 길은 Task.via_poses가 생긴 뒤 (v3 5단계). 같은 목표를 다시 보내지 않는다
            return self._action(snap, ep, now, DECIDE, WAIT, detail='no_alt_route')
        return self._action(snap, ep, now, DECIDE, REQUEUE, detail='unloaded')

    def _maybe_call(self, now: float, snap: RobotSnapshot, ep: _Episode, task_id: str = '') -> list[Action]:
        cfg = self.config
        if ep.called or not (snap.task_id or task_id):
            return []
        low = cfg.low_battery_percent > 0 and snap.battery_percent <= cfg.low_battery_percent
        if now - ep.start < cfg.call_s and not low:
            return []
        ep.called = True
        self.staff_calls += 1
        return [self._action(snap, ep, now, STAFF_CALL, CALL, task_id=task_id,
                             detail='battery_low' if now - ep.start < cfg.call_s else 'timeout')]

    def _action(self, snap: RobotSnapshot, ep: _Episode, now: float, event: str, action: str,
                task_id: str = '', detail: str = '') -> Action:
        return Action(
            robot_id=snap.robot_id, event=event, action=action, episode_start=ep.start, t=now,
            reason=snap.stop_reason, task_id=task_id or snap.task_id, detail=detail,
            numbers={'elapsed_s': round(now - ep.start, 2), 'moved_m': round(math.dist(snap.xy, ep.xy), 3),
                     'battery_percent': round(snap.battery_percent, 1), 'loaded': snap.loaded,
                     'staff_calls': self.staff_calls})
