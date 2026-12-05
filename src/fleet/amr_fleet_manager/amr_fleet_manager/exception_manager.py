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

작업 장부 (12/3 연우 결정: 시계는 로봇이 아니라 작업에 붙인다)
- 막힌 시간은 작업마다 쌓는다. 넘기기(다른 로봇이 같은 작업을 받음)·다시 내기에도 이어진다. 직원 호출은 작업마다 한 번:
  그 작업이 막힌 시간 합이 call_s(60 s)가 되면 어느 로봇이 들고 있든 한 번 부른다. 빈 로봇 넘기기가 되풀이돼도
  로봇마다 시계가 0부터라 호출이 영영 안 나가던 구멍을 막는다.
- 작업을 든 로봇이 나아가거나(advanced) 자리에 닿으면(station) 그 작업의 장부를 지운다 (막힘이 풀렸다). 노드가
  작업 끝(task_done)을 알려도 지운다.
- 일이 없어진 로봇(작업 끝)의 에피소드는 done_grace_s 뒤 닫는다 (대기 자리에 닿아 서 있는 로봇을 막힘으로 남기지 않게).

짐 실은 채 실패한 작업 = 기다리며 다시 내기 (12/3 연우 결정: 기다림은 실패가 아니다)
- 목표를 든 로봇은 막은 것이 사라지면 스스로 간다 (Nav2). 실패하면 목표가 없어 그걸 못 한다. 그래서 짐 실은 작업이
  실패하면 원인을 따지지 않고 같은 로봇에게 새 명령 번호로 다시 낸다. 간격을 retry_first_s(10 s)부터 두 배씩
  retry_max_s(60 s)까지 늘린다 (같은 목표를 쉴 새 없이 보내지 않게). 에피소드·호출 시계는 그대로 (호출은 한 번).
- 노드의 NO_RETRY_CODES에 든 실패만 붙잡아 직원 확인(staff_ack)을 기다린다 (12/4부터 비어 있음: 위치 잃음·후진 한도도 스스로 풀려 다시 낸다).
  붙잡힌 로봇이 1 m 넘게 옮겨지면(직원이 밀어 줌) 그때도 다시 낸다.
- 옛 방식(막던 로봇이 떠났을 때만 한 번 다시, 손님·모르는 원인은 직원 확인만)은 버렸다: 관제가 풀림을 못 보는
  원인이 대부분이라 직원 버튼 없이는 영영 멈췄다.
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
HOLD = 'hold'                            # 짐 실은 작업 실패: 그 자리에서 기다리다 간격이 되면 같은 로봇에 다시 (진짜 못 함이면 직원 확인)
CALL = 'call'                            # 직원 호출
RESEND = 'resend'                        # 붙잡은 실은 작업을 같은 로봇에게 새 명령 번호로 다시

# Action.event (붙잡기)
HOLD_CLEARED = 'hold_cleared'
STAFF_ACK = 'staff_ack'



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
    # 막힌 로봇의 배터리가 이 값 [%] 이하면 바로 직원 호출. 0 이하면 끈다. 자동 충전 기준(charging.low_percent, 식당 30)보다
    # 낮아야 한다 - 그 사이는 로봇이 스스로 충전하러 가는 정상 구간이라 잠깐 설 때마다 부르게 된다 (12/3 B-v3 어려운 판)
    low_battery_percent: float = 15.0
    # 짐 실은 작업 실패 뒤 다시 내기 간격 [s]: 처음 retry_first_s, 그 뒤 두 배씩 retry_max_s까지
    retry_first_s: float = 10.0
    retry_max_s: float = 60.0
    # 같은 짐 실은 작업이 이만큼 실패하면 직원 호출 한 번 (자리에 닿아 장부가 지워져도 세는 수). 0이면 끈다.
    # 하역 자리에서 빨리 실패를 되풀이하면 막힌 시간(call_s)이 쌓이지 않아 호출 없이 10 s마다 조용히 다시 내던 고리 (12/4)
    # 짐을 안 실은 주문도 같은 수로 센다 (로봇이 바뀌어도 이어 셈: 빈 주문은 버리지 않고 큐로 돌기 때문)
    loaded_fail_call_n: int = 3
    # 일이 없어진 로봇의 에피소드를 닫기까지 [s] (넘기기 취소 → 서버 복귀 사이 잠깐 빈 것은 같은 에피소드)
    done_grace_s: float = 5.0
    # 고장 모드(RobotState.MODE_ERROR) 직원 호출: 최근 fault_window_s 안에 고장이었던 시간이 fault_call_s 이상이면 한 번.
    # 고장 로봇은 관제가 일을 안 줘 막힘 에피소드가 안 열리므로 따로 본다 (12/4 시연 판 5호 Nav2 굳음: 호출 없이 영영 섬).
    # 막힘 에피소드·작업 장부는 건드리지 않는다 (12/4 새 눈 검토 2번: 끼워 넣으면 회복한 로봇의 새 일을 빼앗음).
    # 75 s = 스스로 풀리는 고장 한 번(구역 후진 실패 자동 해제 60 s, Nav2 응답 없음 붙잡기 60 s)보다 길게. 되풀이되면 창 안에서
    # 쌓여 부른다. 0이면 끈다
    fault_call_s: float = 75.0
    fault_window_s: float = 300.0

    def __post_init__(self):
        if not 0 < self.still_m < self.release_m:
            raise ValueError(f'0 < still_m({self.still_m}) < release_m({self.release_m})이어야 한다')
        if not 0 <= self.still_s:
            raise ValueError(f'still_s는 0 이상: {self.still_s}')
        if not 0 < self.decide_s <= self.call_s:
            raise ValueError(f'0 < decide_s({self.decide_s}) <= call_s({self.call_s})이어야 한다')
        if not 0 < self.retry_first_s <= self.retry_max_s:
            raise ValueError(f'0 < retry_first_s({self.retry_first_s}) <= retry_max_s({self.retry_max_s})이어야 한다')
        if self.loaded_fail_call_n < 0:
            raise ValueError(f'loaded_fail_call_n는 0 이상: {self.loaded_fail_call_n}')
        if self.done_grace_s < 0:
            raise ValueError(f'done_grace_s는 0 이상: {self.done_grace_s}')
        if self.fault_call_s < 0 or (self.fault_call_s > 0 and self.fault_window_s < self.fault_call_s):
            raise ValueError(f'0 <= fault_call_s({self.fault_call_s}) <= fault_window_s({self.fault_window_s})이어야 한다')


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
    # 로봇이 고장 모드인가 (RobotState.MODE_ERROR: Nav2 응답 없음·위치 잃음·구역 후진 실패, 일을 안 받는다)
    fault: bool = False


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
    # 일이 없어진 시각 (done_grace_s)
    idle_since: Optional[float] = None


@dataclass
class _Block:
    """작업 장부: 이 작업이 막힌 시간, 직원 호출 여부, 다시 내기 횟수.

    막힌 시간은 이 작업을 연 에피소드들의 합집합이다 (넘기기 뒤 앞 로봇의 복귀 에피소드와 받은 로봇의 에피소드가 겹쳐도
    한 번만 센다): 열린 에피소드가 하나라도 있는 동안만 시계가 간다."""
    closed_s: float = 0.0
    open_n: int = 0
    since: float = 0.0
    called: bool = False
    retries: int = 0

    def total(self, now: float) -> float:
        return self.closed_s + (now - self.since if self.open_n > 0 else 0.0)


@dataclass
class _Hold:
    """짐 실은 채 실패해 붙잡은 작업. retry_at이 None이면 진짜 못 함 = 직원 확인을 기다린다."""
    task_id: str
    retry_at: Optional[float] = None


class ExceptionManager:
    """로봇별 에피소드 + 작업 장부. update()·on_failure()가 행동 목록을 돌려준다 (실행은 노드)."""

    def __init__(self, config: ExceptionConfig):
        self.config = config
        # 로봇 → (머물기 시작한 위치, 시각). 에피소드를 열 후보
        self._anchor: dict[str, tuple[tuple[float, float], float]] = {}
        self._episodes: dict[str, _Episode] = {}
        self._blocks: dict[str, _Block] = {}
        # 짐 실은 작업별 (로봇, 실패 수). gap은 다시 내기 간격용(정말 나아가면 처음부터), total은 직원 호출용(나아가도
        # 이어 센다: 1 m 넘게 갔다 실패하는 고리도 잡는다). 작업 끝·직원 확인·다른 로봇이 맡으면 지운다
        self._gap_fails: dict[str, tuple[str, int]] = {}
        self._total_fails: dict[str, tuple[str, int]] = {}
        # 이번 막힘에서 직원을 이미 부른 작업 (시간·실패 수 어느 쪽이든): 자리에 닿아 장부가 지워져도 또 부르지 않는다.
        # 정말 나아가면(1 m) 새 막힘이라 지운다. 실패 수 호출은 작업당 한 번(_fail_called). 둘 다 직원 확인·작업 끝에 지운다
        self._called_tasks: set[str] = set()
        self._fail_called: set[str] = set()
        self._holds: dict[str, _Hold] = {}
        # 고장 모드: 로봇 → 최근 고장 구간 [(시작, 끝)] (창 밖은 버림), 마지막 본 시각, 직원을 부른 (시각, 자리)
        self._fault_spans: dict[str, list[list[float]]] = {}
        self._fault_seen: dict[str, float] = {}
        self._fault_xy: dict[str, tuple[float, float]] = {}
        # 로봇이 직원을 부른 (시각, 자리) - 막힘·실패 수·고장 세 경로가 함께 본다: 그 자리에서 직원 확인 전이면 같은 사건이라
        # 어느 경로로도 또 부르지 않는다. 고장이 아닐 때 1 m 넘게 떠나면(풀려 일을 했다) 지운다
        self._spot_call: dict[str, tuple[float, tuple[float, float]]] = {}
        # 사람 신호(손님·직원 주고받기)를 못 받아 로봇이 직원을 부른 (작업, 단계). 같은 기다림은 한 번만
        self._handoff_called: set[tuple[str, str]] = set()
        # 잃은 짐으로 직원을 부른 (작업, 로봇) (한 번만. 다른 로봇이 같은 주문의 짐을 또 잃으면 다시 부른다)
        self._lost_called: set[tuple[str, str]] = set()
        self.staff_calls = 0

    def episode(self, robot_id: str) -> Optional[_Episode]:
        return self._episodes.get(robot_id)

    def blocked_s(self, task_id: str, now: float = 0.0) -> float:
        """작업 장부의 막힌 시간 (시험·기록용). now는 열린 에피소드를 셀 때."""
        block = self._blocks.get(task_id)
        return block.total(now) if block is not None else 0.0

    def update(self, now: float, robots: list[RobotSnapshot]) -> list[Action]:
        if not self.config.enabled:
            return []
        out: list[Action] = []
        for snap in robots:
            out += self._update_one(now, snap)
            out += self._check_hold(now, snap)
            out += self._check_fault(now, snap)
        return out

    def fault_s(self, robot_id: str, now: float) -> float:
        """최근 fault_window_s 안에 고장이었던 시간 [s]."""
        lo = now - self.config.fault_window_s
        return sum(max(0.0, b - max(a, lo)) for a, b in self._fault_spans.get(robot_id, []))

    def _check_fault(self, now: float, snap: RobotSnapshot) -> list[Action]:
        cfg = self.config
        if cfg.fault_call_s <= 0:
            return []
        rid = snap.robot_id
        if not snap.fault:
            # 고장이 아닌 동안 1 m 넘게 움직였다 (풀려 일을 했다): 그 자리 호출·쌓인 고장 시간은 지난 사건 몫이다.
            # 고장 중에는 지우지 않는다 - 위치 잃음이면 추정 위치가 튀어도 같은 사건 (12/4 새 눈 검토 3차)
            prev = self._spot_call.get(rid)
            if prev is not None and math.dist(snap.xy, prev[1]) > cfg.release_m:
                self._spot_call.pop(rid)
            anchor = self._fault_xy.get(rid)
            if anchor is not None and math.dist(snap.xy, anchor) > cfg.release_m:
                self._fault_spans.pop(rid, None)
                self._fault_xy.pop(rid, None)
        spans = self._fault_spans.setdefault(rid, [])
        seen = self._fault_seen.get(rid)
        self._fault_seen[rid] = now
        if snap.fault:
            # 이어진 고장이면 구간을 늘린다. 끊김(로봇 소식 없음)이 길면 그 사이는 고장으로 세지 않는다
            if spans and seen is not None and spans[-1][1] == seen and now - seen <= cfg.still_s:
                spans[-1][1] = now
            else:
                spans.append([now, now])
                self._fault_xy.setdefault(rid, snap.xy)
        lo = now - cfg.fault_window_s
        spans[:] = [sp for sp in spans if sp[1] > lo]
        if not snap.fault:
            return []
        if rid in self._spot_call:
            return []                     # 이 사건으로 이미 불렀고 직원 확인 전이다 (고장·막힘·실패 수 어느 쪽이든): 한 번만
        if self.fault_s(rid, now) < cfg.fault_call_s:
            return []
        self._spot_call[rid] = (now, snap.xy)
        self.staff_calls += 1
        return [Action(robot_id=rid, event=STAFF_CALL, action=CALL, episode_start=spans[0][0], t=now,
                       reason=snap.stop_reason, task_id=snap.task_id, detail='robot_fault',
                       numbers={'elapsed_s': round(now - spans[0][0], 2), 'moved_m': 0.0,
                                'fault_s': round(self.fault_s(rid, now), 2),
                                'battery_percent': round(snap.battery_percent, 1), 'loaded': snap.loaded,
                                'staff_calls': self.staff_calls})]

    def has_hold(self, robot_id: str) -> bool:
        return robot_id in self._holds

    def handoff_called(self, task_id: str, phase: str) -> bool:
        """이 작업·단계에서 사람 신호를 못 받아 직원을 불렀나 (직원 확인이 곧 '직원이 끝냄'인지 가린다)."""
        return (task_id, phase) in self._handoff_called

    def task_done(self, task_id: str) -> None:
        """작업이 끝났다 (완료·마지막 실패, 노드가 알린다): 작업 장부를 지운다."""
        self._blocks.pop(task_id, None)
        self._forget_fails(task_id)
        self._handoff_called = {k for k in self._handoff_called if k[0] != task_id}

    def on_handoff_timeout(self, now: float, snap: RobotSnapshot, task_id: str, phase: str,
                           waited_s: float) -> list[Action]:
        """로봇이 싣기·내리기에서 사람 신호를 handoff_timeout_s 넘게 못 받았다 (amr_bt handoff_confirm, 진행 보고
        IN_PROGRESS + TASK_TIMEOUT): 직원 호출 한 번. 로봇은 떠나지 않고 계속 기다린다 - 행동은 호출뿐이다.
        자리에 서 있는 게 정상인 단계라 막힘 에피소드는 열지 않는다. 같은 작업·단계, 이 자리 다른 호출(고장 등)과는 한 번."""
        if not self.config.enabled:
            return []
        key = (task_id, phase)
        # 이 자리 다른 호출(막힘·고장)과 묶지 않는다: 그 호출은 다른 일이라 직원이 "음식을 기다린다"를 모른다
        if key in self._handoff_called:
            return []
        self._handoff_called.add(key)
        self._spot_call[snap.robot_id] = (now, snap.xy)
        self.staff_calls += 1
        return [self._action(snap, _Episode(now - max(waited_s, 0.0), snap.xy), now, STAFF_CALL, CALL,
                             task_id=task_id, detail=f'handoff_timeout_{phase}')]

    def on_lost_cargo(self, now: float, snap: RobotSnapshot, task_id: str, reason: str) -> list[Action]:
        """관제가 그 로봇에 묶어 둔 짐을 포기했다 (dispatcher._give_up_cargo: lost·fault·restarts·blocked): 직원 호출 한 번 -
        그 로봇 위 음식·그릇을 치운다. 배송은 다른 로봇이 새로 만든 음식을 나른다 (12/5).
        (작업, 로봇)마다 한 번. 그 로봇에 이미 부른 직원이 아직 확인 전이면(고장 호출 등) 그 직원이 음식도 보므로 더 부르지 않는다."""
        key = (task_id, snap.robot_id)
        if not self.config.enabled or key in self._lost_called:
            return []
        self._lost_called.add(key)
        if self._called_here(snap):
            return []        # 이 로봇에 이미 직원을 불렀다(고장 호출 등, 확인 전): 온 직원이 음식도 본다 - 호출 한 번으로 센다
        self.staff_calls += 1
        return [self._action(snap, _Episode(now, snap.xy), now, STAFF_CALL, CALL, task_id=task_id,
                             detail=f'lost_cargo_{reason}')]

    def staff_ack(self, now: float, snap: RobotSnapshot) -> list[Action]:
        """직원 확인 (관제 화면·버튼). 붙잡은 작업이 있으면 새 번호로 다시 내고, 에피소드와 작업 장부를 새로 시작한다
        (직원이 보고 처리했다: 또 막히면 새 시계로 다시 호출)."""
        if not self.config.enabled:
            return []
        ep = self._episodes.get(snap.robot_id)
        out = [self._action(snap, ep or _Episode(now, snap.xy), now, STAFF_ACK, NONE)]
        hold = self._holds.pop(snap.robot_id, None)
        if hold is not None:
            ep = ep or _Episode(now, snap.xy)
            out.append(self._action(snap, ep, now, HOLD_CLEARED, RESEND, task_id=hold.task_id, detail='staff_ack'))
            out.append(self._action(snap, ep, now, EPISODE_END, NONE, detail='resent'))
            self._episodes.pop(snap.robot_id, None)
            self._anchor.pop(snap.robot_id, None)
            self._blocks.pop(hold.task_id, None)
        elif ep is not None:
            # 붙잡기 없이 막힌 로봇: 직원이 봤다. 에피소드를 닫아 또 막히면 새 시계로 다시 잰다
            out.append(self._action(snap, ep, now, EPISODE_END, NONE, detail='staff_ack'))
            self._episodes.pop(snap.robot_id, None)
            self._anchor.pop(snap.robot_id, None)
            if ep.task_id:
                self._blocks.pop(ep.task_id, None)
        if ep is not None and ep.task_id:
            self._forget_fails(ep.task_id)          # 직원이 보고 처리했다: 실패 수·호출도 새로
        if hold is not None:
            self._forget_fails(hold.task_id)
        if snap.task_id:
            self._forget_fails(snap.task_id)
        # 직원이 봤다: 고장도 새로 센다 (또 오래 고장이면 다시 부른다)
        self._fault_spans.pop(snap.robot_id, None)
        self._fault_xy.pop(snap.robot_id, None)
        self._spot_call.pop(snap.robot_id, None)
        return out

    def _forget_fails(self, task_id: str) -> None:
        self._gap_fails.pop(task_id, None)
        self._total_fails.pop(task_id, None)
        self._called_tasks.discard(task_id)
        self._fail_called.discard(task_id)

    def _count_fail(self, book: dict, task_id: str, robot_id: str) -> int:
        """작업 실패 수 하나 더. 다른 로봇이 맡은 뒤의 실패면 처음부터 센다 (그 로봇은 픽업부터 다시 했다)."""
        rid, n = book.get(task_id, (robot_id, 0))
        n = n + 1 if rid == robot_id else 1
        if rid != robot_id:
            # 다른 로봇이 픽업부터 다시 했다: 앞 로봇 때 부른 기억도 지운다 (안 그러면 새 로봇이 막혀도 못 부른다)
            self._called_tasks.discard(task_id)
            self._fail_called.discard(task_id)
            block = self._blocks.get(task_id)
            if block is not None:
                block.called = False
        book[task_id] = (robot_id, n)
        return n

    def _check_hold(self, now: float, snap: RobotSnapshot) -> list[Action]:
        hold = self._holds.get(snap.robot_id)
        if hold is None:
            return []
        if not snap.held:
            # 장부에서 붙잡기가 풀렸다 (로봇이 나아감·로봇 죽음 등): 따라 지운다
            del self._holds[snap.robot_id]
            return []
        if hold.retry_at is not None and now >= hold.retry_at:
            del self._holds[snap.robot_id]
            ep = self._episodes.get(snap.robot_id) or _Episode(now, snap.xy)
            return [self._action(snap, ep, now, HOLD_CLEARED, RESEND, task_id=hold.task_id, detail='retry')]
        return []

    def on_failure(self, now: float, snap: RobotSnapshot, task_id: str, loaded: bool,
                   retry: bool = True) -> list[Action]:
        """작업 실패 보고 (TaskStatus FAILED, 취소 아님). 실패는 판단 한 번으로 친다.

        짐을 안 실었으면 큐로 되돌린다(로봇은 대기 자리로). 짐을 실었으면 같은 로봇에게 간격을 두고 다시 낸다
        (retry False = 진짜 못 함이면 붙잡아 직원 확인을 기다린다). 에피소드가 없으면 그 자리에서 연다 (실패 = 막힘).
        """
        if not self.config.enabled:
            return []
        cfg = self.config
        out = []
        ep = self._episodes.get(snap.robot_id)
        if ep is not None and math.dist(snap.xy, ep.xy) > cfg.release_m:
            # 지난 에피소드 자리에서 이미 나아간 뒤의 실패: 지금 자리에서 새로 연다
            out += self._end(now, snap, ep, 'advanced', progress=True)
            ep = None
        if ep is None:
            ep = self._open(now, snap.xy, snap.robot_id, task_id)
            out.append(self._action(snap, ep, now, EPISODE_START, NONE, detail='failure'))
        ep.decided = True
        if loaded:
            block = self._blocks.setdefault(task_id, _Block())
            fails = self._count_fail(self._gap_fails, task_id, snap.robot_id)
            total = self._count_fail(self._total_fails, task_id, snap.robot_id)
            if retry:
                # 간격은 작업 실패 수로 (자리에 닿아 장부가 새로 열려도 10 s로 돌아가지 않게)
                delay = min(cfg.retry_first_s * 2 ** (fails - 1), cfg.retry_max_s)
                block.retries += 1
                self._holds[snap.robot_id] = _Hold(task_id, retry_at=now + delay)
                out.append(self._action(snap, ep, now, FAILURE, HOLD, task_id=task_id,
                                        detail=f'retry_in_{delay:g}s'))
            else:
                self._holds[snap.robot_id] = _Hold(task_id)
                out.append(self._action(snap, ep, now, FAILURE, HOLD, task_id=task_id, detail='needs_staff'))
        else:
            out.append(self._action(snap, ep, now, FAILURE, REQUEUE, task_id=task_id, detail='unloaded'))
            # 빈 주문은 로봇이 바뀌며 큐로 돈다: 로봇과 상관없이 작업 실패 수로 센다 (실은 작업의 total과 같은 장부, 로봇 '')
            total = self._count_fail(self._total_fails, task_id, '')
        out += self._maybe_call(now, snap, ep, task_id=task_id)
        if (cfg.loaded_fail_call_n > 0 and total >= cfg.loaded_fail_call_n
                and task_id not in self._fail_called and task_id not in self._called_tasks and not ep.called
                and not (self._blocks.get(task_id) and self._blocks[task_id].called) and not self._called_here(snap)):
            self._fail_called.add(task_id)
            self._called_tasks.add(task_id)
            ep.called = True
            if task_id in self._blocks:
                self._blocks[task_id].called = True
            self._spot_call[snap.robot_id] = (now, snap.xy)
            self.staff_calls += 1
            out.append(self._action(snap, ep, now, STAFF_CALL, CALL, task_id=task_id, detail='repeated_failure'))
        return out

    # ---- 안쪽 ----

    def _open(self, start: float, xy, robot_id: str, task_id: str) -> _Episode:
        ep = self._episodes[robot_id] = _Episode(start, xy, task_id=task_id)
        if task_id:
            block = self._blocks.setdefault(task_id, _Block())
            if block.open_n == 0:
                block.since = start
            block.open_n += 1
        return ep

    def _end(self, now: float, snap: RobotSnapshot, ep: _Episode, detail: str, progress: bool,
             at: Optional[float] = None) -> list[Action]:
        """에피소드를 닫고 작업 장부 시계를 멈춘다(at: 막힘이 끝난 시각, 기본 now). progress(그 작업을 든 채
        나아감·자리에 닿음)면 장부를 지운다. 장부가 이미 지워졌으면(task_done) 되살리지 않는다."""
        out = [self._action(snap, ep, now, EPISODE_END, NONE, detail=detail)]
        del self._episodes[snap.robot_id]
        block = self._blocks.get(ep.task_id) if ep.task_id else None
        if block is not None:
            if progress and snap.task_id == ep.task_id:
                del self._blocks[ep.task_id]
                if detail == 'advanced':
                    # 정말 나아갔다(1 m): 다시 내기 간격은 처음부터. 자리에 닿기만 한 것(station)은 그 자리 실패 고리라
                    # 간격을 이어 간다. 직원 호출용 실패 수는 어느 쪽이든 이어 센다
                    self._gap_fails.pop(ep.task_id, None)
                    self._called_tasks.discard(ep.task_id)
            else:
                block.open_n = max(block.open_n - 1, 0)
                if block.open_n == 0:
                    block.closed_s += max((now if at is None else at) - block.since, 0.0)
        return out

    def _update_one(self, now: float, snap: RobotSnapshot) -> list[Action]:
        cfg = self.config
        rid = snap.robot_id
        out: list[Action] = []
        ep = self._episodes.get(rid)
        end, progress = '', False
        if ep is not None:
            if snap.task_id or snap.held:
                ep.idle_since = None
            elif ep.idle_since is None:
                ep.idle_since = now
            if math.dist(snap.xy, ep.xy) > cfg.release_m:
                end, progress = 'advanced', True
            elif snap.task_id and not snap.held and not snap.moving_phase:
                end, progress = 'station', True     # 도킹·싣기·내리기: 자리에 닿았다
            elif snap.task_id and not snap.server_task and not snap.held and snap.task_id != ep.task_id:
                end = 'new_task'           # 다른 일을 받았다 (막힌 일은 다른 로봇에게 갔거나 끝났다)
            elif ep.idle_since is not None and now - ep.idle_since >= cfg.done_grace_s:
                end = 'done'               # 일이 없어졌다 (작업 끝·대기 자리 도착). 막힘은 일이 없어진 때 끝났다
        if end == 'advanced' and rid in self._holds and snap.held:
            # 붙잡힌 로봇이 1 m 넘게 옮겨졌다(직원·대치 양보): 자리가 바뀌었으니 바로 새 번호로 다시
            hold = self._holds.pop(rid)
            out.append(self._action(snap, ep, now, HOLD_CLEARED, RESEND, task_id=hold.task_id, detail='advanced'))
            out += self._end(now, snap, ep, 'advanced', progress=False)
            self._blocks.pop(hold.task_id, None)
            self._anchor[rid] = (snap.xy, now)
            return out
        if end:
            out += self._end(now, snap, ep, end, progress, at=ep.idle_since if end == 'done' else None)
            self._anchor[rid] = (snap.xy, now)
            ep = None
        if ep is None:
            # 에피소드를 열 후보: 작업을 들고 이동 단계인데, 구역 줄서기가 아닌 로봇. 짐을 든 채 붙잡혀 서 있는 로봇도
            # (직원 확인·1 m 옮겨진 뒤 다시 내려는데 로봇이 고장 모드라 못 받으면, 안 열면 호출 없이 영영 선다, 12/4 검토)
            eligible = (bool(snap.task_id) and (snap.moving_phase or snap.held) and not snap.zone_waiting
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
            ep = self._open(anchor[1], anchor[0], rid, '' if snap.server_task else snap.task_id)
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
            # 다른 길은 Task.via_poses가 생긴 뒤 (v3 5단계). 목표를 든 채 기다린다 (막은 것이 사라지면 스스로 간다)
            return self._action(snap, ep, now, DECIDE, WAIT, detail='no_alt_route')
        return self._action(snap, ep, now, DECIDE, REQUEUE, detail='unloaded')

    def _maybe_call(self, now: float, snap: RobotSnapshot, ep: _Episode, task_id: str = '') -> list[Action]:
        cfg = self.config
        if ep.called or not (snap.task_id or task_id or snap.held):
            return []
        block = self._blocks.get(ep.task_id) if ep.task_id else None
        if (block is not None and block.called) or (ep.task_id and ep.task_id in self._called_tasks):
            ep.called = True              # 이 작업은 이미 직원을 불렀다 (다른 로봇 에피소드·지워진 장부): 또 부르지 않는다
            return []
        if self._called_here(snap):
            return []                     # 이 로봇이 이 자리에서 이미 불렀다 (고장 호출 등, 직원 확인 전): 같은 사건
        low = cfg.low_battery_percent > 0 and snap.battery_percent <= cfg.low_battery_percent
        blocked = self._blocked(ep, now)  # 이 작업이 막힌 시간 (넘기기 앞 로봇들 포함, 겹친 시간은 한 번)
        if blocked < cfg.call_s and not low:
            return []
        ep.called = True
        if block is not None:
            block.called = True
        if ep.task_id:
            self._called_tasks.add(ep.task_id)
        self._spot_call[snap.robot_id] = (now, snap.xy)
        self.staff_calls += 1
        return [self._action(snap, ep, now, STAFF_CALL, CALL, task_id=task_id,
                             detail='battery_low' if blocked < cfg.call_s else 'timeout')]

    def _called_here(self, snap: RobotSnapshot) -> bool:
        prev = self._spot_call.get(snap.robot_id)
        return prev is not None and math.dist(snap.xy, prev[1]) <= self.config.release_m

    def _blocked(self, ep: _Episode, now: float) -> float:
        block = self._blocks.get(ep.task_id) if ep.task_id else None
        return block.total(now) if block is not None else now - ep.start

    def _action(self, snap: RobotSnapshot, ep: _Episode, now: float, event: str, action: str,
                task_id: str = '', detail: str = '') -> Action:
        return Action(
            robot_id=snap.robot_id, event=event, action=action, episode_start=ep.start, t=now,
            reason=snap.stop_reason, task_id=task_id or ep.task_id or snap.task_id, detail=detail,
            numbers={'elapsed_s': round(now - ep.start, 2), 'moved_m': round(math.dist(snap.xy, ep.xy), 3),
                     'blocked_s': round(self._blocked(ep, now), 2),
                     'battery_percent': round(snap.battery_percent, 1), 'loaded': snap.loaded,
                     'staff_calls': self.staff_calls})
