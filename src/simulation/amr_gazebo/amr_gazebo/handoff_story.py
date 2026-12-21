"""음식·빈 그릇 주고받기의 사람 쪽 (realism handoff). rclpy를 import하지 않는다 (단위 테스트용).

계약: ~/Downloads/시연이야기_1205/계약_주고받기.md (12/5 총괄). 누가 무엇을 하나는 로봇이 선 정차 자리와 판 단계로 정한다:
  매장 stall_N    loading   매장 직원이 음식을 쟁반에 올리고 '출발'                       by staff
  테이블 tNN      unloading 앉아 있던 손님이 일어나 한 걸음 와서 음식을 식탁에 옮기고 앉음   by guest
  테이블 tNN      loading   같은 동작으로 빈 그릇을 쟁반에 올리고 '보내기'                 by guest
  퇴식구 return_N unloading 퇴식구 직원이 로봇 옆으로 와 빈 그릇을 선반에 넣음            by staff
걸리는 시간 d(단계 시작부터 '받았어요/출발'까지)는 계약 범위 RANGES 안에서 task_id·phase 해시(FNV-1a)로 고른다 —
fleet_handoff_system 플러그인(그릇·직원 몸, include/amr_gazebo/handoff.hpp)이 같은 해시로 같은 값을 얻는다. 사람 동작(대본) 길이는
정해져 있고 나머지(d − 대본)는 사람이 로봇을 알아채기까지 늦음으로 대본 앞에 둔다. 이 노드는 d에 handoff_done을 낸다.
손님 몸 시각표 GUEST는 handoff.hpp kG*와 같다 (test_handoff_story가 맞춰 본다).
단계가 시작될 때 그 테이블에 앉은 손님이 없으면 주기마다 다시 본다(tick): 늦게 와 앉은 손님이 그 순간 대본을 시작한다.
안전망(12/5 총괄, 원인과 상관없이): 로봇이 loading·unloading을 알렸는데 그 (작업, 단계)에 SAFETY_S 안에 handoff_done을 못 냈으면
by staff로 한 번 낸다 — 받는 손님 없음·정차 자리를 못 알아봄(AMCL 도착 vs 정답 위치 판정)·무엇이든. 관제 예외 관리가 꺼진 판에서는
이것이 유일한 풀림이다 (로봇 직원 호출 60 s보다 먼저 풀린다). 보이는 직원 동작은 아직 없다 (화면은 연우 시안 뒤).
정차 자리는 작업 표(/fleet/task_table)의 pickup·dropoff를 먼저 믿고, 없으면 로봇 위치에서 STATION_FAR_R 안 가장 가까운 자리,
그것도 없으면 가장 가까운 자리를 신호의 station으로만 쓴다 (사람 동작 없음).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# 계약 범위 [s] (12/5 09:50 총괄 확정) — handoff.hpp range_of와 같다
RANGES: Dict[str, Tuple[float, float]] = {
    'stall_load': (10.0, 16.0),
    'table_unload': (8.0, 12.0),
    'table_load': (12.0, 20.0),
    'return_unload': (8.0, 14.0),
}
# 손님 대본 [s, 대본 시작부터] — handoff.hpp kG*와 같다.
#   0 일어섬(stand_up) → step_out 로봇 쪽 한 걸음 → dip 손 뻗기(몸을 내림, reach_in) → 그릇 x1~x3 → undip(reach_out)
#   → step_back 의자로 → done '받았어요/보내기' · 앉기 시작 → end 평소대로
GUEST = {'step_out': (1.4, 2.2), 'dip': 2.3, 'x1': 3.7, 'x2': 4.4, 'x3': 5.1, 'undip': 5.2,
         'step_back': (6.6, 7.4), 'done': 7.8}
# 물러서기 (12/5 연우 C안): 받은 손님은 몸을 돌려 걷지 않고 의자 쪽으로 한 걸음(STEP_M) 뒷걸음하며 BACK_TURN_RATE로 식탁 쪽을 본다
# (actor walk_back, guest-mix). 식탁을 다 보고 선 뒤(place) 그릇을 놓고(kXferS) 앉는다 — 들고 있는 채 앉으면 손이 쟁반을 떠난다.
# 도는 각도가 손님마다 달라(로봇 쪽 의자 180°, 옆 의자 약 60°) place·sit·end는 손님마다 guest_times로 정한다. 로봇 done 7.8은 그대로
BACK_TURN_RATE = 1.2     # 뒷걸음하며 식탁 쪽으로 도는 최고 [rad/s] (handoff.hpp kGBackTurnRate)
PLACE_MARGIN_S = 0.45    # 각도/속도 뒤 놓기까지 여유: 돌기 이득 4의 끝 꼬리(0.3 → 0.03 rad 약 0.6 s)를 기다린다 (kGPlaceMargin)
XFER_S = 0.7             # 손 → 식탁 그릇 옮김 (handoff.hpp kXferS)
SIT_AFTER_S = 0.1        # 다 놓은 뒤 앉기까지
SIT_S = 0.3              # 앉기 시작 → 대본 끝


def guest_times(turn: float) -> Tuple[float, float, float]:
    """뒷걸음하며 돌 각도 [rad] → (놓기 시작, 앉기 시작, 끝) [대본 s]. handoff.hpp guest_place_el과 같다"""
    place = GUEST['step_back'][0] + max(GUEST['step_back'][1] - GUEST['step_back'][0], abs(turn) / BACK_TURN_RATE) + PLACE_MARGIN_S
    sit = place + XFER_S + SIT_AFTER_S
    return place, sit, sit + SIT_S


GUEST['end'] = guest_times(math.pi)[2]   # 가장 늦은 끝 (180° 도는 손님) — 손님이 아직 바쁜가 볼 때
STATION_R = 0.6          # 로봇이 정차 자리 이만큼 안이면 거기 선 것 (handoff.hpp kStationR)
STATION_FAR_R = 1.0      # 그 안에 없으면 이 안의 가장 가까운 자리 (handoff.hpp kStationFarR, 12/5 총괄 C)
SAFETY_S = 45.0          # 단계 시작부터 이만큼 handoff_done이 없으면 직원이 대신 받은 것으로 by staff (원인 무관, 12/5 총괄)
                         # 계약 범위 최대 20 s + 늦은 손님 여유, 로봇 직원 호출(handoff_timeout_s 60)보다 먼저
TABLE_BACK_M = 1.2       # 4인 테이블 가운데 = 정차 자리에서 로봇이 보는 쪽으로 1.2 m (stations_restaurant.yaml 근거)
TABLE_SEAT_R = 1.0       # 테이블 가운데에서 이 안에 앉은 손님이 그 테이블 손님
GUEST_REACH_DIP_M = 0.07  # 손 뻗는 손님 몸을 이만큼 내린다 (amr_guest_actor reach_z -0.05 아래)
GUEST_SEATED_DIP_M = 0.03  # 앉은 손님 몸 (dynamic_obstacles_node seated_dip)
# 주고받기 중 몸 높이는 빨리 바꾼다: 0 ↔ -0.07을 천천히(최고 0.3 m/s, 이득 2) 가면 앉기 띠(-0.015~-0.05)에 약 0.5 s 머물러
# actor가 앉아 버린다 (고르기 0.2 s보다 김, 12/5 새 눈). 이득 30·최고 1.5 m/s면 띠를 0.05 s 안에 지난다
HANDOFF_Z_GAIN = 30.0
HANDOFF_Z_MAX_V = 1.5
# 사람은 앉은 채 의자 위에서 몸을 돌리지 않는다: 일어선 뒤(대본 0 + STAND_TURN_S) 로봇 쪽으로 돌고, 의자로 돌아갈 때
# (step_back) 식탁 쪽으로 돌아 선 채 다 돈 뒤 앉는다 (12/5 GCP story_on: 받는 손님이 앉은 채 120° 돌고 앉은 뒤 130° 돎).
# 로봇 쪽 의자 손님은 식탁을 보고 있어 로봇까지 180° — 손 뻗기(dip) 전에 다 돌게 돌기 최고 속도를 올린다
STAND_TURN_S = 0.8
HANDOFF_TURN_GAIN = 4.0      # 바라볼 방향 오차 → 돌기 속도 (1/s, dynamic_obstacles_node)
HANDOFF_TURN_MAX = 3.0       # 그 최고 [rad/s] (180°를 약 1.1 s)
STEP_M = 0.45            # 의자에서 로봇 쪽 한 걸음 (의자 → 로봇 앞면 약 0.88 m, 장면표 W5)
SIT_NEAR_M = 0.25        # 의자 이 안에서만 그 자리에 앉는다 (= guest_actor_sdf SEAT_SNAP_M); 밖이면 선 채 의자로 계속 걷는다
SIT_WALK_S = 1.0         # 의자 앞에서 앉기까지 (거둔 손님 마지막 1 s)
RETURN_S = 2.5           # 거둔 손님이 의자로 돌아가 앉는 시간 (한 걸음 0.45 m + 앉기)
HOLD_AFTER_S = 30.0      # 주문한 테이블 손님은 작업이 끝나고도 이만큼 더 앉아 있다 (12/5 총괄: 하역 끝 + 30 s)
STEP_KEEP_M = 0.62       # 한 걸음 뒤 로봇 가운데까지 최소 (로봇 반길이 0.28 + 0.34)


def unit_hash(s: str) -> float:
    """FNV-1a 32비트 → [0, 1) (handoff.hpp unit_hash와 같다)"""
    h = 2166136261
    for b in s.encode('utf-8'):
        h = ((h ^ b) * 16777619) & 0xffffffff
    return h / 4294967296.0


def duration(kind: str, task: str, phase: str) -> float:
    lo, hi = RANGES[kind]
    return lo + unit_hash(f'{task}/{phase}') * (hi - lo)


def kind_of(station: str, phase: str) -> Optional[str]:
    if station.startswith('stall_') and phase == 'loading':
        return 'stall_load'
    if station.startswith('return_') and phase == 'unloading':
        return 'return_unload'
    if len(station) == 3 and station[0] == 't' and station[1:].isdigit():
        return {'unloading': 'table_unload', 'loading': 'table_load'}.get(phase)
    return None


def by_staff(kind: str) -> bool:
    return kind in ('stall_load', 'return_unload')


def station_at(stations: Dict[str, Tuple[float, float, float]], x: float, y: float) -> Optional[str]:
    best, bd = None, STATION_FAR_R
    for name, (sx, sy, _) in stations.items():
        d = math.hypot(sx - x, sy - y)
        if d < bd:
            best, bd = name, d
    return best


def table_center(station: Tuple[float, float, float]) -> Tuple[float, float]:
    x, y, yaw = station
    return x + TABLE_BACK_M * math.cos(yaw), y + TABLE_BACK_M * math.sin(yaw)


def axis_yaw_of(seat: Tuple[float, float], face: Tuple[float, float]) -> float:
    """seat_face가 돌려준 볼 점 → 그 방향 [rad]"""
    return math.atan2(face[1] - seat[1], face[0] - seat[0])


def seat_face(seat: Tuple[float, float], table: Tuple[float, float]) -> Tuple[float, float]:
    """의자에 앉은 사람이 보는 점: 식탁 가운데 쪽을 가장 가까운 축(0·90·180·270°)으로 맞춘 1 m 앞.
    앉은 손님 몸은 식탁 축을 본다 (guest_facing seated_still) — 식탁 가운데(모서리 의자는 약 26° 비스듬)를 보고 앉으면
    앉은 뒤 축으로 다시 돈다."""
    a = math.atan2(table[1] - seat[1], table[0] - seat[0])
    a = round(a / (math.pi / 2)) * (math.pi / 2)
    return seat[0] + math.cos(a), seat[1] + math.sin(a)


@dataclass
class Handoff:
    robot: str
    task: str
    phase: str
    station: str
    kind: str
    t0: float
    guest: Optional[str] = None       # 손님 동작이면 그 손님 id (없으면 아무도 안 받음)
    seat: Tuple[float, float] = (0.0, 0.0)   # 그 손님이 앉아 있던 자리
    robot_xy: Optional[Tuple[float, float]] = None   # 단계 시작 때 실제 로봇 자리 (Nav2 도착 허용만큼 정차 자리와 어긋남)
    done_sent: bool = False
    late: Optional[float] = None      # 늦게 와 앉은 손님: 이 시각에 대본을 시작한다 (늦음 없음)
    back_turn: Optional[float] = None  # 뒷걸음하며 돌 각도 (물러서기 시작 때 한 번 정함)
    forced_at: Optional[float] = None  # 안전망: 이 시각에 직원이 대신 받은 것으로 냄 (SAFETY_S)

    def duration(self) -> float:
        return duration(self.kind, self.task, self.phase)

    def done_at(self) -> float:
        if self.forced_at is not None:
            return self.forced_at
        if self.late is not None:
            return self.late + GUEST['done']
        return self.t0 + self.duration()

    def start(self) -> float:
        """사람 대본 시작 (손님: d − GUEST done만큼 늦게, 늦게 온 손님은 온 때)"""
        if self.late is not None:
            return self.late
        return self.t0 + max(0.0, self.duration() - GUEST['done'])

    def message(self) -> str:
        return json.dumps({'robot_id': self.robot, 'task_id': self.task, 'phase': self.phase,
                           'by': 'staff' if by_staff(self.kind) or self.forced_at is not None else 'guest', 'station': self.station},
                          ensure_ascii=False)


@dataclass
class Story:
    """로봇 판 사건 → 사람 동작. stations: 이름 → (x, y, yaw)"""
    stations: Dict[str, Tuple[float, float, float]]
    active: Dict[str, Handoff] = field(default_factory=dict)      # 로봇 → 지금 주고받기
    returning: Dict[str, Tuple[Tuple[float, float], float, Tuple[float, float]]] = field(default_factory=dict)
    finishing: Dict[str, Handoff] = field(default_factory=dict)
    # 손님 → 받은 주고받기: 로봇이 done 뒤 떠나도 손님은 자기 대본(뒷걸음·놓기·앉기)을 끝까지 한다 (12/5 C안: 놓기가 done 뒤)
    # 손님 → (의자, 끝 시각, 볼 점): 로봇이 받기 전에 떠나 동작을 거둔 손님이 의자로 돌아가 앉는다
    _last: Dict[str, Tuple[str, int, str]] = field(default_factory=dict)
    orders: Dict[str, Tuple[str, Optional[float]]] = field(default_factory=dict)
    task_stations: Dict[str, Tuple[str, str]] = field(default_factory=dict)
    # 작업 id → (pickup, dropoff): 판 단계의 정차 자리는 로봇 위치보다 작업 표를 먼저 믿는다 (12/5 총괄 C)
    # 작업 id → (기다리는 테이블, 끝난 시각 또는 None): 주문한 테이블 손님은 자리를 지킨다 (12/5 총괄 10:2x)

    def on_table(self, rows, t: float) -> None:
        """/fleet/task_table 한 번. rows: (task_id, task_type, pickup, dropoff, state).
        배달(0)은 dropoff 테이블, 회수(3)는 pickup 테이블이 손님을 기다린다. 대기·진행(0·1) 동안 + 완료(2) 뒤 HOLD_AFTER_S.
        실패(3)는 바로 놓는다."""
        seen = set()
        self.task_stations = {task: (pickup, dropoff) for task, _, pickup, dropoff, _ in rows}
        for task, typ, pickup, dropoff, state in rows:
            station = dropoff if typ == 0 else pickup if typ == 3 else ''
            if station not in self.stations or kind_of(station, 'unloading') != 'table_unload':
                continue
            seen.add(task)
            prev = self.orders.get(task)
            if state in (0, 1):
                self.orders[task] = (station, None)
            elif state == 2:
                if prev is not None:     # 처음부터 끝난 작업·이미 놓은 작업은 다시 잡지 않는다 (표에 완료 행이 남는다)
                    self.orders[task] = (station, prev[1] if prev[1] is not None else t)
            else:
                self.orders.pop(task, None)
        for task, (station, done) in list(self.orders.items()):
            if done is not None and t - done >= HOLD_AFTER_S:
                del self.orders[task]
            elif task not in seen and done is None:
                self.orders[task] = (station, t)       # 표에서 빠짐: 끝난 것으로 보고 HOLD_AFTER_S 뒤 놓는다

    def awaited(self, t: float) -> List[str]:
        """지금 손님이 자리를 지켜야 하는 테이블 정차 자리들"""
        return sorted({st for st, done in self.orders.values() if done is None or t - done < HOLD_AFTER_S})

    def holds(self, xy: Tuple[float, float], t: float) -> Optional[str]:
        """앉은 손님 자리 xy가 기다리는 테이블에 속하면 그 테이블 (일과대로 떠나지 않는다), 아니면 None"""
        for st in self.awaited(t):
            cx, cy = table_center(self.stations[st])
            if math.hypot(xy[0] - cx, xy[1] - cy) < TABLE_SEAT_R:
                return st
        return None

    def on_status(self, robot: str, task: str, state: int, phase: str, t: float,
                  robot_xy: Optional[Tuple[float, float]], guests: Dict[str, Tuple[float, float, bool]]) -> Tuple[Optional[Handoff], str]:
        """판 사건 하나. guests: 손님 id → (x, y, 앉음). 새로 시작한 주고받기와 기록할 말(없으면 '')을 돌려준다."""
        key = (task, state, phase)
        if self._last.get(robot) == key:
            return None, ''
        self._last[robot] = key
        cur = self.active.get(robot)
        if cur is not None and not (state == 1 and phase == cur.phase and task == cur.task):
            del self.active[robot]          # 로봇이 떠남: 사람은 동작을 거둔다 (done은 안 낸다)
            if cur.guest and cur.done_sent and cur.forced_at is None and cur.start() <= t < cur.start() + GUEST['end']:
                self.finishing[cur.guest] = cur  # 다 받고 떠남: 손님은 뒷걸음·놓기·앉기를 이어 한다
            elif cur.guest and cur.start() <= t < cur.start() + GUEST['end']:
                # 일어나 있던 손님은 의자로 돌아가 앉는다 (12/5 새 눈: 그 자리에 0.45 m 앞에 앉아 버림)
                self.returning[cur.guest] = (cur.seat, t + RETURN_S,
                                             seat_face(cur.seat, table_center(self.stations[cur.station])))
        if state != 1 or phase not in ('loading', 'unloading'):
            return None, ''
        # 정차 자리: 작업 표(loading = pickup, unloading = dropoff)를 먼저, 없으면 로봇 위치 (STATION_FAR_R 안 가장 가까운 자리)
        listed = self.task_stations.get(task, ('', ''))[0 if phase == 'loading' else 1]
        station = listed if listed in self.stations else None
        if station is None and robot_xy is not None:
            station = station_at(self.stations, *robot_xy)
        kind = kind_of(station or '', phase)
        if kind is None:
            # 사람 동작 없이 안전망만 (SAFETY_S 뒤 by staff). station은 가장 가까운 자리
            if station is None and robot_xy is not None and self.stations:
                station = min(self.stations, key=lambda k: math.hypot(self.stations[k][0] - robot_xy[0],
                                                                       self.stations[k][1] - robot_xy[1]))
            self.active[robot] = Handoff(robot, task, phase, station or '', 'none', t)
            return None, (f'{robot} {phase} @ {station or "?"}: 사람 동작이 없는 자리 — '
                          f'{SAFETY_S:g} s 안에 아무도 안 받으면 직원이 대신 받는다')
        h = Handoff(robot, task, phase, station, kind, t)
        note = ''
        if robot_xy is None:
            robot_xy = self.stations[station][:2]
        h.robot_xy = (float(robot_xy[0]), float(robot_xy[1]))
        if math.hypot(robot_xy[0] - self.stations[station][0], robot_xy[1] - self.stations[station][1]) > STATION_R:
            note = (f'{robot} {phase} @ {station}: 정차 자리에서 '
                    f'{math.hypot(robot_xy[0] - self.stations[station][0], robot_xy[1] - self.stations[station][1]):.2f} m 벗어나 섰다 — 그래도 주고받는다')
        if not by_staff(kind):
            h.guest, h.seat = self._receiver(station, robot_xy, guests)
            if h.guest is None:
                note = (f'{robot} {phase} @ {station}: 그 테이블에 앉은 손님이 없다 — 늦게 와 앉는 손님을 기다린다 '
                        f'({SAFETY_S:g} s에 직원이 대신 받음)')
        self.active[robot] = h
        return h, note

    def _receiver(self, station: str, xy: Tuple[float, float],
                  guests: Dict[str, Tuple[float, float, bool]]) -> Tuple[Optional[str], Tuple[float, float]]:
        """그 테이블(가운데 TABLE_SEAT_R 안)에 앉은 손님 중 로봇에 가장 가까운 손님. 다른 주고받기 중이거나 의자로 돌아가는 손님은 뺀다"""
        cx, cy = table_center(self.stations[station])
        busy = {h.guest for h in self.active.values() if h.guest} | set(self.returning) | set(self.finishing)
        near = [(math.hypot(gx - xy[0], gy - xy[1]), gid)
                for gid, (gx, gy, seated) in guests.items()
                if seated and gid not in busy and math.hypot(gx - cx, gy - cy) < TABLE_SEAT_R]
        if not near:
            return None, (0.0, 0.0)
        gid = min(near)[1]
        return gid, guests[gid][:2]

    def waiting(self) -> bool:
        """아직 handoff_done을 안 낸 주고받기가 있나 (tick을 부를 까닭)"""
        return any(not h.done_sent for h in self.active.values())

    def tick(self, t: float, guests: Dict[str, Tuple[float, float, bool]]) -> List[str]:
        """주기마다: 받는 손님이 없던 테이블 주고받기에 늦게 와 앉은 손님을 붙이고(그 순간 대본 시작),
        원인과 상관없이 SAFETY_S까지 handoff_done을 못 냈으면 직원이 대신 받은 것으로 한다. 기록할 말들을 돌려준다."""
        notes = []
        for robot, h in self.active.items():
            if h.done_sent or h.forced_at is not None:
                continue
            if h.guest is None and h.kind in ('table_unload', 'table_load') and t - h.t0 < SAFETY_S:
                gid, seat = self._receiver(h.station, h.robot_xy or self.stations[h.station][:2], guests)
                if gid is not None:
                    h.guest, h.seat, h.late = gid, seat, t
                    notes.append(f'{robot} 늦은 받는 손님 {gid} (대기 {t - h.t0:.1f} s) @ {h.station} {h.phase}')
            if t - h.t0 >= SAFETY_S:
                why = ('사람 동작 없는 자리' if h.kind == 'none' else '받는 손님 없음' if h.guest is None and not by_staff(h.kind)
                       else f'{h.guest or "직원"} 동작이 아직 안 끝남')
                h.forced_at = t
                if h.guest and h.start() <= t < h.start() + GUEST['end']:
                    self.returning[h.guest] = (h.seat, t + RETURN_S,
                                               seat_face(h.seat, table_center(self.stations[h.station])))
                    h.guest = None
                notes.append(f'{robot} 받는 손님 없음 → 직원이 대신 받음 @ {h.station or "?"} {h.phase} '
                             f'(대기 {t - h.t0:.1f} s, {why})')
        return notes

    def guest_plan(self, guest: str, t: float, xy: Optional[Tuple[float, float]] = None
                   ) -> Optional[Tuple[Optional[Tuple[float, float]], Tuple[float, float], float]]:
        """그 손님이 주고받기 중이면 (가야 할 자리 또는 None = 제자리, 바라볼 점, 몸 높이 목표), 아니면 None.
        늦음 동안은 앉은 채 로봇을 본다. xy(손님 몸 자리)를 주면 의자에서 SIT_NEAR_M 밖일 때는 시간이 다 돼도
        앉지 않고 선 채 의자로 계속 걷는다 (로봇·다른 손님에 막혀 늦으면 통로에 앉아 버림 — 12/5 총괄)."""
        def far(seat):
            return xy is not None and math.hypot(xy[0] - seat[0], xy[1] - seat[1]) > SIT_NEAR_M
        back = self.returning.get(guest)
        if back is not None:
            seat, until, look = back
            if until - t <= SIT_WALK_S and far(seat):
                self.returning[guest] = (seat, t + SIT_WALK_S, look)   # 의자에 닿을 때까지 앉기를 미룬다
                return seat, look, 0.0
            if t >= until:
                del self.returning[guest]
            else:
                if until - t > 1.0:
                    return seat, look, 0.0
                return None, look, -GUEST_SEATED_DIP_M        # 그 자리에 앉는다 (앉으며 끌리지 않게)
        fin = self.finishing.get(guest)
        if fin is not None and t - fin.start() >= GUEST['end']:
            del self.finishing[guest]
            fin = None
        for h in list(self.active.values()) + ([fin] if fin is not None else []):
            if h.guest != guest:
                continue
            el = t - h.start()
            if t < h.t0 or el >= GUEST['end']:
                return None
            # 한 걸음·바라보기는 실제 로봇 자리 기준 (12/5 총괄 안전 검토: 정차 자리 점으로 재면 로봇이 의자 쪽으로
            # 0.1 m 넘게 어긋나 섰을 때 손님 몸(구 0.25)이 로봇 앞면·쟁반에 닿을 수 있다 — 직원은 이미 실제 자리를 따름)
            sx, sy = h.robot_xy if h.robot_xy is not None else self.stations[h.station][:2]
            seat = h.seat
            d = math.hypot(sx - seat[0], sy - seat[1]) or 1.0
            step = max(0.0, min(STEP_M, d - STEP_KEEP_M))
            out = (seat[0] + (sx - seat[0]) / d * step, seat[1] + (sy - seat[1]) / d * step)
            table = seat_face(seat, table_center(self.stations[h.station]))
            if el < 0.0:
                return None, table, -GUEST_SEATED_DIP_M              # 늦음: 앉은 채 식탁을 본다 (의자 위에서 돌지 않음)
            if el < STAND_TURN_S:
                return seat, table, 0.0                              # 일어서기: 식탁을 본 채 선다
            if el < GUEST['step_out'][0]:
                return seat, (sx, sy), 0.0                           # 선 뒤 로봇 쪽으로 돈다
            if el < GUEST['dip']:
                return out, (sx, sy), 0.0
            if el < GUEST['undip']:
                return out, (sx, sy), -GUEST_REACH_DIP_M
            if el < GUEST['step_back'][0]:
                return out, (sx, sy), 0.0
            if h.back_turn is None:                                  # 물러서기 시작: 로봇을 보던 방향 → 식탁 축
                face = math.atan2(sy - out[1], sx - out[0])
                h.back_turn = math.atan2(math.sin(axis_yaw_of(seat, table) - face), math.cos(axis_yaw_of(seat, table) - face))
            _, sit, end = guest_times(h.back_turn)
            if el >= end:
                return None
            if el < sit:
                return seat, table, 0.0                              # 뒷걸음하며 식탁 쪽으로 돌고, 선 채 그릇을 놓는다
            if far(seat):                                            # 막혀 의자에 못 닿음: 의자로 돌아가 닿은 뒤 앉는다
                self.returning[guest] = (seat, t + SIT_WALK_S, table)
                return seat, table, 0.0
            return None, table, -GUEST_SEATED_DIP_M                  # 놓은 뒤 그 자리에 앉는다 (끌지 않음, lively와 같은 꼴)
        return None

    def turn_max(self, guest: str, t: float) -> float:
        """그 손님 몸 돌기 최고 [rad/s]: 물러서기(뒷걸음)부터 앉기 전까지 BACK_TURN_RATE, 그 밖 HANDOFF_TURN_MAX"""
        for h in list(self.active.values()) + list(self.finishing.values()):
            if h.guest == guest and h.back_turn is not None:
                el = t - h.start()
                if GUEST['step_back'][0] <= el < guest_times(h.back_turn)[1]:
                    return BACK_TURN_RATE
        return HANDOFF_TURN_MAX

    def due(self, t: float) -> List[Handoff]:
        """지금 handoff_done을 낼 주고받기 (한 번씩). 손님 동작인데 받는 손님이 아직 없으면(직원 대신도 아니면) 안 낸다"""
        out = []
        for h in self.active.values():
            if not h.done_sent and (by_staff(h.kind) or h.guest or h.forced_at is not None) and t >= h.done_at():
                h.done_sent = True
                out.append(h)
        return out


def load_stations(path: str) -> Dict[str, Tuple[float, float, float]]:
    import yaml
    with open(path, encoding='utf-8') as f:
        return {k: tuple(float(v) for v in xyz) for k, xyz in yaml.safe_load(f)['stations'].items()}
