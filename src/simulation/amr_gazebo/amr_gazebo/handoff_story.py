"""음식·빈 그릇 주고받기의 사람 쪽 (realism handoff). rclpy를 import하지 않는다 (단위 테스트용).

계약: ~/Downloads/시연이야기_1205/계약_주고받기.md (12/5 총괄). 누가 무엇을 하나는 로봇이 선 정차 자리와 판 단계로 정한다:
  매장 stall_N    loading   직원이 카운터의 음식을 들어 쟁반에 올리고 '출발'          by staff
  테이블 tNN      unloading 앉아 있던 손님이 일어나 음식을 꺼내 식탁에 놓고 '받았어요'  by guest
  테이블 tNN      loading   손님이 일어나 빈 그릇을 쟁반에 올리고 '보내기'            by guest
  퇴식구 return_N unloading 퇴식구 직원이 빈 그릇을 선반에 내림                      by staff
시각표 TIMING은 여기 하나다: dynamic_obstacles_node(손님 몸·/fleet/handoff_done)와 fleet_handoff_system 플러그인
(그릇·직원 몸, realism_world가 SDF로 넘김)이 같은 값을 쓴다 — 두 곳이 같은 /fleet/task_status 사건에서 따로 시각을 잰다.
손님이 없으면(그 테이블에 앉은 손님 없음) 아무도 안 받는다: handoff_done을 내지 않는다 → 로봇(handoff_confirm)이
handoff_timeout_s 뒤 직원 호출 길로 간다 (현실과 같다).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# (reach_on, reach_off, move_start, move_s, done) [s, 단계 시작부터]. 계약 출발값 범위 안:
#   매장 싣기 8~15 s, 테이블 꺼내기 6~12 s, 테이블 올리기 8~20 s, 퇴식구 내리기 8~15 s.
#   손님은 앉아 있다 일어나(stand_up 1.2 s) 손을 뻗는다(reach_in 1.2 s) → 그릇은 3 s 넘어서 움직인다.
TIMING: Dict[str, Tuple[float, float, float, float, float]] = {
    'stall_load': (1.0, 6.5, 3.0, 2.5, 9.0),
    'table_unload': (0.5, 6.0, 3.2, 2.0, 8.0),
    'table_load': (0.5, 7.0, 3.4, 2.5, 10.0),
    'return_unload': (1.0, 6.5, 3.0, 2.5, 8.0),
}
STATION_R = 0.6          # 로봇이 정차 자리 이만큼 안이면 거기 선 것 (handoff.hpp kStationR)
TABLE_BACK_M = 1.2       # 4인 테이블 가운데 = 정차 자리에서 로봇이 보는 쪽으로 1.2 m (stations_restaurant.yaml 근거)
TABLE_SEAT_R = 1.0       # 테이블 가운데에서 이 안에 앉은 손님이 그 테이블 손님
GUEST_REACH_DIP_M = 0.07  # 손 뻗는 손님 몸을 이만큼 내린다 (amr_guest_actor reach_z -0.05 아래)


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
    best, bd = None, STATION_R
    for name, (sx, sy, _) in stations.items():
        d = math.hypot(sx - x, sy - y)
        if d < bd:
            best, bd = name, d
    return best


def table_center(station: Tuple[float, float, float]) -> Tuple[float, float]:
    x, y, yaw = station
    return x + TABLE_BACK_M * math.cos(yaw), y + TABLE_BACK_M * math.sin(yaw)


@dataclass
class Handoff:
    robot: str
    task: str
    phase: str
    station: str
    kind: str
    t0: float
    guest: Optional[str] = None       # 손님 동작이면 그 손님 id (없으면 아무도 안 받음)
    done_sent: bool = False

    def done_at(self) -> float:
        return self.t0 + TIMING[self.kind][4]

    def message(self) -> str:
        return json.dumps({'robot_id': self.robot, 'task_id': self.task, 'phase': self.phase,
                           'by': 'staff' if by_staff(self.kind) else 'guest', 'station': self.station},
                          ensure_ascii=False)


@dataclass
class Story:
    """로봇 판 사건 → 사람 동작. stations: 이름 → (x, y, yaw)"""
    stations: Dict[str, Tuple[float, float, float]]
    active: Dict[str, Handoff] = field(default_factory=dict)      # 로봇 → 지금 주고받기
    _last: Dict[str, Tuple[str, int, str]] = field(default_factory=dict)

    def on_status(self, robot: str, task: str, state: int, phase: str, t: float,
                  robot_xy: Tuple[float, float], guests: Dict[str, Tuple[float, float, bool]]) -> Tuple[Optional[Handoff], str]:
        """판 사건 하나. guests: 손님 id → (x, y, 앉음). 새로 시작한 주고받기와 기록할 말(없으면 '')을 돌려준다."""
        key = (task, state, phase)
        if self._last.get(robot) == key:
            return None, ''
        self._last[robot] = key
        cur = self.active.get(robot)
        if cur is not None and not (state == 1 and phase == cur.phase and task == cur.task):
            del self.active[robot]          # 로봇이 떠남: 사람은 동작을 거둔다 (done은 안 낸다)
        if state != 1 or phase not in ('loading', 'unloading'):
            return None, ''
        station = station_at(self.stations, *robot_xy)
        kind = kind_of(station or '', phase)
        if kind is None:
            return None, ''
        h = Handoff(robot, task, phase, station, kind, t)
        note = ''
        if not by_staff(kind):
            cx, cy = table_center(self.stations[station])
            near = [(math.hypot(gx - robot_xy[0], gy - robot_xy[1]), gid)
                    for gid, (gx, gy, seated) in guests.items()
                    if seated and math.hypot(gx - cx, gy - cy) < TABLE_SEAT_R]
            if near:
                h.guest = min(near)[1]
            else:
                note = f'{robot} {phase} @ {station}: 그 테이블에 앉은 손님이 없다 — 아무도 안 받는다 (handoff_done 안 냄)'
        self.active[robot] = h
        return h, note

    def guest_reaching(self, guest: str, t: float) -> Optional[Tuple[float, float]]:
        """그 손님이 지금 손을 뻗어야 하면 바라볼 로봇 쪽 점 (정차 자리), 아니면 None"""
        for h in self.active.values():
            if h.guest == guest:
                on, off = TIMING[h.kind][0], TIMING[h.kind][1]
                if h.t0 + on <= t < h.t0 + off:
                    sx, sy, _ = self.stations[h.station]
                    return sx, sy
        return None

    def due(self, t: float) -> List[Handoff]:
        """지금 handoff_done을 낼 주고받기 (한 번씩). 손님 동작인데 손님이 없으면 안 낸다"""
        out = []
        for h in self.active.values():
            if not h.done_sent and t >= h.done_at() and (by_staff(h.kind) or h.guest):
                h.done_sent = True
                out.append(h)
        return out


def load_stations(path: str) -> Dict[str, Tuple[float, float, float]]:
    import yaml
    with open(path, encoding='utf-8') as f:
        return {k: tuple(float(v) for v in xyz) for k, xyz in yaml.safe_load(f)['stations'].items()}
