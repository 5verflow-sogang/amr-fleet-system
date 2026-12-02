"""구역 밖 대치(standoff) 탐지와 양보 지시.

구역(좁은 통로)의 교착은 wait-for 그래프(graph.py)로 찾지만, 넓은 통로·스테이션 앞에서 두 로봇이 서로를
보고 멈춰 선 경우는 쥐고 있는 자원이 없어 그래프에 안 잡힌다. Nav2 복구(제자리 회전·잠깐 후진)는 두 로봇이
똑같이 해서 풀리지 않는다(11/14 fleet_stack peer_resp: 0.6 m 간격으로 400~500 s 정지, Failed to make progress
239회). 그래서 위치만 본다: 작업 중인 로봇을 포함해 radius_m 안에 모인 로봇들이 모두 still_s 동안 still_m
넘게 움직이지 않았으면 대치로 보고, 그중 한 대(choose_victim)만 상대에게서 멀어지는 쪽으로 비키게 한다.
비킬 쪽에 다른 로봇이 있으면(LiDAR는 로봇을 못 본다, FleetPeerLayer 참고) 반대쪽, 둘 다 막혔으면 다음 로봇을 고른다.

허가 기다림 + 몸으로 막힘 (12/2): 구역 허가를 기다리는 로봇은 서 있는 게 정상이라 보통은 묶음에 넣지 않는다. 그런데
그 로봇이 기다리는 구역의 점유 로봇이 나오는 길을 몸으로 막고 있으면 원이 생긴다 - 대기 로봇은 허가(반납)를, 점유
로봇은 길을 기다린다. 쥔 자원이 한쪽뿐이라 wait-for 그래프(graph.py)에도 안 잡힌다. 그래서 대기 로봇은 자기가
기다리는 점유 로봇(waiting_for)과만 묶고(같은 입구 앞에 줄 선 대기 로봇끼리는 안 묶는다), 둘 다 still_s 동안 서
있으면 대기 로봇을 먼저 비키게 한다: 점유 로봇은 좁은 통로 안이라 비킬 데가 없고, 대기 로봇은 방금 넓은 쪽에서 왔다.

일 없이 서 있는 로봇은 대치가 아니다 (12/3): 대치는 이동 목표가 있는 로봇(busy)이 그 목표를 받은 뒤 still_s 동안 못
움직인 것이다. 12/3 식당 소크(integ1·integ3peak) 오판 4건은 모두 대기 자리(wait_1~5, 1.1 m 간격 한 줄)의 로봇 하나가
일을 받고 3~4 s 만에 났다: 멈춤 창 10 s의 대부분이 일 받기 전 대기 시간이라 막 출발한 로봇이 '멈춤'이었고, 작업 없는
이웃끼리 1.1 m 사슬로 줄 전체가 한 묶음이 되어 출발한 로봇과 상관없는 amr_05가 amr_04에게 비켰다. 그래서
  - busy 로봇의 멈춤은 지금 이동 목표(goal 키, 서버는 (작업, 단계))를 받은 때부터 잰다. 받은 지 still_s가 안 됐으면 멈춤 아님
  - 작업 없는 로봇은 작업 중인 로봇과만 묶는다 (길을 막는 장애물로서. 작업 없는 로봇끼리는 줄 서 있는 것이다).
    작업 없는 로봇은 스스로 움직이지 않는다 - 대기 자리 복귀도 RETURN 작업(busy)이다
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Callable, Hashable, Optional

from .graph import choose_victim

# 양보 방향: 상대가 앞이면 뒤로, 뒤면 앞으로 (로봇 진행 방향 기준)
BACK = -1
FORWARD = 1


@dataclass(frozen=True)
class StandoffConfig:
    radius_m: float = 1.2      # 이 거리 안이면 서로 막고 있다고 본다 (차체 길이 0.6 m의 두 배)
    # 이만큼 멈춰 있어야 대치. Nav2 progress_checker movement_time_allowance(10 s)와 같다 - 지역 복구에 한 번은 기회를
    # 준다. 11/14 peer_resp·peer_basic 기록 재생: 5 s면 20 s 안에 저절로 풀릴 자리에 양보 12회, 10 s면 3회, 12~20 s는 2회로
    # 평평해서 더 기다려도 얻는 게 없다(첫 양보까지는 still_s만큼 늦어진다)
    still_s: float = 10.0
    still_m: float = 0.2       # 그동안 마지막 위치에서 이 거리 넘게 벗어난 적이 없어야 멈춤 (0.3도 결과 같음)
    # 양보를 지시한 묶음은 이 시간 동안 다시 보지 않는다. 비키기(약 5 s) + 서 있기(8 s) 뒤 다시 still_s를 채워야
    # 하므로 실제 재지시는 지시 뒤 약 23 s부터다. 한 대 폭 구역 안에서 받은 로봇은 구역 입구까지 물러난다(12/3,
    # amr_zone_client yield_exit_zone): 가장 긴 구역 2.6 m + 0.3 m를 0.15 m/s로 약 20 s + 서 있기 8 s = 약 28 s.
    # 비키는 동안은 움직여서 멈춤이 아니고, 서 있기가 still_s를 채우기 전(지시 뒤 약 30 s)에는 다시 안 묶인다.
    # 로봇은 양보 중 새 지시를 무시한다
    cooldown_s: float = 20.0
    # 비킬 방향으로 이 거리(중심 간) 안, 옆으로 corridor_m 안에 다른 로봇이 있으면 그쪽으로는 안 비킨다:
    # 비키는 거리 0.6 + 두 차체 반길이 0.3 + 0.3 + 여유 0.1. LiDAR는 다른 로봇을 못 보므로 서버가 걸러 준다
    clear_m: float = 1.3
    corridor_m: float = 0.6    # 차체 반폭 0.2 + 상대 반길이 0.3 + 여유


@dataclass(frozen=True)
class YieldOrder:
    robot_id: str            # 비킬 로봇
    yield_to: str            # 가장 가까운 상대
    direction: int           # BACK 또는 FORWARD
    group: tuple[str, ...]   # 대치 묶음 (robot_id 순)


@dataclass
class _Robot:
    active: bool = False
    busy: bool = False
    yaw: float = 0.0
    history: deque = None    # (t, x, y)
    # 구역 허가 대기열에 서서 기다리는 점유 로봇들 (모듈 설명). 비어 있으면 대기 중이 아니다
    waiting_for: tuple = ()
    # 지금 이동 목표(active·busy, goal 키 같음)를 받은 시각. 목표가 없으면 None (모듈 설명: 일 없이 서 있는 로봇)
    goal_since: Optional[float] = None
    goal: Hashable = None


class StandoffDetector:

    def __init__(self, config: StandoffConfig = StandoffConfig()):
        self._config = config
        self._robots: dict[str, _Robot] = {}
        self._cooldown_until: dict[str, float] = {}
        self._last_victim: dict[tuple[str, ...], str] = {}

    def update(self, robot_id: str, t: float, x: float, y: float, yaw: float, busy: bool, active: bool = True,
               waiting_for: tuple = (), goal: Hashable = None):
        """로봇 상태 하나. active=False(충전·오류·E-Stop, 도킹·적재 중)면 대치 묶음에 넣지 않는다
        (비킬 쪽 장애물로는 본다). busy는 작업 중. waiting_for는 구역 허가 대기열에 선 로봇이 기다리는 점유 로봇들:
        비어 있지 않으면 그 로봇들과만 묶는다 (모듈 설명). goal은 지금 이동 목표를 가리키는 키(서버는 (작업, 단계)):
        바뀌면 멈춤을 그때부터 다시 잰다 (같은 자리에서 새 목표를 받은 로봇은 아직 막힌 게 아니다)."""
        robot = self._robots.setdefault(robot_id, _Robot(history=deque()))
        robot.active = active
        robot.busy = busy
        robot.yaw = yaw
        robot.waiting_for = tuple(waiting_for)
        if robot.history and t <= robot.history[-1][0]:
            return
        if active and busy:
            if robot.goal_since is None or goal != robot.goal:
                robot.goal_since = t
            robot.goal = goal
        else:
            robot.goal_since, robot.goal = None, None
        robot.history.append((t, x, y))
        # still_s보다 오래된 점은 하나만 남긴다 (창이 still_s를 덮는지 확인용)
        while len(robot.history) >= 2 and robot.history[1][0] <= t - self._config.still_s:
            robot.history.popleft()

    def _still(self, robot: _Robot, now: float) -> bool:
        h = robot.history
        if not h or h[0][0] > now - self._config.still_s:
            return False
        # 이동 목표가 있는 로봇은 그 목표를 받은 뒤로 still_s 동안 서 있어야 막힌 것이다 (모듈 설명)
        if robot.busy and (robot.goal_since is None or robot.goal_since > now - self._config.still_s):
            return False
        _, lx, ly = h[-1]
        return all(math.hypot(x - lx, y - ly) <= self._config.still_m for _, x, y in h)

    def check(self, now: float, priority: Callable[[str], Hashable]) -> list[YieldOrder]:
        """지금 양보시킬 로봇들. 지시한 묶음은 cooldown_s 동안 다시 지시하지 않는다.

        priority: 작업 우선순위 (choose_victim). 작업이 없는 로봇이 묶음에 있으면 그 로봇이 먼저 비킨다.
        """
        still = {r: rb for r, rb in sorted(self._robots.items())
                 if rb.active and self._cooldown_until.get(r, -math.inf) <= now and self._still(rb, now)}
        pos = {r: rb.history[-1][1:] for r, rb in still.items()}
        all_pos = {r: rb.history[-1][1:] for r, rb in self._robots.items() if rb.history}
        waiting = {r for r, rb in still.items() if rb.waiting_for}

        def linked(r, o):
            """허가 대기 로봇은 자기가 기다리는 점유 로봇과만, 작업 없는 로봇은 작업 중인 로봇과만 묶는다 (모듈 설명)."""
            if math.dist(pos[r], pos[o]) > self._config.radius_m:
                return False
            if not still[r].busy and not still[o].busy:
                return False
            if r in waiting or o in waiting:
                return o in still[r].waiting_for or r in still[o].waiting_for
            return True

        orders = []
        seen: set[str] = set()
        for start in still:
            if start in seen:
                continue
            group, todo = [], [start]
            seen.add(start)
            while todo:
                r = todo.pop()
                group.append(r)
                for o in still:
                    if o not in seen and linked(r, o):
                        seen.add(o)
                        todo.append(o)
            if len(group) < 2 or not any(still[r].busy for r in group):
                continue
            group.sort()
            order = self._order(group, still, pos, all_pos, priority, waiting)
            if order is not None:
                orders.append(order)
            for r in group:
                self._cooldown_until[r] = now + self._config.cooldown_s
        return orders

    def _order(self, group, still, pos, all_pos, priority, waiting=frozenset()) -> Optional[YieldOrder]:
        """비킬 자리가 있는 첫 로봇. 차례: 이 묶음에 직전 지시를 받은 로봇은 맨 뒤(비켰는데도 안 풀렸으니 다른
        로봇 차례) → 구역 허가 대기 로봇(점유 로봇이 나올 길을 비킨다, 모듈 설명) → 작업 없는 로봇 → 상대를 마주 보는
        로봇(물러날 길은 방금 온 길이다. 상대를 등진 로봇의 앞은 대개 가려던 선반·스테이션이라 앞으로 못 비킨다) →
        우선순위 낮은 로봇(choose_victim). 없으면 None."""
        key = tuple(group)
        # 허가 대기 로봇의 상대는 자기가 기다리는 점유 로봇이다 (더 가까운 다른 대기 로봇에게서 비키면 길이 안 열린다)
        nearest = {r: min((o for o in group if o != r and (r not in waiting or o in still[r].waiting_for)),
                          key=lambda o: (math.dist(pos[r], pos[o]), o)) for r in group}
        away = {r: self.direction(r, nearest[r], pos) for r in group}

        def rank(r):
            return (r == self._last_victim.get(key), r not in waiting, still[r].busy, away[r] != BACK)

        remaining = list(group)
        while remaining:
            best = min(rank(r) for r in remaining)
            victim = choose_victim([r for r in remaining if rank(r) == best], priority)
            remaining.remove(victim)
            for direction in (away[victim], -away[victim]):
                if self._clear(victim, direction, all_pos):
                    self._last_victim[key] = victim
                    return YieldOrder(victim, nearest[victim], direction, key)
        return None

    def _clear(self, victim: str, direction: int, all_pos: dict) -> bool:
        """victim이 direction으로 비키는 길(앞 clear_m, 옆 corridor_m)에 다른 로봇이 없나."""
        yaw = self._robots[victim].yaw
        vx, vy = all_pos[victim]
        for other, (ox, oy) in all_pos.items():
            if other == victim:
                continue
            dx, dy = ox - vx, oy - vy
            along = direction * (math.cos(yaw) * dx + math.sin(yaw) * dy)
            lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if 0.0 < along <= self._config.clear_m and abs(lateral) <= self._config.corridor_m:
                return False
        return True

    def direction(self, victim: str, other: str, pos: dict) -> int:
        """상대가 진행 방향 앞쪽이면 BACK, 뒤쪽이면 FORWARD."""
        yaw = self._robots[victim].yaw
        dx = pos[other][0] - pos[victim][0]
        dy = pos[other][1] - pos[victim][1]
        return BACK if math.cos(yaw) * dx + math.sin(yaw) * dy >= 0.0 else FORWARD
