"""구역 허가 (ZoneRequest/ZoneGrant 서버 측). 정원·lease·우선순위 대기열·교착 해소.

규칙은 amr_msgs의 ZoneRequest.msg·ZoneGrant.msg 주석을 따른다.
- 허가는 lease_s 동안 유효하다. 로봇이 같은 구역을 다시 요청하면(연장) 그때부터 다시 lease_s.
- lease가 지나도 구역은 반납이 올 때까지 그 로봇 것으로 둔다. 좁은 통로 안에서 만료되면 로봇은 멈추지 않고
  빠져나간 뒤 반납하므로, 그 전에 다른 로봇을 들이면 통로 안에서 마주친다 (이진 합의, 10/5).
  로봇이 죽어 반납이 영영 안 오는 경우를 위해 마지막 요청 후 release_timeout_s가 지나면 푼다.
- 정원이 차면 QUEUED로 답하고 대기열에 넣는다. 자리가 나면 작업 우선순위가 높은 로봇 → 먼저 기다린 로봇
  → robot_id 순으로 GRANTED를 보낸다 (교차로 우선순위).
- 대기 중인 로봇도 주기적으로 다시 요청한다. lease_s 동안 요청이 없으면 대기열에서 뺀다.
- 교착(서로 상대가 점유한 구역을 기다림) 해소 전략은 두 가지다 (deadlock_strategy).
  revoke: 순환이 생기면 우선순위가 가장 낮은 로봇의 허가를 회수(REVOKED)한다. 회수당한 로봇은 아직 구역 안에
          있을 수 있으므로, 물러나 반납할 때까지 구역을 다른 로봇에 주지 않는다.
  avoid:  순환을 닫게 될 대기 요청을 받지 않고 REJECTED로 답한다. 그 로봇은 그 구역에 들어가지 않고 경로를 다시
          계획한다. 대기열 승격으로 순환이 생기는 드문 경우를 위해 revoke 해소도 같이 돈다.
- 한 방향 구역(one_way, 12/2 식당): 몸 하나 폭 통로는 마주 오는 두 대가 못 지나가지만, 같은 방향으로 따라가는 두 대는
  지나간다. 그래서 같은 입구로 들어오는 로봇끼리는 정원(capacity)까지 같이 들이고, 다른 입구로 오는 로봇은 구역이 빌
  때까지 기다리게 한다. 입구는 구역 사각형의 열린 끝 중 로봇이 바깥쪽에 서 있는 가장 가까운 끝이다(entry_of). 요청에
  위치가 없으면 입구를 모르는 것으로 보고 혼자만 들인다.
  다른 입구 로봇이 기다리기 시작하면 같은 입구의 새 진입은 받지 않는다 (한쪽이 계속 들어와 반대쪽이 굶지 않게).
  구역이 비면 줄 맨 앞 로봇과 같은 입구의 대기 로봇을 정원까지 한꺼번에 들인다 (방향이 묶음으로 번갈아 바뀐다).
  허가는 구역에서 3 m(구역 클라이언트 trigger_distance_m) 앞에서 나가므로 그때 본 입구가 틀릴 수 있다. 그래서 들어가기
  전까지는 위치(observe)로 입구를 다시 보고, 바뀐 입구가 지금 점유와 맞지 않으면 허가를 거둔다(REVOKED, 밖이라
  클라이언트는 반납하고 retry_period_s 뒤 다시 줄을 선다).

시각(now)은 초 단위이며 로봇이 lease_expiry와 비교하는 시계(노드 시계)와 같아야 한다.
"""

from __future__ import annotations

import math
from collections import OrderedDict
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence, Tuple

from ..deadlock import choose_victim, find_deadlocks, would_deadlock

# amr_msgs/msg/ZoneGrant.GRANT_* 와 같은 값
GRANT_GRANTED = 0
GRANT_QUEUED = 1
GRANT_REJECTED = 2
GRANT_REVOKED = 3

# amr_msgs/msg/ZoneGrant.REASON_* 와 같은 값
REASON_NONE = 0
REASON_OCCUPIED = 1
REASON_PRIORITY_YIELD = 2
REASON_DEADLOCK_RESOLUTION = 3

# 교착 해소 전략 (모듈 설명)
STRATEGY_REVOKE = 'revoke'
STRATEGY_AVOID = 'avoid'
STRATEGIES = (STRATEGY_REVOKE, STRATEGY_AVOID)


Rect = Tuple[float, float, float, float]   # x_min, x_max, y_min, y_max (RobotState 좌표, m)

# 사각형 끝이 다른 사각형에서 이 거리 안이면 구역 안쪽 끝(교차로)이다. 자동 구역(permit_zones)은 남북·동서 통로를
# 칸(0.05 m) 경계로 따로 잘라 교차로에서 한두 칸 틈이 생긴다 (식당 11/29: 0.1 m)
JOIN_M = 0.3
# 열린 끝의 바깥쪽 방향
_OUTWARD = {'W': (-1.0, 0.0), 'E': (1.0, 0.0), 'S': (0.0, -1.0), 'N': (0.0, 1.0)}


def _rect_dist(rect: Rect, x: float, y: float) -> float:
    dx = max(rect[0] - x, 0.0, x - rect[1])
    dy = max(rect[2] - y, 0.0, y - rect[3])
    return math.hypot(dx, dy)


def inside_rects(rects: Sequence[Rect], x: float, y: float) -> bool:
    return any(_rect_dist(r, x, y) == 0.0 for r in rects)


def openings(rects: Sequence[Rect]) -> list[tuple[str, str, tuple[float, float]]]:
    """구역의 열린 끝 (이름, 방위, 끝 가운데 점). 사각형마다 긴 방향 양 끝 중 다른 사각형에 붙지 않은 끝.

    이름은 '방위@x,y'다. 방위만 쓰면 같은 쪽으로 난 두 입구(ㄷ자 통로)를 같은 입구로 본다.
    """
    out = []
    for i, (x0, x1, y0, y1) in enumerate(rects):
        if x1 - x0 >= y1 - y0:
            ends = (('W', (x0, (y0 + y1) / 2)), ('E', (x1, (y0 + y1) / 2)))
        else:
            ends = (('S', ((x0 + x1) / 2, y0)), ('N', ((x0 + x1) / 2, y1)))
        for side, p in ends:
            if any(_rect_dist(r, *p) <= JOIN_M for j, r in enumerate(rects) if j != i):
                continue
            out.append((f'{side}@{p[0]:.2f},{p[1]:.2f}', side, p))
    return out


def entry_of(rects: Sequence[Rect], x: float, y: float) -> str:
    """(x, y)에 선 로봇이 들어올 입구. 로봇이 바깥쪽에 있는 열린 끝 중 가장 가까운 것, 그런 끝이 없으면 가장 가까운 끝.

    바깥쪽만 먼저 보는 까닭: 교차 통로(+자) 서쪽 팔 입구 옆에 서서 북쪽 팔로 들어갈 로봇은 서쪽 입구가 더 가까울 수 있다.
    열린 끝이 없으면(사각형이 모두 이어진 고리) 빈 문자열 = 입구 모름.
    """
    ends = openings(rects)
    if not ends:
        return ''

    def key(end):
        _, side, (px, py) = end
        nx, ny = _OUTWARD[side]
        return ((x - px) * nx + (y - py) * ny <= 0.0, math.hypot(x - px, y - py))
    return min(ends, key=key)[0]


@dataclass(frozen=True)
class ZoneSpec:
    zone_id: str
    # 동시에 들어갈 수 있는 로봇 수. one_way면 같은 입구로 들어온 로봇끼리의 정원
    capacity: int = 1
    # 구역 모양 (RobotState와 같은 좌표). one_way의 입구·진입 판단에만 쓴다
    rects: Tuple[Rect, ...] = ()
    # 한 방향 허가 (모듈 설명). 몸 하나 폭 통로에만 쓴다
    one_way: bool = False

    def __post_init__(self):
        if self.capacity < 1:
            raise ValueError(f'{self.zone_id}: capacity는 1 이상이어야 한다: {self.capacity}')
        if self.one_way and not openings(self.rects):
            raise ValueError(f'{self.zone_id}: one_way 구역은 열린 끝이 있는 사각형(rects)이 있어야 한다')


@dataclass(frozen=True)
class Decision:
    """ZoneGrant 1건."""

    robot_id: str
    zone_id: str
    # 응답할 요청 번호. 대기열에서 허가로 바뀔 때는 그 로봇의 마지막 요청 번호
    request_id: int
    grant: int
    reason: int = REASON_NONE
    # GRANTED일 때만 의미가 있다
    lease_expiry: Optional[float] = None
    # 구역을 점유 중인 로봇. 없으면 빈 문자열
    holder_robot_id: str = ''


@dataclass
class _Slot:
    request_id: int
    # 마지막 요청 시각 + lease_s. 점유 중이면 lease_expiry로 보낸다
    expiry: float
    # 마지막 요청 시각
    last_seen: float
    # 로봇이 맡은 작업의 우선순위 (Task.priority, 클수록 급함). 요청마다 갱신한다
    priority: int = 0
    # 대기열에 처음 들어온 시각 / 허가받은 시각
    since: float = 0.0
    # 교착 해소로 회수됨. 반납할 때까지 점유로 남는다
    revoked: bool = False
    # 회수할 때 양보받은 로봇
    yield_to: str = ''
    # one_way: 들어올 입구 (entry_of). 빈 문자열이면 모름 - 누구와도 같이 못 들어간다
    entry: str = ''
    # one_way: 로봇이 구역 안에 들어온 적이 있다. 그 뒤로는 입구를 다시 보지 않는다
    entered: bool = False

    def order(self, robot_id: str) -> tuple:
        """허가 순서. 작으면 먼저."""
        return (-self.priority, self.since, robot_id)


class _Zone:

    def __init__(self, spec: ZoneSpec):
        self.spec = spec
        # 넣은 순서 = 들어온 순서 / 기다린 순서
        self.holders: OrderedDict[str, _Slot] = OrderedDict()
        self.queue: OrderedDict[str, _Slot] = OrderedDict()

    def first_holder(self) -> str:
        return next(iter(self.holders), '')

    def next_waiter(self, exclude: str = '') -> str:
        waiting = [(s.order(r), r) for r, s in self.queue.items() if r != exclude]
        return min(waiting)[1] if waiting else ''

    def can_join(self, entry: str) -> bool:
        """지금 점유에 이 입구로 하나 더 들어갈 수 있나 (정원·방향만. 대기열 공정성은 따로 본다)."""
        if len(self.holders) >= self.spec.capacity:
            return False
        if not self.spec.one_way:
            return True
        return all(entry and s.entry == entry for s in self.holders.values())

    def other_entry_waiting(self, entry: str, exclude: str = '') -> bool:
        """다른 입구(또는 입구 모름)로 기다리는 로봇이 있나."""
        return any(not entry or s.entry != entry for r, s in self.queue.items() if r != exclude)


class ZoneManager:

    def __init__(self, zones: Iterable[ZoneSpec], lease_s: float, release_timeout_s: float,
                 deadlock_strategy: str = STRATEGY_REVOKE):
        if deadlock_strategy not in STRATEGIES:
            raise ValueError(f'알 수 없는 교착 해소 전략: {deadlock_strategy} (가능: {list(STRATEGIES)})')
        self._strategy = deadlock_strategy
        if lease_s <= 0:
            raise ValueError(f'lease_s는 0보다 커야 한다: {lease_s}')
        if release_timeout_s <= lease_s:
            raise ValueError(f'release_timeout_s({release_timeout_s})는 lease_s({lease_s})보다 커야 한다')
        self._lease_s = lease_s
        self._release_timeout_s = release_timeout_s
        self._zones: dict[str, _Zone] = {}
        for spec in zones:
            if spec.zone_id in self._zones:
                raise ValueError(f'중복된 zone_id: {spec.zone_id}')
            self._zones[spec.zone_id] = _Zone(spec)

    @property
    def zone_ids(self) -> list[str]:
        return list(self._zones)

    def holders(self, zone_id: str) -> list[str]:
        return list(self._zones[zone_id].holders)

    def queue(self, zone_id: str) -> list[str]:
        return list(self._zones[zone_id].queue)

    def entries(self, zone_id: str) -> dict[str, str]:
        """one_way 구역의 점유·대기 로봇 → 입구."""
        zone = self._zones[zone_id]
        return {r: s.entry for r, s in [*zone.holders.items(), *zone.queue.items()]}

    def request(self, robot_id: str, zone_id: str, request_id: int, now: float,
                priority: int = 0, pose: Optional[tuple[float, float]] = None) -> list[Decision]:
        """진입 요청 (연장 포함). 이 로봇에 대한 답 1건을 돌려준다.

        priority는 로봇이 맡은 작업의 우선순위다 (ZoneRequest에는 없어 호출 측이 작업 장부에서 찾아 넘긴다).
        pose는 로봇의 지금 위치 (RobotState). one_way 구역의 입구를 정한다 (ZoneRequest에는 위치가 없다).
        """
        zone = self._zones.get(zone_id)
        if zone is None:
            return [Decision(robot_id, zone_id, request_id, GRANT_REJECTED)]
        expiry = now + self._lease_s

        holding = zone.holders.get(robot_id)
        if holding is not None:
            holding.request_id = request_id
            holding.last_seen = now
            holding.priority = priority
            if holding.revoked:
                # 회수 통보가 유실됐을 수 있으니 같은 답을 다시 준다. 연장은 하지 않는다
                return [self._revoked(zone, robot_id, holding)]
            holding.expiry = expiry
            return [self._granted(zone, robot_id, holding)]

        entry = entry_of(zone.spec.rects, *pose) if zone.spec.one_way and pose is not None else ''
        if pose is None and zone.queue.get(robot_id) is not None:
            entry = zone.queue[robot_id].entry      # 위치가 안 왔으면 observe가 본 입구를 그대로 쓴다
        # 자리가 나면 _promote가 바로 대기열을 비우므로, 대기열이 있으면 정원은 항상 차 있다.
        # 그래서 빈자리가 있으면 새치기 걱정 없이 바로 허가한다.
        # one_way는 대기열이 있어도 정원이 빌 수 있다 (다른 입구 로봇이 비기를 기다린다): 그 로봇이 있으면 새로 오는
        # 같은 입구 로봇을 들이지 않는다 (모듈 설명, 굶김 방지)
        waiting = zone.queue.get(robot_id)
        if zone.can_join(entry) and not (zone.spec.one_way and zone.other_entry_waiting(entry, exclude=robot_id)):
            zone.queue.pop(robot_id, None)
            slot = _Slot(request_id, expiry, now, priority, since=now, entry=entry)
            zone.holders[robot_id] = slot
            return [self._granted(zone, robot_id, slot)]

        if self._strategy == STRATEGY_AVOID:
            holders = [r for r, s in zone.holders.items() if not s.revoked]
            edges = self.wait_for()
            # 이 로봇이 이미 이 구역을 기다리는 중이면 그 간선은 빼고 본다
            for holder in holders:
                if edges.get(robot_id, {}).get(holder) == zone_id:
                    del edges[robot_id][holder]
            if would_deadlock(edges, robot_id, holders):
                zone.queue.pop(robot_id, None)
                return [Decision(robot_id, zone_id, request_id, GRANT_REJECTED, REASON_DEADLOCK_RESOLUTION,
                                 holder_robot_id=zone.first_holder())]

        if waiting is None:
            waiting = zone.queue[robot_id] = _Slot(request_id, expiry, now, priority, since=now, entry=entry)
        else:
            waiting.request_id = request_id
            waiting.expiry = expiry
            waiting.last_seen = now
            waiting.priority = priority
            waiting.entry = entry
        # 앞에 더 급한 로봇이 기다리고 있으면 그 로봇에게 양보하는 중이라고 알린다
        ahead = zone.next_waiter(exclude=robot_id)
        if ahead and zone.queue[ahead].order(ahead) < waiting.order(robot_id) \
                and zone.queue[ahead].priority > priority:
            return [Decision(robot_id, zone_id, request_id, GRANT_QUEUED, REASON_PRIORITY_YIELD,
                             holder_robot_id=ahead)]
        return [Decision(robot_id, zone_id, request_id, GRANT_QUEUED, REASON_OCCUPIED,
                         holder_robot_id=zone.first_holder() or zone.next_waiter(exclude=robot_id))]

    def observe(self, robot_id: str, x: float, y: float, now: float) -> list[Decision]:
        """로봇 위치 (RobotState). one_way 구역에서 아직 안 들어간 점유·대기 로봇의 입구를 다시 본다.

        점유 로봇의 바뀐 입구가 다른 점유 로봇과 맞지 않으면 허가를 거둔다 (REVOKED, 아직 밖이라 후진 없이 반납·재요청).
        들어간 뒤로는 입구를 고정한다. 거둔 자리에 들어갈 대기 로봇의 허가도 같이 돌려준다.
        """
        decisions = []
        for zone in self._zones.values():
            if not zone.spec.one_way:
                continue
            rects = zone.spec.rects
            waiting = zone.queue.get(robot_id)
            if waiting is not None:
                waiting.entry = entry_of(rects, x, y)
            slot = zone.holders.get(robot_id)
            if slot is None or slot.entered or slot.revoked:
                continue
            if inside_rects(rects, x, y):
                slot.entered = True
                continue
            entry = entry_of(rects, x, y)
            if entry == slot.entry:
                continue
            slot.entry = entry
            if all(entry and s.entry == entry for r, s in zone.holders.items() if r != robot_id):
                continue
            del zone.holders[robot_id]
            decisions.append(Decision(robot_id, zone.spec.zone_id, slot.request_id, GRANT_REVOKED, REASON_OCCUPIED,
                                      holder_robot_id=zone.first_holder()))
            decisions += self._promote(zone, now)
        return decisions

    def release(self, robot_id: str, zone_id: str, now: float) -> list[Decision]:
        """반납. 반납한 로봇에게는 답하지 않고, 자리가 나서 허가받은 대기 로봇의 답을 돌려준다."""
        zone = self._zones.get(zone_id)
        if zone is None:
            return []
        zone.holders.pop(robot_id, None)
        zone.queue.pop(robot_id, None)
        return self._promote(zone, now)

    def expire(self, now: float) -> list[Decision]:
        """오래 소식이 없는 점유·대기를 지우고, 자리가 난 구역의 대기 로봇을 허가한다.

        점유는 lease가 지나도 지우지 않는다 (모듈 설명). 마지막 요청 후 release_timeout_s가 지나야 지운다.
        """
        decisions = []
        for zone in self._zones.values():
            for robot_id in [r for r, s in zone.holders.items() if now - s.last_seen >= self._release_timeout_s]:
                del zone.holders[robot_id]
            for robot_id in [r for r, s in zone.queue.items() if s.expiry <= now]:
                del zone.queue[robot_id]
            decisions += self._promote(zone, now)
        return decisions

    def wait_for(self) -> dict[str, dict[str, str]]:
        """wait-for 그래프. wait_for()[A][B] = Z 는 A가 기다리는 구역 Z를 B가 점유 중이라는 뜻.

        회수된 점유는 넣지 않는다. 이미 해소 중인 교착을 다시 잡지 않기 위해서다.
        """
        edges: dict[str, dict[str, str]] = {}
        for zone in self._zones.values():
            holders = [r for r, s in zone.holders.items() if not s.revoked]
            for waiter in zone.queue:
                for holder in holders:
                    edges.setdefault(waiter, {}).setdefault(holder, zone.spec.zone_id)
        return edges

    def resolve_deadlocks(self, now: float) -> list[Decision]:
        """교착마다 우선순위가 가장 낮은 로봇의 허가 하나를 회수한다. 회수 통보(REVOKED)를 돌려준다.

        회수한 구역은 그 로봇이 반납해야 다음 로봇에게 넘어간다 (release()).
        """
        edges = self.wait_for()
        decisions = []
        for group in find_deadlocks(edges):
            victim = choose_victim(group, self._robot_priority)
            # 묶음 안의 다른 로봇이 기다리는, 피해 로봇이 점유한 구역
            zone_id = min(edges[r][victim] for r in group if victim in edges.get(r, {}))
            zone = self._zones[zone_id]
            slot = zone.holders[victim]
            slot.revoked = True
            waiters = [r for r in group if r in zone.queue]
            slot.yield_to = min(waiters, key=lambda r: zone.queue[r].order(r))
            decisions.append(self._revoked(zone, victim, slot))
        return decisions

    def _robot_priority(self, robot_id: str) -> int:
        slots = [z.holders.get(robot_id) or z.queue.get(robot_id) for z in self._zones.values()]
        return max((s.priority for s in slots if s is not None), default=0)

    def _promote(self, zone: _Zone, now: float) -> list[Decision]:
        decisions = []
        if not zone.spec.one_way:
            while zone.queue and len(zone.holders) < zone.spec.capacity:
                decisions.append(self._admit(zone, zone.next_waiter(), now))
            return decisions
        # one_way: 비어 있으면 줄 맨 앞과 같은 입구의 대기 로봇을 정원까지 한꺼번에. 점유 중이면 같은 입구 로봇만, 그것도
        # 다른 입구 로봇이 기다리지 않을 때만 (모듈 설명)
        opened = not zone.holders
        for robot_id in sorted(zone.queue, key=lambda r: zone.queue[r].order(r)):
            entry = zone.queue[robot_id].entry
            if not zone.can_join(entry):
                if opened:
                    continue
                break
            if not opened and zone.other_entry_waiting(entry, exclude=robot_id):
                break
            decisions.append(self._admit(zone, robot_id, now))
        return decisions

    def _admit(self, zone: _Zone, robot_id: str, now: float) -> Decision:
        waiting = zone.queue.pop(robot_id)
        slot = _Slot(waiting.request_id, now + self._lease_s, waiting.last_seen, waiting.priority, since=now,
                     entry=waiting.entry)
        zone.holders[robot_id] = slot
        return self._granted(zone, robot_id, slot)

    def _revoked(self, zone: _Zone, robot_id: str, slot: _Slot) -> Decision:
        return Decision(robot_id, zone.spec.zone_id, slot.request_id, GRANT_REVOKED,
                        REASON_DEADLOCK_RESOLUTION, holder_robot_id=slot.yield_to)

    def _granted(self, zone: _Zone, robot_id: str, slot: _Slot) -> Decision:
        return Decision(robot_id, zone.spec.zone_id, slot.request_id, GRANT_GRANTED,
                        lease_expiry=slot.expiry, holder_robot_id=robot_id)
