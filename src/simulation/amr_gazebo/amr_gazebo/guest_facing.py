"""식당 손님 몸 방향 (겉모습만). rclpy를 import하지 않는다 (단위 테스트용).

손님 이동(obstacle_motion)이 낸 월드 속도는 그대로 두고, 몸을 어디로 돌릴지만 정한다. 궤적·머무는 시간·무작위 수는
바뀌지 않는다 (obstacle_motion의 rng를 쓰지 않는다: 흔들기는 손님 id에서 만든 고정 위상의 사인 합).

예전(body_twist): 걷기 시작할 때·방향을 틀 때 몸이 최대 1.5 rad/s로 늦게 돌아 옆걸음·뒷걸음이 보였고(시연 판
accept_demo_rb에서 1 s 넘는 옆·뒷걸음 49번, 걷는 시간의 10 %가 진행 방향에서 101° 넘게 틀어짐), 서 있는 동안은 몸이
완전히 굳었다 (몰림 손님 10명은 300 s 동안 한 번도 안 돎, 스폰 yaw 0이라 모두 동쪽만 봄).

지금 (실제 푸드코트에서 사람이 하는 것):
- 걸을 때: 진행 방향으로 빠르게 돈다 (사람은 돌아서며 첫발을 뗀다: 180°를 약 1 s).
- 서 있을 때(앉지 않음): 로봇이 LOOK_ROBOT_M 안이면 로봇을 본다(지나가는 서빙 로봇을 쳐다봄) → 아니면 걸어서 온
  손님은 도착한 방향(카운터·정수대·자판기)을 보며 가끔 고개·몸을 돌리고 (±GLANCE_STAND), 처음부터 그 자리에 서 있던
  손님(몰림 손님)은 TALK_M 안에 서 있는 다른 손님이 있으면 그 손님을 본다(만난 사람과 이야기).
- 앉아 있을 때: 테이블(도착 방향)을 보고 조금만 움직인다 (±GLANCE_SEATED). 로봇이 아주 가까우면 그쪽으로 조금 돈다
  (SEATED_LOOK_MAX 안).
- 서 있는 동안 도는 속도는 느리다 (IDLE_MAX_RATE). 작은 차이(DEADBAND)는 돌지 않는다 (덜덜 떨지 않게).

몸을 돌리는 것은 라이다가 보는 메시 모양을 조금 바꾼다 (어깨 폭 약 0.45 m ↔ 두께 약 0.25 m, 충돌체는 구라 그대로).
"""

from __future__ import annotations

import math
import zlib
from typing import Mapping, Optional, Sequence, Tuple

Point = Tuple[float, float]

# 이 속력 [m/s] 넘게 움직이면 걷는 중으로 본다
MOVING_SPEED = 0.05
# 걸을 때 몸 돌리기 (예전 body_twist 2.0 / 1.5 rad/s)
WALK_GAIN = 5.0
WALK_MAX_RATE = 3.5
# 서 있을 때 몸 돌리기 [rad/s]
IDLE_GAIN = 1.5
IDLE_MAX_RATE = 0.8
DEADBAND = math.radians(4.0)
# 로봇을 쳐다보는 거리 [m] (로봇 중심 - 손님 중심)
LOOK_ROBOT_M = 2.5
# 앉은 손님은 이 거리 [m] 안의 로봇만, 테이블 방향에서 이 각도까지만 돈다
SEATED_LOOK_M = 1.6
SEATED_LOOK_MAX = math.radians(50.0)
# 서 있는 다른 손님과 이야기하는 거리 [m]
TALK_M = 2.0
# 흔들기 크기 (서 있음 / 앉음)
GLANCE_STAND = math.radians(30.0)
GLANCE_SEATED = math.radians(12.0)
# seated_still (12/5 연우 "의자에 둥둥 떠다니는 것 같다"): actor는 몸 전체(다리까지)를 돌리므로 앉은 손님이 로봇 쪽으로
# 50°까지 돌면 의자 위에서 빙글 도는 것처럼 보였다 (맥 판 99be6967: 앉은 손님 최대 ±69°, 최고 54°/s, 한 명이 150 s에 643°).
# 사람은 앉아서 고개·상체만 돌린다 → 앉으면 의자 방향(가까운 90° 축 = 이 식당 의자는 모두 축 방향)을 보고 아주 조금만 흔든다.
# 걸어온 방향을 기준으로 삼으면 옆에서 의자로 들어온 손님이 옆을 보고 앉는다 (같은 판 일과 손님 +15~+69°).
GLANCE_SEATED_STILL = math.radians(2.0)  # 12/5: 4°면 앉은 채 폭 8° 돎 (앉은손님_관문 ±5°)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class GuestFacing:
    """손님 한 명의 몸 방향. update()를 제어 주기마다 부른다."""

    def __init__(self, oid: str, yaw0: Optional[float] = None, seated_still: bool = False):
        self.oid = oid
        self.seated_still = seated_still       # 앉으면 의자 축 방향만 보고 로봇 쪽으로 몸을 돌리지 않는다 (realism handoff)
        self.base: Optional[float] = yaw0      # 서 있을 때 볼 기본 방향 (마지막으로 걸어온 방향)
        self.arrived = False                   # 걸어서 지금 자리에 왔다 (카운터·정수대 앞: 그쪽을 본다)
        h = zlib.crc32(oid.encode())
        # 손님마다 다른 고정 위상·주기 (재현 가능, 무작위 수 안 씀)
        self._ph = [((h >> (8 * i)) & 0xFF) / 255.0 * 2 * math.pi for i in range(3)]
        self._per = [7.0 + (h & 0x7) * 0.9, 11.0 + ((h >> 3) & 0x7) * 1.1, 4.3 + ((h >> 6) & 0x3) * 0.7]
        self.mode = 'idle'

    def seated_axis(self, yaw: float) -> float:
        """seated_still로 앉았을 때 볼 의자 축 (마지막으로 걸어온 방향을 가장 가까운 0·90·180·270°로)."""
        base = yaw if self.base is None else self.base
        return round(base / (math.pi / 2)) * (math.pi / 2)

    def glance(self, t: float) -> float:
        """-1 ~ 1 근처의 느린 흔들림. 큰 두 사인 + 짧은 한 사인 (사람 고개 돌리기처럼 가끔 크게)."""
        a = math.sin(2 * math.pi * t / self._per[0] + self._ph[0])
        b = math.sin(2 * math.pi * t / self._per[1] + self._ph[1])
        c = math.sin(2 * math.pi * t / self._per[2] + self._ph[2])
        return 0.55 * a + 0.35 * b + 0.10 * c

    def target(self, xy: Point, yaw: float, v: Tuple[float, float], t: float, seated: bool,
               robots: Mapping[str, Tuple[float, ...]] = None,
               idle_peers: Sequence[Point] = ()) -> Tuple[float, bool]:
        """(볼 방향, 걷는 중인가)."""
        vx, vy = v
        if math.hypot(vx, vy) > MOVING_SPEED:
            self.base = math.atan2(vy, vx)
            self.arrived = True
            self.mode = 'walk'
            return self.base, True
        if self.base is None:
            self.base = yaw
        robots = robots or {}
        near = min(((math.dist(xy, r[:2]), r) for r in robots.values()), default=(math.inf, None), key=lambda p: p[0])
        if seated and self.seated_still:
            self.mode = 'seated'
            return self.seated_axis(yaw) + GLANCE_SEATED_STILL * self.glance(t), False
        if seated:
            if near[1] is not None and near[0] < SEATED_LOOK_M:
                to = math.atan2(near[1][1] - xy[1], near[1][0] - xy[0])
                off = max(-SEATED_LOOK_MAX, min(SEATED_LOOK_MAX, _wrap(to - self.base)))
                self.mode = 'look_robot'
                return self.base + off, False
            self.mode = 'seated'
            return self.base + GLANCE_SEATED * self.glance(t), False
        if near[1] is not None and near[0] < LOOK_ROBOT_M:
            self.mode = 'look_robot'
            return math.atan2(near[1][1] - xy[1], near[1][0] - xy[0]), False
        friend = min(((math.dist(xy, p), p) for p in idle_peers), default=(math.inf, None), key=lambda p: p[0])
        if not self.arrived and friend[1] is not None and 0.3 < friend[0] < TALK_M:
            self.mode = 'talk'
            to = math.atan2(friend[1][1] - xy[1], friend[1][0] - xy[0])
            return to + 0.4 * GLANCE_SEATED * self.glance(t), False
        self.mode = 'idle'
        return self.base + GLANCE_STAND * self.glance(t), False

    def twist(self, xy: Point, yaw: float, v: Tuple[float, float], t: float, seated: bool,
              robots: Mapping[str, Tuple[float, ...]] = None, idle_peers: Sequence[Point] = (),
              dt: float = 0.05) -> Tuple[float, float, float]:
        """월드 속도 v를 몸체 기준 (vx, vy, wz)로. 이동은 몸 방향과 상관없이 v 그대로 (전방향)."""
        goal, walking = self.target(xy, yaw, v, t, seated, robots, idle_peers)
        err = _wrap(goal - yaw)
        if walking:
            wz = max(-WALK_MAX_RATE, min(WALK_MAX_RATE, WALK_GAIN * err))
        elif abs(err) < DEADBAND:
            wz = 0.0
        else:
            wz = max(-IDLE_MAX_RATE, min(IDLE_MAX_RATE, IDLE_GAIN * err))
        # 이번 주기 동안 몸이 wz로 도는 만큼, 주기 가운데 방향으로 몸체 속도를 바꾼다 (빨리 돌아도 월드 궤적이 휘지 않게)
        ym = yaw + 0.5 * wz * dt
        c, s = math.cos(ym), math.sin(ym)
        return c * v[0] + s * v[1], -s * v[0] + c * v[1], wz
