"""손님 걸음새 (natural_walk): 몸이 향한 쪽으로만 걷는다. rclpy를 import하지 않는다 (단위 테스트용).

예전(겉모습 guest_facing만): 손님 이동(obstacle_motion)이 낸 월드 속도를 그대로 내고 몸만 따로 돌려, 걷기를 시작하거나
꺾을 때 몸보다 발이 먼저 나갔다 (12/5 GCP 시연 판: 출발 93번 중 거의 전부 몸-진행 차이 45° 넘음, 0.3~0.5 s 옆·뒷걸음,
키오스크 앞에서 짧게 뒤로 물러남).

지금: 사람은 먼저 몸(고개)을 돌리고 걷는다. 낼 속력은 그대로 두고 방향은 몸이 향한 쪽(이번 주기 가운데 방향)으로만 내며,
몸과 가려는 방향의 차이가 GAIT_FULL보다 크면 속력을 줄이고 GAIT_STOP 넘으면 제자리에서 몸만 돌린다.
몸은 guest_facing이 가려는 방향으로 돌리므로(걷는 중 최대 3.5 rad/s) 꺾을 때는 반지름 약 0.2 m 곡선으로 돈다.
궤적이 가려는 방향에서 벗어나는 것은 몸이 도는 동안뿐이다 (꺾는 곳 안쪽으로 약 0.1 m).
로봇을 비키는 중(evading)·앉기·음식 주고받기는 쓰지 않는다 (안전·자리 맞추기가 먼저).
"""

from __future__ import annotations

import math
from typing import Tuple

GAIT_FULL = math.radians(20.0)
GAIT_STOP = math.radians(70.0)
MOVING = 0.05


def walk_gait(v: Tuple[float, float], yaw: float, wz: float, dt: float) -> Tuple[float, float, float, float]:
    """가려는 월드 속도 v, 지금 몸 방향 yaw, 이번 주기 회전 wz → (몸체 vx, 몸체 vy, 월드 vx, 월드 vy).
    몸체 vy는 늘 0 (옆걸음 없음)."""
    s = math.hypot(v[0], v[1])
    if s <= MOVING:
        return 0.0, 0.0, 0.0, 0.0
    ym = yaw + 0.5 * wz * dt
    err = abs(math.atan2(math.sin(math.atan2(v[1], v[0]) - ym), math.cos(math.atan2(v[1], v[0]) - ym)))
    g = 1.0 if err <= GAIT_FULL else 0.0 if err >= GAIT_STOP else (GAIT_STOP - err) / (GAIT_STOP - GAIT_FULL)
    f = s * g
    return f, 0.0, f * math.cos(ym), f * math.sin(ym)
