import math

from amr_gazebo.guest_facing import GuestFacing
from amr_gazebo.walk_gait import walk_gait


def test_standing_guest_turns_before_walking_away():
    # 동쪽을 보고 서 있던 손님이 서쪽으로 떠난다: 몸이 70° 안으로 돌 때까지 제자리, 그 뒤 몸 쪽으로만 걷는다
    yaw, f, x, dt = 0.0, GuestFacing('a', yaw0=0.0), 0.0, 0.05
    worst = 0.0
    for _ in range(60):
        _, _, wz = f.twist((x, 0.0), yaw, (-0.7, 0.0), 0.0, False, dt=dt)
        bx, by, wx, wy = walk_gait((-0.7, 0.0), yaw, wz, dt)
        assert by == 0.0
        if math.hypot(wx, wy) > 0.15:
            worst = max(worst, abs(math.atan2(math.sin(math.atan2(wy, wx) - yaw), math.cos(math.atan2(wy, wx) - yaw))))
        x += wx * dt
        yaw += wz * dt
    assert worst < math.radians(45)
    assert x < -1.0            # 3 s 안에 돌아서 1 m 넘게 갔다


def test_walking_straight_keeps_full_speed():
    bx, by, wx, wy = walk_gait((0.6, 0.0), 0.05, 0.0, 0.05)
    assert abs(bx - 0.6) < 1e-9 and by == 0.0 and abs(math.hypot(wx, wy) - 0.6) < 1e-9


def test_standing_still_stays_still():
    assert walk_gait((0.0, 0.0), 1.0, 0.3, 0.05) == (0.0, 0.0, 0.0, 0.0)
