import math

import pytest

from amr_gazebo.guest_facing import WALK_MAX_RATE, GuestFacing


def test_walking_turns_fast_and_keeps_world_velocity():
    # 동쪽으로 걷는데 몸이 북쪽을 보면 빠르게(예전 1.5보다 큰 3.5 rad/s) 시계 방향으로 돈다.
    # 몸체 속도는 주기 가운데 방향 기준이라, 그 방향으로 되돌리면 월드 속도 (1, 0)과 같다
    f = GuestFacing('a')
    bx, by, wz = f.twist((0, 0), math.pi / 2, (1.0, 0.0), 0.0, False, dt=0.05)
    assert wz == pytest.approx(-WALK_MAX_RATE)
    ym = math.pi / 2 + 0.5 * wz * 0.05
    assert math.cos(ym) * bx - math.sin(ym) * by == pytest.approx(1.0)
    assert math.sin(ym) * bx + math.cos(ym) * by == pytest.approx(0.0, abs=1e-9)


def test_standing_guest_looks_at_a_near_robot_and_never_moves():
    f = GuestFacing('a', yaw0=0.0)
    goal, walking = f.target((0, 0), 0.0, (0, 0), 0.0, False, {'amr_01': (0.0, 2.0, 0.0, 0.5)})
    assert not walking and goal == pytest.approx(math.pi / 2) and f.mode == 'look_robot'
    bx, by, wz = f.twist((0, 0), 0.0, (0, 0), 0.0, False, {'amr_01': (0.0, 2.0, 0.0, 0.5)})
    assert (bx, by) == (0.0, 0.0) and 0 < wz <= 0.8


def test_seated_guest_turns_only_a_little_toward_a_robot():
    f = GuestFacing('a', yaw0=0.0)
    goal, _ = f.target((0, 0), 0.0, (0, 0), 0.0, True, {'amr_01': (-1.0, 0.0, 0.0, 0.5)})
    assert abs(goal) <= math.radians(50) + 1e-9 and f.mode == 'look_robot'


def test_crowd_guest_talks_to_a_standing_neighbour_but_an_arrived_guest_faces_the_counter():
    crowd = GuestFacing('c', yaw0=0.0)
    goal, _ = crowd.target((0, 0), 0.0, (0, 0), 5.0, False, {}, [(0.0, -1.5)])
    assert crowd.mode == 'talk' and abs(goal + math.pi / 2) < math.radians(10)
    q = GuestFacing('q', yaw0=0.0)
    q.target((0, 0), 0.0, (0.0, -0.6), 0.0, False)       # 남쪽 카운터로 걸어옴
    goal, _ = q.target((0, -1), 0.0, (0, 0), 5.0, False, {}, [(1.5, -1.0)])
    assert q.mode == 'idle' and abs(goal + math.pi / 2) <= math.radians(30) + 1e-9


def test_glance_is_deterministic_per_guest():
    assert GuestFacing('x').glance(3.0) == GuestFacing('x').glance(3.0)
    assert GuestFacing('x').glance(3.0) != GuestFacing('y').glance(3.0)


def test_seated_still_guest_faces_the_chair_axis_and_ignores_a_near_robot():
    # seated_still (realism handoff): 옆에서 비스듬히 의자로 들어와 앉아도(마지막 걸음 방향 170°) 의자 축(180°)을 보고,
    # 0.8 m 옆에 로봇이 와도 몸을 돌리지 않는다. 흔들기는 ±4° 안 (12/5 맥 판: 예전엔 ±69°, 54°/s로 의자 위에서 돎)
    f = GuestFacing('routine_07', seated_still=True)
    f.target((0, 0), 0.0, (math.cos(math.radians(170)), math.sin(math.radians(170))), 0.0, False)
    robots = {'amr_01': (0.0, 0.8, 0.0)}
    for t in [0.5 * i for i in range(200)]:
        goal, walking = f.target((0, 0), math.pi, (0.0, 0.0), t, True, robots)
        assert not walking and f.mode == 'seated'
        assert abs(math.degrees(math.atan2(math.sin(goal - math.pi), math.cos(goal - math.pi)))) <= 4.0 + 1e-9


def test_seated_still_is_off_by_default():
    # 끄면(기본) 예전처럼 가까운 로봇 쪽으로 돈다
    f = GuestFacing('routine_07')
    f.target((0, 0), 0.0, (-1.0, 0.0), 0.0, False)
    f.target((0, 0), math.pi, (0.0, 0.0), 0.0, True, {'amr_01': (0.0, 0.8, 0.0)})
    assert f.mode == 'look_robot'
