"""구역 밖 대치(서로 막고 멈춘 로봇들) 탐지와 양보 지시."""

import math

from amr_fleet_core.deadlock import BACK, FORWARD, StandoffConfig, StandoffDetector

CFG = StandoffConfig(radius_m=1.2, still_s=10.0, still_m=0.2, cooldown_s=20.0)


def feed(det, robot, x, y, yaw=0.0, busy=True, active=True, t0=0.0, t1=30.0, step=0.5):
    t = t0
    while t <= t1 + 1e-9:
        det.update(robot, t, x, y, yaw, busy, active)
        t += step


def no_priority(_robot):
    return 0


def test_two_busy_robots_face_to_face_lower_priority_backs_off():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0)            # 동쪽을 본다
    feed(det, 'amr_02', 0.65, 0.0, yaw=math.pi)        # 서쪽을 본다, 마주 섰다
    prio = {'amr_01': 5, 'amr_02': 0}
    orders = det.check(30.0, prio.get)
    assert len(orders) == 1
    o = orders[0]
    assert (o.robot_id, o.yield_to, o.group) == ('amr_02', 'amr_01', ('amr_01', 'amr_02'))
    assert o.direction == BACK   # 상대가 앞에 있다


def test_robot_facing_the_other_backs_off_even_with_earlier_id():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0)   # amr_03의 뒤에 서서 amr_03을 본다
    feed(det, 'amr_03', 0.7, 0.0, yaw=0.0)   # 등진 쪽(amr_01 반대, 앞)은 대개 가려던 선반이다
    [o] = det.check(30.0, no_priority)
    # 11/14 standoff_resp: '앞으로' 지시 55건 중 1건만 움직였고 '뒤로'는 15건 중 14건 움직였다
    assert (o.robot_id, o.direction) == ('amr_01', BACK)


def test_same_group_again_rotates_to_the_other_robot():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0, busy=False)
    feed(det, 'amr_02', 0.6, 0.0, yaw=math.pi)
    [o] = det.check(30.0, no_priority)
    assert o.robot_id == 'amr_01'                     # 작업 없는 로봇 먼저
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0, busy=False, t0=30.5, t1=61.0)
    feed(det, 'amr_02', 0.6, 0.0, yaw=math.pi, t0=30.5, t1=61.0)
    [o] = det.check(61.0, no_priority)
    assert o.robot_id == 'amr_02'                     # 비켰는데도 안 풀렸으면 다른 로봇 차례
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0, busy=False, t0=61.5, t1=92.0)
    feed(det, 'amr_02', 0.6, 0.0, yaw=math.pi, t0=61.5, t1=92.0)
    assert det.check(92.0, no_priority)[0].robot_id == 'amr_01'


def test_not_yet_still_long_enough():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, t0=25.0)
    feed(det, 'amr_02', 0.6, 0.0, t0=25.0)
    assert det.check(30.0, no_priority) == []


def test_moving_robot_is_not_in_standoff():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0)
    t = 0.0
    while t <= 30.0:
        # 0.05 m/s로 천천히 지나간다 (10 s에 0.5 m > still_m). 11/2 북쪽 통로처럼 0.02 m/s로 밀리는 건
        # 10 s에 0.2 m라 멈춤으로 잡힌다 - 그건 대치가 맞다
        det.update('amr_02', t, 0.6 + 0.05 * t, 0.0, 0.0, True)
        t += 0.5
    assert det.check(30.0, no_priority) == []


def test_far_apart_or_idle_only_is_not_standoff():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0)
    feed(det, 'amr_02', 2.0, 0.0)                 # 1.2 m 밖
    feed(det, 'amr_04', 10.0, 0.0, busy=False)
    feed(det, 'amr_05', 10.5, 0.0, busy=False)    # 둘 다 대기 중: 줄 서 있는 것이지 대치가 아니다
    assert det.check(30.0, no_priority) == []


def test_idle_robot_in_the_way_yields_first():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, busy=False)
    feed(det, 'amr_02', 0.6, 0.0, yaw=math.pi)
    prio = {'amr_01': 0, 'amr_02': 0}
    [o] = det.check(30.0, prio.get)
    assert o.robot_id == 'amr_01'


def test_inactive_robot_is_ignored():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0)
    feed(det, 'amr_02', 0.6, 0.0, active=False)   # 충전·오류
    assert det.check(30.0, no_priority) == []


def test_chain_of_three_is_one_group_and_cooldown_blocks_repeat():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0)
    feed(det, 'amr_02', 1.0, 0.0)
    feed(det, 'amr_03', 2.0, 0.0)     # amr_01과는 2 m지만 amr_02를 거쳐 이어진다
    [o] = det.check(30.0, no_priority)
    assert o.group == ('amr_01', 'amr_02', 'amr_03')
    assert (o.robot_id, o.yield_to, o.direction) == ('amr_01', 'amr_02', BACK)   # amr_02를 마주 보는 로봇
    feed(det, 'amr_01', 0.0, 0.0, t0=30.5, t1=49.0)
    feed(det, 'amr_02', 1.0, 0.0, t0=30.5, t1=49.0)
    feed(det, 'amr_03', 2.0, 0.0, t0=30.5, t1=49.0)
    assert det.check(49.0, no_priority) == []          # cooldown 20 s 안
    feed(det, 'amr_01', 0.0, 0.0, t0=49.5, t1=51.0)
    feed(det, 'amr_02', 1.0, 0.0, t0=49.5, t1=51.0)
    feed(det, 'amr_03', 2.0, 0.0, t0=49.5, t1=51.0)
    assert len(det.check(51.0, no_priority)) == 1      # 그래도 안 풀렸으면 다시 지시


def test_old_or_duplicate_state_is_ignored():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0)
    det.update('amr_01', 10.0, 5.0, 5.0, 0.0, True)     # 늦게 온 옛 상태
    feed(det, 'amr_02', 0.6, 0.0)
    assert len(det.check(30.0, no_priority)) == 1


def test_direction_flips_when_a_third_robot_blocks_the_way_back():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0)
    feed(det, 'amr_02', 0.2, 0.8, yaw=math.pi)             # 상대, 비스듬히 앞 (옆으로 0.8 > corridor라 앞길은 안 막음)
    feed(det, 'amr_03', -1.0, 0.1, yaw=0.0, active=False)  # 뒤에 서 있는 로봇 (도킹 중이라 묶음엔 안 들어감)
    prio = {'amr_01': 0, 'amr_02': 5, 'amr_03': 0}
    [o] = det.check(30.0, prio.get)
    assert (o.robot_id, o.group) == ('amr_01', ('amr_01', 'amr_02'))
    assert o.direction == FORWARD   # 상대에게서 멀어지는 쪽(뒤)은 amr_03이 막아 앞으로


def test_next_candidate_when_victim_boxed_in():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0)
    feed(det, 'amr_02', 0.65, 0.0, yaw=math.pi)
    feed(det, 'amr_03', -0.9, 0.0, yaw=0.0, active=False)   # amr_01 뒤
    prio = {'amr_01': 0, 'amr_02': 5}
    [o] = det.check(30.0, prio.get)
    # amr_01은 앞(amr_02)·뒤(amr_03) 다 막혔다 → 우선순위가 높아도 amr_02가 비킨다 (amr_02 뒤는 비어 있다)
    assert o.robot_id == 'amr_02' and o.direction == BACK


def test_no_order_when_everyone_boxed_in():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0)
    feed(det, 'amr_02', 0.65, 0.0, yaw=math.pi)
    feed(det, 'amr_03', -0.9, 0.0, active=False)
    feed(det, 'amr_04', 1.55, 0.0, active=False)
    assert det.check(30.0, no_priority) == []


def feed_waiting(det, robot, x, y, yaw, waiting_for, t1=30.0):
    t = 0.0
    while t <= t1 + 1e-9:
        det.update(robot, t, x, y, yaw, True, True, waiting_for=waiting_for)
        t += 0.5


def test_permit_waiter_blocking_the_holders_exit_yields_first():
    """허가를 기다리는 amr_02가 좁은 통로에서 나오는 점유 로봇 amr_01의 길을 막고 섰다: 원(허가 ↔ 몸)이라 대기 로봇이
    물러난다. 우선순위가 낮은 쪽(amr_01, 작업 우선순위 0)보다 대기 로봇이 먼저다."""
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, yaw=0.0)                               # 통로 안, 동쪽 출구를 본다
    feed_waiting(det, 'amr_02', 0.7, 0.0, math.pi, waiting_for=('amr_01',))  # 출구 앞, 통로를 본다
    prio = {'amr_01': 0, 'amr_02': 5}
    [o] = det.check(30.0, prio.get)
    assert (o.robot_id, o.yield_to, o.direction) == ('amr_02', 'amr_01', BACK)


def test_permit_waiters_in_line_are_not_a_standoff():
    """같은 입구 앞에 줄 선 대기 로봇끼리는 묶지 않는다 (줄 서기는 정상)."""
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 5.0, 0.0)                                         # 통로 안 점유 로봇, 멀리
    feed_waiting(det, 'amr_02', 0.0, 0.0, 0.0, waiting_for=('amr_01',))
    feed_waiting(det, 'amr_03', -0.7, 0.0, 0.0, waiting_for=('amr_01',))
    assert det.check(30.0, no_priority) == []


def test_permit_waiter_near_an_unrelated_robot_is_not_grouped():
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 5.0, 0.0)
    feed_waiting(det, 'amr_02', 0.0, 0.0, 0.0, waiting_for=('amr_01',))
    feed(det, 'amr_03', 0.7, 0.0, yaw=math.pi)                            # 점유 로봇이 아닌 이웃
    assert det.check(30.0, no_priority) == []


# ---- 일 없이 서 있는 로봇 (12/3 식당 소크 integ1·integ3peak 오판) ----
# 대기 자리 config/stations_restaurant.yaml wait_1~5: y 5.2, x 6.9부터 1.1 m 간격, 남쪽(-90°)을 본다
WAIT = {f'amr_0{i + 1}': (6.9 + 1.1 * i, 5.2) for i in range(5)}
SOUTH = -math.pi / 2


def stand(det, robot, x, y, t0, t1, busy=False, goal=None, step=0.5, yaw=None):
    t = t0
    while t <= t1 + 1e-9:
        det.update(robot, t, x, y, SOUTH if yaw is None else yaw, busy, True, goal=goal)
        t += step


def replay(det, state_at, t1, step=0.5):
    """서버처럼 RobotState(2 Hz)를 시간 순서대로 넣고 1 s마다 check. 나온 지시 전부 (시각, 지시)."""
    orders = []
    for k in range(int(round(t1 / step)) + 1):
        t = k * step
        for robot, (x, y, busy, goal) in sorted(state_at(t).items()):
            det.update(robot, t, x, y, SOUTH, busy, True, goal=goal)
        if k % int(round(1.0 / step)) == 0:
            orders += [(t, o) for o in det.check(t, no_priority)]
    return orders


def test_robot_just_assigned_at_the_wait_line_is_not_a_standoff():
    """integ3peak 첫 할당: 5대가 대기 자리에 서 있다가 amr_01이 일을 받고 출발한 지 3.8 s에
    '['amr_01'..'amr_05']가 멈춰 있음 → amr_05가 뒤로 비켜 amr_04에게 양보'가 났다 (integ1 첫 할당도 같다: 3.1 s).
    amr_01은 그 사이 4 cm만 움직였고(창 10 s 대부분이 일 받기 전), 나머지 넷은 일이 없다."""
    assigned = 30.0
    goal = ('task_s1_0001', 'move_to_pickup')
    # robot_states.csv 826.77 (6.900, 5.200) 할당 → 828.49 (6.899, 5.158) → 830.21 (6.881, 4.991) → 831.99 (6.842, 4.753)
    track = ((0.0, 5.200), (1.7, 5.158), (3.4, 4.991), (5.2, 4.753))

    def state_at(t):
        s = {r: (x, y, False, None) for r, (x, y) in WAIT.items()}
        if t >= assigned:
            y = [y for dt, y in track if dt <= t - assigned][-1]
            s['amr_01'] = (6.9, y, True, goal)
        return s

    assert replay(StandoffDetector(CFG), state_at, assigned + 5.0) == []


def test_second_assignment_at_the_wait_line_is_not_a_standoff():
    """integ1·integ3peak 두 번째 할당: amr_02가 wait_2에서 일을 받은 지 2.9 s(integ1)·3.6 s(integ3peak)에
    '['amr_02','amr_03','amr_04']가 멈춰 있음 → amr_03가 뒤로 비켜 amr_02에게 양보'. amr_02는 3 cm 움직였고 amr_03·04는
    일이 없다 (amr_05는 그 전 대치 양보로 줄에서 0.6 m 내려가 있다, amr_01은 일하러 멀리)."""
    assigned = 60.0

    def state_at(t):
        s = {r: (*WAIT[r], False, None) for r in ('amr_02', 'amr_03', 'amr_04')}
        s['amr_05'] = (11.306, 4.576, False, None)
        s['amr_01'] = (-8.274, 3.276, False, None)
        if t >= assigned:
            # 일을 받고 3 cm 움직인 채 (integ1 1796224094.84: 7.991, 5.174)
            s['amr_02'] = (7.991, 5.174, True, ('task_s1_0002', 'move_to_pickup'))
        return s

    assert replay(StandoffDetector(CFG), state_at, assigned + 4.0) == []


def test_robot_assigned_at_the_wait_line_but_boxed_in_is_still_caught():
    """막 일을 받은 로봇이라도 목표를 받고 still_s 넘게 옆 로봇에 막혀 있으면 대치다. 묶음은 막힌 로봇과 그 곁의 작업 없는
    로봇뿐이고(줄 전체가 아니다), 작업 없는 로봇이 비킨다."""
    det = StandoffDetector(CFG)
    for r, xy in WAIT.items():
        stand(det, r, *xy, 0.0, 30.0)
    for t0, t1 in ((30.5, 39.0), (39.5, 41.0)):
        stand(det, 'amr_03', *WAIT['amr_03'], t0, t1, busy=True, goal=('task_9', 'move_to_pickup'))
        for r, xy in WAIT.items():
            if r != 'amr_03':
                stand(det, r, *xy, t0, t1)
        if t1 == 39.0:
            assert det.check(39.0, no_priority) == []       # 목표를 받은 지 still_s(10 s)가 안 됐다
    [o] = det.check(41.0, no_priority)
    assert o.group == ('amr_02', 'amr_03', 'amr_04')
    assert o.robot_id in ('amr_02', 'amr_04') and o.yield_to == 'amr_03'


def test_returning_robot_stuck_next_to_an_idle_robot_is_still_caught():
    """integ1 440 s(벽시계 1796224440): 대기 자리로 돌아가던 amr_01(RETURN 작업)이 wait_1 31 cm 앞에서 14 s 넘게 서 있고
    작업 없는 amr_02가 1.13 m 옆에 있다 - 이동 목표가 있는 로봇이 못 움직이므로 계속 잡고, 작업 없는 amr_02가 비킨다."""
    det = StandoffDetector(CFG)
    stand(det, 'amr_02', 8.135, 5.043, 0.0, 30.0)
    stand(det, 'amr_01', 7.014, 4.911, 0.0, 30.0, busy=True, goal=('return_amr_01_0001', 'move_to_dropoff'))
    [o] = det.check(30.0, no_priority)
    assert (o.group, o.robot_id, o.yield_to) == (('amr_01', 'amr_02'), 'amr_02', 'amr_01')


def test_new_goal_restarts_the_still_clock():
    """같은 자리에서 다음 목표(작업·단계)를 받은 로봇은 그때부터 다시 잰다 (적재를 마치고 막 배달을 시작하는 등)."""
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, busy=False)
    stand(det, 'amr_02', 0.6, 0.0, 0.0, 30.0, busy=True, goal=('task_1', 'move_to_pickup'))
    feed(det, 'amr_01', 0.0, 0.0, busy=False, t0=30.5, t1=35.0)
    stand(det, 'amr_02', 0.6, 0.0, 30.5, 35.0, busy=True, goal=('task_2', 'move_to_pickup'))
    assert det.check(35.0, no_priority) == []


def test_idle_robots_in_a_line_with_a_far_busy_robot_are_not_grouped():
    """작업 없는 로봇끼리는 묶지 않는다: 줄 끝 근처에서 막힌 busy 로봇이 있어도 줄 반대편 끝 로봇이 비키지 않는다."""
    det = StandoffDetector(CFG)
    for r, xy in WAIT.items():
        stand(det, r, *xy, 0.0, 30.0)
    stand(det, 'amr_06', 6.9, 4.3, 0.0, 30.0, busy=True, goal=('task_1', 'move_to_dropoff'))   # wait_1 바로 앞에 막힘
    [o] = det.check(30.0, no_priority)
    assert o.group == ('amr_01', 'amr_06') and o.robot_id == 'amr_01'


# ---- 마주 선 두 대 (12/5, 모듈 설명) ----
FACE = StandoffConfig(radius_m=1.2, still_s=10.0, still_m=0.2, cooldown_s=20.0, facing_still_s=4.0)


def test_facing_busy_pair_is_caught_at_facing_still_s_and_bystander_idle_is_not_chosen():
    """12/5 맥 pick1: 매장 앞에서 마주 선 amr_01(동쪽)·amr_03(서쪽), amr_03 곁 1.1 m에 주차한 작업 없는 amr_02.
    예전에는 10 s 뒤 묶음에 든 amr_02가 '작업 없는 로봇 먼저'로 비켰다 (길이 안 열림)."""
    det = StandoffDetector(FACE)
    feed(det, 'amr_02', 4.57, 3.79, yaw=math.pi / 2, busy=False, t1=5.0)
    stand(det, 'amr_01', 3.7, 3.0, 0.0, 5.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=-0.3)
    stand(det, 'amr_03', 4.65, 2.7, 0.0, 5.0, busy=True, goal=('t3', 'move_to_dropoff'), yaw=math.pi)
    assert det.check(3.5, no_priority) == []            # 아직 facing_still_s(4 s) 전
    [o] = det.check(5.0, no_priority)
    assert o.group == ('amr_01', 'amr_03') and o.robot_id in ('amr_01', 'amr_03') and o.direction == BACK


def test_facing_pair_found_late_in_a_group_still_excludes_bystander_idle():
    """facing_still_s를 안 쓰는 설정(예전)에서도 묶음에 마주 선 두 대가 있으면 작업 없는 곁 로봇은 안 고른다."""
    det = StandoffDetector(CFG)
    feed(det, 'amr_02', 4.57, 3.79, yaw=math.pi / 2, busy=False)
    stand(det, 'amr_01', 3.7, 3.0, 0.0, 30.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=-0.3)
    stand(det, 'amr_03', 4.65, 2.7, 0.0, 30.0, busy=True, goal=('t3', 'move_to_dropoff'), yaw=math.pi)
    [o] = det.check(30.0, no_priority)
    assert o.group == ('amr_01', 'amr_02', 'amr_03') and o.robot_id in ('amr_01', 'amr_03')


def test_busy_robots_one_behind_the_other_wait_full_still_s():
    """앞 로봇을 따라 선 로봇(뒤 로봇만 상대를 앞에 둠)은 마주 선 게 아니다 - 앞 로봇이 다른 것을 기다리는 중일 수 있다."""
    det = StandoffDetector(FACE)
    stand(det, 'amr_01', 0.0, 0.0, 0.0, 5.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=0.0)
    stand(det, 'amr_02', 0.8, 0.0, 0.0, 5.0, busy=True, goal=('t2', 'move_to_dropoff'), yaw=0.0)
    assert det.check(5.0, no_priority) == []
    stand(det, 'amr_01', 0.0, 0.0, 5.5, 10.5, busy=True, goal=('t1', 'move_to_dropoff'), yaw=0.0)
    stand(det, 'amr_02', 0.8, 0.0, 5.5, 10.5, busy=True, goal=('t2', 'move_to_dropoff'), yaw=0.0)
    assert len(det.check(10.5, no_priority)) == 1        # still_s(10 s)에는 예전처럼 잡는다


def test_facing_pair_moving_slowly_is_not_still():
    """서로 비켜 가며 조금씩 움직이는(4 s에 0.2 m 넘게) 두 대는 대치가 아니다."""
    det = StandoffDetector(FACE)
    t = 0.0
    while t <= 6.0:
        det.update('amr_01', t, 0.08 * t, 0.0, 0.0, True, goal=('t1', 'move_to_dropoff'))
        det.update('amr_02', t, 1.0, 0.0, math.pi, True, goal=('t2', 'move_to_dropoff'))
        t += 0.5
    assert det.check(6.0, no_priority) == []


def test_facing_pair_victim_rotates_and_cooldown_holds_after_yield():
    """비킨 로봇이 돌아와 또 마주 서면 cooldown(20 s) 뒤에 다시 잡고, 이번에는 다른 로봇이 비킨다."""
    det = StandoffDetector(FACE)
    stand(det, 'amr_01', 0.0, 0.0, 0.0, 5.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=0.0)
    stand(det, 'amr_02', 0.9, 0.0, 0.0, 5.0, busy=True, goal=('t2', 'move_to_dropoff'), yaw=math.pi)
    [first] = det.check(5.0, no_priority)
    stand(det, 'amr_01', 0.0, 0.0, 5.5, 24.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=0.0)
    stand(det, 'amr_02', 0.9, 0.0, 5.5, 24.0, busy=True, goal=('t2', 'move_to_dropoff'), yaw=math.pi)
    assert det.check(24.0, no_priority) == []            # cooldown 안
    stand(det, 'amr_01', 0.0, 0.0, 24.5, 26.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=0.0)
    stand(det, 'amr_02', 0.9, 0.0, 24.5, 26.0, busy=True, goal=('t2', 'move_to_dropoff'), yaw=math.pi)
    [second] = det.check(26.0, no_priority)
    assert {first.robot_id, second.robot_id} == {'amr_01', 'amr_02'}


def test_order_reason_says_why_the_robot_was_chosen():
    det = StandoffDetector(FACE)
    stand(det, 'amr_01', 0.0, 0.0, 0.0, 5.0, busy=True, goal=('t1', 'move_to_dropoff'), yaw=0.0)
    stand(det, 'amr_02', 0.9, 0.0, 0.0, 5.0, busy=True, goal=('t2', 'move_to_dropoff'), yaw=math.pi)
    assert det.check(5.0, no_priority)[0].reason == 'facing'
    det = StandoffDetector(CFG)
    feed(det, 'amr_01', 0.0, 0.0, busy=False)
    feed(det, 'amr_02', 0.6, 0.0, yaw=math.pi)
    assert det.check(30.0, no_priority)[0].reason == 'idle'
