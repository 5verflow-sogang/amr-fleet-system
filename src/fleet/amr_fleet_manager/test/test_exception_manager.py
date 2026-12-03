"""관제 예외 관리 (exception_manager.py) 에피소드 시계와, 켰을 때 dispatcher 실패·막힘 길. rclpy 없이 돈다."""

import json

import pytest
from amr_fleet_core.assignment import RobotInfo, TaskInfo
from amr_fleet_core.charging import Station

from amr_fleet_manager.dispatcher import (ERROR_CANCELED, STATE_FAILED, STATE_IN_PROGRESS, STATE_PENDING, TYPE_RETURN,
                                          Dispatcher, DispatcherConfig)
from amr_fleet_manager.exception_manager import (CALL, DECIDE, EPISODE_END, EPISODE_START, FAILURE, HOLD,
                                                 HOLD_CLEARED, LEAVE_TO_TRAFFIC, REQUEUE, RESEND, STAFF_ACK,
                                                 STAFF_CALL, WAIT, ExceptionConfig, ExceptionManager, RobotSnapshot)

ON = ExceptionConfig(enabled=True)


def snap(xy=(0.0, 0.0), **kwargs):
    return RobotSnapshot(robot_id='amr_01', xy=xy, task_id=kwargs.pop('task_id', 't1'), **kwargs)


def run(m, start, stop, step=1.0, **kwargs):
    """start ~ stop 동안 1 s마다 같은 모습을 넣는다. 나온 (사건, 행동, 시각)."""
    out, now = [], start
    while now <= stop + 1e-9:
        out += [(a.event, a.action, a.t) for a in m.update(now, [snap(**kwargs)])]
        now += step
    return out


def kinds(actions):
    return [(e, a) for e, a, _ in actions]


# ---- 에피소드 시작·끝 ----

def test_episode_starts_after_three_seconds_within_half_a_meter_and_dates_from_the_stop():
    m = ExceptionManager(ON)
    assert run(m, 0.0, 2.0) == []                                   # 아직 3 s 안 됨
    assert run(m, 3.0, 3.0, xy=(0.3, 0.2)) == [(EPISODE_START, 'none', 3.0)]   # 0.5 m 안 꿈틀은 같은 자리
    assert m.episode('amr_01').start == 0.0                         # 시계는 멈춘 때부터


def test_moving_robot_never_starts_an_episode_and_idle_or_docking_robot_neither():
    m = ExceptionManager(ON)
    for i in range(10):
        assert m.update(float(i), [snap(xy=(0.6 * i, 0.0))]) == []   # 계속 나아감
    assert run(m, 10.0, 30.0, task_id='') == []                     # 일 없이 서 있음
    assert run(m, 31.0, 60.0, moving_phase=False) == []             # 도킹·싣기 중


def test_episode_ends_only_after_advancing_more_than_one_meter_from_its_start():
    m = ExceptionManager(ON)
    run(m, 0.0, 5.0)
    assert run(m, 6.0, 8.0, xy=(0.9, 0.0)) == []                    # 0.9 m: 아직 같은 에피소드
    assert kinds(run(m, 9.0, 9.0, xy=(1.2, 0.0))) == [(EPISODE_END, 'none')]
    assert m.episode('amr_01') is None


def test_stop_reason_flips_do_not_reset_the_clock():
    # 사다리 풀기 중 WAIT_GUEST ↔ RECOVERING이 번갈아도 20 s 판단·60 s 호출은 처음 멈춘 때부터
    m = ExceptionManager(ON)
    out = []
    for i in range(0, 61):
        reason = 'WAIT_GUEST' if (i // 4) % 2 else 'RECOVERING'
        out += [(a.event, a.action, a.t) for a in m.update(float(i), [snap(stop_reason=reason)])]
    assert [(e, t) for e, _, t in out] == [(EPISODE_START, 3.0), (DECIDE, 20.0), (STAFF_CALL, 60.0)]


# ---- 20 s 판단 ----

def test_unloaded_robot_is_requeued_once_at_twenty_seconds():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 40.0, stop_reason='WAIT_GUEST')
    assert [(e, a, t) for e, a, t in out if e == DECIDE] == [(DECIDE, REQUEUE, 20.0)]


def test_loaded_robot_keeps_waiting_because_there_is_no_alternate_route_yet():
    m = ExceptionManager(ON)
    actions = []
    for i in range(0, 25):
        actions += m.update(float(i), [snap(loaded=True, stop_reason='WAIT_GUEST')])
    [decide] = [a for a in actions if a.event == DECIDE]
    assert (decide.action, decide.detail) == (WAIT, 'no_alt_route')


def test_robot_waiting_for_another_robot_is_left_to_traffic():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 25.0, stop_reason='WAIT_ROBOT')
    assert [(e, a) for e, a, _ in out if e == DECIDE] == [(DECIDE, LEAVE_TO_TRAFFIC)]


def test_traffic_decision_stays_open_and_decides_again_when_the_robot_still_stands_after_traffic():
    # 20 s에 대치 양보에 맡김(기록 한 번) → 상대가 떠났는데도 서 있으면(정지 이유가 교통이 아님) 그때 넘기기
    m = ExceptionManager(ON)
    out = run(m, 0.0, 40.0, stop_reason='WAIT_ROBOT')
    assert [(e, a, t) for e, a, t in out if e == DECIDE] == [(DECIDE, LEAVE_TO_TRAFFIC, 20.0)]
    out = run(m, 41.0, 50.0, stop_reason='RECOVERING')
    assert [(e, a, t) for e, a, t in out if e == DECIDE] == [(DECIDE, REQUEUE, 41.0)]
    assert [e for e, _, _ in run(m, 51.0, 59.0, stop_reason='RECOVERING')] == []    # 한 번 정하면 끝


def test_server_return_task_is_not_requeued():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 25.0, server_task=True)
    assert [(e, a) for e, a, _ in out if e == DECIDE] == [(DECIDE, WAIT)]


# ---- 직원 호출 ----

def test_staff_call_once_at_sixty_seconds_not_reset_by_the_decision():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 200.0, loaded=True)
    assert [(e, t) for e, a, t in out if e == STAFF_CALL] == [(STAFF_CALL, 60.0)]
    assert m.staff_calls == 1


def test_low_battery_stuck_robot_calls_staff_at_once():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 70.0, battery_percent=25.0)
    calls = [(a, t) for e, a, t in out if e == STAFF_CALL]
    assert calls == [(CALL, 3.0)]                                    # 에피소드가 열리자마자, 한 번만


def test_new_episode_after_advancing_can_call_again():
    m = ExceptionManager(ON)
    run(m, 0.0, 61.0)
    run(m, 62.0, 62.0, xy=(2.0, 0.0))
    out = run(m, 63.0, 130.0, xy=(2.0, 0.0))
    assert [t for e, _, t in out if e == STAFF_CALL] == [122.0]      # 새 에피소드: 62 s에 멈춤 + 60 s
    assert m.staff_calls == 2


# ---- 구역 줄서기 ----

def test_zone_queue_does_not_start_an_episode():
    m = ExceptionManager(ON)
    assert run(m, 0.0, 100.0, stop_reason='WAIT_ZONE') == []
    assert run(m, 101.0, 200.0, zone_waiting=True) == []
    # 허가를 받고도 못 움직이면 그때부터 잰다
    assert [(e, t) for e, _, t in run(m, 201.0, 225.0)][:2] == [(EPISODE_START, 204.0), (DECIDE, 221.0)]


# ---- 실패 ----

def test_failure_opens_an_episode_counts_as_the_decision_and_keeps_the_sixty_second_clock():
    m = ExceptionManager(ON)
    acts = m.on_failure(5.0, snap(task_id=''), 't1', loaded=True)
    assert [(a.event, a.action, a.detail) for a in acts] == [
        (EPISODE_START, 'none', 'failure'), (FAILURE, HOLD, 'no_alt_route')]
    # 붙잡힌 작업을 든 채 서 있다: 20 s 판단은 다시 하지 않고, 실패 시각부터 60 s에 직원 호출
    out = run(m, 6.0, 80.0, loaded=True, moving_phase=False, held=True)
    assert [(e, t) for e, _, t in out] == [(STAFF_CALL, 65.0)]


def test_failure_after_leaving_the_old_episode_opens_a_new_one_here():
    # 옛 에피소드 자리에서 이미 나아간 뒤 실패: 옛 자리 기준으로 다음 틱에 끝나 붙잡기가 바로 풀리면 안 된다
    m = ExceptionManager(ON)
    run(m, 0.0, 5.0)
    acts = m.on_failure(6.0, snap(xy=(3.0, 0.0), task_id=''), 't1', loaded=True)
    assert [(a.event, a.detail) for a in acts][:2] == [(EPISODE_END, 'advanced'), (EPISODE_START, 'failure')]
    assert m.episode('amr_01').xy == (3.0, 0.0)
    assert run(m, 7.0, 10.0, xy=(3.0, 0.0), held=True, moving_phase=False) == []


def test_reaching_the_station_or_a_new_task_ends_the_episode():
    # 픽업 앞 1 m 안에서 잠깐 기다린 뒤 싣기 60 s: 정상 작업이라 직원 호출이 나오면 안 된다
    m = ExceptionManager(ON)
    run(m, 0.0, 5.0)
    assert kinds(run(m, 6.0, 6.0, xy=(0.5, 0.0), moving_phase=False)) == [(EPISODE_END, 'none')]
    assert run(m, 7.0, 80.0, xy=(0.5, 0.0), moving_phase=False) == []
    # 다른 일반 작업을 받았다: 옛 시계로 새 작업을 바로 넘기거나 호출하지 않는다
    m = ExceptionManager(ON)
    run(m, 0.0, 30.0)
    out = run(m, 31.0, 31.0, task_id='t2')
    assert kinds(out) == [(EPISODE_END, 'none')]


def test_server_return_after_requeue_keeps_the_sixty_second_clock():
    m = ExceptionManager(ON)
    run(m, 0.0, 22.0)                                                # 20 s 넘기기
    run(m, 23.0, 24.0, task_id='')                                   # 취소 완료, 잠깐 일 없음
    out = run(m, 25.0, 70.0, task_id='return_amr_01_0001', server_task=True)
    assert [(e, t) for e, _, t in out] == [(STAFF_CALL, 60.0)]


def test_unloaded_failure_is_a_requeue():
    m = ExceptionManager(ON)
    [_, fail] = m.on_failure(5.0, snap(), 't1', loaded=False)
    assert (fail.event, fail.action) == (FAILURE, REQUEUE)


def test_events_are_json_lines_with_numbers():
    m = ExceptionManager(ON)
    [start] = [a for a in m.update(0.0, [snap()]) + m.update(3.0, [snap(stop_reason='WAIT_GUEST')])]
    d = json.loads(start.to_json())
    assert (d['robot'], d['event'], d['episode_start'], d['t'], d['reason']) == \
        ('amr_01', EPISODE_START, 0.0, 3.0, 'WAIT_GUEST')
    assert set(d['numbers']) == {'elapsed_s', 'moved_m', 'battery_percent', 'loaded', 'staff_calls'}


def test_disabled_manager_does_nothing():
    m = ExceptionManager(ExceptionConfig())
    assert run(m, 0.0, 100.0) == []
    assert m.on_failure(5.0, snap(), 't1', loaded=True) == []


def test_bad_config_rejected():
    with pytest.raises(ValueError):
        ExceptionConfig(still_m=1.0, release_m=1.0)
    with pytest.raises(ValueError):
        ExceptionConfig(decide_s=70.0, call_s=60.0)


# ---- 켰을 때 dispatcher: 실패는 같은 로봇에게 같은 목표로 다시 가지 않는다 ----

WAITS = (Station('wait_1', (20.0, 1.0)),)


def task(task_id, xy=(0.0, 0.0)):
    return TaskInfo(task_id=task_id, task_type=0, dropoff_xy=(50.0, 50.0), pickup_xy=xy, priority=0, created=0.0)


def robot(robot_id, xy=(0.0, 0.0), mode=0):
    return RobotInfo(robot_id=robot_id, xy=xy, battery_percent=100.0, mode=mode)


def _loaded_failure(d):
    """amr_01이 t1을 싣고 가다 (40, 40)에서 실패했다. amr_02는 픽업 자리 옆에 비어 있다."""
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    assert [(c.robot_id, c.task_id) for c in d.assign(0.0)[0]] == [('amr_01', 't1')]
    for p in ('move_to_pickup', 'docking', 'loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 2.0)
    d.update_robot(robot('amr_01', (40.0, 40.0), mode=1), 't1', 2.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=3.0, phase='move_to_dropoff')
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 3.0)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 3.0)


def test_loaded_failure_is_held_on_its_robot_and_not_resent_until_it_moves():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, idle_return_s=10.0))
    _loaded_failure(d)
    held = d.held_task('amr_01')
    assert held is not None and held.info.task_id == 't1' and held.held
    for now in (3.0, 10.0, 30.0, 100.0):
        d.update_robot(robot('amr_01', (40.0, 40.0)), '', now)
        d.update_robot(robot('amr_02', (0.5, 0.0)), '', now)
        assert d.plan_charging(now) == []                            # 실은 로봇에게 복귀도 내지 않는다 (짐을 잊는다)
        assert d.assign(now)[0] == []                                # 같은 목표 재전송 없음, 다른 로봇에게도 안 감
    # 로봇이 나아갔다(예외 관리 에피소드 끝): 같은 로봇에게 새 명령 번호로 다시 낸다
    assert d.release_hold('amr_01')
    [again] = d.assign(101.0)[0]
    assert (again.robot_id, again.task_id) == ('amr_01', 't1')


def test_old_behavior_resends_the_loaded_task_to_the_same_robot_when_disabled():
    d = Dispatcher(DispatcherConfig())
    _loaded_failure(d)
    assert d.held_task('amr_01') is None
    assert [(c.robot_id, c.task_id) for c in d.assign(3.0)[0]] == [('amr_01', 't1')]


def test_unloaded_failure_goes_to_the_queue_and_the_failed_robot_waits_to_move():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1', (5.0, 0.0)))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='move_to_pickup')
    d.update_robot(robot('amr_01', mode=1), 't1', 1.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0, phase='move_to_pickup')
    d.update_robot(robot('amr_01'), '', 2.0)
    assert (d.tasks['t1'].state, d.tasks['t1'].failures) == (STATE_PENDING, 1)
    # 실패한 로봇에게는 같은 작업을 다시 주지 않고 대기 자리 복귀를 낸다
    [ret] = d.plan_charging(2.0)
    assert (ret.robot_id, ret.task_type) == ('amr_01', TYPE_RETURN)
    assert [(c.robot_id, c.task_id) for c in d.assign(2.0)[0]] == [('amr_01', ret.task_id)]
    d.update_robot(robot('amr_02', (6.0, 0.0)), '', 3.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(3.0)[0]] == [('amr_02', 't1')]


def test_server_return_failure_is_not_resent_when_enabled():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, failed_retries=1))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1', (5.0, 0.0)))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='move_to_pickup')
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0, phase='move_to_pickup')
    d.update_robot(robot('amr_01'), '', 2.0)
    [ret] = d.plan_charging(2.0)
    d.assign(2.0)
    d.on_status(ret.task_id, 'amr_01', STATE_FAILED, now=5.0)
    d.update_robot(robot('amr_01'), '', 5.0)
    assert d.tasks[ret.task_id].state == STATE_FAILED                # 같은 복귀를 다시 내지 않는다
    assert 'amr_01' in d.quarantine                                  # 복귀도 못 가면 갇힘 격리 (예전과 같은 길)


def test_stall_s_does_not_act_when_the_manager_owns_it():
    d = Dispatcher(DispatcherConfig(exception_manager=True, stall_s=60.0, wait_stations=WAITS))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1', (5.0, 0.0)))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=0.0, phase='move_to_pickup')
    for i in range(0, 200):
        d.update_robot(robot('amr_01', mode=1), 't1', float(i))
        assert d.stalled_cancels(float(i)) == []
    assert d.stalled_loaded() == {}


def test_manager_requeue_reuses_the_stall_cancel_path():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1', (5.0, 0.0)))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=0.0, phase='move_to_pickup')
    d.update_robot(robot('amr_01', mode=1), 't1', 20.0)
    cancel = d.request_requeue('amr_01', 20.0)
    assert (cancel.robot_id, cancel.task_id, cancel.first) == ('amr_01', 't1', True)
    assert d.request_requeue('amr_01', 20.5) is None                 # 이미 취소 중
    [resend] = d.stalled_cancels(21.0)                               # 확인 전에는 같은 번호로 다시
    assert (resend.assignment_id, resend.first) == (cancel.assignment_id, False)
    d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=21.5)
    assert (d.tasks['t1'].state, d.tasks['t1'].failures) == (STATE_PENDING, 0)
    assert d.proving_robots() == {'amr_01': (0.0, 0.0)} and d.stall_count == 1


def test_manager_requeue_refuses_loaded_or_server_tasks():
    d = Dispatcher(DispatcherConfig(exception_manager=True))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    for p in ('move_to_pickup', 'loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    assert d.request_requeue('amr_01', 20.0) is None
    assert d.request_requeue('nobody', 20.0) is None


def test_loaded_failure_is_not_counted_toward_quarantine_so_the_hold_survives():
    # 같은 자리 연속 실패 격리가 걸리면 붙잡기가 풀려 다른 로봇이 픽업부터 다시 한다 (짐은 1호에 실린 채)
    d = Dispatcher(DispatcherConfig(exception_manager=True, stuck_after_failures=1))
    _loaded_failure(d)
    assert 'amr_01' not in d.quarantine and d.held_task('amr_01') is not None
    assert d.assign(3.0)[0] == []


def test_held_task_goes_to_the_queue_if_its_robot_dies():
    d = Dispatcher(DispatcherConfig(exception_manager=True, reclaim_timeout_s=5.0))
    _loaded_failure(d)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 20.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(20.0)[0]] == [('amr_02', 't1')]
    assert d.tasks['t1'].held is False


# ---- 짐 실은 채 실패: 막은 원인이 풀렸을 때만 새 번호로 한 번 다시 (12/3 연우 결정) ----
# 목표가 없는 로봇의 정지 이유는 IDLE이라 "대기가 끝났나"를 볼 수 없다. 그래서 실패 직전 막은 원인을 적어 두고
# (1) 막던 로봇이 그 자리에서 1 m 넘게 떠남 (2) 직원 확인 (3) 로봇이 나아감(에피소드 끝) 중 하나일 때만 다시 낸다

def two(m, now, a_xy=(0.0, 0.0), b_xy=(1.0, 0.0), **a_kwargs):
    """amr_01(실패한 로봇)과 amr_02(막던 로봇)를 같이 넣는다."""
    a = RobotSnapshot(robot_id='amr_01', xy=a_xy, task_id=a_kwargs.pop('task_id', 't1'), **a_kwargs)
    b = RobotSnapshot(robot_id='amr_02', xy=b_xy, task_id='t2', moving_phase=False)
    return m.update(now, [a, b])


def _fail_behind(m, reason, peer=''):
    for i in range(0, 10):
        two(m, float(i), loaded=True, stop_reason=reason, peer_id=peer)
    a = RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='', stop_reason='IDLE')
    return m.on_failure(10.0, a, 't1', loaded=True)


HELD = dict(loaded=True, moving_phase=False, held=True, stop_reason='IDLE')


def test_loaded_failure_behind_a_robot_resends_once_after_that_robot_leaves():
    m = ExceptionManager(ON)
    _fail_behind(m, 'WAIT_ROBOT', 'amr_02')
    out = []
    for i in range(11, 200):
        out += two(m, float(i), **HELD)                                  # 막던 로봇이 그대로: 다시 안 보낸다
    assert [a for a in out if a.action == RESEND] == []
    out = two(m, 200.0, b_xy=(1.4, 0.0), **HELD)                         # 0.4 m만 비킴: 아직
    assert [a for a in out if a.action == RESEND] == []
    out = two(m, 201.0, b_xy=(2.2, 0.0), **HELD)                         # 1.2 m 떠남
    [resend] = [a for a in out if a.action == RESEND]
    assert (resend.event, resend.detail, resend.task_id) == (HOLD_CLEARED, 'peer_left', 't1')
    out = []
    for i in range(202, 260):
        out += two(m, float(i), b_xy=(5.0, 0.0), **HELD)                 # 한 번만
    assert [a for a in out if a.action == RESEND] == []


def test_loaded_failure_behind_a_guest_waits_for_staff_and_resends_on_confirmation():
    m = ExceptionManager(ON)
    _fail_behind(m, 'WAIT_GUEST')
    out = []
    for i in range(11, 300):
        out += two(m, float(i), **HELD)
    assert [a for a in out if a.action == RESEND] == []                  # 손님은 관제가 못 본다: 스스로 다시 보내지 않음
    assert [a.event for a in out].count(STAFF_CALL) == 1                 # 60 s 직원 호출은 한 번
    a = RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), **HELD)
    [ack, resend, end] = m.staff_ack(300.0, a)
    assert ack.event == STAFF_ACK
    assert (resend.event, resend.action, resend.detail) == (HOLD_CLEARED, RESEND, 'staff_ack')
    assert (end.event, end.detail) == (EPISODE_END, 'resent')          # 또 실패하면 새 시계로 다시 호출


def test_unknown_cause_is_resent_only_after_staff_confirmation():
    m = ExceptionManager(ON)
    _fail_behind(m, 'MOVING')                                             # 경로 계산 실패 등: 원인을 모른다
    out = []
    for i in range(11, 120):
        out += two(m, float(i), b_xy=(9.0, 9.0), **HELD)                  # 다른 로봇이 움직여도 상관없다
    assert [a for a in out if a.action == RESEND] == []


def test_staff_ack_on_a_robot_that_holds_nothing_resends_nothing():
    m = ExceptionManager(ON)
    acts = m.staff_ack(5.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='t1'))
    assert [a.action for a in acts] == ['none'] and acts[0].event == STAFF_ACK


def test_a_second_failure_after_the_resend_needs_a_new_clearing():
    m = ExceptionManager(ON)
    _fail_behind(m, 'WAIT_ROBOT', 'amr_02')
    assert [a.action for a in two(m, 20.0, b_xy=(3.0, 0.0), **HELD)].count(RESEND) == 1
    for i in range(21, 30):                                               # 다시 받아 가다 같은 로봇 뒤에서 또 섬
        two(m, float(i), b_xy=(3.0, 0.0), a_xy=(1.0, 0.0), loaded=True, stop_reason='WAIT_ROBOT', peer_id='amr_02')
    a = RobotSnapshot(robot_id='amr_01', xy=(1.0, 0.0), task_id='', stop_reason='IDLE')
    m.on_failure(30.0, a, 't1', loaded=True)
    out = []
    for i in range(31, 100):
        out += two(m, float(i), a_xy=(1.0, 0.0), b_xy=(3.0, 0.0), **HELD)
    assert [a for a in out if a.action == RESEND] == []
    assert [a.detail for a in two(m, 100.0, a_xy=(1.0, 0.0), b_xy=(4.5, 0.0), **HELD) if a.action == RESEND] \
        == ['peer_left']


# ---- 12/3 새 눈 검토 반영 ----

def test_blocked_and_idle_after_waiting_for_a_robot_keep_that_robot_as_the_cause():
    # 사다리 취소·Nav2 실패 뒤 정지 이유는 BLOCKED·IDLE(peer 없음)로 바뀐다: 그 결과가 막던 로봇 기록을 덮으면 안 된다
    m = ExceptionManager(ON)
    for i in range(0, 8):
        two(m, float(i), loaded=True, stop_reason='WAIT_ROBOT', peer_id='amr_02')
    two(m, 8.0, loaded=True, stop_reason='BLOCKED')
    two(m, 9.0, loaded=True, stop_reason='IDLE')
    m.on_failure(10.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id=''), 't1', loaded=True)
    assert [a.detail for a in two(m, 11.0, b_xy=(2.5, 0.0), **HELD) if a.action == RESEND] == ['peer_left']


def test_a_later_cause_replaces_the_old_robot_cause():
    # 로봇 뒤에서 기다리다 구역 대기로 바뀐 뒤 실패: 원인은 구역. 옛 막던 로봇이 움직여도 다시 보내지 않는다
    m = ExceptionManager(ON)
    for i in range(0, 5):
        two(m, float(i), loaded=True, stop_reason='WAIT_ROBOT', peer_id='amr_02')
    for i in range(5, 10):
        two(m, float(i), loaded=True, stop_reason='WAIT_ZONE')
    m.on_failure(10.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id=''), 't1', loaded=True)
    assert [a for a in two(m, 11.0, b_xy=(5.0, 0.0), **HELD) if a.action == RESEND] == []


def test_failure_again_after_a_staff_resend_calls_staff_again():
    m = ExceptionManager(ON)
    _fail_behind(m, 'WAIT_GUEST')
    for i in range(11, 80):
        two(m, float(i), **HELD)
    m.staff_ack(80.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), **HELD))
    for i in range(81, 90):                                              # 다시 받아 같은 손님 앞에 또 섬
        two(m, float(i), loaded=True, stop_reason='WAIT_GUEST')
    m.on_failure(90.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id=''), 't1', loaded=True)
    out = []
    for i in range(91, 200):
        out += two(m, float(i), **HELD)
    calls = [a.t for a in out if a.event == STAFF_CALL]
    assert len(calls) == 1 and 140.0 <= calls[0] <= 151.0                 # 새 에피소드 시계로 다시 한 번


def test_failure_after_advancing_does_not_resend_at_once():
    # 마지막 판단 뒤 1 m 넘게 나아가서 실패: 옛 에피소드는 끝나지만 붙잡은 작업을 바로 다시 내지 않는다
    m = ExceptionManager(ON)
    for i in range(0, 8):
        two(m, float(i), loaded=True, stop_reason='WAIT_GUEST')
    acts = m.on_failure(9.0, RobotSnapshot(robot_id='amr_01', xy=(1.5, 0.0), task_id=''), 't1', loaded=True)
    assert [a for a in acts if a.action == RESEND] == []
    assert [a for a in two(m, 10.0, a_xy=(1.5, 0.0), b_xy=(1.0, 3.0), **HELD) if a.action == RESEND] == []


def test_held_robot_moved_more_than_a_metre_is_resent_once():
    m = ExceptionManager(ON)
    _fail_behind(m, 'WAIT_GUEST')
    out = two(m, 30.0, a_xy=(1.2, 0.0), b_xy=(5.0, 5.0), **HELD)          # 직원이 밀어 옮김
    assert [(a.action, a.detail) for a in out if a.action == RESEND] == [(RESEND, 'advanced')]
    assert [a for a in two(m, 31.0, a_xy=(1.2, 0.0), b_xy=(5.0, 5.0), **HELD) if a.action == RESEND] == []


def test_adopting_a_ledger_hold_without_a_failure_report():
    # 장부만 붙잡고(넘겨받은 작업 등) 예외 관리에 기록이 없으면 노드가 맞춘다: 직원 확인으로 풀린다
    m = ExceptionManager(ON)
    assert not m.has_hold('amr_01')
    m.on_failure(5.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id=''), 't1', loaded=True)
    assert m.has_hold('amr_01')
    assert [a.detail for a in m.staff_ack(6.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), **HELD))
            if a.action == RESEND] == ['staff_ack']


def test_loaded_wait_timeout_is_not_held_but_continues_on_the_same_robot_with_one_staff_call():
    # 로봇 BT의 구역 허가 60 s·이동 300 s 초과는 막힘이 아니라 기다리는 중: 붙잡지 않고 바로 이어 간다
    m = ExceptionManager(ON)
    for i in range(0, 50):
        two(m, float(i), loaded=True, stop_reason='WAIT_GUEST')
    a = RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='', stop_reason='IDLE')
    acts = m.on_failure(50.0, a, 't1', loaded=True, wait_timeout=True)
    assert [(x.event, x.action, x.detail) for x in acts] == [(FAILURE, RESEND, 'wait_timeout')]
    assert not m.has_hold('amr_01')
    assert m.episode('amr_01').start == 0.0                              # 같은 에피소드, 시계 그대로
    out = []
    for i in range(51, 200):
        out += two(m, float(i), loaded=True, stop_reason='WAIT_GUEST')  # 다시 받아 계속 기다림
    assert [(x.event, x.t) for x in out if x.event == STAFF_CALL] == [(STAFF_CALL, 60.0)]
    assert [x for x in out if x.event == EPISODE_END] == []
