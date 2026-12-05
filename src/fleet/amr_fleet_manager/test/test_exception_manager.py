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
    out = run(m, 0.0, 70.0, battery_percent=12.0)
    calls = [(a, t) for e, a, t in out if e == STAFF_CALL]
    assert calls == [(CALL, 3.0)]                                    # 에피소드가 열리자마자, 한 번만


def test_battery_in_self_charging_range_waits_for_the_usual_sixty_seconds():
    # 자동 충전 기준(식당 30 %) 밑이라도 기본 기준(15 %) 위면 로봇이 스스로 충전하러 가는 정상 구간: 잠깐 설 때마다 부르지 않는다
    # (12/3 B-v3 어려운 판: 충전하러 가던 5호가 3 s 설 때마다 battery_low 호출 2번)
    assert ExceptionConfig().low_battery_percent < 30.0
    m = ExceptionManager(ON)
    out = run(m, 0.0, 70.0, battery_percent=25.0)
    assert [t for e, _, t in out if e == STAFF_CALL] == [60.0]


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
        (EPISODE_START, 'none', 'failure'), (FAILURE, HOLD, 'retry_in_10s')]
    # 붙잡힌 작업을 든 채 서 있다: 20 s 판단은 다시 하지 않고, 10 s 뒤 다시 내고, 실패 시각부터 60 s에 직원 호출
    out = run(m, 6.0, 80.0, loaded=True, moving_phase=False, held=True)
    assert [(e, a, t) for e, a, t in out] == [(HOLD_CLEARED, RESEND, 15.0), (STAFF_CALL, CALL, 65.0)]


def test_failure_after_leaving_the_old_episode_opens_a_new_one_here():
    # 옛 에피소드 자리에서 이미 나아간 뒤 실패: 옛 자리 기준으로 다음 틱에 끝나 붙잡기가 바로 풀리면 안 된다
    m = ExceptionManager(ON)
    run(m, 0.0, 5.0)
    acts = m.on_failure(6.0, snap(xy=(3.0, 0.0), task_id=''), 't1', loaded=True)
    assert [(a.event, a.detail) for a in acts][:2] == [(EPISODE_END, 'advanced'), (EPISODE_START, 'failure')]
    assert m.episode('amr_01').xy == (3.0, 0.0)
    assert run(m, 7.0, 10.0, xy=(3.0, 0.0), held=True, moving_phase=False) == []      # 다시 내기는 10 s 뒤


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
    assert set(d['numbers']) == {'elapsed_s', 'moved_m', 'blocked_s', 'battery_percent', 'loaded', 'staff_calls'}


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


def test_held_task_stays_bound_while_silent_then_goes_to_the_queue():
    # 12/5 묶어 두기 하나로: 소식이 끊겨도 reclaim_timeout_s + lost_call_delay_s(30 s)까지는 그 로봇에 묶어 둔다
    d = Dispatcher(DispatcherConfig(exception_manager=True, reclaim_timeout_s=5.0))
    _loaded_failure(d)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 20.0)
    assert d.assign(20.0)[0] == []
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 40.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(40.0)[0]] == [('amr_02', 't1')]
    assert d.tasks['t1'].held is False


# ---- 짐 실은 채 실패: 기다리며 간격을 늘려 다시 내기 (12/3 연우 결정, 기다림은 실패가 아니다) ----

HELD = dict(loaded=True, moving_phase=False, held=True, stop_reason='IDLE')
IDLE = RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='', stop_reason='IDLE')


def _held_run(m, start, stop, **kwargs):
    out, now = [], start
    while now <= stop + 1e-9:
        out += m.update(now, [RobotSnapshot(robot_id='amr_01', xy=kwargs.get('xy', (0.0, 0.0)), task_id='t1',
                                            **{**HELD, **{k: v for k, v in kwargs.items() if k != 'xy'}})])
        now += 1.0
    return out


def test_loaded_failure_is_resent_after_a_growing_gap_whatever_the_cause():
    # 손님·모르는 원인·로봇 무엇이든: 원인을 따지지 않고 10 → 20 → 40 → 60 → 60 s 간격으로 같은 로봇에게 다시
    m = ExceptionManager(ON)
    run(m, 0.0, 9.0, loaded=True, stop_reason='WAIT_GUEST')
    t, gaps = 10.0, []
    for _ in range(5):
        [fail] = [a for a in m.on_failure(t, IDLE, 't1', loaded=True) if a.event == FAILURE]
        [resend] = [a for a in _held_run(m, t + 1, t + 70) if a.action == RESEND]
        assert (resend.event, resend.detail, resend.task_id) == (HOLD_CLEARED, 'retry', 't1')
        gaps.append(resend.t - t)
        t = resend.t + 1.0
    assert gaps == [10.0, 20.0, 40.0, 60.0, 60.0]
    assert m.staff_calls == 1                                            # 그동안 직원 호출은 한 번


def test_resend_keeps_the_episode_and_its_single_staff_call():
    m = ExceptionManager(ON)
    run(m, 0.0, 49.0, loaded=True, stop_reason='WAIT_GUEST')
    m.on_failure(50.0, IDLE, 't1', loaded=True)
    out = _held_run(m, 51.0, 60.0)
    assert [(a.action, a.t) for a in out] == [(CALL, 60.0), (RESEND, 60.0)]   # 60 s 호출(멈춘 때부터), 10 s 뒤 다시
    assert m.episode('amr_01').start == 0.0                              # 같은 에피소드, 시계 그대로
    out = run(m, 61.0, 200.0, loaded=True, stop_reason='WAIT_GUEST')     # 다시 받아 계속 기다림
    assert [e for e, _, _ in out if e in (STAFF_CALL, EPISODE_END)] == []   # 호출은 한 번뿐


def test_localization_lost_is_held_for_staff_and_never_resent_by_itself():
    m = ExceptionManager(ON)
    acts = m.on_failure(10.0, IDLE, 't1', loaded=True, retry=False)
    assert [(a.action, a.detail) for a in acts if a.event == FAILURE] == [(HOLD, 'needs_staff')]
    out = _held_run(m, 11.0, 400.0)
    assert [a for a in out if a.action == RESEND] == []
    assert [a.t for a in out if a.event == STAFF_CALL] == [70.0]
    [ack, resend, end] = m.staff_ack(400.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='t1', **HELD))
    assert ack.event == STAFF_ACK
    assert (resend.event, resend.action, resend.detail) == (HOLD_CLEARED, RESEND, 'staff_ack')
    assert (end.event, end.detail) == (EPISODE_END, 'resent')


def test_staff_ack_on_a_robot_that_holds_nothing_resends_nothing():
    m = ExceptionManager(ON)
    acts = m.staff_ack(5.0, RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='t1'))
    assert [a.action for a in acts] == ['none'] and acts[0].event == STAFF_ACK


def test_held_robot_moved_more_than_a_metre_is_resent_at_once():
    m = ExceptionManager(ON)
    m.on_failure(10.0, IDLE, 't1', loaded=True, retry=False)
    out = _held_run(m, 30.0, 30.0, xy=(1.2, 0.0))                       # 직원이 밀어 옮김
    assert [(a.action, a.detail) for a in out if a.action == RESEND] == [(RESEND, 'advanced')]
    assert [a for a in _held_run(m, 31.0, 31.0, xy=(1.2, 0.0)) if a.action == RESEND] == []


def test_retry_gap_starts_over_after_the_robot_gets_through():
    m = ExceptionManager(ON)
    m.on_failure(0.0, IDLE, 't1', loaded=True)
    _held_run(m, 1.0, 10.0)                                              # 10 s에 다시
    m.on_failure(12.0, IDLE, 't1', loaded=True)                          # 또 실패: 20 s
    _held_run(m, 13.0, 32.0)
    run(m, 33.0, 33.0, xy=(3.0, 0.0), loaded=True)                       # 이번엔 나아갔다: 막힘 풀림
    run(m, 34.0, 40.0, xy=(3.0, 0.0), loaded=True)
    acts = m.on_failure(41.0, RobotSnapshot(robot_id='amr_01', xy=(3.0, 0.0), task_id=''), 't1', loaded=True)
    assert [a.detail for a in acts if a.event == FAILURE] == ['retry_in_10s']


def test_adopting_a_ledger_hold_without_a_failure_report_retries():
    m = ExceptionManager(ON)
    assert not m.has_hold('amr_01')
    m.on_failure(5.0, IDLE, 't1', loaded=True)
    assert m.has_hold('amr_01')
    assert [a.detail for a in _held_run(m, 6.0, 15.0) if a.action == RESEND] == ['retry']


def test_bad_retry_config_rejected():
    with pytest.raises(ValueError):
        ExceptionConfig(retry_first_s=0.0)
    with pytest.raises(ValueError):
        ExceptionConfig(retry_first_s=70.0, retry_max_s=60.0)


# ---- 작업 장부: 시계는 작업에 붙는다 (넘기기에도 호출은 작업당 한 번) ----

def robot_snap(rid, xy, **kwargs):
    return RobotSnapshot(robot_id=rid, xy=xy, task_id=kwargs.pop('task_id', 't1'), **kwargs)


def test_requeued_task_blocked_again_by_the_next_robot_calls_staff_once_at_sixty_seconds_in_total():
    # 빈 로봇이 같은 손님 앞에서 막힌다 → 20 s 넘기기 → 다음 로봇이 받아 같은 자리에서 또 막힌다 → 또 넘기기 ...
    # 로봇마다 시계가 0부터면 호출이 영영 안 나간다. 작업 장부로 막힌 시간이 쌓여 합 60 s에 한 번
    m = ExceptionManager(ON)
    out, now = [], 0.0
    for rid in ('amr_01', 'amr_02', 'amr_03', 'amr_04'):
        for _ in range(23):                                              # 0~2 s 멈춤 → 3 s 시작 → 20 s 넘기기
            out += m.update(now, [robot_snap(rid, (0.0, 0.0), stop_reason='WAIT_GUEST')])
            now += 1.0
        out += m.update(now, [robot_snap(rid, (0.0, 0.0), task_id='t9')])   # 다른 일을 받아 떠남 (new_task)
        out += m.update(now + 1.0, [robot_snap(rid, (5.0, 0.0), task_id='t9')])
        now += 10.0                                                      # 다음 로봇이 오는 동안
    decides = [a for a in out if a.event == DECIDE]
    calls = [a for a in out if a.event == STAFF_CALL]
    assert len(decides) == 4 and all(a.action == REQUEUE for a in decides)
    assert len(calls) == 1 and calls[0].robot_id == 'amr_03'             # 22 + 22 + 16 = 60 s
    assert calls[0].numbers['blocked_s'] == pytest.approx(60.0)


def test_task_done_clears_its_ledger():
    m = ExceptionManager(ON)
    run(m, 0.0, 22.0, stop_reason='WAIT_GUEST')
    run(m, 23.0, 23.0, task_id='t9')
    assert m.blocked_s('t1') > 0
    m.task_done('t1')
    assert m.blocked_s('t1') == 0.0


def test_robot_with_no_task_left_closes_its_episode_after_a_grace():
    # 대기 자리로 돌아가다 거의 닿아 일화가 열린 뒤 복귀가 끝남: 다음 일을 받을 때까지 막힘으로 남기지 않는다 (12/3 140 s)
    m = ExceptionManager(ON)
    run(m, 0.0, 4.0, task_id='return_amr_01_0004', server_task=True)
    assert m.episode('amr_01') is not None
    out = run(m, 5.0, 12.0, task_id='')
    assert [(e, t) for e, _, t in out] == [(EPISODE_END, 10.0)]
    assert m.episode('amr_01') is None


def test_overlapping_episodes_on_one_task_count_once_and_call_staff_once():
    # 12/3 새 눈 검토: 넘기기 뒤 앞 로봇(복귀 중)도 같은 손님에 막혀 에피소드가 열린 채, 받은 로봇도 같은 자리에서 막힘.
    # 두 시계가 따로 60 s를 세면 같은 작업에 호출 두 번. 장부는 겹친 시간을 한 번만 세고 호출도 한 번
    m = ExceptionManager(ON)
    out = []
    for i in range(0, 23):
        out += m.update(float(i), [robot_snap('amr_01', (0.0, 0.0), stop_reason='WAIT_GUEST')])
    assert [a.action for a in out if a.event == DECIDE] == [REQUEUE]
    for i in range(23, 130):
        a = robot_snap('amr_01', (0.0, 0.0), task_id='return_amr_01_0001', server_task=True)
        b = robot_snap('amr_02', (0.3, 0.0), stop_reason='WAIT_GUEST') if i >= 40 else \
            robot_snap('amr_02', (9.0 - 0.2 * i, 0.0))
        out += m.update(float(i), [a, b])
    calls = [x for x in out if x.event == STAFF_CALL]
    assert len(calls) == 1 and calls[0].task_id == 't1' and calls[0].t == 60.0


def test_ledger_cleared_by_task_done_is_not_brought_back_by_a_later_episode_end():
    m = ExceptionManager(ON)
    run(m, 0.0, 10.0)
    m.task_done('t1')
    run(m, 11.0, 20.0, task_id='')                                       # 일 없어짐 → 5 s 뒤 에피소드 닫힘
    assert m.episode('amr_01') is None and m.blocked_s('t1') == 0.0


def test_loaded_task_that_keeps_failing_at_its_station_calls_staff_once_and_backs_off():
    # 12/4: 하역 자리에 닿으면(station) 작업 장부가 지워져 막힌 시간이 쌓이지 않는다. 그 자리에서 빨리 실패를 되풀이하면
    # 호출 없이 10 s마다 다시 내던 고리 → 같은 작업 3번째 실패에 직원 호출 한 번, 간격은 실패 수로 늘림
    m = ExceptionManager(ON)
    at = RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='t1', loaded=True, moving_phase=False,
                       stop_reason='IDLE')
    delays, calls = [], []
    t = 0.0
    for _ in range(5):
        acts = m.on_failure(t, IDLE, 't1', loaded=True)
        delays += [a.detail for a in acts if a.event == FAILURE]
        calls += [(a.t, a.detail) for a in acts if a.event == STAFF_CALL]
        m.update(t + 1.0, [at])                       # 다시 받아 하역 자리에 닿음 → 장부 지워짐
        t += 5.0
    assert delays == ['retry_in_10s', 'retry_in_20s', 'retry_in_40s', 'retry_in_60s', 'retry_in_60s']
    assert calls == [(10.0, 'repeated_failure')]
    m.task_done('t1')
    acts = m.on_failure(100.0, IDLE, 't1', loaded=True)
    assert [a.detail for a in acts if a.event == FAILURE] == ['retry_in_10s']


def test_loaded_retry_that_cannot_be_sent_because_its_robot_is_in_error_still_calls_staff():
    # 12/4 검토: 다시 내기 간격이 되어 붙잡기를 풀었는데 로봇이 MODE_ERROR(구역 후진 한도·위치 잃음)라 못 보낸다.
    # 그동안 로봇은 짐을 든 채 서 있다. 일 없는 로봇으로 보이면 에피소드가 닫혀, 로봇이 안 돌아오면 아무도 모른 채 멈춘다
    from amr_fleet_core.assignment.types import MODE_ERROR
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    m = ExceptionManager(ON)
    _loaded_failure(d)
    xy = (40.0, 40.0)

    def snapshot():
        held = d.held_task('amr_01', waiting=True)              # 노드 _snapshot과 같은 규칙
        return RobotSnapshot(robot_id='amr_01', xy=xy, task_id=held.info.task_id if held else '',
                             moving_phase=False, loaded=held is not None, held=held is not None)

    out = m.on_failure(3.0, snapshot(), 't1', loaded=True)
    now = 3.0
    while now < 200.0:
        now += 1.0
        d.update_robot(robot('amr_01', xy, mode=MODE_ERROR), '', now)
        acts = m.update(now, [snapshot()])
        out += acts
        if any(a.action == RESEND for a in acts):
            assert d.release_hold('amr_01')
        assert d.assign(now)[0] == []                              # MODE_ERROR 동안은 보내지 않는다
    assert [a.detail for a in out if a.event == STAFF_CALL] == ['timeout']
    assert m.episode('amr_01') is not None                         # 에피소드는 닫히지 않았다
    d.update_robot(robot('amr_01', xy), '', 201.0)                 # 로봇이 돌아오면 같은 로봇에 낸다
    assert [(c.robot_id, c.task_id) for c in d.assign(201.0)[0]] == [('amr_01', 't1')]


def _fail_at(m, t, xy, rid='amr_01'):
    acts = m.on_failure(t, RobotSnapshot(robot_id=rid, xy=xy, task_id='', stop_reason='IDLE'), 't1', loaded=True)
    return ([a.detail for a in acts if a.event == FAILURE], [a.detail for a in acts if a.event == STAFF_CALL])


def test_loaded_task_that_moves_a_meter_then_fails_again_and_again_still_calls_staff_once():
    # 12/4 검토 2: 1 m 넘게 나아갔다 또 실패하는 고리. 간격은 매번 처음부터(나아갔다)지만 직원 호출 실패 수는 이어 센다
    m = ExceptionManager(ON)
    gaps, calls = [], []
    for i in range(5):
        g, c = _fail_at(m, 30.0 * i, (2.0 * i, 0.0))
        gaps += g
        calls += c
        # 다시 받아 짐을 든 채 2 m 나아감 (에피소드 'advanced')
        m.update(30.0 * i + 20.0, [robot_snap('amr_01', (2.0 * i + 2.0, 0.0), loaded=True)])
    assert gaps == ['retry_in_10s'] * 5
    assert calls == ['repeated_failure']


def test_failure_count_starts_over_when_another_robot_takes_the_task():
    # 12/4 검토 3: 로봇이 죽어 작업이 다른 로봇에게 가면(dispatcher gone, task_done 없음) 그 로봇은 픽업부터 다시 했다
    m = ExceptionManager(ON)
    _fail_at(m, 0.0, (0.0, 0.0))
    _fail_at(m, 5.0, (0.0, 0.0))
    gaps, calls = _fail_at(m, 50.0, (10.0, 0.0), rid='amr_02')
    assert gaps == ['retry_in_10s'] and calls == []


def test_staff_is_called_once_per_task_whether_by_time_or_by_failures_until_ack():
    # 12/4 검토 4: 60 s 막힘으로 이미 불렀는데, 하역 자리에서 장부가 지워진 뒤 실패 수로 또 부르지 않는다. 직원 확인 뒤엔 새로
    m = ExceptionManager(ON)
    at = RobotSnapshot(robot_id='amr_01', xy=(0.0, 0.0), task_id='t1', loaded=True, moving_phase=False)
    acts = []
    for now in range(0, 70):
        acts += m.update(float(now), [snap()])                    # 이동 단계에서 70 s 막힘 → 시간 호출
    m.update(71.0, [at])                                          # 하역 자리에 닿음 → 장부 지워짐
    for t in (80.0, 85.0, 90.0, 95.0):
        acts += m.on_failure(t, IDLE, 't1', loaded=True)
        m.update(t + 1.0, [at])
    calls = [a.detail for a in acts if a.event == STAFF_CALL]
    assert calls == ['timeout']
    m.staff_ack(100.0, at)                                        # 직원이 짐 든 로봇을 확인
    acts = []
    for t in (110.0, 115.0, 120.0):
        acts += m.on_failure(t, IDLE, 't1', loaded=True)
        m.update(t + 1.0, [at])
    assert [a.detail for a in acts if a.event == STAFF_CALL] == ['repeated_failure']


def test_held_robot_that_cannot_take_its_resend_after_staff_ack_opens_a_new_episode_and_calls():
    # 12/4 검토: 직원 확인(또는 1 m 옮겨짐)으로 에피소드를 닫고 다시 내려는데 로봇이 고장 모드라 못 받는다.
    # 붙잡힌 로봇(held)은 이동 단계가 아니어서 새 에피소드가 안 열리고 호출 없이 영영 서 있었다
    m = ExceptionManager(ON)
    held = robot_snap('amr_01', (0.0, 0.0), loaded=True, held=True, moving_phase=False)
    m.on_failure(0.0, held, 't1', loaded=True)
    m.staff_ack(5.0, held)
    acts = []
    for now in range(6, 80):
        acts += m.update(float(now), [held])
    assert [a.detail for a in acts if a.event == STAFF_CALL] == ['timeout']


def test_another_robot_that_keeps_failing_the_task_can_call_staff_again():
    # 12/4 검토: A가 실패 수로 불렀고 작업이 B에게 갔다(A 격리). B도 같은 자리에서 계속 실패하면 B 몫으로 다시 부른다
    m = ExceptionManager(ON)
    calls = []
    for t in (0.0, 5.0, 10.0):
        calls += _fail_at(m, t, (0.0, 0.0))[1]
    assert calls == ['repeated_failure']
    for t in (50.0, 55.0, 60.0):
        calls += _fail_at(m, t, (0.0, 0.0), rid='amr_02')[1]
    assert len(calls) == 2                                         # B 몫 호출 (작업이 60 s 넘게 막혀 timeout으로 나감)


def test_unloaded_order_is_never_dropped_and_its_third_failure_calls_staff_once():
    # 12/4 §8: 짐 안 실은 주문이 두 번 실패하면 FAILED로 사라졌다 (손님이 주문한 음식이 안 감, 사람이 다시 넣어야 함).
    # 주문은 큐로 계속 돌고, 로봇이 바뀌어도 이어 센 3번째 실패에 직원을 한 번 부른다.
    # 12/5: 3번째 실패부터는 간격(60 s)을 두고 다시 맡긴다 (unloaded_backoff_*, test_ops_recovery) - 4번째 로봇은 그 뒤에
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, failed_retries=1))
    m = ExceptionManager(ON)
    d.add_task(task('t1', (5.0, 0.0)))
    calls = []
    for i, rid in enumerate(['amr_01', 'amr_02', 'amr_03', 'amr_04']):
        t = 10.0 * i if i < 3 else 90.0
        d.update_robot(robot(rid, (4.0, 0.0)), '', t)
        [c] = [c for c in d.assign(t)[0] if c.task_id == 't1']
        assert c.robot_id == rid
        d.on_status('t1', rid, STATE_IN_PROGRESS, now=t + 1.0, phase='move_to_pickup')
        d.on_status('t1', rid, STATE_FAILED, now=t + 2.0, phase='move_to_pickup')
        assert d.tasks['t1'].state == STATE_PENDING                # 주문은 사라지지 않는다
        acts = m.on_failure(t + 2.0, robot_snap(rid, (4.0, 0.0), task_id=''), 't1', loaded=False)
        calls += [a.detail for a in acts if a.event == STAFF_CALL]
        d.update_robot(robot(rid, (40.0, 40.0)), '', t + 3.0)     # 실패한 로봇은 멀리 (대기 자리로)
    assert calls == ['repeated_failure']



# ---- 고장 모드 로봇 (MODE_ERROR) 직원 호출 (12/4 시연 판 5호 Nav2 굳음) ----
# 고장 로봇은 관제가 일을 안 줘 막힘 에피소드가 안 열린다: 최근 300 s 안 고장 시간이 75 s면 한 번 부른다

def calls(out):
    return [t for e, a, t in out if e == STAFF_CALL and a == CALL]


def test_robot_staying_in_fault_mode_calls_staff_once_and_touches_no_task():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 400.0, task_id='', fault=True)
    assert calls(out) == [75.0]
    assert kinds(out) == [(STAFF_CALL, CALL)]          # 에피소드·판단·넘기기 없음 (작업을 건드리지 않는다)
    assert m.staff_calls == 1


def test_one_self_releasing_fault_of_sixty_seconds_does_not_call():
    # 구역 후진 실패 자동 해제·Nav2 응답 없음 붙잡기 (각 60 s) 한 번은 스스로 풀린다
    m = ExceptionManager(ON)
    out = run(m, 0.0, 60.0, task_id='', fault=True)
    out += run(m, 61.0, 400.0, task_id='', fault=False)
    assert calls(out) == []


def test_repeating_fault_cycles_add_up_in_the_window_and_call_once():
    # 굳은 Nav2: 60 s 고장 → 다시 시도(일 들고 20 s) → 또 60 s 고장 … 같은 자리에서 되풀이돼도 호출은 한 번
    m = ExceptionManager(ON)
    out, t = [], 0.0
    for _ in range(6):
        out += run(m, t, t + 59.0, task_id='', fault=True)
        out += run(m, t + 60.0, t + 79.0, task_id='t1', moving_phase=False)
        t += 80.0
    assert calls(out) == [96.0]                        # 첫 구간 59 s(0~59 표본) + (96 - 80) = 75
    assert m.staff_calls == 1


def test_robot_fault_after_its_stuck_call_at_the_same_spot_is_the_same_incident():
    # 실제 순서: 일을 든 채 굳어 60 s에 막힘 호출 → 실패로 일이 없어짐 → 고장 (amr_bt는 일이 없을 때만 MODE_ERROR)
    m = ExceptionManager(ON)
    out = run(m, 0.0, 70.0, task_id='t1')
    out += run(m, 71.0, 300.0, task_id='', fault=True)
    assert calls(out) == [60.0]


def test_fault_called_again_only_after_staff_ack_or_a_new_spot():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 100.0, task_id='', fault=True)
    m.staff_ack(101.0, snap(task_id='', fault=True))   # 직원이 봤다: 새로 센다
    out += run(m, 102.0, 200.0, task_id='', fault=True)
    assert calls(out) == [75.0, 177.0]


def test_disconnection_gap_is_not_counted_as_fault_time():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 40.0, task_id='', fault=True)
    out += run(m, 640.0, 660.0, task_id='', fault=True)  # 10분 끊겼다 돌아옴: 끊긴 시간은 안 셈 (창 밖 고장도 버림)
    assert calls(out) == []
    assert m.fault_s('amr_01', 660.0) == pytest.approx(20.0)


def test_fault_call_can_be_turned_off_and_window_must_cover_the_threshold():
    m = ExceptionManager(ExceptionConfig(enabled=True, fault_call_s=0.0))
    assert calls(run(m, 0.0, 400.0, task_id='', fault=True)) == []
    with pytest.raises(ValueError):
        ExceptionConfig(fault_call_s=100.0, fault_window_s=50.0)


def test_robot_that_moved_away_and_froze_again_at_the_old_spot_is_a_new_incident():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 100.0, task_id='', fault=True)             # 75 s 호출 (직원 확인 없이 풀림)
    out += run(m, 101.0, 110.0, xy=(5.0, 0.0), task_id='t1')      # 일을 하러 멀리 갔다
    out += run(m, 111.0, 250.0, task_id='', fault=True)           # 같은 자리로 돌아와 또 굳음
    assert calls(out) == [75.0, 186.0]


def test_stuck_call_after_a_fault_call_at_the_same_spot_is_the_same_incident():
    # 굳은 Nav2: 고장 75 s 호출 → 같은 자리에서 다시 시도한 일을 든 채 또 섬 → 막힘 60 s 시계로 또 부르지 않는다
    m = ExceptionManager(ON)
    out = run(m, 0.0, 80.0, task_id='', fault=True)
    out += run(m, 81.0, 300.0, task_id='t1', loaded=True)
    assert calls(out) == [75.0]


def test_repeated_failure_call_after_a_fault_call_at_the_same_spot_is_the_same_incident():
    m = ExceptionManager(ON)
    out = run(m, 0.0, 80.0, task_id='', fault=True)
    for i in range(4):
        out += [(a.event, a.action, a.t) for a in m.on_failure(90.0 + i, snap(task_id='t1'), 't1', loaded=False)]
    assert calls(out) == [75.0]


def test_jumping_position_during_a_fault_still_calls_once():
    # 위치 잃음: 고장 중 추정 위치가 1 m 넘게 튀어도 같은 사건으로 센다
    m = ExceptionManager(ON)
    out = []
    for t in range(0, 300):
        out += [(a.event, a.action, a.t) for a in m.update(float(t), [snap(xy=(2.0 * (t % 2), 0.0), task_id='', fault=True)])]
    assert calls(out) == [75.0]


def test_short_disconnection_inside_the_window_is_not_counted():
    m = ExceptionManager(ON)
    run(m, 0.0, 40.0, task_id='', fault=True)
    run(m, 60.0, 70.0, task_id='', fault=True)          # 20 s 끊겼다 돌아옴
    assert m.fault_s('amr_01', 70.0) == pytest.approx(50.0)


# ---- 사람 신호 기다림 (amr_bt handoff_confirm): 로봇이 싣기·내리기에서 오래 못 받으면 직원 호출 한 번 ----

def test_handoff_timeout_calls_staff_once_per_task_and_phase_without_an_episode():
    m = ExceptionManager(ON)
    at_table = snap(xy=(3.0, 3.0), task_id='kiosk_t05_x_stall_1', moving_phase=False, loaded=True)
    out = m.on_handoff_timeout(100.0, at_table, 'kiosk_t05_x_stall_1', 'unloading', 60.0)
    assert [(a.event, a.action, a.detail) for a in out] == [(STAFF_CALL, CALL, 'handoff_timeout_unloading')]
    assert out[0].numbers['elapsed_s'] == 60.0 and m.staff_calls == 1
    assert m.on_handoff_timeout(110.0, at_table, 'kiosk_t05_x_stall_1', 'unloading', 70.0) == []
    # 서 있는 게 정상인 단계라 막힘 에피소드를 열지 않는다 (60 s 막힘 호출이 겹쳐 두 번 부르지 않는다)
    assert run(m, 101.0, 200.0, xy=(3.0, 3.0), task_id='kiosk_t05_x_stall_1', moving_phase=False, loaded=True) == []
    assert m.staff_calls == 1


def test_handoff_timeout_does_nothing_when_exception_manager_is_off():
    m = ExceptionManager(ExceptionConfig())
    assert m.on_handoff_timeout(100.0, snap(moving_phase=False), 't1', 'loading', 60.0) == []
    assert m.staff_calls == 0


def test_handoff_call_at_pickup_and_dropoff_are_separate_and_reset_when_the_task_ends():
    m = ExceptionManager(ON)
    assert len(m.on_handoff_timeout(10.0, snap(xy=(0.0, 0.0), moving_phase=False), 't1', 'loading', 60.0)) == 1
    # 테이블(10 m 떨어짐)에서 또 못 받음: 다른 기다림이라 또 부른다
    assert len(m.on_handoff_timeout(90.0, snap(xy=(10.0, 0.0), moving_phase=False), 't1', 'unloading', 60.0)) == 1
    m.task_done('t1')
    m.staff_ack(95.0, snap(xy=(10.0, 0.0), moving_phase=False))
    assert len(m.on_handoff_timeout(200.0, snap(xy=(10.0, 0.0), moving_phase=False), 't1', 'unloading', 60.0)) == 1
    assert m.staff_calls == 3


def test_handoff_call_is_not_swallowed_by_an_earlier_stuck_call_at_the_same_spot():
    m = ExceptionManager(ON)
    # 테이블 바로 앞에서 막혀 60 s 직원 호출 (직원 확인 없음)
    run(m, 0.0, 70.0, xy=(3.0, 3.0), task_id='t1')
    assert m.staff_calls == 1
    # 같은 자리에서 내리기 신호를 못 받음: 다른 일이라 또 부른다 (직원이 '음식을 기다린다'를 알게)
    out = m.on_handoff_timeout(140.0, snap(xy=(3.0, 3.0), moving_phase=False), 't1', 'unloading', 60.0)
    assert [a.detail for a in out] == ['handoff_timeout_unloading'] and m.staff_calls == 2
    assert m.handoff_called('t1', 'unloading') and not m.handoff_called('t1', 'loading')
