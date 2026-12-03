"""관제 예외 관리 (exception_manager.py) 에피소드 시계. rclpy 없이 돈다."""

import json

import pytest
from amr_fleet_manager.exception_manager import (CALL, DECIDE, EPISODE_END, EPISODE_START, FAILURE, HOLD,
                                                 LEAVE_TO_TRAFFIC, REQUEUE, STAFF_CALL, WAIT, ExceptionConfig,
                                                 ExceptionManager, RobotSnapshot)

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
