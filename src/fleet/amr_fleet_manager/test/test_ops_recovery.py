"""4시간 운용 복구 고리 (12/5 식당 운용 설계, #409 리뷰): 사람 손 없이 끝까지 가도록 이미 있는 장치를 잇는다.

1. 못 가는 주문: 되풀이 실패하면 간격을 두고 다시 맡긴다 (로봇을 하나씩 빼던 고리)
2. 로봇 프로그램만 다시 떴다: 짐 실은 배송은 그 로봇에게 '이미 실음'으로 다시 낸다 (음식 두 번 막기)
3. 짐 실은 로봇이 사라짐·고장에서 못 돌아옴: 큐로 되돌리고 직원을 부른다 (음식 회수·새로 조리)
"""

from dataclasses import replace

from amr_fleet_core.assignment import RobotInfo, TaskInfo
from amr_fleet_core.charging import Station

from amr_fleet_manager.dispatcher import STATE_FAILED, STATE_IN_PROGRESS, STATE_PENDING, Dispatcher, DispatcherConfig
from amr_fleet_manager.exception_manager import CALL, STAFF_CALL, ExceptionConfig, ExceptionManager, RobotSnapshot

WAITS = (Station('wait_1', (20.0, 1.0)), Station('wait_2', (20.0, 3.0)), Station('wait_3', (20.0, 5.0)))
ERROR = 3  # RobotState.MODE_ERROR


def task(task_id, xy=(0.0, 0.0)):
    return TaskInfo(task_id=task_id, task_type=0, dropoff_xy=(50.0, 50.0), pickup_xy=xy, priority=0, created=0.0)


def robot(robot_id, xy=(0.0, 0.0), mode=0):
    return RobotInfo(robot_id=robot_id, xy=xy, battery_percent=100.0, mode=mode)


def _fail_unloaded(d, rid, now):
    """rid가 t1을 받아 픽업 전에 실패한다."""
    [c] = [c for c in d.assign(now)[0] if c.task_id == 't1']
    assert c.robot_id == rid
    d.on_ack(rid, c.assignment_id, True, now=now)
    d.on_status('t1', rid, STATE_IN_PROGRESS, now=now, phase='move_to_pickup')
    d.on_status('t1', rid, STATE_FAILED, now=now, phase='move_to_pickup')


# ---- 1. 못 가는 주문 ----

def test_unreachable_order_backs_off_after_the_third_failure_instead_of_cycling_robots():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    rids = ['amr_01', 'amr_02', 'amr_03', 'amr_04']
    for i, rid in enumerate(rids):
        d.update_robot(robot(rid, (4.0 - i, 0.0)), '', 0.0)     # amr_01이 픽업(5, 0)에 가장 가깝다
    d.add_task(task('t1', (5.0, 0.0)))
    now = 0.0
    for rid in rids[:3]:
        _fail_unloaded(d, rid, now)
        now += 1.0
    t1 = d.tasks['t1']
    assert (t1.state, t1.failures) == (STATE_PENDING, 3)
    # 세 번째 실패 뒤 60 s 동안 네 번째 로봇에게 주지 않는다 (주문은 버리지 않는다)
    assert t1.not_before == 2.0 + 60.0
    assert all(c.task_id != 't1' for c in d.assign(30.0)[0])
    assert not d.backoff_due(30.0)
    assert d.backoff_due(62.0)                                   # 노드가 tick에서 보고 배정을 부른다
    assert not d.backoff_due(63.0)                               # 한 번만
    d.update_robot(robot('amr_04', (1.0, 0.0)), '', 62.0)
    assert [c.robot_id for c in d.assign(62.0)[0] if c.task_id == 't1'] == ['amr_04']


def test_backoff_doubles_up_to_the_cap_and_the_order_is_never_dropped():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    d.add_task(task('t1', (5.0, 0.0)))
    now = 0.0
    delays = []
    for k in range(6):
        rid = f'amr_{k + 1:02d}'
        d.update_robot(robot(rid, (float(k), 0.0)), '', now)
        _fail_unloaded(d, rid, now)
        t1 = d.tasks['t1']
        delays.append(t1.not_before - now if t1.not_before else 0.0)
        now = max(now, t1.not_before) + 1.0
    assert delays == [0.0, 0.0, 60.0, 120.0, 240.0, 300.0]
    assert d.tasks['t1'].state == STATE_PENDING


def test_staff_ack_by_task_id_clears_the_backoff():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    d.add_task(task('t1', (5.0, 0.0)))
    for k in range(3):
        rid = f'amr_{k + 1:02d}'
        d.update_robot(robot(rid, (float(k), 0.0)), '', 0.0)
        _fail_unloaded(d, rid, 0.0)
    assert d.tasks['t1'].not_before > 0
    assert d.clear_backoff('t1') and not d.clear_backoff('t1')
    d.update_robot(robot('amr_04', (3.0, 0.0)), '', 1.0)
    assert [c.robot_id for c in d.assign(1.0)[0] if c.task_id == 't1'] == ['amr_04']


def test_staff_ack_by_robot_name_clears_the_backoff_of_the_order_it_last_failed():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS))
    d.add_task(task('t1', (5.0, 0.0)))
    for k in range(3):
        rid = f'amr_{k + 1:02d}'
        d.update_robot(robot(rid, (float(k), 0.0)), '', 0.0)
        _fail_unloaded(d, rid, 0.0)
    assert d.clear_backoff_of_robot('amr_01') == []
    assert d.clear_backoff_of_robot('amr_03') == ['t1']
    assert d.tasks['t1'].not_before == 0.0


def test_backoff_is_off_when_the_exception_manager_is_off():
    d = Dispatcher(DispatcherConfig(failed_retries=5))
    d.add_task(task('t1', (5.0, 0.0)))
    for k in range(4):
        rid = f'amr_{k + 1:02d}'
        d.update_robot(robot(rid, (float(k), 0.0)), '', 0.0)
        _fail_unloaded(d, rid, 0.0)
    assert d.tasks['t1'].not_before == 0.0


# ---- 2. 로봇 프로그램(amr_bt) 재시작 ----

def _loaded_then_restart(d, restart_at=3.0, phases=('move_to_pickup', 'docking', 'loading', 'move_to_dropoff')):
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02', (1.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    assert c.robot_id == 'amr_01'
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    for p in phases:
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=1), 't1', 2.0)
    # BT가 죽었다 다시 떴다: 상태는 끊김 없이 오지만 작업 없음
    t = restart_at
    while t <= restart_at + 16.0:
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', t)
        d.update_robot(robot('amr_02', (1.0, 0.0)), '', t)
        t += 1.0
    return t - 1.0


def test_restarted_robot_program_gets_its_loaded_delivery_back_marked_loaded():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, orphan_timeout_s=15.0))
    now = _loaded_then_restart(d)
    assert d.reclaim_orphans(now) == [('t1', 'amr_01')]
    t1 = d.tasks['t1']
    assert (t1.loaded, t1.retry_robot) == (True, 'amr_01')
    [c] = d.assign(now)[0]
    # 다른 로봇(픽업 옆 amr_02)이 아니라 음식을 든 그 로봇에게, '이미 실음'으로
    assert (c.robot_id, c.task_id) == ('amr_01', 't1')
    assert d.assignment_loaded('t1', 'amr_01')
    assert not d.assignment_loaded('t1', 'amr_02')
    assert d.take_lost_cargo() == []


def test_restart_while_still_loading_keeps_the_robot_but_does_not_claim_loaded():
    # 12/5 새 눈 검토(셋 다): 사람 신호를 기다리는 싣기(handoff_confirm) 중에 BT가 죽으면 아직 빈 쟁반이다.
    # 서버가 '이미 실음'을 보내면 빈 채 테이블로 가서 완료로 센다. 같은 로봇에게 싣기부터 다시 시킨다 (매장 앞에 있다)
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, orphan_timeout_s=15.0))
    now = _loaded_then_restart(d, phases=('move_to_pickup', 'docking', 'loading'))
    assert d.reclaim_orphans(now) == [('t1', 'amr_01')]
    t1 = d.tasks['t1']
    assert t1.retry_robot == 'amr_01'          # 다른 로봇에게 안 간다 (음식 두 번 막기)
    assert not t1.departed
    assert not d.assignment_loaded('t1', 'amr_01')


def test_failure_before_departure_is_not_sent_as_loaded():
    # 예외 관리를 끈 같은 로봇 재시도도: 서버 장부는 loading부터 '실음'이지만 메시지는 떠난 뒤에만 켠다
    d = Dispatcher(DispatcherConfig(retry_loaded_on_same_robot=True))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='loading')
    assert d.tasks['t1'].loaded and not d.tasks['t1'].departed
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=2.0, phase='move_to_dropoff')
    assert d.tasks['t1'].departed


def test_orphan_keeps_old_behavior_when_the_exception_manager_is_off():
    d = Dispatcher(DispatcherConfig(wait_stations=WAITS, orphan_timeout_s=15.0))
    now = _loaded_then_restart(d)
    assert d.reclaim_orphans(now) == [('t1', 'amr_01')]
    assert (d.tasks['t1'].loaded, d.tasks['t1'].retry_robot) == (False, '')


def test_robot_program_that_keeps_dying_loses_the_food_after_two_restarts():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, orphan_timeout_s=15.0))
    now = _loaded_then_restart(d)
    for k in range(3):
        assert d.reclaim_orphans(now) == [('t1', 'amr_01')]
        if k < 2:
            [c] = d.assign(now)[0]
            assert (c.robot_id, d.assignment_loaded('t1', 'amr_01')) == ('amr_01', True)
            d.on_ack('amr_01', c.assignment_id, True, now=now)
            for t in range(int(now) + 1, int(now) + 18):        # 또 죽었다
                d.update_robot(robot('amr_01', (30.0, 30.0)), '', float(t))
                d.update_robot(robot('amr_02', (1.0, 0.0)), '', float(t))
            now = float(int(now) + 17)
    d.assign(now)                                               # 포기는 _assign_loaded_retries 한 곳에서
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'restarts')]
    assert not d.assignment_loaded('t1', 'amr_01')


def test_unloaded_orphan_still_goes_back_to_the_queue_for_anyone():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, orphan_timeout_s=15.0))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='move_to_pickup')
    for t in range(2, 20):
        d.update_robot(robot('amr_01'), '', float(t))
    assert d.reclaim_orphans(19.0) == [('t1', 'amr_01')]
    assert (d.tasks['t1'].loaded, d.tasks['t1'].retry_robot) == (False, '')
    assert not d.assignment_loaded('t1', 'amr_01')


# ---- 3. 잃은 짐 ----

def _vanished_with_food(task_type=0):
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, reclaim_timeout_s=5.0))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(replace(task('t1'), task_type=task_type))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    for p in ('move_to_pickup', 'loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=1), 't1', 2.0)
    assert d.reclaim_lost(8.0) == [('t1', 'amr_01')]
    return d


def test_vanished_robot_keeps_its_food_bound_instead_of_another_robot_remaking_it():
    # 12/5 새 눈 검토: 끊기자마자 큐로 보내면 잠깐 끊겼다 돌아온 로봇과 새로 실은 로봇 위에 같은 음식이 있었다
    d = _vanished_with_food()
    assert d.tasks['t1'].retry_robot == 'amr_01'
    d.update_robot(robot('amr_02'), '', 8.0)
    assert d.assign(8.0)[0] == []                                 # 다른 로봇에게 안 간다
    assert d.take_lost_cargo() == []


def test_robot_back_from_a_short_blackout_carries_on_with_no_staff_call():
    d = _vanished_with_food()
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=1), 't1', 15.0)   # 돌아와 그 작업을 계속 보고
    assert d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=15.0, phase='move_to_dropoff')
    assert d.tasks['t1'].assignee == 'amr_01'
    d.update_robot(robot('amr_02'), '', 50.0)
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=1), 't1', 50.0)
    assert d.assign(50.0)[0] == []
    assert d.take_lost_cargo() == []


def test_robot_whose_program_restarted_after_a_blackout_gets_the_food_back_as_loaded():
    d = _vanished_with_food()
    d.update_robot(robot('amr_01', (30.0, 30.0)), '', 15.0)       # BT가 다시 떠 작업을 잊었다
    [c] = d.assign(15.0)[0]
    assert c.robot_id == 'amr_01' and d.assignment_loaded('t1', 'amr_01')


def test_robot_that_never_comes_back_loses_the_food_once_and_the_order_is_remade_by_another():
    d = _vanished_with_food()
    d.update_robot(robot('amr_02'), '', 38.0)
    [again] = d.assign(38.0)[0]                                   # 5 + 30 s 지나 포기: 직원 1번 + 다른 로봇이 새로
    assert (again.robot_id, again.task_id) == ('amr_02', 't1')
    assert not d.assignment_loaded('t1', 'amr_02')
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'lost')]
    assert d.take_lost_cargo() == []


def test_given_up_robot_never_gets_that_order_again_nor_takes_it_back():
    d = _vanished_with_food()
    d.update_robot(robot('amr_02', (50.0, 50.0)), '', 38.0)
    [again] = d.assign(38.0)[0]
    d.on_ack('amr_02', again.assignment_id, False, now=38.5)       # 거절 → 큐로
    d.update_robot(robot('amr_01'), '', 39.0)                      # 옛 로봇이 픽업 옆에 돌아옴 (옛 음식을 든 채일 수 있다)
    d.update_robot(robot('amr_02', (50.0, 50.0)), '', 39.0)
    [c] = d.assign(39.0)[0]
    assert c.robot_id == 'amr_02'
    # 옛 로봇이 옛 작업을 보고해도 주인으로 되돌리지 않는다 (직원이 그 음식을 치우러 갔다)
    d.update_robot(robot('amr_01'), 't1', 40.0)
    assert not d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, start=1.0, now=40.0, phase='move_to_dropoff')
    assert d.tasks['t1'].assignee == 'amr_02'


def test_robot_back_with_the_order_before_anyone_took_it_resumes_and_is_not_excluded():
    # 포기 뒤라도 아직 아무도 안 맡았으면 돌아온 그 로봇이 잇는다 (음식 두 번 막기, 새 눈 검토 2번)
    d = _vanished_with_food()
    d.assign(38.0)                                                # 포기 (다른 살아 있는 로봇 없음)
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'lost')]
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=1), 't1', 40.0)
    d.assign(40.0)
    assert d.tasks['t1'].assignee == 'amr_01' and 'amr_01' not in d.tasks['t1'].lost_robots


def test_completion_from_the_given_up_robot_is_accepted():
    d = _vanished_with_food()
    d.update_robot(robot('amr_02', (50.0, 50.0)), '', 38.0)
    [again] = d.assign(38.0)[0]
    d.on_ack('amr_02', again.assignment_id, True, now=38.5)
    d.update_robot(robot('amr_01', (30.0, 30.0)), 't1', 60.0)
    assert d.on_status('t1', 'amr_01', 2, start=1.0, now=60.0, phase='unloading')   # COMPLETED
    assert d.tasks['t1'].state == 2


def test_robot_whose_food_was_given_up_gets_no_new_order_until_staff_clears_it():
    # 새 눈 검토 3번: 옛 음식을 든 채 다음 픽업에서 또 싣지 않게
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_error_give_up_s=10.0))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    for p in ('loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0)
    for k in range(3, 20):
        d.update_robot(robot('amr_01', mode=3), '', float(k))     # 고장 모드
        d.assign(float(k))
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'fault')]
    d.add_task(task('t2', (2.0, 0.0)))
    d.update_robot(robot('amr_01'), '', 20.0)
    cmds = [x for x in d.assign(20.0)[0] if x.task_id == 't2']
    assert cmds == []
    assert d.clear_cargo_of_robot('amr_01')
    assert [x.robot_id for x in d.assign(21.0)[0] if x.task_id == 't2'] == ['amr_01']


def test_give_up_keeps_old_behavior_when_the_exception_manager_is_off():
    # 새 눈 검토 1번: 끈 현장은 회수도 큐로, 그 로봇을 빼지도 않는다 (예전과 같다)
    d = Dispatcher(DispatcherConfig(reclaim_timeout_s=5.0))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(replace(task('t1'), task_type=3))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    for p in ('loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0)
    assert d.tasks['t1'].retry_robot == 'amr_01'
    d.update_robot(robot('amr_02', (9.0, 9.0)), '', 9.0)
    d.assign(9.0)                                                 # amr_01 끊김 → 포기
    t1 = d.tasks['t1']
    assert t1.state != STATE_FAILED and not t1.lost_robots
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'lost')]


def test_lost_empty_dishes_close_the_collect_order_instead_of_sending_another_robot():
    d = _vanished_with_food(task_type=3)
    d.update_robot(robot('amr_02'), '', 38.0)
    assert d.assign(38.0)[0] == []
    assert d.tasks['t1'].state == STATE_FAILED
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'lost')]


def test_unloaded_vanished_robot_is_not_lost_cargo():
    d = Dispatcher(DispatcherConfig(exception_manager=True, reclaim_timeout_s=5.0))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='move_to_pickup')
    d.update_robot(robot('amr_01', mode=1), 't1', 2.0)
    assert d.reclaim_lost(8.0) == [('t1', 'amr_01')]
    assert d.take_lost_cargo() == []


def _held_on_faulted_robot(give_up_s):
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_error_give_up_s=give_up_s))
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    for p in ('move_to_pickup', 'loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=1), 't1', 2.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=3.0, phase='move_to_dropoff')
    assert d.release_hold('amr_01')                              # 예외 관리가 다시 내기 간격에 풀었다
    return d


def test_loaded_delivery_on_a_robot_stuck_in_fault_is_given_up_after_the_limit():
    d = _held_on_faulted_robot(600.0)
    now = 3.0
    while now < 603.0:                                           # 3 s부터 고장 600 s가 쌓이는 603 s 전까지
        d.update_robot(robot('amr_01', (30.0, 30.0), mode=ERROR), '', now)
        d.update_robot(robot('amr_02', (1.0, 0.0)), '', now)
        assert d.assign(now)[0] == []                            # 고장 동안은 기다린다 (다른 로봇에게도 안 감)
        now += 1.0
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=ERROR), '', 603.0)
    d.update_robot(robot('amr_02', (1.0, 0.0)), '', 603.0)
    [c] = d.assign(603.0)[0]
    assert (c.robot_id, c.task_id) == ('amr_02', 't1')
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'fault')]


def test_fault_that_clears_in_time_keeps_the_food_on_its_robot():
    d = _held_on_faulted_robot(600.0)
    for now in range(3, 100):
        d.update_robot(robot('amr_01', (30.0, 30.0), mode=ERROR), '', float(now))
        assert d.assign(float(now))[0] == []
    d.update_robot(robot('amr_01', (30.0, 30.0)), '', 100.0)      # Nav2가 다시 떴다
    [c] = d.assign(100.0)[0]
    assert (c.robot_id, c.task_id) == ('amr_01', 't1')
    assert d.take_lost_cargo() == []


def test_fault_time_adds_up_across_the_idle_gaps_between_hangs():
    # 굳음 감시는 60→300 s 쉬고 IDLE로 돌아와 다시 받고 또 굳는다: 끊김 없는 600 s는 안 오지만 고장 시간 합은 600 s를 넘는다
    d = _held_on_faulted_robot(600.0)
    now = 3.0
    given = []
    for _ in range(4):
        for _ in range(200):                                     # 200 s 고장
            d.update_robot(robot('amr_01', (30.0, 30.0), mode=ERROR), '', now)
            d.update_robot(robot('amr_02', (1.0, 0.0)), '', now)
            given += d.assign(now)[0]
            now += 1.0
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', now)    # 잠깐 IDLE: 같은 로봇에게 다시 나가고 곧 실패
        for c in d.assign(now)[0]:
            given.append(c)
            if c.robot_id == 'amr_01':
                d.on_status('t1', 'amr_01', STATE_FAILED, now=now + 1.0, phase='move_to_dropoff')
                d.release_hold('amr_01')
        now += 2.0
    assert [c.robot_id for c in given if c.task_id == 't1'][-1] == 'amr_02'
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'fault')]


def test_give_up_is_off_by_default():
    d = _held_on_faulted_robot(0.0)
    d.update_robot(robot('amr_02', (1.0, 0.0)), '', 5000.0)
    d.update_robot(robot('amr_01', (30.0, 30.0), mode=ERROR), '', 5000.0)
    assert d.assign(5000.0)[0] == []
    assert d.take_lost_cargo() == []


def test_lost_cargo_calls_staff_once_per_order():
    m = ExceptionManager(ExceptionConfig(enabled=True))
    s = RobotSnapshot(robot_id='amr_01', xy=(30.0, 30.0))
    [a] = m.on_lost_cargo(10.0, s, 't1', 'lost')
    assert (a.event, a.action, a.detail, m.staff_calls) == (STAFF_CALL, CALL, 'lost_cargo_lost', 1)
    assert m.on_lost_cargo(20.0, s, 't1', 'fault') == []
    assert ExceptionManager(ExceptionConfig()).on_lost_cargo(10.0, s, 't1', 'lost') == []
    # 다른 로봇이 같은 주문의 짐을 또 잃으면 다시 부른다
    assert len(m.on_lost_cargo(30.0, RobotSnapshot(robot_id='amr_02', xy=(0.0, 0.0)), 't1', 'lost')) == 1


def test_lost_cargo_after_a_fault_call_at_the_same_spot_is_one_call():
    m = ExceptionManager(ExceptionConfig(enabled=True))
    s = RobotSnapshot(robot_id='amr_01', xy=(30.0, 30.0), fault=True)
    calls = []
    t = 0.0
    while t <= 80.0:
        calls += [a for a in m.update(t, [s]) if a.event == STAFF_CALL]
        t += 1.0
    assert [a.detail for a in calls] == ['robot_fault']
    assert m.on_lost_cargo(700.0, s, 't1', 'fault') == []
    assert m.staff_calls == 1


# ---- 짐 실은 멀쩡한 로봇의 길 없음 되풀이 (12/5 4시간 새 눈 검토 C-1) ----

def _loaded_no_path_cycles(give_up_s, until, fault_from=None):
    """amr_01이 t1을 싣고 떠난 뒤 길 없음으로 실패하고, 예외 관리가 retry_s 뒤 풀면 다시 받아 5 s 만에 또 실패하기를 되풀이한다.
    로봇은 IDLE(멀쩡) - fault_from 뒤로는 고장 모드. (Dispatcher, 다시 낸 수, 포기한 시각)"""
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_blocked_give_up_s=give_up_s,
                                    loaded_error_give_up_s=600.0))
    d.update_robot(robot('amr_01', (30.0, 30.0)), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    for p in ('move_to_pickup', 'loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0, phase='move_to_dropoff')
    resends, gave_up_at, release_at, fail_at = 0, None, 62.0, None
    now = 2.0
    while now < until:
        now += 1.0
        mode = ERROR if fault_from is not None and now >= fault_from else 0
        d.update_robot(robot('amr_01', (30.0, 30.0), mode=mode), '', now)
        if release_at is not None and now >= release_at:
            d.release_hold('amr_01')                             # 예외 관리 다시 내기 간격(60 s로 굳음)이 끝났다
            release_at = None
        cmds = [x for x in d.assign(now)[0] if x.task_id == 't1']
        lost = d.take_lost_cargo()
        if lost:
            gave_up_at, d.reason = now, lost[0][2]
            break
        if cmds:
            assert cmds[0].robot_id == 'amr_01'
            resends += 1
            d.on_ack('amr_01', cmds[0].assignment_id, True, now=now)
            d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=now, phase='move_to_dropoff')
            fail_at = now + 5.0
        if fail_at is not None and now >= fail_at:
            d.on_status('t1', 'amr_01', STATE_FAILED, now=now, phase='move_to_dropoff')   # NAV_NO_PATH
            fail_at, release_at = None, now + 60.0
    return d, resends, gave_up_at


def test_healthy_robot_failing_no_path_with_food_is_given_up_after_waiting_600s():
    d, resends, gave_up_at = _loaded_no_path_cycles(600.0, 2000.0)
    assert d.reason == 'blocked'
    # 기다린 시간만 센다: 실패마다 60 s 기다림 + 5 s 달림 → 600 s 기다림은 약 열 번째 기다림 끝 (달린 시간만큼 늦다)
    assert gave_up_at is not None and 600.0 <= gave_up_at <= 700.0
    assert 8 <= resends <= 10
    t1 = d.tasks['t1']
    assert t1.retry_robot == '' and not t1.loaded and 'amr_01' in t1.lost_robots
    d.update_robot(robot('amr_02', (1.0, 0.0)), '', gave_up_at + 1.0)
    [c] = [x for x in d.assign(gave_up_at + 1.0)[0] if x.task_id == 't1']
    assert c.robot_id == 'amr_02'                                # 새로 만든 음식은 다른 로봇이 나른다


def test_give_up_reason_is_blocked():
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_blocked_give_up_s=30.0))
    d.update_robot(robot('amr_01', (30.0, 30.0)), '', 0.0)
    d.add_task(task('t1'))
    [c] = d.assign(0.0)[0]
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    for p in ('move_to_pickup', 'loading', 'move_to_dropoff'):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0, phase='move_to_dropoff')
    for k in range(3, 40):
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', float(k))
        d.assign(float(k))                                       # held: 예외 관리가 안 풀어 줌 (직원 기다림)
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'blocked')]


def test_blocked_limit_off_keeps_resending_to_the_same_robot():
    _, resends, gave_up_at = _loaded_no_path_cycles(0.0, 2000.0)
    assert gave_up_at is None and resends >= 25                  # 기본 0 = 예전 그대로 (판 끝까지 같은 로봇)


def test_fault_time_is_not_counted_as_blocked_so_fault_reason_stays_reachable():
    # 고장 모드 동안은 error_s만 센다: 둘이 겹치면 blocked가 늘 먼저라 'fault'가 안 나고 고장 판 판정이 흐려진다
    d, _, gave_up_at = _loaded_no_path_cycles(600.0, 2000.0, fault_from=100.0)
    assert d.reason == 'fault' and 690.0 <= gave_up_at <= 710.0  # 100 s부터 고장 600 s (그 전 기다림 약 60 s는 blocked 쪽)


def _bound_loaded(d, rid, now, xy=(30.0, 30.0)):
    """rid가 t1을 싣고 떠난 뒤 실패해 그 로봇에 묶인다 (held)."""
    d.update_robot(robot(rid, xy), '', now)
    [c] = [x for x in d.assign(now)[0] if x.task_id == 't1']
    assert c.robot_id == rid
    d.on_ack(rid, c.assignment_id, True, now=now)
    for p in ('move_to_pickup', 'loading', 'move_to_dropoff'):
        d.on_status('t1', rid, STATE_IN_PROGRESS, now=now, phase=p)
    d.on_status('t1', rid, STATE_FAILED, now=now, phase='move_to_dropoff')


def test_blocked_wait_is_not_inherited_by_the_next_robot_after_a_reject():
    # 새 눈 검토 1번: A호가 540 s 쌓은 뒤 다시 낸 명령을 거절 → 큐로 → B호가 첫 실패에 바로 포기하던 것
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_blocked_give_up_s=600.0))
    d.add_task(task('t1'))
    _bound_loaded(d, 'amr_01', 0.0)
    for k in range(1, 541):
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', float(k))
        d.assign(float(k))
    assert d.tasks['t1'].bound_s >= 539.0
    d.release_hold('amr_01')
    [c] = [x for x in d.assign(541.0)[0] if x.task_id == 't1']
    d.on_ack('amr_01', c.assignment_id, False, now=541.5)           # 거절 → _release → 큐
    assert d.tasks['t1'].bound_s == 0.0 and d.tasks['t1'].bound_seen is None
    d.update_robot(robot('amr_01', (99.0, 99.0), mode=ERROR), '', 542.0)
    _bound_loaded(d, 'amr_02', 542.0, xy=(1.0, 0.0))
    for k in range(543, 610):
        d.update_robot(robot('amr_02', (1.0, 0.0)), '', float(k))
        d.update_robot(robot('amr_01', (99.0, 99.0), mode=ERROR), '', float(k))
        d.assign(float(k))
    assert d.take_lost_cargo() == []                               # 67 s 묶임으로는 포기 안 함


def test_blocked_wait_restarts_when_the_robot_is_moved_more_than_a_meter():
    # 새 눈 검토 2번: 직원이 밀어 주거나 로봇이 나아가면 다른 자리의 막힘이다
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_blocked_give_up_s=600.0))
    d.add_task(task('t1'))
    _bound_loaded(d, 'amr_01', 0.0)
    for k in range(1, 500):
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', float(k))
        d.assign(float(k))
    for k in range(500, 700):
        d.update_robot(robot('amr_01', (32.0, 30.0)), '', float(k))  # 2 m 옮겨짐
        d.assign(float(k))
    assert d.take_lost_cargo() == [] and 190.0 <= d.tasks['t1'].bound_s <= 200.0


def test_second_blocked_give_up_closes_the_order_instead_of_cooking_again():
    # 새 눈 검토 3번: 목적지가 막히면 로봇마다 600 s 묶이고 음식을 또 만드는 고리 → 두 번째에 닫는다
    d = Dispatcher(DispatcherConfig(exception_manager=True, wait_stations=WAITS, loaded_blocked_give_up_s=30.0,
                                    lost_cargo_clear_s=10_000.0))
    d.add_task(task('t1'))
    _bound_loaded(d, 'amr_01', 0.0)
    for k in range(1, 40):
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', float(k))
        d.assign(float(k))
    assert d.take_lost_cargo() == [('t1', 'amr_01', 'blocked')] and d.tasks['t1'].state == STATE_PENDING
    _bound_loaded(d, 'amr_02', 40.0, xy=(1.0, 0.0))
    for k in range(41, 80):
        d.update_robot(robot('amr_02', (1.0, 0.0)), '', float(k))
        d.update_robot(robot('amr_01', (30.0, 30.0)), '', float(k))
        d.assign(float(k))
    assert d.take_lost_cargo() == [('t1', 'amr_02', 'blocked')] and d.tasks['t1'].state == STATE_FAILED
