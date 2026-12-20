"""Dispatcher 장부·재전송 로직. rclpy 없이 돈다."""

import csv
from dataclasses import replace
from pathlib import Path

import pytest
from amr_fleet_core.assignment import RobotInfo, TaskInfo
from amr_fleet_core.charging import ChargeConfig, Station
from amr_fleet_core.energy import EnergyModel

from amr_fleet_manager.dispatcher import (ERROR_CANCELED, ERROR_TASK_TAKEN, STATE_COMPLETED, STATE_FAILED,
                                          STATE_IN_PROGRESS, STATE_PENDING, TYPE_CHARGE, TYPE_RETURN, Dispatcher,
                                          DispatcherConfig)
from amr_fleet_manager.records import (ASSIGNMENTS_HEADER, AssignmentLog, append_fault_event, load_zones,
                                       next_epoch)

IDLE, BUSY = 0, 1


def task(task_id, xy=(0.0, 0.0), priority=0, created=0.0):
    return TaskInfo(task_id=task_id, task_type=0, dropoff_xy=(50.0, 50.0), pickup_xy=xy,
                    priority=priority, created=created)


def robot(robot_id, xy=(0.0, 0.0), mode=IDLE, battery=100.0):
    return RobotInfo(robot_id=robot_id, xy=xy, battery_percent=battery, mode=mode)


def make(**kwargs):
    return Dispatcher(DispatcherConfig(**kwargs))


def test_unknown_algorithm_rejected():
    with pytest.raises(ValueError):
        make(algorithm='random')


def test_unknown_cost_fn_rejected():
    with pytest.raises(ValueError):
        make(cost_fn='random')
    with pytest.raises(ValueError):
        make(cost_fn='congestion', congestion_weight=-1.0)


def _crowded_choice(at=0.0, **kwargs):
    # 시연 1-1: 가까운 amr_01(5 m)은 손님이 몰린 구역(x 2~4)을 지나야 하고, amr_02(6 m)는 안 지난다.
    # 혼잡도는 0 s에 받고, at 초에 할당한다
    d = make(**kwargs)
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', at)
    d.update_robot(robot('amr_02', (5.0, 6.0)), '', at)
    d.set_congestion([((2.0, 4.0, -1.0, 1.0), 1.0)], 0.0)
    d.add_task(task('t1', (5.0, 0.0)))
    commands, rows = d.assign(at)
    return commands[0].robot_id, rows[0]


def test_congestion_cost_fn_avoids_crowded_robot_and_logs_name():
    robot_id, row = _crowded_choice(cost_fn='congestion', congestion_weight=3.0)
    assert (robot_id, row.cost_fn, row.cost) == ('amr_02', 'congestion', pytest.approx(6.0))


def test_euclidean_ignores_congestion():
    # 끈 쪽(기본): 혼잡도를 넣어도 가까운 로봇
    robot_id, row = _crowded_choice()
    assert (robot_id, row.cost_fn, row.cost) == ('amr_01', 'euclidean', pytest.approx(5.0))


def test_stale_congestion_falls_back_to_distance():
    # 혼잡도 노드가 죽어 congestion_timeout_s 넘게 안 오면 마지막 값으로 벌점을 주지 않는다.
    # assignments.csv에는 실제로 쓴 비용 함수가 남는다 (켬/끔 측정에서 섞인 호출을 가려내게)
    robot_id, row = _crowded_choice(at=3.5, cost_fn='congestion', congestion_timeout_s=3.0)
    assert (robot_id, row.cost_fn, row.cost) == ('amr_01', 'euclidean', pytest.approx(5.0))
    assert _crowded_choice(at=2.9, cost_fn='congestion', congestion_timeout_s=3.0)[0] == 'amr_02'
    with pytest.raises(ValueError):
        make(cost_fn='congestion', congestion_timeout_s=0.0)


def _one_robot_picks(aging_rate, aging_now):
    # 로봇 1대, 일반 작업(100, 0 s 접수)과 회수 호출(200, 70 s 접수). 할당 시각 now(실제 시간)와 aging_now(작업 시계)는 따로다
    d = make(aging_rate=aging_rate)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('normal', (1.0, 0.0), priority=100, created=0.0))
    d.add_task(task('collect', (2.0, 0.0), priority=200, created=70.0))
    commands, _ = d.assign(0.0, aging_now=aging_now)
    return commands[0].task_id


def test_aging_lets_long_waiting_task_go_before_new_urgent_one():
    assert _one_robot_picks(0.0, 75.0) == 'collect'          # 끔: 우선순위 그대로
    assert _one_robot_picks(100.0 / 60.0, 75.0) == 'normal'  # 75 s 기다린 일반 작업(225) > 5 s 된 회수 호출(208)
    assert _one_robot_picks(100.0 / 60.0, None) == 'collect'  # 작업 시계를 안 주면 aging 없음


def test_negative_aging_rate_rejected():
    with pytest.raises(ValueError):
        make(aging_rate=-1.0)


def test_add_task_ages_by_received_at_not_wall_clock_created_time():
    # 대시보드가 created_time에 실제 시각(~1.7e9)을 넣어도, aging은 add_task가 받은 시각(received_at, 서버 시계)으로
    # 잰다. created_time 그대로 쟀으면 now(시뮬레이션 시간, 600)보다 항상 뒤라 대기가 0으로 고정돼, 75 s나 기다린
    # 회수 호출(200)이 막 들어온 더 급한 작업(250)에 영영 밀렸을 것이다
    d = make(aging_rate=100.0 / 60.0)
    d.update_robot(robot('amr_01'), '', 600.0)
    d.add_task(task('collect', (2.0, 0.0), priority=200, created=1_730_000_000.0), received_at=525.0)
    d.add_task(task('urgent_new', (1.0, 0.0), priority=250, created=600.0), received_at=600.0)
    commands, _ = d.assign(600.0, aging_now=600.0)
    # 75 s 기다린 회수 호출(200 + 75 × 100/60 = 325)이 막 들어온 250보다 앞선다
    assert commands[0].task_id == 'collect'


def test_add_task_ages_by_received_at_not_zero_created_time():
    # created_time을 비워(0)도, aging은 받은 시각(received_at)으로 잰다. created=0 그대로 쟀으면 대기가 수백 초로
    # 잡혀, 막 들어온 낮은 우선순위 작업(normal)이 역시 막 들어온 급한 회수 호출(collect)보다 무조건 앞섰을 것이다
    d = make(aging_rate=100.0 / 60.0)
    d.update_robot(robot('amr_01'), '', 600.0)
    d.add_task(task('normal', (1.0, 0.0), priority=100, created=0.0), received_at=600.0)
    d.add_task(task('collect', (2.0, 0.0), priority=200, created=600.0), received_at=600.0)
    commands, _ = d.assign(600.0, aging_now=600.0)
    # 둘 다 막 들어와 대기 0: 우선순위 그대로 회수 호출이 먼저
    assert commands[0].task_id == 'collect'


def test_no_call_without_tasks_or_robots():
    d = make()
    assert d.assign(0.0) == ([], [])
    d.add_task(task('t1'))
    assert d.assign(0.0) == ([], [])


def test_duplicate_task_ignored():
    d = make()
    assert d.add_task(task('t1'))
    assert not d.add_task(task('t1'))


def test_assigns_nearest_and_logs_rows():
    d = make()
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(task('t1', (9.0, 0.0)))
    commands, rows = d.assign(0.0)

    assert [(c.assignment_id, c.robot_id, c.task_id, c.first) for c in commands] == [(1, 'amr_02', 't1', True)]
    assert len(rows) == 1
    assert (rows[0].call_id, rows[0].robot_id, rows[0].cost) == (1, 'amr_02', pytest.approx(1.0))
    assert d.tasks['t1'].assignee == 'amr_02'
    assert d.robots['amr_02'].load == 1


def test_unassigned_rows_when_tasks_exceed_robots():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('low', priority=1))
    d.add_task(task('high', priority=9))
    commands, rows = d.assign(0.0)

    assert [c.task_id for c in commands] == ['high']
    assert [(r.task_id, r.robot_id, r.cost) for r in rows if not r.robot_id] == [('low', '', None)]
    # 로봇이 바쁘면 다음 호출은 하지 않는다
    assert d.assign(0.0) == ([], [])


def test_busy_stale_and_low_battery_robots_skipped():
    d = make(robot_timeout_s=3.0, min_battery_percent=20.0)
    d.update_robot(robot('busy', mode=BUSY), '', 0.0)
    d.update_robot(robot('low', battery=10.0), '', 0.0)
    d.update_robot(robot('stale'), '', 0.0)
    d.add_task(task('t1'))
    assert d.assign(5.0) == ([], [])


def test_resend_same_id_until_ack():
    d = make(resend_interval_s=1.0, max_resends=5)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)

    assert d.due_resends(0.5) == ([], [])
    resend, _ = d.due_resends(1.0)
    assert [(c.assignment_id, c.first) for c in resend] == [(1, False)]

    assert d.on_ack('amr_01', 1, accepted=True)
    assert not d.on_ack('amr_01', 1, accepted=True)
    assert d.due_resends(10.0) == ([], [])


def test_ack_from_other_robot_ignored():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert not d.on_ack('amr_02', 1, accepted=True)
    assert d.pending_ids() == {1}


def test_give_up_returns_task_to_queue():
    d = make(resend_interval_s=1.0, max_resends=2)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert len(d.due_resends(1.0)[0]) == 1
    assert len(d.due_resends(2.0)[0]) == 1
    resend, given_up = d.due_resends(3.0)

    assert (resend, given_up) == ([], ['t1'])
    assert d.tasks['t1'].assignee == ''
    assert d.robots['amr_01'].load == 0
    # 다시 할당하면 새 번호를 쓴다
    d.update_robot(robot('amr_01'), '', 3.0)
    commands, _ = d.assign(3.0)
    assert [c.assignment_id for c in commands] == [2]


def test_reject_returns_task_to_queue():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert d.on_ack('amr_01', 1, accepted=False)
    assert d.tasks['t1'].assignee == ''
    assert d.robots['amr_01'].task_id == ''


def test_robot_state_confirms_when_ack_lost():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    d.update_robot(robot('amr_01', mode=BUSY), 't1', 0.5)
    assert d.pending_ids() == set()


def test_status_flow_frees_robot():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.add_task(task('t2', created=1.0))
    d.assign(0.0)

    # 상태 보고만 와도 Ack로 본다
    assert d.on_status('t1', 'amr_01', STATE_IN_PROGRESS)
    assert d.pending_ids() == set()
    # 늦게 수락한 다른 로봇의 보고는 장부를 바꾸지 않는다 (먼저 수락한 쪽이 주인)
    assert not d.on_status('t1', 'amr_02', STATE_IN_PROGRESS, start=1.0)
    assert d.on_status('t1', 'amr_01', STATE_COMPLETED)
    assert not d.on_status('t1', 'amr_01', STATE_FAILED)
    assert d.tasks['t1'].state == STATE_COMPLETED

    commands, _ = d.assign(1.0)
    assert [c.task_id for c in commands] == ['t2']
    assert d.tasks['t2'].state == STATE_PENDING


def test_next_epoch(tmp_path):
    path = tmp_path / 'sub' / 'epoch'
    assert next_epoch('') == 1
    assert next_epoch(str(path)) == 1
    assert next_epoch(str(path)) == 2
    path.write_text('garbage')
    assert next_epoch(str(path)) == 1


def test_assignment_log(tmp_path):
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1', (3.0, 4.0)))
    d.add_task(task('t2'))
    _, rows = d.assign(0.0)

    path = tmp_path / 'run' / 'assignments.csv'
    log = AssignmentLog(str(path))
    log.write(12.5, rows)
    log.close()

    with path.open(newline='') as f:
        lines = list(csv.reader(f))
    assert lines[0] == ASSIGNMENTS_HEADER
    assert lines[1:] == [
        # 우선순위·요청 시각이 같으면 task_id 순으로 먼저 맡는다
        ['12.500000', '1', 'nearest', 'euclidean', 't1', 'amr_01', '5.000000'],
        ['12.500000', '1', 'nearest', 'euclidean', 't2', '', ''],
    ]


def test_load_zones(tmp_path):
    shipped = Path(__file__).resolve().parents[1] / 'config' / 'zones.yaml'
    zones = load_zones(str(shipped))
    assert [z.zone_id for z in zones] == ['narrow_01', 'narrow_02']
    assert all(z.capacity == 1 for z in zones)

    path = tmp_path / 'zones.yaml'
    path.write_text('zones:\n  - id: wide\n    capacity: 2\n  - id: junction_01\n')
    assert [(z.zone_id, z.capacity) for z in load_zones(str(path))] == [('wide', 2), ('junction_01', 1)]
    assert load_zones('') == []


def test_load_restaurant_one_way_zone_in_map_frame(tmp_path):
    """한 방향 구역은 모양도 읽는다 (입구를 RobotState 위치로 본다). world → map은 스테이션과 같은 원점."""
    shipped = Path(__file__).resolve().parents[1] / 'config' / 'zones_restaurant.yaml'
    zones = load_zones(str(shipped), [0.0, 0.0, 0.0])
    # 한 대 폭 통로 구간마다 사각형 하나 (12/3, amr_fleet_core permit_zones)
    assert len(zones) >= 4 and all(z.one_way and len(z.rects) == 1 and z.capacity >= 1 for z in zones)

    path = tmp_path / 'zones.yaml'
    path.write_text('zones:\n  - id: a\n    one_way: true\n    area_world: [1.0, 3.0, 0.0, 0.5]\n')
    (zone,) = load_zones(str(path), [1.0, -1.0, 0.0])
    assert zone.rects == ((0.0, 2.0, 1.0, 1.5),)


def test_append_fault_event(tmp_path):
    path = tmp_path / 'run' / 'fault_events.csv'
    assert append_fault_event('', 'kill', now=1.0) == 1.0
    append_fault_event(str(path), 'kill', now=100.25)
    append_fault_event(str(path), 'restart', now=110.5)
    with path.open(newline='') as f:
        assert list(csv.reader(f)) == [['time', 'event'], ['100.250000', 'kill'], ['110.500000', 'restart']]


def test_failed_task_retried_once():
    d = make(failed_retries=1)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02', (5.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    [first], _ = d.assign(0.0)

    # 1회째 실패: 큐로 돌아가 다시 할당된다 (새 assignment_id)
    assert d.on_status('t1', first.robot_id, STATE_FAILED)
    assert (d.tasks['t1'].state, d.tasks['t1'].assignee, d.tasks['t1'].failures) == (STATE_PENDING, '', 1)
    assert d.robots[first.robot_id].task_id == ''
    [second], _ = d.assign(1.0)
    assert second.assignment_id == first.assignment_id + 1

    # 예전 로봇의 늦은 보고는 무시한다
    if second.robot_id != first.robot_id:
        assert not d.on_status('t1', first.robot_id, STATE_COMPLETED)

    # 2회째 실패: 실패로 남는다
    assert d.on_status('t1', second.robot_id, STATE_FAILED)
    assert d.tasks['t1'].state == STATE_FAILED
    assert d.assign(2.0) == ([], [])


def test_failed_retries_zero_keeps_failed():
    d = make(failed_retries=0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_FAILED)
    assert d.tasks['t1'].state == STATE_FAILED
    with pytest.raises(ValueError):
        make(failed_retries=-1)


def test_canceled_task_not_retried():
    # 서버가 취소해 온 FAILED는 재시도 횟수가 남아도 다시 할당하지 않는다 (#107 리뷰)
    d = make(failed_retries=1)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert d.on_status('t1', 'amr_01', STATE_FAILED, error_code=ERROR_CANCELED)
    assert (d.tasks['t1'].state, d.tasks['t1'].failures) == (STATE_FAILED, 0)
    assert d.robots['amr_01'].task_id == ''
    assert d.assign(1.0) == ([], [])


def test_robot_priority_from_assigned_task():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    assert d.robot_priority('amr_01') == 0
    assert d.robot_priority('unknown') == 0
    d.add_task(task('t1', priority=7))
    d.assign(0.0)
    assert d.robot_priority('amr_01') == 7
    d.on_status('t1', 'amr_01', STATE_COMPLETED)
    assert d.robot_priority('amr_01') == 0


# ---- 로봇 장애: 작업 회수 ----

def test_dead_robot_task_reclaimed_and_reassigned():
    d = make(robot_timeout_s=3.0, reclaim_timeout_s=5.0)
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(task('t1', (1.0, 0.0)))
    [first], _ = d.assign(0.0)
    assert first.robot_id == 'amr_01'
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS)

    # amr_01은 1초 뒤 죽고(RobotState 끊김), amr_02는 계속 보낸다
    d.update_robot(robot('amr_01', mode=BUSY), 't1', 1.0)
    for t in (2.0, 4.0, 5.5):
        d.update_robot(robot('amr_02', (10.0, 0.0)), '', t)
    assert d.reclaim_lost(5.9) == []          # 마지막 RobotState(1.0) 후 5초 전
    assert d.reclaim_lost(6.0) == [('t1', 'amr_01')]
    assert (d.tasks['t1'].state, d.tasks['t1'].assignee, d.tasks['t1'].reclaims) == (STATE_PENDING, '', 1)
    assert d.tasks['t1'].failures == 0        # FAILED 재시도 횟수와 따로 센다
    assert d.reclaim_lost(7.0) == []          # 한 번만

    [second], _ = d.assign(6.0)
    assert (second.robot_id, second.task_id, second.assignment_id) == ('amr_02', 't1', first.assignment_id + 1)
    # 죽은 줄 알았던 로봇이 끝냈다고 보고하면 끝난 작업으로 본다 (끝낸 쪽이 주인)
    assert d.on_status('t1', 'amr_01', STATE_COMPLETED, now=6.5)
    assert (d.tasks['t1'].state, d.tasks['t1'].assignee) == (STATE_COMPLETED, 'amr_01')
    assert d.robots['amr_02'].task_id == ''   # 다시 맡았던 로봇은 풀린다
    assert d.pending_ids() == set()
    assert not d.on_status('t1', 'amr_02', STATE_COMPLETED)


def test_reclaim_drops_pending_ack_of_dead_robot():
    d = make(reclaim_timeout_s=5.0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert d.pending_ids() == {1}
    assert d.reclaim_lost(5.0) == [('t1', 'amr_01')]
    assert d.pending_ids() == set()
    assert d.robots['amr_01'].load == 0


def test_idle_or_disabled_robot_not_reclaimed():
    d = make(reclaim_timeout_s=5.0)
    d.update_robot(robot('amr_01'), '', 0.0)   # 맡은 작업 없음
    assert d.reclaim_lost(100.0) == []
    off = make(reclaim_timeout_s=0.0)
    off.update_robot(robot('amr_01'), '', 0.0)
    off.add_task(task('t1'))
    off.assign(0.0)
    assert off.reclaim_lost(100.0) == []
    with pytest.raises(ValueError):
        make(robot_timeout_s=3.0, reclaim_timeout_s=2.0)


# ---- 먼저 수락한 쪽이 주인 (architecture.md 5-2절) ----

def test_unassigned_robot_that_accepted_first_takes_queued_task():
    """분산 경매로 맡은 로봇의 보고: 큐에 있던 작업을 그 로봇에게 넘기고 그 로봇에는 새 작업을 주지 않는다."""
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    assert d.on_status('t1', 'amr_03', STATE_PENDING, start=0.5, now=0.1)
    assert (d.tasks['t1'].assignee, d.tasks['t1'].assignment_id, d.tasks['t1'].state) == ('amr_03', 0, STATE_PENDING)
    assert d.assign(0.2) == ([], [])          # t1은 이미 주인이 있다
    assert d.on_status('t1', 'amr_03', STATE_COMPLETED, start=0.5, now=3.0)
    assert d.tasks['t1'].state == STATE_COMPLETED


def test_earlier_acceptor_takes_over_from_unconfirmed_assignment():
    """서버 명령이 아직 확인되지 않았는데 다른 로봇이 먼저 수락했다: 재전송을 그만두고 장부를 넘긴다."""
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02'), '', 0.0)
    d.add_task(task('t1'))
    [cmd], _ = d.assign(0.0)
    assert cmd.robot_id == 'amr_01'
    assert d.on_status('t1', 'amr_02', STATE_IN_PROGRESS, start=0.0, now=0.3)
    assert d.tasks['t1'].assignee == 'amr_02'
    assert d.pending_ids() == set()
    assert d.robots['amr_01'].task_id == '' and d.robots['amr_01'].load == 0
    assert d.robots['amr_02'].task_id == 't1'
    # 늦게 온 amr_01의 수락(늦게 수락한 쪽)은 장부를 바꾸지 않는다
    assert not d.on_ack('amr_01', cmd.assignment_id, True)
    assert not d.on_status('t1', 'amr_01', STATE_PENDING, start=0.8, now=0.9)
    assert d.tasks['t1'].assignee == 'amr_02'


def test_server_assignee_that_accepted_first_keeps_task():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert d.on_status('t1', 'amr_01', STATE_PENDING, start=0.2, now=0.3)
    assert not d.on_status('t1', 'amr_03', STATE_PENDING, start=0.4, now=0.5)
    assert d.tasks['t1'].assignee == 'amr_01'
    # 같은 시각이면 robot_id 순
    assert not d.on_status('t1', 'amr_02', STATE_PENDING, start=0.2, now=0.5)
    assert d.tasks['t1'].assignee == 'amr_01'


def test_task_taken_failure_hands_over_without_retry_count():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, start=1.0, now=1.0)
    # amr_02가 더 먼저 수락했다는 보고가 서버에 늦게 왔고, amr_01은 그걸 보고 이미 물러났다
    d.claims.observe('t1', 'amr_02', STATE_IN_PROGRESS, 0.5, 1.1)
    assert d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_TASK_TAKEN, start=1.0, now=1.2)
    assert (d.tasks['t1'].assignee, d.tasks['t1'].state, d.tasks['t1'].failures) == ('amr_02', STATE_IN_PROGRESS, 0)


def test_task_taken_failure_without_known_owner_requeues():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    assert d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_TASK_TAKEN, now=0.5)
    assert (d.tasks['t1'].assignee, d.tasks['t1'].state, d.tasks['t1'].failures) == ('', STATE_PENDING, 0)


def test_task_taken_reject_ack_hands_over_to_owner():
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    [cmd], _ = d.assign(0.0)
    # 서버가 아직 반영하지 못한 주인(amr_02)을 amr_01이 먼저 알고 거부했다
    d.claims.observe('t1', 'amr_02', STATE_COMPLETED, 0.1, 0.2)
    assert d.on_ack('amr_01', cmd.assignment_id, False, ERROR_TASK_TAKEN, now=0.3)
    assert (d.tasks['t1'].assignee, d.tasks['t1'].state) == ('amr_02', STATE_COMPLETED)
    assert d.assign(0.4) == ([], [])


def test_returning_robot_that_accepted_first_takes_task_back():
    """회수 뒤 살아 돌아온 로봇이 옛 작업을 계속 보고하면 그 로봇이 주인이다. 다시 맡은 로봇은 스스로 물러난다."""
    d = make(reclaim_timeout_s=5.0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, start=0.0, now=0.1)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 5.5)
    assert d.reclaim_lost(6.0) == [('t1', 'amr_01')]
    [second], _ = d.assign(6.0)
    d.on_status('t1', 'amr_02', STATE_PENDING, start=6.0, now=6.1)
    assert d.claims.owner('t1', 6.2) == 'amr_02'   # 죽은 로봇의 주장은 빠졌다

    d.update_robot(robot('amr_01', mode=BUSY), 't1', 7.0)
    assert d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, start=0.0, now=7.1)
    assert d.tasks['t1'].assignee == 'amr_01'


def test_restarted_robot_drops_its_claim():
    """재시작한 로봇(RobotState current_task_id가 빔)의 옛 주장은 세지 않는다."""
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, start=0.0, now=0.1)
    d.update_robot(robot('amr_01'), '', 1.0)
    assert d.claims.owner('t1', 1.1) is None


def test_report_before_request_is_kept_for_assign():
    """분산 경매로 맡은 로봇의 보고가 작업 요청보다 먼저 왔다: 요청이 오면 맡기지 않고 그 로봇에게 넘긴다."""
    d = make()
    d.update_robot(robot('amr_01'), '', 0.0)
    assert not d.on_status('t1', 'amr_03', STATE_PENDING, start=0.1, now=0.1)
    d.add_task(task('t1'))
    assert d.assign(0.2) == ([], [])
    assert (d.tasks['t1'].assignee, d.tasks['t1'].state) == ('amr_03', STATE_IN_PROGRESS)


def test_decentral_robot_not_assigned_and_pending_withdrawn():
    """하이브리드: 분산 모드로 바뀐 로봇은 후보에서 빠지고, 확인 전 명령은 큐로 돌아가 다른 로봇에게 간다."""
    d = make()
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(task('t1', (1.0, 0.0)))
    [cmd], _ = d.assign(0.0)
    assert cmd.robot_id == 'amr_01'
    assert d.set_robot_mode('amr_01', True) == ['t1']
    assert d.pending_ids() == set()
    [again], _ = d.assign(0.5)
    assert again.robot_id == 'amr_02'
    assert d.set_robot_mode('amr_01', True) == []      # 이미 분산
    assert d.set_robot_mode('amr_09', True) == []      # 모르는 로봇
    # 중앙으로 돌아오면 다시 후보
    d.update_robot(robot('amr_02', (10.0, 0.0)), 't1', 0.6)
    d.add_task(task('t2', (1.0, 0.0)))
    d.set_robot_mode('amr_01', False)
    [third], _ = d.assign(0.7)
    assert third.robot_id == 'amr_01'


def test_station_reserved_until_task_finishes():
    # task()는 하역이 모두 (50, 50)이라 같은 도크로 가는 작업이다 (11/2 dock_a 교착)
    d = make(station_clearance_m=1.0)
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(task('t1', (1.0, 0.0)))
    d.add_task(task('t2', (9.0, 0.0), created=1.0))
    commands, _ = d.assign(0.0)
    assert [c.task_id for c in commands] == ['t1']
    assert d.tasks['t2'].assignee == ''
    d.on_status('t1', commands[0].robot_id, STATE_IN_PROGRESS)
    assert d.assign(0.5) == ([], [])               # 진행 중이면 계속 잡혀 있다
    d.on_status('t1', commands[0].robot_id, STATE_COMPLETED)
    [cmd], _ = d.assign(1.0)
    assert cmd.task_id == 't2'


def _two_orders_from_one_stall():
    # 같은 매장(픽업 (1, 0))에서 다른 테이블로 가는 주문 둘. amr_01이 t1을 맡고 t2는 예약에 걸려 기다린다
    d = make(station_clearance_m=1.0)
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(replace(task('t1', (1.0, 0.0)), dropoff_xy=(20.0, 0.0)))
    d.add_task(replace(task('t2', (1.0, 0.0), created=1.0), dropoff_xy=(30.0, 0.0)))
    [cmd], _ = d.assign(0.0)
    assert (cmd.task_id, cmd.robot_id, d.tasks['t2'].assignee) == ('t1', 'amr_01', '')
    return d


def test_pickup_station_is_released_once_the_robot_loaded_and_left():
    d = _two_orders_from_one_stall()
    for phase, xy in (('move_to_pickup', (0.5, 0.0)), ('docking', (1.0, 0.0)), ('loading', (1.0, 0.0))):
        d.update_robot(robot('amr_01', xy, mode=BUSY), 't1', 1.0)
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, phase=phase)
        assert d.assign(1.0) == ([], []), phase
    # 싣고 출발했지만 아직 픽업 1 m 안: 계속 잡는다 (나오다 막힌 로봇 뒤로 다음 로봇을 보내지 않는다)
    d.update_robot(robot('amr_01', (1.8, 0.0), mode=BUSY), 't1', 2.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, phase='move_to_dropoff')
    assert d.assign(2.0) == ([], [])
    d.update_robot(robot('amr_01', (2.5, 0.0), mode=BUSY), 't1', 3.0)
    [cmd], _ = d.assign(3.0)
    assert (cmd.task_id, cmd.robot_id) == ('t2', 'amr_02')


def test_pickup_stays_released_through_dropoff_docking_but_dropoff_stays_reserved():
    d = _two_orders_from_one_stall()
    d.add_task(replace(task('t3', (5.0, 5.0), created=2.0), dropoff_xy=(20.0, 0.5)))    # t1과 같은 하역 자리
    d.update_robot(robot('amr_01', (19.0, 0.0), mode=BUSY), 't1', 1.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, phase='move_to_dropoff')
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, phase='docking')     # 하역 도킹: phase 이름은 픽업 도킹과 같다
    commands, _ = d.assign(1.0)
    assert [(c.task_id, c.robot_id) for c in commands] == [('t2', 'amr_02')]
    assert d.tasks['t3'].assignee == ''


def test_same_robot_retry_keeps_the_pickup_free_and_a_fresh_start_reserves_it_again():
    # #396: 싣고 실패한 배송은 그 로봇이 하역부터 다시 한다 (loaded가 남는다). 픽업에 다시 가지 않으니 픽업은 풀린 채다
    d = _two_orders_from_one_stall()
    d.update_robot(robot('amr_01', (5.0, 0.0), mode=BUSY), 't1', 1.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, phase='move_to_dropoff')
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0)
    d.update_robot(robot('amr_01', (5.0, 0.0)), '', 2.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 2.0)
    commands, _ = d.assign(2.0)
    assert sorted((c.robot_id, c.task_id) for c in commands) == [('amr_01', 't1'), ('amr_02', 't2')]
    assert d.tasks['t1'].loaded


def test_pickup_is_reserved_again_when_another_robot_restarts_the_task_from_the_pickup():
    d = _two_orders_from_one_stall()
    d.update_robot(robot('amr_01', (5.0, 0.0), mode=BUSY), 't1', 1.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, phase='move_to_dropoff')
    d.on_status('t1', 'amr_01', STATE_FAILED, now=2.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 20.0)             # amr_01은 끊겼다: 재시도를 포기하고 큐로
    commands, _ = d.assign(20.0)
    assert len(commands) == 1 and commands[0].robot_id == 'amr_02'      # t1·t2 중 하나만 (같은 픽업)
    assert not d.tasks['t1'].loaded


def test_station_conflict_in_queue_keeps_higher_priority():
    d = make(station_clearance_m=1.0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02'), '', 0.0)
    d.add_task(task('low', (1.0, 0.0), priority=1))
    d.add_task(task('high', (2.0, 0.0), priority=9))
    commands, _ = d.assign(0.0)
    assert [c.task_id for c in commands] == ['high']


def test_different_stations_all_assigned():
    d = make(station_clearance_m=1.0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02'), '', 0.0)
    d.add_task(task('t1', (1.0, 0.0)))
    d.add_task(replace(task('t2', (6.0, 0.0)), dropoff_xy=(55.0, 50.0)))   # 픽업·하역 모두 5 m 떨어짐
    commands, _ = d.assign(0.0)
    assert sorted(c.task_id for c in commands) == ['t1', 't2']
    with pytest.raises(ValueError):
        make(station_clearance_m=-1.0)


# ---- 자동 충전 (배터리 인지 운영 1단계) ----


def charging(n=0, low=30.0, **kwargs):
    chargers = tuple(Station(f'charger_c{i}', (float(2 * i), -10.0)) for i in (1, 2, 3))
    waits = tuple(Station(f'wait_{i}', (20.0, float(i))) for i in (1, 2, 3, 4, 5))
    return make(charging_enabled=True, charge=ChargeConfig(low_percent=low, min_in_service=n),
                chargers=chargers, wait_stations=waits, **kwargs)


def _five(d, batteries, now=0.0):
    for i, b in enumerate(batteries, start=1):
        d.update_robot(robot(f'amr_0{i}', (float(i), 0.0), battery=b), '', now)


def test_charging_off_by_default_creates_nothing():
    d = make()
    _five(d, [10.0] * 5)
    assert d.plan_charging(0.0) == []
    assert d.assign(0.0) == ([], [])


def test_five_robots_n3_never_more_than_two_charging():
    # 명세 완료 기준: 가짜 로봇 5대, N=3에서 배터리가 동시에 떨어져도 충전하러 가는 로봇은 2대를 넘지 않는다
    d = charging(n=3)
    _five(d, [25.0, 12.0, 28.0, 18.0, 22.0])
    orders = d.plan_charging(0.0)
    assert [(o.robot_id, o.task_type) for o in orders] == [('amr_02', TYPE_CHARGE), ('amr_04', TYPE_CHARGE)]
    commands, rows = d.assign(0.0)
    assert sorted(c.robot_id for c in commands) == ['amr_02', 'amr_04'] and rows == []
    assert sorted(d.charging_robots()) == ['amr_02', 'amr_04']
    assert d.charge_waiting == ['amr_05', 'amr_01', 'amr_03']
    # 다음 틱에도 더 보내지 않는다 (한 대 충전이 끝나야 한 대가 간다)
    _five(d, [24.0, 12.0, 27.0, 18.0, 21.0], now=1.0)
    assert d.plan_charging(1.0) == [] and len(d.charging_robots()) == 2
    # amr_02 충전 완료 → 다음으로 낮은 amr_05가 간다. amr_02는 대기 위치로
    d.on_status(orders[0].task_id, 'amr_02', STATE_COMPLETED, now=2.0)
    _five(d, [24.0, 100.0, 27.0, 18.0, 21.0], now=2.0)
    nxt = d.plan_charging(2.0)
    assert [(o.robot_id, o.task_type) for o in nxt] == [('amr_05', TYPE_CHARGE), ('amr_02', TYPE_RETURN)]
    assert len(d.charging_robots()) == 2


def test_waiting_robot_keeps_serving_above_min_battery():
    # 충전 차례를 기다리는 로봇도 할당 하한(20) 위면 배송을 받는다
    d = charging(n=3)
    _five(d, [25.0, 12.0, 28.0, 18.0, 22.0])
    d.plan_charging(0.0)
    d.add_task(task('t1', (3.0, 0.0)))
    commands, _ = d.assign(0.0)
    assert [c.robot_id for c in commands if c.task_id == 't1'] == ['amr_03']


def test_charge_order_goes_before_delivery():
    # 충전 작업을 만든 로봇에게는 같은 틱에 배송을 주지 않는다
    d = charging()
    d.update_robot(robot('amr_01', battery=25.0), '', 0.0)
    d.add_task(task('t1'))
    d.plan_charging(0.0)
    commands, _ = d.assign(0.0)
    assert [c.task_id.split('_')[0] for c in commands] == ['charge']
    assert d.tasks['t1'].state == STATE_PENDING and not d.tasks['t1'].assignee


def test_busy_low_robot_charges_after_task():
    d = charging()
    d.update_robot(robot('amr_01', battery=15.0), '', 0.0)
    d.robots['amr_01'].task_id = 'x'
    assert d.plan_charging(0.0) == [] and d.charge_waiting == ['amr_01']
    d.robots['amr_01'].task_id = ''
    assert [o.robot_id for o in d.plan_charging(1.0)] == ['amr_01']


def _charged(d):
    """amr_01을 충전기 c1로 보내 충전을 끝낸다 (1 s)."""
    d.update_robot(robot('amr_01', (2.0, -10.0), battery=25.0), '', 0.0)
    charge = d.plan_charging(0.0)[0]
    d.assign(0.0)
    d.on_status(charge.task_id, 'amr_01', STATE_COMPLETED, now=1.0)
    d.update_robot(robot('amr_01', (2.0, -10.0), battery=100.0), '', 1.0)


def test_return_dropped_if_robot_takes_delivery():
    # 충전을 마친 로봇이 같은 틱에 배송을 받으면 대기 위치 복귀는 보내지 않는다 (충전기는 어차피 비워진다)
    d = charging()
    _charged(d)
    d.add_task(task('t1', (3.0, -10.0)))
    ret = d.plan_charging(1.0)
    assert [o.task_type for o in ret] == [TYPE_RETURN]
    commands, _ = d.assign(1.0)
    assert [c.task_id for c in commands] == ['t1']
    assert ret[0].task_id not in d.tasks


def test_return_goes_to_free_wait_station():
    d = charging()
    d.update_robot(robot('amr_02', (20.0, 1.0), battery=90.0), '', 0.0)   # wait_1에 서 있다
    _charged(d)
    d.update_robot(robot('amr_02', (20.0, 1.0), battery=90.0), '', 1.0)
    ret = d.plan_charging(1.0)
    assert [(o.robot_id, o.station) for o in ret] == [('amr_01', 'wait_2')]
    commands, _ = d.assign(1.0)
    assert [c.task_id for c in commands] == [ret[0].task_id]


def test_no_return_without_wait_stations():
    d = charging()
    d = make(charging_enabled=True, chargers=d.config.chargers)
    _charged(d)
    assert d.plan_charging(1.0) == []


def test_dead_robot_charge_order_dropped():
    d = charging()
    d.update_robot(robot('amr_01', battery=25.0), '', 0.0)
    d.robots['amr_01'].task_id = 'x'          # 일하는 중이라 아직 못 보낸다
    order = d.plan_charging(0.0)
    assert order == []
    d.robots['amr_01'].task_id = ''
    order = d.plan_charging(0.0)[0]
    d.robots['amr_01'].task_id = 'y'          # 보내기 전에 다른 출처의 작업을 받고 (분산 등)
    d.robots['amr_01'].last_seen = -10.0      # 죽었다
    assert d.plan_charging(5.0) == [] and order.task_id not in d.tasks
    assert d.charging_robots() == {}


def test_failed_charge_retried_to_same_robot_without_load():
    d = charging()
    d.update_robot(robot('amr_01', battery=25.0), '', 0.0)
    d.update_robot(robot('amr_02', battery=90.0), '', 0.0)
    order = d.plan_charging(0.0)[0]
    d.assign(0.0)
    d.on_status(order.task_id, 'amr_01', STATE_FAILED, error_code=502, now=1.0)
    assert d.tasks[order.task_id].state == STATE_PENDING
    commands, _ = d.assign(1.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_01', order.task_id)]
    # 거부되면 큐로 돌아가도 load(부하균형 할당 수)는 건드리지 않는다
    d.on_ack('amr_01', commands[0].assignment_id, False)
    assert d.robots['amr_01'].load == 0 and d.robots['amr_02'].load == 0


def test_generator_charge_task_counts_toward_limit():
    # 작업 생성기가 낸 충전 작업(for_robot 없음)도 동시 충전 대수에 센다
    d = charging(n=1)
    d.update_robot(robot('amr_01', battery=90.0), '', 0.0)
    d.update_robot(robot('amr_02', battery=10.0), '', 0.0)
    d.add_task(TaskInfo(task_id='gen_c', task_type=TYPE_CHARGE, dropoff_xy=(6.0, -10.0), priority=0, created=0.0))
    d.assign(0.0)
    assert d.charging_robots() == {d.tasks['gen_c'].assignee: 'charger_c3'}
    assert d.plan_charging(0.0) == []


# ---- 에너지 예측 배정 (2단계) ----

UNIT = EnergyModel(move_per_m=1.0, idle_per_s=0.0, speed_mps=1.0, path_factor=1.0, reserve_percent=0.0)


def test_energy_check_keeps_low_robot_off_long_task():
    # #312 첫 Docker 실행: 충전 차례를 기다리던 22 % 로봇이 긴 배송을 받아 충전기 가는 길에 0 %가 됐다.
    # 켜면 그 로봇은 긴 작업에서만 빠지고, 짧은 작업은 받는다
    chargers = (Station('charger_c1', (0.0, -10.0)),)
    for check, expected in ((False, 'amr_01'), (True, 'amr_02')):
        d = make(energy_check=check, energy=UNIT, chargers=chargers)
        d.update_robot(robot('amr_01', (0.0, 0.0), battery=22.0), '', 0.0)
        d.update_robot(robot('amr_02', (30.0, 0.0), battery=90.0), '', 0.0)
        d.add_task(TaskInfo(task_id='long', task_type=0, pickup_xy=(0.0, 10.0), dropoff_xy=(20.0, 10.0),
                            priority=5, created=0.0))
        d.add_task(TaskInfo(task_id='short', task_type=0, pickup_xy=(0.0, -2.0), dropoff_xy=(0.0, -5.0),
                            priority=0, created=0.0))
        commands, rows = d.assign(0.0)
        assert {c.task_id: c.robot_id for c in commands}['long'] == expected
    assert {c.task_id: c.robot_id for c in commands} == {'long': 'amr_02', 'short': 'amr_01'}


def test_energy_check_leaves_task_queued_when_nobody_can():
    chargers = (Station('charger_c1', (0.0, -10.0)),)
    d = make(energy_check=True, energy=UNIT, chargers=chargers)
    d.update_robot(robot('amr_01', battery=22.0), '', 0.0)
    d.add_task(TaskInfo(task_id='long', task_type=0, pickup_xy=(0.0, 10.0), dropoff_xy=(20.0, 10.0),
                        priority=0, created=0.0))
    commands, rows = d.assign(0.0)
    assert commands == [] and [(r.task_id, r.robot_id) for r in rows] == [('long', '')]
    assert d.tasks['long'].state == STATE_PENDING


def test_battery_weight_validation():
    with pytest.raises(ValueError):
        make(battery_weight=-1.0)


def test_energy_check_counts_charge_queue_wait():
    # 2대, N=1: amr_02가 충전 중이라 amr_01은 작업을 마치고 충전 차례를 기다려야 한다.
    # 비교 실행에서 21 %로 끝낸 로봇이 90초 서서 닳아 3.6 %로 충전기에 닿았다 → 대기 소모까지 넣으면 그 작업을 안 준다
    model = EnergyModel(move_per_m=1.0, idle_per_s=0.1, speed_mps=1.0, path_factor=1.0, reserve_percent=0.0)
    chargers = (Station('charger_c1', (0.0, -10.0)),)
    for queue_on, expected in ((False, ['short']), (True, [])):
        d = make(energy_check=True, energy=model, chargers=chargers, charging_enabled=queue_on,
                 charge=ChargeConfig(low_percent=30.0, min_in_service=1), min_battery_percent=10.0)
        d.update_robot(robot('amr_01', (0.0, 0.0), battery=15.0, mode=IDLE), '', 0.0)
        # amr_02: 충전기 위에서 충전 중 (30 → 100 %, 140 s 남음)
        d.update_robot(robot('amr_02', (0.0, -10.0), battery=30.0, mode=BUSY), 'gen_c', 0.0)
        d.add_task(TaskInfo(task_id='gen_c', task_type=TYPE_CHARGE, dropoff_xy=(0.0, -10.0), priority=0, created=0.0))
        d.tasks['gen_c'].assignee = 'amr_02'
        d.tasks['gen_c'].state = STATE_IN_PROGRESS
        d.robots['amr_02'].task_id = 'gen_c'
        d.add_task(TaskInfo(task_id='short', task_type=0, pickup_xy=(0.0, -2.0), dropoff_xy=(0.0, -5.0),
                            priority=0, created=0.0))
        commands, _ = d.assign(0.0)
        assert [c.task_id for c in commands] == expected
    assert d.charge_queue(0.0).remaining_s == pytest.approx((140.0,))


# ---- 피크 대비 (4단계) ----

def _peak(**kwargs):
    charge = ChargeConfig(low_percent=30.0, min_in_service=0, peaks=((300.0, 600.0),), peak_target_percent=60.0)
    return Dispatcher(replace(charging(**kwargs).config, charge=charge))


def _charging_robot(d, battery, now=0.0):
    order = d.plan_charging(now, t=now)
    if order:
        d.assign(now)
        d.on_status(order[0].task_id, 'amr_01', STATE_IN_PROGRESS, now=now)
    d.update_robot(robot('amr_01', (2.0, -10.0), mode=2, battery=battery), d.robots['amr_01'].task_id, now)
    return d.robots['amr_01'].task_id


def test_peak_ends_charge_at_target_and_returns():
    d = _peak()
    d.update_robot(robot('amr_01', (2.0, -10.0), battery=25.0), '', 290.0)
    task_id = _charging_robot(d, 25.0, now=290.0)
    assert d.stop_charging(290.0) == []                 # 피크 전이면 끝까지 채운다
    _charging_robot(d, 55.0, now=310.0)
    assert d.stop_charging(310.0) == []                 # 피크지만 아직 60 % 밑
    _charging_robot(d, 61.0, now=320.0)
    first = d.stop_charging(320.0)
    assert [(c.robot_id, c.task_id, c.first) for c in first] == [('amr_01', task_id, True)]
    assert d.stop_charging(320.5) == []                 # 재전송 간격(1 s) 전
    again = d.stop_charging(321.5)
    assert [(c.assignment_id, c.first) for c in again] == [(first[0].assignment_id, False)]   # 같은 번호로
    # 로봇이 취소 완료를 보고하면 다시 할당하지 않고 대기 위치로 보낸다
    d.on_status(task_id, 'amr_01', STATE_FAILED, error_code=ERROR_CANCELED, now=322.0)
    assert d.tasks[task_id].state == STATE_FAILED
    d.update_robot(robot('amr_01', (2.0, -10.0), battery=61.0), '', 322.0)
    assert [o.task_type for o in d.plan_charging(322.0, t=322.0)] == [TYPE_RETURN]
    assert d.stop_charging(323.0) == []


def test_no_stop_without_peak_target():
    d = charging()
    d.update_robot(robot('amr_01', (2.0, -10.0), battery=25.0), '', 0.0)
    _charging_robot(d, 99.0, now=0.0)
    assert d.stop_charging(0.0) == []


# ---- 작업 중 배터리 부족 인터럽트 (3단계) ----

# 이동 1 %/m (경로 1배, 정지 소모 0)라 필요 배터리 = 남은 직선 거리 [m] + 여유 2 %
_MODEL = EnergyModel(move_per_m=1.0, idle_per_s=0.0, path_factor=1.0, reserve_percent=5.0)


def _interrupt(**kwargs):
    # 충전기 (0, -10), (2, -10). 자동 충전은 꺼 둬도 인터럽트한 로봇은 충전하러 보낸다
    chargers = (Station('charger_c1', (0.0, -10.0)), Station('charger_c2', (2.0, -10.0)))
    kwargs.setdefault('interrupt_enabled', True)
    # 할당 하한은 꺼 둔다 (인터럽트만 본다)
    kwargs.setdefault('min_battery_percent', 0.0)
    return make(chargers=chargers, energy=_MODEL, **kwargs)


def _delivery(task_id='t1'):
    # 픽업 (0, 10) → 배달 (0, 20) → 가장 가까운 충전기 (0, -10)까지 30 m
    return TaskInfo(task_id=task_id, task_type=0, pickup_xy=(0.0, 10.0), dropoff_xy=(0.0, 20.0), priority=0, created=0.0)


def _running(d, battery, phase='move_to_pickup', now=0.0):
    # 원점의 amr_01이 t1을 맡아 픽업으로 가는 중
    d.update_robot(robot('amr_01', (0.0, 0.0), battery=battery), '', now)
    d.add_task(_delivery())
    commands, _ = d.assign(now)
    assert [c.task_id for c in commands] == ['t1']
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=now, phase=phase)
    return commands[0]


def test_interrupt_off_by_default_sends_nothing():
    d = _interrupt(interrupt_enabled=False)
    _running(d, battery=10.0)
    assert d.interrupt_low_battery(0.0) == []


def test_interrupt_needs_chargers():
    d = make(interrupt_enabled=True, energy=_MODEL, min_battery_percent=0.0)
    _running(d, battery=10.0)
    assert d.interrupt_low_battery(0.0) == []


def test_enough_battery_not_interrupted():
    # 남은 경로 10 + 10 + 30 = 50 m → 52 %가 필요하다
    d = _interrupt()
    _running(d, battery=52.5)
    assert d.interrupt_low_battery(0.0) == []
    assert d.interrupt_need('t1') == pytest.approx(52.0)


def test_low_battery_before_pickup_cancels_requeues_and_charges():
    d = _interrupt()
    first = _running(d, battery=40.0)
    cancels = d.interrupt_low_battery(0.0)
    assert [(c.robot_id, c.task_id, c.first) for c in cancels] == [('amr_01', 't1', True)]
    assert cancels[0].assignment_id != first.assignment_id
    assert d.interrupting() == {'t1'}
    # 취소 완료 전에는 같은 번호로만 다시 보낸다
    assert d.interrupt_low_battery(0.5) == []
    again = d.interrupt_low_battery(1.0)
    assert [(c.assignment_id, c.first) for c in again] == [(cancels[0].assignment_id, False)]
    # 취소 완료: 작업은 재시도로 세지 않고 큐로, 로봇은 바로 가장 가까운 충전기로 (자동 충전이 꺼져 있어도)
    assert d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=1.5)
    t1 = d.tasks['t1']
    assert (t1.state, t1.assignee, t1.failures, t1.interrupts, t1.phase) == (STATE_PENDING, '', 0, 1, '')
    assert d.interrupting() == set()
    orders = d.plan_charging(1.5)
    assert [(o.robot_id, o.task_type, o.station) for o in orders] == [('amr_01', TYPE_CHARGE, 'charger_c1')]
    commands, _ = d.assign(1.5)
    # 그 로봇은 배송이 아니라 충전을 받는다. t1은 큐에 남아 다른 로봇을 기다린다
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_01', orders[0].task_id)]
    assert d.tasks['t1'].state == STATE_PENDING and not d.tasks['t1'].assignee
    d.update_robot(robot('amr_02', (1.0, 1.0)), '', 2.0)
    commands, _ = d.assign(2.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_02', 't1')]


def test_interrupted_robot_charges_regardless_of_min_in_service():
    # 최소 운영 5대(동시 충전 0대)여도 인터럽트한 로봇은 충전하러 간다
    d = _interrupt(charging_enabled=True, charge=ChargeConfig(low_percent=30.0, min_in_service=5))
    _running(d, battery=40.0)
    d.interrupt_low_battery(0.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=1.0)
    assert [o.robot_id for o in d.plan_charging(1.0)] == ['amr_01']


def test_interrupted_robot_waits_for_free_charger():
    d = _interrupt()
    _running(d, battery=40.0)
    d.interrupt_low_battery(0.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=1.0)
    # 충전기 두 곳 모두 다른 로봇이 쓰는 중
    for i, name in enumerate(('charger_c1', 'charger_c2'), start=2):
        d.update_robot(robot(f'amr_0{i}', battery=10.0), '', 1.0)
        d._add_directed(f'amr_0{i}', TYPE_CHARGE, Station(name, (0.0, -10.0)), 1.0)
    assert d.plan_charging(1.0) == []
    # 기다리는 동안 배송을 주지 않는다
    d.add_task(_delivery('t2'))
    commands, _ = d.assign(1.0)
    assert all(c.robot_id != 'amr_01' for c in commands)
    # 충전기 하나가 비면 간다
    busy = [t for t in d.tasks.values() if t.for_robot == 'amr_02'][0]
    d.on_status(busy.info.task_id, 'amr_02', STATE_COMPLETED, now=2.0)
    d.update_robot(robot('amr_01', (0.0, 0.0), battery=39.0), '', 2.0)
    assert [o.robot_id for o in d.plan_charging(2.0)] == ['amr_01']


@pytest.mark.parametrize('phase', ['loading', 'move_to_dropoff', 'docking', 'unloading'])
def test_loaded_task_not_interrupted(phase):
    d = _interrupt()
    _running(d, battery=5.0, phase=phase)
    assert d.interrupt_low_battery(0.0) == []


def test_interrupt_stops_resending_when_robot_loads_and_ends_on_completion():
    d = _interrupt()
    _running(d, battery=40.0)
    assert d.interrupt_low_battery(0.0)
    # 취소가 닿기 전에 짐을 실었다(로봇은 취소를 거절한다): 더 보내지 않고, 끝까지 가면 평소처럼 완료
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=0.5, phase='loading')
    assert d.interrupt_low_battery(2.0) == []
    assert d.interrupting() == {'t1'}          # 끝 보고가 올 때까지 표시는 남긴다
    d.on_status('t1', 'amr_01', STATE_COMPLETED, now=3.0)
    assert d.tasks['t1'].state == STATE_COMPLETED and d.tasks['t1'].interrupts == 0
    assert d.interrupting() == set() and d.interrupt_count == 0
    assert d.plan_charging(3.0) == []


def test_late_cancel_after_robot_starts_docking_still_requeues_and_charges():
    # 취소가 가는 사이 로봇이 픽업 도킹을 시작했다. 로봇은 단계를 보지 않고 받은 취소로 멈춘다 (짐은 아직 안 실었다).
    # 전에는 서버가 표시를 먼저 지워 이 취소 완료가 평소 규칙을 탔고, 작업이 FAILED로 남았다 (#336 리뷰 1)
    d = _interrupt()
    _running(d, battery=40.0)
    assert d.interrupt_low_battery(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=0.1, phase='docking')
    assert d.interrupt_low_battery(1.5) == []                 # 재전송은 멈춘다
    assert d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=1.6)
    t1 = d.tasks['t1']
    assert (t1.state, t1.assignee, t1.failures, t1.interrupts) == (STATE_PENDING, '', 0, 1)
    assert d.interrupt_count == 1 and d.interrupting() == set()
    assert [(o.robot_id, o.task_type) for o in d.plan_charging(1.6)] == [('amr_01', TYPE_CHARGE)]
    d.update_robot(robot('amr_02', (1.0, 1.0)), '', 2.0)
    d.assign(2.0)
    assert d.tasks['t1'].assignee == 'amr_02'


def test_reclaim_drops_the_interrupt_so_the_next_robot_can_be_interrupted():
    # 인터럽트 취소를 보낸 로봇이 죽어 작업을 회수했다: 옛 취소를 계속 보내지 않고, 새로 맡은 로봇에게는 새 번호로 보낸다
    d = _interrupt(reclaim_timeout_s=5.0)
    _running(d, battery=40.0)
    first = d.interrupt_low_battery(0.0)
    assert first and d.interrupting() == {'t1'}
    assert d.reclaim_lost(10.0) == [('t1', 'amr_01')]
    assert d.interrupting() == set()
    assert d.interrupt_low_battery(11.0) == []                # 큐에 있는 동안 빈 robot_id로 보내지 않는다
    d.update_robot(robot('amr_02', (0.0, 0.0), battery=40.0), '', 11.0)
    commands, _ = d.assign(11.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_02', 't1')]
    d.on_status('t1', 'amr_02', STATE_IN_PROGRESS, now=11.0, phase='move_to_pickup')
    again = d.interrupt_low_battery(11.5)
    assert [(c.robot_id, c.task_id, c.first) for c in again] == [('amr_02', 't1', True)]
    assert again[0].assignment_id != first[0].assignment_id


def test_interrupted_robot_skips_a_charger_another_robot_is_standing_on():
    # 자동 충전을 끄면 충전을 마친 로봇이 충전기 위에 남는다. 그 자리로는 보내지 않는다 (#336 리뷰 3)
    d = _interrupt()
    _running(d, battery=40.0)
    d.interrupt_low_battery(0.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=1.0)
    d.update_robot(robot('amr_02', (0.0, -10.0), battery=100.0), '', 1.0)      # charger_c1 위에 서 있다
    assert [(o.robot_id, o.station) for o in d.plan_charging(1.0)] == [('amr_01', 'charger_c2')]


def test_robot_failure_during_interrupt_counts_as_normal_failure():
    d = _interrupt()
    _running(d, battery=40.0)
    d.interrupt_low_battery(0.0)
    # 취소가 아닌 다른 실패(Nav 등)는 원래 규칙: 재시도 1회
    d.on_status('t1', 'amr_01', STATE_FAILED, 301, now=1.0)
    t1 = d.tasks['t1']
    assert (t1.state, t1.failures, t1.interrupts) == (STATE_PENDING, 1, 0)
    assert d.interrupting() == set() and d.plan_charging(1.0) == []


def test_server_charge_tasks_never_interrupted():
    d = _interrupt(charging_enabled=True, charge=ChargeConfig(low_percent=30.0))
    d.update_robot(robot('amr_01', battery=1.0), '', 0.0)
    orders = d.plan_charging(0.0)
    d.assign(0.0)
    d.on_status(orders[0].task_id, 'amr_01', STATE_IN_PROGRESS, now=0.0, phase='')
    assert d.interrupt_low_battery(0.0) == []


def test_negative_interrupt_reserve_rejected():
    with pytest.raises(ValueError):
        make(interrupt_reserve_percent=-1.0)


# ---- 수시 충전 (charging.policy=opportunity, 명세 AT01~AT10) ----

from amr_fleet_core.charging import REASON_OPPORTUNITY, REASON_REQUIRED  # noqa: E402

from amr_fleet_manager.dispatcher import CANCEL_DEMAND, CANCEL_REQUIRED_SLOT  # noqa: E402

CHARGING_MODE, ERROR_MODE, ESTOP_MODE = 2, 3, 4
OPP_CHARGERS = tuple(Station(f'charger_c{i}', (float(2 * i), -10.0)) for i in (1, 2, 3))
OPP_WAITS = tuple(Station(f'wait_{i}', (20.0, float(i))) for i in (1, 2, 3, 4, 5))
# 로봇 배터리 모델과 같게: 1 m당 0.05 % + 정지 0.002 %/s, 1 m/s, 직선, 충전 0.5 %/s
OPP_ENERGY = EnergyModel(move_per_m=0.05, idle_per_s=0.002, speed_mps=1.0, path_factor=1.0, reserve_percent=5.0,
                         charge_per_s=0.5)


def opp(**charge):
    charge = {'low_percent': 30.0, 'min_in_service': 2, **charge}
    return make(charging_enabled=True, energy_check=True, energy=OPP_ENERGY, min_battery_percent=20.0,
                charge=ChargeConfig(policy='opportunity', **charge), chargers=OPP_CHARGERS, wait_stations=OPP_WAITS)


def job(task_id, pickup=(1.0, 0.0), dropoff=(5.0, 5.0)):
    return TaskInfo(task_id=task_id, task_type=0, dropoff_xy=dropoff, pickup_xy=pickup, priority=0, created=0.0)


def tick(d, now):
    """노드 _assign()과 같은 순서. (할당 명령, 취소 명령)."""
    d.plan_charging(now, now)
    commands, _ = d.assign(now, aging_now=now)
    d.plan_opportunity(now)
    commands += d.dispatch_directed(now)
    return commands, d.charge_cancels(now)


def robots_at(d, batteries, now, xy=None, mode=IDLE, idle_for=10.0):
    """amr_01.. 을 (i, 0)에 둔다. 처음 보는 로봇은 idle_for 초 전부터 놀았다고 본다 (min_idle_s를 넘기게)."""
    for i, b in enumerate(batteries, start=1):
        rid = f'amr_0{i}'
        info = robot(rid, xy(i) if xy else (float(i), 0.0), mode=mode, battery=b)
        if rid not in d.robots and idle_for > 0:
            d.update_robot(info, '', now - idle_for)
        d.update_robot(info, d.robots[rid].task_id if rid in d.robots else '', now)


def charging_now(d, now):
    """보낸 충전 작업을 로봇이 받아 충전기 위에서 충전 중이라고 보고한다."""
    by_name = {s.name: s.xy for s in OPP_CHARGERS}
    for s in list(d.sessions.values()):
        task = d.tasks[s.task_id]
        if not task.assignee:
            continue
        d.on_ack(s.robot_id, task.assignment_id, True, now=now)
        d.on_status(s.task_id, s.robot_id, STATE_IN_PROGRESS, now=now, phase='charging')
        r = d.robots[s.robot_id].info
        d.update_robot(robot(s.robot_id, by_name[s.station], mode=CHARGING_MODE, battery=r.battery_percent),
                       s.task_id, now)


def opp_sessions(d):
    return sorted(s.robot_id for s in d.sessions.values() if s.reason == REASON_OPPORTUNITY)


def test_opportunity_config_checks_battery_order():
    with pytest.raises(ValueError):           # min_battery <= low
        make(charge=ChargeConfig(policy='opportunity', low_percent=30.0), min_battery_percent=35.0)
    with pytest.raises(ValueError):           # opportunity_start <= 충전 목표
        make(charge=ChargeConfig(policy='opportunity', opportunity_start_percent=95.0),
             energy=EnergyModel(charge_target_percent=90.0))


def test_at01_idle_fleet_charges_up_to_three_keeps_two_available():
    d = opp()
    robots_at(d, [50.0, 60.0, 70.0, 80.0, 75.0], 0.0, idle_for=0.0)
    assert tick(d, 0.0) == ([], [])                        # 마지막 업무 뒤 min_idle_s(5 s) 전
    robots_at(d, [50.0, 60.0, 70.0, 80.0, 75.0], 6.0)
    commands, cancels = tick(d, 6.0)
    assert sorted(c.robot_id for c in commands) == ['amr_01', 'amr_02', 'amr_03'] and cancels == []
    assert all(c.task_id.startswith('charge_opp_') for c in commands)
    assert opp_sessions(d) == ['amr_01', 'amr_02', 'amr_03']
    assert len({s.station for s in d.sessions.values()}) == 3          # 충전기 3개에 한 대씩
    assert d.last_demand.required == 2                                 # max(최소 2, 0, 0 + 예비 1)


def test_at02_normal_tasks_first_then_spare_robots_charge():
    d = opp()
    robots_at(d, [50.0, 60.0, 70.0, 80.0, 75.0], 6.0)
    d.add_task(job('t1', (1.0, 0.0)), received_at=6.0)
    d.add_task(job('t2', (2.0, 0.0)), received_at=6.0)
    commands, _ = tick(d, 6.0)
    assert [(c.task_id, c.robot_id) for c in commands[:2]] == [('t1', 'amr_01'), ('t2', 'amr_02')]
    # λ = 2/120 → ceil(1/60 × 60 / 0.8) + 1 = 3대 필요 → 5대 중 2대만 충전, 1대(amr_04, 가장 높음)는 남긴다
    assert d.last_demand.required == 3
    assert opp_sessions(d) == ['amr_03', 'amr_05']


def test_at03_soc_boundaries():
    d = opp()
    robots_at(d, [29.9, 30.0, 85.0, 100.0], 6.0)
    tick(d, 6.0)
    reasons = {s.robot_id: (s.reason, s.task_id.split('_amr')[0]) for s in d.sessions.values()}
    # 30 % 미만만 필수 (기존 경계 그대로), 30 %는 기회 충전 후보, 85 %·100 %는 새 기회 충전 제외
    assert reasons == {'amr_01': (REASON_REQUIRED, 'charge'), 'amr_02': (REASON_OPPORTUNITY, 'charge_opp')}


def test_at03_insufficient_gain_skips_opportunity_but_not_required():
    # 쉴 시간이 10 s뿐이면 충전기까지 가서 채울 수 없다 (순이득 < 2 %p). 필수 충전에는 이 규칙을 안 쓴다
    d = opp(idle_horizon_s=10.0)
    robots_at(d, [25.0, 50.0, 60.0], 6.0)
    tick(d, 6.0)
    assert [(s.robot_id, s.reason) for s in d.sessions.values()] == [('amr_01', REASON_REQUIRED)]


def _three_charging(d):
    robots_at(d, [50.0, 60.0, 70.0, 80.0, 75.0], 6.0)
    tick(d, 6.0)
    charging_now(d, 7.0)
    for rid in ('amr_04', 'amr_05'):
        d.update_robot(robot(rid, (float(rid[-1]), 0.0), battery=d.robots[rid].info.battery_percent), '', 7.0)


def test_at04_burst_cancels_only_needed_and_no_double_assignment():
    d = opp()
    _three_charging(d)
    for i in (1, 2, 3):
        d.add_task(job(f't{i}', (4.0, 0.0)), received_at=8.0)
    commands, cancels = tick(d, 8.0)
    assert sorted(c.task_id for c in commands) == ['t1', 't2']            # 가용 2대가 먼저 맡는다
    # 대기 1건 → 1대만 취소. 충전 중인 로봇 중 배터리 높은 쪽(amr_03 70 %)
    assert [(c.robot_id, c.first) for c in cancels] == [('amr_03', True)]
    session = d.sessions[cancels[0].task_id]
    assert session.cancel_reason == CANCEL_DEMAND
    # 취소 확인 전에는 그 로봇에게 업무를 주지 않는다. 같은 번호로 재전송
    commands, again = tick(d, 8.5)
    assert commands == [] and again == []                                  # 재전송 간격 1 s 전
    commands, again = tick(d, 9.1)
    assert commands == [] and [(c.assignment_id, c.first) for c in again] == [(cancels[0].assignment_id, False)]
    assert d.tasks['t3'].assignee == ''
    # 로봇이 취소 완료를 보고하고 IDLE이 되면 바로 t3를 맡는다. 대기 위치 복귀(RETURN)는 보내지 않는다
    d.on_status(cancels[0].task_id, 'amr_03', STATE_FAILED, ERROR_CANCELED, now=9.5)
    assert tick(d, 9.5) == ([], [])                                       # 아직 RobotState가 충전 중
    d.update_robot(robot('amr_03', (6.0, -10.0), battery=72.0), '', 10.0)
    commands, _ = tick(d, 10.0)
    assert [(c.task_id, c.robot_id) for c in commands] == [('t3', 'amr_03')]
    assert not any(t.info.task_type == TYPE_RETURN for t in d.tasks.values())
    # 의도한 충전 중단은 실패 재할당으로 세지 않는다
    assert d.tasks[cancels[0].task_id].state == STATE_FAILED and d.tasks[cancels[0].task_id].failures == 0


def test_at05_only_required_charging_keeps_safety_and_reports_shortage():
    d = opp()
    robots_at(d, [25.0, 24.0, 23.0], 6.0)
    tick(d, 6.0)
    assert sorted(s.reason for s in d.sessions.values()) == [REASON_REQUIRED] * 3
    assert any(e.kind == 'shortage' for e in d.charge_events)
    charging_now(d, 7.0)
    d.add_task(job('t1'), received_at=8.0)
    commands, cancels = tick(d, 8.0)
    assert commands == [] and cancels == []                    # 필수 충전은 자동 취소하지 않는다
    assert d.tasks['t1'].assignee == ''


def test_at05_waiting_required_robot_may_still_serve_if_energy_allows():
    d = opp()
    robots_at(d, [25.0, 24.0, 23.0, 22.0, 90.0], 6.0)
    tick(d, 6.0)
    assert d.charge_slot_waiting == ['amr_01']                 # 충전기 3개 → 가장 높은 25 %가 기다린다
    assert not any(e.kind == 'cancel' for e in d.charge_events)


def test_at06_reservations_never_collide_and_cancel_is_idempotent():
    d = opp()
    # 두 로봇이 같은 충전기 옆: 서로 다른 충전기를 받는다. 예약 없이 c3 위에 선 로봇이 있으면 c3는 쓰지 않는다
    for now in (0.0, 6.0):
        d.update_robot(robot('amr_01', (2.0, -9.0), battery=50.0), '', now)
        d.update_robot(robot('amr_02', (2.0, -9.2), battery=55.0), '', now)
        d.update_robot(robot('amr_09', (6.0, -10.0), mode=CHARGING_MODE, battery=40.0), 'old_task', now)
        d.update_robot(robot('amr_05', (9.0, 0.0), battery=90.0), '', now)
        d.update_robot(robot('amr_06', (9.0, 1.0), battery=90.0), '', now)
    tick(d, 6.0)
    stations = sorted(s.station for s in d.sessions.values())
    assert stations == ['charger_c1', 'charger_c2']
    # 보내기 전 예약은 취소 명령 없이 지운다
    d2 = opp()
    robots_at(d2, [50.0, 60.0, 70.0, 80.0, 75.0], 6.0)
    d2.plan_charging(6.0)
    d2.assign(6.0)
    d2.plan_opportunity(6.0)                                   # 만들기만 하고 보내지 않음
    unsent = sorted(d2.sessions)
    d2.add_task(job('t1', (4.0, 0.0)), received_at=6.5)
    d2.add_task(job('t2', (4.0, 0.0)), received_at=6.5)
    d2.add_task(job('t3', (4.0, 0.0)), received_at=6.5)
    commands, cancels = tick(d2, 6.5)
    assert cancels == [] and any(e.kind == 'cancel_unsent' for e in d2.charge_events)
    assert len(set(unsent) - set(d2.tasks)) >= 1
    # 취소 ACK나 같은 최종 보고가 두 번 와도 장부가 바뀌지 않는다
    d3 = opp()
    _three_charging(d3)
    for i in (1, 2, 3):
        d3.add_task(job(f't{i}', (4.0, 0.0)), received_at=8.0)
    _, cancels = tick(d3, 8.0)
    assert d3.on_ack('amr_03', cancels[0].assignment_id, True, now=8.1) is False
    assert d3.on_status(cancels[0].task_id, 'amr_03', STATE_FAILED, ERROR_CANCELED, now=8.2) is True
    assert d3.on_status(cancels[0].task_id, 'amr_03', STATE_FAILED, ERROR_CANCELED, now=8.3) is False


def test_at07_unreachable_full_offline_estop_and_cooldown():
    d = opp()
    # 충전기까지 갈 배터리가 없다고 추정되면 보내지 않고 알린다 (100 m × 0.052 %/m = 5.2 % > 2 %)
    d.update_robot(robot('amr_01', (100.0, 0.0), battery=2.0), '', 6.0)
    # E-Stop·오류 로봇은 충전하러 보내지 않고 운영 가능으로 세지 않는다
    d.update_robot(robot('amr_02', (1.0, 0.0), mode=ESTOP_MODE, battery=15.0), '', 6.0)
    d.update_robot(robot('amr_03', (2.0, 0.0), mode=ERROR_MODE, battery=50.0), '', 6.0)
    # 상태가 끊긴 로봇도 마찬가지
    d.update_robot(robot('amr_04', (3.0, 0.0), battery=50.0), '', 0.0)
    tick(d, 6.0)
    assert d.sessions == {}
    assert [e.robot_id for e in d.charge_events if e.kind == 'unreachable'] == ['amr_01']
    # 충전기 3개가 모두 필수 충전 중이면 기회 충전 없이 기다린다
    d = opp()
    robots_at(d, [25.0, 24.0, 23.0, 22.0, 60.0], 6.0)
    tick(d, 6.0)
    assert opp_sessions(d) == [] and d.charge_slot_waiting == ['amr_01']
    # 취소한 로봇은 cooldown_s(15 s) 동안 다시 기회 충전에 들어가지 않는다
    d = opp()
    _three_charging(d)
    for i in (1, 2, 3):
        d.add_task(job(f't{i}', (4.0, 0.0)), received_at=8.0)
    _, cancels = tick(d, 8.0)
    d.on_status(cancels[0].task_id, 'amr_03', STATE_FAILED, ERROR_CANCELED, now=8.5)
    d.tasks.pop('t3')                                          # 그 사이 주문이 사라졌다
    d.update_robot(robot('amr_03', (6.0, -10.0), battery=72.0), '', 9.0)
    tick(d, 20.0 - 10.0)
    assert 'amr_03' not in opp_sessions(d)


def test_at09_full_charge_returns_or_goes_to_work_without_return():
    by_name = {s.name: s.xy for s in OPP_CHARGERS}
    for with_work in (False, True):
        d = opp(min_in_service=0, reserve_robots=0)              # 한 대로 보기 쉽게
        robots_at(d, [80.0], 6.0)
        tick(d, 6.0)
        (s,) = d.sessions.values()
        charging_now(d, 7.0)
        d.on_status(s.task_id, 'amr_01', STATE_COMPLETED, now=100.0)
        assert d.exiting == {'amr_01': s.station}                 # 출차 확인 전까지 충전기를 잡는다
        if with_work:
            d.add_task(job('t1', (2.0, -8.0)), received_at=100.0)
        assert tick(d, 100.0) == ([], [])                         # 아직 RobotState가 충전 중이면 아무것도 안 보낸다
        d.update_robot(robot('amr_01', by_name[s.station], battery=100.0), '', 100.5)
        commands, _ = tick(d, 100.5)
        if with_work:
            assert [c.task_id for c in commands] == ['t1']
            assert not any(t.info.task_type == TYPE_RETURN for t in d.tasks.values())
        else:
            assert [d.tasks[c.task_id].info.task_type for c in commands] == [TYPE_RETURN]
        # 위치가 반경을 벗어나야 충전기를 놓는다
        d.update_robot(robot('amr_01', (by_name[s.station][0], -9.0), battery=100.0), commands[0].task_id, 101.0)
        tick(d, 101.0)
        assert d.exiting == {}


def test_at09_charger_held_until_robot_physically_leaves():
    d = opp(min_in_service=0, reserve_robots=0)
    robots_at(d, [80.0], 6.0)
    tick(d, 6.0)
    (s,) = d.sessions.values()
    charging_now(d, 7.0)
    d.on_status(s.task_id, 'amr_01', STATE_COMPLETED, now=8.0)
    # 상태가 끊긴 채(마지막 위치 = 충전기)로도 그 충전기는 다른 로봇에게 가지 않는다
    for i, rid in enumerate(('amr_02', 'amr_03', 'amr_04'), start=1):
        d.update_robot(robot(rid, (float(i), 0.0), battery=25.0), '', 20.0)
    tick(d, 20.0)
    assert s.station not in {x.station for x in d.sessions.values()}
    assert d.charge_slot_waiting == ['amr_04']


def test_at10_cancel_without_final_status_quarantines_then_recovers():
    d = opp()
    _three_charging(d)
    for i in (1, 2, 3):
        d.add_task(job(f't{i}', (4.0, 0.0)), received_at=8.0)
    _, cancels = tick(d, 8.0)
    sent = 1
    now = 8.0
    while 'amr_03' not in d.quarantine:
        now += 1.0
        _, again = tick(d, now)
        sent += len(again)
        robots_at(d, [], now)
        d.update_robot(robot('amr_03', (6.0, -10.0), mode=CHARGING_MODE, battery=75.0), cancels[0].task_id, now)
    assert sent == 1 + d.config.max_resends + 1 and any(e.kind == 'cancel_timeout' for e in d.charge_events)
    assert d.tasks['t3'].assignee != 'amr_03'
    # 로봇이 그 작업 없이 IDLE을 보고하면(최종 보고 유실) 취소된 것으로 정리하고 다시 쓴다
    d.update_robot(robot('amr_03', (6.0, -10.0), battery=75.0), '', now + 0.5)
    assert 'amr_03' not in d.quarantine and cancels[0].task_id not in d.sessions
    assert any(e.kind == 'cancel_inferred' for e in d.charge_events)


def test_at10_restart_and_decentral_switch_never_double_book():
    # 서버 재시작: 장부는 비었지만 로봇이 옛 충전 작업으로 충전기 위에 있다 → 그 로봇의 장부를 다시 만들고
    # (11/30 정책 점검 1-다), 그 충전기를 다른 로봇에게 주지 않는다
    d = opp()
    d.update_robot(robot('amr_01', (2.0, -10.0), mode=CHARGING_MODE, battery=60.0), 'charge_amr_01_0007', 6.0)
    robots_at(d, [], 6.0)
    for i, rid in enumerate(('amr_02', 'amr_03', 'amr_04', 'amr_05'), start=2):
        d.update_robot(robot(rid, (float(i), 0.0), battery=50.0), '', 6.0)
    tick(d, 6.0)
    assert [(s.robot_id, s.reason) for s in d.sessions.values() if s.station == 'charger_c1'] == [
        ('amr_01', REASON_REQUIRED)]
    assert not any(s.cancel_assignment_id for s in d.sessions.values())
    # 분산 전환: 그 로봇의 충전 작업이 끝나기 전에는 충전기를 놓지 않고, 운영 가능으로 세지 않는다
    d = opp()
    _three_charging(d)
    d.set_robot_mode('amr_01', True)
    held = {s.station for s in d.sessions.values()}
    robots_at(d, [50.0, 60.0, 70.0, 25.0, 75.0], 8.0)
    tick(d, 8.0)
    assert held <= {s.station for s in d.sessions.values()}
    assert d.last_demand.operable == 4


def test_required_robot_gets_charger_from_opportunity_robot():
    # 충전기 3개를 기회 충전이 다 쓰는 중에 놀던 로봇이 30 % 밑 → 기회 충전 하나를 비켜 세우고, 그 로봇이
    # 충전기를 떠난 뒤 필수 충전을 보낸다
    d = opp()
    _three_charging(d)
    d.update_robot(robot('amr_04', (4.0, 0.0), battery=25.0), '', 8.0)
    _, cancels = tick(d, 8.0)
    assert len(cancels) == 1 and d.sessions[cancels[0].task_id].cancel_reason == CANCEL_REQUIRED_SLOT
    victim = d.sessions[cancels[0].task_id]
    d.on_status(victim.task_id, victim.robot_id, STATE_FAILED, ERROR_CANCELED, now=8.5)
    station_xy = next(s.xy for s in OPP_CHARGERS if s.name == victim.station)
    d.update_robot(robot(victim.robot_id, station_xy, battery=80.0), '', 9.0)
    d.update_robot(robot('amr_04', (4.0, 0.0), battery=25.0), '', 9.0)
    commands, cancels = tick(d, 9.0)
    # 비켜 준 로봇은 대기 위치로 가고, 아직 충전기 위라 필수 충전은 기다린다. 그 충전기가 곧 비니 다른 기회 충전은
    # 끊지 않는다 (#377 리뷰: 비켜 준 로봇이 충전기를 떠나기 전까지 tick마다 하나씩 더 끊었다)
    assert [d.tasks[c.task_id].info.task_type for c in commands] == [TYPE_RETURN]
    assert d.charge_slot_waiting == ['amr_04'] and cancels == []
    d.update_robot(robot(victim.robot_id, station_xy, mode=1, battery=80.0), commands[0].task_id, 9.6)
    d.update_robot(robot('amr_04', (4.0, 0.0), battery=25.0), '', 9.6)
    assert tick(d, 9.6)[1] == []
    assert sum(1 for s in d.sessions.values() if s.cancel_reason) == 0
    d.update_robot(robot(victim.robot_id, (station_xy[0], -8.0), battery=80.0), d.robots[victim.robot_id].task_id, 10.0)
    d.update_robot(robot('amr_04', (4.0, 0.0), battery=25.0), '', 10.0)
    commands, cancels = tick(d, 10.0)
    assert [(c.robot_id, d.sessions[c.task_id].reason) for c in commands] == [('amr_04', REASON_REQUIRED)]
    assert cancels == [] and len(opp_sessions(d)) == 2


def test_predicted_recall_respects_min_charge_but_urgent_does_not():
    d = opp(min_charge_s=30.0, reserve_robots=3)
    _three_charging(d)
    # 대기 작업 없이 예측만 늘었다 (예비 3대로 필요 대수 ↑): 충전 시작 30 s 전이면 회수하지 않는다
    _, cancels = tick(d, 8.0)
    assert cancels == []
    _, cancels = tick(d, 40.0)
    assert len(cancels) >= 1


def test_legacy_policy_never_touches_opportunity_state():
    d = charging(n=3)
    _five(d, [25.0, 12.0, 28.0, 18.0, 22.0])
    d.plan_charging(0.0)
    d.assign(0.0)
    assert d.plan_opportunity(0.0) == [] and d.sessions == {} and d.charge_cancels(0.0) == []
    # 수요 기록(λ)도 쌓지 않는다 (#377 리뷰: legacy에서 작업마다 하나씩 늘기만 했다)
    d.add_task(job('t1'), received_at=0.0)
    assert d.demand.rate(0.0) == 0.0


def test_no_recall_when_no_charging_robot_can_take_the_waiting_task():
    # 대기 작업이 너무 멀어 어느 로봇도 배터리가 모자라면, 맡지도 못할 기회 충전 로봇을 회수하지 않는다
    d = opp()
    _three_charging(d)
    # 최소 충전 시간(10 s)이 지난 뒤라 예측 회수 조건만으로는 막히지 않는다
    by_name = {s.name: s.xy for s in OPP_CHARGERS}
    for s in d.sessions.values():
        d.update_robot(robot(s.robot_id, by_name[s.station], mode=CHARGING_MODE, battery=90.0), s.task_id, 30.0)
    for rid in ('amr_04', 'amr_05'):
        d.update_robot(robot(rid, (float(rid[-1]), 0.0), battery=80.0), '', 30.0)
    d.add_task(job('far', (4.0, 0.0), dropoff=(2000.0, 0.0)), received_at=30.0)
    commands, cancels = tick(d, 30.0)
    assert commands == [] and cancels == [] and d.tasks['far'].assignee == ''
    assert d.last_demand.queued == 1 and d.last_demand.recalling == 0


# ---- 수시 충전 + 작업 중 배터리 부족 인터럽트 (#336·#377 합침) ----

def _opp_interrupt(**charge):
    charge = {'low_percent': 30.0, 'min_in_service': 2, **charge}
    return make(charging_enabled=True, energy_check=True, energy=OPP_ENERGY, min_battery_percent=20.0,
                interrupt_enabled=True, charge=ChargeConfig(policy='opportunity', **charge), chargers=OPP_CHARGERS,
                wait_stations=OPP_WAITS)


def _interrupted_delivery(d, rid, battery, now):
    """rid가 픽업 전 배송을 맡았다가 인터럽트 취소를 끝낸다 (작업은 큐로, 로봇은 충전하러 갈 차례)."""
    x, y = d.robots[rid].info.xy
    d.add_task(job('far', (x, y), dropoff=(x, 600.0)), received_at=now)     # 픽업은 rid 자리 (가장 가깝다)
    commands, _ = tick(d, now)
    (far,) = [c for c in commands if c.task_id == 'far']
    assert far.robot_id == rid
    d.on_ack(rid, far.assignment_id, True, now=now)
    d.on_status('far', rid, STATE_IN_PROGRESS, now=now, phase='move_to_pickup')
    d.update_robot(robot(rid, d.robots[rid].info.xy, mode=1, battery=battery), 'far', now)
    (cancel,) = d.interrupt_low_battery(now)
    d.on_status('far', rid, STATE_FAILED, ERROR_CANCELED, now=now + 0.5)
    d.update_robot(robot(rid, d.robots[rid].info.xy, battery=battery), '', now + 0.5)
    assert d.tasks['far'].state == STATE_PENDING and d.tasks['far'].interrupts == 1
    return cancel


def test_opportunity_interrupted_robot_opens_required_session_and_is_held_until_it_leaves():
    # #377 리뷰(지수 1·2): 수시 충전에서도 인터럽트 로봇이 충전을 받고, 그 충전은 장부(필수)로 열려 출차 확인을 탄다
    d = _opp_interrupt(min_in_service=0, reserve_robots=0)
    robots_at(d, [90.0], 6.0)
    _interrupted_delivery(d, 'amr_01', 40.0, 6.0)
    assert 'amr_01' in d._reserved()
    commands, _ = tick(d, 7.0)
    (s,) = d.sessions.values()
    assert (s.robot_id, s.reason) == ('amr_01', REASON_REQUIRED)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_01', s.task_id)]
    assert d._charge_now == set() and d.tasks['far'].assignee == ''
    charging_now(d, 8.0)
    d.on_status(s.task_id, 'amr_01', STATE_COMPLETED, now=20.0)
    assert d.exiting == {'amr_01': s.station}         # 충전기 위에 있으면 떠날 때까지 잡는다


def test_opportunity_interrupted_robot_takes_a_charger_from_opportunity_robot():
    # 충전기 3개를 기회 충전이 다 쓰는 중이면, 인터럽트 로봇에게 하나를 비켜 준다 (필수 충전과 같다)
    d = _opp_interrupt()
    _three_charging(d)
    _interrupted_delivery(d, 'amr_04', 45.0, 8.0)
    _, cancels = tick(d, 9.0)
    assert len(cancels) == 1 and d.sessions[cancels[0].task_id].cancel_reason == CANCEL_REQUIRED_SLOT
    assert d.charge_slot_waiting == ['amr_04']


def test_opportunity_interrupted_robot_is_not_counted_as_operable():
    # 충전하러 갈 차례인 인터럽트 로봇은 일을 받지 않으니 수요 계산의 운영 가능 대수에서 뺀다
    d = _opp_interrupt(min_in_service=0, reserve_robots=0)
    robots_at(d, [90.0, 90.0], 6.0)
    _interrupted_delivery(d, 'amr_01', 40.0, 6.0)
    d.update_robot(robot('amr_01', (1.0, 0.0), mode=1, battery=40.0), '', 6.8)   # 아직 IDLE 보고 전
    tick(d, 7.0)
    assert d.last_demand.operable == 1


def test_opportunity_never_stops_charging_by_peak_rule():
    # #377 리뷰(지수 6): opportunity는 고정 피크를 받지 않아 stop_charging이 취소를 만들지 않는다 (회수는 charge_cancels만)
    d = opp()
    _three_charging(d)
    for s in d.sessions.values():
        d.update_robot(robot(s.robot_id, (0.0, -10.0), mode=CHARGING_MODE, battery=99.0), s.task_id, 30.0)
    d.plan_charging(30.0, 30.0)
    assert d.stop_charging(30.0) == []


def test_no_predicted_recall_for_a_task_only_busy_robots_can_take():
    # #377 리뷰(민지 2): 충전 중인 로봇은 못 하고(에너지) 일하는 로봇만 나중에 할 수 있는 대기 작업은 필요 대수에 세지 않는다.
    # 세면 기회 충전을 끊은 로봇이 그 작업도 못 맡고 자리(slots)도 없어 50 %로 서 있었다
    d = opp(reserve_robots=0)
    robots_at(d, [50.0, 50.0, 90.0, 90.0, 90.0], 6.0)
    tick(d, 6.0)
    assert opp_sessions(d) == ['amr_01', 'amr_02']
    charging_now(d, 7.0)
    for i in (3, 4, 5):
        d.add_task(job(f'w{i}', (float(i), 0.0), dropoff=(float(i), 5.0)), received_at=8.0)
    commands, _ = tick(d, 8.0)
    assert sorted(c.robot_id for c in commands) == ['amr_03', 'amr_04', 'amr_05']
    for c in commands:
        d.on_ack(c.robot_id, c.assignment_id, True, now=8.0)
        d.on_status(c.task_id, c.robot_id, STATE_IN_PROGRESS, now=8.0, phase='move_to_pickup')
    by_name = {s.name: s.xy for s in OPP_CHARGERS}
    for s in d.sessions.values():
        d.update_robot(robot(s.robot_id, by_name[s.station], mode=CHARGING_MODE, battery=50.0), s.task_id, 30.0)
    for c in commands:
        d.update_robot(robot(c.robot_id, (4.0, 2.0), mode=1, battery=90.0), c.task_id, 30.0)
    # 50 %로는 못 가고(약 65 % 필요) 90 % 로봇은 갈 수 있는 먼 작업
    d.add_task(job('far', (4.0, 0.0), dropoff=(600.0, 0.0)), received_at=30.0)
    commands, cancels = tick(d, 30.0)
    assert commands == [] and cancels == [] and opp_sessions(d) == ['amr_01', 'amr_02']
    assert (d.last_demand.queued, d.last_demand.servable, d.last_demand.required) == (1, 0, 3)


# ---- 경로 시간 비용 route_time (명세 C.2) ----

import numpy as np  # noqa: E402
from amr_fleet_core.assignment.route import RoutePlanner  # noqa: E402
from amr_fleet_core.walkable import OccupancyMap  # noqa: E402


def corridor_planner(walls=()):
    free = np.ones((80, 400), dtype=bool)          # 20 x 4 m, 0.05 m
    for x0, x1, y0, y1 in walls:
        free[int(y0 / 0.05):int(y1 / 0.05), int(x0 / 0.05):int(x1 / 0.05)] = False
    return RoutePlanner(OccupancyMap(0.05, (0.0, 0.0), free), clearance_m=0.3, speed_mps=0.5)


def route_dispatcher(walls=()):
    d = make(cost_fn='route_time')
    d.set_route_planner(corridor_planner(walls))
    d.update_robot(robot('A', (2.0, 2.0)), '', 0.0)
    d.update_robot(robot('B', (19.0, 2.0)), '', 0.0)
    d.add_task(TaskInfo(task_id='t', task_type=0, dropoff_xy=(10.0, 0.5), pickup_xy=(10.0, 2.0), priority=0,
                        created=0.0))
    return d


def test_route_time_follows_congestion_and_logs_cost_in_seconds():
    d = route_dispatcher()
    commands, rows = d.assign(0.0)
    assert [(c.robot_id, r.cost_fn) for c, r in zip(commands, rows)] == [('A', 'route_time')]
    assert rows[0].cost == pytest.approx(16.0 + 3.0, abs=1.5)        # 8 m + 1.5 m / 0.5 m/s
    d = route_dispatcher()
    d.set_congestion([((3.0, 9.0, 0.0, 4.0), 1.0)], 0.0)
    commands, _ = d.assign(0.0)
    assert [c.robot_id for c in commands] == ['B']                      # 짧지만 혼잡한 A 대신 B
    # 혼잡도가 오래되면(3 s) 혼잡 없이 경로 시간만 본다
    d = route_dispatcher()
    d.set_congestion([((3.0, 9.0, 0.0, 4.0), 1.0)], 0.0)
    d.update_robot(robot('A', (2.0, 2.0)), '', 10.0)
    d.update_robot(robot('B', (19.0, 2.0)), '', 10.0)
    commands, _ = d.assign(10.0)
    assert [c.robot_id for c in commands] == ['A']


def test_route_time_excludes_unreachable_and_adds_exit_time():
    # A 쪽이 벽으로 막혔다: A는 후보에서 빠지고 B가 맡는다
    d = route_dispatcher(walls=[(4.0, 4.4, 0.0, 4.0)])
    commands, _ = d.assign(0.0)
    assert [c.robot_id for c in commands] == ['B']
    # 출차 중인 로봇은 충전기에서 빠져나오는 시간(charge.exit_s)을 더한다
    d = route_dispatcher()
    d.exiting['A'] = 'charger_c1'
    name, cost = d._current_cost_fn(0.0)
    task = d.tasks['t'].info
    plain = route_dispatcher()._current_cost_fn(0.0)[1]
    assert name == 'route_time' and cost(d.robots['A'].info, task) == pytest.approx(
        plain(d.robots['A'].info, task) + d.config.charge.exit_s)


def test_route_time_without_map_falls_back_to_euclidean():
    d = make(cost_fn='route_time')
    d.update_robot(robot('A', (0.0, 0.0)), '', 0.0)
    d.add_task(task('t1', (3.0, 0.0)))
    _, rows = d.assign(0.0)
    assert rows[0].cost_fn == 'euclidean'


def test_route_time_warns_when_no_candidate_can_reach_a_task_rate_limited():
    # 벽으로 A만 막혔다 (#379 리뷰 1: 경로 없음은 조용히 큐에 남았다)
    d = make(cost_fn='route_time')
    d.set_route_planner(corridor_planner(walls=[(4.0, 4.4, 0.0, 4.0)]))
    d.update_robot(robot('A', (2.0, 2.0)), '', 0.0)
    d.add_task(TaskInfo(task_id='t', task_type=0, dropoff_xy=(10.0, 0.5), pickup_xy=(10.0, 2.0), priority=0,
                        created=0.0))
    commands, _ = d.assign(0.0)
    assert commands == [] and d.tasks['t'].assignee == ''
    assert [(e.kind, e.task_id) for e in d.route_events] == [('unreachable', 't')]
    assert '후보 1대 모두' in d.route_events[0].detail
    # 같은 작업은 30 s에 한 번
    d.route_events.clear()
    d.update_robot(robot('A', (2.0, 2.0)), '', 10.0)
    d.assign(10.0)
    assert d.route_events == []
    d.update_robot(robot('A', (2.0, 2.0)), '', 31.0)
    d.assign(31.0)
    assert [(e.kind, e.task_id) for e in d.route_events] == [('unreachable', 't')]
    # 통행 칸에서 snap_m 넘게 떨어진 로봇은 이름을 적는다
    d = make(cost_fn='route_time')
    d.set_route_planner(corridor_planner())
    d.update_robot(robot('C', (10.0, 30.0)), '', 0.0)
    d.add_task(TaskInfo(task_id='t', task_type=2, dropoff_xy=(10.0, 2.0), priority=0, created=0.0))
    d.assign(0.0)
    assert len(d.route_events) == 1 and d.route_events[0].detail.endswith('떨어진 로봇: C)')
    # 작업 자체의 구간이 끊겼으면 그 까닭 (픽업 → 배달지)
    d = make(cost_fn='route_time')
    d.set_route_planner(corridor_planner(walls=[(9.8, 10.2, 0.0, 4.0)]))
    d.update_robot(robot('A', (2.0, 2.0)), '', 0.0)
    d.add_task(TaskInfo(task_id='t', task_type=0, dropoff_xy=(15.0, 2.0), pickup_xy=(5.0, 2.0), priority=0,
                        created=0.0))
    d.assign(0.0)
    assert '픽업 (5.00, 2.00) → 배달지 (15.00, 2.00) 경로가 없다' in d.route_events[0].detail


def test_route_time_does_not_warn_when_robots_are_just_busy():
    # 로봇이 모자라 남은 작업은 경로가 있으니 경고하지 않는다
    d = route_dispatcher()
    d.add_task(TaskInfo(task_id='u', task_type=2, dropoff_xy=(12.0, 2.0), priority=0, created=0.0))
    d.add_task(TaskInfo(task_id='v', task_type=2, dropoff_xy=(14.0, 2.0), priority=0, created=0.0))
    commands, _ = d.assign(0.0)
    assert len(commands) == 2 and d.route_events == []


def test_route_time_reports_straight_line_fallbacks_rate_limited():
    # 계산 한도 0: 모든 구간을 직선 시간으로 대신한다. 배정은 되고 경고 한 줄 (누적 수)
    d = make(cost_fn='route_time', route_budget_s=0.0)
    d.set_route_planner(corridor_planner())
    d.update_robot(robot('A', (2.0, 2.0)), '', 0.0)
    d.add_task(TaskInfo(task_id='t', task_type=2, dropoff_xy=(12.0, 2.0), priority=0, created=0.0))
    commands, rows = d.assign(0.0)
    assert [c.robot_id for c in commands] == ['A'] and rows[0].cost == pytest.approx(10.0 / 0.5)
    assert [e.kind for e in d.route_events] == ['fallback'] and d.route_events[0].detail.startswith('1구간')
    d.route_events.clear()
    for k, now in enumerate((5.0, 40.0)):
        d.update_robot(robot('A', (2.0, 2.0)), '', now)
        d.update_robot(robot(f'B{k}', (3.0, 2.0)), '', now)
        d.add_task(TaskInfo(task_id=f't{k}', task_type=2, dropoff_xy=(12.0, 2.0), priority=0, created=now))
        d.assign(now)
    # 5 s 것은 30 s 안이라 묶였다가 40 s에 같이 센다
    assert [e.kind for e in d.route_events] == ['fallback'] and d.route_events[0].detail.startswith('2구간')


# ---- 바쁠 때 필수 충전 끝내기 (busy_target_percent) ----

def _three_required_charging(d, now=7.0):
    """amr_01~03이 필수 충전(25 %)을 받아 충전 중, amr_04·05는 일하는 중."""
    robots_at(d, [25.0, 25.0, 25.0, 90.0, 90.0], 6.0)
    for i in (4, 5):
        d.add_task(job(f'w{i}', (float(i), 0.0), dropoff=(float(i), 5.0)), received_at=6.0)
    commands, _ = tick(d, 6.0)
    for c in commands:
        d.on_ack(c.robot_id, c.assignment_id, True, now=6.0)
        if c.task_id.startswith('w'):
            d.on_status(c.task_id, c.robot_id, STATE_IN_PROGRESS, now=6.0, phase='move_to_pickup')
            d.update_robot(robot(c.robot_id, (float(c.robot_id[-1]), 2.0), mode=1, battery=90.0), c.task_id, 6.0)
    assert sorted(s.robot_id for s in d.sessions.values() if s.reason == REASON_REQUIRED) == ['amr_01', 'amr_02', 'amr_03']
    charging_now(d, now)


def _charged_to(d, batteries, now):
    by_name = {s.name: s.xy for s in OPP_CHARGERS}
    for s in d.sessions.values():
        b = batteries[s.robot_id]
        d.update_robot(robot(s.robot_id, by_name[s.station], mode=CHARGING_MODE, battery=b), s.task_id, now)
    for rid in ('amr_04', 'amr_05'):
        r = d.robots[rid]
        d.update_robot(robot(rid, r.info.xy, mode=1, battery=88.0), r.task_id, now)


def test_busy_recalls_required_charging_above_busy_target_when_work_waits():
    # 일하지 않는 로봇이 없는데 작업이 기다리면, 60 % 넘게 충전한 필수 충전을 배터리 높은 순으로 대기 작업 수만큼 돌린다
    from amr_fleet_manager.dispatcher import CANCEL_BUSY_TARGET
    d = opp(busy_target_percent=60.0)
    _three_required_charging(d)
    _charged_to(d, {'amr_01': 65.0, 'amr_02': 70.0, 'amr_03': 55.0}, 60.0)
    d.add_task(job('t1', (1.0, 0.0)), received_at=60.0)
    _, cancels = tick(d, 60.0)
    assert [(c.robot_id, d.sessions[c.task_id].cancel_reason) for c in cancels] == [('amr_02', CANCEL_BUSY_TARGET)]
    # 그 로봇이 취소를 끝내고 IDLE이 되면 대기 작업을 맡는다
    d.on_status(cancels[0].task_id, 'amr_02', STATE_FAILED, ERROR_CANCELED, now=60.5)
    d.update_robot(robot('amr_02', (4.0, -10.0), battery=70.0), '', 61.0)
    commands, cancels = tick(d, 61.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_02', 't1')] and cancels == []


def test_busy_target_off_or_not_reached_keeps_required_charging():
    for target, batteries in ((0.0, {'amr_01': 90.0, 'amr_02': 90.0, 'amr_03': 90.0}),
                              (60.0, {'amr_01': 55.0, 'amr_02': 59.0, 'amr_03': 40.0})):
        d = opp(busy_target_percent=target)
        _three_required_charging(d)
        _charged_to(d, batteries, 60.0)
        d.add_task(job('t1', (1.0, 0.0)), received_at=60.0)
        assert tick(d, 60.0)[1] == []


def test_busy_target_not_used_without_waiting_work():
    # 대기 작업이 없으면(예측만) 필수 충전은 끊지 않는다 (100 %까지)
    d = opp(busy_target_percent=60.0, reserve_robots=3)
    _three_required_charging(d)
    _charged_to(d, {'amr_01': 80.0, 'amr_02': 80.0, 'amr_03': 80.0}, 60.0)
    assert tick(d, 60.0)[1] == []


def test_busy_target_must_be_above_low_percent():
    with pytest.raises(ValueError):
        ChargeConfig(policy='opportunity', low_percent=30.0, busy_target_percent=25.0)


# ---- 배달 뒤 복귀 (idle_return_s), 서 있는 로봇의 정차 자리 (standing_radius_m) ----

WAITS = (Station('wait_1', (20.0, 1.0)), Station('wait_2', (20.0, 2.0)))


def _delivered(d, robot_id='amr_01', xy=(50.0, 50.0), at=0.0, task_id='t1'):
    """robot_id가 task_id를 맡아 at에 xy(하역 자리)에서 끝냈다."""
    d.update_robot(robot(robot_id), '', at)
    d.add_task(task(task_id))
    d.assign(at)
    assert d.tasks[task_id].assignee == robot_id
    d.on_status(task_id, robot_id, STATE_COMPLETED, now=at)
    d.update_robot(robot(robot_id, xy), '', at)


def test_idle_return_sends_robot_to_wait_station_after_delay():
    # 11/30 restaurant_soak: 배달을 끝낸 로봇이 다음 작업까지 테이블 앞에 서 있었다 (충전 뒤에만 돌아갔다).
    # 자동 충전을 꺼도 돌아간다
    d = make(idle_return_s=10.0, wait_stations=WAITS)
    _delivered(d)
    d.update_robot(robot('amr_01', (50.0, 50.0)), '', 9.0)
    assert d.plan_charging(9.0) == []
    d.update_robot(robot('amr_01', (50.0, 50.0)), '', 10.0)
    ret = d.plan_charging(10.0)
    assert [(o.robot_id, o.task_type, o.station) for o in ret] == [('amr_01', TYPE_RETURN, 'wait_2')]
    commands, _ = d.assign(10.0)
    assert [c.task_id for c in commands] == [ret[0].task_id]
    # 돌아간 뒤에는 다시 내지 않는다
    d.on_status(ret[0].task_id, 'amr_01', STATE_COMPLETED, now=30.0)
    d.update_robot(robot('amr_01', (20.0, 2.0)), '', 60.0)
    assert d.plan_charging(60.0) == []


def test_return_waits_while_robot_is_in_error_mode_then_goes():
    # 12/4 상태표 §8: 고장 모드(MODE_ERROR: 구역 후진 한도·위치 잃음, 스스로 풀림)인 로봇에게 복귀를 내면 거절 → 다시 냄을
    # tick마다 되풀이했다. 풀릴 때까지 기다렸다가 한 번 낸다
    from amr_fleet_core.assignment.types import MODE_ERROR
    d = make(idle_return_s=10.0, wait_stations=WAITS)
    _delivered(d)
    d.update_robot(robot('amr_01', (50.0, 50.0), mode=MODE_ERROR), '', 10.0)
    assert d.plan_charging(10.0) == []
    d.update_robot(robot('amr_01', (50.0, 50.0), mode=MODE_ERROR), '', 30.0)
    assert d.plan_charging(30.0) == []
    d.update_robot(robot('amr_01', (50.0, 50.0)), '', 31.0)
    ret = d.plan_charging(31.0)
    assert [(o.robot_id, o.task_type, o.station) for o in ret] == [('amr_01', TYPE_RETURN, 'wait_2')]


def test_idle_return_off_by_default_and_without_wait_stations():
    for d in (make(wait_stations=WAITS), make(idle_return_s=10.0)):
        _delivered(d)
        d.update_robot(robot('amr_01', (50.0, 50.0)), '', 100.0)
        assert d.plan_charging(100.0) == []


def test_idle_return_not_sent_if_robot_got_a_task_or_never_worked():
    d = make(idle_return_s=10.0, wait_stations=WAITS)
    _delivered(d)
    # 시작 자리에서 한 번도 일하지 않은 로봇은 보내지 않는다 (시연 장면의 입구 옆·매장 앞 로봇)
    d.update_robot(robot('amr_02', (5.0, 5.0)), '', 20.0)
    # 그 사이 새 작업을 받은 로봇도 보내지 않는다
    d.add_task(task('t2', (49.0, 50.0)))
    d.update_robot(robot('amr_01', (50.0, 50.0)), '', 20.0)
    d.assign(20.0)
    assert d.tasks['t2'].assignee == 'amr_01'
    assert d.plan_charging(20.0) == []


def test_idle_return_skips_robot_already_at_a_wait_station():
    d = make(idle_return_s=10.0, wait_stations=WAITS)
    _delivered(d, xy=(20.0, 1.2))
    d.update_robot(robot('amr_01', (20.0, 1.2)), '', 20.0)
    assert d.plan_charging(20.0) == []


def test_idle_return_waits_for_a_free_wait_station():
    d = make(idle_return_s=10.0, wait_stations=WAITS[:1])
    _delivered(d)
    d.update_robot(robot('amr_02', (20.0, 1.0)), '', 20.0)     # wait_1에 서 있다
    d.update_robot(robot('amr_01', (50.0, 50.0)), '', 20.0)
    assert d.plan_charging(20.0) == []
    d.update_robot(robot('amr_02', (0.0, 0.0)), '', 21.0)      # 비켰다
    d.update_robot(robot('amr_01', (50.0, 50.0)), '', 21.0)
    assert [(o.robot_id, o.station) for o in d.plan_charging(21.0)] == [('amr_01', 'wait_1')]


def test_task_to_a_stop_where_another_robot_stands_is_held():
    # 11/30 restaurant_soak c02: 배달을 끝내고 서 있는 4호의 자리로 3호를 보내, 3호가 4호를 테이블로 0.37 m 밀었다
    d = make(standing_radius_m=0.5)
    d.update_robot(robot('amr_04', (50.0, 50.4)), '', 0.0)     # 하역 자리 (50, 50)에서 0.4 m: 서 있다
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_04', (50.0, 50.4), mode=BUSY), '', 0.0)
    d.robots['amr_04'].info = robot('amr_04', (50.0, 50.4), battery=10.0)   # 배터리가 낮아 후보가 아니다
    d.add_task(task('t1'))
    commands, rows = d.assign(0.0)
    assert commands == [] and [r.robot_id for r in rows] == ['']
    # 서 있던 로봇이 떠나면 풀린다
    d.update_robot(robot('amr_04', (40.0, 40.0), battery=10.0), '', 1.0)
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 1.0)
    commands, _ = d.assign(1.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_03', 't1')]


def test_standing_robot_itself_can_take_the_task_at_its_stop():
    d = make(standing_radius_m=0.5)
    d.update_robot(robot('amr_04', (50.0, 50.0)), '', 0.0)     # 하역 자리에 서 있다 (픽업에서는 멀다)
    d.update_robot(robot('amr_03', (1.0, 0.0)), '', 0.0)       # 픽업에서 1 m: 더 가깝지만 하역 자리가 막혀 못 맡는다
    d.add_task(task('t1'))
    commands, _ = d.assign(0.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_04', 't1')]


def test_task_waits_while_pickup_and_dropoff_are_both_stood_on_by_different_robots():
    # 복귀를 끈 채(idle_return_s 0) 픽업 자리와 하역 자리에 서로 다른 로봇이 서 있으면 둘 다 못 맡는다. 한쪽이 떠나야 풀린다
    d = make(standing_radius_m=0.5)
    d.update_robot(robot('amr_04', (50.0, 50.0)), '', 0.0)
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    assert d.assign(0.0)[0] == []
    d.update_robot(robot('amr_04', (20.0, 1.0)), '', 1.0)
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 1.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(1.0)[0]] == [('amr_03', 't1')]


def test_standing_check_off_by_default_and_ignores_busy_or_stale_robots():
    d = make()
    d.update_robot(robot('amr_04', (50.0, 50.0), battery=10.0), '', 0.0)
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    assert [(c.robot_id, c.task_id) for c in d.assign(0.0)[0]] == [('amr_03', 't1')]
    # 오래 소식이 없는 로봇의 옛 위치로는 막지 않는다
    d = make(standing_radius_m=0.5)
    d.update_robot(robot('amr_04', (50.0, 50.0), battery=10.0), '', 0.0)
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 10.0)
    d.add_task(task('t1'))
    assert [(c.robot_id, c.task_id) for c in d.assign(10.0)[0]] == [('amr_03', 't1')]


def test_negative_standing_radius_and_idle_return_rejected():
    with pytest.raises(ValueError):
        make(standing_radius_m=-0.1)
    with pytest.raises(ValueError):
        make(idle_return_s=-1.0)


# ---- 서 있는 로봇 바로 비키기, 복귀 중 호출, 갇힌 로봇 ----

def _on(**kwargs):
    return make(standing_radius_m=0.5, idle_return_s=10.0, wait_stations=WAITS, **kwargs)


def test_robot_standing_on_dropoff_is_sent_away_at_once_and_pickup_stander_takes_the_task():
    # 픽업 자리에 A, 하역 자리에 B: B를 기다리지 않고 바로 대기 위치로 보내고, A가 그 자리에서 맡는다
    d = _on()
    d.update_robot(robot('amr_a', (0.0, 0.0)), '', 0.0)
    d.update_robot(robot('amr_b', (50.0, 50.0)), '', 0.0)
    d.add_task(task('t1'))
    assert d.plan_charging(0.0) == []
    commands, _ = d.assign(0.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_a', 't1')]
    ret = d.plan_charging(0.1)
    assert [(o.robot_id, o.task_type) for o in ret] == [('amr_b', TYPE_RETURN)]
    assert [c.task_id for c in d.assign(0.1)[0]] == [ret[0].task_id]


def test_pickup_stander_that_cannot_take_the_task_is_sent_away_too():
    d = _on()
    d.update_robot(robot('amr_a', (0.0, 0.0), battery=10.0), '', 0.0)     # 픽업 자리, 배터리 하한 밑이라 못 맡는다
    d.update_robot(robot('amr_c', (5.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    assert d.assign(0.0)[0] == []                                         # 이번에는 아무도 못 맡는다
    assert [o.robot_id for o in d.plan_charging(0.1)] == ['amr_a']
    # 비키라고 한 로봇의 자리는 더 막힌 것으로 보지 않는다
    commands, _ = d.assign(0.1)
    assert sorted((c.robot_id, c.task_id) for c in commands) == [('amr_a', 'return_amr_a_0001'), ('amr_c', 't1')]


def _returning(d, robot_id='amr_01', at=0.0):
    """robot_id가 배달을 끝내고 idle_return_s 뒤 대기 위치로 떠났다. 복귀 task_id."""
    _delivered(d, robot_id, at=at)
    d.update_robot(robot(robot_id, (50.0, 50.0)), '', at + 10.0)
    ret = d.plan_charging(at + 10.0)
    assert [(o.robot_id, o.task_type) for o in ret] == [(robot_id, TYPE_RETURN)]
    d.assign(at + 10.0)
    d.on_status(ret[0].task_id, robot_id, STATE_IN_PROGRESS, now=at + 10.0)
    d.update_robot(robot(robot_id, (40.0, 40.0), mode=BUSY), ret[0].task_id, at + 11.0)
    return ret[0].task_id


def test_returning_robot_is_recalled_when_queue_has_more_tasks_than_free_robots():
    d = _on()
    ret = _returning(d)
    assert d.recall_returns(11.0) == []                                   # 큐가 비었으면 그대로 돌아간다
    d.add_task(task('t2'))
    assert d.assign(11.0)[0] == []                                        # 돌아가는 중이라 아직 못 맡는다
    recall = d.recall_returns(11.0)
    assert [(c.robot_id, c.task_id, c.first) for c in recall] == [('amr_01', ret, True)]
    assert d.recall_returns(11.5) == []                                   # 재전송 간격 전
    assert [(c.assignment_id, c.first) for c in d.recall_returns(12.0)] == [(recall[0].assignment_id, False)]
    # 취소 완료: 로봇이 비고 그 작업을 맡는다. 끊긴 복귀는 다시 하지 않는다
    d.on_status(ret, 'amr_01', STATE_FAILED, error_code=ERROR_CANCELED, now=12.5)
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 12.5)
    assert d.tasks[ret].state == STATE_FAILED and d.stuck_robots() == {}
    assert [(c.robot_id, c.task_id) for c in d.assign(12.5)[0]] == [('amr_01', 't2')]
    assert d.recall_returns(13.0) == []


def test_returning_robot_not_recalled_when_a_free_robot_can_take_the_task():
    d = _on()
    _returning(d)
    d.update_robot(robot('amr_02', (0.0, 0.0)), '', 11.0)
    d.add_task(task('t2'))
    assert d.recall_returns(11.0) == []


def test_recalled_robot_without_a_task_goes_back_after_the_delay():
    d = _on()
    ret = _returning(d)
    d.add_task(task('t2'))
    d.recall_returns(11.0)
    d.update_robot(robot('amr_02', (0.0, 0.0)), '', 12.0)                 # 그 사이 다른 로봇이 그 작업을 맡았다
    assert [(c.robot_id, c.task_id) for c in d.assign(12.0)[0]] == [('amr_02', 't2')]
    d.on_status(ret, 'amr_01', STATE_FAILED, error_code=ERROR_CANCELED, now=12.5)
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 22.0)
    assert d.plan_charging(22.0) == []
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 22.5)
    assert [(o.robot_id, o.task_type) for o in d.plan_charging(22.5)] == [('amr_01', TYPE_RETURN)]


def test_route_time_does_not_recall_or_count_a_robot_that_has_no_path_to_the_task():
    # route_time: 경로가 없는 작업 때문에 복귀 중인 로봇을 부르면 그 작업을 못 맡고 다시 복귀 → 부름을 되풀이한다.
    # 회수·수시 충전 수요의 "맡을 수 있나"도 assign()과 같이 경로를 본다 (#379 rebase 뒤 새 눈 검토)
    d = _on(cost_fn='route_time')
    ret = _returning(d)
    d.set_route_planner(corridor_planner(walls=[(9.8, 10.2, 0.0, 4.0)]))     # x 10에서 끊긴 두 방
    d.update_robot(robot('amr_01', (2.0, 2.0), mode=BUSY), ret, 11.0)        # 서쪽 방에서 돌아가는 중
    east = TaskInfo(task_id='east', task_type=0, dropoff_xy=(15.0, 1.0), pickup_xy=(15.0, 2.0), priority=0,
                    created=0.0)
    west = TaskInfo(task_id='west', task_type=0, dropoff_xy=(5.0, 1.0), pickup_xy=(5.0, 2.0), priority=0,
                    created=0.0)
    d.add_task(east)
    assert d.recall_returns(11.0) == []
    feasible = d._feasible_fn(11.0)
    assert not feasible(d.robots['amr_01'].info, east) and feasible(d.robots['amr_01'].info, west)
    d.add_task(west)
    assert [(c.robot_id, c.task_id) for c in d.recall_returns(11.5)] == [('amr_01', ret)]


def test_robot_on_its_way_to_charge_is_never_recalled():
    d = make(standing_radius_m=0.5, idle_return_s=10.0, wait_stations=WAITS, charging_enabled=True,
             chargers=(Station('charger_c1', (0.0, -10.0)),), charge=ChargeConfig(low_percent=30.0))
    d.update_robot(robot('amr_01', (2.0, -10.0), battery=25.0), '', 0.0)
    charge = d.plan_charging(0.0)[0]
    d.assign(0.0)
    d.on_status(charge.task_id, 'amr_01', STATE_IN_PROGRESS, now=0.0)
    d.add_task(task('t1'))
    assert d.assign(1.0)[0] == [] and d.recall_returns(1.0) == []


def test_robot_whose_return_failed_is_stuck_and_gets_no_tasks_until_it_moves():
    # 11/30 restaurant_soak: 테이블에 붙어 못 움직이는 로봇이 배달을 계속 받아 주행 실패가 183건 쌓였다
    d = _on()
    ret = _returning(d)
    d.on_status(ret, 'amr_01', STATE_FAILED, now=20.0)                    # 첫 실패는 같은 로봇에게 다시 낸다
    d.update_robot(robot('amr_01', (50.0, 50.2)), '', 20.0)
    assert [c.task_id for c in d.assign(20.0)[0]] == [ret] and d.stuck_robots() == {}
    d.on_status(ret, 'amr_01', STATE_FAILED, now=30.0)
    assert d.stuck_robots() == {'amr_01': (50.0, 50.2)}
    d.update_robot(robot('amr_01', (50.0, 50.2)), '', 30.0)
    d.update_robot(robot('amr_02', (0.0, 0.0)), '', 30.0)
    d.add_task(replace(task('t2', (49.0, 50.0)), dropoff_xy=(30.0, 30.0)))    # 갇힌 로봇 1 m 옆에서 픽업
    assert [(c.robot_id, c.task_id) for c in d.assign(30.0)[0]] == [('amr_02', 't2')]
    # 갇힌 로봇이 선 자리를 쓰는 작업은 아무에게도 맡기지 않고, 그 로봇을 또 비키라고 하지도 않는다
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 30.0)
    d.add_task(task('t3', (10.0, 10.0)))                                  # 하역 (50, 50): 갇힌 로봇에서 0.2 m
    assert d.assign(30.0)[0] == [] and d.plan_charging(31.0) == []
    # 0.5 m 넘게 움직이면 다시 후보다
    d.update_robot(robot('amr_01', (48.0, 50.0)), '', 31.0)
    d.update_robot(robot('amr_03', (0.0, 0.0)), '', 31.0)
    assert d.stuck_robots() == {}
    assert [c.task_id for c in d.assign(31.0)[0]] == ['t3']


def _fail_delivery(d, robot_id, now):
    """robot_id가 방금 받은 배송을 시작했다가 실패했다고 보고한다. 그 task_id."""
    task_id = d.robots[robot_id].task_id
    assert task_id, d.robots[robot_id]
    d.on_status(task_id, robot_id, STATE_IN_PROGRESS, now=now)
    d.on_status(task_id, robot_id, STATE_FAILED, now=now)
    return task_id


def test_robot_failing_deliveries_in_one_place_with_a_backlog_is_stuck_after_three():
    # 11/30 restaurant_soak 4호: 큐가 밀려 있어 실패한 로봇이 10 s 안에 다음 배송을 받았다. 복귀가 나가지 않아 복귀 실패
    # 판정에 안 걸리고 76건을 받아 모두 실패했다 (#394 리뷰)
    d = _on(stuck_after_failures=3)
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 0.0)
    for i in range(6):
        d.add_task(replace(task(f't{i}', (10.0 + i, 0.0), created=float(i)), dropoff_xy=(30.0 + 2 * i, 0.0)))
    failed = []
    for step in range(3):
        now = 5.0 * step
        d.update_robot(robot('amr_01', (8.5 + 0.05 * step, -4.2)), '', now)   # 조금씩 밀려도 같은 자리
        assert d.plan_charging(now) == []                                      # 복귀는 나가지 않는다 (10 s 전에 또 받는다)
        d.assign(now)
        assert d.stuck_robots() == {}
        failed.append(_fail_delivery(d, 'amr_01', now + 1.0))
    assert d.stuck_robots() == {'amr_01': (8.6, -4.2)}
    assert failed == ['t0', 't0', 't1']                                        # t0은 재시도 한 번 뒤 실패로 남는다
    d.update_robot(robot('amr_01', (8.6, -4.2)), '', 20.0)
    assert d.assign(20.0)[0] == [] and d.plan_charging(31.0) == []             # 배송도 복귀도 주지 않는다
    # 다른 로봇은 밀린 작업을 받는다. 갇힌 로봇은 0.5 m 넘게 움직이면 다시 후보다
    d.update_robot(robot('amr_02', (0.0, 0.0)), '', 32.0)
    assert [c.robot_id for c in d.assign(32.0)[0]] == ['amr_02']
    d.update_robot(robot('amr_01', (9.5, -4.2)), '', 33.0)
    assert d.stuck_robots() == {}
    assert [c.robot_id for c in d.assign(33.0)[0]] == ['amr_01']


def _step(d, xy, now):
    """amr_01이 xy에서 now에 살아 있고(robot_timeout_s), 큐에서 다음 배송을 받는다."""
    d.update_robot(robot('amr_01', xy), '', now)
    d.assign(now)


def test_failure_streak_restarts_after_a_completion_or_a_move_and_ignores_cancels():
    d = _on(stuck_after_failures=3)
    here = (8.5, -4.2)
    for i in range(8):
        d.add_task(replace(task(f't{i}', (10.0 + i, 0.0), created=float(i)), dropoff_xy=(30.0 + 2 * i, 0.0)))
    _step(d, here, 0.0)
    _fail_delivery(d, 'amr_01', 1.0)
    _step(d, here, 2.0)
    _fail_delivery(d, 'amr_01', 3.0)                                           # 두 번 실패
    _step(d, here, 4.0)
    d.on_status(d.robots['amr_01'].task_id, 'amr_01', STATE_COMPLETED, now=5.0)    # 완료: 다시 센다
    _step(d, here, 6.0)
    _fail_delivery(d, 'amr_01', 7.0)
    _step(d, here, 8.0)
    _fail_delivery(d, 'amr_01', 9.0)                                           # 두 번 실패
    _step(d, (20.0, 0.0), 10.0)                                                # 0.5 m 넘게 움직였다: 다시 센다
    _fail_delivery(d, 'amr_01', 11.0)
    _step(d, (20.0, 0.0), 12.0)
    d.on_status(d.robots['amr_01'].task_id, 'amr_01', STATE_FAILED, ERROR_CANCELED, now=13.0)   # 취소는 세지 않는다
    _step(d, (20.0, 0.0), 14.0)
    _fail_delivery(d, 'amr_01', 15.0)                                          # 움직인 뒤 두 번째 실패
    assert d.stuck_robots() == {}
    _step(d, (20.0, 0.0), 16.0)
    _fail_delivery(d, 'amr_01', 17.0)
    assert d.stuck_robots() == {'amr_01': (20.0, 0.0)}


def test_failure_streak_is_off_by_default():
    d = _on()
    for i in range(4):
        d.add_task(replace(task(f't{i}', (10.0 + i, 0.0), created=float(i)), dropoff_xy=(30.0 + 2 * i, 0.0)))
    for step in range(5):
        _step(d, (8.5, -4.2), float(step))
        _fail_delivery(d, 'amr_01', step + 0.5)
    assert d.stuck_robots() == {}
    with pytest.raises(ValueError):
        make(stuck_after_failures=-1)


# ---- 안 움직이는 로봇 (stall_s) ----

def _carrying(d, phase, xy=(-1.5, 2.0), at=0.0):
    """amr_01이 t1을 맡아 xy에서 phase 단계다. 큐에 t2가 남아 있다."""
    d.update_robot(robot('amr_01', xy), '', at)
    d.add_task(replace(task('t1', (10.0, 0.0)), dropoff_xy=(30.0, 0.0)))
    d.add_task(replace(task('t2', (12.0, 0.0), created=1.0), dropoff_xy=(34.0, 0.0)))
    d.assign(at)
    assert d.tasks['t1'].assignee == 'amr_01'
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=at, phase=phase)
    d.update_robot(robot('amr_01', xy, mode=BUSY), 't1', at)


def _stand(d, xy, start, stop, step=1.0):
    """amr_01이 xy에서 start ~ stop 동안 서 있다고 보고한다. 그동안 나온 취소 명령."""
    out, now = [], start
    while now <= stop:
        d.update_robot(robot('amr_01', xy, mode=BUSY), 't1', now)
        out += d.stalled_cancels(now)
        now += step
    return out


def _stalled_out(d):
    """amr_01이 픽업 전 t1을 든 채 (-1.5, 2.0)에 120 s 서서 취소됐다. 취소 명령."""
    _carrying(d, 'move_to_pickup')
    assert _stand(d, (-1.5, 2.0), 1.0, 60.0) == []
    assert _stand(d, (-1.3, 2.1), 61.0, 119.0) == []                    # 0.5 m 안에서 꿈틀대는 것은 같은 자리
    cancels = _stand(d, (-1.5, 2.0), 120.0, 120.4, step=0.2)
    assert [(c.robot_id, c.task_id, c.first) for c in cancels] == [('amr_01', 't1', True)]
    assert [(c.assignment_id, c.first) for c in _stand(d, (-1.5, 2.0), 121.0, 121.0)] \
        == [(cancels[0].assignment_id, False)]                          # 취소 완료 전에는 같은 번호로 다시
    assert d.on_status('t1', 'amr_01', STATE_FAILED, ERROR_CANCELED, now=121.5)
    d.update_robot(robot('amr_01', (-1.5, 2.0)), '', 122.0)
    return cancels


def test_robot_holding_a_task_before_pickup_without_moving_loses_it_and_is_sent_to_a_wait_station():
    # 12/2 스모크 2호: 막힌 로봇은 주행을 다시 시도하며 "진행 중"만 보고한다. 실패가 0번이라 실패 횟수 판정에 안 걸린다
    d = _on(stall_s=120.0)
    _stalled_out(d)
    t1 = d.tasks['t1']
    assert (t1.state, t1.assignee, t1.failures) == (STATE_PENDING, '', 0)      # 재시도로 세지 않는다
    assert d.proving_robots() == {'amr_01': (-1.5, 2.0)} and d.stuck_robots() == {} and d.stall_count == 1
    # 그 로봇에게는 큐의 작업(t1·t2)을 주지 않고 대기 위치 복귀만 낸다. 다른 로봇이 t1을 픽업부터 받는다
    assert d.assign(122.0)[0] == []
    [ret] = d.plan_charging(122.0)
    assert (ret.robot_id, ret.task_type) == ('amr_01', TYPE_RETURN)
    assert [(c.robot_id, c.task_id) for c in d.assign(122.0)[0]] == [('amr_01', ret.task_id)]
    d.update_robot(robot('amr_02', (0.0, 0.0)), '', 122.5)
    assert [(c.robot_id, c.task_id) for c in d.assign(122.5)[0]] == [('amr_02', 't1')]
    # 큐에 t2가 남아 있어도 이 복귀는 끊지 않는다 (움직일 수 있는지 보는 중)
    d.on_status(ret.task_id, 'amr_01', STATE_IN_PROGRESS, now=123.0)
    d.update_robot(robot('amr_01', (-1.5, 2.0), mode=BUSY), ret.task_id, 123.0)
    assert d.recall_returns(123.0) == []
    # 손님이 비켜 0.5 m 넘게 움직였다: 다시 후보다 (복귀 중 호출도 된다)
    d.update_robot(robot('amr_01', (-1.5, 3.0), mode=BUSY), ret.task_id, 130.0)
    assert d.proving_robots() == {}
    assert [c.task_id for c in d.recall_returns(130.0)] == [ret.task_id]


def test_stalled_robot_whose_return_also_fails_is_quarantined():
    d = _on(stall_s=120.0)
    _stalled_out(d)
    [ret] = d.plan_charging(122.0)
    for now in (123.0, 133.0):                                          # 복귀가 재시도까지 실패
        d.update_robot(robot('amr_01', (-1.5, 2.0)), '', now)
        assert [c.task_id for c in d.assign(now)[0]] == [ret.task_id]
        d.on_status(ret.task_id, 'amr_01', STATE_FAILED, now=now + 5.0)
    assert d.stuck_robots() == {'amr_01': (-1.5, 2.0)} and d.proving_robots() == {}
    d.update_robot(robot('amr_01', (-1.5, 2.0)), '', 140.0)
    assert d.assign(140.0)[0] == [] and d.plan_charging(151.0) == []


def test_stalled_robot_gets_its_return_even_with_idle_return_and_charging_off():
    # #399 리뷰: 충전도 배달 뒤 복귀도 꺼져 있으면 plan_charging이 앞에서 끝나 복귀를 만들지 않았다. 그 로봇은 복귀도
    # 일반 작업도 격리 로그도 없이 빠졌다 (측정하려고 idle_return_s:=0만 주면 걸린다)
    d = make(stall_s=120.0, idle_return_s=0.0, wait_stations=WAITS)
    _stalled_out(d)
    assert d.proving_robots() == {'amr_01': (-1.5, 2.0)}
    [ret] = d.plan_charging(122.0)
    assert (ret.robot_id, ret.task_type) == ('amr_01', TYPE_RETURN)
    assert [(c.robot_id, c.task_id) for c in d.assign(122.0)[0]] == [('amr_01', ret.task_id)]


def test_stalled_robot_is_quarantined_at_once_when_there_is_no_wait_station():
    d = make(stall_s=120.0)
    _stalled_out(d)
    assert d.stuck_robots() == {'amr_01': (-1.5, 2.0)} and d.proving_robots() == {}
    assert d.assign(122.0)[0] == []


def test_robot_that_keeps_moving_or_stands_while_loading_is_not_stalled():
    d = _on(stall_s=120.0)
    _carrying(d, 'move_to_pickup')
    out = []
    for i in range(1, 300):                                             # 5 s마다 0.6 m씩 간다
        d.update_robot(robot('amr_01', (-1.5 + 0.6 * (i // 5), 2.0), mode=BUSY), 't1', float(i))
        out += d.stalled_cancels(float(i))
    assert out == []
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=300.0, phase='loading')
    assert _stand(d, (34.0, 2.0), 300.0, 600.0, step=5.0) == []         # 싣는 동안 서 있는 것은 정상
    assert d.stalled_loaded() == {} and d.stuck_robots() == {}


def test_loaded_robot_that_stops_moving_is_reported_but_keeps_its_task():
    # 짐을 실은 로봇은 취소를 거절하고, 짐은 그 로봇이 끝낸다 (#336): 알리기만 한다
    d = _on(stall_s=120.0)
    _carrying(d, 'move_to_dropoff')
    assert _stand(d, (-1.5, 2.0), 1.0, 119.0) == [] and d.stalled_loaded() == {}
    assert _stand(d, (-1.5, 2.0), 120.0, 200.0, step=5.0) == []
    assert d.stalled_loaded() == {'amr_01': (-1.5, 2.0)}
    assert d.tasks['t1'].assignee == 'amr_01' and d.stuck_robots() == {}
    d.update_robot(robot('amr_01', (0.0, 2.0), mode=BUSY), 't1', 201.0)        # 다시 움직이면 빠진다
    assert d.stalled_loaded() == {}


def test_robot_waiting_for_a_zone_permit_is_not_stalled_and_the_rule_is_off_by_default():
    d = _on(stall_s=120.0)
    _carrying(d, 'move_to_pickup')
    d.zone_waiting.add('amr_01')
    assert _stand(d, (-1.5, 2.0), 1.0, 300.0, step=5.0) == []
    d.zone_waiting.clear()                                              # 허가를 받은 뒤부터 다시 잰다
    assert _stand(d, (-1.5, 2.0), 301.0, 420.0, step=5.0) == []
    assert [c.first for c in _stand(d, (-1.5, 2.0), 421.0, 421.0)] == [True]   # 301 s부터 120 s
    off = _on()
    _carrying(off, 'move_to_pickup')
    assert _stand(off, (-1.5, 2.0), 1.0, 600.0, step=5.0) == []
    with pytest.raises(ValueError):
        make(stall_s=-1.0)


def test_robot_whose_stop_reason_is_waiting_is_not_stalled():
    # 12/3 층 대조: 사다리는 손님·구역·로봇 대기 동안 시계를 멈춰(최대 30 s) 넘기기가 75 s까지 늦어진다. 서버가 그 대기를
    # 세면 stall_s 60 s에 사다리보다 먼저 작업을 뺏는다 → 정지 이유가 대기인 동안은 세지 않는다 (구역 대기와 같은 규칙)
    d = _on(stall_s=60.0)
    _carrying(d, 'move_to_pickup')
    d.stop_waiting.add('amr_01')                                        # 손님 앞 대기
    assert _stand(d, (-1.5, 2.0), 1.0, 200.0, step=5.0) == []
    d.stop_waiting.clear()                                              # 대기가 끝나면 그때부터 다시 잰다
    assert _stand(d, (-1.5, 2.0), 201.0, 260.0, step=5.0) == []
    assert [c.first for c in _stand(d, (-1.5, 2.0), 261.0, 261.0)] == [True]   # 201 s부터 60 s


def _quarantined_by_failures(d):
    """amr_01이 (8.5, -4.2)에서 배송을 세 번 연달아 실패해 격리됐다 (마지막 실패 11 s)."""
    for i in range(6):
        d.add_task(replace(task(f't{i}', (10.0 + i, 0.0), created=float(i)), dropoff_xy=(30.0 + 2 * i, 0.0)))
    for step in range(3):
        _step(d, (8.5, -4.2), 5.0 * step)
        _fail_delivery(d, 'amr_01', 5.0 * step + 1.0)
    assert d.stuck_robots() == {'amr_01': (8.5, -4.2)}


def test_quarantined_robot_is_tried_again_with_a_return_and_freed_when_it_moves():
    # #394 리뷰: 11/30 기록의 1호는 세 번 연달아 실패해 격리되지만 약 10분 뒤 빠져나와 9건을 더 완료했다.
    # 격리된 로봇은 작업을 안 받아 스스로 움직이지 않으니, 복귀를 보내 시험한다
    d = _on(stuck_after_failures=3, stuck_retry_s=300.0)
    _quarantined_by_failures(d)
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 12.0)
    assert d.plan_charging(12.0) == []                                  # 시계가 여기서 시작한다
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 311.0)
    assert d.plan_charging(311.0) == [] and d.stuck_robots() != {}      # 300 s 전에는 그대로
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 313.0)
    [ret] = d.plan_charging(313.0)
    assert (ret.robot_id, ret.task_type) == ('amr_01', TYPE_RETURN)
    assert d.stuck_robots() == {} and d.proving_robots() == {'amr_01': (8.5, -4.2)} and d.stuck_retry_count == 1
    # 주문은 주지 않고 복귀만 보낸다
    assert [c.task_id for c in d.assign(313.0)[0]] == [ret.task_id]
    d.on_status(ret.task_id, 'amr_01', STATE_IN_PROGRESS, now=314.0)
    d.update_robot(robot('amr_01', (8.5, -3.0), mode=BUSY), ret.task_id, 320.0)   # 0.5 m 넘게 움직였다
    assert d.proving_robots() == {} and d.stuck_robots() == {}


def test_quarantined_robot_whose_retry_return_fails_is_quarantined_again_and_tried_later():
    d = _on(stuck_after_failures=3, stuck_retry_s=300.0)
    _quarantined_by_failures(d)
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 12.0)
    d.plan_charging(12.0)
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 313.0)
    [ret] = d.plan_charging(313.0)
    for now in (313.0, 330.0):                                          # 복귀가 재시도까지 실패
        d.update_robot(robot('amr_01', (8.5, -4.2)), '', now)
        assert [c.task_id for c in d.assign(now)[0]] == [ret.task_id]
        d.on_status(ret.task_id, 'amr_01', STATE_FAILED, now=now + 10.0)
    assert d.stuck_robots() == {'amr_01': (8.5, -4.2)} and d.proving_robots() == {}
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 341.0)
    assert d.assign(341.0)[0] == [] and d.plan_charging(341.0) == []
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 642.0)             # 다시 격리된 뒤 300 s
    assert [o.task_type for o in d.plan_charging(642.0)] == [TYPE_RETURN] and d.stuck_retry_count == 2


def test_robot_quarantined_by_a_failed_charge_stays_quarantined():
    # #394 리뷰: 세 번째 실패가 충전 작업이면 충전 장부(수시 충전의 ChargeSession)를 닫으며 격리까지 풀어, 기록은
    # 격리인데 작업은 계속 받았다
    d = make(charging_enabled=True, energy_check=True, energy=OPP_ENERGY, min_battery_percent=20.0,
             charge=ChargeConfig(policy='opportunity', low_percent=30.0, min_in_service=0), chargers=OPP_CHARGERS,
             wait_stations=OPP_WAITS, stuck_after_failures=3)
    here = (8.5, -4.2)
    d.add_task(job('t0'))
    d.update_robot(robot('amr_01', here, battery=90.0), '', 0.0)
    d.assign(0.0)
    _fail_delivery(d, 'amr_01', 1.0)                                    # 첫 번째 실패 (배송)
    d.update_robot(robot('amr_01', here, battery=25.0), '', 2.0)
    [order] = d.plan_charging(2.0, 2.0)
    assert (order.robot_id, order.task_type) == ('amr_01', TYPE_CHARGE) and order.task_id in d.sessions
    for now in (2.0, 4.0):                                              # 충전이 재시도까지 실패: 두 번째·세 번째
        d.update_robot(robot('amr_01', here, battery=25.0), '', now)
        assert order.task_id in [c.task_id for c in tick(d, now)[0]]
        d.on_status(order.task_id, 'amr_01', STATE_IN_PROGRESS, now=now + 0.5)
        d.on_status(order.task_id, 'amr_01', STATE_FAILED, now=now + 1.0)
    assert order.task_id not in d.sessions                              # 장부는 닫혔다
    assert d.stuck_robots() == {'amr_01': here} and 'amr_01' in d.quarantine
    d.update_robot(robot('amr_01', here, battery=25.0), '', 6.0)
    assert d.assign(6.0)[0] == []


def test_quarantined_robot_is_tried_again_even_with_idle_return_and_charging_off():
    d = make(stuck_after_failures=3, stuck_retry_s=300.0, idle_return_s=0.0, wait_stations=WAITS)
    _quarantined_by_failures(d)
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 12.0)
    assert d.plan_charging(12.0) == []
    d.update_robot(robot('amr_01', (8.5, -4.2)), '', 313.0)
    assert [(o.robot_id, o.task_type) for o in d.plan_charging(313.0)] == [('amr_01', TYPE_RETURN)]


def test_quarantine_retry_is_off_by_default():
    d = _on(stuck_after_failures=3)
    _quarantined_by_failures(d)
    for now in (12.0, 400.0, 4000.0):
        d.update_robot(robot('amr_01', (8.5, -4.2)), '', now)
        assert d.plan_charging(now) == []
    assert d.stuck_robots() == {'amr_01': (8.5, -4.2)}
    with pytest.raises(ValueError):
        make(stuck_retry_s=-1.0)


# ---- 수시 충전(#377)과 같이 ----

def test_idle_return_works_under_opportunity_policy_for_robots_not_sent_to_charge():
    # 수시 충전은 85 % 미만인 남는 로봇만 충전기로 보낸다. 배터리가 높은 로봇은 테이블 앞에 남으므로 대기 위치로 보낸다
    d = make(charging_enabled=True, energy_check=True, energy=OPP_ENERGY, min_battery_percent=20.0,
             charge=ChargeConfig(policy='opportunity', low_percent=30.0, min_in_service=2), chargers=OPP_CHARGERS,
             wait_stations=OPP_WAITS, idle_return_s=10.0, standing_radius_m=0.5)
    d.update_robot(robot('amr_01', (1.0, 0.0), battery=95.0), '', 0.0)
    d.add_task(job('t1'))
    commands, _ = tick(d, 0.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_01', 't1')]
    d.on_status('t1', 'amr_01', STATE_COMPLETED, now=1.0)
    d.update_robot(robot('amr_01', (5.0, 5.0), battery=95.0), '', 1.0)
    for now in (2.0, 6.0, 10.0):
        d.update_robot(robot('amr_01', (5.0, 5.0), battery=95.0), '', now)
        assert tick(d, now) == ([], [])
    d.update_robot(robot('amr_01', (5.0, 5.0), battery=95.0), '', 11.0)
    commands, _ = tick(d, 11.0)
    assert [c.task_id for c in commands] == ['return_amr_01_0001']
    assert d.tasks['return_amr_01_0001'].info.task_type == TYPE_RETURN


def test_opportunity_charging_wins_over_idle_return_for_a_low_battery_idle_robot():
    # 5 s 쉰 60 % 로봇은 수시 충전이 먼저 충전기로 보낸다 (남는 로봇, 85 % 미만). 10 s가 지나도 대기 위치 복귀는 내지 않는다.
    # 한 번도 일하지 않은 나머지 로봇(95 %)도 그대로 둔다
    d = make(charging_enabled=True, energy_check=True, energy=OPP_ENERGY, min_battery_percent=20.0,
             charge=ChargeConfig(policy='opportunity', low_percent=30.0, min_in_service=2), chargers=OPP_CHARGERS,
             wait_stations=OPP_WAITS, idle_return_s=10.0, standing_radius_m=0.5)
    batteries = [60.0, 95.0, 95.0, 95.0, 95.0]
    robots_at(d, batteries, 0.0, idle_for=0.0)
    d.add_task(job('t1', (1.0, 0.0), (1.0, 3.0)), received_at=0.0)
    commands, _ = tick(d, 0.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_01', 't1')]
    d.on_status('t1', 'amr_01', STATE_COMPLETED, now=1.0)
    sent = []
    for now in (1.0, 7.0, 12.0, 20.0):
        robots_at(d, batteries, now, idle_for=0.0)
        sent += [(c.robot_id, d.tasks[c.task_id].info.task_type) for c in tick(d, now)[0]]
    assert sent == [('amr_01', TYPE_CHARGE)]
    assert not [t for t in d.tasks.values() if t.info.task_type == TYPE_RETURN]


def test_stuck_robot_is_put_in_the_same_quarantine_as_unconfirmed_cancels():
    d = _on()
    ret = _returning(d)
    d.on_status(ret, 'amr_01', STATE_FAILED, now=20.0)
    d.update_robot(robot('amr_01', (50.0, 50.2)), '', 20.0)
    d.assign(20.0)
    d.on_status(ret, 'amr_01', STATE_FAILED, now=30.0)
    assert d.quarantine == {'amr_01'} and d.stuck_robots() == {'amr_01': (50.0, 50.2)}
    d.update_robot(robot('amr_01', (48.0, 50.0)), '', 31.0)
    assert d.quarantine == set() and d.stuck_robots() == {}


# ---- 짐을 실은 뒤 실패한 작업의 재시도 (retry_loaded_on_same_robot) ----

def _loaded_failure(d, phase='move_to_dropoff'):
    """amr_01이 t1을 맡아 짐을 싣고 가다 실패했다. amr_02는 픽업 자리 바로 옆에 비어 있다."""
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    assert [(c.robot_id, c.task_id) for c in d.assign(0.0)[0]] == [('amr_01', 't1')]
    for p in ('move_to_pickup', 'docking', 'loading', phase):
        d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase=p)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 2.0)          # 픽업 자리 (0, 0)에 더 가깝다
    d.update_robot(robot('amr_01', (40.0, 40.0), mode=BUSY), 't1', 2.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=3.0, phase=phase)
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 3.0)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 3.0)


def test_retry_of_loaded_task_goes_back_to_the_robot_that_carries_it():
    # 11/30 restaurant_soak: 다시 배정된 177건 중 27건이 다른 로봇에게 갔다. 그 로봇은 픽업부터 다시 하고 짐은 버려진다
    d = make()
    _loaded_failure(d)
    commands, rows = d.assign(3.0)
    assert [(c.robot_id, c.task_id) for c in commands] == [('amr_01', 't1')]
    assert [(r.cost_fn, r.robot_id) for r in rows] == [('same_robot_retry', 'amr_01')]
    # 두 번째도 실패하면 예전처럼 실패로 남는다 (재시도 1번)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=5.0)
    assert d.tasks['t1'].state == STATE_FAILED and d.assign(5.0)[0] == []


def test_retry_before_loading_still_goes_to_the_nearest_robot():
    d = make()
    d.update_robot(robot('amr_01', (0.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    d.assign(0.0)
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='move_to_pickup')
    d.on_status('t1', 'amr_01', STATE_IN_PROGRESS, now=1.0, phase='docking')
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 2.0)
    d.on_status('t1', 'amr_01', STATE_FAILED, now=3.0, phase='docking')
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 3.0)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 3.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(3.0)[0]] == [('amr_02', 't1')]


def test_loaded_retry_waits_for_its_robot_and_keeps_other_tasks_off_it():
    d = make()
    _loaded_failure(d)
    d.add_task(task('t2', (39.0, 40.0)))                          # 실은 로봇 바로 옆에서 픽업
    commands, _ = d.assign(3.0)
    assert sorted((c.robot_id, c.task_id) for c in commands) == [('amr_01', 't1'), ('amr_02', 't2')]


def test_robot_waiting_for_its_loaded_retry_is_not_sent_to_a_wait_station_first():
    # #396 리뷰: 재시도보다 복귀·충전이 먼저 나가면 로봇이 그 작업을 받으며 실은 짐을 잊고, 재시도는 픽업부터 다시 한다
    d = _on()
    _loaded_failure(d)
    assert 'amr_01' in d._reserved()
    for rid, xy in (('amr_01', (40.0, 40.0)), ('amr_02', (0.5, 0.0))):
        d.update_robot(robot(rid, xy), '', 14.0)
    assert [o.robot_id for o in d.plan_charging(14.0)] == []           # 10 s 쉬었어도 복귀를 내지 않는다
    assert [(c.robot_id, c.task_id) for c in d.assign(14.0)[0]] == [('amr_01', 't1')]
    assert 'amr_01' not in d._reserved()


def test_loaded_retry_falls_back_to_the_queue_when_its_robot_is_gone_or_rejects():
    d = make(reclaim_timeout_s=5.0)
    _loaded_failure(d)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 9.0)          # amr_01은 3.0 이후 소식이 없다
    assert [(c.robot_id, c.task_id) for c in d.assign(9.0)[0]] == [('amr_02', 't1')]
    assert not d.tasks['t1'].loaded
    # 그 로봇이 거절하면 큐로
    d = make()
    _loaded_failure(d)
    commands, _ = d.assign(3.0)
    d.on_ack('amr_01', commands[0].assignment_id, accepted=False, now=3.5)
    d.update_robot(robot('amr_01', (40.0, 40.0), battery=10.0), '', 4.0)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 4.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(4.0)[0]] == [('amr_02', 't1')]


def test_loaded_retry_waits_while_its_robot_cannot_take_work_and_goes_once_it_recovers():
    # 12/4: 구역 후진 한도(60 s 뒤 스스로 풀림)·위치 잃음 동안 로봇은 MODE_ERROR로 할당을 거절한다. 그때 보내면 거절 → 큐로 →
    # 다른 로봇이 픽업부터 다시 한다. 실은 재시도는 그 동안 기다렸다가, 로봇이 돌아오면 같은 로봇에 낸다
    from amr_fleet_core.assignment.types import MODE_ERROR
    d = make()
    _loaded_failure(d)
    d.update_robot(robot('amr_01', (40.0, 40.0), mode=MODE_ERROR), '', 3.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(3.0)[0]] == []
    assert d.tasks['t1'].loaded and d.tasks['t1'].retry_robot == 'amr_01'
    d.update_robot(robot('amr_01', (40.0, 40.0)), '', 70.0)
    d.update_robot(robot('amr_02', (0.5, 0.0)), '', 70.0)
    assert [(c.robot_id, c.task_id) for c in d.assign(70.0)[0]] == [('amr_01', 't1')]


def test_robot_waiting_for_its_loaded_retry_keeps_its_table_and_its_spot():
    # 12/4 상태표 §7-3·7-5: 짐 실은 로봇이 실패하고 다시 내기를 기다리는 동안(10~60 s) 그 테이블 주문을 다른 로봇에
    # 주거나, 그 로봇을 "곧 비킬 로봇"으로 봐 그 자리로 다른 작업을 보내면 앞 로봇을 민다
    d = make(station_clearance_m=1.0, standing_radius_m=0.5)
    _loaded_failure(d)
    d._return_after.add('amr_01')                                  # 실패 보고가 복귀 대상으로 넣은 상태
    assert 'amr_01' in d._standing(3.0)
    d.add_task(task('t2', (0.0, 1.5), created=3.0))
    assert 't2' not in [i.task_id for i in d._station_free([d.tasks['t2'].info])]


def test_loaded_retry_can_be_turned_off():
    d = make(retry_loaded_on_same_robot=False)
    _loaded_failure(d)
    assert [(c.robot_id, c.task_id) for c in d.assign(3.0)[0]] == [('amr_02', 't1')]


def test_loaded_retry_is_given_up_when_its_robot_is_quarantined():
    # 갇혀서 격리된 로봇에게는 다시 내지 않는다 (#394): 큐로 되돌려 다른 로봇이 픽업부터 한다
    d = make()
    _loaded_failure(d)
    d.quarantine.add('amr_01')
    assert [(c.robot_id, c.task_id) for c in d.assign(3.0)[0]] == [('amr_02', 't1')]
    assert not d.tasks['t1'].loaded and not d.tasks['t1'].retry_robot


def test_table_tasks_drops_finished_after_keep_window():
    """작업표: 끝난 작업은 finished_keep_s 동안만 싣는다 (0이면 모두). 4시간 운용에서 작업표가 끝없이 커졌다 (12/4)."""
    d = make()
    d.update_robot(robot('amr_01'), '', now=0.0)
    d.add_task(task('t1'))
    d.add_task(task('t2'))
    order = d.assign(0.0)[0][0]
    d.on_ack(order.robot_id, order.assignment_id, True)
    d.on_status(order.task_id, order.robot_id, STATE_COMPLETED, now=1.0)
    other = ({'t1', 't2'} - {order.task_id}).pop()

    def ids(now, keep):
        return {t.info.task_id for t in d.table_tasks(now, keep)}

    assert ids(100.0, 0.0) == {'t1', 't2'}                 # 기본: 끝난 작업도 계속 싣는다
    assert ids(100.0, 60.0) == {'t1', 't2'}                # 끝난 것을 처음 본 때부터 센다
    assert ids(159.0, 60.0) == {'t1', 't2'}
    assert ids(160.0, 60.0) == {other}                     # 60 s 뒤에는 안 끝난 작업만
    assert ids(9999.0, 0.0) == {'t1', 't2'}
