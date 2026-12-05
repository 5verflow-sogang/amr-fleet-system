"""테이블 키오스크 (amr_fleet_manager/kiosk.py): 요청 → 작업, 작업표·상태 → 손님 단계. rclpy 없이."""

import dataclasses
from pathlib import Path

import pytest
import yaml

from amr_fleet_manager.kiosk import (FAILED, STATE_COMPLETED, STATE_FAILED, STATE_IN_PROGRESS, STATE_PENDING,
                                     TYPE_COLLECT, TYPE_DELIVERY, Kiosk, load_config, parse_task_id)
from amr_fleet_manager.task_gen import load_stations

CONFIG = Path(__file__).resolve().parents[1] / 'config'


def make_kiosk(cook_s=0.0):
    stations = load_stations(str(CONFIG / 'stations_restaurant.yaml'))
    data = yaml.safe_load((CONFIG / 'kiosk_restaurant.yaml').read_text(encoding='utf-8'))
    return Kiosk(dataclasses.replace(load_config(data, stations), cook_s=cook_s), stations)


@pytest.fixture
def kiosk():
    return make_kiosk()     # 조리 없이 (작업이 바로 나간다). 조리는 아래 cooking 시험


def order(k, table='t05', stalls=('stall_1',), rid='r1', now=10.0, ready=True):
    return k.handle({'request_id': rid, 'table': table, 'kind': 'order', 'stalls': list(stalls)}, now, ready)


def test_config_tables_returns_and_no_chargers(kiosk):
    c = kiosk.config
    assert 't01' in c.tables and 't15' in c.tables and 'L04' in c.tables and 'b03' in c.tables and 'c02' in c.tables
    # 'c*'로 쓰면 충전소가 걸린다 - 숫자 패턴이라 안 걸린다
    assert not any(t.startswith(('charger', 'wait', 'stall', 'return')) for t in c.tables)
    assert c.returns == ('return_1', 'return_2')
    assert c.stalls['stall_1'] == '한식' and len(c.stalls) == 6


def test_order_one_task_per_stall(kiosk):
    result, tasks = order(kiosk, stalls=['stall_1', 'stall_4', 'stall_1'])
    assert result['code'] == 'accepted'
    assert [t['pickup_station_id'] for t in tasks] == ['stall_1', 'stall_4']   # 같은 매장 두 번은 한 번
    assert all(t['dropoff_station_id'] == 't05' and t['task_type'] == TYPE_DELIVERY and t['priority'] == 100
               for t in tasks)
    oid = result['order_id']
    assert tasks[0]['task_id'] == f'kiosk_t05_{oid}_stall_1'
    assert parse_task_id(tasks[0]['task_id']) == ('t05', oid, 'stall_1')
    snap = kiosk.snapshot(11.0)
    items = snap['tables']['t05']['orders'][0]['items']
    assert [(i['name'], i['stage']) for i in items] == [('한식', 'received'), ('카페', 'received')]


def test_same_request_id_is_not_ordered_twice(kiosk):
    first, tasks = order(kiosk, rid='tap')
    again, tasks2 = order(kiosk, rid='tap', now=10.3)
    assert first['code'] == 'accepted' and len(tasks) == 1
    assert again['code'] == 'duplicate' and tasks2 == [] and again['order_id'] == first['order_id']


@pytest.mark.parametrize('req, why', [
    ({'table': 't99', 'kind': 'order', 'stalls': ['stall_1']}, '테이블'),
    ({'table': 'charger_c1', 'kind': 'collect'}, '테이블'),
    ({'table': 't05', 'kind': 'order', 'stalls': []}, '매장'),
    ({'table': 't05', 'kind': 'order', 'stalls': ['t01']}, '매장'),
    ({'table': 't05', 'kind': 'order', 'stalls': ['stall_1', 'stall_2', 'stall_3', 'stall_4']}, '3곳'),
    ({'table': 't05', 'kind': 'pay'}, '요청'),
])
def test_invalid_requests_make_no_task(kiosk, req, why):
    result, tasks = kiosk.handle(req, 1.0)
    assert result['code'] == 'invalid' and why in result['message'] and tasks == []


def test_no_server_no_task_and_can_retry_same_id(kiosk):
    result, tasks = order(kiosk, ready=False)
    assert result['code'] == 'server_unavailable' and tasks == []
    result, tasks = order(kiosk, now=12.0)     # 같은 request_id로 다시 눌러도 받는다
    assert result['code'] == 'accepted' and len(tasks) == 1


def test_collect_goes_to_nearest_return_and_once_per_table(kiosk):
    result, tasks = kiosk.handle({'request_id': 'c1', 'table': 't11', 'kind': 'collect'}, 1.0)
    assert result['code'] == 'accepted'
    (task,) = tasks
    assert task['task_type'] == TYPE_COLLECT and task['pickup_station_id'] == 't11'
    assert task['dropoff_station_id'] == 'return_1' and task['priority'] == 200      # t11(-8.8)은 서쪽 퇴식구
    assert kiosk.handle({'request_id': 'c2', 'table': 't15', 'kind': 'collect'}, 1.0)[1][0][
        'dropoff_station_id'] == 'return_2'
    again, none = kiosk.handle({'request_id': 'c3', 'table': 't11', 'kind': 'collect'}, 2.0)
    assert again['code'] == 'duplicate' and none == [] and again['order_id'] == result['order_id']
    # 끝나면 다시 부를 수 있다
    kiosk.on_status(task['task_id'], 'amr_01', STATE_COMPLETED, '', 50.0)
    assert kiosk.handle({'request_id': 'c4', 'table': 't11', 'kind': 'collect'}, 51.0)[0]['code'] == 'accepted'


def test_stages_follow_fleet_phases(kiosk):
    _, (task,) = order(kiosk)
    tid = task['task_id']

    def stage():
        return kiosk.snapshot(100.0)['tables']['t05']['orders'][0]['items'][0]

    kiosk.on_table([(tid, '', STATE_PENDING, 'stall_1', 't05')], 11.0)
    assert stage()['stage'] == 'received'
    kiosk.on_table([(tid, 'amr_03', STATE_PENDING, 'stall_1', 't05')], 12.0)
    assert stage()['stage'] == 'assigned' and stage()['robot'] == 'amr_03'
    for phase, want in [('move_to_pickup', 'assigned'), ('docking', 'loading'), ('loading', 'loading'),
                        ('move_to_dropoff', 'coming'), ('docking', 'arrived'), ('unloading', 'arrived')]:
        kiosk.on_status(tid, 'amr_03', STATE_IN_PROGRESS, phase, 20.0)
        assert stage()['stage'] == want, phase
    kiosk.on_status(tid, 'amr_03', STATE_COMPLETED, '', 60.0)
    assert stage()['stage'] == 'done' and stage()['since'] == 60.0


def test_failure_requeue_resets_progress_then_final_failure(kiosk):
    _, (task,) = order(kiosk)
    tid = task['task_id']
    kiosk.on_table([(tid, 'amr_01', STATE_IN_PROGRESS, 'stall_1', 't05')], 12.0)
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'move_to_dropoff', 13.0)
    # 서버가 실패 뒤 다시 큐에 넣는다 (작업표: 담당 없음·PENDING)
    kiosk.on_table([(tid, '', STATE_PENDING, 'stall_1', 't05')], 14.0)
    assert kiosk.tasks[tid].stage() == 'received' and not kiosk.tasks[tid].loaded
    kiosk.on_table([(tid, 'amr_02', STATE_FAILED, 'stall_1', 't05')], 15.0)
    assert kiosk.tasks[tid].stage() == FAILED


def test_restore_orders_from_task_table_after_restart(kiosk):
    kiosk.on_table([
        ('kiosk_t07_0123abcd_stall_2', 'amr_02', STATE_IN_PROGRESS, 'stall_2', 't07'),
        ('kiosk_t07_89abcdef_collect', '', STATE_PENDING, 't07', 'return_1'),
        ('collect_0001', 'amr_01', STATE_PENDING, 't01', 'return_1'),          # 대시보드 호출은 키오스크 것이 아니다
        ('kiosk_x99_0123abcd_stall_2', '', STATE_PENDING, 'stall_2', 'x99'),   # 모르는 테이블
    ], 5.0)
    orders = kiosk.snapshot(5.0)['tables']['t07']['orders']
    assert [(o['kind'], o['items'][0]['name']) for o in orders] == [('order', '분식'), ('collect', '퇴식구')]
    assert set(kiosk.snapshot(5.0)['tables']) == {'t07'}
    assert kiosk.active_collect('t07') == '89abcdef'


def test_done_orders_leave_screen_and_memory(kiosk):
    _, (task,) = order(kiosk)
    kiosk.on_status(task['task_id'], 'amr_01', STATE_COMPLETED, '', 20.0)
    assert 't05' in kiosk.snapshot(20.0 + 299)['tables']
    assert 't05' not in kiosk.snapshot(20.0 + 301)['tables']
    kiosk.forget_old(20.0 + 599)
    assert kiosk.orders
    kiosk.forget_old(20.0 + 601)
    assert not kiosk.orders and not kiosk.tasks


def test_staff_call_shown_once_and_cleared(kiosk):
    assert kiosk.handle({'request_id': 's1', 'table': 't02', 'kind': 'staff'}, 1.0, server_ready=False)[0][
        'code'] == 'accepted'   # 직원 호출은 관제 서버가 없어도 된다
    assert kiosk.handle({'request_id': 's2', 'table': 't02', 'kind': 'staff'}, 5.0)[0]['code'] == 'duplicate'
    assert kiosk.snapshot(6.0)['tables']['t02']['staff_call'] == 1.0
    assert kiosk.clear_staff_call('t02')
    assert 't02' not in kiosk.snapshot(7.0)['tables']
    kiosk.handle({'request_id': 's3', 'table': 't02', 'kind': 'staff'}, 8.0)
    assert 't02' not in kiosk.snapshot(8.0 + 121)['tables']    # staff_call_s 뒤 저절로 꺼진다


def test_unknown_station_in_config_fails_early():
    stations = load_stations(str(CONFIG / 'stations_restaurant.yaml'))
    with pytest.raises(ValueError, match='stall_9'):
        Kiosk(load_config({'stalls': {'stall_9': '없음'}}, stations), stations)


# ---- 새 눈 검토 (12/5) 고침 ----

def test_forgotten_done_orders_do_not_come_back_from_task_table(kiosk):
    # 서버는 끝난 손님 작업을 작업표에서 지우지 않는다 - 지운 주문이 다음 작업표로 되살아나면 안 된다
    _, (task,) = order(kiosk)
    tid = task['task_id']
    kiosk.on_status(tid, 'amr_01', STATE_COMPLETED, '', 20.0)
    kiosk.forget_old(20.0 + 601)
    kiosk.on_table([(tid, 'amr_01', STATE_COMPLETED, 'stall_1', 't05')], 20.0 + 602)
    assert not kiosk.tasks and 't05' not in kiosk.snapshot(20.0 + 602)['tables']
    # 노드를 다시 띄워도 끝난 주문은 안 쏟아진다
    kiosk.on_table([('kiosk_t03_0123abcd_stall_2', 'amr_02', STATE_FAILED, 'stall_2', 't03')], 700.0)
    assert not kiosk.orders


def test_done_is_not_undone_by_late_task_table(kiosk):
    _, (task,) = order(kiosk)
    tid = task['task_id']
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'unloading', 20.0)
    kiosk.on_status(tid, 'amr_01', STATE_COMPLETED, '', 21.0)
    kiosk.on_table([(tid, 'amr_01', STATE_IN_PROGRESS, 'stall_1', 't05')], 21.2)   # 서버가 완료를 받기 전 작업표
    assert kiosk.tasks[tid].stage() == 'done'


def test_new_robot_docking_at_stall_is_not_arrived(kiosk):
    # amr_01이 싣고 가다 실패 → 1 s 안에 amr_02가 다시 맡으면 작업표에서 담당 없음을 못 볼 수 있다
    _, (task,) = order(kiosk)
    tid = task['task_id']
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'move_to_dropoff', 20.0)
    kiosk.on_table([(tid, 'amr_02', STATE_PENDING, 'stall_1', 't05')], 21.0)
    assert kiosk.tasks[tid].stage() == 'assigned' and kiosk.tasks[tid].assignee == 'amr_02'
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'docking', 22.0)
    assert kiosk.tasks[tid].stage() == 'loading'


def test_new_robot_status_before_table_resets_progress(kiosk):
    _, (task,) = order(kiosk)
    tid = task['task_id']
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'move_to_dropoff', 20.0)
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'docking', 21.0)       # 작업표보다 상태가 먼저
    assert kiosk.tasks[tid].stage() == 'loading'
    kiosk.on_table([(tid, 'amr_01', STATE_IN_PROGRESS, 'stall_1', 't05')], 21.1)   # 늦은 작업표가 되돌리지 않는다
    assert kiosk.tasks[tid].stage() == 'loading' and kiosk.tasks[tid].assignee == 'amr_02'


def test_loaded_retry_on_same_robot_stays_coming(kiosk):
    _, (task,) = order(kiosk)
    tid = task['task_id']
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'move_to_dropoff', 20.0)
    kiosk.on_status(tid, 'amr_01', STATE_PENDING, '', 21.0)                  # 같은 로봇이 실은 채 다시 맡음
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'move_to_pickup', 22.0)
    assert kiosk.tasks[tid].stage() == 'coming'


def test_lost_task_is_resent_then_failed(kiosk):
    _, (task,) = order(kiosk, now=0.0)
    tid = task['task_id']
    assert kiosk.due_resends(5.0) == []
    kiosk.on_table([(tid, 'amr_01', STATE_IN_PROGRESS, 'stall_1', 't05')], 8.0)
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'move_to_dropoff', 8.0)
    assert kiosk.due_resends(17.0) == []
    # 서버가 다시 떠서 작업표에서 사라짐 → 같은 작업을 다시 내고 화면은 '접수'로
    again = kiosk.due_resends(18.5)
    assert [t['task_id'] for t in again] == [tid] and kiosk.tasks[tid].stage() == 'received'
    assert kiosk.due_resends(28.0) == []
    assert len(kiosk.due_resends(29.0)) == 1 and len(kiosk.due_resends(40.0)) == 1
    assert kiosk.due_resends(51.0) == [] and kiosk.tasks[tid].stage() == FAILED
    # 잃은 회수는 새 회수를 막지 않는다
    r, (c,) = kiosk.handle({'request_id': 'c1', 'table': 't02', 'kind': 'collect'}, 0.0)
    for t in (11.0, 22.0, 33.0, 44.0):
        kiosk.due_resends(t)
    assert kiosk.handle({'request_id': 'c2', 'table': 't02', 'kind': 'collect'}, 45.0)[0]['code'] == 'accepted'


def test_restore_rejects_unknown_stall_names(kiosk):
    kiosk.on_table([('kiosk_t05_0123abcd_<img src=x onerror=alert(1)>', '', STATE_PENDING,
                     '<img src=x onerror=alert(1)>', 't05')], 1.0)
    assert not kiosk.orders


# ---- 조리 (cook_s) ----

def test_config_file_does_not_cook_in_simulation():
    stations = load_stations(str(CONFIG / 'stations_restaurant.yaml'))
    data = yaml.safe_load((CONFIG / 'kiosk_restaurant.yaml').read_text(encoding='utf-8'))
    assert load_config(data, stations).cook_s == 0.0      # K6: 장면 작업이 나오는 순간 = 조리 끝


def test_order_cooks_before_the_delivery_task_goes_out():
    k = make_kiosk(cook_s=30.0)
    result, tasks = order(k, stalls=['stall_1', 'stall_4'], now=10.0)
    assert result['code'] == 'accepted' and tasks == []
    items = k.snapshot(11.0)['tables']['t05']['orders'][0]['items']
    assert [(i['stage'], i['ready_at']) for i in items] == [('cooking', 40.0), ('cooking', 40.0)]
    assert k.due_cooked(39.0) == []
    k2 = make_kiosk(cook_s=30.0)
    order(k2, now=10.0)
    assert k2.due_resends(35.0) == []
    out = k.due_cooked(40.0)
    assert [t['pickup_station_id'] for t in out] == ['stall_1', 'stall_4'] and all(t['created'] == 40.0 for t in out)
    assert k.due_cooked(41.0) == []                               # 한 번만
    items = k.snapshot(41.0)['tables']['t05']['orders'][0]['items']
    assert [i['stage'] for i in items] == ['received', 'received'] and 'ready_at' not in items[0]


def test_collect_does_not_cook():
    k = make_kiosk(cook_s=30.0)
    result, tasks = k.handle({'request_id': 'c', 'table': 't11', 'kind': 'collect'}, 10.0)
    assert result['code'] == 'accepted' and len(tasks) == 1


# ---- 손님 주고받기 ('받았어요'·'보내기' → /fleet/handoff_done) ----

def handoff(k, task_id, table='t05', rid='h1', now=60.0):
    return k.handle({'request_id': rid, 'table': table, 'kind': 'handoff', 'task_id': task_id}, now)


def test_guest_receives_food_only_when_the_robot_is_at_the_table(kiosk):
    _, tasks = order(kiosk)
    tid = tasks[0]['task_id']
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'loading', 20.0)
    result, out = handoff(kiosk, tid, now=21.0)
    assert result['code'] == 'invalid' and 'signal' not in result and out == []      # 아직 매장
    assert kiosk.snapshot(21.0)['tables']['t05']['orders'][0]['items'][0]['handoff'] is None
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'move_to_dropoff', 30.0)
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'unloading', 50.0)
    assert kiosk.snapshot(51.0)['tables']['t05']['orders'][0]['items'][0]['handoff'] == 'waiting'
    result, _ = handoff(kiosk, tid, rid='h2', now=55.0)
    assert result['code'] == 'accepted'
    assert result['signal'] == {'robot_id': 'amr_02', 'task_id': tid, 'phase': 'unloading', 'by': 'guest',
                                'station': 't05'}
    assert kiosk.snapshot(56.0)['tables']['t05']['orders'][0]['items'][0]['handoff'] == 'sent'
    again, _ = handoff(kiosk, tid, rid='h3', now=56.0)
    assert again['code'] == 'duplicate' and 'signal' not in again


def test_guest_sends_dishes_for_collect_at_loading(kiosk):
    _, tasks = kiosk.handle({'request_id': 'c', 'table': 't11', 'kind': 'collect'}, 10.0)
    tid = tasks[0]['task_id']
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'docking', 30.0)     # 테이블 앞에 섬
    result, _ = handoff(kiosk, tid, table='t11', now=31.0)
    assert result['code'] == 'accepted' and result['signal']['phase'] == 'loading'
    # 퇴식구 하역은 직원 몫: 손님 차례가 아니다
    kiosk.on_status(tid, 'amr_01', STATE_IN_PROGRESS, 'unloading', 60.0)
    assert kiosk.snapshot(61.0)['tables']['t11']['orders'][0]['items'][0]['handoff'] is None


def test_handoff_from_another_table_or_unknown_task_is_invalid(kiosk):
    _, tasks = order(kiosk)
    tid = tasks[0]['task_id']
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'unloading', 50.0)
    assert handoff(kiosk, tid, table='t06')[0]['code'] == 'invalid'
    assert handoff(kiosk, 'kiosk_t05_00000000_stall_9', rid='x')[0]['code'] == 'invalid'


def test_new_robot_needs_a_new_handoff(kiosk):
    _, tasks = order(kiosk)
    tid = tasks[0]['task_id']
    kiosk.on_status(tid, 'amr_02', STATE_IN_PROGRESS, 'unloading', 50.0)
    assert handoff(kiosk, tid)[0]['code'] == 'accepted'
    kiosk.on_status(tid, 'amr_03', STATE_PENDING, '', 70.0)                # 다른 로봇이 맡음
    kiosk.on_status(tid, 'amr_03', STATE_IN_PROGRESS, 'unloading', 90.0)
    result, _ = handoff(kiosk, tid, rid='h9', now=91.0)
    assert result['code'] == 'accepted' and result['signal']['robot_id'] == 'amr_03'
