"""테이블 키오스크 (amr_fleet_manager/kiosk.py): 요청 → 작업, 작업표·상태 → 손님 단계. rclpy 없이."""

from pathlib import Path

import pytest
import yaml

from amr_fleet_manager.kiosk import (FAILED, STATE_COMPLETED, STATE_FAILED, STATE_IN_PROGRESS, STATE_PENDING,
                                     TYPE_COLLECT, TYPE_DELIVERY, Kiosk, load_config, parse_task_id)
from amr_fleet_manager.task_gen import load_stations

CONFIG = Path(__file__).resolve().parents[1] / 'config'


@pytest.fixture
def kiosk():
    stations = load_stations(str(CONFIG / 'stations_restaurant.yaml'))
    data = yaml.safe_load((CONFIG / 'kiosk_restaurant.yaml').read_text(encoding='utf-8'))
    return Kiosk(load_config(data, stations), stations)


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
