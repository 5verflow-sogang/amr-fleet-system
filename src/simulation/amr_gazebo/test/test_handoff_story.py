"""음식·빈 그릇 주고받기 사람 쪽 (amr_gazebo.handoff_story): 누가 받나·언제 handoff_done을 내나 (계약_주고받기.md)"""
import json
import os

from amr_gazebo import handoff_story as hs

STATIONS = hs.load_stations(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'fleet', 'amr_fleet_manager',
                                         'config', 'stations_restaurant.yaml'))
T04 = STATIONS['t04'][:2]                      # (0.35, 2.9), 테이블 가운데 (0.35, 1.7)
GUESTS = {'routine_01': (-0.27, 2.0, True),   # t04 서쪽 의자 (앉음)
          'routine_02': (0.97, 2.0, True),    # t04 동쪽 의자 (앉음)
          'walker': (0.35, 2.5, False),       # 테이블 옆에 서 있음 (앉지 않음)
          'far': (3.4, 1.7, True)}            # 옆 테이블 t05


def test_timing_within_contract_ranges():
    lo_hi = {'stall_load': (8, 15), 'table_unload': (6, 12), 'table_load': (8, 20), 'return_unload': (8, 15)}
    for kind, (on, off, ms, mv, done) in hs.TIMING.items():
        assert lo_hi[kind][0] <= done <= lo_hi[kind][1], kind
        assert on < ms < ms + mv <= off <= done, kind       # 손을 뻗고 → 옮기고 → 거두고 → 끝


def test_kind_and_station():
    assert hs.kind_of('stall_3', 'loading') == 'stall_load'
    assert hs.kind_of('t15', 'unloading') == 'table_unload'
    assert hs.kind_of('t15', 'loading') == 'table_load'
    assert hs.kind_of('return_2', 'unloading') == 'return_unload'
    assert hs.kind_of('L01', 'unloading') is None and hs.kind_of('stall_3', 'unloading') is None
    assert hs.station_at(STATIONS, 0.4, 2.8) == 't04'
    assert hs.station_at(STATIONS, 0.35, 2.0) is None
    cx, cy = hs.table_center(STATIONS['t04'])
    assert abs(cx - 0.35) < 1e-6 and abs(cy - 1.7) < 1e-6


def test_nearest_seated_guest_of_that_table_takes_food():
    s = hs.Story(STATIONS)
    h, note = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, GUESTS)
    assert note == '' and h.kind == 'table_unload'
    assert h.guest in ('routine_01', 'routine_02')        # 앉은 손님 (서 있는 walker·옆 테이블 far 아님)
    assert s.guest_reaching(h.guest, 100.0 + hs.TIMING['table_unload'][0] + 0.1) == T04
    assert s.guest_reaching(h.guest, 100.0 + hs.TIMING['table_unload'][1] + 0.1) is None
    assert s.guest_reaching('walker', 101.0) is None
    assert s.due(100.0 + 7.9) == []
    out = s.due(100.0 + hs.TIMING['table_unload'][4])
    assert len(out) == 1
    msg = json.loads(out[0].message())
    assert msg == {'robot_id': 'amr_02', 'task_id': 'k1', 'phase': 'unloading', 'by': 'guest', 'station': 't04'}
    assert s.due(200.0) == []                                # 한 번만


def test_no_guest_no_done():
    s = hs.Story(STATIONS)
    h, note = s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, T04, {'far': (3.4, 1.7, True)})
    assert h.guest is None and '앉은 손님이 없다' in note
    assert s.due(100.0) == []


def test_staff_stations_done_and_repeat_ignored():
    s = hs.Story(STATIONS)
    h, _ = s.on_status('amr_01', 'k2', 1, 'loading', 10.0, STATIONS['stall_3'][:2], GUESTS)
    assert h.kind == 'stall_load' and h.guest is None
    assert s.on_status('amr_01', 'k2', 1, 'loading', 12.0, STATIONS['stall_3'][:2], GUESTS) == (None, '')
    out = s.due(10.0 + hs.TIMING['stall_load'][4])
    assert [json.loads(o.message())['by'] for o in out] == ['staff']
    assert json.loads(out[0].message())['station'] == 'stall_3'
    h, _ = s.on_status('amr_03', 'r1', 1, 'unloading', 0.0, STATIONS['return_1'][:2], GUESTS)
    assert h.kind == 'return_unload'


def test_robot_leaves_early_no_done():
    s = hs.Story(STATIONS)
    s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, T04, GUESTS)
    s.on_status('amr_02', 'k1', 2, '', 2.0, T04, GUESTS)     # 고정 dwell 2 s로 끝남 (handoff_confirm 끔)
    assert s.due(100.0) == []
    assert s.guest_reaching('routine_01', 1.0) is None and s.guest_reaching('routine_02', 1.0) is None


def test_other_phases_and_unknown_stations_ignored():
    s = hs.Story(STATIONS)
    assert s.on_status('amr_02', 'k1', 1, 'move_to_dropoff', 0.0, T04, GUESTS) == (None, '')
    assert s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, (20.0, 20.0), GUESTS) == (None, '')
