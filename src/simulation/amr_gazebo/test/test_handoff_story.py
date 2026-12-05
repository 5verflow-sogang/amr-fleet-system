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


HPP = os.path.join(os.path.dirname(__file__), '..', 'include', 'amr_gazebo', 'handoff.hpp')


def test_durations_within_contract_ranges_and_same_as_plugin():
    # 계약 범위 (12/5 09:50) 안, 작업마다 다르고 같은 작업은 늘 같다 (해시)
    assert hs.RANGES == {'stall_load': (10, 16), 'table_unload': (8, 12), 'table_load': (12, 20), 'return_unload': (8, 14)}
    for kind, (lo, hi) in hs.RANGES.items():
        ds = [hs.duration(kind, f'k{i}', 'loading') for i in range(50)]
        assert all(lo <= d < hi for d in ds) and len(set(ds)) > 40, kind
        assert hs.duration(kind, 'k7', 'loading') == ds[7]
    assert hs.unit_hash('') == 2166136261 / 2 ** 32            # FNV-1a 기준값
    assert abs(hs.unit_hash('a') - 0xe40c292c / 2 ** 32) < 1e-12
    # 손님 시각표·범위가 플러그인 헤더와 같다
    import re
    src = open(HPP, encoding='utf-8').read()
    names = {'kGStepOut0': hs.GUEST['step_out'][0], 'kGStepOut1': hs.GUEST['step_out'][1], 'kGDip': hs.GUEST['dip'],
             'kGX1': hs.GUEST['x1'], 'kGX2': hs.GUEST['x2'], 'kGX3': hs.GUEST['x3'], 'kGUndip': hs.GUEST['undip'],
             'kGStepBack0': hs.GUEST['step_back'][0], 'kGStepBack1': hs.GUEST['step_back'][1],
             'kGDone': hs.GUEST['done'], 'kGEnd': hs.GUEST['end']}
    for n, v in names.items():
        assert float(re.search(rf'constexpr double {n} = ([\d.]+);', src).group(1)) == v, n
    for kind, cname in (('stall_load', 'kStallLoad'), ('table_unload', 'kTableUnload'), ('table_load', 'kTableLoad'),
                        ('return_unload', 'kReturnUnload')):
        lo, hi = map(float, re.search(rf'Kind::{cname}: return {{([\d.]+), ([\d.]+)}}', src).groups())
        assert (lo, hi) == hs.RANGES[kind], kind
    g = hs.GUEST
    assert g['step_out'][1] <= g['dip'] < g['x1'] < g['x2'] < g['x3'] < g['undip'] < g['step_back'][0] \
        < g['step_back'][1] < g['done'] <= hs.RANGES['table_unload'][0] < g['end'] + 4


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
    d = hs.duration('table_unload', 'k1', 'unloading')
    assert h.done_at() == 100.0 + d and h.start() == 100.0 + d - hs.GUEST['done']
    seat = GUESTS[h.guest][:2]
    goal, face, z = s.guest_plan(h.guest, 100.0)             # 늦음: 앉은 채 로봇을 본다
    assert goal is None and face == T04 and z == -hs.GUEST_SEATED_DIP_M
    goal, face, z = s.guest_plan(h.guest, h.start() + 3.0)   # 한 걸음 나와 손 뻗음
    assert z == -hs.GUEST_REACH_DIP_M and face == T04
    step = ((goal[0] - seat[0]) ** 2 + (goal[1] - seat[1]) ** 2) ** 0.5
    assert abs(step - hs.STEP_M) < 1e-9
    assert ((goal[0] - T04[0]) ** 2 + (goal[1] - T04[1]) ** 2) ** 0.5 >= hs.STEP_KEEP_M - 1e-9
    goal, _, z = s.guest_plan(h.guest, h.start() + 7.0)      # 의자로 돌아감 (선 채)
    assert goal == seat and z == 0.0
    assert s.guest_plan(h.guest, h.start() + hs.GUEST['end'] + 0.1) is None
    assert s.guest_plan('walker', 101.0) is None
    assert s.due(h.done_at() - 0.01) == []
    out = s.due(h.done_at())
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
    assert s.due(10.0 + 9.99) == []                           # 매장 싣기는 10 s보다 빠르지 않다
    out = s.due(10.0 + hs.duration('stall_load', 'k2', 'loading'))
    assert [json.loads(o.message())['by'] for o in out] == ['staff']
    assert json.loads(out[0].message())['station'] == 'stall_3'
    h, _ = s.on_status('amr_03', 'r1', 1, 'unloading', 0.0, STATIONS['return_1'][:2], GUESTS)
    assert h.kind == 'return_unload'


def test_robot_leaves_early_no_done():
    s = hs.Story(STATIONS)
    s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, T04, GUESTS)
    s.on_status('amr_02', 'k1', 2, '', 2.0, T04, GUESTS)     # 고정 dwell 2 s로 끝남 (handoff_confirm 끔)
    assert s.due(100.0) == []
    t = 2.0 + hs.RETURN_S + 0.1                                 # 일어나던 손님은 의자로 돌아간 뒤 평소대로
    assert s.guest_plan('routine_01', t) is None and s.guest_plan('routine_02', t) is None


def test_other_phases_and_unknown_stations_ignored():
    s = hs.Story(STATIONS)
    assert s.on_status('amr_02', 'k1', 1, 'move_to_dropoff', 0.0, T04, GUESTS) == (None, '')
    assert s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, (20.0, 20.0), GUESTS) == (None, '')


def test_cancelled_guest_walks_back_and_sits():
    # 손님이 한 걸음 나온 뒤 로봇이 떠나면(2 s 머묾) 그 자리에 앉지 않고 의자로 돌아가 앉는다 (12/5 새 눈 3)
    s = hs.Story(STATIONS)
    h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, GUESTS)
    t_mid = h.start() + 3.0
    s.on_status('amr_02', 'k1', 2, '', t_mid, T04, GUESTS)
    seat = GUESTS[h.guest][:2]
    goal, _, z = s.guest_plan(h.guest, t_mid + 0.5)
    assert goal == seat and z == 0.0                          # 선 채 의자로
    goal, _, z = s.guest_plan(h.guest, t_mid + hs.RETURN_S - 0.5)
    assert goal == seat and z == -hs.GUEST_SEATED_DIP_M       # 앉기
    assert s.guest_plan(h.guest, t_mid + hs.RETURN_S + 0.1) is None
    assert s.due(300.0) == []


def test_handoff_dip_crosses_sit_band_faster_than_actor_settle():
    # 0 → -0.07(손 뻗기)과 그 반대로 갈 때 앉기 띠(-0.015~-0.05)에 머무는 시간 < actor 고르기 0.2 s (12/5 새 눈 2)
    from amr_gazebo.obstacle_motion import height_hold
    for z0, goal in ((0.0, -hs.GUEST_REACH_DIP_M), (-hs.GUEST_REACH_DIP_M, 0.0)):
        z, dt, in_band = z0, 0.001, 0.0
        for _ in range(2000):
            z += height_hold(z, goal, hs.HANDOFF_Z_GAIN, hs.HANDOFF_Z_MAX_V) * dt
            in_band += dt if -0.05 < z < -0.015 else 0.0
        assert in_band < 0.1, (z0, goal, in_band)
        assert abs(z - goal) < 1e-3


def test_ordered_table_guests_keep_their_seats_until_food_and_30s_after():
    # 12/5 총괄: 주문한 테이블 손님은 작업이 나와서 하역 끝 + 30 s까지 일과로 떠나지 않는다
    s = hs.Story(STATIONS)
    seat = GUESTS['routine_01'][:2]                       # t04 서쪽 의자
    assert s.holds(seat, 0.0) is None
    s.on_table([('d1', 0, 'stall_3', 't04', 0)], 10.0)     # 배달 대기: 벌써 지킨다
    assert s.holds(seat, 10.0) == 't04' and s.holds(GUESTS['far'][:2], 10.0) is None
    s.on_table([('d1', 0, 'stall_3', 't04', 1)], 40.0)
    s.on_table([('d1', 0, 'stall_3', 't04', 2)], 80.0)     # 하역 끝
    s.on_table([('d1', 0, 'stall_3', 't04', 2)], 95.0)     # 다시 와도 끝난 시각은 80
    assert s.holds(seat, 109.0) == 't04' and s.holds(seat, 110.5) is None
    s.on_table([('d1', 0, 'stall_3', 't04', 2)], 111.0)   # 표에 완료 행이 남아도 다시 잡지 않는다 (12/5 노드 시험에서 찾음)
    assert s.holds(seat, 111.0) is None and s.orders == {}
    s.on_table([('d0', 0, 'stall_3', 't04', 2)], 112.0)   # 노드가 늦게 떠 처음 본 완료 작업도
    assert s.awaited(112.0) == []


def test_collect_holds_pickup_table_failed_and_staff_stations_ignored():
    s = hs.Story(STATIONS)
    s.on_table([('c1', 3, 't05', 'return_1', 1),          # 회수: pickup 테이블이 기다린다
                ('x1', 0, 'stall_3', 't04', 3),           # 실패: 놓는다
                ('r1', 2, '', 'stall_1', 1)], 0.0)        # 복귀·매장: 테이블 아님
    assert s.awaited(0.0) == ['t05']
    # 표에서 빠진 작업 (끝남으로 본다): HOLD_AFTER_S 뒤 놓는다
    s.on_table([], 5.0)
    assert s.awaited(34.0) == ['t05'] and s.awaited(35.5) == []
