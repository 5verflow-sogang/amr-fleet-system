"""음식·빈 그릇 주고받기 사람 쪽 (amr_gazebo.handoff_story): 누가 받나·언제 handoff_done을 내나 (계약_주고받기.md)"""
import json
import math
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
             'kGDone': hs.GUEST['done'], 'kGBackTurnRate': hs.BACK_TURN_RATE, 'kGPlaceMargin': hs.PLACE_MARGIN_S}
    for n, v in names.items():
        assert float(re.search(rf'constexpr double {n} = ([\d.]+);', src).group(1)) == v, n
    for kind, cname in (('stall_load', 'kStallLoad'), ('table_unload', 'kTableUnload'), ('table_load', 'kTableLoad'),
                        ('return_unload', 'kReturnUnload')):
        lo, hi = map(float, re.search(rf'Kind::{cname}: return {{([\d.]+), ([\d.]+)}}', src).groups())
        assert (lo, hi) == hs.RANGES[kind], kind
    g = hs.GUEST
    assert g['step_out'][1] <= g['dip'] < g['x1'] < g['x2'] < g['x3'] < g['undip'] < g['step_back'][0] \
        < g['step_back'][1] < g['done'] <= hs.RANGES['table_unload'][0] < g['end'] + 4
    # 받은 그릇을 식탁에 다 놓은 뒤(놓기 + kXferS 0.7) 앉기 띠로 내려간다 — 앉기 고르기(0.2 s)가 놓기 뒤 (12/5 guest-mix).
    # 놓기는 뒷걸음하며 식탁 쪽으로 다 돈 뒤 (C안). 놓기 시각 식은 handoff.hpp guest_place_el과 같은 모양이다
    xfer = float(re.search(r'constexpr double kXferS = ([\d.]+);', src).group(1))
    assert xfer == hs.XFER_S
    assert 'kGStepBack0 + std::max(kGStepBack1 - kGStepBack0, std::abs(turn) / kGBackTurnRate) + kGPlaceMargin' in src
    for turn in (0.0, 0.5, 1.0, 2.0, math.pi, -math.pi):
        place, sit, end = hs.guest_times(turn)
        assert g['step_back'][1] <= place and place + xfer + 0.05 <= sit < end <= g['end'] + 1e-9, turn
        assert place >= g['step_back'][0] + abs(turn) / hs.BACK_TURN_RATE + 0.3, turn   # 몸이 다 돈 뒤
    assert g['end'] == hs.guest_times(math.pi)[2]


def test_kind_and_station():
    assert hs.kind_of('stall_3', 'loading') == 'stall_load'
    assert hs.kind_of('t15', 'unloading') == 'table_unload'
    assert hs.kind_of('t15', 'loading') == 'table_load'
    assert hs.kind_of('return_2', 'unloading') == 'return_unload'
    assert hs.kind_of('L01', 'unloading') is None and hs.kind_of('stall_3', 'unloading') is None
    assert hs.station_at(STATIONS, 0.4, 2.8) == 't04'
    assert hs.station_at(STATIONS, 0.35, 2.0) == "t04"          # 0.9 m: 1.0 m 안이면 그 자리 (AMCL 도착 오차)
    assert hs.station_at(STATIONS, 0.35, 1.75) is None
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
    goal, face, z = s.guest_plan(h.guest, 100.0)             # 늦음: 앉은 채 식탁(축)을 본다 — 의자 위에서 돌지 않음
    assert goal is None and face == hs.seat_face(seat, hs.table_center(STATIONS['t04'])) and z == -hs.GUEST_SEATED_DIP_M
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
    assert s.due(80.0) == []
    # 12/5 총괄: 끝내 아무도 없으면 SAFETY_S(45 s)에 직원이 대신 받은 것으로 by staff 한 번
    assert s.waiting() and s.tick(44.9, {'far': (3.4, 1.7, True)}) == []
    notes = s.tick(45.0, {'far': (3.4, 1.7, True)})
    assert len(notes) == 1 and '직원이 대신 받음' in notes[0] and '받는 손님 없음' in notes[0]
    out = s.due(45.0)
    assert [json.loads(o.message()) for o in out] == [
        {'robot_id': 'amr_02', 'task_id': 'k1', 'phase': 'unloading', 'by': 'staff', 'station': 't04'}]
    assert s.due(200.0) == [] and s.tick(200.0, {}) == [] and not s.waiting()


def test_safety_net_when_station_unknown():
    # 정차 자리를 못 알아봐도(AMCL 도착 vs 정답 위치 1 m 넘게) 45 s에 가장 가까운 자리 이름으로 by staff
    s = hs.Story(STATIONS)
    far_off = (STATIONS['stall_3'][0] + 1.2, STATIONS['stall_3'][1])
    h, note = s.on_status('amr_01', 'k9', 1, 'loading', 0.0, far_off, GUESTS)
    assert h is None and '사람 동작이 없는 자리' in note
    assert s.due(44.0) == [] and s.tick(44.0, GUESTS) == []
    assert '사람 동작 없는 자리' in s.tick(45.0, GUESTS)[0]
    msg = json.loads(s.due(45.0)[0].message())
    assert msg['by'] == 'staff' and msg['task_id'] == 'k9' and msg['phase'] == 'loading' and msg['station']


def test_safety_net_cuts_slow_late_guest_and_sends_once():
    s = hs.Story(STATIONS)
    s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, T04, {})
    assert s.tick(40.0, {'routine_01': GUESTS['routine_01']})            # 40 s에 늦게 와 앉음 → 대본 끝은 47.8 s
    assert s.tick(45.0, {'routine_01': GUESTS['routine_01']})            # 45 s 안전망이 먼저
    out = s.due(45.0)
    assert len(out) == 1 and json.loads(out[0].message())['by'] == 'staff'
    assert s.due(50.0) == [] and s.guest_plan('routine_01', 46.0) is not None   # 일어나던 손님은 의자로 돌아간다
    # 계약 범위 안에 끝나는 보통 주고받기는 안전망에 안 걸린다
    s = hs.Story(STATIONS)
    h, _ = s.on_status('amr_03', 'k5', 1, 'loading', 0.0, T04, GUESTS)
    out = s.due(h.done_at())
    assert len(out) == 1 and json.loads(out[0].message())['by'] == 'guest'
    assert s.tick(100.0, GUESTS) == []


def test_late_guest_sits_and_takes_food():
    # 12/5 총괄 A: 단계 시작 때 빈 테이블 → 손님이 20 s 뒤 와 앉으면 그 순간 대본을 시작하고 대본 끝에 by guest
    s = hs.Story(STATIONS)
    h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, {'walker': (0.35, 2.5, False)})
    assert h.guest is None
    assert s.tick(110.0, {'walker': (-0.5, 1.0, False)}) == []          # 아직 걷는 중 (앉지 않음)
    notes = s.tick(120.0, {'routine_01': GUESTS['routine_01']})
    assert notes == ['amr_02 늦은 받는 손님 routine_01 (대기 20.0 s) @ t04 unloading']
    assert h.start() == 120.0 and h.done_at() == 120.0 + hs.GUEST['done']
    assert s.guest_plan('routine_01', 120.0 + hs.GUEST['dip'] + 0.1)[2] == -hs.GUEST_REACH_DIP_M   # 늦음 없이 바로 손 뻗기
    assert s.due(120.0 + hs.GUEST['done'] - 0.01) == []
    out = s.due(120.0 + hs.GUEST['done'])
    assert [json.loads(o.message())['by'] for o in out] == ['guest']
    assert s.tick(300.0, {}) == []                                       # 다시 붙이거나 직원 대신을 내지 않는다


def test_station_from_task_table_and_slightly_off_stop():
    # 12/5 총괄 C: 로봇이 정차 자리에서 조금 벗어나 서도(0.6~1.0 m), 위치를 아직 몰라도 주고받기는 시작한다
    s = hs.Story(STATIONS)
    off = (T04[0] + 0.8, T04[1])
    h, note = s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, off, GUESTS)
    assert h.station == 't04' and '0.80 m 벗어나' in note and h.guest in ('routine_01', 'routine_02')
    s = hs.Story(STATIONS)
    s.on_table([('k2', 0, 'stall_3', 't04', 1)], 0.0)
    h, _ = s.on_status('amr_02', 'k2', 1, 'unloading', 1.0, None, GUESTS)        # 위치 없음: 작업 표 dropoff
    assert h.station == 't04' and h.guest is not None
    h, _ = s.on_status('amr_03', 'k2', 1, 'loading', 1.0, (20.0, 20.0), GUESTS)   # 표의 pickup이 위치보다 먼저
    assert h.station == 'stall_3' and h.kind == 'stall_load'
    s = hs.Story(STATIONS)
    h, note = s.on_status('amr_02', 'k3', 1, 'unloading', 0.0, (T04[0] + 1.1, T04[1]), GUESTS)
    assert h is None and 't04' in note                                     # 1 m 밖: 사람 동작 없이 안전망만


def test_busy_guest_not_picked_twice():
    s = hs.Story(STATIONS)
    a, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, T04, {'routine_01': GUESTS['routine_01']})
    b, _ = s.on_status('amr_03', 'k2', 1, 'loading', 0.0, T04, {'routine_01': GUESTS['routine_01']})
    assert a.guest == 'routine_01' and b.guest is None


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
    h, note = s.on_status('amr_02', 'k1', 1, 'unloading', 0.0, (20.0, 20.0), GUESTS)
    assert h is None and '사람 동작이 없는 자리' in note                  # 사람 동작은 없고 안전망만 건다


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
    assert goal is None and z == -hs.GUEST_SEATED_DIP_M       # 그 자리에 앉기 (앉으며 끌리지 않게)
    assert s.guest_plan(h.guest, t_mid + hs.RETURN_S + 0.1) is None
    assert s.due(300.0) == []


def test_blocked_guest_sits_only_after_reaching_the_chair():
    # 12/5 총괄: 로봇·다른 손님에 막혀 늦은 손님은 시간이 다 돼도 통로에 앉지 않고, 의자 SIT_NEAR_M 안에 닿은 뒤에만 앉는다
    def walk_until_seated(s, gid, seat, t, far_until):
        far = (seat[0] + 0.5, seat[1])                        # 의자에서 0.5 m (막혀 서 있다)
        while t < far_until:
            goal, _, z = s.guest_plan(gid, t, far)
            assert goal == seat and z == 0.0, t               # 선 채 의자로 계속 걷는다
            t += 0.05
        near = (seat[0] + 0.2, seat[1])                       # 의자 0.25 m 안에 닿음
        goal, _, z = s.guest_plan(gid, t, near)
        assert goal is None and z == -hs.GUEST_SEATED_DIP_M  # 닿자마자 그 자리에 앉기 (이미 1 s 넘게 늦음)
        assert s.guest_plan(gid, t + hs.SIT_WALK_S + 0.1, near) is None
        assert gid not in s.returning

    # 거둔 손님 (로봇이 먼저 떠남)
    s = hs.Story(STATIONS)
    h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, GUESTS)
    t_mid = h.start() + 3.0
    s.on_status('amr_02', 'k1', 2, '', t_mid, T04, GUESTS)
    seat = GUESTS[h.guest][:2]
    walk_until_seated(s, h.guest, seat, t_mid + 0.1, t_mid + hs.RETURN_S + 5.0)

    # 다 받은 손님 (놓은 뒤 앉을 때 의자에서 멂)
    s = hs.Story(STATIONS)
    h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, GUESTS)
    seat = GUESTS[h.guest][:2]
    s.guest_plan(h.guest, h.start() + hs.GUEST['step_back'][0] + 0.01)   # 물러서기 시작 (돌 각도 정함)
    _, sit, end = hs.guest_times(h.back_turn)
    walk_until_seated(s, h.guest, seat, h.start() + sit + 0.01, h.start() + end + 5.0)
    assert s.due(300.0) and s.guest_plan(h.guest, 400.0, seat) is None    # done은 막힘과 상관없이 그대로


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


def test_receiving_guest_turns_only_while_standing():
    # 12/5 GCP story_on: 받는 손님이 앉은 채 로봇 쪽으로 120° 돌고, 받은 뒤 앉고 나서 130° 돌았다 (앉은손님_관문 ±5°).
    # 노드의 돌기·높이 법칙으로 대본을 돌려 본다: 앉아 있는 동안(z < -0.015) 돈 각도 5° 안, 손 뻗기 땐 로봇을 본다.
    # 로봇 쪽(북) 의자는 식탁을 보고 있어 180° 돌아야 한다
    import math
    from amr_gazebo.obstacle_motion import height_hold
    tc = hs.table_center(STATIONS['t04'])
    seats = {'west': (-0.27, 2.0), 'east': (0.97, 2.0), 'north': (0.05, tc[1] + 0.62)}
    for name, seat in seats.items():
        s = hs.Story(STATIONS)
        h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, {'g': (*seat, True)})
        assert h.guest == 'g', name
        f = hs.seat_face(seat, tc)
        yaw, z, dt = math.atan2(f[1] - seat[1], f[0] - seat[0]), -hs.GUEST_SEATED_DIP_M, 0.01
        sit_yaw, worst, t = yaw, 0.0, 99.0
        while t < h.start() + hs.GUEST['end'] + 1.0:
            plan = s.guest_plan('g', t)
            if plan is not None:
                _, face, z_goal = plan
                err = math.atan2(face[1] - seat[1], face[0] - seat[0]) - yaw
                err = math.atan2(math.sin(err), math.cos(err))
                w_max = s.turn_max('g', t)
                yaw += max(-w_max, min(w_max, hs.HANDOFF_TURN_GAIN * err)) * dt
                z += height_hold(z, z_goal, hs.HANDOFF_Z_GAIN, hs.HANDOFF_Z_MAX_V) * dt
            if -0.05 < z < -0.015:       # 앉아 있다 (손 뻗기 -0.07은 선 자세)
                d = math.atan2(math.sin(yaw - sit_yaw), math.cos(yaw - sit_yaw))
                worst = max(worst, abs(math.degrees(d)))
            else:
                sit_yaw = yaw
            el = t - h.start()
            if hs.GUEST['dip'] + 0.05 <= el < hs.GUEST['undip']:
                to_robot = math.atan2(T04[1] - seat[1], T04[0] - seat[0]) - yaw
                assert abs(math.degrees(math.atan2(math.sin(to_robot), math.cos(to_robot)))) < 15.0, (name, el)
            t += dt
        assert worst <= 5.0, (name, worst)
        end = yaw - math.atan2(f[1] - seat[1], f[0] - seat[0])
        end = math.atan2(math.sin(end), math.cos(end))
        assert abs(math.degrees(end)) < 3.0, (name, math.degrees(end))   # 앉은 뒤 식탁 축을 본다 (다시 돌지 않음)


def test_receiving_guest_keeps_off_robot_that_stopped_toward_chair():
    # 12/5 총괄 안전 검토: 로봇이 Nav2 도착 허용(0.25 m)만큼 의자 쪽으로 어긋나 서도, 한 걸음 나온 손님 몸 가운데는
    # 실제 로봇 가운데에서 STEP_KEEP_M(로봇 반길이 0.28 + 몸 0.25 + 여유) 밖, 손은 실제 로봇 쪽을 본다
    import math
    for gid in ('routine_01', 'routine_02'):
        seat = GUESTS[gid][:2]
        d = math.hypot(seat[0] - T04[0], seat[1] - T04[1])
        robot = (T04[0] + (seat[0] - T04[0]) / d * 0.25, T04[1] + (seat[1] - T04[1]) / d * 0.25)
        s = hs.Story(STATIONS)
        h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, robot, {gid: GUESTS[gid]})
        assert h.guest == gid and h.robot_xy == robot
        for el in (hs.GUEST['step_out'][1], 3.0, hs.GUEST['undip']):
            goal, face, _ = s.guest_plan(gid, h.start() + el)
            assert face == robot
            assert math.hypot(goal[0] - robot[0], goal[1] - robot[1]) >= hs.STEP_KEEP_M - 1e-9, (gid, el)


def test_received_guest_steps_back_turning_slowly_and_finishes_after_robot_leaves():
    # 12/5 연우 C안: 받은 손님은 몸을 돌려 걷지 않고 의자 쪽으로 한 걸음 뒷걸음하며 1.2 rad/s로 식탁 쪽을 본다.
    # 로봇은 done 7.8에 떠나도(다른 단계) 손님은 그 대본(놓기·앉기)을 이어 한다 — 예전에는 '거두기'(RETURN_S)로 바뀌었다
    import math
    tc = hs.table_center(STATIONS['t04'])
    for name, seat in {'east': (0.97, 2.0), 'north': (0.05, tc[1] + 0.62)}.items():
        s = hs.Story(STATIONS)
        h, _ = s.on_status('amr_02', 'k1', 1, 'unloading', 100.0, T04, {'g': (*seat, True)})
        st = h.start()
        assert s.turn_max('g', st + 3.0) == hs.HANDOFF_TURN_MAX
        goal, face, z = s.guest_plan('g', st + hs.GUEST['step_back'][0] + 0.01)
        assert goal == seat and z == 0.0
        assert s.turn_max('g', st + hs.GUEST['step_back'][0] + 0.01) == hs.BACK_TURN_RATE
        place, sit, end = hs.guest_times(h.back_turn)
        f = hs.seat_face(seat, tc)
        want = math.atan2(f[1] - seat[1], f[0] - seat[0])
        out = s.guest_plan('g', st + 2.5)[0]
        face0 = math.atan2(T04[1] - out[1], T04[0] - out[0])
        assert abs(math.atan2(math.sin(want - face0 - h.back_turn), math.cos(want - face0 - h.back_turn))) < 1e-9
        # done 뒤 로봇이 떠남
        assert [x.robot for x in s.due(st + hs.GUEST['done'])] == ['amr_02']
        s.on_status('amr_02', 'k1', 1, 'move_to_base', st + hs.GUEST['done'] + 0.2, T04, {'g': (*seat, False)})
        assert 'g' not in s.returning and 'g' in s.finishing
        assert s.guest_plan('g', st + sit - 0.05)[2] == 0.0               # 놓는 동안 선 채
        assert s.turn_max('g', st + sit - 0.05) == hs.BACK_TURN_RATE
        assert s.guest_plan('g', st + sit + 0.05)[2] == -hs.GUEST_SEATED_DIP_M   # 놓은 뒤 앉음
        assert s.guest_plan('g', st + end + 0.01) is None
        assert s.guest_plan('g', st + hs.GUEST['end'] + 0.01) is None and 'g' not in s.finishing
        print(name, round(math.degrees(h.back_turn)), 'place', round(place, 2), 'sit', round(sit, 2))
