"""4시간 운용에서 사람 손이 필요해지던 관제 장부 문제. rclpy 없이 돈다.

수시 충전 정책 점검(11/30, 연우) 3갈래 재현:

1. 로봇이 5 s 넘게 끊겼다 돌아오거나 서버를 다시 켜면 서버가 그 로봇의 충전 장부를 잊었다 (가·나·다).
2. 충전기를 떠나는 중인 로봇을 "곧 빔"으로 안 세서 기회 충전을 하나 더 끊었다 (가·나).
3. 회수 순서가 배터리보다 단계를 먼저 봐서 30 %대로 충전기에 가는 로봇을 80 % 충전 중 로봇보다 먼저 일에 썼다.
시나리오는 점검 때 재현 스크립트(test_audit_1130.py)를 옮긴 것이다. 1-다는 로봇이 취소에 답하는 것까지 흉내 낸다.

생존 감시 점검(12/3): amr_bt가 다시 뜨면 맡은 작업을 잊는데 상태는 계속 와서 회수되지 않았다 (orphan_timeout_s).
"""

from dataclasses import replace

import pytest
from test_dispatcher import CHARGING_MODE, OPP_CHARGERS, _three_charging, job, opp, robot, robots_at, tick

from amr_fleet_core.charging import REASON_OPPORTUNITY, REASON_REQUIRED
from amr_fleet_manager.dispatcher import (CANCEL_CONFLICT, CANCEL_REQUIRED_SLOT, ERROR_CANCELED, STATE_COMPLETED,
                                          STATE_FAILED, STATE_IN_PROGRESS)

BUSY = 1
XY = {s.name: s.xy for s in OPP_CHARGERS}


def report(d, now, skip=()):
    """살아 있는 로봇이 지금 상태를 그대로 다시 보고한다 (skip은 끊긴 로봇)."""
    for rid, r in list(d.robots.items()):
        if rid not in skip:
            d.update_robot(r.info, r.task_id, now)


def station_of(d, rid):
    return next((s.station for s in d.sessions.values() if s.robot_id == rid), None)


def make_busy(d, rids, now):
    """rids 로봇에게 일을 주고 진행 중으로 만든다."""
    for rid in rids:
        d.add_task(job(f'w_{rid}', (float(rid[-1]), 0.0), dropoff=(float(rid[-1]), 5.0)), received_at=now)
    commands, _ = tick(d, now)
    for c in commands:
        if c.task_id.startswith('w_'):
            d.on_ack(c.robot_id, c.assignment_id, True, now=now)
            d.on_status(c.task_id, c.robot_id, STATE_IN_PROGRESS, now=now, phase='move_to_pickup')
            d.update_robot(robot(c.robot_id, (4.0, 2.0), mode=BUSY, battery=90.0), c.task_id, now)
    return commands


def answer_cancels(d, cancels, now):
    """로봇이 취소를 받아 FAILED(취소)를 보고하고 IDLE이 된다."""
    for x in cancels:
        if x.first:
            d.on_status(x.task_id, x.robot_id, STATE_FAILED, ERROR_CANCELED, now=now + 0.2)
            r = d.robots[x.robot_id].info
            d.update_robot(robot(x.robot_id, r.xy, battery=r.battery_percent), '', now + 0.3)


def wait_for(d, task_id, start, limit_s=60):
    """task_id가 맡겨질 때까지 1 s씩 돌린다. 기다린 시간 [s] (못 맡기면 None)."""
    for k in range(limit_s + 1):
        now = start + k
        report(d, now)
        _, cancels = tick(d, now)
        answer_cancels(d, cancels, now)
        if d.tasks[task_id].assignee:
            return k
    return None


# ---- 1. 끊겼다 돌아온 로봇의 충전 장부 ----

def _lose(d, rid, start, end):
    """rid의 상태가 start~end 동안 끊긴다 (노드처럼 0.5 s마다 회수·계획)."""
    now = start
    while now < end:
        now += 0.5
        report(d, now, skip=(rid,))
        d.reclaim_lost(now)
        tick(d, now)
    return now


def test_1a_lost_en_route_robot_keeps_its_charger():
    # 1호(50 %)가 기회 충전으로 충전기에 가다 6 s 끊긴다. 그사이 2호가 그 충전기 근처에서 30 % 밑으로 일을 끝낸다
    d = opp()
    robots_at(d, [50.0, 90.0, 90.0, 90.0, 90.0], 6.0)
    commands, _ = tick(d, 6.0)
    c = next(c for c in commands if c.robot_id == 'amr_01')
    s1 = d.sessions[c.task_id]
    d.on_ack('amr_01', c.assignment_id, True, now=6.5)
    d.on_status(c.task_id, 'amr_01', STATE_IN_PROGRESS, now=6.5, phase='move_to_dropoff')
    d.update_robot(robot('amr_01', (1.5, -5.0), mode=BUSY, battery=49.5), c.task_id, 7.0)
    _lose(d, 'amr_01', 7.0, 13.0)
    assert station_of(d, 'amr_01') is None                       # 끊긴 동안은 장부에서 빠진다 (그 충전기는 놓는다)
    d.update_robot(robot('amr_02', (2.0, -8.0), battery=25.0), '', 13.5)
    report(d, 13.5, skip=('amr_01', 'amr_02'))
    tick(d, 13.5)
    assert station_of(d, 'amr_02') == s1.station                  # 그 충전기를 2호에게 줬다
    # 1호가 c1 도착 직전에 돌아와 옛 충전 작업을 계속 보고한다
    d.update_robot(robot('amr_01', (2.0, -9.0), mode=BUSY, battery=49.0), c.task_id, 14.0)
    report(d, 14.0, skip=('amr_01',))
    _, cancels = tick(d, 14.0)
    # 장부를 같은 충전기로 다시 만들고, 둘 다 아직 가는 중이니 먼저 맡았던 1호가 남고 2호를 비킨다
    assert station_of(d, 'amr_01') == s1.station and d.robots['amr_01'].task_id == c.task_id
    s2 = next(s for s in d.sessions.values() if s.robot_id == 'amr_02')
    assert s2.cancel_reason == CANCEL_CONFLICT
    assert [(x.robot_id, x.first) for x in cancels] == [('amr_02', True)]
    # 2호는 취소가 끝나면 다른 빈 충전기로 필수 충전을 받는다 (한 충전기에 두 대가 가지 않는다)
    answer_cancels(d, cancels, 14.0)
    report(d, 15.0)
    tick(d, 15.0)
    assert station_of(d, 'amr_02') not in (None, s1.station)
    assert next(s for s in d.sessions.values() if s.robot_id == 'amr_02').reason == REASON_REQUIRED


def test_1a_returning_robot_yields_when_other_already_on_charger():
    # 돌아온 로봇은 아직 가는 중인데 그 충전기에서 다른 로봇이 이미 충전 중이면, 돌아온 로봇 쪽을 취소한다
    d = opp()
    _three_charging(d)                                           # 1·2·3호가 c1·c2·c3에서 충전 중
    s1 = next(s for s in d.sessions.values() if s.robot_id == 'amr_01')
    assert s1.station == 'charger_c1'
    # 서버 재시작 뒤처럼 모르는 충전 작업: 가장 가까운 충전기(c1)로 본다
    d.update_robot(robot('amr_04', (1.0, -5.0), mode=BUSY, battery=40.0), 'charge_opp_amr_04_0099', 8.0)
    s4 = next(s for s in d.sessions.values() if s.robot_id == 'amr_04')
    assert s4.station == 'charger_c1' and s4.cancel_reason == CANCEL_CONFLICT
    assert not s1.cancel_reason


@pytest.mark.parametrize('lost', [False, True])
def test_1b_lost_while_charging_can_still_be_recalled(lost):
    # 1·2·3호 기회 충전 중, 4·5호 일하는 중. 1호가 6 s 끊겼다 돌아와 c1에서 옛 작업으로 계속 충전한다. 새 작업 1건:
    # 끊김이 없을 때처럼 바로 회수해 맡긴다 (전에는 1호를 '곧 빌 로봇'으로 세서 60 s 기다렸다)
    d = opp()
    _three_charging(d)
    make_busy(d, ['amr_04', 'amr_05'], 8.0)
    s1 = next(s for s in d.sessions.values() if s.robot_id == 'amr_01')
    if lost:
        _lose(d, 'amr_01', 8.0, 14.0)
    d.update_robot(robot('amr_01', XY[s1.station], mode=CHARGING_MODE, battery=60.0), s1.task_id, 14.5)
    report(d, 14.5, skip=('amr_01',))
    tick(d, 14.5)
    s = next(s for s in d.sessions.values() if s.robot_id == 'amr_01')
    assert (s.task_id, s.station, s.reason) == (s1.task_id, s1.station, REASON_OPPORTUNITY)
    d.add_task(job('t9', (2.0, -9.0)), received_at=15.0)
    waited = wait_for(d, 't9', 15.0)
    assert waited is not None and waited <= 2, f't9가 {waited} s 기다림 (lost={lost})'


def test_1c_server_restart_rebuilds_charging_ledger():
    # 2대가 충전 중이고 3대가 일하는 중에 서버를 다시 켠다: 충전 중인 로봇의 장부를 다시 만들어 회수할 수 있다
    d = opp()
    for i, (name, b) in enumerate([('charger_c1', 50.0), ('charger_c2', 60.0)], start=1):
        d.update_robot(robot(f'amr_0{i}', XY[name], mode=CHARGING_MODE, battery=b), f'charge_opp_amr_0{i}_0007', 0.0)
    for rid in ('amr_03', 'amr_04', 'amr_05'):
        d.update_robot(robot(rid, (float(rid[-1]), 0.0), battery=90.0), '', 0.0)
    tick(d, 0.0)
    assert sorted((s.robot_id, s.station, s.reason) for s in d.sessions.values()) == [
        ('amr_01', 'charger_c1', REASON_OPPORTUNITY), ('amr_02', 'charger_c2', REASON_OPPORTUNITY)]
    make_busy(d, ['amr_03', 'amr_04', 'amr_05'], 1.0)
    d.add_task(job('t9', (2.0, -9.0)), received_at=2.0)
    waited = wait_for(d, 't9', 2.0)
    assert waited is not None and waited <= 2
    # 새로 만드는 충전 작업 번호가 돌아온 로봇의 옛 번호(0007)와 겹치지 않는다
    assert d._next_charge > 7


# ---- 2. 충전기를 떠나는 중인 로봇은 곧 빈다 ----

def _exiting_case(how):
    d = opp()
    _three_charging(d)                                           # amr_01→c1(50), amr_02→c2(60), amr_03→c3(70)
    report(d, 19.0)
    s2 = next(s for s in d.sessions.values() if s.robot_id == 'amr_02')
    if how == 'completed':
        # 2호가 100 %로 충전을 끝냈다 (아직 충전기 위, 대기 위치로 갈 차례)
        d.on_status(s2.task_id, 'amr_02', STATE_COMPLETED, now=20.0)
        d.update_robot(robot('amr_02', XY['charger_c2'], battery=100.0), '', 20.0)
        needy = 'amr_04'
    else:
        # 대기 작업으로 한 대를 회수했고, 그 로봇이 일을 받아 출발 직전이다 (아직 충전기 반경 안)
        make_busy(d, ['amr_04', 'amr_05'], 19.0)
        d.add_task(job('t9', (4.0, -9.0)), received_at=19.5)
        tick(d, 19.5)
        # 회수 취소는 일을 줄 때(19.0, 예측 몫) 이미 나갔을 수 있다: 취소를 보낸 장부 모두 답한다
        rec = [s for s in d.sessions.values() if s.cancel_assignment_id]
        assert len(rec) == 1
        d.on_status(rec[0].task_id, rec[0].robot_id, STATE_FAILED, ERROR_CANCELED, now=19.9)
        r = d.robots[rec[0].robot_id].info
        d.update_robot(robot(r.robot_id, r.xy, battery=r.battery_percent), '', 20.0)
        commands, _ = tick(d, 20.0)
        c = next(c for c in commands if c.task_id == 't9')
        d.on_ack(c.robot_id, c.assignment_id, True, now=20.0)
        d.on_status('t9', c.robot_id, STATE_IN_PROGRESS, now=20.0, phase='move_to_pickup')
        r = d.robots[c.robot_id].info
        d.update_robot(robot(c.robot_id, r.xy, mode=BUSY, battery=r.battery_percent), 't9', 20.0)
        needy = 'amr_05'
        d.on_status(d.robots[needy].task_id, needy, STATE_COMPLETED, now=20.5)
    # 그때 다른 로봇이 30 % 밑으로 일을 끝냄 → 필수 충전이 필요하다
    d.update_robot(robot(needy, (5.0, -6.0), battery=25.0), '', 20.5)
    report(d, 20.5, skip=(needy,))
    return d, needy


@pytest.mark.parametrize('how', ['completed', 'demand'])
def test_2_exiting_charger_counts_as_freeing(how):
    d, needy = _exiting_case(how)
    _, cancels = tick(d, 20.5)
    assert [c for c in cancels if c.first] == []                  # 기회 충전을 더 끊지 않는다
    assert d.charge_slot_waiting == [needy]
    # 떠나는 로봇이 반경을 벗어나면 그 충전기로 간다
    leaving = next(rid for rid in d.exiting)
    station = d.exiting[leaving]
    r = d.robots[leaving]
    d.update_robot(robot(leaving, (15.0, 0.0), mode=r.info.mode, battery=r.info.battery_percent), r.task_id, 22.5)
    report(d, 22.5, skip=(leaving,))
    tick(d, 22.5)
    assert station_of(d, needy) == station


def test_2_exiting_robot_that_never_leaves_is_not_waited_for_forever():
    # 떠나야 할 로봇이 exit_timeout_s(30 s) 넘게 충전기 반경 안에 남으면(막힘) 그 충전기는 잡힌 것으로 보고 기회 충전을 비킨다
    d, needy = _exiting_case('completed')
    _, cancels = tick(d, 20.5)
    assert [c for c in cancels if c.first] == []
    for now in (30.0, 45.0):                                      # 출차 중이 된 때(19 s 보고) + 30 s 안
        report(d, now)
        _, cancels = tick(d, now)
        assert [c for c in cancels if c.first] == []
    report(d, 51.0)
    _, cancels = tick(d, 51.0)
    assert [(d.sessions[c.task_id].cancel_reason) for c in cancels if c.first] == [CANCEL_REQUIRED_SLOT]


# ---- 3. 회수 순서 ----

def test_3_recall_prefers_charged_robot_over_low_one_on_the_way():
    # 1호는 30.8 %로 충전기에 가는 중, 2호는 80 %로 충전 중. 새 작업은 2호를 회수해 맡긴다
    d = opp()
    robots_at(d, [31.0, 80.0, 90.0, 90.0, 90.0], 6.0)
    commands, _ = tick(d, 6.0)
    for c in commands:
        d.on_ack(c.robot_id, c.assignment_id, True, now=6.5)
    s2 = next(s for s in d.sessions.values() if s.robot_id == 'amr_02')
    d.on_status(s2.task_id, 'amr_02', STATE_IN_PROGRESS, now=7.0, phase='charging')
    d.update_robot(robot('amr_02', XY[s2.station], mode=CHARGING_MODE, battery=80.0), s2.task_id, 7.0)
    s1 = next(s for s in d.sessions.values() if s.robot_id == 'amr_01')
    d.on_status(s1.task_id, 'amr_01', STATE_IN_PROGRESS, now=7.0, phase='move_to_dropoff')
    d.update_robot(robot('amr_01', (1.5, -4.0), mode=BUSY, battery=30.8), s1.task_id, 7.0)
    make_busy(d, ['amr_03', 'amr_04', 'amr_05'], 8.0)
    report(d, 9.0)
    d.add_task(job('t9', (3.0, -5.0)), received_at=9.0)
    _, cancels = tick(d, 9.0)
    assert [x.robot_id for x in cancels if x.first] == ['amr_02']


def test_3_low_robot_is_still_recalled_when_it_is_the_only_one():
    # 뒤로 보낼 뿐 빼지는 않는다: 기회 충전 로봇이 30 %대 한 대뿐이면 그 로봇을 회수한다
    d = opp(recall_low_margin_percent=10.0)
    robots_at(d, [31.0, 90.0, 90.0, 90.0, 90.0], 6.0)
    commands, _ = tick(d, 6.0)
    c = next(c for c in commands if c.robot_id == 'amr_01')
    d.on_ack('amr_01', c.assignment_id, True, now=6.5)
    d.on_status(c.task_id, 'amr_01', STATE_IN_PROGRESS, now=7.0, phase='move_to_dropoff')
    d.update_robot(robot('amr_01', (1.5, -4.0), mode=BUSY, battery=30.8), c.task_id, 7.0)
    make_busy(d, ['amr_02', 'amr_03', 'amr_04', 'amr_05'], 8.0)
    report(d, 9.0)
    d.add_task(job('t9', (3.0, -5.0)), received_at=9.0)
    _, cancels = tick(d, 9.0)
    assert [x.robot_id for x in cancels if x.first] == ['amr_01']


# ---- 로봇 프로그램(amr_bt) 재시작: 상태는 계속 오는데 맡은 작업을 잊었다 (12/3 생존 감시) ----

def test_orphaned_task_is_reclaimed_after_robot_program_restart():
    from test_dispatcher import make, task
    d = make(reclaim_timeout_s=5.0, orphan_timeout_s=15.0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.update_robot(robot('amr_02', (10.0, 0.0)), '', 0.0)
    d.add_task(task('t1'))
    [c], _ = d.assign(0.0)
    assert c.robot_id == 'amr_01'
    # Ack 전에는 작업 없음 보고가 정상이다 (명령이 아직 안 닿음)
    d.update_robot(robot('amr_01'), '', 1.0)
    assert d.reclaim_orphans(20.0) == []
    d.on_ack('amr_01', c.assignment_id, True, now=1.5)
    d.update_robot(robot('amr_01', mode=BUSY), 't1', 2.0)
    # amr_bt가 죽었다 다시 떴다: 상태는 끊김 없이 오지만(회수 안 됨) 작업 없음
    for now in (3.0, 10.0, 17.0):
        d.update_robot(robot('amr_01'), '', now)
        d.update_robot(robot('amr_02', (10.0, 0.0)), '', now)
        assert d.reclaim_lost(now) == []
    assert d.reclaim_orphans(17.0) == []                          # 3 s부터 14 s
    d.update_robot(robot('amr_01'), '', 18.0)
    assert d.reclaim_orphans(18.0) == [('t1', 'amr_01')]
    assert (d.tasks['t1'].assignee, d.tasks['t1'].reclaims, d.robots['amr_01'].task_id) == ('', 1, '')
    [again], _ = d.assign(18.0)
    assert again.task_id == 't1'


def test_orphan_check_off_by_default_and_reset_by_task_report():
    from test_dispatcher import make, task
    off = make()
    off.update_robot(robot('amr_01'), '', 0.0)
    off.add_task(task('t1'))
    [c], _ = off.assign(0.0)
    off.on_ack('amr_01', c.assignment_id, True, now=0.5)
    off.update_robot(robot('amr_01'), '', 100.0)
    assert off.reclaim_orphans(100.0) == []
    # 잠깐 작업 없음을 보고했다가 다시 작업을 보고하면 처음부터 다시 잰다
    d = make(orphan_timeout_s=15.0)
    d.update_robot(robot('amr_01'), '', 0.0)
    d.add_task(task('t1'))
    [c], _ = d.assign(0.0)
    d.on_ack('amr_01', c.assignment_id, True, now=0.5)
    d.update_robot(robot('amr_01'), '', 1.0)
    d.update_robot(robot('amr_01', mode=BUSY), 't1', 10.0)
    d.update_robot(robot('amr_01'), '', 11.0)
    assert d.reclaim_orphans(20.0) == []
    d.update_robot(robot('amr_01'), '', 26.0)
    assert d.reclaim_orphans(26.0) == [('t1', 'amr_01')]


def test_report_helper_keeps_robot_state():
    # report()는 상태를 바꾸지 않고 다시 보낸다 (위 시험들의 전제)
    d = opp()
    robots_at(d, [50.0], 0.0)
    before = replace(d.robots['amr_01'].info)
    report(d, 1.0)
    assert d.robots['amr_01'].info == before and d.robots['amr_01'].last_seen == 1.0
