"""rosbag 기록 → Fleet 지표 변환 로직. rclpy 없이 메시지 대신 SimpleNamespace로 돈다."""

import csv
import json
from types import SimpleNamespace as NS

import pytest

from amr_fleet_manager.fleet_metrics import SimClock
from amr_fleet_manager.fleet_metrics import (robot_ids, FLEET_LATENCY_HEADER, RECOVERY_HEADER, RESPONSE_TIME_HEADER,
                                             ROBOT_STATES_HEADER, STALLS_HEADER, TASK_OUTCOMES_HEADER, ZONE_WAITS_HEADER,
                                             Cutoff, Record, convert, fleet_latency, observation_start, read_kill_events,
                                             recovery, response_time, robot_states, slim_record, stalls, task_outcomes,
                                             zone_waits)


def stamp(sec, nanosec=0):
    return NS(sec=sec, nanosec=nanosec)


def heartbeat(seq, epoch=1):
    return NS(epoch=epoch, seq=seq)


def assignment(assignment_id, robot, sec, task_id='t1', action=0):
    return NS(assignment_id=assignment_id, robot_id=robot, action=action, header=NS(stamp=stamp(sec)),
              task=NS(task_id=task_id))


def ack(assignment_id, robot, sec):
    return NS(assignment_id=assignment_id, robot_id=robot, assignment_stamp=stamp(sec))


def odom(vx, sec, wz=0.0):
    return NS(header=NS(stamp=stamp(sec)), twist=NS(twist=NS(linear=NS(x=vx, y=0.0), angular=NS(z=wz))))


def rec(topic, t, msg, data=None):
    # 같은 메시지면 같은 바이트 (원본·중계본 짝짓기)
    return Record(topic, t, data if data is not None else repr(vars(msg)).encode(), msg)


CUTOFF = Cutoff(end=100.0, delay_ms=200.0, grace_s=1.0, resend_grace_s=5.0)


def test_cutoff():
    assert CUTOFF.latency == pytest.approx(98.8)
    assert CUTOFF.ack == pytest.approx(93.8)
    assert CUTOFF.as_meta()['ack_cutoff'] == pytest.approx(93.8)


def test_fleet_latency_delivered_lost_and_cutoff():
    hb1, hb2, hb3 = heartbeat(0), heartbeat(1), heartbeat(2)
    records = [
        rec('/fleet/heartbeat', 10.0, hb1),
        rec('/amr_01/fleet/heartbeat', 10.2, hb1),
        rec('/amr_02/fleet/heartbeat', 10.25, hb1),
        rec('/fleet/heartbeat', 20.0, hb2),
        rec('/amr_01/fleet/heartbeat', 20.2, hb2),       # amr_02는 손실
        rec('/fleet/heartbeat', 99.0, hb3),               # 관측 마감(98.8) 뒤
    ]
    rows = fleet_latency(records, CUTOFF)
    table = {(r[1], r[2]): r for r in rows}
    assert len(rows) == 6
    assert table[('amr_01', '1:0')][4:] == ['10.200000', '200.000', '1']
    assert table[('amr_02', '1:1')][4:] == ['', '', '0']
    assert table[('amr_01', '1:2')][6] == ''               # 판정 안 함
    assert all(r[0] == 'heartbeat' for r in rows)


def test_fleet_latency_matches_by_bytes_not_key():
    # 로봇마다 request_id가 겹쳐도 바이트가 다르면 다른 메시지다
    a = NS(request_id=1, robot_id='amr_01')
    b = NS(request_id=1, robot_id='amr_02')
    records = [
        rec('/fleet/zone_grants', 1.0, a),
        rec('/fleet/zone_grants', 2.0, b),
        rec('/amr_01/fleet/zone_grants', 2.5, b),         # b가 먼저 도착
        rec('/amr_01/fleet/zone_grants', 3.0, a),
    ]
    rows = fleet_latency(records, CUTOFF, robots=['amr_01'])
    assert [(r[2], r[5]) for r in rows] == [('1', '2000.000'), ('1', '500.000')]


def test_fleet_latency_resend_uses_first():
    a = assignment(7, 'amr_01', 5)
    records = [
        rec('/fleet/task_assignments', 5.0, a),
        rec('/fleet/task_assignments', 6.0, a),          # 재전송: 같은 바이트
        rec('/amr_01/fleet/task_assignments', 6.1, a),
        rec('/amr_01/fleet/task_assignments', 6.3, a),
    ]
    [row] = fleet_latency(records, CUTOFF)
    assert row[:4] == ['task_assignments', 'amr_01', '7', '5.000000']
    assert row[5] == '1100.000'


def test_response_time_with_ack_resend_and_odom():
    a = assignment(3, 'amr_01', 50, task_id='task_s0_0001')
    records = [
        rec('/amr_01/odom', 9.0, odom(0.5, 49)),           # 명령 전 움직임은 무시
        rec('/fleet/task_assignments', 10.0, a),
        rec('/fleet/task_assignments', 11.0, a),
        rec('/amr_01/odom', 10.1, odom(0.0, 50)),
        rec('/amr_01/odom', 10.3, odom(0.0, 50, wz=0.1)),  # 제자리 회전도 응답
        rec('/fleet/task_assignment_acks', 11.2, ack(3, 'amr_01', 50)),
    ]
    [row] = response_time(records, CUTOFF)
    assert dict(zip(RESPONSE_TIME_HEADER, row)) == {
        'cmd_time': '10.000000', 'response_time': '10.300000', 'latency_ms': '300.000', 'robot': 'amr_01',
        'task_id': 'task_s0_0001', 'latency_sim_ms': '0.000', 'assignment_id': 3,
        'ack_time': '11.200000', 'ack_rtt_ms': '1200.000', 'resends': 1,
        # 장애 주입기 중계본이 없으면 수신 기준은 비운다
        'recv_time': '', 'latency_recv_ms': '',
        # 명령 직전 odom(9.0 s)이 움직이는 중이었다
        'moving_at_cmd': '1',
        # RobotState가 없으면 첫 목표에 있었는지 모른다
        'at_goal_at_cmd': ''}


def test_response_time_marks_robot_moving_at_command():
    a = assignment(1, 'amr_01', 20)
    stopped = [rec('/amr_01/odom', 19.9, odom(0.0, 19)), rec('/fleet/task_assignments', 20.0, a),
               rec('/amr_01/odom', 20.2, odom(0.3, 20))]
    no_odom_before = [rec('/fleet/task_assignments', 20.0, a), rec('/amr_01/odom', 20.2, odom(0.3, 20))]
    col = RESPONSE_TIME_HEADER.index('moving_at_cmd')
    assert response_time(stopped, CUTOFF)[0][col] == '0'
    assert response_time(no_odom_before, CUTOFF)[0][col] == ''   # 판단할 odom이 없으면 비운다


def test_response_time_marks_robot_already_at_first_goal():
    # 픽업 지점에 서 있던 로봇은 Nav2가 바로 도착 처리해 첫 움직임이 싣기 대기 뒤에 온다 (11/2 station_resv 7 s)
    def pose(x, y):
        return NS(position=NS(x=x, y=y))

    def state(x, y):
        return NS(robot_id='amr_01', pose=pose(x, y))

    def task(task_type):
        return NS(task_id='t1', task_type=task_type, pickup_pose=pose(5.0, 0.0), dropoff_pose=pose(0.0, 0.0))

    def flag(task_type, x):
        a = assignment(1, 'amr_01', 20)
        a.task = task(task_type)
        records = [rec('/fleet/robot_states', 19.5, state(x, 0.0)), rec('/fleet/task_assignments', 20.0, a)]
        return response_time(records, CUTOFF)[0][RESPONSE_TIME_HEADER.index('at_goal_at_cmd')]

    assert flag(0, 4.9) == '1'     # 배송: 픽업 0.1 m 앞
    assert flag(0, 4.0) == '0'     # 픽업 1 m 앞이면 움직인다
    assert flag(1, 0.1) == '1'     # 충전·복귀처럼 픽업이 없으면 배달지 기준
    assert flag(0, 0.1) == '0'
    a = assignment(1, 'amr_01', 20)
    assert response_time([rec('/fleet/task_assignments', 20.0, a)], CUTOFF)[0][-1] == ''   # RobotState 없음


def test_response_time_separates_epochs_and_skips():
    records = [
        # 서버 재시작 전후로 assignment_id 1이 두 번: stamp로 가른다
        rec('/fleet/task_assignments', 10.0, assignment(1, 'amr_01', 10)),
        rec('/fleet/task_assignments', 30.0, assignment(1, 'amr_01', 30)),
        rec('/fleet/task_assignment_acks', 30.1, ack(1, 'amr_01', 30)),
        # 취소는 응답 시간 대상이 아니다
        rec('/fleet/task_assignments', 40.0, assignment(2, 'amr_01', 40, action=1)),
        # Ack 관측 마감(93.8) 뒤 명령은 행을 만들지 않는다
        rec('/fleet/task_assignments', 95.0, assignment(3, 'amr_01', 95)),
    ]
    rows = response_time(records, CUTOFF)
    assert [(r[0], r[7], r[9]) for r in rows] == [('10.000000', '', 0), ('30.000000', '30.100000', 0)]
    # odom이 없으면 응답 시각은 비운다 (가짜 로봇)
    assert rows[0][1] == '' and rows[0][2] == ''


def test_convert_writes_files_and_meta(tmp_path):
    hb = heartbeat(0)
    records = [rec('/fleet/heartbeat', 1.0, hb), rec('/amr_01/fleet/heartbeat', 1.1, hb),
               rec('/fleet/task_assignments', 2.0, assignment(1, 'amr_01', 2)), rec('/fleet/heartbeat', 20.0, heartbeat(1))]
    (tmp_path / 'meta.json').write_text(json.dumps({'scenario': 'smoke'}))
    convert(records, tmp_path, delay_ms=100.0)

    with (tmp_path / 'fleet_latency.csv').open(newline='') as f:
        assert next(csv.reader(f)) == FLEET_LATENCY_HEADER
    with (tmp_path / 'response_time.csv').open(newline='') as f:
        assert len(list(csv.reader(f))) == 2
    meta = json.loads((tmp_path / 'meta.json').read_text())
    assert meta['scenario'] == 'smoke'
    assert meta['observation_cutoff']['cutoff'] == pytest.approx(20.0 - 0.1 - 1.0)
    assert meta['observation_cutoff']['start'] == pytest.approx(1.1 - 0.1)

    with pytest.raises(ValueError):
        convert([], tmp_path, delay_ms=0.0)


def test_warmup_before_relay_subscribed_not_judged():
    # 녹화기가 원본(/fleet)을 먼저 구독하고 amr_02 중계본은 11초 무렵부터 녹화했다 (10/10 GCP 첫 하네스 실행)
    hb = [heartbeat(i) for i in range(5)]
    records = [
        rec('/fleet/heartbeat', 10.0, hb[0]), rec('/amr_01/fleet/heartbeat', 10.21, hb[0]),
        rec('/fleet/heartbeat', 10.6, hb[1]), rec('/amr_01/fleet/heartbeat', 10.81, hb[1]),
        rec('/fleet/heartbeat', 11.2, hb[2]), rec('/amr_01/fleet/heartbeat', 11.41, hb[2]),
        rec('/amr_02/fleet/heartbeat', 11.41, hb[2]),
        rec('/fleet/heartbeat', 20.0, hb[3]), rec('/amr_01/fleet/heartbeat', 20.21, hb[3]),
        rec('/amr_02/fleet/heartbeat', 20.21, hb[3]),
        rec('/fleet/heartbeat', 30.0, hb[4]), rec('/amr_01/fleet/heartbeat', 30.21, hb[4]),  # amr_02 진짜 손실
    ]
    start = observation_start(records, delay_ms=200.0)
    assert start == pytest.approx(11.21)
    cutoff = Cutoff(end=100.0, delay_ms=200.0, grace_s=1.0, resend_grace_s=5.0, start=start)
    table = {(r[1], r[2]): r[6] for r in fleet_latency(records, cutoff)}
    # 관측 시작 전에 보낸 세 건은 두 로봇 모두 판정하지 않는다 (amr_02가 구독 전이라 손실로 세면 안 된다).
    # 가장 늦게 구독된 링크의 첫 메시지도 빠진다 (실제 지연이 주입값보다 길어 보수적으로 자른다)
    keys = ('1:0', '1:1', '1:2', '1:3', '1:4')
    assert [table[('amr_01', k)] for k in keys] == ['', '', '', '1', '1']
    assert [table[('amr_02', k)] for k in keys] == ['', '', '', '1', '0']
    assert observation_start([rec('/fleet/heartbeat', 1.0, hb[0])], 0.0) is None
    # 드문 토픽(할당 명령)의 첫 중계본은 구독 시각이 아니므로 관측 시작에 쓰지 않는다
    late = assignment(1, 'amr_01', 50)
    assert observation_start(records + [rec('/fleet/task_assignments', 50.0, late),
                                        rec('/amr_01/fleet/task_assignments', 50.2, late)], 200.0) == pytest.approx(11.21)


# ---- 작업 결과·로봇 장애 회수 ----

def request(task_id):
    return NS(task_id=task_id)


def status(task_id, robot, state, phase='', distance=0.0, error_code=0):
    return NS(task_id=task_id, robot_id=robot, state=state, phase=phase, distance_traveled=distance,
              error=NS(code=error_code))


COMPLETED, FAILED, IN_PROGRESS = 2, 3, 1


def kill_scenario():
    # t1은 amr_01이 끝내고, t2를 하던 amr_01이 15초에 죽어 서버가 21초에 amr_02에게 다시 맡긴다. t3는 할당 전
    a1, a2, a2b = assignment(1, 'amr_01', 1, 't1'), assignment(2, 'amr_01', 11, 't2'), assignment(3, 'amr_02', 21, 't2')
    return [
        rec('/fleet/task_requests', 0.5, request('t1')),
        rec('/fleet/task_assignments', 1.0, a1),
        rec('/fleet/task_assignments', 2.0, a1),                  # 재전송은 한 번만 센다
        rec('/fleet/task_status', 8.0, status('t1', 'amr_01', COMPLETED, distance=12.5)),
        rec('/fleet/task_requests', 10.5, request('t2')),
        rec('/fleet/task_assignments', 11.0, a2),
        rec('/fleet/task_status', 12.0, status('t2', 'amr_01', IN_PROGRESS)),
        rec('/fleet/task_assignments', 21.0, a2b),
        rec('/fleet/task_status', 40.0, status('t2', 'amr_02', COMPLETED, distance=30.0)),
        rec('/fleet/task_requests', 50.0, request('t3')),
    ]


def test_task_outcomes():
    rows = task_outcomes(kill_scenario())
    assert [r[0] for r in rows] == ['t1', 't2', 't3']
    # 작업 시간 = 요청 → 끝 보고, 이동 거리 = 끝 보고의 distance_traveled (최적성 지표)
    assert rows[0][3:10] == ['amr_01', 'COMPLETED', '8.000000', '7.500', '12.500', '', '']
    assert rows[1][2:10] == ['11.000000', 'amr_01 amr_02', 'COMPLETED', '40.000000', '29.500', '30.000', '', 'amr_01']
    assert rows[2][2:10] == ['', '', '', '', '', '', '', '']
    # odom이 없으면(가짜 로봇) 시뮬레이션 시각 열은 수신 시각 그대로
    assert rows[1][10:] == [rows[1][1], rows[1][5]]


def test_task_outcome_failed_keeps_error_code():
    # 끝내 FAILED면 그 보고의 ErrorInfo.code (#173: 203 위치를 잃음). 하네스 요약이 원인별로 센다 (#180)
    records = [rec('/fleet/task_assignments', 1.0, assignment(1, 'amr_01', 1, 't1')),
               rec('/fleet/task_status', 5.0, status('t1', 'amr_01', FAILED, error_code=203))]
    row = task_outcomes(records)[0]
    assert (row[4], row[8]) == ('FAILED', '203')


def test_task_outcome_failed_then_retried_is_not_final():
    records = [rec('/fleet/task_assignments', 1.0, assignment(1, 'amr_01', 1, 't1')),
               rec('/fleet/task_status', 5.0, status('t1', 'amr_01', FAILED)),
               rec('/fleet/task_assignments', 6.0, assignment(2, 'amr_02', 6, 't1'))]
    assert task_outcomes(records)[0][4] == ''   # 다시 맡긴 뒤 아직 끝 보고 없음


def test_task_outcome_hybrid_owner_completes():
    """하이브리드: 서버가 amr_02에 맡겼지만 분산 경매로 먼저 맡은 amr_03이 끝냈다. amr_02는 물러났다 (104)."""
    records = [rec('/fleet/task_requests', 0.5, request('t1')),
               rec('/fleet/task_status', 1.0, status('t1', 'amr_03', IN_PROGRESS)),
               rec('/fleet/task_assignments', 1.5, assignment(1, 'amr_02', 1, 't1')),
               rec('/fleet/task_status', 1.6, status('t1', 'amr_02', IN_PROGRESS)),
               rec('/fleet/task_status', 1.7, status('t1', 'amr_02', FAILED, error_code=104)),
               rec('/fleet/task_status', 9.0, status('t1', 'amr_03', COMPLETED, distance=7.0))]
    row = task_outcomes(records)[0]
    assert row[3:10] == ['amr_02', 'COMPLETED', '9.000000', '8.500', '7.000', '', 'amr_03 amr_02']
    # 주인이 아직 하는 중이면 물러난 로봇의 FAILED를 끝으로 보지 않는다
    assert task_outcomes(records[:5])[0][4] == ''


def bid(task_id, robot, kind, auction_id=1):
    return NS(task_id=task_id, robot_id=robot, type=kind, auction_id=auction_id)


def test_task_outcome_decentral_accept_is_assignment():
    """분산: 서버가 없어 TaskAssignment가 없다. 낙찰 로봇의 수락(ACCEPT)이 할당이다. 입찰·낙찰 통보는 할당이 아니다."""
    records = [rec('/fleet/task_requests', 0.5, request('t1')),
               rec('/fleet/task_bids', 1.0, bid('t1', 'amr_02', 0)),
               rec('/fleet/task_bids', 3.0, bid('t1', 'amr_02', 2)),
               rec('/fleet/task_bids', 3.1, bid('t1', 'amr_02', 2)),       # 같은 ACCEPT 에코는 한 번
               rec('/fleet/task_status', 3.5, status('t1', 'amr_02', FAILED)),
               rec('/fleet/task_bids', 5.0, bid('t1', 'amr_04', 2, auction_id=2)),   # 재경매
               rec('/fleet/task_status', 9.0, status('t1', 'amr_04', COMPLETED, distance=6.0))]
    row = task_outcomes(records)[0]
    assert row[2:8] == ['3.000000', 'amr_02 amr_04', 'COMPLETED', '9.000000', '8.500', '6.000']
    # 재경매 전이면 amr_02의 FAILED가 끝이다 (마지막 할당 = 수락한 amr_02)
    assert task_outcomes(records[:5])[0][4] == 'FAILED'


def test_recovery_busy_and_idle_robot():
    rows = recovery(kill_scenario(), [(15.0, 'amr_01'), (15.0, 'amr_03')])
    assert rows == [
        ['amr_01', '15.000000', 't2', '21.000000', 'amr_02', '6.000', '1'],
        ['amr_03', '15.000000', '', '', '', '', ''],       # 하던 작업이 없던 로봇
    ]
    # 끝낸 작업(t1)은 회수 대상이 아니고, 다시 할당되지 않았으면 빈칸
    records = kill_scenario()[:7]
    assert recovery(records, [(15.0, 'amr_01')]) == [['amr_01', '15.000000', 't2', '', '', '', '0']]


def test_convert_writes_outcomes_and_recovery(tmp_path):
    (tmp_path / 'fault_events.csv').write_text('time,event\n15.0,robot_kill:amr_01\n16.0,kill\n')
    assert read_kill_events(tmp_path / 'fault_events.csv') == [(15.0, 'amr_01')]
    assert read_kill_events(tmp_path / 'none.csv') == []
    convert(kill_scenario(), tmp_path, delay_ms=0.0)
    with (tmp_path / 'task_outcomes.csv').open(newline='') as f:
        assert next(csv.reader(f)) == TASK_OUTCOMES_HEADER
    with (tmp_path / 'recovery.csv').open(newline='') as f:
        rows = list(csv.reader(f))
    assert rows[0] == RECOVERY_HEADER and rows[1][2] == 't2'
    # 로봇 장애가 없으면 recovery.csv를 만들지 않는다
    other = tmp_path / 'other'
    convert(kill_scenario(), other, delay_ms=0.0)
    assert not (other / 'recovery.csv').exists()


def robot_state(robot, x, y, mode=0, task_id='', battery=None):
    msg = NS(robot_id=robot, pose=NS(position=NS(x=x, y=y)), mode=mode, current_task_id=task_id)
    if battery is not None:
        msg.battery_percent = battery
    return msg


def test_robot_states_sorted_by_time(tmp_path):
    records = [rec('/fleet/robot_states', 2.0, robot_state('amr_02', 4.0, 2.0, mode=1, task_id='t1', battery=87.456)),
               rec('/fleet/robot_states', 1.5, robot_state('amr_01', 1.23456, -2.0)),
               rec('/fleet/heartbeat', 1.0, heartbeat(0))]
    assert robot_states(records) == [['1.500000', 'amr_01', '1.235', '-2.000', 0, '', ''],
                                     ['2.000000', 'amr_02', '4.000', '2.000', 1, 't1', '87.46']]
    convert(records, tmp_path, delay_ms=0.0)
    with (tmp_path / 'robot_states.csv').open(newline='') as f:
        assert next(csv.reader(f)) == ROBOT_STATES_HEADER


def test_robot_ids_follow_naming_rule():
    assert robot_ids(3) == ['amr_01', 'amr_02', 'amr_03']
    assert robot_ids(10)[-1] == 'amr_10'
    with pytest.raises(ValueError):
        robot_ids(0)


def test_response_time_from_robot_receipt():
    # 서버 발행 10.0 s → 로봇 앞 중계본 10.1 s (지연 100 ms) → 첫 움직임 10.25 s
    a = assignment(1, 'amr_01', 50)
    records = [
        rec('/fleet/task_assignments', 10.0, a),
        rec('/amr_02/fleet/task_assignments', 10.1, a),    # 다른 로봇 앞 중계본은 무시 (명령의 robot_id가 amr_01)
        rec('/amr_01/fleet/task_assignments', 10.1, a),
        rec('/amr_01/fleet/task_assignments', 11.1, a),    # 재전송 중계본은 첫 도착만
        rec('/amr_01/odom', 10.25, odom(0.3, 50)),
    ]
    row = dict(zip(RESPONSE_TIME_HEADER, response_time(records, CUTOFF)[0]))
    assert (row['latency_ms'], row['recv_time'], row['latency_recv_ms']) == ('250.000', '10.100000', '150.000')


def zone_request(robot, zone, request_id, kind=0):
    return NS(robot_id=robot, zone_id=zone, request_id=request_id, type=kind)


def zone_grant(robot, zone, request_id, grant, reason=0):
    return NS(robot_id=robot, zone_id=zone, request_id=request_id, grant=grant, reason=reason)


def test_zone_waits_outcomes():
    queued, granted, rejected, revoked, release = 1, 0, 2, 3, 1
    records = [
        # amr_01: 대기 5 s 뒤 허가, 반납
        rec('/fleet/zone_requests', 1.0, zone_request('amr_01', 'narrow_01', 7)),
        rec('/fleet/zone_grants', 1.0, zone_grant('amr_01', 'narrow_01', 7, queued, 1)),
        rec('/fleet/zone_requests', 2.0, zone_request('amr_01', 'narrow_01', 7)),   # 다시 요청해도 첫 요청 기준
        rec('/fleet/zone_grants', 6.0, zone_grant('amr_01', 'narrow_01', 7, granted)),
        rec('/fleet/zone_requests', 20.0, zone_request('amr_01', 'narrow_01', 7, release)),
        # amr_02: 교착 회피로 거절
        rec('/fleet/zone_requests', 3.0, zone_request('amr_02', 'narrow_02', 1)),
        rec('/fleet/zone_grants', 3.0, zone_grant('amr_02', 'narrow_02', 1, rejected, 3)),
        # amr_03: 허가 뒤 교착 회수
        rec('/fleet/zone_requests', 4.0, zone_request('amr_03', 'narrow_01', 2)),
        rec('/fleet/zone_grants', 4.0, zone_grant('amr_03', 'narrow_01', 2, granted)),
        rec('/fleet/zone_grants', 9.0, zone_grant('amr_03', 'narrow_01', 2, revoked, 3)),
        # amr_04: 끝까지 대기 (실행 끝 100 s → 90 s 대기)
        rec('/fleet/zone_requests', 10.0, zone_request('amr_04', 'narrow_02', 5)),
    ]
    rows = {r[0]: dict(zip(ZONE_WAITS_HEADER, r)) for r in zone_waits(records, end=100.0)}
    assert (rows['amr_01']['wait_s'], rows['amr_01']['outcome'], rows['amr_01']['release_time']) == \
        ('5.000', 'granted', '20.000000')
    assert rows['amr_02']['outcome'] == 'rejected'
    assert (rows['amr_03']['wait_s'], rows['amr_03']['outcome']) == ('0.000', 'revoked')
    assert (rows['amr_04']['wait_s'], rows['amr_04']['outcome']) == ('90.000', 'waiting')


def test_stalls_only_long_stops_while_moving_phase():
    records = [rec('/fleet/task_status', 0.0, status('t1', 'amr_01', IN_PROGRESS, 'move_to_pickup')),
               rec('/fleet/task_status', 200.0, status('t1', 'amr_01', IN_PROGRESS, 'loading'))]
    # 0~10 s 0.5 m/s로 감, 10~80 s 멈춤(정체), 80~100 s 감, 100~110 s 멈춤(10 s → 정상 대기),
    # 110~200 s 감, 200~300 s 멈춤이지만 loading 단계라 정체 아님
    x = 0.0
    for t in range(0, 300):
        stopped = 10 <= t < 80 or 100 <= t < 110 or t >= 200
        records.append(rec('/fleet/robot_states', float(t), robot_state('amr_01', x, 0.0)))
        x += 0.0 if stopped else 0.5
    rows = [dict(zip(STALLS_HEADER, r)) for r in stalls(records)]
    # 이동 거리로 재므로 앞뒤로 2 m 미만 움직인 때까지 정체에 들어간다: 7 s(3.5 m)~멈춤(5 m)~83 s(6.5 m)
    assert [(r['task_id'], r['phase'], r['start_time'], r['end_time'], r['with']) for r in rows] == \
        [('t1', 'move_to_pickup', '7.000000', '83.000000', '')]


def test_stalls_catch_creeping_head_on_pair_and_lone_spin():
    """속도로는 못 잡던 것 (11/2 release_build): 마주친 두 로봇이 0.02 m/s로 같이 밀려가고, 다른 로봇은 제자리에서 돈다."""
    records = [rec('/fleet/task_status', 0.0, status(f't{n}', f'amr_0{n}', IN_PROGRESS, 'move_to_dropoff'))
               for n in (2, 5, 3)]
    for t in range(0, 200):
        if t < 50:   # 서로 마주 보고 다가온다
            a, b = -10.0 + 0.2 * t, 10.0 - 0.2 * t
        else:        # 0.7 m 떨어져 같이 서쪽으로 0.02 m/s
            a, b = -0.35 - 0.02 * (t - 50), 0.35 - 0.02 * (t - 50)
        records.append(rec('/fleet/robot_states', float(t), robot_state('amr_02', a, 9.0)))
        records.append(rec('/fleet/robot_states', float(t), robot_state('amr_05', b, 9.0)))
        # amr_03은 멀리서 혼자 제자리 회전 (위치가 0.1 m 안에서 흔들린다)
        records.append(rec('/fleet/robot_states', float(t), robot_state('amr_03', 20.0 + 0.1 * (t % 2), -5.0)))
    rows = {r[0]: dict(zip(STALLS_HEADER, r)) for r in stalls(records)}
    assert set(rows) == {'amr_02', 'amr_03', 'amr_05'}
    assert (rows['amr_02']['with'], rows['amr_05']['with'], rows['amr_03']['with']) == ('amr_05', 'amr_02', '')
    # 밀려가는 중에도 60 s 창 안의 이동이 2 m 미만이라 끝까지 정체
    assert rows['amr_02']['end_time'] == '199.000000'


def test_convert_writes_zone_and_stall_files_only_when_recorded(tmp_path):
    convert([rec('/fleet/heartbeat', 1.0, heartbeat(1))], tmp_path, delay_ms=0.0)
    assert not (tmp_path / 'zone_waits.csv').exists() and not (tmp_path / 'stalls.csv').exists()
    convert([rec('/fleet/zone_requests', 1.0, zone_request('amr_01', 'narrow_01', 1)),
             rec('/amr_01/odom', 1.0, odom(0.0, 1))], tmp_path, delay_ms=0.0)
    assert (tmp_path / 'zone_waits.csv').exists() and (tmp_path / 'stalls.csv').exists()


def test_fleet_modes_segments():
    """하이브리드: 로봇별 모드 구간. 1초마다 같은 모드가 와도 구간은 바뀔 때만 나뉜다."""
    from amr_fleet_manager.fleet_metrics import fleet_modes

    def mode(robot, m):
        return NS(robot_id=robot, mode=m, transitions=0)
    records = [rec('/fleet/robot_modes', t, mode('amr_03', m)) for t, m in
               [(1.0, 0), (2.0, 0), (40.5, 1), (41.5, 1), (75.0, 0), (76.0, 0)]]
    records.append(rec('/fleet/robot_modes', 1.0, mode('amr_01', 0)))
    assert fleet_modes(records, 100.0) == [
        ['amr_01', 'central', '1.000000', '100.000000', '99.000'],
        ['amr_03', 'central', '1.000000', '40.500000', '39.500'],
        ['amr_03', 'decentral', '40.500000', '75.000000', '34.500'],
        ['amr_03', 'central', '75.000000', '100.000000', '25.000'],
    ]


def slow_sim_odom(robot='amr_01', rtf=0.5, until=200, vx=0.5, stopped=()):
    """Gazebo가 실제 시간의 rtf배로 도는 기록: 수신 시각 t(실제)마다 header.stamp = t × rtf (시뮬레이션)."""
    records = []
    for t in range(until + 1):
        sim = t * rtf
        msg = odom(0.0 if any(a <= t < b for a, b in stopped) else vx, 0)
        msg.header.stamp = stamp(int(sim), round(sim % 1 * 1e9))
        records.append(rec(f'/{robot}/odom', float(t), msg))
    return records


def test_sim_clock_maps_receive_time_to_sim_time():
    clock = SimClock(slow_sim_odom(rtf=0.42, until=100))
    assert clock.active and clock.rtf == pytest.approx(0.42, abs=1e-3)
    assert clock(50.0) == pytest.approx(21.0, abs=0.01) and clock.span(10.0, 60.0) == pytest.approx(21.0, abs=0.01)
    # 기록 범위 밖은 전체 RTF로 늘린다
    assert clock.span(100.0, 110.0) == pytest.approx(4.2, abs=0.01)
    # odom이 없으면 실제 시간 그대로
    wall = SimClock([rec('/fleet/heartbeat', 1.0, heartbeat(1))])
    assert not wall.active and wall(5.0) == 5.0 and wall.meta() == {'durations': 'wall', 'rtf': None}


def test_durations_in_sim_time_when_gazebo_is_slow(tmp_path):
    """RTF 0.5: 실제 40 s 걸린 작업은 시뮬레이션 20 s, 실제 100 s 정지는 시뮬레이션 50 s라 정체(60 s)가 아니다."""
    records = slow_sim_odom(rtf=0.5, until=200, stopped=[(50, 150)])
    records += [rec('/fleet/task_requests', 10.0, request('t1')),
                rec('/fleet/task_assignments', 11.0, assignment(1, 'amr_01', 5, 't1')),
                rec('/fleet/task_status', 12.0, status('t1', 'amr_01', IN_PROGRESS, 'move_to_pickup')),
                rec('/fleet/task_status', 50.0, status('t1', 'amr_01', COMPLETED, distance=5.0)),
                rec('/fleet/task_status', 49.0, status('t2', 'amr_01', IN_PROGRESS, 'move_to_pickup'))]
    convert(records, tmp_path, delay_ms=0.0)
    with (tmp_path / 'task_outcomes.csv').open() as f:
        row = next(r for r in csv.DictReader(f) if r['task_id'] == 't1')
    assert row['request_time'] == '10.000000' and row['end_time'] == '50.000000'   # 시각 열은 수신 시각
    assert float(row['task_time_s']) == pytest.approx(20.0, abs=0.01)
    assert float(row['end_sim']) - float(row['request_sim']) == pytest.approx(20.0, abs=0.01)
    with (tmp_path / 'stalls.csv').open() as f:
        assert list(csv.DictReader(f)) == []
    meta = json.loads((tmp_path / 'meta.json').read_text())
    assert meta['fleet_clock'] == {'durations': 'sim', 'rtf': 0.5}


def test_stalls_window_and_duration_in_sim_time():
    """정체 창(60 s)과 duration_s는 시뮬레이션 시간이다 (#280 이동 거리 판정 + #285 SimClock).
    RTF 0.5에서 실제 100 s 정지는 시뮬레이션 50 s라 정체가 아니고, 실제 160 s 정지는 80 s라 정체다"""
    def run(stop_wall_s):
        records = slow_sim_odom(rtf=0.5, until=400)
        records.append(rec('/fleet/task_status', 0.0, status('t1', 'amr_01', IN_PROGRESS, 'move_to_pickup')))
        x = 0.0
        for t in range(0, 400):
            records.append(rec('/fleet/robot_states', float(t), robot_state('amr_01', x, 0.0)))
            x += 0.0 if 100 <= t < 100 + stop_wall_s else 1.0
        return [dict(zip(STALLS_HEADER, r)) for r in stalls(records, clock=SimClock(records))]
    assert run(100) == []
    [row] = run(160)
    # 시각 열은 수신 시각(실제), 길이는 시뮬레이션: 앞뒤 2 m(실제 2 s씩) 포함 99~261 s → 81 s
    assert (row['start_time'], row['end_time']) == ('99.000000', '261.000000')
    assert float(row['duration_s']) == pytest.approx(81.0, abs=0.01)


def test_standoffs_rows_from_standoff_grants():
    from types import SimpleNamespace
    from amr_fleet_manager.fleet_metrics import STANDOFFS_HEADER, standoffs
    grant = lambda zone, robot, to: SimpleNamespace(robot_id=robot, zone_id=zone, request_id=0, grant=3, holder_robot_id=to)
    records = [
        rec('/fleet/zone_grants', 12.0, grant('standoff:back', 'amr_02', 'amr_01')),
        rec('/fleet/zone_grants', 13.0, grant('narrow_02', 'amr_03', '')),       # 구역 허가는 안 센다
        rec('/fleet/zone_grants', 40.0, grant('standoff:forward', 'amr_04', 'amr_05')),
    ]
    rows = [dict(zip(STANDOFFS_HEADER, r)) for r in standoffs(records)]
    assert [(r['robot'], r['direction'], r['yield_to']) for r in rows] == [
        ('amr_02', 'back', 'amr_01'), ('amr_04', 'forward', 'amr_05')]


def test_states_clock_gives_sim_durations_and_stalls_without_odom(tmp_path):
    """odom을 녹화하지 않는 긴 실행(restaurant_soak): RobotState로 시뮬레이션 시계를 만들고 정체도 낸다 (--states-clock)."""
    records = [rec('/fleet/task_status', 0.5, status('t1', 'amr_01', IN_PROGRESS, phase='move_to_pickup'))]
    for t in range(0, 401):         # 실제 400 s = 시뮬레이션 200 s (RTF 0.5), 그동안 제자리
        msg = robot_state('amr_01', 1.0, 1.0, mode=1, task_id='t1', battery=80.0)
        msg.header = NS(stamp=stamp(t // 2, (t % 2) * 500_000_000))
        records.append(rec('/fleet/robot_states', float(t), msg))
    assert not SimClock(records).active                      # 기본은 그대로 실제 시간 (가짜 로봇)
    clock = SimClock(records, from_states=True)
    assert clock.rtf == pytest.approx(0.5) and clock.span(0.0, 100.0) == pytest.approx(50.0)
    convert(records, tmp_path, delay_ms=0.0)
    assert not (tmp_path / 'stalls.csv').exists()
    convert(records, tmp_path, delay_ms=0.0, states_clock=True)
    with (tmp_path / 'stalls.csv').open(encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 1 and float(rows[0]['duration_s']) == pytest.approx(199.5, abs=1.0)
    assert json.loads((tmp_path / 'meta.json').read_text(encoding='utf-8'))['fleet_clock']['durations'] == 'sim'


def test_slim_record_keeps_task_table_pairing_without_the_bytes():
    """작업표는 digest와 epoch:seq만 남긴다 (12/4 4시간 실행: 작업표 16.5 GB를 다 올리다 지표 계산이 죽었다)."""
    big = b'x' * 100_000
    calls = []

    def table():
        calls.append(1)
        return NS(epoch=1, seq=7, records=[object()] * 600)

    original = slim_record('/fleet/task_table', 1.0, big, table)
    relayed = slim_record('/amr_01/fleet/task_table', 1.1, big, table)
    assert len(original.data) == 16 and original.data == relayed.data
    assert original.msg.records == [] and relayed.msg is None and len(calls) == 1      # 중계본은 풀지 않는다
    rows = fleet_latency([original, relayed], CUTOFF, robots=['amr_01'])
    row = dict(zip(FLEET_LATENCY_HEADER, rows[0]))
    assert (row['topic'], row['key'], row['delivered']) == ('task_table', '1:7', '1')
    # 다른 토픽은 그대로
    hb = slim_record('/fleet/heartbeat', 1.0, b'abc', lambda: heartbeat(1))
    assert hb.data == b'abc' and hb.msg.seq == 1


def test_bag_without_task_table_still_judges_heartbeat_and_has_no_false_loss():
    # 운용 판(restaurant_soak_ab·ops_faults)은 bag에서 작업표 원본·중계본을 모두 뺀다 (12/5, #570 bag 17.3 GB): 관측 시작은
    # heartbeat로 재고, 작업표 줄이 '못 받음'으로 잡혀 손실률을 부풀리지 않아야 한다
    hb1, hb2 = heartbeat(0), heartbeat(1)
    records = [rec('/fleet/heartbeat', 10.0, hb1), rec('/amr_01/fleet/heartbeat', 10.2, hb1),
               rec('/fleet/heartbeat', 20.0, hb2), rec('/amr_01/fleet/heartbeat', 20.2, hb2)]
    start = observation_start(records, 200.0)
    assert start == pytest.approx(10.0)
    rows = fleet_latency(records, Cutoff(end=100.0, delay_ms=200.0, grace_s=1.0, resend_grace_s=5.0, start=start),
                         robots=['amr_01'])
    assert {r[0] for r in rows} == {'heartbeat'} and all(r[6] == '1' for r in rows)


def test_odom_thinner_keeps_one_per_interval_per_robot_and_is_off_by_default():
    from amr_fleet_manager.fleet_metrics import OdomThinner
    off = OdomThinner()
    assert all(off.keep('/amr_01/odom', t / 50) for t in range(100))
    thin = OdomThinner(0.1)
    kept = [t for t in range(500) if thin.keep('/amr_01/odom', t / 50)]          # 50 Hz 10 s
    assert 99 <= len(kept) <= 101
    assert thin.keep('/amr_02/odom', 0.0) and thin.keep('/fleet/robot_states', 0.0)  # 로봇마다 따로, odom 아닌 것은 다
    assert thin.keep('/amr_01/odom', 0.0)                                           # 시각이 거꾸로 가면(재시작) 남긴다


def test_sim_clock_from_thinned_odom_matches_full_odom():
    from amr_fleet_manager.fleet_metrics import Record, OdomThinner
    # 50 Hz odom, 시뮬 0.02 s마다, 실제로는 RTF 0.25 (수신 0.08 s마다)
    full = [Record('/amr_01/odom', 1000.0 + 0.08 * k, b'',
                   NS(header=NS(stamp=stamp(k // 50, (k % 50) * 20_000_000)), twist=NS(twist=NS(linear=NS(x=0.0), angular=NS(z=0.0)))))
            for k in range(3000)]
    thin = OdomThinner(0.1)
    kept = [r for r in full if thin.keep(r.topic, r.msg.header.stamp.sec + r.msg.header.stamp.nanosec * 1e-9)]
    assert len(kept) == 600
    a, b = SimClock(full), SimClock(kept)
    for w in (1010.0, 1100.0, 1200.03):
        assert abs(a(w) - b(w)) < 1e-6
    assert abs(a.rtf - b.rtf) < 1e-3
