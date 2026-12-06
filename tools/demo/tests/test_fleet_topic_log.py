"""실시간 시연 RViz 오른쪽 창 글씨 (tools/demo/fleet_topic_log.py). ROS 없이 가짜 메시지로 돈다."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace as NS

DEMO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DEMO))

from fleet_topic_log import TopicLog, right_panel_text  # noqa: E402


_aid = iter(range(1, 10000))


def assign(robot, tid, typ, pick, drop, action=0, aid=None):
    return NS(robot_id=robot, action=action, assignment_id=aid if aid is not None else next(_aid),
              task=NS(task_id=tid, task_type=typ, pickup_station_id=pick, dropoff_station_id=drop))


def status(robot, tid, state, phase):
    return NS(robot_id=robot, task_id=tid, state=state, phase=phase)


def test_assignment_line_and_return_skipped():
    log = TopicLog()
    log.on_assignment(221.0, assign('amr_04', 'd1', 0, 'stall_6', 't02'))
    log.on_assignment(222.0, assign('amr_04', 'r1', 2, '', 'wait_1'))
    log.on_assignment(221.5, assign('amr_02', 'd2', 0, 'stall_1', 't05', aid=77))
    log.on_assignment(221.6, assign('amr_02', 'd2', 0, 'stall_1', 't05', aid=77))   # ack 잃어 다시 보냄
    log.on_assignment(223.0, assign('amr_02', 'd2', 0, '', '', action=1))
    log.on_assignment(224.0, assign('amr_04', 'r1', 0, '', '', action=1))            # 복귀 취소는 생략
    assert log.recent(9) == [(221.0, '/fleet/task_assignments', 'amr_04 ASSIGN DELIVERY stall_6 -> t02'),
                             (221.5, '/fleet/task_assignments', 'amr_02 ASSIGN DELIVERY stall_1 -> t05'),
                             (223.0, '/fleet/task_assignments', 'amr_02 CANCEL DELIVERY d2')]


def test_status_shows_only_work_phases_once_and_hides_return():
    log = TopicLog()
    log.on_assignment(0.0, assign('amr_02', 'd1', 0, 'stall_1', 't05'))
    log.on_assignment(0.0, assign('amr_02', 'r1', 2, '', 'wait_1'))
    for ph in ('move_to_pickup', 'loading', 'loading', 'move_to_dropoff', 'unloading'):
        log.on_status(1.0, status('amr_02', 'd1', 1, ph))
    log.on_status(2.0, status('amr_02', 'd1', 2, ''))
    log.on_status(3.0, status('amr_02', 'r1', 2, ''))
    log.on_status(4.0, status('amr_02', 'd9', 0, ''))
    assert [x[2] for x in log.recent(9)][1:] == ['amr_02 IN_PROGRESS loading', 'amr_02 IN_PROGRESS unloading',
                                                 'amr_02 COMPLETED']


def test_robot_state_only_charging_changes():
    log = TopicLog()
    for mode in (0, 1, 1, 2, 2, 0):
        log.on_state(5.0, NS(robot_id='amr_01', mode=mode, battery_percent=31.04))
    assert [x[2] for x in log.recent(9)] == ['amr_01 mode BUSY -> CHARGING batt 31.0%',
                                             'amr_01 mode CHARGING -> IDLE batt 31.0%']


def test_events_use_robot_key_and_skip_bad_json():
    log = TopicLog()
    log.on_event(7.0, NS(data=json.dumps({'event': 'episode_start', 'robot': 'amr_05', 'action': 'none',
                                         'reason': 'MOVING'})))
    log.on_event(8.0, NS(data=json.dumps({'event': 'episode_end', 'robot': 'amr_05', 'action': 'none'})))
    log.on_event(9.0, NS(data='not json'))
    log.on_event(9.5, NS(data='[1, 2]'))
    log.on_event(10.0, NS(data=json.dumps({'event': 'escalate', 'robot': 'amr_03', 'action': 'staff_call',
                                          'reason': 'PERSON'})))
    assert [x[2] for x in log.recent(9)] == ['amr_05 episode_start action=none reason=MOVING',
                                             'amr_03 escalate action=staff_call reason=PERSON']


def test_right_panel_newest_at_bottom():
    log = TopicLog()
    for i in range(12):
        log.on_assignment(60.0 + i, assign('amr_01', f'd{i}', 0, 'stall_1', f't{i:02d}'))
    text = right_panel_text(log.recent(3))
    assert text.startswith(' $ ros2 topic echo /fleet/*\n\n [01:09.0] /fleet/task_assignments\n    amr_01 ASSIGN')
    assert text.endswith('stall_1 -> t11')
    assert text.count('/fleet/task_assignments') == 3
