"""운용 고장 넣기 도구 (ops_faults.py): 차례 읽기·로봇별 프로세스 찾기·못 가는 주문 만들기."""

import signal
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ops_faults  # noqa: E402


def test_plan_is_sorted_by_time_and_rejects_unknown_faults():
    assert ops_faults.parse_plan('nav2_kill@1800, unreachable@600,') == [('unreachable', 600.0), ('nav2_kill', 1800.0)]
    assert [n for n, _ in ops_faults.parse_plan(ops_faults.DEFAULT_PLAN)] == [
        'unreachable', 'nav2_hang', 'nav2_kill', 'bt_kill']
    assert ops_faults.FAULTS['nav2_hang'][1] == signal.SIGSTOP
    with pytest.raises(ValueError):
        ops_faults.parse_plan('reboot@10')


CONTAINER = ['/opt/ros/humble/lib/rclcpp_components/component_container_isolated', '--ros-args',
             '-r', '__node:=nav2_container', '-r', '__ns:=/amr_01']
BT = ['/repo/install/amr_bt/lib/amr_bt/amr_bt_node', '--ros-args', '-r', '__node:=amr_bt', '-r', '__ns:=/amr_01']


def test_matches_only_that_robots_process():
    assert ops_faults.cmdline_matches(CONTAINER, 'nav2_container', '/amr_01')
    assert not ops_faults.cmdline_matches(CONTAINER, 'nav2_container', '/amr_02')
    assert not ops_faults.cmdline_matches(CONTAINER, 'amr_bt', '/amr_01')
    assert ops_faults.cmdline_matches(BT, 'amr_bt', '/amr_01')
    # /amr_01이 /amr_011의 앞부분이어도 섞이지 않는다
    assert not ops_faults.cmdline_matches(CONTAINER[:-1] + ['__ns:=/amr_011'], 'nav2_container', '/amr_01')


def test_find_pids_reads_proc(tmp_path):
    for pid, argv in ((101, CONTAINER), (102, BT), (103, ['bash'])):
        d = tmp_path / str(pid)
        d.mkdir()
        (d / 'cmdline').write_bytes(b'\0'.join(a.encode() for a in argv) + b'\0')
    (tmp_path / 'self').mkdir()
    assert ops_faults.find_pids('nav2_container', '/amr_01', str(tmp_path)) == [101]
    assert ops_faults.find_pids('amr_bt', '/amr_01', str(tmp_path)) == [102]


def test_unreachable_copy_moves_only_the_pickup_off_the_map():
    pose = lambda x: SimpleNamespace(position=SimpleNamespace(x=x, y=1.0))  # noqa: E731
    t = SimpleNamespace(task_id='t9', pickup_station_id='store_1', pickup_pose=pose(2.0), dropoff_pose=pose(5.0))
    u = ops_faults.unreachable_copy(t, 'ops_fault_unreachable_1')
    assert (u.task_id, u.pickup_station_id, u.pickup_pose.position.x, u.dropoff_pose.position.x) == (
        'ops_fault_unreachable_1', 'ops_fault_unreachable', 102.0, 5.0)


def test_loaded_tracker_picks_only_robots_that_loaded_cargo():
    # 12/5 새 눈: 충전·복귀도 move_to_dropoff를 보고해 빈 로봇에 고장을 넣을 수 있었다
    t = ops_faults.LoadedTracker()
    t.note_request('d1', 0)          # 배송
    t.note_request('c1', 1)          # 충전
    t.note_request('r1', 2)          # 복귀
    t.note_status('amr_01', 'd1', 1, 'loading')
    t.note_status('amr_01', 'd1', 1, 'move_to_dropoff')
    t.note_status('amr_02', 'c1', 1, 'move_to_dropoff')
    t.note_status('amr_03', 'r1', 1, 'move_to_dropoff')
    assert t.loaded_robots() == ['amr_01']
    assert t.task_of('amr_01') == 'd1'
    t.note_status('amr_01', 'd1', 3, 'move_to_dropoff')     # 실패로 끝난 뒤 남은 단계는 안 본다
    assert t.loaded_robots() == []


def test_loaded_tracker_needs_loading_by_the_same_robot():
    t = ops_faults.LoadedTracker()
    t.note_request('d1', 0)
    t.note_status('amr_01', 'd1', 1, 'loading')
    t.note_status('amr_02', 'd1', 1, 'move_to_dropoff')
    assert t.loaded_robots() == []
