"""테이블 키오스크 장면 (tools/harness/kiosk_scene.py): 시연 장면 → 키오스크 요청, 가짜 직원 몫, 판정. ROS 없이."""

import sys
from pathlib import Path

import pytest
import yaml

HARNESS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARNESS))

import kiosk_scene as ks  # noqa: E402

TASKS = HARNESS / 'tasks'


def test_demo_s3_becomes_kiosk_orders_cooked_before_the_original_task_time():
    steps = yaml.safe_load((TASKS / 'demo_s3.yaml').read_text(encoding='utf-8'))['steps']
    reqs, shift = ks.steps_to_requests(steps, cook_s=30.0)
    assert shift == 0.0
    assert len(reqs) == 10 and all(r['kind'] == 'order' and len(r['stalls']) == 1 for r in reqs)
    # 몰림 단계는 90 s 뒤 9 s 간격 → 주문은 조리 30 s만큼 먼저 (60, 69, ...)
    assert [r['at_s'] for r in reqs][:3] == [60.0, 69.0, 78.0]
    first = reqs[0]
    assert (first['table'], first['stalls'], first['scene_task'], first.get('t0')) == ('t15', ['stall_3'], 's3_r01', True)
    assert not any(r.get('t0') for r in reqs[1:])


def test_orders_before_zero_shift_everything_and_collect_does_not_cook():
    steps = [{'name': 'a', 'tasks': [{'id': 'd', 'type': 'delivery', 'pickup': 'stall_1', 'dropoff': 't05'},
                                     {'id': 'c', 'type': 'collect', 'pickup': 't11', 'dropoff': 'return_1'}],
              'gap_s': 5}]
    reqs, shift = ks.steps_to_requests(steps, cook_s=30.0)
    assert shift == 30.0
    assert [(r['kind'], r['at_s']) for r in reqs] == [('order', 0.0), ('collect', 35.0)]


@pytest.mark.parametrize('step', [
    {'name': 'x', 'after': {'assigned': 1}, 'tasks': [{'id': 'd', 'type': 'delivery', 'pickup': 'stall_1', 'dropoff': 't05'}]},
    {'name': 'x', 'tasks': [{'id': 'r', 'type': 'return', 'pickup': '', 'dropoff': 'wait_1'}]},
])
def test_unsupported_conditions_or_types_fail_early(step):
    with pytest.raises(ValueError):
        ks.steps_to_requests([step], cook_s=30.0)


def test_staff_handles_stall_loading_and_return_unloading_only():
    assert ks.staff_phase('loading', 'stall_3', 't05') == 'stall_3'
    assert ks.staff_phase('unloading', 't11', 'return_1') == 'return_1'
    assert ks.staff_phase('unloading', 'stall_3', 't05') == ''      # 테이블 꺼내기 = 손님
    assert ks.staff_phase('loading', 't11', 'return_1') == ''       # 테이블 그릇 올리기 = 손님
    assert ks.staff_phase('docking', 'stall_3', 't05') == ''


def test_robot_leaving_before_the_signal_fails_the_scene():
    reqs = [{'request_id': 'a', 'kind': 'order'}]
    results = {'a': {'code': 'accepted'}}
    stages = {'k': {'stage': 'done', 'history': [[1.0, 'received', ''], [9.0, 'done', 'amr_01']]}}
    ok = [{'signal_at': 10.0, 'left_at': 12.0}, {'signal_at': None, 'left_at': None}]
    assert ks.judge(reqs, results, stages, ok)['pass']
    early = ok + [{'signal_at': 20.0, 'left_at': 15.0}]
    v = ks.judge(reqs, results, stages, early)
    assert v['early_leaves'] == 1 and not v['pass']
    assert ks.judge(reqs, results, stages)['pass']                  # handoff 없는 판은 예전 판정 그대로


def test_kiosk_smoke_scene_file_loads():
    scene = yaml.safe_load((TASKS / 'kiosk_smoke.yaml').read_text(encoding='utf-8'))
    assert scene['requests']
