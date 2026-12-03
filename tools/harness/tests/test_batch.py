"""GCP 실행 줄 세우기(gcp_batch.py)의 판단 부분 (ROS·gh 없이)."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from harness.batch import (append_log, fetch_plan, free_slots, pair_conditions, parse_conditions,  # noqa: E402
                           parse_key, parse_seeds, parse_slots, pending, read_log, running, seed_batches,
                           slots_used_by_others, with_ref)

LIST = """
# 중앙집중 지연 스윕
fleet_fake -n 10 --set delay_ms=0   --label central_d0
fleet_fake -n 10 --set delay_ms=200 --label central_d200   # 주석
fleet_fake -n 10 --set delay_ms=500 --label central_d500 --pr 171
"""


def test_parse_conditions():
    conds = parse_conditions(LIST)
    assert [c.key for c in conds] == [
        'fleet_fake -n 10 --set delay_ms=0 --label central_d0',
        'fleet_fake -n 10 --set delay_ms=200 --label central_d200',
        'fleet_fake -n 10 --set delay_ms=500 --label central_d500 --pr 171',
    ]
    assert conds[1].args[:2] == ('fleet_fake', '-n')


@pytest.mark.parametrize('text', [
    'fleet_fake -n 10',                                         # 라벨 없음
    '-n 10 --label x',                                          # 시나리오 없음
    'fleet_fake --label x --slot b1',                           # 슬롯은 디스패처가 정한다
    'fleet_fake --label x --watch',
    'fleet_fake --label x\nfleet_fake --label x',               # 같은 조건 두 번
])
def test_parse_conditions_rejects(text):
    with pytest.raises(ValueError):
        parse_conditions(text)


def test_with_ref():
    args = ('fleet_fake', '--label', 'x')
    assert with_ref(args, 'dev', None)[-2:] == ('--ref', 'dev')
    assert with_ref(args, 'dev', '171')[-2:] == ('--pr', '171')
    assert with_ref(args + ('--ref', 'main'), 'dev', None) == args + ('--ref', 'main')
    with pytest.raises(ValueError):
        with_ref(args, None, None)


def test_parse_slots():
    assert parse_slots('b1, b2,b3') == ['b1', 'b2', 'b3']
    for bad in ('', 'b5', 'a,b1', 'b1,b1'):
        with pytest.raises(ValueError):
            parse_slots(bad)


def test_pending_and_running(tmp_path):
    conds = parse_conditions(LIST)
    log_path = tmp_path / 'log.csv'
    k0, k1, k2 = (c.key for c in conds)
    # 0: 성공, 1: 돌고 있음, 2: 아직 안 넣음
    append_log(log_path, {'key': k0, 'slot': 'b1', 'run_id': '1', 'status': 'dispatched'})
    append_log(log_path, {'key': k0, 'slot': 'b1', 'run_id': '1', 'status': 'completed', 'conclusion': 'success'})
    append_log(log_path, {'key': k1, 'slot': 'b2', 'run_id': '2', 'status': 'dispatched'})
    log = read_log(log_path)
    assert [c.key for c in pending(conds, log, retries=1)] == [k2]
    assert set(running(log)) == {'b2'}
    assert free_slots(['b1', 'b2', 'b3'], running(log)) == ['b1', 'b3']


def test_failed_condition_retried_after_fresh_ones_then_given_up(tmp_path):
    conds = parse_conditions(LIST)
    log_path = tmp_path / 'log.csv'
    k0 = conds[0].key
    append_log(log_path, {'key': k0, 'slot': 'b1', 'run_id': '1', 'status': 'dispatched'})
    append_log(log_path, {'key': k0, 'slot': 'b1', 'run_id': '1', 'status': 'completed', 'conclusion': 'failure'})
    # 실패 1회: 재시도 1번 남음, 처음 넣는 조건 뒤로
    assert [c.key for c in pending(conds, read_log(log_path), retries=1)] == [c.key for c in conds[1:]] + [k0]
    append_log(log_path, {'key': k0, 'slot': 'b1', 'run_id': '3', 'status': 'dispatched'})
    append_log(log_path, {'key': k0, 'slot': 'b1', 'run_id': '3', 'status': 'completed', 'conclusion': 'cancelled'})
    # 2회 실패: 더 넣지 않는다
    assert k0 not in [c.key for c in pending(conds, read_log(log_path), retries=1)]


def test_dispatch_failure_counts_as_attempt(tmp_path):
    """gcp_run.sh가 넣지 못한 것(입력 오류 등)도 시도로 세서 끝없이 반복하지 않는다."""
    conds = parse_conditions(LIST)
    log_path = tmp_path / 'log.csv'
    k0 = conds[0].key
    for _ in range(2):
        append_log(log_path, {'key': k0, 'slot': 'b1', 'status': 'dispatched'})
        append_log(log_path, {'key': k0, 'slot': 'b1', 'status': 'completed', 'conclusion': 'dispatch_failed'})
    log = read_log(log_path)
    assert k0 not in [c.key for c in pending(conds, log, retries=1)]
    assert running(log) == {}


def test_parse_slots_c_and_s():
    assert parse_slots('c1,c2') == ['c1', 'c2']
    assert parse_slots('s1') == ['s1']
    for bad in ('b1,c1', 'a,c2', 'c1,s1', 'c3'):
        with pytest.raises(ValueError):
            parse_slots(bad)


def test_slots_used_by_others():
    runs = [
        {'databaseId': 1, 'status': 'in_progress', 'displayTitle': 'Fleet demo_s12 · on · 슬롯 c1 (n2-16) · alswl722'},
        {'databaseId': 2, 'status': 'pending', 'displayTitle': 'Fleet fleet_stack · x · 슬롯 a (n2d-16) · wjddlwls'},
        {'databaseId': 3, 'status': 'completed', 'displayTitle': 'Fleet demo_s11 · off · 슬롯 c2 (n2-16) · alswl722'},
        {'databaseId': 4, 'status': 'queued', 'displayTitle': 'Fleet restaurant_soak · s · 슬롯 s1 (n2-32 일반) · noeyish'},
    ]
    # 내 기록의 실행(1)은 빼고, 끝난 실행(3)도 뺀다
    assert slots_used_by_others(runs, mine=['1']) == {'a', 's1'}
    assert slots_used_by_others(runs, mine=[]) == {'c1', 'a', 's1'}


def test_seed_batches_avoid_single_seed_batch():
    assert parse_seeds('101-110') == list(range(101, 111))
    assert parse_seeds('7') == [7]
    assert seed_batches(list(range(101, 111)), 3) == [[101, 102, 103], [104, 105, 106], [107, 108], [109, 110]]
    assert seed_batches(list(range(1, 10)), 3) == [[1, 2, 3], [4, 5, 6], [7, 8, 9]]
    assert seed_batches([1, 2, 3], 1) == [[1], [2], [3]]
    for bad in ('0-3', '5-2'):
        with pytest.raises(ValueError):
            parse_seeds(bad)


def test_pair_conditions_alternate_and_parse():
    lines = pair_conditions('demo_s11', [('on', ['cost_fn=congestion']), ('off', ['cost_fn=euclidean'])],
                            list(range(101, 108)), 3, ['duration_s=360'], fresh=True)
    conds = parse_conditions('\n'.join(lines))                      # gcp_batch.py 입력으로 그대로 읽힌다
    # 묶음마다 먼저 도는 조건이 바뀐다
    assert [parse_key(c.key)[1] for c in conds] == ['on', 'off', 'off', 'on', 'on', 'off']
    first = conds[0].args
    assert first[:5] == ('demo_s11', '-n', '3', '--seed-base', '101') and '--fresh' in first
    assert ('--set', 'cost_fn=congestion') == first[5:7] and 'duration_s=360' in first
    # 7개 = 3 + 2 + 2 (끝에 1개짜리 묶음을 만들지 않는다). 짝은 같은 seed 묶음
    assert [c.args[2:5] for c in conds[::2]] == [('3', '--seed-base', '101'), ('2', '--seed-base', '104'),
                                                 ('2', '--seed-base', '106')]
    assert all(conds[i].args[2:5] == conds[i + 1].args[2:5] for i in range(0, 6, 2))


def test_parse_key_and_fetch_plan():
    assert parse_key('demo_s12 -n 3 --seed-base 101 --set a=b --label on --ref abc') == ('demo_s12', 'on')
    log = [
        {'key': 'demo_s11 -n 3 --label on', 'status': 'dispatched', 'conclusion': '', 'run_id': '10'},
        {'key': 'demo_s11 -n 3 --label on', 'status': 'completed', 'conclusion': 'success', 'run_id': '10'},
        {'key': 'demo_s11 -n 3 --label off', 'status': 'completed', 'conclusion': 'failure', 'run_id': '11'},
        {'key': 'demo_s11 -n 3 --label off', 'status': 'completed', 'conclusion': 'success', 'run_id': '12'},
        {'key': 'demo_s11 -n 3 --label x', 'status': 'completed', 'conclusion': 'dispatch_failed', 'run_id': ''},
    ]
    assert fetch_plan(log) == [('demo_s11', 'on', '10'), ('demo_s11', 'off', '12')]
