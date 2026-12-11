"""cctv_accuracy.py (혼잡도 구역 인원 ↔ 손님 실제 위치) 시험. python3 -m pytest experiments/restaurant_demo -q"""

import json
import sqlite3
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cctv_accuracy as ca  # noqa: E402

A = (0.0, 2.0, 0.0, 2.0)
B = (5.0, 6.0, 0.0, 1.0)


def test_cdr_round_trip_keeps_fields():
    zones = [ca.Zone('west_aisle', A, 3, 0.75), ca.Zone('b', B, 0, 0.0)]
    t, got = ca.decode_congestion(ca.encode_congestion(12.5, zones))
    assert t == pytest.approx(12.5)
    assert [z.zone_id for z in got] == ['west_aisle', 'b']
    assert got[0].area == pytest.approx(A) and got[0].people_count == 3 and got[0].value == pytest.approx(0.75)


def test_inside_counts_boundary():
    assert ca.inside(A, (2.0, 0.0)) and not ca.inside(A, (2.01, 1.0))


def test_nearest_rejects_far_samples():
    ts = [0.0, 0.1, 0.2]
    assert ca.nearest(ts, 0.14) == 1
    assert ca.nearest(ts, 0.5) is None


def test_compare_counts_errors_per_zone():
    gt_ts = [10.0, 10.5]
    gt_people = [[(1, 1), (1.5, 1.5), (5.5, 0.5)], [(1, 1)]]
    msgs = [(10.0, [ca.Zone('a', A, 2, 0), ca.Zone('b', B, 0, 0)]),   # 정답 a 2, b 1 → b 1명 놓침
            (10.5, [ca.Zone('a', A, 2, 0), ca.Zone('b', B, 0, 0)]),   # 정답 a 1, b 0 → a 1명 더 셈
            (30.0, [ca.Zone('a', A, 9, 0)])]                          # gt 줄과 멀어 뺌
    s = ca.compare(msgs, gt_ts, gt_people)
    assert (s.ticks, s.pairs, s.est_sum, s.gt_sum, s.abs_err, s.exact) == (2, 4, 4, 4, 2, 2)
    assert s.per_zone == {'a': [4, 3, 2], 'b': [0, 1, 2]}


def test_main_reads_bag_and_gt(tmp_path, capsys):
    run = tmp_path / 'run_00'
    (run / 'rosbag').mkdir(parents=True)
    con = sqlite3.connect(run / 'rosbag' / 'rosbag_0.db3')
    con.execute('CREATE TABLE topics (id INTEGER, name TEXT)')
    con.execute('CREATE TABLE messages (id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB)')
    con.executemany('INSERT INTO topics VALUES (?, ?)', [(1, '/fleet/congestion'), (2, '/clock')])
    con.execute('INSERT INTO messages VALUES (1, 1, 1, ?)', (ca.encode_congestion(1.0, [ca.Zone('a', A, 1, 0.5)]),))
    con.execute('INSERT INTO messages VALUES (2, 2, 2, ?)', (b'junk',))
    con.commit()
    con.close()
    lines = [json.dumps({'t': 1.0, 'robots': {}, 'guests': {'g1': [1, 1, 0, 1.0]}}), '{"t": 1.1, "gue']   # 끝 줄 깨짐
    (run / 'gt_poses.jsonl').write_text('\n'.join(lines))
    assert ca.main([str(run)]) == 0
    assert '| run_00 | 1 | 1 / 1 | 1.00 |' in capsys.readouterr().out
