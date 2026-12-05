"""tools/replay/replay_lib.py 시험 (ROS 없이: python3 -m pytest tools/replay)"""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from replay_lib import (REPLAY_TOPICS, ClockMap, Track, camera_model, load_gt, look_at, pose_vector,  # noqa: E402
                        static_robot, steps_to, times, z_bands)


def row(t, rx, gz):
    return json.dumps({'t': t, 'robots': {'amr_01': [rx, 0.0, 0.0, t - 0.01, 0.0]},
                       'guests': {'party_t01_ne': [1.0, 2.0, 0.5, t - 0.02, gz]}})


def test_load_gt_uses_position_stamp_and_drops_cut_line():
    lines = [row(10.0, 0.0, -0.03), row(10.1, 0.1, -0.03), '{"t": 10.2, "robots": {"amr_0']
    robots, guests, t0, t1 = load_gt(lines)
    assert (t0, t1) == (10.0, 10.1)
    assert robots['amr_01'].t == [pytest.approx(9.99), pytest.approx(10.09)]
    assert guests['party_t01_ne'].v[0][3] == -0.03


def test_track_interpolates_xy_yaw_but_holds_z():
    tr = Track()
    tr.add(0.0, 0.0, 0.0, math.pi - 0.1, 0.0)
    tr.add(0.1, 1.0, 2.0, -math.pi + 0.1, -0.07)     # yaw는 ±π를 넘어 짧은 쪽으로
    x, y, yaw, z = tr.at(0.05)
    assert (x, y) == pytest.approx((0.5, 1.0))
    assert abs(math.atan2(math.sin(yaw - math.pi), math.cos(yaw - math.pi))) < 1e-9
    assert z == 0.0                                   # 손 뻗기 높이는 다음 표본에서 한 번에 바뀐다
    assert tr.at(0.1)[3] == -0.07 and tr.at(5.0)[3] == -0.07 and tr.at(-1.0)[0] == 0.0


def test_track_ignores_repeated_stamp():
    tr = Track()
    tr.add(1.0, 0.0, 0.0, 0.0, 0.0)
    tr.add(1.0, 9.0, 0.0, 0.0, 0.0)
    assert tr.v == [(0.0, 0.0, 0.0, 0.0)]


def test_z_bands_reach_and_sit():
    tr = Track()
    for i, z in enumerate([-0.03] * 5 + [0.0] * 10 + [-0.07] * 29 + [0.0] * 10 + [-0.03] * 5):
        tr.add(i * 0.1, 0, 0, 0, z)
    b = z_bands(tr)
    assert [x[0] for x in b] == ['sit', 'stand', 'reach', 'stand', 'sit']
    reach = b[2]
    assert reach[2] - reach[1] == pytest.approx(2.9)


def test_clock_map():
    cm = ClockMap([(2_000_000_000, 11.0), (1_000_000_000, 10.0)])
    assert cm.sim(1_500_000_000) == pytest.approx(10.5)
    assert cm.sim(0) == 10.0 and cm.sim(9_000_000_000) == 11.0
    with pytest.raises(ValueError):
        ClockMap([])


def test_replay_topics():
    for t in ('/fleet/task_status', '/fleet/robot_states', '/fleet/task_table', '/fleet/task_assignments',
              '/fleet/handoff_done', '/fleet/events', '/amr_03/stop_reason'):
        assert REPLAY_TOPICS.match(t), t
    for t in ('/clock', '/fleet/congestion', '/amr_01/plan', '/demo/t0'):
        assert not REPLAY_TOPICS.match(t), t


def test_look_at():
    r, p, y = look_at((0, 0, 2), (2, 2, 0))
    assert y == pytest.approx(math.pi / 4)
    assert p == pytest.approx(math.atan2(2, math.hypot(2, 2)))   # 아래를 보면 pitch +
    assert r == 0.0


def test_steps_do_not_drift():
    done, total = 0, []
    for t in times(100.0, 110.0, 1 / 30):
        n = steps_to(t, 90.0, 0.001, done)
        done += n
        total.append(n)
    assert len(total) == 301
    assert set(total[1:]) <= {33, 34}
    assert done == 20000                             # 판 110 s = 재생 20 s = 20000번


def test_camera_model_parses():
    import xml.etree.ElementTree as ET
    sdf = camera_model('c', (1, 2, 3, 0, 0.5, 1.0), 1.0, 640, 360, 30, '/replay/cam')
    root = ET.fromstring(sdf)
    assert root.find('model/static').text == 'true'
    assert root.find('model/link/sensor/topic').text == '/replay/cam'


ROBOT = '''<sdf version="1.9"><model name="amr_01"><pose>1 2 3 0 0 0</pose>
<link name="base_footprint"><visual name="v"/><sensor name="lidar" type="gpu_lidar"/></link>
<joint name="j"/><plugin filename="ignition-gazebo-diff-drive-system" name="x"/></model></sdf>'''


def test_static_robot():
    import xml.etree.ElementTree as ET
    m = ET.fromstring(static_robot(ROBOT, 'amr_01', (4, 5, 0, 0, 0, 1.5)))
    assert m.find('static').text == 'true'
    assert m.find('pose').text.split()[:2] == ['4.0000', '5.0000'] and len(m.findall('pose')) == 1
    assert not list(m.iter('sensor')) and not list(m.iter('plugin'))
    assert m.find('link/visual') is not None and m.find('joint') is not None


def test_pose_vector():
    s = pose_vector({'b': (1, 2, math.pi / 2, -0.07), 'a': (0, 0, 0, 0)})
    assert s.startswith('pose: [{name: "a"') and 'z: -0.0700' in s
    assert 'w: 0.707107' in s


def test_load_gt_keeps_every_guest_prefix():
    # 재생 월드는 gt 손님을 접두 거르기 없이 다 넣는다 — 시연 3 앉은 일행(party_*)도 (12/5)
    r = json.dumps({'t': 1.0, 'robots': {}, 'guests': {g: [0, 0, 0, 0.99, -0.03] for g in
                                                       ('party_t01_ne', 'routine_01', 'crowd_01')}})
    _, guests, _, _ = load_gt([r, r.replace('"t": 1.0', '"t": 1.1')])
    assert sorted(guests) == ['crowd_01', 'party_t01_ne', 'routine_01']
