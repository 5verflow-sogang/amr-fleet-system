"""손님·로봇 실제 위치 기록(record_gt_poses) 줄 모양 (ROS 없이)."""

import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from record_gt_poses import classify, pose_line, yaw_of  # noqa: E402


@pytest.mark.parametrize('topic, want', [
    ('/amr_01/ground_truth/odom', ('robots', 'amr_01')),
    ('/dynamic_obstacles/guest_07/ground_truth/odom', ('guests', 'guest_07')),
    ('/amr_01/diff_drive/odom', None),                    # 로봇 추정 위치는 기록하지 않는다
    ('/dynamic_obstacles/guest_07/cmd_vel', None),
    ('/amr_01/ground_truth/odom_extra', None),
    ('/realism/staff/staff_stall_1/ground_truth/odom', ('staff', 'staff_stall_1')),   # 판 월드 직원 (대본 자리)
    ('/realism/staff/staff_return/ground_truth/odom', ('staff', 'staff_return')),
    ('/realism/staff/staff_return/cmd_vel', None),
])
def test_classify(topic, want):
    assert classify(topic) == want


def test_yaw_of():
    half = math.pi / 4                                    # z축 90° 회전
    assert yaw_of(0.0, 0.0, math.sin(half), math.cos(half)) == pytest.approx(math.pi / 2)
    assert yaw_of(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0)


def test_pose_line_rounds_and_sorts():
    line = pose_line(12.34567, {'robots': {'amr_02': (1.23456, -2.0, 0.5, 12.3), 'amr_01': (0, 0, 0, 12.34)},
                                'guests': {'g1': (3.0001, 4.0, -1.5707963, 12.33)}})
    d = json.loads(line)
    assert d['t'] == 12.346
    assert list(d['robots']) == ['amr_01', 'amr_02']
    assert d['robots']['amr_02'] == [1.235, -2.0, 0.5, 12.3]
    assert d['guests']['g1'] == [3.0, 4.0, -1.571, 12.33]
    assert '\n' not in line


def test_pose_line_staff_only_when_present():
    base = {'robots': {'amr_01': (0, 0, 0, 1.0, 0)}, 'guests': {}}
    assert 'staff' not in json.loads(pose_line(1.0, base))                            # 예전 줄 모양 그대로
    assert 'staff' not in json.loads(pose_line(1.0, dict(base, staff={})))
    d = json.loads(pose_line(1.0, dict(base, staff={'staff_return': (-0.45, -7.1, 1.5708, 0.9, -0.07)})))
    assert d['staff']['staff_return'] == [-0.45, -7.1, 1.571, 0.9, -0.07]
