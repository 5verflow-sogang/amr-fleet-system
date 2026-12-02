"""탈출 노드 안 진행 감시 사다리 배선 (escape_node.EscapeNode, rclpy 노드 하나, 다른 프로세스 없음).

메시지는 콜백을 직접 불러 넣고, 시계는 바꿔 끼워 0.1 s씩 tick한다. 판정 자체는 test_progress_ladder가 보고,
여기서는 Nav2 상태·경로·안전 상태가 사다리 입력으로 들어가 동작(풀기 명령, costmap 지우기, 막힌 자리 PointCloud2, 목표 취소)이
나가는지만 본다.
"""

import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray  # noqa: E402
from amr_msgs.msg import SafetyStatus  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import Odometry, Path  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from amr_safety.escape_node import EscapeNode  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = EscapeNode()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _status(uuid_byte, status=GoalStatus.STATUS_EXECUTING):
    info = GoalInfo()
    info.goal_id.uuid = [uuid_byte] * 16
    s = GoalStatus(goal_info=info, status=status)
    return GoalStatusArray(status_list=[s])


def _plan(length=6.0):
    msg = Path()
    for x in np.linspace(0.0, length, 61):
        p = PoseStamped()
        p.pose.position.x = float(x)
        p.pose.orientation.w = 1.0
        msg.poses.append(p)
    return msg


def _drive(node, seconds, t0=0.0, safety_reason=SafetyStatus.REASON_NONE, track=-1):
    clock = {'t': t0}
    node.now = lambda: clock['t']
    reports, cancels, blocks, cmds = [], [], [], []
    node._report = lambda e, d: reports.append((round(clock['t'], 1), e, d))
    node._cancel_goal = lambda: cancels.append(round(clock['t'], 1))
    node._publish_block = lambda xy: blocks.append((round(clock['t'], 1), len(xy)))
    node.cmd_pub.publish = lambda m: cmds.append((round(clock['t'], 1), m.linear.x, m.angular.z))
    node._map_pose = lambda: (0.0, 0.0, 0.0)
    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    # 몸 옆 4 cm 벽 (어떤 풀기 후보도 안전 규칙을 못 지난다) - 단계가 끝까지 간다
    hx, hy = 0.565 / 2, 0.537 / 2
    wall = np.array([[x, s * (hy + 0.04)] for x in np.linspace(-1, 1, 81) for s in (-1, 1)])
    for k in range(int(round(seconds / 0.1)) + 1):
        clock['t'] = t0 + k * 0.1
        node.on_plan(_plan())
        node.on_odom(odom)
        node.on_status(SafetyStatus(level=SafetyStatus.LEVEL_WARNING, reason=safety_reason,
                                    related_track_id=track, min_obstacle_distance=0.04, speed_limit=0.3))
        node.on_zone_state(String(data='idle'))
        node.scan_points = node.measure_points = wall
        node.t_scan = clock['t']
        node.tick()
    return reports, cancels, blocks, cmds


def test_ladder_wiring_from_goal_status_to_cancel(node):
    assert node.ladder_enabled
    node.on_goal_status(_status(1))
    reports, cancels, blocks, cmds = _drive(node, 46.0)
    events = [e for _, e, _ in reports]
    assert 'ladder unlock' in events and 'ladder unlock_end' in events
    assert 'ladder clear_costmaps' in events
    assert blocks and blocks[0][0] == pytest.approx(20.0, abs=0.11) and blocks[0][1] == 33
    assert cancels == [pytest.approx(45.0, abs=0.11)]
    # 풀기 동안 Nav2 명령을 넘기지 않는다 / 막힌 벽에서는 0만 낸다
    assert all(v == 0.0 and w == 0.0 for _, v, w in cmds)


def test_ladder_freezes_during_guest_ttc(node):
    node.on_goal_status(_status(2))
    reports, cancels, blocks, _ = _drive(node, 25.0, safety_reason=SafetyStatus.REASON_COLLISION_RISK,
                                         track=521)
    assert not [e for _, e, _ in reports if e.startswith('ladder')]
    assert not cancels and not blocks


def test_new_goal_resets_plan_and_no_goal_stops(node):
    node.on_goal_status(_status(3))
    node.on_plan(_plan())
    assert node.plan is not None
    node.on_goal_status(_status(4))
    assert node.plan is None                    # 앞 목표 경로로 새 목표를 재지 않는다
    node.on_goal_status(_status(4, GoalStatus.STATUS_SUCCEEDED))
    assert node.goal_info is None


def test_cmd_passthrough_blocked_while_unlocking(node):
    published = []
    node.cmd_pub.publish = lambda m: published.append(m)
    node.on_cmd(Twist())
    assert len(published) == 1
    node.unlocker.start(0.0)
    node.on_cmd(Twist())
    assert len(published) == 1
    assert math.isfinite(node.ladder_params.handoff_s)


def test_unblock_clears_global_costmap_after_observation_expires(node):
    node.on_goal_status(_status(5))
    cleared = []
    node._clear_costmaps = lambda local=True: cleared.append((round(node.now(), 1), local))
    _drive(node, 20.0)
    assert node.block_points is not None
    node.on_goal_status(_status(6))                     # 목표가 바뀌면 표시를 거둔다
    _drive(node, 3.0, t0=20.1)
    assert node.block_points is None
    later = [(t, local) for t, local in cleared if t > 20.0]
    assert later == [(pytest.approx(21.6, abs=0.11), False)]   # 거둔 뒤 1.5 s, 전역만
