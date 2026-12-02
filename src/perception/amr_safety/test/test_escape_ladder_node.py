"""탈출 노드 안 진행 감시 사다리 배선 (escape_node.EscapeNode, rclpy 노드 하나, 다른 프로세스 없음).

메시지는 콜백을 직접 불러 넣고, 시계는 바꿔 끼워 0.1 s씩 tick한다. 판정 자체는 test_progress_ladder가 보고,
여기서는 Nav2 상태·경로·안전 상태가 사다리 입력으로 들어가 동작(풀기 명령, costmap 지우기, 막힌 자리 PointCloud2, 목표 취소)이
나가는지, 같은 노드가 정지 이유(stop_reason)를 내고 사다리가 그 대기 판정을 쓰는지만 본다 (규칙은 test_stop_reason).
"""

import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray  # noqa: E402
from amr_msgs.msg import SafetyStatus, TrackedObstacle, TrackedObstacleArray  # noqa: E402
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


def _drive(node, seconds, t0=0.0, safety_reason=SafetyStatus.REASON_NONE, track=-1, plan=lambda t: _plan(),
           each=None, reasons=None):
    """plan(t) → 그 시각에 받는 경로 (None이면 안 받음 = NavFn 실패). each(t): 주기마다 더 넣을 입력.
    reasons: 낸 정지 이유를 (시각, 이유, 트랙, since)로 모을 목록."""
    clock = {'t': t0}
    node.now = lambda: clock['t']
    if reasons is not None:
        node.stop_pub.publish = lambda m: reasons.append(
            (round(clock['t'], 1), m.reason, m.track_id, round(m.since.sec + m.since.nanosec * 1e-9, 1)))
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
        msg = plan(clock['t'])
        if msg is not None:
            node.on_plan(msg)
        node.on_odom(odom)
        node.on_status(SafetyStatus(level=SafetyStatus.LEVEL_WARNING, reason=safety_reason,
                                    related_track_id=track, min_obstacle_distance=0.04, speed_limit=0.3))
        node.on_zone_state(String(data='idle'))
        node.scan_points = node.measure_points = wall
        node.t_scan = clock['t']
        if each is not None:
            each(clock['t'])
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
    # 표시 뒤에도 같은 경로(표시 선을 지남)가 계속 온다 = 다른 길 없음 → 45 s를 기다리지 않고 거두고 넘긴다
    # (표시 20 s + 확인 2.5 s, 그 뒤 경로 두 개 0.1 s 간격)
    assert 'ladder detour_none' in events
    assert cancels == [pytest.approx(22.6, abs=0.11)]
    assert blocks[-1] == (pytest.approx(22.6, abs=0.11), 0)          # 빈 점으로 거둠
    # 풀기 동안 Nav2 명령을 넘기지 않는다 / 막힌 벽에서는 0만 낸다
    assert all(v == 0.0 and w == 0.0 for _, v, w in cmds)


def test_ladder_freezes_during_guest_ttc(node):
    node.on_goal_status(_status(2))
    # 20 s까지는 사다리가 아무것도 안 한다 (12/3 운용 개념 행동 2: 손님 앞에서는 기다린다)
    reports, cancels, blocks, _ = _drive(node, 19.0, safety_reason=SafetyStatus.REASON_COLLISION_RISK,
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


def _detour_plan(t):
    """표시(경로 0.6 m 앞 x 축 직각 ±0.8 m) 뒤 옆으로 돌아가는 길 (표시 선에서 1 m 넘게 떨어짐)."""
    if t < 20.05:                       # 표시 순간(20 s)까지는 원래 길, 그 다음 경로부터 돌아간다
        return _plan()
    msg = Path()
    for x, y in [(0.0, 0.0), (0.0, -1.2), (3.0, -1.2), (6.0, 0.0)]:
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.w = 1.0
        msg.poses.append(p)
    return msg


def test_ladder_keeps_mark_when_detour_exists(node):
    node.on_goal_status(_status(7))
    reports, cancels, blocks, _ = _drive(node, 46.0, plan=_detour_plan)
    events = [e for _, e, _ in reports]
    assert 'ladder detour_ok' in events and 'ladder detour_none' not in events
    assert cancels == [pytest.approx(45.0, abs=0.11)]               # 서 있으니 넘기기는 45 s 그대로


def test_ladder_hands_off_when_planner_stops_after_mark(node):
    node.on_goal_status(_status(8))
    reports, cancels, _, _ = _drive(node, 30.0, plan=lambda t: _plan() if t < 20.0 else None)
    assert cancels == [pytest.approx(24.0, abs=0.11)]               # 표시 뒤 4 s 경로 없음
    assert any(e == 'ladder detour_none' and '경로 없음' in d for _, e, d in reports)


def _standing_guest(node, x=0.9, y=0.2, track_id=42):
    msg = TrackedObstacleArray()
    msg.header.frame_id = 'map'
    o = TrackedObstacle(track_id=track_id, class_name='unknown', is_dynamic=False, radius=0.25)
    o.pose.pose.position.x, o.pose.pose.position.y = x, y
    msg.obstacles.append(o)
    node.on_obstacles(msg)


def test_obstacles_in_odom_frame_are_moved_to_map(node):
    # 12/3 guest1: 추적 노드는 odom 좌표로 낸다. map이 아니라고 버리면 서 있는 손님을 못 알아본다 → TF로 옮겨 쓴다
    from geometry_msgs.msg import TransformStamped
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'map', 'amr_01/odom'
    tf.transform.translation.x, tf.transform.translation.y = -8.0, 0.2
    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)   # 90°
    node.tf_buffer.set_transform_static(tf, 'test')
    msg = TrackedObstacleArray()
    msg.header.frame_id = 'amr_01/odom'
    o = TrackedObstacle(track_id=7, class_name='unknown', is_dynamic=False, radius=0.2)
    o.pose.pose.position.x, o.pose.pose.position.y = 1.0, 0.0
    msg.obstacles.append(o)
    node.on_obstacles(msg)
    _, tracks = node.tracks
    assert tracks[0].x == pytest.approx(-8.0, abs=1e-6) and tracks[0].y == pytest.approx(1.2, abs=1e-6)


def test_stop_reason_standing_guest_freezes_ladder(node):
    # 안전 노드는 트랙 없이(정적 점) 세웠지만 경로 앞 0.9 m에 서 있는 손님 트랙 → WAIT_GUEST, 사다리는 30 s까지 멈춤
    node.on_goal_status(_status(9))
    reasons = []
    reports, cancels, blocks, _ = _drive(node, 30.0, each=lambda t: _standing_guest(node), reasons=reasons)
    # 20 s: 막힌 자리 표시로 다른 길 찾기. 시험 경로는 그대로 오므로 다른 길 없음 → 표시를 거두고 계속 기다린다.
    # 넘기기(취소)는 60 s, 풀기 움직임은 없다 (행동 2·7)
    events = [e for _, e, _ in reports if e.startswith('ladder')]
    assert events == ['ladder block', 'ladder detour_none', 'ladder unblock']
    assert blocks and blocks[0][0] == pytest.approx(20.0, abs=0.11)
    assert not cancels
    assert reasons[0][1:3] == ('WAIT_GUEST', 42)
    assert {r[1] for r in reasons} == {'WAIT_GUEST'}
    assert 25 <= len(reasons) <= 35                     # 바뀌지 않으면 1 Hz (30 s)


def test_stop_reason_follows_ladder_to_blocked(node):
    node.on_goal_status(_status(10))
    reasons = []
    _, cancels, _, _ = _drive(node, 30.0, reasons=reasons)
    changes = [(t, r) for t, r, _, _ in reasons]
    order = []
    for _, r in changes:
        if not order or order[-1] != r:
            order.append(r)
    assert order == ['MOVING', 'RECOVERING', 'BLOCKED']
    t_blocked = next(t for t, r in changes if r == 'BLOCKED')
    assert t_blocked == pytest.approx(cancels[0], abs=0.11)
    t_recovering = next(t for t, r in changes if r == 'RECOVERING')
    assert t_recovering == pytest.approx(3.0, abs=0.11)
