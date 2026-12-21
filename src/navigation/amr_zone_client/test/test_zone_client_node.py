"""zone_client_node.py의 위치 토픽 처리와 끊겼을 때 동작 확인 (#66, #271 하연 리뷰,
perf/zone-client-pose-topic). 위치를 한 번도 못 받았을 때만 fail-closed고, 받은 뒤 끊기면
마지막 값을 그대로 쓰면서 경고만 남긴다(#271) - 예전 TF 조회와 같은 동작.

launch_testing 없이 노드를 직접 만들어서 확인하는 가벼운 rclpy 단위 테스트다 - 실제
fleet_manager·Gazebo까지는 필요 없다. test_zone_client_launch.py(launch_testing)와는
별도의, 더 가벼운 경로다.
"""

import rclpy
from amr_msgs.msg import SafetyStatus, ZoneGrant
from geometry_msgs.msg import Point, Pose, PoseWithCovariance, Twist, Vector3
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Header

from amr_zone_client.zone_client_node import ZoneClientNode


def _odom(x: float, y: float, frame_id: str = 'map') -> Odometry:
    return Odometry(
        header=Header(frame_id=frame_id),
        pose=PoseWithCovariance(pose=Pose(position=Point(x=x, y=y))))


def test_no_robot_pose_sets_speed_cap_to_zero():
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            # 위치 토픽을 한 번도 못 받았으니 _robot_xy()는 반드시 None이다
            node._update()
            assert node._speed_cap == 0.0
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


class _RecordingLogger:
    """get_logger()를 흉내 내서 warn 호출만 기록한다 (경고가 남는지만 본다)."""

    def __init__(self):
        self.warnings = []

    def warn(self, msg, *args, **kwargs):
        self.warnings.append(msg)

    def info(self, *args, **kwargs):
        pass

    def error(self, *args, **kwargs):
        pass


def test_robot_pose_timeout_keeps_last_position_and_warns():
    # 위치를 받은 적이 있으면 robot_pose_timeout_s보다 오래 조용해도 속도를 묶지 않고 마지막 위치를
    # 그대로 쓴다 - 예전 TF 조회(lookup_transform(..., Time()))가 버퍼의 최신 값을 나이와 상관없이
    # 주던 것과 같다 (#271 하연 리뷰: CPU 포화로 EKF 주기가 느려질 때 속도를 0으로 묶으면 구역과
    # 상관없는 정지가 새 정체를 만든다). 끊겼다는 사실은 경고로만 남긴다.
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            logger = _RecordingLogger()
            node.get_logger = lambda: logger
            core = _RecordingCore()
            node._core = core

            node._on_robot_pose(_odom(1.0, 2.0))
            assert node._robot_xy() == (1.0, 2.0)

            node._last_pose_t -= node._robot_pose_timeout_s + 0.1
            assert node._robot_xy() == (1.0, 2.0)  # 끊겨도 마지막 값을 그대로 준다
            assert logger.warnings  # 끊겼다는 경고는 남긴다

            node._update()
            assert core.seen_xy[-1] == (1.0, 2.0)  # 구역 판단은 마지막 위치로 계속된다
            assert node._speed_cap != 0.0  # 위치가 끊겼다고 속도를 묶지 않는다
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_robot_pose_with_wrong_frame_id_is_discarded():
    # ekf_local(odom 기준)을 잘못 물리는 등 frame_id가 map_frame이 아니면 그 위치는 버리고
    # fail-closed로 본다 (#66 하연 리뷰 후속)
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            node._on_robot_pose(_odom(1.0, 2.0, frame_id='amr_01/odom'))
            assert node._robot_xy() is None

            node._update()
            assert node._speed_cap == 0.0
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


class _RecordingCore:
    """core.update에 넘어온 robot_xy를 그대로 기록한다 (구역 진입·이탈 판단 자체는 test_core.py에서
    본다 - 여기서는 위치 토픽 → _robot_xy() → core.update 연결만 확인한다)."""

    yield_direction = None   # 대치 양보 중이 아니다 (core.ZoneClientCore.yield_direction)

    def __init__(self):
        self.seen_xy = []

    def update(self, now, path_xy, robot_xy, safety_limit, current_speed, yield_blocked=False):
        self.seen_xy.append(robot_xy)
        return [], None, None, []

    def state_label(self, now):
        return 'idle'


def test_robot_pose_topic_feeds_zone_update():
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            core = _RecordingCore()
            node._core = core

            node._on_robot_pose(_odom(1.0, 2.0))
            node._update()
            node._on_robot_pose(_odom(5.5, -3.0))
            node._update()

            assert core.seen_xy == [(1.0, 2.0), (5.5, -3.0)]
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_prepare_shutdown_stops_timer_and_guards_callbacks():
    # #146 CI(test_zone_client_launch 간헐적 segfault): destroy_node() 전에 타이머를 지우고
    # 플래그를 켜서, 그 뒤 들어오는 콜백이 clock·TF·publisher를 더 안 쓰고 바로 반환하는지 확인한다.
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            node.prepare_shutdown()
            assert node._shutting_down is True
            assert node._update_timer is None

            # 가드 뒤에는 아무것도 안 하고 바로 반환한다 - 상태가 그대로다(바뀌면 가드가 안 걸린 것)
            node._update()
            assert node._speed_cap is None

            node._on_path(Path())
            assert node._path_xy == []
            node._on_safety_status(SafetyStatus(speed_limit=1.0))
            assert node._safety_speed_limit is None
            # 예외 없이 바로 반환하는지만 본다(clock·publisher를 안 써야 하므로 메시지 내용은 안 중요)
            node._on_cmd_vel(Twist())
            node._on_grant(ZoneGrant())
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


class _FakePublisher:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.linear.x)


class _FakeCore:
    """core.update가 정해 둔 상한만 돌려준다 (구역 상태 기계는 test_core.py에서 따로 본다)."""

    yield_direction = None   # 대치 양보 중이 아니다 (core.ZoneClientCore.yield_direction)

    def __init__(self):
        self.cap = None

    def update(self, now, path_xy, robot_xy, safety_limit, current_speed, yield_blocked=False):
        return [], self.cap, None, []

    def state_label(self, now):
        return 'waiting' if self.cap == 0.0 else 'approaching'


def test_stop_published_once_when_speed_cap_drops_to_zero_without_new_cmd_vel():
    # Nav2가 0.5 m/s를 낸 뒤 cmd_vel_nav 발행을 멈춰도, 상한이 0이 되는 순간 0을 한 번 낸다
    # (fleet_deadlock 조사: 상한은 cmd_vel_nav가 들어올 때만 적용돼 마지막 명령이 남았다)
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            pub, core = _FakePublisher(), _FakeCore()
            node._cmd_vel_pub = pub
            node._core = core
            node._robot_xy = lambda: (0.0, 0.0)

            node._on_cmd_vel(Twist(linear=Vector3(x=0.5)))
            assert pub.sent == [0.5]

            core.cap = 0.0
            node._update()
            assert pub.sent == [0.5, 0.0]
            node._update()
            node._update()
            assert pub.sent == [0.5, 0.0]  # 계속 0이면 다시 내지 않는다

            core.cap = 0.3
            node._update()
            assert pub.sent == [0.5, 0.0]  # 0이 아닌 상한으로 바뀌는 건 cmd_vel_nav에 맡긴다
            core.cap = 0.0
            node._update()
            assert pub.sent == [0.5, 0.0, 0.0]  # 다시 0으로 떨어지는 순간은 또 낸다
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()



_SEAT_FILE = __import__('os').path.join(
    __import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))),
    'config', 'seat_areas_restaurant.yaml')


def test_seat_speed_off_by_default_has_no_speed_limit_publisher():
    rclpy.init()
    try:
        node = ZoneClientNode()
        try:
            assert node._speed_limit_pub is None
            node._last_pose_xy = (-7.275, 1.7)
            node._last_pose_t = node.get_clock().now().nanoseconds * 1e-9
            node._update()     # 끔이면 아무것도 안 낸다 (예외 없음)
            assert node._seat_limit is None
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_seat_speed_publishes_limit_in_aisle_and_clears_outside():
    """식당 좌석 파일 + 서빙 로봇 반폭: 남북 통로 가운데는 0.4, 카운터 앞 복도로 나오면 0(제한 없음)."""
    rclpy.init(args=['--ros-args', '-p', f'seat_areas_file:={_SEAT_FILE}', '-p', 'body_half_width_m:=0.2685'])
    try:
        node = ZoneClientNode()
        sent = []
        try:
            node._speed_limit_pub.publish = sent.append
            for xy in ((-7.275, 1.7), (-7.275, 1.7), (-7.275, 3.8)):
                node._last_pose_xy = xy
                node._last_pose_t = node.get_clock().now().nanoseconds * 1e-9
                node._update()
            # 같은 값은 1 s 안에 다시 안 낸다 → 0.4 한 번, 나갈 때 0 한 번
            assert [round(m.speed_limit, 2) for m in sent] == [0.4, 0.0]
            assert all(not m.percentage for m in sent)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()
