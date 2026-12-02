"""탈출 노드: 안전 노드 바로 앞에서 속도 명령을 넘기다가, 진행 경로 정지가 2 s 이어지면 멀어지는 짧은 움직임을 낸다.

사슬 (safety.launch.py escape:=true, 식당 기본):
    ... → (구역 클라이언트) → cmd_vel_zone_limited → [탈출 노드] → cmd_vel_escape → [안전 노드] → cmd_vel(바퀴)
- 평소에는 입력 명령을 받는 즉시 그대로 넘긴다 (안전 노드가 보던 명령과 같다)
- 탈출 중에는 입력을 버리고 탈출 명령을 rate [Hz]로 낸다. 탈출 명령도 안전 노드를 거친다 (우회 없음).
  후보는 안전 노드와 같은 규칙으로 미리 걸러서 안전 노드가 막지 않는 것만 고른다 (amr_safety.escape)
- 탈출 노드가 죽으면 안전 노드 입력이 끊겨 cmd_timeout 뒤 정지 명령 → 로봇이 선다 (안전 쪽으로 실패)

구독: <cmd_vel_in_topic>, scan, safety/status, odom
발행: <cmd_vel_out_topic>, escape/status (std_msgs/String: "이벤트: 설명", 로그·rosbag 확인용)
서비스 호출(올려 보내기): local_costmap/clear_entirely_local_costmap, global_costmap/clear_entirely_global_costmap

판정·선택은 amr_safety.escape (ROS 비의존, 단위 테스트). 이 파일은 입출력만 한다.
"""

import math
import signal
from typing import Optional

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from amr_msgs.msg import SafetyStatus
from amr_perception_core.safety import SafetyConfig

from .escape import (
    EV_CLEAR_COSTMAPS,
    EV_FAIL,
    EV_GIVE_UP,
    SAFETY_CONFIG_KEYS,
    BodyRule,
    EscapeParams,
    EscapeSupervisor,
    smooth_scan_ranges,
)
from .gate import scan_body_points
from .safety_node import yaw_from_quaternion

try:   # costmap 지우기는 Nav2가 있을 때만 (단위 테스트·Nav2 없는 실행에서는 건너뛴다)
    from nav2_msgs.srv import ClearEntireCostmap
except ImportError:   # pragma: no cover
    ClearEntireCostmap = None


class EscapeNode(Node):

    def __init__(self):
        super().__init__('escape')
        p = self.declare_parameter
        defaults = SafetyConfig()
        config = SafetyConfig(**{k: p(k, getattr(defaults, k)).value for k in SAFETY_CONFIG_KEYS})
        self.rule = BodyRule(
            config=config,
            length=p('robot_length', 0.6).value, width=p('robot_width', 0.4).value,
            side_margin=p('side_margin', 0.05).value, reaction_time=p('reaction_time', 0.2).value,
            decel=p('decel', 1.0).value, path_horizon_min=p('path_horizon_min', 0.5).value)
        d = EscapeParams()
        self.params = EscapeParams(**{
            name: type(getattr(d, name))(p(f'escape.{name}', getattr(d, name)).value)
            for name in EscapeParams.__dataclass_fields__})
        self.supervisor = EscapeSupervisor(self.rule, self.params)
        base_frame = p('base_frame', '').value
        ns = self.get_namespace().strip('/')
        self.base_frame = base_frame or (f'{ns}/base_footprint' if ns else 'base_footprint')
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.status_timeout = p('escape.status_timeout', 0.5).value
        self.scan_timeout = p('scan_timeout', 0.5).value
        cmd_in = p('escape.cmd_vel_in_topic', 'cmd_vel_zone_limited').value
        cmd_out = p('escape.cmd_vel_out_topic', 'cmd_vel_escape').value
        rate = p('escape.rate', 20.0).value

        self.t_cmd: Optional[float] = None
        self.last_cmd = (0.0, 0.0)
        self.t_status: Optional[float] = None
        self.status: Optional[SafetyStatus] = None
        self.t_scan: Optional[float] = None
        self.scan_points: Optional[np.ndarray] = None      # 원시 (안전 노드와 같은 판정)
        self.measure_points: Optional[np.ndarray] = None   # 이웃 빔 평균 (여유 재기)
        self.scan_tf = None
        self.position = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, cmd_out, 10)
        self.event_pub = self.create_publisher(String, 'escape/status', 10)
        self.create_subscription(Twist, cmd_in, self.on_cmd, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(SafetyStatus, 'safety/status', self.on_status, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.clear_clients = []
        if ClearEntireCostmap is not None:
            self.clear_clients = [
                self.create_client(ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap'),
                self.create_client(ClearEntireCostmap, 'global_costmap/clear_entirely_global_costmap')]
        self.create_timer(1.0 / rate, self.tick)
        e = self.params
        self.get_logger().info(
            f'escape: {cmd_in} → {cmd_out}, 정지 {e.trigger_s} s 뒤 후보 {e.linear} m/s·{e.angular} rad/s·'
            f'{e.step_s} s, 목표 여유 {e.target_clearance} m, 상한 {e.attempt_s} s')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ 입력
    def on_cmd(self, msg: Twist):
        self.t_cmd = self.now()
        self.last_cmd = (msg.linear.x, msg.angular.z)
        if not self.supervisor.escaping:
            self.cmd_pub.publish(msg)          # 평소: 받은 즉시 그대로 (지연을 더하지 않는다)

    def on_status(self, msg: SafetyStatus):
        self.status, self.t_status = msg, self.now()

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.position = (p.x, p.y)

    def on_scan(self, scan: LaserScan):
        # safety_node.on_scan과 같은 변환 (스캔 프레임 → base_footprint, 고정이라 한 번 구한다)
        if self.scan_tf is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, scan.header.frame_id, Time())
            except TransformException as e:
                self.get_logger().warn(f'스캔 TF 없음: {e}', throttle_duration_sec=5.0)
                return
            q, t = tf.transform.rotation, tf.transform.translation
            self.scan_tf = (yaw_from_quaternion(q.x, q.y, q.z, q.w), (t.x, t.y))
        yaw, translation = self.scan_tf
        try:
            args = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, yaw,
                    translation)
            self.scan_points = scan_body_points(scan.ranges, *args)
            self.measure_points = scan_body_points(smooth_scan_ranges(scan.ranges), *args)
        except ValueError as e:
            self.get_logger().warn(f'스캔 무시: {e}', throttle_duration_sec=5.0)
            return
        self.t_scan = self.now()

    # ------------------------------------------------------------------ 판정
    def _fresh(self, t: Optional[float], timeout: float, now: float) -> bool:
        return t is not None and now - t <= timeout

    def tick(self):
        now = self.now()
        moving = (self._fresh(self.t_cmd, self.cmd_timeout, now)
                  and (abs(self.last_cmd[0]) > 1e-3 or abs(self.last_cmd[1]) > 1e-3))
        status = self.status if self._fresh(self.t_status, self.status_timeout, now) else None
        path_stopped = status is not None and (status.level, status.reason) == (
            SafetyStatus.LEVEL_CRITICAL, SafetyStatus.REASON_OBSTACLE_PROXIMITY)
        # E-Stop·센서 고장·안전 상태 끊김이면 탈출하지 않는다
        blocked = status is None or status.level == SafetyStatus.LEVEL_ESTOP or (
            status.reason in (SafetyStatus.REASON_SENSOR_FAULT, SafetyStatus.REASON_ESTOP_REQUEST))
        fresh = self._fresh(self.t_scan, self.scan_timeout, now)
        points = self.scan_points if fresh else None
        measure = self.measure_points if fresh else None
        decision = self.supervisor.update(now, moving, path_stopped, blocked, points, self.position,
                                          measure)
        for event, detail in decision.events:
            self._report(event, detail)
            if event == EV_CLEAR_COSTMAPS:
                self._clear_costmaps()
        if decision.command is not None:      # 탈출 명령, 또는 탈출을 끝내며 한 번 0
            msg = Twist()
            msg.linear.x, msg.angular.z = (float(v) for v in decision.command)
            self.cmd_pub.publish(msg)

    def _report(self, event: str, detail: str):
        text = f'{event}: {detail}'
        if event in (EV_FAIL, EV_GIVE_UP):
            self.get_logger().warn(f'탈출 {text}')
        else:
            self.get_logger().info(f'탈출 {text}')
        self.event_pub.publish(String(data=text))

    def _clear_costmaps(self):
        for client in self.clear_clients:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().warn(f'{client.srv_name} 없음 - costmap 지우기 건너뜀')


def main(args=None):
    rclpy.init(args=args)
    node = EscapeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
