"""로봇 측 구역 진입 처리 노드. amr_fleet_manager의 ZoneRequest/ZoneGrant 서버와 짝이다.

계획 경로(plan)와 위치(robot_pose_topic, map 기준)로 구역 경계까지 남은 거리를 재서 ZoneRequest를 보내고, 허가 전에는
cmd_vel_nav를 감속·정지시켜 cmd_vel_zone_limited로 낸다. 규칙은 core.py와 README '동작 규칙'.

- 위치는 TF가 아니라 토픽(기본 odometry/filtered, ekf_global)으로 받는다. 공용 /tf 구독이 로봇당 약 0.3 코어를 썼다.
  frame_id가 map_frame이 아니면 버린다(잘못 물린 토픽을 조용히 쓰지 않게). 한 번도 못 받았을 때만 정지(fail-closed)하고,
  받은 적이 있으면 오래돼도 마지막 값을 쓴다(CPU 포화로 EKF가 느려질 때 구역과 상관없는 정지를 만들지 않게).
- TF는 zones_frame → map 정적 변환에만 쓰고, 변환이 끝나면 리스너를 치운다.
- 속도 상한 = min(구역 상한, safety/status speed_limit). safety/status가 끊기면 제한 없음(최종 게이트는 amr_safety).
- 최종 cmd_vel은 안전 노드가 낸다 (README 'cmd_vel 체인').
- BACKING·대치 양보 중에는 cmd_vel_nav를 무시하고 core가 준 속도를 직접 낸다.
- 좌석 띠 속도(seat_areas_file, 비우면 끔): 좌석 자리까지 틈으로 정한 상한을 Nav2 speed_limit(nav2_msgs/SpeedLimit)으로
  controller_server에 준다 (seat_speed.py). cmd_vel을 자르지 않고 컨트롤러가 그 속도로 궤적을 짜게 해서 회전 반경이 안 바뀐다.
"""

from __future__ import annotations

import math
import signal
from typing import List, Optional

import rclpy
from amr_msgs.msg import SafetyStatus, ZoneGrant, ZoneRequest
from geometry_msgs.msg import Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from .core import TYPE_RELEASE, ZoneClientConfig, ZoneClientCore, ZoneConfig
from .seat_speed import SeatSpeed, load_seat_areas
from .geometry import scan_blocks_direction
from .zones_config import load_zone_configs, transform_zones

_STATE_TOPIC = 'zone_client/state'
_STATE_PUBLISH_PERIOD_S = 1.0
_SEAT_LIMIT_REPUBLISH_S = 1.0     # 제한 중엔 바뀔 때 + 이 주기로 다시 (컨트롤러가 늦게 떠도 받게)


class ZoneClientNode(Node):

    def __init__(self):
        super().__init__('zone_client')
        p = self.declare_parameter
        # 기본은 네임스페이스(/amr_03 → amr_03), 없으면 amr_01
        default_robot_id = self.get_namespace().strip('/') or 'amr_01'
        self._robot_id = p('robot_id', default_robot_id).value
        zones_file = p('zones_file', '').value
        self._map_frame = p('map_frame', 'map').value
        # 구역 좌표계. 비우면 map 그대로, 'world'면 TF map ← world로 바꾼다
        self._zones_frame = p('zones_frame', '').value
        # map 기준 위치 (ekf_global 출력. amcl_pose는 0.1 m 움직여야 나와서 너무 뜸하다)
        robot_pose_topic = p('robot_pose_topic', 'odometry/filtered').value
        robot_pose_timeout_s = p('robot_pose_timeout_s', 1.0).value     # 넘으면 경고만
        plan_topic = p('plan_topic', 'plan').value
        # zone_grants는 장애 주입기가 중계해서 상대 이름, zone_requests는 중계 안 하는 절대 토픽
        zone_grants_topic = p('zone_grants_topic', 'fleet/zone_grants').value
        zone_requests_topic = p('zone_requests_topic', '/fleet/zone_requests').value
        # Nav2 출력에 구역 상한만 걸어 안전 노드에 넘긴다 (최종 cmd_vel은 안전 노드 몫이라 'cmd_vel'로 내지 않는다)
        cmd_vel_in_topic = p('cmd_vel_in_topic', 'cmd_vel_nav').value
        cmd_vel_out_topic = p('cmd_vel_out_topic', 'cmd_vel_zone_limited').value
        update_rate_hz = p('update_rate_hz', 10.0).value

        safety_status_topic = p('safety_status_topic', 'safety/status').value
        safety_status_timeout_s = p('safety_status_timeout_s', 1.0).value   # 넘으면 제한 없음

        # 0.0이면 core가 정한다 (ROS 파라미터는 None을 못 담는다)
        lookahead_m = p('lookahead_m', 0.0).value

        zones = load_zone_configs(zones_file)
        self._raw_zones = zones
        # zones_frame이 있으면 TF가 들어온 뒤 map 좌표로 바꿔 만든다 (_ensure_core). 그때까지 None
        self._core: Optional[ZoneClientCore] = None
        self._core_params = dict(
            robot_id=self._robot_id,
            trigger_distance_m=p('trigger_distance_m', 3.0).value,
            stop_margin_m=p('stop_margin_m', 0.5).value,
            waiting_margin_m=p('waiting_margin_m', 0.15).value,
            decel_mps2=p('decel_mps2', 1.0).value,
            resend_period_s=p('resend_period_s', 1.0).value,
            retry_period_s=p('retry_period_s', 5.0).value,
            enter_timeout_s=p('enter_timeout_s', 30.0).value,
            drop_grace_s=p('drop_grace_s', 3.0).value,
            lookahead_m=lookahead_m if lookahead_m > 0.0 else None,
            max_linear_velocity_mps=p('max_linear_velocity_mps', 2.0).value,
            backing_speed_mps=p('backing_speed_mps', 0.15).value,
            backing_margin_m=p('backing_margin_m', 0.3).value,
            backing_max_distance_m=p('backing_max_distance_m', 6.0).value,
            backing_timeout_s=p('backing_timeout_s', 45.0).value,
            failed_release_s=p('failed_release_s', 60.0).value,
            yield_distance_m=p('yield_distance_m', 0.6).value,
            yield_hold_s=p('yield_hold_s', 8.0).value,
            yield_timeout_s=p('yield_timeout_s', 10.0).value,
            yield_exit_zone=p('yield_exit_zone', True).value,
        )
        # 대치 양보 중 비킬 쪽 확인용 차체 (기본 물류 0.6 x 0.4 m, 식당은 profile:=restaurant이 zone_client_restaurant.yaml을 얹는다).
        # 구역 입구까지 긴 후진(최대 backing_max_distance_m)이라 몸 폭이 실제보다 좁으면 옆 뒤 모서리가 못 본다
        self._yield_body = dict(
            half_length=p('body_half_length_m', 0.3).value,
            half_width=p('body_half_width_m', 0.2).value,
            lidar_x=p('lidar_x_m', 0.15).value,       # 차체 중심 앞 LiDAR 위치 (amr_description extrinsics.yaml)
            margin=p('yield_check_margin_m', 0.1).value,
        )
        # 좌석 띠 속도 (12/5 식당 시연 스위치). 좌석 사각형은 zones와 같은 좌표계(zones_frame)라 같은 TF로 옮긴다
        self._raw_seat_areas = load_seat_areas(p('seat_areas_file', '').value)
        self._seat_params = dict(
            half_width_m=self._yield_body['half_width'],
            reach_m=p('seat_reach_m', 0.30).value,
            floor_mps=p('seat_floor_mps', 0.4).value,
            ceiling_mps=p('seat_ceiling_mps', 0.75).value,
            ahead_m=p('seat_ahead_m', 0.3).value,
        )
        self._seat: Optional[SeatSpeed] = None
        self._seat_limit: Optional[float] = None
        self._seat_limit_pub_t: Optional[float] = None
        self._speed_limit_pub = None
        if self._raw_seat_areas:
            self._speed_limit_pub = self.create_publisher(
                SpeedLimit, p('speed_limit_topic', 'speed_limit').value, 10)
        # 대치 양보 중 비킬 쪽 확인용
        self._scan: Optional[LaserScan] = None
        self.create_subscription(LaserScan, p('scan_topic', 'scan').value, self._on_scan, qos_profile_sensor_data)
        if not self._zones_frame or self._zones_frame == self._map_frame:
            self._core = ZoneClientCore(ZoneClientConfig(zones=zones, **self._core_params))
            self._seat = SeatSpeed(self._raw_seat_areas, **self._seat_params)

        self._path_xy: List[tuple] = []
        self._speed_cap: Optional[float] = None
        self._safety_status_timeout_s = safety_status_timeout_s
        self._safety_speed_limit: Optional[float] = None
        self._safety_status_last_t: Optional[float] = None
        self._last_cmd_vel_mps: float = 0.0                     # 마지막으로 낸 선속도 (core의 램프 시작점)
        self._backing_linear_x: Optional[float] = None          # None이 아니면 이 값을 직접 낸다
        self._last_state_label: Optional[str] = None
        self._last_state_pub_t: Optional[float] = None
        # 종료 중 콜백이 닫히는 중인 clock·publisher를 안 쓰게 (launch 테스트 간헐적 segfault)
        self._shutting_down = False

        self._robot_pose_topic = robot_pose_topic
        self._robot_pose_timeout_s = robot_pose_timeout_s
        self._last_pose_xy: Optional[tuple] = None
        self._last_pose_yaw: Optional[float] = None
        self._last_pose_t: Optional[float] = None

        # zones_frame 변환이 필요할 때만 TF 리스너를 띄운다
        self._tf_buffer: Optional[Buffer] = None
        self._tf_listener: Optional[TransformListener] = None
        if self._core is None:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._request_pub = self.create_publisher(ZoneRequest, zone_requests_topic, qos)
        self._cmd_vel_pub = self.create_publisher(Twist, cmd_vel_out_topic, 10)
        self._state_pub = self.create_publisher(String, _STATE_TOPIC, 10)
        self.create_subscription(ZoneGrant, zone_grants_topic, self._on_grant, qos)
        self.create_subscription(Path, plan_topic, self._on_path, 10)
        self.create_subscription(Twist, cmd_vel_in_topic, self._on_cmd_vel, 10)
        self.create_subscription(SafetyStatus, safety_status_topic, self._on_safety_status, 10)
        self.create_subscription(Odometry, robot_pose_topic, self._on_robot_pose, 10)
        self._update_timer = self.create_timer(1.0 / update_rate_hz, self._update)

        self.get_logger().info(
            f'zone_client({self._robot_id}): 구역 {zones and [z.zone_id for z in zones] or "없음"}, '
            f'구독 {zone_grants_topic} (허가), {plan_topic} (경로), {robot_pose_topic} (위치), '
            f'{safety_status_topic} (speed_limit) · 발행 {zone_requests_topic}, {_STATE_TOPIC} (상태)')
        if self._raw_seat_areas:
            sp = self._seat_params
            self.get_logger().info(
                f'좌석 띠 속도 켬: 좌석 {len(self._raw_seat_areas)}곳, 뻗음 {sp["reach_m"]:.2f} m, '
                f'바닥 {sp["floor_mps"]:.2f} m/s, 반폭 {sp["half_width_m"]:.3f} m → {self._speed_limit_pub.topic_name}')

    def _on_scan(self, msg: LaserScan):
        self._scan = msg

    def _yield_blocked(self, direction: float) -> bool:
        """비키는 방향(+1 앞, -1 뒤) 차체 끝에서 yield_distance_m + 여유, 옆으로 반폭 + 여유 안에 스캔 점이 있나.
        차체·LiDAR 위치는 파라미터 (식당 몸은 zone_client_restaurant.yaml). 스캔이 없으면 막힌 것으로 본다."""
        scan = self._scan
        if scan is None:
            return True
        b = self._yield_body
        return scan_blocks_direction(
            scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, direction,
            b['half_length'], b['half_width'], b['lidar_x'], self._core_params['yield_distance_m'] + b['margin'],
            b['margin'])

    def _on_path(self, msg: Path):
        if self._shutting_down:
            return
        self._path_xy = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]

    def _on_grant(self, msg: ZoneGrant):
        if self._shutting_down:
            return
        if self._core is None:
            return  # 아직 요청을 보낸 적이 없다
        lease_expiry = None
        if msg.grant == ZoneGrant.GRANT_GRANTED:
            lease_expiry = Time.from_msg(msg.lease_expiry).nanoseconds * 1e-9
        now = self.get_clock().now().nanoseconds * 1e-9
        warning = self._core.on_grant(
            now, msg.robot_id, msg.zone_id, msg.request_id, msg.grant, lease_expiry, msg.reason,
            msg.holder_robot_id)
        if warning:
            self.get_logger().warn(warning)

    def _on_safety_status(self, msg: SafetyStatus):
        if self._shutting_down:
            return
        self._safety_speed_limit = msg.speed_limit
        self._safety_status_last_t = self.get_clock().now().nanoseconds * 1e-9

    def _on_robot_pose(self, msg: Odometry):
        if self._shutting_down:
            return
        # odom 기준(ekf_local) 등 다른 좌표계 위치를 잘못 물렸으면 버린다 (위치 없음으로 본다)
        if msg.header.frame_id != self._map_frame:
            self.get_logger().warn(
                f'{self._robot_pose_topic} frame_id가 {self._map_frame!r}이 아님'
                f'({msg.header.frame_id!r}) - 이 위치는 버림',
                throttle_duration_sec=5.0)
            return
        self._last_pose_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self._last_pose_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._last_pose_t = self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd_vel(self, msg: Twist):
        if self._shutting_down:
            return
        if self._backing_linear_x is not None:
            return  # _update가 직접 낸다
        out = Twist()
        out.linear.x = min(msg.linear.x, self._speed_cap) if self._speed_cap is not None else msg.linear.x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular = msg.angular
        self._cmd_vel_pub.publish(out)
        self._last_cmd_vel_mps = out.linear.x

    def _set_speed_cap(self, cap: Optional[float]):
        """상한이 0으로 바뀌는 순간에만 정지 명령을 한 번 낸다. 상한은 cmd_vel_nav가 들어올 때만 적용되므로,
        Nav2가 발행을 멈추면 마지막 명령이 남아 있기 때문이다. BACKING 중이면 건너뛴다."""
        dropped_to_zero = cap is not None and cap <= 0.0 and (self._speed_cap is None or self._speed_cap > 0.0)
        self._speed_cap = cap
        if dropped_to_zero and self._backing_linear_x is None:
            self._publish_cmd(0.0)

    def _publish_cmd(self, linear_x: float):
        out = Twist()
        out.linear.x = linear_x
        self._cmd_vel_pub.publish(out)
        self._last_cmd_vel_mps = linear_x

    def _robot_xy(self):
        """map 기준 위치. 한 번도 못 받았으면 None, 받은 적이 있으면 오래됐어도 마지막 값 (경고만)."""
        if self._last_pose_xy is None:
            return None
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_pose_t > self._robot_pose_timeout_s:
            self.get_logger().warn(
                f'{self._robot_pose_topic} 위치가 {self._robot_pose_timeout_s:g}초 넘게 안 옴 - '
                f'마지막 위치를 그대로 쓴다', throttle_duration_sec=5.0)
        return self._last_pose_xy

    def _ensure_core(self) -> bool:
        """zones_frame → map_frame TF로 구역을 바꿔 core를 만든다. 아직 TF가 없으면 False."""
        if self._core is not None:
            return True
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._zones_frame, rclpy.time.Time())
        except TransformException as e:
            self.get_logger().warn(
                f'구역 좌표 변환 대기 ({self._zones_frame}→{self._map_frame} TF 없음, 그동안 정지): {e}',
                throttle_duration_sec=5.0)
            return False
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        zones = transform_zones(self._raw_zones, t.x, t.y, yaw)
        seat_areas = [z.area for z in transform_zones(
            [ZoneConfig(f'seat{i}', r) for i, r in enumerate(self._raw_seat_areas)], t.x, t.y, yaw)]
        self._seat = SeatSpeed(seat_areas, **self._seat_params)
        self._core = ZoneClientCore(ZoneClientConfig(zones=zones, **self._core_params))
        self.get_logger().info(
            f'구역 좌표 {self._zones_frame}→{self._map_frame} 변환 (dx={t.x:.3f}, dy={t.y:.3f}, '
            f'dyaw={yaw:.5f}): ' + ', '.join(
                f'{z.zone_id} ' + ' '.join(str(tuple(round(v, 3) for v in r)) for r in z.areas) for z in zones))
        # 더는 안 쓰니 /tf 구독을 치운다
        self.destroy_subscription(self._tf_listener.tf_sub)
        self.destroy_subscription(self._tf_listener.tf_static_sub)
        self._tf_listener = None
        self._tf_buffer = None
        return True

    def _update(self):
        if self._shutting_down:
            return
        if not self._ensure_core():
            self._set_speed_cap(0.0)    # 구역이 어디인지 모르면 정지
            return
        robot_xy = self._robot_xy()
        if robot_xy is None:
            # 위치를 한 번도 못 받았으면 정지. BACKING 중이면 이번 틱만 멈추고 위치가 오면 이어간다
            self._set_speed_cap(0.0)
            if self._backing_linear_x is not None:
                self._publish_cmd(0.0)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        # 끊김 판단은 노드 몫 (core는 타임스탬프를 모른다). 끊겼으면 제한 없음
        safety_limit = self._safety_speed_limit
        if (self._safety_status_last_t is None
                or now - self._safety_status_last_t > self._safety_status_timeout_s):
            safety_limit = None
        direction = self._core.yield_direction
        outgoing, speed_cap, backing_linear_x, errors = self._core.update(
            now, self._path_xy, robot_xy, safety_limit, self._last_cmd_vel_mps,
            yield_blocked=direction is not None and self._yield_blocked(direction))
        self._backing_linear_x = backing_linear_x
        self._set_speed_cap(speed_cap)
        for error in errors:
            self.get_logger().error(error)
        for item in outgoing:
            msg = ZoneRequest()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.request_id = item.request_id
            msg.robot_id = self._robot_id
            msg.zone_id = item.zone_id
            msg.type = item.type
            self._request_pub.publish(msg)
            if item.type == TYPE_RELEASE:
                self.get_logger().info(f'구역 {item.zone_id} 반납 (request_id={item.request_id})')
        if backing_linear_x is not None:
            self._publish_cmd(backing_linear_x)
        self._publish_seat_limit(now, robot_xy)
        self._publish_state(now)

    def _publish_seat_limit(self, now: float, robot_xy):
        """좌석 띠 상한을 speed_limit으로. 바뀔 때와 _SEAT_LIMIT_REPUBLISH_S마다. 제한 없음은 0 (Nav2 NO_SPEED_LIMIT)."""
        if self._speed_limit_pub is None or self._seat is None:
            return
        limit = self._seat.update(robot_xy, self._last_pose_yaw)
        changed = limit != self._seat_limit
        # 제한 중일 때만 주기 재발행 (띠 밖에서는 바뀔 때 한 번 '제한 없음'만)
        if not changed and (limit is None or (self._seat_limit_pub_t is not None
                                              and now - self._seat_limit_pub_t < _SEAT_LIMIT_REPUBLISH_S)):
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.percentage = False
        msg.speed_limit = 0.0 if limit is None else float(limit)
        self._speed_limit_pub.publish(msg)
        if (limit is None) != (self._seat_limit is None):     # 띠 들어감·나감만 (0.05 단계마다 찍지 않는다)
            self.get_logger().info(
                f'좌석 띠 속도 {"제한 없음" if limit is None else f"{limit:.2f} m/s"} '
                f'({robot_xy[0]:.2f}, {robot_xy[1]:.2f})')
        self._seat_limit = limit
        self._seat_limit_pub_t = now

    def _publish_state(self, now: float):
        label = self._core.state_label(now)
        changed = label != self._last_state_label
        if not changed and self._last_state_pub_t is not None \
                and now - self._last_state_pub_t < _STATE_PUBLISH_PERIOD_S:
            return
        self._state_pub.publish(String(data=label))
        self._last_state_label = label
        self._last_state_pub_t = now

    def prepare_shutdown(self):
        """destroy_node() 전에: 타이머를 지우고 플래그를 켜서 큐에 남은 콜백도 바로 반환하게 한다."""
        self._shutting_down = True
        if self._update_timer is not None:
            self.destroy_timer(self._update_timer)
            self._update_timer = None


def main(args=None):
    rclpy.init(args=args)
    node = ZoneClientNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)    # launch에서 SIGINT가 두 번 온다. 정리 중엔 무시
        node.prepare_shutdown()
        node.destroy_node()
        rclpy.try_shutdown()    # 이미 종료됐으면 넘어간다
