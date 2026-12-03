"""탈출 노드: 안전 노드 바로 앞에서 속도 명령을 넘기고, 갇힘 풀기를 한 곳에서 맡는다 = 진행 감시 사다리
(amr_safety.progress_ladder): Nav2 목표가 남았는데 진행이 없으면 3 s 풀기 움직임 → 8 s costmap 지우기 → 45 s Nav2 목표
취소(관제에 넘김). 12/3 구조 정리: 예전 2 s 탈출 밀기(EscapeSupervisor)는 사다리 풀기·Nav2 BT 복구와 같은 일을 겹쳐 해 서로
끼어들어서 뺐다. 이제 멈추는 판단은 MPPI(사람 층), 비상 브레이크는 안전 노드, 갇힘 풀기는 이 사다리 하나.
손님 앞(WAIT_GUEST)에서는 풀기·지우기·취소·탈출 없이 기다리고, 60 s 넘으면 정지 이유 detail 앞에 '직원 호출'을 붙인다.

사슬 (safety.launch.py escape:=true, 식당 기본):
    ... → (구역 클라이언트) → cmd_vel_zone_limited → [탈출 노드] → cmd_vel_escape → [안전 노드] → cmd_vel(바퀴)
- 평소에는 입력 명령을 받는 즉시 그대로 넘긴다 (안전 노드가 보던 명령과 같다)
- 풀기 중에는 입력을 버리고 풀기 명령을 rate [Hz]로 낸다. 풀기 명령도 안전 노드를 거친다 (우회 없음).
  후보는 안전 노드와 같은 규칙으로 미리 걸러서 안전 노드가 막지 않는 것만 고른다 (amr_safety.escape 후보·규칙)
- 탈출 노드가 죽으면 안전 노드 입력이 끊겨 cmd_timeout 뒤 정지 명령 → 로봇이 선다 (안전 쪽으로 실패)

같은 노드가 정지 이유 판정(amr_safety.stop_reason)의 유일한 작성자다: "지금 왜 서 있나"를 한 번만 정해 stop_reason으로 내고,
사다리는 그 대기 판정(WAIT_*·ESTOP·SENSOR·LOCALIZATION)으로 시계를 멈춘다.

구독: <cmd_vel_in_topic>, scan, safety/status, odom
     사다리·정지 이유: navigate_to_pose/_action/status, plan, zone_client/state, /fleet/robot_states
     정지 이유: perception/obstacles, kidnap_recovery/state, docking/dock/_action/status, /map (새 프로세스·참가자 없음)
발행: <cmd_vel_out_topic>, escape/status (std_msgs/String: "이벤트: 설명", 로그·rosbag 확인용; 사다리는 "ladder " 앞붙임)
     stop_reason (amr_msgs/StopReason: 바뀌면 바로 + 1 Hz, reliable·transient_local 깊이 1.
                  손님 대기가 사다리 guest_call_s를 넘으면 WAIT_GUEST 설명 앞에 "직원 호출")
     announce (std_msgs/String JSON: 손님 대기 2 s 뒤 + 8 s부터 두 배씩(최대 60 s) "비켜 주세요" 알림, amr_safety.announce. 말풍선·소리·
               장면 손님이 듣는다)
서비스 호출(올려 보내기): local_costmap/clear_entirely_local_costmap, global_costmap/clear_entirely_global_costmap,
     navigate_to_pose/_action/cancel_goal (사다리 넘기기)

판정·선택은 amr_safety.escape (ROS 비의존, 단위 테스트). 이 파일은 입출력만 한다.
"""

import dataclasses
import math
import signal
from typing import Optional

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from amr_msgs.msg import RobotState, SafetyStatus, StopReason, TrackedObstacleArray
from amr_perception_core.safety import SafetyConfig

from .escape import (
    SAFETY_CONFIG_KEYS,
    BodyRule,
    EscapeParams,
    smooth_scan_ranges,
)
from .gate import scan_body_points
from .progress_ladder import (
    ACT_CANCEL,
    ACT_CLEAR,
    ACT_UNLOCK,
    EV_STAFF_CALL,
    MODE_CLEARANCE,
    MODE_PATH,
    LadderInput,
    LadderParams,
    ProgressLadder,
    Unlocker,
    path_length,
    unlock_target,
)
from .announce import AnnounceParams, GuestAnnouncer
from .safety_node import yaw_from_quaternion
from .stop_reason import (
    LADDER_HOLD_REASONS,
    GuestTrack,
    StaticMap,
    StopInput,
    StopReasonParams,
    StopReasonTracker,
    WAIT_GUEST,
    decide,
    guest_on_path,
    peer_on_path,
    safety_track_peer,
    wait_reason,
)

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
        self.velocity = (0.0, 0.0)       # odom 몸 선속도·각속도 (정지 이유: 움직이는 중인가)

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
        self._init_ladder()
        self._init_stop_reason()
        self.create_timer(1.0 / rate, self.tick)
        e = self.params
        self.get_logger().info(
            f'escape: {cmd_in} → {cmd_out}, 갇힘 풀기 = 사다리 하나 (후보 {e.linear} m/s·{e.angular} rad/s·'
            f'{e.step_s} s, 상한 {e.attempt_s} s)')

    def _init_ladder(self):
        p = self.declare_parameter
        self.ladder_enabled = p('ladder.enabled', True).value
        d = LadderParams()
        self.ladder_params = LadderParams(**{
            name: type(getattr(d, name))(p(f'ladder.{name}', getattr(d, name)).value)
            for name in LadderParams.__dataclass_fields__})
        self.ladder = ProgressLadder(self.ladder_params)
        lp = self.ladder_params
        self.unlocker = Unlocker(self.rule, self.params.candidates(), attempt_s=self.params.attempt_s,
                                 clearance_floor=lp.unlock_clearance_floor, min_gain=lp.unlock_min_gain,
                                 reverse_penalty=self.params.reverse_penalty, yaw_ok=lp.unlock_yaw_ok,
                                 xy_ok=lp.unlock_xy_ok)
        self.map_frame = p('ladder.map_frame', 'map').value
        self.plan_timeout = p('ladder.plan_timeout', 3.0).value         # s. 1 Hz 재계획 BT 세 번
        # 풀기 움직임이 따를 경로는 더 오래 쓴다: Nav2가 복구(회전·5 s 대기·후진) 중이면 재계획이 멈춰 3 s 지난 경로뿐이고,
        # 서 있는 동안 경로 방향은 그대로다 (12/3 장면 stall1: 풀기 절반이 "스캔·경로·자세 없음"으로 바로 끝났다). 목표가 바뀌면 버린다
        self.unlock_plan_timeout = p('ladder.unlock_plan_timeout', 15.0).value
        self.zone_timeout = p('ladder.zone_state_timeout', 3.0).value   # s. 구역 상태는 바뀔 때·1 Hz
        self.peer_timeout = p('ladder.peer_timeout', 2.0).value         # s. fleet_peer_layer timeout과 같다
        self.robot_id = self.get_namespace().strip('/')
        self.goal_info = None            # 수행 중인 Nav2 목표 (action_msgs/GoalInfo)
        self.plan = None                 # (t, (N, 2) map, 목표 방향 또는 None)
        self.zone_state = None           # (t, 상태)
        self.peers = {}                  # robot_id → (t, x, y) map
        self.yaw = None
        self.stop_reason_enabled = p('stop_reason.enabled', True).value
        # 목표·경로·구역·다른 로봇은 사다리와 정지 이유가 함께 쓴다 (둘 중 하나만 켜도 구독)
        nav = p('ladder.nav_action', 'navigate_to_pose').value
        if self.ladder_enabled or self.stop_reason_enabled:
            self.create_subscription(GoalStatusArray, f'{nav}/_action/status', self.on_goal_status, _latched_qos())
            self.create_subscription(Path, p('ladder.plan_topic', 'plan').value, self.on_plan, 10)
            self.create_subscription(String, p('ladder.zone_state_topic', 'zone_client/state').value,
                                     self.on_zone_state, 10)
            self.create_subscription(RobotState, p('ladder.robot_states_topic', '/fleet/robot_states').value,
                                     self.on_robot_state, 10)
        if not self.ladder_enabled:
            return
        self.cancel_client = self.create_client(CancelGoal, f'{nav}/_action/cancel_goal')
        def step(v, what):
            return f'{v:.0f} s {what}' if v > 0.0 else f'{what} 끔'
        self.get_logger().info(
            f'진행 감시 사다리: {nav} 목표 중 진행 없음 {lp.unlock_s:.0f} s 풀기 → {step(lp.clear_s, "costmap 지우기")} → '
            f'{step(lp.handoff_s, "목표 취소")} (정상 대기 {lp.wait_cap_s:.0f} s까지 뺌), 손님 대기는 돌아가기 없이 기다리고 '
            f'{step(lp.guest_call_s, "직원 호출")}')

    def _init_stop_reason(self):
        p = self.declare_parameter
        d = StopReasonParams()
        values = {name: float(p(f'stop_reason.{name}', getattr(d, name)).value)
                  for name in StopReasonParams.__dataclass_fields__
                  if name not in ('body_half_length', 'body_half_width')}
        # 몸은 안전 노드와 같은 값 (safety.launch.py가 safety.yaml + safety_restaurant.yaml에서 넘긴다)
        self.stop_params = StopReasonParams(body_half_length=self.rule.length / 2.0,
                                            body_half_width=self.rule.width / 2.0, **values)
        self.stop_tracker = StopReasonTracker(period=p('stop_reason.publish_period', 1.0).value)
        self.tracks_timeout = p('stop_reason.tracks_timeout', 1.0).value          # s. 추적 10 Hz
        self.loc_timeout = p('stop_reason.localization_timeout', 5.0).value       # s. amr_bt kidnap_state_stale_s
        self.own_state_timeout = p('stop_reason.robot_state_timeout', 3.0).value  # s. robot_states 1~5 Hz
        self.tracks = None               # (t, [GuestTrack]) map
        self.loc_state = None            # (t, kidnap_recovery/state)
        self.own_mode = None             # (t, 내 RobotState.mode)
        self.docking = False
        self.static_map = None
        self._warned_frame = False
        if not self.stop_reason_enabled:
            return
        # 손님 알림 (v3 3단계): 정지 이유 WAIT_GUEST에서 낸다 (정지 이유를 끄면 알림도 없다)
        self.announcer = None
        if p('announce.enabled', True).value:
            da = AnnounceParams()
            self.announcer = GuestAnnouncer(self.robot_id, AnnounceParams(
                first_s=float(p('announce.first_s', da.first_s).value),
                repeat_s=float(p('announce.repeat_s', da.repeat_s).value),
                repeat_max_s=float(p('announce.repeat_max_s', da.repeat_max_s).value),
                gap_s=float(p('announce.gap_s', da.gap_s).value)))
            self.announce_pub = self.create_publisher(String, p('announce.topic', 'announce').value, 10)
        self.stop_pub = self.create_publisher(StopReason, p('stop_reason.topic', 'stop_reason').value,
                                              _latched_qos())
        self.create_subscription(TrackedObstacleArray, p('stop_reason.obstacles_topic', 'perception/obstacles').value,
                                 self.on_obstacles, 10)
        self.create_subscription(String, p('stop_reason.localization_topic', 'kidnap_recovery/state').value,
                                 self.on_localization, 10)
        dock = p('stop_reason.dock_action', 'docking/dock').value
        if dock:
            self.create_subscription(GoalStatusArray, f'{dock}/_action/status', self.on_dock_status, _latched_qos())
        map_topic = p('stop_reason.map_topic', '/map').value
        if map_topic:     # 사람 층과 같은 가구 거르기 (person이 아닌 트랙이 정적 지도 점유 칸 0.15 m 안이면 사람 아님)
            self.create_subscription(OccupancyGrid, map_topic, self.on_map, _latched_qos())
        sp = self.stop_params
        self.get_logger().info(
            f'정지 이유: 경로 앞 {sp.peer_ahead:.1f} m 로봇 {sp.peer_radius:.2f} m, 손님 {sp.guest_ahead:.1f} m·띠 '
            f'{sp.guest_band:.3f} m (몸 반폭 + {sp.guest_margin:.2f}), 지도 {map_topic or "없음"}')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ 입력
    def on_cmd(self, msg: Twist):
        self.t_cmd = self.now()
        self.last_cmd = (msg.linear.x, msg.angular.z)
        if not self.unlocker.active:
            self.cmd_pub.publish(msg)          # 평소: 받은 즉시 그대로 (지연을 더하지 않는다)

    def on_status(self, msg: SafetyStatus):
        self.status, self.t_status = msg, self.now()

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.position = (p.x, p.y)
        v = msg.twist.twist
        self.velocity = (math.hypot(v.linear.x, v.linear.y), v.angular.z)
        q = msg.pose.pose.orientation
        self.yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def on_goal_status(self, msg: GoalStatusArray):
        active = [s for s in msg.status_list
                  if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)]
        # 새 목표가 앞 목표를 밀어내는 순간 둘이 함께 보일 수 있다: 가장 늦게 받은 것
        info = max(active, key=lambda s: (s.goal_info.stamp.sec, s.goal_info.stamp.nanosec)).goal_info \
            if active else None
        if (info is None) != (self.goal_info is None) or (
                info is not None and bytes(info.goal_id.uuid) != bytes(self.goal_info.goal_id.uuid)):
            self.plan = None          # 앞 목표의 경로로 새 목표 진행을 재지 않는다
        self.goal_info = info

    def on_plan(self, msg: Path):
        if not msg.poses:
            return
        xy = np.array([[q.pose.position.x, q.pose.position.y] for q in msg.poses])
        o = msg.poses[-1].pose.orientation
        # NavFn은 경로 점 방향을 비워(단위 사원수) 두고 마지막 점만 목표 방향을 넣는다. 단위 사원수면 모른다고 본다
        goal_yaw = None if abs(o.w) > 1.0 - 1e-9 else yaw_from_quaternion(o.x, o.y, o.z, o.w)
        self.plan = (self.now(), xy, goal_yaw)

    def on_zone_state(self, msg: String):
        self.zone_state = (self.now(), msg.data)

    def on_robot_state(self, msg: RobotState):
        if msg.robot_id and msg.robot_id != self.robot_id:
            self.peers[msg.robot_id] = (self.now(), msg.pose.position.x, msg.pose.position.y)
        elif msg.robot_id == self.robot_id:
            self.own_mode = (self.now(), msg.mode)

    def on_obstacles(self, msg: TrackedObstacleArray):
        # 추적 노드는 로봇 odom 좌표로 낸다 (amr_01/odom). 경로(map)와 맞추려면 map 좌표로 옮긴다. 12/3 전에는 map이 아니면
        # 통째로 버려 amcl에서 서 있는 손님을 경로 앞 손님(WAIT_GUEST)으로 못 알아봤다 → 사다리가 손님 앞에서 풀기로 밀었다
        # (guest1: 트랙 256이 40 s 내내 있었는데 '복구 중'). 가장 최근 TF를 쓴다 (손님 판정은 0.7 m 띠라 짧은 시차는 괜찮다)
        frame = msg.header.frame_id or self.map_frame
        cos_t, sin_t, tx, ty = 1.0, 0.0, 0.0, 0.0
        if frame != self.map_frame:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
            except TransformException as e:
                if not self._warned_frame:
                    self._warned_frame = True
                    self.get_logger().warn(f'perception/obstacles {frame} → {self.map_frame} TF 없음 - 이번 트랙 안 씀: {e}')
                return
            q = tf.transform.rotation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            cos_t, sin_t = math.cos(yaw), math.sin(yaw)
            tx, ty = tf.transform.translation.x, tf.transform.translation.y
        tracks = []
        for o in msg.obstacles:
            x, y = o.pose.pose.position.x, o.pose.pose.position.y
            tracks.append(GuestTrack(o.track_id, tx + cos_t * x - sin_t * y, ty + sin_t * x + cos_t * y, o.radius,
                                     o.class_name))
        self.tracks = (self.now(), tracks)

    def on_localization(self, msg: String):
        self.loc_state = (self.now(), msg.data)

    def on_dock_status(self, msg: GoalStatusArray):
        self.docking = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
                           for s in msg.status_list)

    def on_map(self, msg: OccupancyGrid):
        info = msg.info
        try:
            self.static_map = StaticMap(msg.data, info.width, info.height, info.resolution,
                                        (info.origin.position.x, info.origin.position.y))
        except ValueError as e:
            self.get_logger().warn(f'지도 무시: {e}')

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
        status = self.status if self._fresh(self.t_status, self.status_timeout, now) else None
        path_stopped = status is not None and (status.level, status.reason) == (
            SafetyStatus.LEVEL_CRITICAL, SafetyStatus.REASON_OBSTACLE_PROXIMITY)
        # E-Stop·센서 고장·안전 상태 끊김이면 풀지 않는다
        blocked = status is None or status.level == SafetyStatus.LEVEL_ESTOP or (
            status.reason in (SafetyStatus.REASON_SENSOR_FAULT, SafetyStatus.REASON_ESTOP_REQUEST))
        fresh = self._fresh(self.t_scan, self.scan_timeout, now)
        points = self.scan_points if fresh else None
        measure = self.measure_points if fresh else None
        stop_in = self._stop_input(now, status) if (self.ladder_enabled or self.stop_reason_enabled) else None
        hold = wait_reason(stop_in, self.stop_params) if stop_in is not None else None
        if self.ladder_enabled:
            wait = None if hold is None or hold.reason not in LADDER_HOLD_REASONS else (
                f'{hold.reason} {hold.detail}'.strip() + (f' (track {hold.track_id})' if hold.track_id >= 0 else '')
                + (f' ({hold.peer_id})' if hold.peer_id else ''))
            self._ladder_tick(now, path_stopped, blocked, points, measure, wait)
        self._publish_stop_reason(now, stop_in)
        # 갇힘 풀기는 사다리 하나만 한다 (12/3 구조 정리: 2 s 탈출 밀기를 뺐다). 풀기 움직임 명령은 _ladder_tick이 낸다

    # ------------------------------------------------------------------ 진행 감시 사다리
    def _map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _fresh_plan(self, now):
        if self.plan is None or now - self.plan[0] > self.plan_timeout:
            return None
        return self.plan

    # ------------------------------------------------------------------ 정지 이유
    def _stop_input(self, now, status) -> StopInput:
        """정지 이유 판정 입력 (사다리 단계는 _publish_stop_reason이 붙인다). 사다리 대기 판정도 이것으로 한다."""
        plan = self._fresh_plan(now)
        sp = self.stop_params
        zone = self.zone_state[1] if (self.zone_state is not None
                                      and now - self.zone_state[0] <= self.zone_timeout) else None
        loc = self.loc_state[1] if (self.loc_state is not None
                                    and now - self.loc_state[0] <= self.loc_timeout) else None
        mode = self.own_mode[1] if (self.own_mode is not None
                                    and now - self.own_mode[0] <= self.own_state_timeout) else None
        peer = guest = safety_peer = None
        fresh = [(rid, x, y) for rid, (t, x, y) in self.peers.items() if now - t <= self.peer_timeout]
        tracks_fresh = self.tracks is not None and now - self.tracks[0] <= self.tracks_timeout
        if status is not None and tracks_fresh:
            safety_peer = safety_track_peer(status.related_track_id, self.tracks[1], fresh, sp)
        if plan is not None:
            pose = self._map_pose()
            robot_xy = None if pose is None else pose[:2]
            peer = peer_on_path(plan[1], fresh, robot_xy, sp.peer_ahead, sp.peer_radius)
            if tracks_fresh:
                guest = guest_on_path(plan[1], self.tracks[1], sp, robot_xy, [(x, y) for _, x, y in fresh],
                                      self.static_map)
        return StopInput(
            safety=None if status is None else (status.level, status.reason, status.related_track_id),
            robot_mode=mode, localization=loc, zone=zone, has_goal=self.goal_info is not None,
            docking=self.docking, speed=self.velocity[0], turn=self.velocity[1], peer=peer, guest=guest,
            safety_peer=safety_peer)

    def _publish_stop_reason(self, now, stop_in: StopInput):
        if not self.stop_reason_enabled:
            return
        if self.unlocker.active:
            stage = 'unlock'
        else:
            stage = self.ladder.recovery_stage() if self.ladder_enabled else None
        handed_off = (self.ladder_enabled and self.ladder.handed_off
                      and now - self.ladder.last_cancel_t <= self.stop_params.blocked_hold_s)
        verdict = decide(dataclasses.replace(
            stop_in, stage=stage, acting=self.unlocker.active, handed_off=handed_off),
            self.stop_params)
        if self.ladder_enabled and self.ladder.staff_call and verdict.reason == WAIT_GUEST:
            # 손님 대기 guest_call_s 넘음: 관제 화면·장면 판정이 같은 값에서 읽게 설명 앞에 붙인다 (메시지 형식은 그대로)
            verdict = dataclasses.replace(verdict, detail=f'직원 호출 · {verdict.detail}')
        if self.announcer is not None:
            note = self.announcer.update(now, verdict.reason, verdict.track_id)
            if note is not None:
                self.announce_pub.publish(String(data=note.to_json()))
                self.get_logger().info(f'손님 알림 {note.n}번째 (트랙 {note.track_id}, 대기 {now - note.wait_start:.0f} s)')
        if not self.stop_tracker.update(now, verdict):
            return
        msg = StopReason()
        msg.robot_id = self.robot_id
        msg.reason = verdict.reason
        since = self.stop_tracker.since
        msg.since = TimeMsg(sec=int(math.floor(since)), nanosec=int((since - math.floor(since)) * 1e9) % 1000000000)
        msg.track_id = int(verdict.track_id)
        msg.peer_id = verdict.peer_id
        msg.detail = verdict.detail
        self.stop_pub.publish(msg)

    # ------------------------------------------------------------------ 진행 감시 사다리 (계속)
    def _ladder_tick(self, now, path_stopped, blocked, points, measure, wait):
        plan = self._fresh_plan(now)
        goal_id = None if self.goal_info is None else bytes(self.goal_info.goal_id.uuid).hex()
        step = self.ladder.update(now, LadderInput(
            goal_id=goal_id, remaining=None if plan is None else path_length(plan[1]),
            position=self.position, yaw=self.yaw, wait=wait,
            acting=self.unlocker.active))
        for event, detail in step.events:
            self._report(f'ladder {event}', detail)
        for action in step.actions:
            if action == ACT_UNLOCK:
                self.unlocker.start(now, MODE_CLEARANCE if path_stopped else MODE_PATH)
            elif action == ACT_CLEAR:
                # 전역만 지운다: 지역 costmap은 Nav2 BT(따라가기 실패 Context·바깥 복구)가 이미 지운다 (12/3 겹침 정리)
                self._clear_costmaps(local=False)
            elif action == ACT_CANCEL:
                self._cancel_goal()
        if self.unlocker.active:
            target, near = None, False
            route = self.plan if (self.plan is not None
                                  and now - self.plan[0] <= self.unlock_plan_timeout) else None
            pose = self._map_pose() if route is not None else None
            if pose is not None:
                lp = self.ladder_params
                near = path_length(route[1]) <= lp.near_goal and route[2] is not None
                target = unlock_target(route[1], pose, route[2], lp.unlock_lookahead, lp.near_goal)
            if blocked or self.goal_info is None:
                command, finished = self.unlocker.stop('E-Stop·센서 고장' if blocked else '목표 끝남')
            else:
                command, finished = self.unlocker.step(now, points, measure, target, near)
            if finished is not None:
                self.ladder.unlock_finished(now)
                self._report('ladder unlock_end', finished)
            if command is not None:
                msg = Twist()
                msg.linear.x, msg.angular.z = (float(v) for v in command)
                self.cmd_pub.publish(msg)

    def _cancel_goal(self):
        if self.goal_info is None:
            return
        if not self.cancel_client.service_is_ready():
            self.get_logger().warn(f'{self.cancel_client.srv_name} 없음 - 목표 취소 건너뜀')
            return
        request = CancelGoal.Request()
        request.goal_info = self.goal_info
        self.cancel_client.call_async(request)

    def _report(self, event: str, detail: str):
        text = f'{event}: {detail}'
        if event.startswith('ladder ') and event[7:] in (
                ACT_CANCEL, 'stall', EV_STAFF_CALL):
            self.get_logger().warn(f'탈출 {text}')
        else:
            self.get_logger().info(f'탈출 {text}')
        self.event_pub.publish(String(data=text))

    def _clear_costmaps(self, local: bool = True):
        for client in self.clear_clients if local else self.clear_clients[1:]:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().warn(f'{client.srv_name} 없음 - costmap 지우기 건너뜀')


def _latched_qos() -> QoSProfile:
    """reliable·transient_local·깊이 1: 늦게 붙어도 마지막 값을 받는다 (rclcpp_action 상태, /map, stop_reason)."""
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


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
