"""가짜 로봇: Nav2·BT 없이 Fleet 메시지만 주고받는다.

amr_bt가 완성되기 전에 Fleet 서버·장애 주입기·하네스 기록을 끝까지 돌려보는 용도다.
- TaskAssignment를 받아 수신 규칙대로 Ack를 보내고 (robot_sim.AssignmentFilter)
- 작업을 직선 이동과 고정 대기로 흉내 내며 TaskStatus를 보내고 (robot_sim.TaskRun)
- RobotState를 주기적으로 보낸다
- 다른 로봇이 먼저 맡은 작업은 거부하거나 멈춘다 (claims.TaskClaims, architecture.md 5-2절)
- pause_on_link_loss_s > 0이면 서버 heartbeat가 끊긴 동안 기다린다 (robot_sim.LinkWatch). pause_mode가 stop이면 그 자리에서
  멈추고, leg이면 지금 구간(선반까지·목적지까지·싣기·내리기)은 마저 하고 다음 구간 앞에서 기다린다(허가 지점 대기)
- 가상 배터리 (robot_sim.Battery, amr_bt battery.hpp와 같은 모델·파라미터 이름). 기본은 닳지 않는다. 충전 작업은 충전기에
  도착한 뒤 battery.charge_target_percent까지 채우고 끝낸다(그동안 MODE_CHARGING). 0 %가 되면 그 자리에서 멈춘다(방전 정지).
  battery.reject_below_percent 밑이면 충전이 아닌 작업을 ASSIGN_BATTERY_LOW로 거부한다 (amr_bt와 같다)
"""

from __future__ import annotations

import time

import rclpy
from amr_msgs.msg import ErrorInfo, FleetHeartbeat, RobotState, Task, TaskAssignment, TaskAssignmentAck, TaskStatus
from builtin_interfaces.msg import Time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from amr_fleet_core.assignment import has_pickup
from amr_fleet_core.claims import TaskClaims
from .robot_sim import DUPLICATE, STALE, AssignmentFilter, Battery, BatteryConfig, LinkWatch, TaskRun


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class FakeRobot(Node):

    def __init__(self):
        super().__init__('fake_robot')
        self._robot_id = self.declare_parameter('robot_id', 'amr_01').value
        start = self.declare_parameter('start_xy', [0.0, 0.0]).value
        self._speed = self.declare_parameter('speed_mps', 1.0).value
        self._dwell_s = self.declare_parameter('dwell_s', 1.0).value
        self._battery = Battery(BatteryConfig(
            initial_percent=self.declare_parameter('battery.initial_percent', 100.0).value,
            move_per_m=self.declare_parameter('battery.move_per_m', 0.0).value,
            idle_per_s=self.declare_parameter('battery.idle_per_s', 0.0).value,
            charge_per_s=self.declare_parameter('battery.charge_per_s', 0.5).value,
        ))
        self._charge_target = self.declare_parameter('battery.charge_target_percent', 100.0).value
        self._reject_below = self.declare_parameter('battery.reject_below_percent', 10.0).value
        self._charging = False
        state_rate_hz = self.declare_parameter('state_rate_hz', 2.0).value
        step_hz = self.declare_parameter('step_hz', 10.0).value
        # 서버 → 로봇 토픽 앞부분. 장애 주입기를 거치면 상대 이름 'fleet'(→ /<robot_id>/fleet/...)
        prefix = self.declare_parameter('server_topic_prefix', '/fleet').value
        # 로봇 → 서버 토픽 앞부분. 장애 주입기가 양방향 끊김을 걸 때(relay_uplink) 'uplink'(→ /<robot_id>/uplink/...)
        uplink = self.declare_parameter('uplink_prefix', '/fleet').value
        # 다른 로봇의 작업 주장을 세는 시간 (서버 reclaim_timeout_s와 같게). 실제 시간
        claim_timeout_s = self.declare_parameter('claim_timeout_s', 5.0).value
        # 끊기면 멈춤 정책: 서버 heartbeat가 이 시간(실제 시간) 동안 안 오면 하던 작업을 멈춘다. 0이면 끄기(계속 수행)
        self._link = LinkWatch(self.declare_parameter('pause_on_link_loss_s', 0.0).value)
        self._paused = False
        # stop: 그 자리에서 멈춤 / leg: 지금 구간은 마저 가고 다음 구간 앞에서 대기 (VDA 5050 확정 구간처럼)
        self._pause_mode = self.declare_parameter('pause_mode', 'stop').value
        if self._pause_mode not in ('stop', 'leg'):
            raise ValueError(f'pause_mode는 stop 또는 leg: {self._pause_mode!r}')

        self._xy = (float(start[0]), float(start[1]))
        self._step_s = 1.0 / step_hz
        self._filter = AssignmentFilter()
        self._run: TaskRun | None = None
        # 짐을 실은 뒤 실패한 배송의 task_id (짐이 아직 실려 있다). 같은 작업이 다시 오면 목적지부터 간다
        self._held_cargo = ''
        self._task: Task | None = None
        self._start_time = Time()
        self._claims = TaskClaims(claim_timeout_s)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._ack_pub = self.create_publisher(TaskAssignmentAck, f'{uplink}/task_assignment_acks', qos)
        self._state_pub = self.create_publisher(RobotState, f'{uplink}/robot_states', qos)
        self._status_pub = self.create_publisher(TaskStatus, f'{uplink}/task_status', qos)
        self.create_subscription(TaskAssignment, f'{prefix}/task_assignments', self._on_assignment, qos)
        self.create_subscription(FleetHeartbeat, f'{prefix}/heartbeat', self._on_heartbeat, qos)
        # 다른 로봇의 보고 (로봇 → 서버 방향이라 장애 주입기를 거치지 않는다, D8)
        self.create_subscription(TaskStatus, '/fleet/task_status', self._on_task_status, qos)
        self.create_subscription(RobotState, '/fleet/robot_states', self._on_robot_state, qos)

        # 이동은 시뮬레이션 시간을 따른다 (use_sim_time이면 /clock 기준)
        self.create_timer(self._step_s, self._step)
        self.create_timer(1.0 / state_rate_hz, self._publish_state)
        self.get_logger().info(
            f'가짜 로봇 {self._robot_id} 시작: xy={self._xy}, 구독 {prefix}/task_assignments')

    def _on_heartbeat(self, msg: FleetHeartbeat):
        self._link.on_heartbeat(time.monotonic())
        if self._filter.on_heartbeat(msg.epoch):
            self.get_logger().info(f'서버 재시작 감지 (epoch={msg.epoch}), 명령 번호 기준 초기화')

    def _on_task_status(self, msg: TaskStatus):
        if msg.robot_id == self._robot_id:
            return
        start = stamp_to_sec(msg.start_time) or stamp_to_sec(msg.header.stamp)
        self._claims.observe(msg.task_id, msg.robot_id, msg.state, start, time.monotonic())
        if self._task is None or self._task.task_id != msg.task_id:
            return
        rival = self._claims.rival(msg.task_id, self._robot_id, stamp_to_sec(self._start_time), time.monotonic())
        if rival is not None:
            self.get_logger().warn(f'{msg.task_id}를 {rival}이 먼저 맡아 멈춘다')
            self._finish(TaskStatus.STATE_FAILED, ErrorInfo(
                code=ErrorInfo.ASSIGN_TASK_TAKEN, message=f'taken by {rival}'))

    def _on_robot_state(self, msg: RobotState):
        if msg.robot_id != self._robot_id:
            self._claims.robot_state(msg.robot_id, msg.current_task_id, time.monotonic())

    def _on_assignment(self, msg: TaskAssignment):
        if msg.robot_id != self._robot_id:
            return
        kind = self._filter.classify(msg.assignment_id)
        if kind == STALE:
            return
        if kind == DUPLICATE:
            result, error = self._filter.last_reply
        else:
            result, error = self._handle(msg)
            self._filter.record(msg.assignment_id, (result, error))
        ack = TaskAssignmentAck()
        ack.header.stamp = self.get_clock().now().to_msg()
        ack.robot_id = self._robot_id
        ack.assignment_id = msg.assignment_id
        ack.assignment_stamp = msg.header.stamp
        ack.result = result
        ack.error = error
        self._ack_pub.publish(ack)

    def _handle(self, msg: TaskAssignment) -> tuple[int, ErrorInfo]:
        if msg.action == TaskAssignment.ACTION_CANCEL:
            if (self._task is not None and self._task.task_id == msg.task.task_id
                    and self._run is not None and self._run.carrying):
                # 짐을 실은 배송은 끊지 않는다 (amr_bt와 같다). 취소가 늦게 닿은 배터리 인터럽트가 실은 짐을 버리지 않게
                return TaskAssignmentAck.RESULT_REJECTED, ErrorInfo(
                    code=ErrorInfo.ASSIGN_ALREADY_BUSY, message=f'cargo loaded (phase {self._run.phase})')
            if self._task is not None and self._task.task_id == msg.task.task_id:
                self._finish(TaskStatus.STATE_FAILED, ErrorInfo(code=ErrorInfo.ASSIGN_CANCELED, message='canceled'))
            return TaskAssignmentAck.RESULT_ACCEPTED, ErrorInfo()
        task_id = msg.task.task_id
        if self._task is not None and self._task.task_id == task_id:
            # 같은 작업을 다른 출처(서버·경매)에서 또 받았다. 다시 시작하지 않는다
            return TaskAssignmentAck.RESULT_ACCEPTED, ErrorInfo()
        rival = self._claims.rival(task_id, self._robot_id, None, time.monotonic())
        if rival is not None or self._claims.completed(task_id, self._robot_id):
            return TaskAssignmentAck.RESULT_REJECTED, ErrorInfo(
                code=ErrorInfo.ASSIGN_TASK_TAKEN, message=f'taken by {rival or self._robot_id}')
        if self._run is not None:
            return TaskAssignmentAck.RESULT_REJECTED, ErrorInfo(
                code=ErrorInfo.ASSIGN_ALREADY_BUSY, message=f'busy with {self._task.task_id}')
        if self._battery.percent < self._reject_below and msg.task.task_type != Task.TYPE_CHARGE:
            return TaskAssignmentAck.RESULT_REJECTED, ErrorInfo(
                code=ErrorInfo.ASSIGN_BATTERY_LOW, message=f'battery {int(self._battery.percent)} %')

        task = msg.task
        pickup = None
        if has_pickup(task.task_type):
            pickup = (task.pickup_pose.position.x, task.pickup_pose.position.y)
        dropoff = (task.dropoff_pose.position.x, task.dropoff_pose.position.y)
        self._task = task
        # 짐을 실은 채 실패했던 그 작업이면 픽업을 건너뛴다 (amr_bt TaskContext.held_cargo와 같다)
        loaded = bool(self._held_cargo) and self._held_cargo == task.task_id
        self._held_cargo = ''
        self._run = TaskRun(self._xy, pickup, dropoff, self._speed, self._dwell_s, loaded=loaded)
        self._start_time = self.get_clock().now().to_msg()
        self._publish_status(TaskStatus.STATE_PENDING, '')
        self._publish_status(TaskStatus.STATE_IN_PROGRESS, self._run.phase)
        return TaskAssignmentAck.RESULT_ACCEPTED, ErrorInfo()

    def _step(self):
        if self._run is None:
            self._battery.update(self._step_s, 0.0, False)
            return
        if self._charging:
            self._battery.update(self._step_s, 0.0, True)
            if self._battery.percent >= self._charge_target:
                self._charging = False
                self._finish(TaskStatus.STATE_COMPLETED, ErrorInfo())
            return
        if self._battery.empty:
            # 방전 정지: 작업을 쥔 채 그 자리에 선다 (사람이 옮겨 충전해야 한다)
            self._run.velocity = (0.0, 0.0)
            self._battery.update(self._step_s, 0.0, False)
            return
        paused = self._link.lost(time.monotonic())
        if paused != self._paused:
            self._paused = paused
            wait = '멈추고 기다림' if self._pause_mode == 'stop' else '지금 구간만 마치고 기다림'
            self.get_logger().warn(
                f'서버 heartbeat 끊김, {self._task.task_id} {wait}' if paused
                else f'서버 heartbeat 돌아옴, {self._task.task_id} 이어서 수행')
        if paused and self._pause_mode == 'stop':
            self._run.velocity = (0.0, 0.0)
            return
        before = self._run.distance
        changed = self._run.step(self._step_s, hold_at_boundary=paused)
        self._xy = self._run.xy
        self._battery.update(self._step_s, self._run.distance - before, False)
        if self._battery.empty:
            self.get_logger().warn(f'배터리 0 %, {self._task.task_id} 중 멈춤 (방전 정지)')
        if self._run.done and self._task.task_type == Task.TYPE_CHARGE:
            # 충전기 도착: 목표까지 채운 뒤 끝낸다 (amr_bt Charge)
            self._charging = True
            self._publish_status(TaskStatus.STATE_IN_PROGRESS, 'charging')
        elif self._run.done:
            self._finish(TaskStatus.STATE_COMPLETED, ErrorInfo())
        elif changed:
            self._publish_status(TaskStatus.STATE_IN_PROGRESS, self._run.phase)

    def _finish(self, state: int, error: ErrorInfo):
        # 끝까지 못 하고 끝났는데 짐을 실은 뒤였으면 짐은 그대로 있다
        carrying = self._run is not None and self._run.carrying
        self._held_cargo = self._task.task_id if state != TaskStatus.STATE_COMPLETED and carrying else ''
        self._publish_status(state, '', error, end=True)
        self._run = None
        self._task = None
        self._charging = False

    def _publish_status(self, state: int, phase: str, error: ErrorInfo | None = None, end: bool = False):
        msg = TaskStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.task_id = self._task.task_id
        msg.robot_id = self._robot_id
        msg.state = state
        msg.phase = phase
        msg.error = error or ErrorInfo()
        msg.start_time = self._start_time
        if end:
            msg.end_time = msg.header.stamp
        msg.distance_traveled = float(self._run.distance)
        self._status_pub.publish(msg)
        # 내가 끝낸 작업을 다른 출처에서 또 받으면 거부한다
        self._claims.observe(msg.task_id, self._robot_id, state, stamp_to_sec(msg.start_time), time.monotonic())

    def _publish_state(self):
        msg = RobotState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.robot_id = self._robot_id
        msg.pose.position.x, msg.pose.position.y = self._xy
        msg.pose.orientation.w = 1.0
        if self._run is not None:
            msg.velocity.linear.x = float(abs(complex(*self._run.velocity)))
            msg.mode = RobotState.MODE_CHARGING if self._charging else RobotState.MODE_BUSY
            msg.current_task_id = self._task.task_id
            msg.item_type = self._task.item_type
        else:
            msg.mode = RobotState.MODE_IDLE
        msg.battery_percent = float(self._battery.percent)
        msg.last_assignment_id = self._filter.last_id
        self._state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
