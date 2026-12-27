"""중앙집중 Fleet 서버 (최소판): 작업 접수 → 할당 → Ack·재전송, heartbeat·작업표 방송.

구역 허가(ZoneRequest/ZoneGrant)는 정원·lease·작업 우선순위 대기열, 교착이면 우선순위 낮은 로봇의 허가를 회수한다.
구역 밖 대치(traffic.standoff): 작업 중인 로봇들이 서로 막고 멈춰 서면 한 대에게 비키라고 한다(ZoneGrant zone_id standoff:*).
흐름은 architecture.md 5-1절.
자동 충전(charging.enabled): 배터리 낮은 로봇에게 충전 작업을 직접 내고, 최소 운영 대수를 지키며 동시 충전을 묶는다.
charging.policy=opportunity(수시 충전, 푸드코트 프로필)면 일반 업무를 먼저 맡기고 남는 유휴 로봇을 충전하며, 수요가 늘면
기회 충전을 취소해 업무로 돌린다 (amr_fleet_core charging, dispatcher.plan_opportunity).
"""

from __future__ import annotations

import fnmatch
import json
import math
import os
import time
import uuid

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from builtin_interfaces.msg import Time
from amr_fleet_core.assignment import RobotInfo, TaskInfo, has_pickup
from amr_fleet_core.assignment.route import RoutePlanner
from amr_fleet_core.assignment.types import MODE_ERROR
from amr_fleet_core.charging import ChargeConfig, Station
from amr_fleet_core.energy import EnergyModel
from amr_fleet_core.deadlock import BACK, StandoffConfig, StandoffDetector
from amr_fleet_core.traffic import Decision, ZoneManager
from amr_fleet_core.walkable import OccupancyMap
from amr_msgs.msg import (ErrorInfo, FleetHeartbeat, FleetTaskTable, RobotFleetMode, RobotState, StopReason, Task,
                          TaskAssignment, TaskAssignmentAck, TaskRecord, TaskStatus, ZoneCongestionArray, ZoneGrant,
                          ZoneRequest)
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .callback_guard import guarded
from .dispatcher import (ROUTE_WARN_INTERVAL_S, STALL_PHASES, TYPE_CHARGE, ChargeEvent, ChargeTask, Dispatcher,
                         DispatcherConfig, Outgoing, RouteEvent, TaskEntry)
from .exception_manager import (CALL, HOLD, REQUEUE, RESEND, STAFF_CALL, Action, ExceptionConfig, ExceptionManager,
                                RobotSnapshot)
from .records import AssignmentLog, load_zones, next_epoch
from .task_gen import Pose2D, load_stations, world_to_map, yaw_to_quaternion

# 로봇 BT의 기다림 시간 초과 (구역 허가 pause_timeout 60 s, 이동 nav_timeout 300 s): 막힌 게 아니라 아직 기다리는 중이라
# 짐 실은 작업 실패 중 다시 내도 소용없는 것: 없음 (12/4). 전에는 위치 잃음·후진 안전 한도를 붙잡아 직원 확인(staff_ack)을
# 기다렸는데, 둘 다 로봇 쪽에서 스스로 풀리고(구역 failed 60 s 자동 풀림 U12, 위치 복구가 다시 수렴하면 tracking) staff_ack를
# 내는 코드가 없어 영원히 붙잡혔다. 이제 모두 간격을 두고 다시 내고, 로봇이 MODE_ERROR인 동안은 dispatcher가 기다린다.
# 못 풀리면 에피소드 60 s 직원 호출이 한 번 나간다
NO_RETRY_CODES: tuple = ()


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(seconds: float) -> Time:
    sec, nanosec = divmod(int(round(seconds * 1e9)), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


# 구역 밖 대치 양보 지시의 ZoneGrant.zone_id (ZoneGrant.msg). 구역 클라이언트가 이 이름으로 구역 회수와 구별한다
STANDOFF_ZONE_BACK = 'standoff:back'
STANDOFF_ZONE_FORWARD = 'standoff:forward'


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def task_info(msg: Task) -> TaskInfo:
    """Task 메시지 → amr_fleet_core 입력. DELIVERY·COLLECT만 픽업이 있다 (Task.msg 주석)."""
    pickup = None
    if has_pickup(msg.task_type):
        pickup = (msg.pickup_pose.position.x, msg.pickup_pose.position.y)
    deadline = stamp_to_sec(msg.deadline)
    return TaskInfo(
        task_id=msg.task_id,
        task_type=msg.task_type,
        dropoff_xy=(msg.dropoff_pose.position.x, msg.dropoff_pose.position.y),
        priority=msg.priority,
        # 기록용. aging은 이 값이 아니라 dispatcher.add_task의 received_at(서버 시계)으로 잰다 - 보낸 쪽
        # (대시보드 등) 시계가 서버와 다르면 msg.created_time만으로는 대기 시간을 믿을 수 없다
        created=stamp_to_sec(msg.created_time),
        pickup_xy=pickup,
        deadline=deadline if deadline > 0 else None,
    )


def pick_stations(stations: dict[str, Pose2D], pattern: str) -> dict[str, Pose2D]:
    """이름이 pattern(* 패턴)에 맞는 스테이션. 패턴이 비면 없음."""
    return {name: pose for name, pose in sorted(stations.items()) if pattern and fnmatch.fnmatchcase(name, pattern)}


def resolve_config_path(path: str, config_dir: str) -> str:
    """상대 이름(예: stations_restaurant.yaml)이면 패키지 config/ 아래 파일. 절대 경로·빈 값은 그대로.

    설정 파일(yaml)에서 패키지 설치 경로를 몰라도 스테이션 파일을 고를 수 있게 한다.
    """
    if not path or os.path.isabs(path) or not config_dir:
        return path
    return os.path.join(config_dir, path)


def resolve_package_path(path: str) -> str:
    """package://<패키지>/<경로>면 그 패키지 share 아래 파일. 그 밖은 그대로."""
    prefix = 'package://'
    if not path.startswith(prefix):
        return path
    package, _, rest = path[len(prefix):].partition('/')
    return os.path.join(get_package_share_directory(package), rest)


def format_charge_event(e: ChargeEvent) -> str:
    """수시 충전 결정 1건의 로그 문장 (명세 D.4: 로봇, 이유, 배터리, 충전기, 예약·해제, 취소 이유)."""
    who = f'{e.robot_id} ({e.battery:.1f} %)' if e.robot_id else ''
    reason = {'required': '필수', 'opportunity': '기회'}.get(e.reason, e.reason)
    text = {
        'reserve': f'충전 예약 [{reason}]: {who} → {e.station} ({e.task_id})',
        'cancel': f'충전 취소 [{reason}, {e.detail}]: {who} {e.station} ({e.task_id}) - 최종 보고까지 같은 번호로 재전송',
        'cancel_unsent': f'보내기 전 충전 예약 지움 [{reason}, {e.detail}]: {who} {e.station}',
        'cancel_timeout': f'충전 취소 확인 없음 → 격리(업무 안 줌), 충전기 {e.station} 유지: {who} - {e.detail}',
        'cancel_inferred': f'충전 취소 최종 보고 없이 정리: {who} ({e.task_id}) - {e.detail}',
        'closed': f'충전 끝 [{reason}, {e.detail}]: {who} {e.station} - 충전기 반경을 벗어날 때까지 잡아 둔다',
        'exited': f'출차 확인: {who}가 {e.station} 반경을 벗어남 → 충전기 놓음',
        'unreachable': f'필수 충전 보류: {who} → {e.station} - {e.detail}',
        'reclassified': f'기회 → 필수 충전으로 바꿈 (배터리 기준 밑): {who} {e.station}',
        'adopted': f'충전 장부 다시 만듦 [{reason}]: {who} {e.station} ({e.task_id}) - {e.detail}',
        'shortage': f'운영 부족: {who + " - " if who else ""}{e.detail}',
        'clamp': f'최소 운영 대수 조정: {e.detail}',
    }
    return text.get(e.kind, f'{e.kind}: {who} {e.station} {e.detail}')


def format_route_event(e: RouteEvent) -> str:
    """경로 시간 비용(route_time) 경고 1건의 로그 문장."""
    if e.kind == 'unreachable':
        return (f'경로 없음 → 배정 보류: {e.task_id} - {e.detail} '
                f'(같은 작업은 {ROUTE_WARN_INTERVAL_S:g} s에 한 번)')
    if e.kind == 'fallback':
        return f'경로 계산 한도 초과 → 직선 시간으로 대신: {e.detail}'
    return f'{e.kind}: {e.task_id} {e.detail}'


# 정지 이유 중 "기다림" (손님·다른 로봇·구역 허가·양보 후진). 막힘·복구(RECOVERING·BLOCKED)·안전 정지는 아니다
WAIT_REASONS = (StopReason.WAIT_GUEST, StopReason.WAIT_ROBOT, StopReason.WAIT_ZONE)


def is_wait_reason(reason: str) -> bool:
    return reason in WAIT_REASONS


def stop_wait_counts(reason: str, age_s: float, waited_s: float, stale_s: float, wait_cap_s: float) -> bool:
    """안 움직이는 로봇 판정에서 뺄 대기인가: 대기 이유이고, 값이 새롭고(age < stale), 대기가 아직 상한 안."""
    return is_wait_reason(reason) and age_s <= stale_s and (wait_cap_s <= 0 or waited_s < wait_cap_s)


# 대치 해소 로그의 고른 까닭 (amr_fleet_core standoff.py YieldOrder.reason)
STANDOFF_REASON = {'facing': '마주 섬', 'facing_group': '묶음 안 마주 섬', 'waiting': '허가 대기',
                   'idle': 'IDLE 막음', 'busy': '작업 중 우선순위'}


class FleetManager(Node):

    def __init__(self):
        super().__init__('fleet_manager')
        self._server_id = self.declare_parameter('server_id', 'fleet_manager').value
        # 자동 충전: 충전기·대기 위치는 작업 생성기와 같은 스테이션 파일(world 좌표)에서 이름으로 고른다
        charging = self.declare_parameter('charging.enabled', False).value
        stations = {}
        # 상대 이름이면 이 패키지 config/ 아래 (설정 파일에서 stations_restaurant.yaml처럼 이름만 적을 수 있게)
        try:
            config_dir = os.path.join(get_package_share_directory('amr_fleet_manager'), 'config')
        except PackageNotFoundError:
            config_dir = ''
        stations_file = resolve_config_path(self.declare_parameter('charging.stations_file', '').value, config_dir)
        origin = list(self.declare_parameter('charging.map_origin_in_world', [-0.0439, 1.4712, -0.00088]).value)
        if stations_file:
            stations = {name: world_to_map(pose, origin) for name, pose in load_stations(stations_file).items()}
        chargers = pick_stations(stations, self.declare_parameter('charging.charger_pattern', 'charger_*').value)
        waits = pick_stations(stations, self.declare_parameter('charging.wait_pattern', 'wait_*').value)
        energy_check = self.declare_parameter('energy.enabled', False).value
        interrupt = self.declare_parameter('interrupt.enabled', False).value
        if (charging or energy_check or interrupt) and not chargers:
            raise ValueError('charging.enabled·energy.enabled·interrupt.enabled인데 충전기가 없다 '
                             f'(charging.stations_file={stations_file!r})')
        # Task 메시지에 넣을 자세 (map 좌표)
        self._station_poses = {**chargers, **waits}
        # 피크 시간대 [시작, 끝, 시작, 끝, ...] (서버 시작부터 노드 시계 s). 작업 생성기 profile과 같은 시각으로 맞춘다
        flat = [float(v) for v in self.declare_parameter('charging.peaks', [0.0]).value]
        flat = [] if flat == [0.0] else flat
        if len(flat) % 2:
            raise ValueError(f'charging.peaks는 [시작, 끝, ...] 짝수 개: {flat}')
        peaks = tuple(zip(flat[0::2], flat[1::2]))
        # 충전 정책: legacy(기본, 위 규칙) / opportunity(수시 충전). opportunity에서는 고정 피크를 쓰지 않는다
        policy = self.declare_parameter('charging.policy', 'legacy').value
        if policy == 'opportunity' and peaks:
            self.get_logger().warn(f'charging.policy=opportunity라 charging.peaks {list(peaks)}를 쓰지 않는다 '
                                   '(수요 기반 충전 대수와 고정 피크 상한이 겹치지 않게)')
            peaks = ()
        self._t0 = self._now_sec()
        # 관제 예외 관리 (exception_manager.py): 막힌 뒤 행동을 에피소드 시계 하나로. 끄면(기본) 예전 그대로
        # (stall_s·failed_retries·retry_loaded_on_same_robot). 켜면 그 셋은 예외 관리 밑으로 들어간다 (README '예외 관리')
        exc_enabled = self.declare_parameter('exception_manager.enabled', False).value
        self._dispatcher = Dispatcher(DispatcherConfig(
            algorithm=self.declare_parameter('assignment.algorithm', 'nearest').value,
            min_battery_percent=self.declare_parameter('assignment.min_battery_percent', 20.0).value,
            robot_timeout_s=self.declare_parameter('robot_timeout_s', 3.0).value,
            resend_interval_s=self.declare_parameter('resend.interval_s', 1.0).value,
            max_resends=self.declare_parameter('resend.max_resends', 5).value,
            failed_retries=self.declare_parameter('assignment.failed_retries', 1).value,
            reclaim_timeout_s=self.declare_parameter('assignment.reclaim_timeout_s', 5.0).value,
            orphan_timeout_s=self.declare_parameter('assignment.orphan_timeout_s', 15.0).value,
            station_clearance_m=self.declare_parameter('assignment.station_clearance_m', 1.0).value,
            retry_loaded_on_same_robot=self.declare_parameter('assignment.retry_loaded_on_same_robot', True).value,
            standing_radius_m=self.declare_parameter('assignment.standing_radius_m', 0.5).value,
            idle_return_s=self.declare_parameter('assignment.idle_return_s', 10.0).value,
            stuck_after_failures=self.declare_parameter('assignment.stuck_after_failures', 3).value,
            stall_s=self.declare_parameter('assignment.stall_s', 120.0).value,
            stuck_retry_s=self.declare_parameter('assignment.stuck_retry_s', 300.0).value,
            cost_fn=self.declare_parameter('assignment.cost_fn', 'euclidean').value,
            congestion_weight=self.declare_parameter('assignment.congestion_weight', 3.0).value,
            congestion_timeout_s=self.declare_parameter('assignment.congestion_timeout_s', 3.0).value,
            charging_enabled=charging,
            charge=ChargeConfig(
                low_percent=self.declare_parameter('charging.low_percent', 30.0).value,
                min_in_service=self.declare_parameter('charging.min_in_service', 0).value,
                peaks=peaks,
                pre_peak_s=self.declare_parameter('charging.pre_peak_s', 0.0).value,
                pre_peak_percent=self.declare_parameter('charging.pre_peak_percent', 80.0).value,
                peak_max_charging=self.declare_parameter('charging.peak_max_charging', 0).value,
                peak_target_percent=self.declare_parameter('charging.peak_target_percent', 100.0).value,
                policy=policy,
                opportunity_start_percent=self.declare_parameter('charging.opportunity_start_percent', 85.0).value,
                reserve_robots=self.declare_parameter('charging.reserve_robots', 1).value,
                demand_window_s=self.declare_parameter('charging.demand_window_s', 120.0).value,
                service_time_default_s=self.declare_parameter('charging.service_time_default_s', 60.0).value,
                target_utilization=self.declare_parameter('charging.target_utilization', 0.8).value,
                min_idle_s=self.declare_parameter('charging.min_idle_s', 5.0).value,
                min_charge_s=self.declare_parameter('charging.min_charge_s', 10.0).value,
                cooldown_s=self.declare_parameter('charging.cooldown_s', 15.0).value,
                min_net_gain_percent=self.declare_parameter('charging.min_net_gain_percent', 2.0).value,
                plan_period_s=self.declare_parameter('charging.plan_period_s', 1.0).value,
                dock_s=self.declare_parameter('charging.dock_s', 5.0).value,
                exit_s=self.declare_parameter('charging.exit_s', 5.0).value,
                idle_horizon_s=self.declare_parameter('charging.idle_horizon_s', 300.0).value,
                recall_min_percent=self.declare_parameter('charging.recall_min_percent', 35.0).value,
                busy_target_percent=self.declare_parameter('charging.busy_target_percent', 0.0).value,
                exit_timeout_s=self.declare_parameter('charging.exit_timeout_s', 30.0).value,
                recall_low_margin_percent=self.declare_parameter('charging.recall_low_margin_percent', 10.0).value,
            ),
            chargers=tuple(Station(name, pose[:2]) for name, pose in chargers.items()),
            wait_stations=tuple(Station(name, pose[:2]) for name, pose in waits.items()),
            energy_check=energy_check,
            energy=EnergyModel(
                move_per_m=self.declare_parameter('energy.move_per_m', 0.05).value,
                idle_per_s=self.declare_parameter('energy.idle_per_s', 0.002).value,
                speed_mps=self.declare_parameter('energy.speed_mps', 0.5).value,
                path_factor=self.declare_parameter('energy.path_factor', 1.3).value,
                reserve_percent=self.declare_parameter('energy.reserve_percent', 5.0).value,
                charge_per_s=self.declare_parameter('energy.charge_per_s', 0.5).value,
                charge_target_percent=self.declare_parameter('energy.charge_target_percent', 100.0).value,
            ),
            battery_weight=self.declare_parameter('assignment.battery_weight', 0.0).value,
            aging_rate=self.declare_parameter('assignment.aging_rate', 0.0).value,
            interrupt_enabled=interrupt,
            interrupt_reserve_percent=self.declare_parameter('interrupt.reserve_percent', 2.0).value,
            route_service_s=self.declare_parameter('assignment.route.service_s', 0.0).value,
            route_budget_s=self.declare_parameter('assignment.route.budget_s', 0.2).value,
            exception_manager=exc_enabled,
            unloaded_backoff_after=self.declare_parameter('assignment.unloaded_backoff_after', 3).value,
            unloaded_backoff_first_s=self.declare_parameter('assignment.unloaded_backoff_first_s', 60.0).value,
            unloaded_backoff_max_s=self.declare_parameter('assignment.unloaded_backoff_max_s', 300.0).value,
            loaded_error_give_up_s=self.declare_parameter('assignment.loaded_error_give_up_s', 0.0).value,
            loaded_blocked_give_up_s=self.declare_parameter('assignment.loaded_blocked_give_up_s', 0.0).value,
            lost_call_delay_s=self.declare_parameter('assignment.lost_call_delay_s', 30.0).value,
            orphan_loaded_max=self.declare_parameter('assignment.orphan_loaded_max', 2).value,
            lost_cargo_clear_s=self.declare_parameter('assignment.lost_cargo_clear_s', 300.0).value,
        ))
        # 경로 시간 비용 (cost_fn route_time, 명세 C.2): 정적 지도를 읽어 경로 계획기를 넣는다
        if self._dispatcher.config.cost_fn == 'route_time':
            map_file = self.declare_parameter('assignment.route.map_file', '').value
            if not map_file:
                raise ValueError('cost_fn route_time에는 assignment.route.map_file(정적 지도 yaml)이 필요하다 '
                                 '(식당: extra_params_file에 fleet_manager_route.yaml을 더한다)')
            map_file = resolve_package_path(map_file)
            try:
                planner = RoutePlanner(
                    OccupancyMap.from_yaml(map_file),
                    clearance_m=self.declare_parameter('assignment.route.clearance_m', 0.32).value,
                    cell_m=self.declare_parameter('assignment.route.cell_m', 0.2).value,
                    speed_mps=self.declare_parameter('assignment.route.speed_mps', 0.5).value,
                    min_speed_mps=self.declare_parameter('assignment.route.min_speed_mps', 0.1).value,
                    slowdown=self.declare_parameter('assignment.route.slowdown', 0.45).value,
                    snap_m=self.declare_parameter('assignment.route.snap_m', 1.0).value)
            except ValueError as e:
                # 통행 칸 0개면 어떤 작업도 배정되지 않으므로 시작하지 않는다
                raise ValueError(f'경로 시간 비용 지도 {map_file}: {e}') from e
            self._dispatcher.set_route_planner(planner)
            self.get_logger().info(
                f'경로 시간 비용: 지도 {map_file}, 통행 칸 {planner.nodes}개 ({planner.cell:g} m, 덩어리 '
                f'{planner.components}개, 본 덩어리 {planner.main_nodes}칸), 속도 '
                f'{planner.speed:g} m/s × (1 − {planner.slowdown:g} × 혼잡도), 계산 한도 '
                f'{self._dispatcher.config.route_budget_s:g} s (넘으면 직선 시간)')
            # 정차 자리(스테이션 파일)가 본 덩어리에 붙는지. 지도·clearance_m이 바뀌어 통로가 끊겨도 알 수 있게
            stops = {name: pose[:2] for name, pose in stations.items()}
            problems = planner.check_stops(stops)
            if problems:
                self.get_logger().warn(
                    f'경로 지도 본 덩어리에 안 붙는 정차 자리 {len(problems)}곳 ({stations_file}, 그 자리로 가는 작업은 '
                    '배정되지 않는다): ' + '; '.join(problems))
            elif stops:
                far = max(planner.attach(xy)[1] for xy in stops.values())
                self.get_logger().info(
                    f'정차 자리 {len(stops)}곳 모두 본 덩어리에 붙음 (가장 먼 것 {far:.2f} m, {stations_file})')
            if self._dispatcher.config.battery_weight > 0:
                self.get_logger().warn(
                    f'assignment.battery_weight {self._dispatcher.config.battery_weight:g}: route_time 비용은 초 [s]인데 '
                    '배터리 항은 m 단위로 더한다. 단위가 달라 같이 켜지 않는다')
        self._exceptions = None
        if exc_enabled:
            self._exceptions = ExceptionManager(ExceptionConfig(
                enabled=True,
                still_m=self.declare_parameter('exception_manager.still_m', 0.5).value,
                still_s=self.declare_parameter('exception_manager.still_s', 3.0).value,
                release_m=self.declare_parameter('exception_manager.release_m', 1.0).value,
                decide_s=self.declare_parameter('exception_manager.decide_s', 20.0).value,
                call_s=self.declare_parameter('exception_manager.call_s', 60.0).value,
                low_battery_percent=self.declare_parameter('exception_manager.low_battery_percent', 15.0).value,
                retry_first_s=self.declare_parameter('exception_manager.retry_first_s', 10.0).value,
                retry_max_s=self.declare_parameter('exception_manager.retry_max_s', 60.0).value,
                done_grace_s=self.declare_parameter('exception_manager.done_grace_s', 5.0).value,
                fault_call_s=self.declare_parameter('exception_manager.fault_call_s', 75.0).value,
                fault_window_s=self.declare_parameter('exception_manager.fault_window_s', 300.0).value))
            low = self._exceptions.config.low_battery_percent
            charge_low = self._dispatcher.config.charge.low_percent
            if self._dispatcher.config.charging_enabled and low > 0 and low >= charge_low:
                # 자동 충전 기준 이상이면 충전하러 가는 정상 로봇이 잠깐 설 때마다 직원을 부른다 (12/3 B-v3 어려운 판 5호 2번)
                raise ValueError(f'exception_manager.low_battery_percent({low:g})는 charging.low_percent({charge_low:g})보다 '
                                 '작아야 한다: 그 사이는 로봇이 스스로 충전하러 가는 정상 구간')
        self._charge_waiting: list[str] = []
        self._stuck: set[str] = set()
        self._stalled_loaded: set[str] = set()
        # 수시 충전 로그: 같은 경고(unreachable·shortage)는 로봇마다 30 s에 한 번, 수요 요약은 바뀔 때만
        self._event_logged: dict[tuple[str, str], float] = {}
        self._demand_logged = None
        # 로봇별 마지막 TaskStatus.phase (대치 판정: 도킹·적재 중인 로봇은 멈춰 있는 게 정상이라 뺀다)
        self._phase: dict[str, str] = {}
        self._phase_at: dict[str, float] = {}     # 로봇 → 지금 단계에 들어간 시각 (사람 신호 기다린 시간)
        # 로봇 정지 이유 (/<로봇>/stop_reason, 탈출 노드가 바뀌면 + 1 Hz, transient_local). 로봇 → (이유, 받은 시각, 그 대기 시작)
        # 대기(WAIT_*)인 동안은 안 움직이는 로봇 판정(stall_s)에서 뺀다. 오래된 값(stale_s)·너무 긴 대기(wait_cap_s)는 안 뺀다:
        # 비키지 않는 손님 앞에서 끝없이 기다리는 로봇은 결국 서버가 넘긴다 (설계 U13 '같은 이유 120 s')
        self._stop_reason_stale_s = self.declare_parameter('stop_reason.stale_s', 3.0).value
        self._stop_reason_wait_cap_s = self.declare_parameter('stop_reason.wait_cap_s', 120.0).value
        self._stop_reasons: dict[str, tuple[str, float, float]] = {}
        self._stop_reason_subs: dict[str, object] = {}
        heartbeat_period_s = self.declare_parameter('heartbeat_period_s', 0.2).value
        task_table_period_s = self.declare_parameter('task_table_period_s', 1.0).value
        # 끝난 작업을 작업표에 싣는 시간 [s] (실제 시간, dispatcher.table_tasks). 0이면 모두 싣는다
        self._table_finished_keep_s = self.declare_parameter('task_table_finished_keep_s', 0.0).value
        tick_s = self.declare_parameter('tick_s', 0.05).value
        self._epoch = next_epoch(self.declare_parameter('epoch_file', '').value)
        self._zones = ZoneManager(
            # 구역 모양은 world 좌표라 스테이션과 같은 map 원점으로 옮긴다 (한 방향 구역의 입구를 RobotState로 본다)
            load_zones(self.declare_parameter('traffic.zones_file', '').value, origin),
            lease_s=self.declare_parameter('traffic.lease_s', 5.0).value,
            release_timeout_s=self.declare_parameter('traffic.release_timeout_s', 30.0).value,
            deadlock_strategy=self.declare_parameter('traffic.deadlock_strategy', 'revoke').value)
        # 구역 밖 대치 (amr_fleet_core deadlock/standoff.py). 위치는 RobotState(2 Hz), 시계는 노드 시계
        self._standoff = None
        if self.declare_parameter('traffic.standoff.enabled', True).value:
            standoff_config = StandoffConfig(
                radius_m=self.declare_parameter('traffic.standoff.radius_m', 1.2).value,
                still_s=self.declare_parameter('traffic.standoff.still_s', 10.0).value,
                still_m=self.declare_parameter('traffic.standoff.still_m', 0.2).value,
                cooldown_s=self.declare_parameter('traffic.standoff.cooldown_s', 20.0).value,
                # 마주 선 작업 중 두 대만 이만큼 서도 대치 (standoff.py 모듈 설명). 0이면 still_s와 같다(예전)
                facing_still_s=self.declare_parameter('traffic.standoff.facing_still_s', 0.0).value or None)
            self._standoff = StandoffDetector(standoff_config)
        # 켜졌는지 판 관문이 센다 (12/4 시연 판은 꺼진 채 돌았는데 로그로 못 잡았다). 글자를 바꾸면 story_gate.py도 고친다
        if self._standoff is not None:
            c = standoff_config
            self.get_logger().info(
                f'대치 양보 켬: still_s {c.still_s:.1f}, '
                f'facing_still_s {(c.facing_still_s if c.facing_still_s is not None else c.still_s):.1f}, '
                f'cooldown_s {c.cooldown_s:.1f}')
        else:
            self.get_logger().info('대치 양보 끔')
        csv_path = self.declare_parameter('assignments_csv', '').value
        self._log = AssignmentLog(csv_path) if csv_path else None

        self._heartbeat_seq = 0
        self._table_seq = 0
        # 재전송할 때 header.stamp를 바꾸지 않도록 첫 발송 메시지를 그대로 둔다
        self._sent: dict[int, TaskAssignment] = {}

        # TODO(하연): api.md 6절 QoS 기본값이 정해지면 토픽별로 맞춘다
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._assignment_pub = self.create_publisher(TaskAssignment, '/fleet/task_assignments', qos)
        self._heartbeat_pub = self.create_publisher(FleetHeartbeat, '/fleet/heartbeat', qos)
        self._table_pub = self.create_publisher(FleetTaskTable, '/fleet/task_table', qos)
        self._grant_pub = self.create_publisher(ZoneGrant, '/fleet/zone_grants', qos)
        self.create_subscription(Task, '/fleet/task_requests', self._on_task, qos)
        self.create_subscription(RobotState, '/fleet/robot_states', self._on_robot_state, qos)
        self.create_subscription(TaskAssignmentAck, '/fleet/task_assignment_acks', self._on_ack, qos)
        self.create_subscription(TaskStatus, '/fleet/task_status', self._on_status, qos)
        self.create_subscription(ZoneRequest, '/fleet/zone_requests', self._on_zone_request, qos)
        # 하이브리드: 서버와 끊겨 분산 모드로 도는 로봇 (amr_fleet_decentralized, architecture.md 5-2절)
        self.create_subscription(RobotFleetMode, '/fleet/robot_modes', self._on_robot_mode, qos)
        # 혼잡도 반영 할당 (식당 시연 1-1, api.md 4-5절). 끈 쪽은 구독하지 않아 켬/끔 조건이 섞이지 않는다
        if self._dispatcher.config.cost_fn in ('congestion', 'route_time'):
            self.create_subscription(ZoneCongestionArray, '/fleet/congestion', self._on_congestion, qos)

        # 재전송·heartbeat 주기는 네트워크 쪽 시간이라 use_sim_time과 상관없이 실제 시간으로 잰다
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(heartbeat_period_s, self._publish_heartbeat, clock=steady)
        self.create_timer(task_table_period_s, self._publish_table, clock=steady)
        self.create_timer(tick_s, self._resend, clock=steady)
        self.create_timer(tick_s, self._expire_zones, clock=steady)
        if self._standoff is not None:
            # still_s(20 s)를 노드 시계로 재므로 타이머도 노드 시계 (use_sim_time이면 시뮬레이션 시간)
            self.create_timer(1.0, self._check_standoffs)
        if self._exceptions is not None:
            # 예외 관리 판단 하나하나를 JSON 한 줄로 (새 메시지 형식·새 프로세스 없이). 시계는 노드 시계
            self._events_pub = self.create_publisher(String, '/fleet/events', qos)
            self.create_timer(1.0, self._check_exceptions)
            # 직원 확인 (data = 로봇 이름): 붙잡아 둔 실은 작업을 새 번호로 한 번 다시 낸다
            self.create_subscription(String, '/fleet/staff_ack', self._on_staff_ack, 10)
            # 사람 신호를 기다리다 직원을 부른 로봇을 직원이 확인하면 = 직원이 와서 싣기·내리기를 끝냈다 (amr_bt handoff_confirm)
            self._handoff_pub = self.create_publisher(String, '/fleet/handoff_done', qos)
            c = self._exceptions.config
            self.get_logger().info(
                f'예외 관리 켬: {c.still_m:g} m 안 {c.still_s:g} s → 막힘, {c.decide_s:g} s 판단(빈 로봇 넘기기·짐 실은 로봇 '
                f'기다림), {c.call_s:g} s 또는 배터리 {c.low_battery_percent:g} % 이하 직원 호출, {c.release_m:g} m 나아가면 끝. '
                'stall_s·실패 재시도(같은 로봇 같은 목표)는 쓰지 않는다. '
                f'짐 포기 한도: 고장 모드 합 {self._dispatcher.config.loaded_error_give_up_s:g} s, '
                f'묶여 기다림 합 {self._dispatcher.config.loaded_blocked_give_up_s:g} s (0 = 끔)')
        if self._dispatcher.opportunity:
            # 수시 충전: 이벤트(작업·상태)가 없어도 min_idle_s·cooldown이 지나면 다시 본다 (노드 시계)
            self.create_timer(self._dispatcher.config.charge.plan_period_s, self._assign)
        self.get_logger().info(
            f'Fleet 서버 시작: epoch={self._epoch}, algorithm={self._dispatcher.config.algorithm}, '
            f'resend={self._dispatcher.config.resend_interval_s}s x {self._dispatcher.config.max_resends}, '
            f'aging_rate={self._dispatcher.config.aging_rate}/s, zones={self._zones.zone_ids}')
        if charging or energy_check:
            # 창고 스테이션·원점이 식당에 잘못 들어가지 않았는지 시작 로그로 확인한다 (명세 D.3)
            self.get_logger().info(
                f'스테이션 파일 {stations_file or "(없음)"}, map 원점(world 기준) {origin}, '
                f'충전기 {[(n, round(p[0], 2), round(p[1], 2)) for n, p in chargers.items()]}')
        if charging:
            c = self._dispatcher.config.charge
            self.get_logger().info(
                f'자동 충전 [{c.policy}]: {c.low_percent:g} % 밑이면 충전, 최소 운영 {c.min_in_service}대, '
                f'충전기 {list(chargers)}, 충전 뒤 대기 위치 {list(waits)}')
            if c.policy == 'opportunity':
                self.get_logger().info(
                    f'수시 충전: 유휴 {c.min_idle_s:g} s 뒤 {c.opportunity_start_percent:g} % 밑이면 '
                    f'{self._dispatcher.config.energy.charge_target_percent:g} %까지, 필요 대수 = max(최소 '
                    f'{c.min_in_service}, 진행+대기, ceil(λ·T̄/{c.target_utilization:g}) + 예비 {c.reserve_robots}) '
                    f'(λ 창 {c.demand_window_s:g} s, T̄ 기본 {c.service_time_default_s:g} s), 순이득 ≥ '
                    f'{c.min_net_gain_percent:g} %p, 최소 충전 {c.min_charge_s:g} s, cooldown {c.cooldown_s:g} s'
                    + (f', 바쁠 때 필수 충전은 {c.busy_target_percent:g} %에서 업무로' if c.busy_target_percent else '')
                    + ('' if energy_check else ' [경고: energy.enabled=false - 회수·순이득 판단이 보수적이지 않다]'))
            if c.peaks:
                self.get_logger().info(
                    f'피크 대비: 피크 {list(c.peaks)} s, {c.pre_peak_s:g} s 전부터 {c.pre_peak_percent:g} % 밑 미리 충전, '
                    f'피크 중 동시 충전 ≤ {c.peak_max_charging or "제한 없음"}, {c.peak_target_percent:g} %까지만')
        if energy_check:
            e = self._dispatcher.config.energy
            self.get_logger().info(
                f'에너지 예측 배정: 작업 + 가장 가까운 충전기까지 {e.per_m:.3f} %/m × 경로 {e.path_factor:g}배 '
                f'+ 여유 {e.reserve_percent:g} %'
                + (' + 충전 차례 대기 정지 소모' if charging else '')
                + f', 배터리 가중치 {self._dispatcher.config.battery_weight:g}')
        if interrupt:
            d = self._dispatcher.config
            self.get_logger().info(
                f'배터리 부족 인터럽트: 단계 {list(d.interruptible_phases)}에서 남은 경로 + 충전기까지 '
                f'(여유 {d.interrupt_reserve_percent:g} %) 모자라면 작업을 되돌리고 바로 충전')

    # ---- 구독 ----

    def _on_task(self, msg: Task):
        if not msg.task_id:
            msg.task_id = f'task_{uuid.uuid4().hex[:12]}'
        # aging은 받은 시각(서버 시계, _now_sec)으로 잰다 - msg.created_time은 보낸 쪽(대시보드 등) 시계라 다를 수 있다
        if not self._dispatcher.add_task(task_info(msg), msg, received_at=self._now_sec()):
            self.get_logger().warn(f'이미 받은 작업이라 무시: {msg.task_id}')
            return
        self._assign()

    def _watch_stop_reason(self, robot_id: str) -> None:
        """처음 보는 로봇이면 그 로봇의 정지 이유를 구독한다 (구독은 DDS 참가자를 늘리지 않는다)."""
        if not robot_id or robot_id in self._stop_reason_subs:
            return
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._stop_reason_subs[robot_id] = self.create_subscription(
            StopReason, f'/{robot_id}/stop_reason', lambda m, rid=robot_id: self._on_stop_reason(rid, m), qos)

    def _on_stop_reason(self, robot_id: str, msg: StopReason) -> None:
        now = self._now_sec()
        old = self._stop_reasons.get(robot_id)
        # 같은 대기가 이어지면 시작 시각을 그대로 둔다 (WAIT_GUEST → WAIT_ZONE처럼 바뀌어도 대기는 이어진 것으로 본다)
        waiting = is_wait_reason(msg.reason)
        since = old[2] if old is not None and waiting and is_wait_reason(old[0]) else now
        self._stop_reasons[robot_id] = (msg.reason, now, since)

    def _stop_waiting(self, robot_id: str, now: float) -> bool:
        entry = self._stop_reasons.get(robot_id)
        return entry is not None and stop_wait_counts(
            entry[0], now - entry[1], now - entry[2], self._stop_reason_stale_s, self._stop_reason_wait_cap_s)

    def _on_robot_state(self, msg: RobotState):
        info = RobotInfo(
            robot_id=msg.robot_id,
            xy=(msg.pose.position.x, msg.pose.position.y),
            battery_percent=msg.battery_percent,
            mode=msg.mode,
        )
        self._watch_stop_reason(msg.robot_id)
        if self._stop_waiting(msg.robot_id, self._now_sec()):
            self._dispatcher.stop_waiting.add(msg.robot_id)
        else:
            self._dispatcher.stop_waiting.discard(msg.robot_id)
        # 구역 허가 대기열에 선 로봇은 멈춰 있는 게 정상이다 (안 움직이는 로봇 판정 stall_s에서 뺀다)
        if any(msg.robot_id in self._zones.queue(z) for z in self._zones.zone_ids):
            self._dispatcher.zone_waiting.add(msg.robot_id)
        else:
            self._dispatcher.zone_waiting.discard(msg.robot_id)
        self._dispatcher.update_robot(info, msg.current_task_id, self._now_sec())
        # 한 방향 구역: 들어가기 전까지 입구를 위치로 다시 본다 (amr_fleet_core traffic/zones.py observe)
        self._publish_grants(self._zones.observe(msg.robot_id, *info.xy, self._now_sec()))
        if self._standoff is not None:
            busy = msg.mode == RobotState.MODE_BUSY
            # 묶음에 넣는 로봇: 대기 중이거나 이동 단계(move_*)인 로봇. 도킹·적재·충전 중, 오류·E-Stop은 멈춰 있는 게
            # 정상이다 (비킬 쪽 장애물로는 본다). 구역 대기열에 선 로봇은 자기가 기다리는 점유 로봇과만 묶는다:
            # 그 점유 로봇이 나올 길을 막고 서 있으면 허가 기다림과 몸 막힘이 원을 이룬다 (standoff.py 모듈 설명)
            moving = not busy or self._phase.get(msg.robot_id, '').startswith('move_')
            waiting_for = tuple(sorted({h for z in self._zones.zone_ids if msg.robot_id in self._zones.queue(z)
                                        for h in self._zones.holders(z)}))
            queued = any(msg.robot_id in self._zones.queue(z) for z in self._zones.zone_ids)
            self._standoff.update(
                msg.robot_id, self._now_sec(), msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation),
                busy=busy,
                # 대기열에 섰는데 기다릴 점유 로봇이 없으면(방향이 바뀌기를 기다림) 예전처럼 뺀다
                active=msg.mode in (RobotState.MODE_IDLE, RobotState.MODE_BUSY) and moving
                and (not queued or bool(waiting_for)),
                waiting_for=waiting_for,
                # 멈춤은 이 목표(작업·단계)를 받은 때부터 잰다: 대기 자리에서 막 일을 받은 로봇은 막힌 게 아니다 (12/3)
                goal=(msg.current_task_id, self._phase.get(msg.robot_id, '')))
        self._assign()

    def _on_ack(self, msg: TaskAssignmentAck):
        accepted = msg.result == TaskAssignmentAck.RESULT_ACCEPTED
        if self._dispatcher.on_ack(msg.robot_id, msg.assignment_id, accepted, msg.error.code,
                                   self._now_sec()) and not accepted:
            self.get_logger().warn(
                f'{msg.robot_id}가 할당 {msg.assignment_id}를 거부: '
                f'code={msg.error.code} {msg.error.message}')
            self._assign()

    def _on_status(self, msg: TaskStatus):
        if msg.state == TaskStatus.STATE_IN_PROGRESS:
            if self._phase.get(msg.robot_id) != msg.phase:
                self._phase_at[msg.robot_id] = self._now_sec()
            self._phase[msg.robot_id] = msg.phase
        else:
            self._phase.pop(msg.robot_id, None)
            self._phase_at.pop(msg.robot_id, None)
        task = self._dispatcher.tasks.get(msg.task_id)
        before = task.assignee if task is not None else ''
        # 수락 시각. 비어 있으면 보고 시각으로 본다 (TaskStatus.msg)
        start = stamp_to_sec(msg.start_time) or stamp_to_sec(msg.header.stamp)
        interrupting = msg.task_id in self._dispatcher.interrupting()
        if not self._dispatcher.on_status(msg.task_id, msg.robot_id, msg.state, msg.error.code,
                                          start, self._now_sec(), phase=msg.phase):
            return
        if (msg.state == TaskStatus.STATE_IN_PROGRESS and msg.error.code == ErrorInfo.TASK_TIMEOUT
                and msg.phase in ('loading', 'unloading')):
            # 로봇이 사람 신호(싣기·내리기 끝)를 오래 못 받음 (amr_bt handoff_confirm): 직원 호출 한 번, 로봇은 계속 기다린다
            self.get_logger().warn(f'{msg.robot_id} {msg.task_id} {msg.phase}: 사람 신호 없음 ({msg.error.message})')
            if self._exceptions is not None:
                self._run_exceptions(self._exceptions.on_handoff_timeout(
                    self._now_sec(), self._snapshot(msg.robot_id), msg.task_id, msg.phase,
                    self._now_sec() - self._phase_at.get(msg.robot_id, self._now_sec())))
            return
        if interrupting and msg.state == TaskStatus.STATE_FAILED and msg.error.code == ErrorInfo.ASSIGN_CANCELED:
            self.get_logger().warn(
                f'{msg.robot_id}가 {msg.task_id} 인터럽트 취소 완료: 작업은 다시 할당, 로봇은 바로 충전 '
                f'(이 작업 {task.interrupts}번째, 전체 {self._dispatcher.interrupt_count}건)')
            self._assign()
            return
        handed_over = bool(task.assignee) and task.assignee != before
        if handed_over:
            # 먼저 수락한 쪽이 주인 (architecture.md 5-2절)
            self.get_logger().warn(
                f'{msg.task_id}: {task.assignee}가 먼저 맡아 장부를 넘김 (원래 {before or "없음"})')
        elif (msg.state == TaskStatus.STATE_FAILED and self._exceptions is not None
              and msg.error.code not in (ErrorInfo.ASSIGN_CANCELED, ErrorInfo.ASSIGN_TASK_TAKEN)
              and not task.for_robot):
            # 모든 실패는 예외 관리 한 곳으로 (dispatcher._fail_to_manager가 장부를 이미 바꿨다)
            self.get_logger().warn(
                f'{msg.robot_id}가 {msg.task_id} 실패 보고 (code={msg.error.code} {msg.error.message}) → 예외 관리')
            self._run_exceptions(self._exceptions.on_failure(
                self._now_sec(), self._snapshot(msg.robot_id), msg.task_id, loaded=task.held,
                retry=msg.error.code not in NO_RETRY_CODES))
        elif msg.state == TaskStatus.STATE_FAILED:
            if task.state == TaskStatus.STATE_PENDING:
                self.get_logger().warn(
                    f'{msg.robot_id}가 {msg.task_id} 실패 보고 (code={msg.error.code} {msg.error.message}), '
                    f'다시 할당 ({task.failures}/{self._dispatcher.config.failed_retries})')
            elif msg.error.code == ErrorInfo.ASSIGN_CANCELED:
                self.get_logger().info(f'{msg.robot_id}가 {msg.task_id} 취소 완료 보고, 다시 할당하지 않음')
            else:
                self.get_logger().warn(f'{msg.task_id} 실패로 남김 (재할당 {task.failures}회 뒤)')
        if self._exceptions is not None and (msg.state == TaskStatus.STATE_COMPLETED
                                             or task.state == TaskStatus.STATE_FAILED):
            self._exceptions.task_done(msg.task_id)         # 작업이 끝났다: 작업 장부(막힌 시간·호출)를 지운다
        if handed_over or msg.state in (TaskStatus.STATE_COMPLETED, TaskStatus.STATE_FAILED):
            self._assign()

    def _on_congestion(self, msg: ZoneCongestionArray):
        self._dispatcher.set_congestion([(tuple(z.area), z.value) for z in msg.zones], self._now_sec())

    def _on_robot_mode(self, msg: RobotFleetMode):
        decentral = msg.mode == FleetHeartbeat.MODE_DECENTRALIZED
        robot = self._dispatcher.robots.get(msg.robot_id)
        if robot is None or robot.decentral == decentral:
            return
        released = self._dispatcher.set_robot_mode(msg.robot_id, decentral)
        self.get_logger().warn(
            f'{msg.robot_id} {"분산" if decentral else "중앙"} 모드 (전환 {msg.transitions}회). '
            f'{"맡기지 않음" if decentral else "다시 맡김"}' + (f', 확인 전 명령 거둠: {released}' if released else ''))
        self._assign()

    def _on_zone_request(self, msg: ZoneRequest):
        # lease_expiry는 로봇이 자기 노드 시계와 비교하므로 서버도 노드 시계(use_sim_time이면 시뮬레이션 시간)로 잰다
        now = self._now_sec()
        if msg.type == ZoneRequest.TYPE_RELEASE:
            self._publish_grants(self._zones.release(msg.robot_id, msg.zone_id, now))
        else:
            # ZoneRequest에는 우선순위가 없어 그 로봇이 맡은 작업의 priority를 쓴다 (교차로 우선순위)
            priority = self._dispatcher.robot_priority(msg.robot_id)
            # 위치도 ZoneRequest에 없어 마지막 RobotState를 쓴다 (한 방향 구역의 입구)
            robot = self._dispatcher.robots.get(msg.robot_id)
            pose = robot.info.xy if robot is not None else None
            self._publish_grants(self._zones.request(msg.robot_id, msg.zone_id, msg.request_id, now, priority, pose))

    # ---- 발행 ----

    def _expire_zones(self):
        now = self._now_sec()
        self._publish_grants(self._zones.expire(now))
        revoked = self._zones.resolve_deadlocks(now)
        for d in revoked:
            self.get_logger().warn(
                f'교착 해소: {d.robot_id}의 {d.zone_id} 허가 회수, {d.holder_robot_id}에게 양보')
        self._publish_grants(revoked)

    def _check_standoffs(self):
        for order in self._standoff.check(self._now_sec(), self._dispatcher.robot_priority):
            msg = ZoneGrant()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.robot_id = order.robot_id
            msg.zone_id = STANDOFF_ZONE_BACK if order.direction == BACK else STANDOFF_ZONE_FORWARD
            msg.grant = ZoneGrant.GRANT_REVOKED
            msg.reason = ZoneGrant.REASON_DEADLOCK_RESOLUTION
            msg.holder_robot_id = order.yield_to
            self._grant_pub.publish(msg)
            self.get_logger().warn(
                f'대치 해소: {list(order.group)}가 멈춰 있음 → {order.robot_id}가 '
                f'{"뒤로" if order.direction == BACK else "앞으로"} 비켜 {order.yield_to}에게 양보 '
                f'(고른 까닭 {STANDOFF_REASON.get(order.reason, order.reason)})')

    def _snapshot(self, robot_id: str) -> RobotSnapshot:
        """예외 관리에 넣을 로봇 한 대의 모습 (장부·정지 이유·구역 대기열)."""
        robot = self._dispatcher.robots[robot_id]
        task: TaskEntry | None = self._dispatcher.tasks.get(robot.task_id) if robot.task_id else None
        held = task is None and self._dispatcher.held_task(robot_id, waiting=True)
        if held:
            task = held
        entry = self._stop_reasons.get(robot_id)
        now = self._now_sec()
        reason = entry[0] if entry is not None and now - entry[1] <= self._stop_reason_stale_s else ''
        return RobotSnapshot(
            robot_id=robot_id, xy=robot.info.xy,
            task_id=task.info.task_id if task is not None else '',
            moving_phase=task is not None and not held and task.phase in STALL_PHASES,
            loaded=task is not None and (task.loaded or task.phase not in self._dispatcher.config.interruptible_phases),
            server_task=task is not None and bool(task.for_robot),
            held=bool(held),
            battery_percent=robot.info.battery_percent,
            stop_reason=reason,
            zone_waiting=robot_id in self._dispatcher.zone_waiting,
            fault=robot.info.mode == MODE_ERROR)

    def _call_lost_cargo(self):
        """잃은 짐(묶어 둔 로봇이 끝내 안 돌아옴·고장에서 못 돌아옴·프로그램이 되풀이해 죽음): 직원을 불러 그 음식·그릇을
        치우게 한다. 배송은 이미 큐로(새로 조리), 빈 그릇 회수는 닫혔다 (dispatcher._give_up_cargo)."""
        # 목록을 한 번에 꺼내므로 항목마다 감싼다: 한 항목의 예외로 남은 잃은 짐의 직원 호출이 사라지지 않게 (12/5 새 눈 검토 7번)
        for task_id, robot_id, reason in self._dispatcher.take_lost_cargo(self._now_sec()):
            self._guard(self._call_one_lost_cargo)(task_id, robot_id, reason)

    def _call_one_lost_cargo(self, task_id: str, robot_id: str, reason: str):
        self.get_logger().error(f'{robot_id}의 짐 실은 {task_id}를 잃음({reason}): 직원 호출, 배송이면 다른 로봇이 새로 만든 음식을 나른다')
        if self._exceptions is not None and robot_id in self._dispatcher.robots:
            self._run_exceptions(self._exceptions.on_lost_cargo(
                self._now_sec(), self._snapshot(robot_id), task_id, reason))

    def _on_staff_ack(self, msg: String):
        robot_id = msg.data.strip()
        if robot_id in self._dispatcher.tasks:
            # 작업 번호로 온 직원 확인: 막은 것을 치웠다 → 간격을 둔 주문을 바로 맡긴다
            if self._dispatcher.clear_backoff(robot_id):
                self.get_logger().info(f'직원 확인: {robot_id} 간격 풀고 다시 배정')
                self._assign()
            return
        if robot_id not in self._dispatcher.robots:
            self.get_logger().warn(f'직원 확인: 모르는 로봇 "{robot_id}"')
            return
        cleared = self._dispatcher.clear_backoff_of_robot(robot_id)
        if cleared:
            self.get_logger().info(f'직원 확인: {robot_id}가 실패한 주문 {cleared}의 간격을 풀고 다시 배정')
        if self._dispatcher.clear_cargo_of_robot(robot_id):
            self.get_logger().info(f'직원 확인: {robot_id}의 잃은 짐을 치움 → 다시 일반 작업')
            cleared = cleared or [robot_id]
        if cleared:
            self._assign()
        self._adopt_hold(robot_id)
        self._release_handoff(robot_id)
        self._run_exceptions(self._exceptions.staff_ack(self._now_sec(), self._snapshot(robot_id)))

    def _release_handoff(self, robot_id: str):
        """싣기·내리기에서 사람 신호를 못 받아 직원을 부른 로봇을 직원이 확인했다: 직원이 끝낸 것으로 신호를 낸다.
        월드 직원이 없는 매장·퇴식구에서도 로봇이 영영 서 있지 않게 (부르지 않은 단계는 건드리지 않는다)."""
        task_id = self._dispatcher.robots[robot_id].task_id
        phase = self._phase.get(robot_id, '')
        if not task_id or phase not in ('loading', 'unloading') or not self._exceptions.handoff_called(task_id, phase):
            return
        task = self._dispatcher.tasks.get(task_id)
        payload = getattr(task, 'payload', None)
        station = getattr(payload, 'pickup_station_id' if phase == 'loading' else 'dropoff_station_id', '') or ''
        self._handoff_pub.publish(String(data=json.dumps(
            {'robot_id': robot_id, 'task_id': task_id, 'phase': phase, 'by': 'staff', 'station': station})))
        self.get_logger().info(f'직원 확인: {robot_id} {task_id} {phase}를 직원이 끝냄 → /fleet/handoff_done')

    def _check_exceptions(self):
        now = self._now_sec()
        alive = [rid for rid, r in self._dispatcher.robots.items()
                 if now - r.last_seen <= self._dispatcher.config.robot_timeout_s]
        # 로봇 하나씩 감싼다: 한 로봇의 상태 조합이 매번 예외를 내도 나머지 로봇의 직원 호출·붙잡기 풀기는 돈다 (12/5 새 눈 검토 7번,
        # update()는 로봇마다 따로 판단하므로 하나씩 불러도 결과가 같다)
        for rid in alive:
            self._guard(self._check_exceptions_of)(now, rid)

    def _check_exceptions_of(self, now: float, rid: str):
        self._adopt_hold(rid)
        self._run_exceptions(self._exceptions.update(now, [self._snapshot(rid)]))

    def _adopt_hold(self, robot_id: str):
        """장부만 붙잡고 예외 관리에 기록이 없는 실은 작업(실패 보고 없이 넘겨받은 작업 등)을 맞춘다: 간격을 두고 다시 낸다."""
        held = self._dispatcher.held_task(robot_id)
        if held is not None and not self._exceptions.has_hold(robot_id):
            self._run_exceptions(self._exceptions.on_failure(
                self._now_sec(), self._snapshot(robot_id), held.info.task_id, loaded=True))

    def _run_exceptions(self, actions: list[Action]):
        """예외 관리 행동 실행: 넘기기(취소 → 큐), 직원 호출(KPI), 붙잡은 작업 풀기. 모두 /fleet/events에 남긴다."""
        for a in actions:
            self._events_pub.publish(String(data=a.to_json()))
            line = (f'예외 관리 [{a.event}/{a.action}] {a.robot_id} {a.task_id} 이유={a.reason or "-"} '
                    f'{a.detail} (에피소드 {a.numbers["elapsed_s"]:.0f} s, {a.numbers["moved_m"]:.2f} m)')
            if a.event == STAFF_CALL and a.action == CALL:
                self.get_logger().error(f'{line} - 직원 호출 {self._exceptions.staff_calls}건째')
            elif a.action in (REQUEUE, HOLD):
                self.get_logger().warn(line)
            else:
                self.get_logger().info(line)
            if a.event == 'decide' and a.action == REQUEUE:
                command = self._dispatcher.request_requeue(a.robot_id, self._now_sec())
                if command is not None:
                    self._send_cancel(command, requeue=True)
            elif a.action == RESEND and self._dispatcher.release_hold(a.robot_id):
                # 다시 내기 간격이 됨(retry)·직원 확인·로봇이 1 m 넘게 옮겨짐: 실은 작업을 같은 로봇에게 새 명령 번호로
                self.get_logger().info(f'{a.robot_id}: 붙잡아 둔 실은 작업을 다시 낸다 ({a.detail})')
                self._assign()

    def _publish_grants(self, decisions: list[Decision]):
        for d in decisions:
            msg = ZoneGrant()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.request_id = d.request_id
            msg.robot_id = d.robot_id
            msg.zone_id = d.zone_id
            msg.grant = d.grant
            if d.lease_expiry is not None:
                msg.lease_expiry = sec_to_stamp(d.lease_expiry)
            msg.reason = d.reason
            msg.holder_robot_id = d.holder_robot_id
            self._grant_pub.publish(msg)

    def _now_sec(self) -> float:
        """노드 시계(초). use_sim_time:=true면 시뮬레이션 시간이다.

        배정·Ack 재전송·로봇 끊김 회수·혼잡도 만료를 모두 이 시계로 잰다. 예전엔 실제 시간(time.monotonic)이라,
        카메라를 켜 RTF 0.08로 느려진 시연 녹화에서 시뮬레이션 시간 2 Hz RobotState가 실제 6 s마다 와
        5 s 끊김 회수가 계속 일어났다(같은 작업이 여러 로봇에 배정, 혼잡도 3 s 만료로 직선 거리 배정, 11/6).
        use_sim_time:=false(가짜 로봇)면 지금처럼 실제 시간이다.
        """
        return self.get_clock().now().nanoseconds * 1e-9

    def _plan_charging(self):
        now = self._now_sec()
        for order in self._dispatcher.plan_charging(now, now - self._t0):
            self._attach(order)
        waiting = self._dispatcher.charge_waiting
        if waiting != self._charge_waiting:
            self._charge_waiting = waiting
            if waiting:
                self.get_logger().info(
                    f'충전 차례 기다림: {waiting} (충전 중 {sorted(self._dispatcher.charging_robots())})')
        for command in self._dispatcher.stop_charging(now):
            self._send_cancel(command)
        for command in self._dispatcher.interrupt_low_battery(now):
            self._send_cancel(command, interrupt=True)
        for command in self._dispatcher.stalled_cancels(now):
            self._send_cancel(command, stalled=True)
        loaded = self._dispatcher.stalled_loaded()
        for robot_id in sorted(set(loaded) - self._stalled_loaded):
            x, y = loaded[robot_id]
            self.get_logger().error(
                f'{robot_id}: 짐을 실은 채 {self._dispatcher.config.stall_s:.0f} s 넘게 안 움직인다 ({x:.2f}, {y:.2f}). '
                '실은 작업은 취소하지 않는다')
        self._stalled_loaded = set(loaded)

    def _attach(self, order: ChargeTask):
        """서버가 만든 충전·복귀 작업에 Task 메시지를 붙인다. 수시 충전의 충전 예약은 ChargeEvent로 따로 남긴다."""
        self._dispatcher.tasks[order.task_id].payload = self._charge_task(order)
        if order.task_type != TYPE_CHARGE or not self._dispatcher.opportunity:
            kind = '충전' if order.task_type == TYPE_CHARGE else '대기 위치 복귀'
            self.get_logger().info(f'{kind}: {order.robot_id} → {order.station} ({order.task_id})')

    def _send_cancel(self, command: Outgoing, interrupt: bool = False, recall: bool = False,
                     stalled: bool = False, requeue: bool = False):
        """작업 취소 (TaskAssignment ACTION_CANCEL, 재전송은 같은 번호).

        피크 중 충전 목표에 닿은 충전 작업(legacy), 수시 충전의 회수, 배터리 부족 인터럽트(3단계)로 놓게 할
        픽업 전 배송 작업, 또는 큐의 작업을 맡기려고 끊는 대기 위치 복귀(recall). 로봇은 FAILED + ASSIGN_CANCELED를 보고한다.
        """
        msg = TaskAssignment()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.assignment_id = command.assignment_id
        msg.robot_id = command.robot_id
        msg.action = TaskAssignment.ACTION_CANCEL
        msg.task = self._dispatcher.tasks[command.task_id].payload
        if command.first and interrupt:
            robot = self._dispatcher.robots[command.robot_id]
            need = self._dispatcher.interrupt_need(command.task_id)
            self.get_logger().warn(
                f'배터리 부족 인터럽트: {command.robot_id} {robot.info.battery_percent:.1f} % < 필요 '
                f'{need:.1f} %, 픽업 전 {command.task_id} 취소')
        elif command.first and requeue:
            self.get_logger().warn(
                f'예외 관리 넘기기: {command.robot_id}의 픽업 전 {command.task_id} 취소 → 큐로 되돌리고 대기 자리로 보낸다')
        elif command.first and stalled:
            self.get_logger().warn(
                f'안 움직이는 로봇: {command.robot_id}가 {self._dispatcher.config.stall_s:.0f} s 넘게 '
                f'{self._dispatcher.config.stuck_release_m:g} m 안에 있다. 픽업 전 {command.task_id}를 취소해 큐로 되돌리고 '
                '대기 위치로 보내 본다')
        elif command.first and recall:
            self.get_logger().info(f'복귀 중 호출: {command.robot_id} 복귀 취소 ({command.task_id}), 큐의 작업을 맡긴다')
        elif command.first and not self._dispatcher.opportunity:
            self.get_logger().info(f'피크 중 짧은 충전: {command.robot_id} 충전 끝냄 ({command.task_id})')
        self._assignment_pub.publish(msg)

    def _log_charge_events(self):
        """수시 충전 결정 로그 (명세 D.4). 같은 경고는 로봇마다 30 s에 한 번, 수요 요약은 바뀔 때만."""
        now = self._now_sec()
        events, self._dispatcher.charge_events = self._dispatcher.charge_events, []
        for e in events:
            if e.kind in ('unreachable', 'shortage'):
                key = (e.kind, e.robot_id)
                if now - self._event_logged.get(key, -math.inf) < 30.0:
                    continue
                self._event_logged[key] = now
            line = format_charge_event(e)
            if e.kind in ('cancel_timeout', 'unreachable', 'shortage', 'cancel_inferred', 'adopted'):
                self.get_logger().warn(line)
            else:
                self.get_logger().info(line)
        d = self._dispatcher.last_demand
        if d is None:
            return
        key = (d.operable, d.busy, d.queued, d.servable, d.required, d.opportunity, d.required_charging, d.recalling)
        if key != self._demand_logged:
            self._demand_logged = key
            self.get_logger().info(
                f'수요: 운영 가능 {d.operable}대 (일하는 중 {d.busy}, 대기 작업 {d.queued} 중 맡을 수 있는 {d.servable}), '
                f'λ {d.rate * 60:.2f}건/분, '
                f'T̄ {d.mean_service_s:.0f} s → 필요 {d.required}대 / 충전 중 기회 {d.opportunity}·필수 '
                f'{d.required_charging}, 회수 중 {d.recalling}, 출차 중 {sorted(self._dispatcher.exiting)}')

    def _charge_task(self, order: ChargeTask) -> Task:
        x, y, yaw = self._station_poses[order.station]
        msg = Task()
        msg.task_id = order.task_id
        msg.task_type = order.task_type
        msg.item_type = Task.ITEM_NONE
        msg.dropoff_station_id = order.station
        msg.dropoff_pose.position.x, msg.dropoff_pose.position.y = x, y
        msg.dropoff_pose.orientation.z, msg.dropoff_pose.orientation.w = yaw_to_quaternion(yaw)
        msg.priority = self._dispatcher.tasks[order.task_id].info.priority
        msg.created_time = self.get_clock().now().to_msg()
        return msg

    def _assign(self):
        self._plan_charging()
        # aging의 대기 시간도 같은 노드 시계로 잰다 (#322 리뷰, _now_sec 주석)
        now = self._now_sec()
        commands, rows = self._dispatcher.assign(now, aging_now=now)
        if rows and self._log is not None:
            self._log.write(stamp_to_sec(self.get_clock().now().to_msg()), rows)
        if self._dispatcher.route_events:
            # route_time 경고 (경로 없음·직선 시간 대체). 간격은 dispatcher가 둔다
            events, self._dispatcher.route_events = self._dispatcher.route_events, []
            for e in events:
                self.get_logger().warn(format_route_event(e))
        if self._dispatcher.opportunity:
            # 수시 충전: 일반 업무를 맡긴 뒤 수요를 보고 회수·기회 충전을 정한다 (dispatcher 순서 주석)
            for order in self._dispatcher.plan_opportunity(now):
                self._attach(order)
            commands += self._dispatcher.dispatch_directed(now)
        self._send(commands)
        if self._dispatcher.opportunity:
            for command in self._dispatcher.charge_cancels(now):
                self._send_cancel(command)
            self._log_charge_events()
        for command in self._dispatcher.recall_returns(now):
            self._send_cancel(command, recall=True)
        stuck = self._dispatcher.stuck_robots()
        for robot_id in sorted(set(stuck) - self._stuck):
            x, y = stuck[robot_id]
            self.get_logger().error(
                f'{robot_id}: 대기 위치 복귀가 실패했거나 같은 자리에서 작업이 연달아 실패했다 ({x:.2f}, {y:.2f}). '
                '갇힌 것으로 보고 움직일 때까지 작업을 주지 않는다')
        proving = self._dispatcher.proving_robots()
        for robot_id in sorted(self._stuck - set(stuck)):
            if robot_id in proving:
                self.get_logger().warn(f'{robot_id}: 격리한 지 오래됐다. 대기 위치 복귀로 움직일 수 있는지 다시 본다')
            else:
                self.get_logger().warn(f'{robot_id}: 다시 움직였다. 작업 배정 후보로 되돌린다')
        self._stuck = set(stuck)

    def _resend(self):
        now = self._now_sec()
        reclaimed = self._dispatcher.reclaim_lost(now)
        for task_id, robot_id in reclaimed:
            self.get_logger().warn(
                f'{robot_id}의 RobotState가 {self._dispatcher.config.reclaim_timeout_s:g}초 끊김, '
                f'작업 회수해 다시 할당: {task_id}')
        orphans = self._dispatcher.reclaim_orphans(now)
        for task_id, robot_id in orphans:
            self.get_logger().warn(
                f'{robot_id}가 {self._dispatcher.config.orphan_timeout_s:g}초 동안 작업 없음을 보고 (로봇 프로그램 재시작?), '
                f'작업 회수해 다시 할당: {task_id}')
        self._call_lost_cargo()
        if self._dispatcher.backoff_due(now):
            self.get_logger().info('간격을 둔 주문을 다시 맡길 수 있다 → 배정')
            self._assign()
        commands, given_up = self._dispatcher.due_resends(now)
        for task_id in given_up:
            self.get_logger().warn(f'Ack 재전송 한도 초과, 작업을 큐로 되돌림: {task_id}')
        self._send(commands)
        pending = self._dispatcher.pending_ids()
        for assignment_id in list(self._sent):
            if assignment_id not in pending:
                del self._sent[assignment_id]
        if given_up or reclaimed or orphans:
            # 주인 잃은 작업도 바로 다시 맡긴다 (짐 실은 것은 같은 로봇에게 '이미 실음'으로)
            self._assign()

    def _send(self, commands: list[Outgoing]):
        for command in commands:
            msg = self._sent.get(command.assignment_id)
            if msg is None:
                msg = TaskAssignment()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.assignment_id = command.assignment_id
                msg.robot_id = command.robot_id
                msg.action = TaskAssignment.ACTION_ASSIGN
                msg.task = self._dispatcher.tasks[command.task_id].payload
                # 서버 장부상 이 로봇이 이미 실은 배송 (BT 재시작 뒤 다시 내기): 로봇이 픽업을 건너뛴다
                msg.loaded = self._dispatcher.assignment_loaded(command.task_id, command.robot_id)
                self._sent[command.assignment_id] = msg
                self.get_logger().info(
                    f'할당 {command.assignment_id}: {command.task_id} → {command.robot_id}')
            self._assignment_pub.publish(msg)

    def _publish_heartbeat(self):
        msg = FleetHeartbeat()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.server_id = self._server_id
        msg.epoch = self._epoch
        msg.seq = self._heartbeat_seq
        msg.mode = FleetHeartbeat.MODE_CENTRALIZED
        self._heartbeat_seq += 1
        self._heartbeat_pub.publish(msg)

    def _publish_table(self):
        msg = FleetTaskTable()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.server_id = self._server_id
        msg.epoch = self._epoch
        msg.seq = self._table_seq
        self._table_seq += 1
        msg.records = [
            TaskRecord(task=t.payload, assignee_id=t.assignee, assignment_id=t.assignment_id, state=t.state)
            for t in self._dispatcher.table_tasks(time.monotonic(), self._table_finished_keep_s)
        ]
        self._table_pub.publish(msg)

    # 모든 타이머·구독 콜백을 감싼다: 콜백 하나의 예외로 관제가 죽어 남은 판 내내 배정 0이 되지 않게 (callback_guard 설명).
    # Node.__init__ 안(시뮬 시계 /clock 구독)에서도 불리므로 장부는 처음 쓸 때 만든다
    def create_timer(self, timer_period_sec, callback, *args, **kwargs):
        return super().create_timer(timer_period_sec, self._guard(callback), *args, **kwargs)

    def create_subscription(self, msg_type, topic, callback, *args, **kwargs):
        return super().create_subscription(msg_type, topic, self._guard(callback), *args, **kwargs)

    def _guard(self, callback):
        counts = self.__dict__.setdefault('_callback_errors', {})
        return guarded(callback, lambda text: self.get_logger().error(text), counts)

    def destroy_node(self):
        if self._log is not None:
            self._log.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FleetManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl+C나 launch 종료(SIGINT)는 정상 종료로 본다
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
