"""테이블 키오스크 노드: 테이블 화면(dashboard/kiosk.html, rosbridge)의 요청을 관제 작업으로 내고 테이블별 진행을 방송한다.

식당 전체에 노드 하나다 (로봇별 프로세스를 늘리지 않는다, DDS 참가자 한계). 요청·상태는 JSON 문자열이다 - 화면이 rosbridge로
바로 주고받고, 요청 꼴이 바뀌어도 amr_msgs를 다시 빌드하지 않게 한다.

    받음  /kiosk/requests  std_msgs/String  {"request_id", "table": "t05", "kind": "order"|"collect"|"staff"|"handoff",
                                              "stalls": ["stall_1"], "task_id": "..." (handoff)}
          /kiosk/staff_ack std_msgs/String  {"table": "t05"}  직원 화면이 호출을 끈다
          /fleet/task_table, /fleet/task_status
    냄    /fleet/task_requests amr_msgs/Task  (kiosk_<테이블>_<주문>_<매장|collect>)
          /kiosk/status   std_msgs/String  kiosk.Kiosk.snapshot() - 1 s마다, 요청을 받으면 바로
          /fleet/handoff_done std_msgs/String  손님이 '받았어요'·'보내기'를 누름 (by guest, 계약_주고받기.md)

조리(cook_s): 주문을 받고 cook_s 뒤에 배달 작업을 낸다 (파라미터 cook_s가 0 이상이면 kiosk 파일 값을 덮는다).

관제 서버(fleet_manager)가 /fleet/task_requests를 구독하기 전에 낸 작업은 사라지므로(작업 생성기와 같다) 그때 온 주문은
server_unavailable로 돌려주고 손님 화면이 "잠시 뒤 다시"를 보인다.
"""

from __future__ import annotations

import dataclasses
import json

import rclpy
import yaml
from amr_msgs.msg import FleetTaskTable, Task, TaskStatus
from builtin_interfaces.msg import Time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .fleet_manager_node import resolve_config_path
from .kiosk import Kiosk, load_config
from .task_gen import count_ready, load_stations, world_to_map, yaw_to_quaternion


class TableKiosk(Node):

    def __init__(self):
        super().__init__('table_kiosk')
        try:
            from ament_index_python.packages import get_package_share_directory
            config_dir = get_package_share_directory('amr_fleet_manager') + '/config'
        except Exception:   # noqa: BLE001 - 설치 안 된 채 시험할 때
            config_dir = ''
        stations_file = resolve_config_path(
            self.declare_parameter('stations_file', 'stations_restaurant.yaml').value, config_dir)
        kiosk_file = resolve_config_path(
            self.declare_parameter('kiosk_file', 'kiosk_restaurant.yaml').value, config_dir)
        self._origin = list(self.declare_parameter('map_origin_in_world', [0.0, 0.0, 0.0]).value)
        self._server_node = self.declare_parameter('server_node', 'fleet_manager').value
        status_period_s = self.declare_parameter('status_period_s', 1.0).value
        cook_s = float(self.declare_parameter('cook_s', -1.0).value)     # 음수 = kiosk 파일 값

        self._stations = load_stations(stations_file)
        with open(kiosk_file, encoding='utf-8') as f:
            config = load_config(yaml.safe_load(f) or {}, self._stations)
        if cook_s >= 0:
            config = dataclasses.replace(config, cook_s=cook_s)
        self._kiosk = Kiosk(config, self._stations)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # 화면이 늦게 붙어도 마지막 상태를 바로 받게 한다
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._task_pub = self.create_publisher(Task, '/fleet/task_requests', qos)
        self._status_pub = self.create_publisher(String, '/kiosk/status', latched)
        self._handoff_pub = self.create_publisher(String, '/fleet/handoff_done', qos)
        self.create_subscription(String, '/kiosk/requests', self._on_request, qos)
        self.create_subscription(String, '/kiosk/staff_ack', self._on_staff_ack, qos)
        self.create_subscription(FleetTaskTable, '/fleet/task_table', self._on_table, qos)
        self.create_subscription(TaskStatus, '/fleet/task_status', self._on_status, qos)
        self.create_timer(status_period_s, self._publish_status)
        self.get_logger().info(
            f'테이블 키오스크 시작: 테이블 {len(config.tables)}곳 {list(config.tables)}, '
            f'매장 {list(config.stalls.values())}, 퇴식구 {list(config.returns)}, 조리 {config.cook_s:g} s, '
            f'스테이션 {stations_file}')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _server_ready(self) -> bool:
        if self._task_pub.get_subscription_count() < 1:
            return False
        return count_ready(self.get_subscriptions_info_by_topic('/fleet/task_requests'), self._server_node) >= 1

    def _on_request(self, msg: String):
        try:
            request = json.loads(msg.data)
            if not isinstance(request, dict):
                raise ValueError('JSON 객체가 아니다')
        except ValueError as e:
            self.get_logger().warn(f'키오스크 요청을 못 읽음: {e}: {msg.data[:200]!r}')
            return
        now = self._now()
        try:
            result, tasks = self._kiosk.handle(request, now, server_ready=self._server_ready())
        except (TypeError, ValueError, KeyError) as e:
            # 손님 화면 하나가 이상한 요청을 보내도 식당 전체 키오스크가 죽지 않게 한다
            self.get_logger().error(f'키오스크 요청 처리 실패: {e!r}: {msg.data[:200]!r}')
            return
        for spec in tasks:
            self._task_pub.publish(self._to_msg(spec))
        if result.get('signal'):
            self._handoff_pub.publish(String(data=json.dumps(result['signal'])))
        text = (f'키오스크 {result.get("table")} {result.get("kind")}: {result["code"]}'
                + (f' 주문 {result["order_id"]}' if result.get('order_id') else '')
                + (f' → 작업 {[t["task_id"] for t in tasks]}' if tasks else '')
                + (f' ({result["message"]})' if result.get('message') else ''))
        # rclpy 로거는 한 줄(호출 자리)에서 수준을 바꾸면 ValueError로 죽는다 - 수준마다 다른 줄로 부른다
        if result['code'] in ('accepted', 'duplicate'):
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        self._publish_status()

    def _on_staff_ack(self, msg: String):
        try:
            table = json.loads(msg.data).get('table', '')
        except (ValueError, AttributeError):
            return
        if self._kiosk.clear_staff_call(table):
            self.get_logger().info(f'키오스크 {table} 직원 호출 끝')
            self._publish_status()

    def _on_table(self, msg: FleetTaskTable):
        self._kiosk.on_table(
            ((r.task.task_id, r.assignee_id, r.state, r.task.pickup_station_id, r.task.dropoff_station_id)
             for r in msg.records), self._now())

    def _on_status(self, msg: TaskStatus):
        self._kiosk.on_status(msg.task_id, msg.robot_id, msg.state, msg.phase, self._now())

    def _publish_status(self):
        now = self._now()
        ready = self._server_ready()
        if ready:
            for spec in self._kiosk.due_cooked(now):
                self.get_logger().info(f'키오스크 조리 끝 → 작업 {spec["task_id"]}')
                self._task_pub.publish(self._to_msg(spec))
            # 서버가 다시 떠서 장부가 비었거나 처음 Task를 잃은 작업을 같은 id로 다시 낸다 (서버는 같은 id를 무시)
            for spec in self._kiosk.due_resends(now):
                self.get_logger().warn(f'키오스크 작업 {spec["task_id"]}가 작업표에 안 보여 다시 냄')
                self._task_pub.publish(self._to_msg(spec))
        self._kiosk.forget_old(now)
        snap = self._kiosk.snapshot(now, server_ready=ready)
        self._status_pub.publish(String(data=json.dumps(snap, ensure_ascii=False)))

    def _to_msg(self, spec: dict) -> Task:
        msg = Task()
        msg.task_id = spec['task_id']
        msg.task_type = spec['task_type']
        msg.item_type = spec['item_type']
        msg.pickup_station_id = spec['pickup_station_id']
        self._fill_pose(msg.pickup_pose, spec['pickup_station_id'])
        msg.dropoff_station_id = spec['dropoff_station_id']
        self._fill_pose(msg.dropoff_pose, spec['dropoff_station_id'])
        msg.priority = spec['priority']
        sec, nanosec = divmod(int(round(spec['created'] * 1e9)), 1_000_000_000)
        msg.created_time = Time(sec=sec, nanosec=nanosec)
        return msg

    def _fill_pose(self, pose, station: str):
        x, y, yaw = world_to_map(self._stations[station], self._origin)
        pose.position.x, pose.position.y = x, y
        pose.orientation.z, pose.orientation.w = yaw_to_quaternion(yaw)


def main(args=None):
    rclpy.init(args=args)
    node = TableKiosk()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

