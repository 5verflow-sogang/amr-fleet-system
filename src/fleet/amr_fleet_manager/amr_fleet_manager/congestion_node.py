"""혼잡도 노드: 손님(동적 장애물) 정답 위치 → 구역별 혼잡도 + Nav2 costmap 마스크. 정의는 docs/api.md 4-5절.

인식 결과가 아니라 시뮬레이터 정답 위치(/dynamic_obstacles/<id>/ground_truth/odom, frame "world")를 쓴다.
시연이 인식 불안정에 흔들리지 않게 하려는 것이다 (7주차 결정). world → map은 map_origin_in_world로 옮긴다.

robots를 주면 로봇마다 keepout 마스크(/<로봇>/congestion_mask)와 필터 정보(/<로봇>/congestion_keepout_info)를 따로 낸다.
그 로봇이 지금 있는 구역(/fleet/robot_states, 계획 경로 첫 점)과 목적지 구역(계획 경로 끝 점, /<로봇>/plan)은 그 로봇
마스크에서 0이다 (amr_fleet_core.congestion.release_zones). 공용 마스크(/fleet/congestion_mask)와 속도 필터 정보는 그대로다.
"""

from __future__ import annotations

from pathlib import Path

import rclpy
import yaml
from amr_fleet_core.congestion import (CongestionTracker, Mask, ZoneValue, make_mask, release_zones,
                                       zones_from_dict)
from amr_msgs.msg import RobotState, ZoneCongestion, ZoneCongestionArray
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import Odometry, OccupancyGrid
from nav_msgs.msg import Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from .task_gen import world_to_map

# nav2_msgs/msg/CostmapFilterInfo.type
FILTER_KEEPOUT = 0
FILTER_SPEED_PERCENT = 1


def load_obstacle_ids(path: str) -> list[str]:
    """amr_gazebo dynamic_obstacles.yaml 형식에서 장애물 id 목록."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    return [str(o['id']) for o in data.get('obstacles') or []]


def to_array_msg(values: list[ZoneValue], areas: list[tuple], frame_id: str, stamp) -> ZoneCongestionArray:
    msg = ZoneCongestionArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    for v, area in zip(values, areas):
        msg.zones.append(ZoneCongestion(zone_id=v.zone_id, area=[float(a) for a in area],
                                        people_count=v.people_count, value=float(v.value)))
    return msg


def to_grid_msg(mask: Mask, frame_id: str, stamp) -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.info.map_load_time = stamp
    msg.info.resolution = float(mask.resolution)
    msg.info.width = mask.width
    msg.info.height = mask.height
    msg.info.origin.position.x = float(mask.origin[0])
    msg.info.origin.position.y = float(mask.origin[1])
    msg.info.origin.orientation.w = 1.0
    msg.data = mask.data
    return msg


class CongestionNode(Node):

    def __init__(self):
        super().__init__('congestion')
        zones_file = self.declare_parameter('zones_file', '').value
        obstacles_file = self.declare_parameter('obstacles_file', '').value
        # 비어 있지 않으면 obstacles_file 대신 이 id들을 쓴다
        obstacle_ids = list(self.declare_parameter('obstacle_ids', ['']).value)
        self._origin = list(self.declare_parameter('map_origin_in_world', [-0.0439, 1.4712, -0.00088]).value)
        rate_hz = self.declare_parameter('rate_hz', 2.0).value
        alpha = self.declare_parameter('alpha', 0.5).value
        self._frame_id = self.declare_parameter('frame_id', 'map').value
        self._resolution = self.declare_parameter('mask.resolution', 0.1).value
        self._max_value = self.declare_parameter('mask.max_value', 90).value
        # 구역 둘레 값 0 칸 [m]. 속도 필터가 마스크 밖에서 마지막 제한을 유지하므로 로봇이 구역을 벗어나며 꼭 지나게 한다
        self._padding = self.declare_parameter('mask.padding', 1.0).value
        # 이보다 오래 위치가 안 온 손님은 세지 않는다 (시뮬레이션 시간)
        self._stale_s = self.declare_parameter('stale_s', 2.0).value
        # 로봇별 keepout 마스크를 낼 로봇 이름 (비우면 공용 마스크만). 로봇 위치·계획이 이보다 오래 [s] 안 오면 풀지 않는다
        robots = [r for r in self.declare_parameter('robots', ['']).value if r]
        self._release_stale_s = self.declare_parameter('release_stale_s', 5.0).value
        speed_base = self.declare_parameter('speed_filter.base', 100.0).value
        speed_multiplier = self.declare_parameter('speed_filter.multiplier', -0.5).value

        if not zones_file:
            raise ValueError('zones_file이 필요하다 (혼잡도 구역 파일, api.md 4-5절)')
        zones = zones_from_dict(yaml.safe_load(Path(zones_file).read_text(encoding='utf-8')))
        if not zones:
            raise ValueError(f'구역이 없다: {zones_file}')
        self._areas = [z.area for z in zones]
        self._tracker = CongestionTracker(zones, alpha)
        ids = [i for i in obstacle_ids if i] or (load_obstacle_ids(obstacles_file) if obstacles_file else [])
        if not ids:
            raise ValueError('손님 id가 없다: obstacles_file 또는 obstacle_ids를 준다')

        # 손님 id → (수신 시각 [s], map 좌표)
        self._people: dict[str, tuple[float, tuple[float, float]]] = {}
        for oid in ids:
            self.create_subscription(Odometry, f'/dynamic_obstacles/{oid}/ground_truth/odom',
                                     lambda msg, oid=oid: self._on_odom(oid, msg), 10)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._congestion_pub = self.create_publisher(
            ZoneCongestionArray, '/fleet/congestion', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self._mask_pub = self.create_publisher(OccupancyGrid, '/fleet/congestion_mask', latched)
        # 마스크 하나를 keepout(돌아가기)·speed(천천히) 필터가 같이 쓴다. 어느 쪽을 켤지는 Nav2 설정에서 고른다
        self._info_pubs = []
        for topic, ftype, base, mult in (
                ('/fleet/congestion_keepout_info', FILTER_KEEPOUT, 0.0, 1.0),
                ('/fleet/congestion_speed_info', FILTER_SPEED_PERCENT, speed_base, speed_multiplier)):
            pub = self.create_publisher(CostmapFilterInfo, topic, latched)
            info = CostmapFilterInfo(type=ftype, filter_mask_topic='/fleet/congestion_mask',
                                     base=float(base), multiplier=float(mult))
            info.header.frame_id = self._frame_id
            pub.publish(info)
            self._info_pubs.append(pub)

        # 로봇 이름 → {'pose' | 'start' | 'goal': (수신 시각 [s], map 좌표)}
        self._robot_points: dict[str, dict[str, tuple[float, tuple[float, float]]]] = {r: {} for r in robots}
        self._robot_mask_pubs = {}
        if robots:
            self.create_subscription(RobotState, '/fleet/robot_states', self._on_robot_state, 50)
        for r in robots:
            self.create_subscription(PathMsg, f'/{r}/plan', lambda msg, r=r: self._on_plan(r, msg), 10)
            self._robot_mask_pubs[r] = self.create_publisher(OccupancyGrid, f'/{r}/congestion_mask', latched)
            pub = self.create_publisher(CostmapFilterInfo, f'/{r}/congestion_keepout_info', latched)
            info = CostmapFilterInfo(type=FILTER_KEEPOUT, filter_mask_topic=f'/{r}/congestion_mask',
                                     base=0.0, multiplier=1.0)
            info.header.frame_id = self._frame_id
            pub.publish(info)
            self._info_pubs.append(pub)

        self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f'혼잡도: 구역 {len(zones)}개 ({zones_file}), 손님 {len(ids)}명, {rate_hz} Hz'
            + (f', 로봇별 keepout(자기 구역·목적지 구역은 풂): {", ".join(robots)}' if robots else ''))

    def _on_odom(self, oid: str, msg: Odometry):
        p = msg.pose.pose.position
        x, y, _ = world_to_map((p.x, p.y, 0.0), self._origin)
        self._people[oid] = (self.get_clock().now().nanoseconds * 1e-9, (x, y))

    def _on_robot_state(self, msg: RobotState):
        if msg.robot_id in self._robot_points:
            p = msg.pose.position
            self._robot_points[msg.robot_id]['pose'] = (self.get_clock().now().nanoseconds * 1e-9, (p.x, p.y))

    def _on_plan(self, robot: str, msg: PathMsg):
        if not msg.poses:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        a, b = msg.poses[0].pose.position, msg.poses[-1].pose.position
        self._robot_points[robot]['start'] = (t, (a.x, a.y))
        self._robot_points[robot]['goal'] = (t, (b.x, b.y))

    def _tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        people = [xy for seen, xy in self._people.values() if t - seen <= self._stale_s]
        values = self._tracker.update(people)
        stamp = now.to_msg()
        self._congestion_pub.publish(to_array_msg(values, self._areas, self._frame_id, stamp))
        mask = make_mask(self._tracker.zones, [v.value for v in values], self._resolution, self._max_value,
                         self._padding)
        self._mask_pub.publish(to_grid_msg(mask, self._frame_id, stamp))
        base = [v.value for v in values]
        for r, pub in self._robot_mask_pubs.items():
            points = [xy for seen, xy in self._robot_points[r].values() if t - seen <= self._release_stale_s]
            mine = release_zones(self._tracker.zones, base, points)
            robot_mask = mask if mine == base else make_mask(self._tracker.zones, mine, self._resolution,
                                                             self._max_value, self._padding)
            pub.publish(to_grid_msg(robot_mask, self._frame_id, stamp))


def main(args=None):
    rclpy.init(args=args)
    node = CongestionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
