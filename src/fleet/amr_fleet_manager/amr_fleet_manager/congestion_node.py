"""혼잡도 노드: 사람 위치 → 구역별 혼잡도 + Nav2 costmap 마스크. 정의는 docs/api.md 4-5절.

입력(source)은 둘 중 하나만 쓴다 (출력 토픽·마스크 발행자는 이 노드 하나):
- ground_truth (기본): 시뮬레이터 정답 위치(/dynamic_obstacles/<id>/ground_truth/odom, frame "world"). 시연이 인식
  불안정에 흔들리지 않게 하려는 것이다 (7주차 결정). world → map은 map_origin_in_world로 옮긴다.
- cctv: 고정 카메라 사람 인식(/fleet/cctv_people, amr_cctv_perception). 정답 위치는 구독하지 않는다. 카메라별 마지막
  정상 묶음이 cctv.stale_timeout_s 안이고 그 카메라들의 시야(cctv.coverage_file)가 구역을 cctv.min_coverage 이상 덮어야
  그 구역을 센다. 아니면 unknown: max(마지막 정상 값, cctv.unknown_congestion)을 바로 쓴다 (0명으로 세지 않는다).
  unknown 구역의 people_count도 그 값에 맞춘 추정 인원이다 (대시보드 "혼잡 N명"이 0명으로 나오지 않게).
  구역·카메라 상태와 실제로 본 사람 수(seen_count)는 /fleet/congestion_health(diagnostic_msgs/DiagnosticArray)로 따로 낸다.
  카메라 여러 대가 같은 사람을 보면 amr_fleet_core.cctv_fusion으로 한 명으로 합친다. 인식 노드가 한 주기 묶음을 같이
  내므로(amr_cctv_perception pipeline.run_cycle) 카메라마다 마지막 묶음끼리 합치면 같은 주기끼리다.

robots를 주면 로봇마다 keepout 마스크(/<로봇>/congestion_mask)와 필터 정보(/<로봇>/congestion_keepout_info)를 따로 낸다.
그 로봇이 지금 있는 구역(/fleet/robot_states, 계획 경로 첫 점)과 목적지 구역(계획 경로 끝 점, /<로봇>/plan)은 그 로봇
마스크에서 0이다 (amr_fleet_core.congestion.release_zones). 공용 마스크(/fleet/congestion_mask)와 속도 필터 정보는 그대로다.

원시 값(metric): count(기본, 구역 안 사람 수 / capacity) / walkable(정적 지도의 통행 가능 칸만 본다: 0.7 × 통로에 닿는
사람 수 / capacity + 0.3 × 사람이 덮는 통로 비율, amr_fleet_core.walkable, 명세 C.1). 두 입력 어느 쪽과도 쓴다.
"""

from __future__ import annotations

from pathlib import Path

import rclpy
import yaml
from amr_fleet_core.cctv_fusion import Observation, coverage_fraction, fuse
from amr_fleet_core.congestion import (ZONE_VALID, CongestionTracker, Mask, ZoneValue, make_mask, release_zones,
                                       zones_from_dict)
from amr_fleet_core.walkable import OccupancyMap, WalkableCongestion
from amr_msgs.msg import CctvPeople, RobotState, ZoneCongestion, ZoneCongestionArray
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import Odometry, OccupancyGrid
from nav_msgs.msg import Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from .fleet_manager_node import resolve_package_path
from .task_gen import world_to_map

# nav2_msgs/msg/CostmapFilterInfo.type
FILTER_KEEPOUT = 0
FILTER_SPEED_PERCENT = 1


SOURCES = ('ground_truth', 'cctv')


def load_coverage(path: str) -> dict[str, list[tuple[float, float]]]:
    """카메라 시야 파일: {cameras: {이름: [[x, y], ...]}} (map 좌표 다각형). 꼭짓점이 3개 미만이면 ValueError."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    out = {}
    for cam, poly in (data.get('cameras') or {}).items():
        pts = [(float(p[0]), float(p[1])) for p in poly]
        if len(pts) < 3:
            raise ValueError(f'{path}: {cam} 시야 다각형은 꼭짓점 3개 이상')
        out[str(cam)] = pts
    return out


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

        self._source = self.declare_parameter('source', 'ground_truth').value
        if self._source not in SOURCES:
            raise ValueError(f'source는 {SOURCES} 중 하나: {self._source}')
        # CCTV 입력 (source:=cctv)
        cctv_topic = self.declare_parameter('cctv.topic', '/fleet/cctv_people').value
        self._cctv_stale_s = self.declare_parameter('cctv.stale_timeout_s', 2.0).value
        self._unknown_value = self.declare_parameter('cctv.unknown_congestion', 0.7).value
        self._min_coverage = self.declare_parameter('cctv.min_coverage', 0.95).value
        coverage_file = self.declare_parameter('cctv.coverage_file', '').value
        self._fusion_m = self.declare_parameter('cctv.fusion_distance_m', 0.4).value
        self._fusion_s = self.declare_parameter('cctv.fusion_time_window_s', 0.2).value
        # 잠깐 놓쳐 마지막 관측 위치로 유지한 사람(CctvPerson.age_s > 0)을 이 시간까지 센다 (0이면 이번 프레임에 보인 사람만)
        self._max_age = self.declare_parameter('cctv.max_person_age_s', 0.0).value

        if not zones_file:
            raise ValueError('zones_file이 필요하다 (혼잡도 구역 파일, api.md 4-5절)')
        zones = zones_from_dict(yaml.safe_load(Path(zones_file).read_text(encoding='utf-8')))
        if not zones:
            raise ValueError(f'구역이 없다: {zones_file}')
        self._areas = [z.area for z in zones]
        metric = self.declare_parameter('metric', 'count').value
        rater = None
        if metric == 'walkable':
            map_file = self.declare_parameter('walkable.map_file', '').value
            if not map_file:
                raise ValueError('metric:=walkable에는 walkable.map_file(정적 지도 yaml)이 필요하다')
            # Fleet 서버 assignment.route.map_file과 같이 package://<패키지>/<경로>도 받는다
            map_file = resolve_package_path(map_file)
            rater = WalkableCongestion(
                zones, OccupancyMap.from_yaml(map_file),
                clearance_m=self.declare_parameter('walkable.clearance_m', 0.32).value,
                person_radius_m=self.declare_parameter('walkable.person_radius_m', 0.3).value,
                w_density=self.declare_parameter('walkable.w_density', 0.7).value,
                w_occupancy=self.declare_parameter('walkable.w_occupancy', 0.3).value)
            self.get_logger().info(
                f'통행 영역 혼잡도 ({map_file}): 구역별 통행 면적 '
                + ', '.join(f'{z.zone_id} {rater.walkable_area_m2(k):.1f} m²' for k, z in enumerate(zones)))
        elif metric != 'count':
            raise ValueError(f'metric은 count 또는 walkable: {metric}')
        self._tracker = CongestionTracker(zones, alpha, rater)

        # 손님 id → (수신 시각 [s], map 좌표)
        self._people: dict[str, tuple[float, tuple[float, float]]] = {}
        # 카메라 → (받은 시각 [s], 마지막 묶음)
        self._batches: dict[str, tuple[float, CctvPeople]] = {}
        self._health_pub = None
        self._zone_coverage = [0.0] * len(zones)
        self._unknown_logged = None
        if self._source == 'ground_truth':
            ids = [i for i in obstacle_ids if i] or (load_obstacle_ids(obstacles_file) if obstacles_file else [])
            if not ids:
                raise ValueError('손님 id가 없다: obstacles_file 또는 obstacle_ids를 준다')
            for oid in ids:
                self.create_subscription(Odometry, f'/dynamic_obstacles/{oid}/ground_truth/odom',
                                         lambda msg, oid=oid: self._on_odom(oid, msg), 10)
            source_note = f'손님 정답 위치 {len(ids)}명'
        else:
            if not coverage_file:
                raise ValueError('source:=cctv에는 cctv.coverage_file(카메라 시야 다각형)이 필요하다')
            self._coverage = load_coverage(coverage_file)
            if not self._coverage:
                raise ValueError(f'카메라 시야가 없다: {coverage_file}')
            self.create_subscription(CctvPeople, cctv_topic, self._on_cctv,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            self._health_pub = self.create_publisher(
                DiagnosticArray, '/fleet/congestion_health',
                QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            source_note = (f'CCTV {cctv_topic} (카메라 시야 {sorted(self._coverage)}, stale {self._cctv_stale_s:g} s, '
                           f'unknown {self._unknown_value:g}, 시야 ≥ {self._min_coverage:g})')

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
            f'혼잡도 [{self._source}]: 구역 {len(zones)}개 ({zones_file}), {source_note}, {rate_hz} Hz'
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

    def _on_cctv(self, msg: CctvPeople):
        if msg.camera_id not in self._coverage:
            self.get_logger().warn(f'시야 파일에 없는 카메라 묶음은 쓰지 않는다: {msg.camera_id}',
                                   throttle_duration_sec=30.0)
            return
        self._batches[msg.camera_id] = (self.get_clock().now().nanoseconds * 1e-9, msg)

    def _cctv_people(self, t: float) -> tuple[list, list[bool], dict]:
        """신선한 정상 카메라 묶음의 사람과 구역별 관측 여부, 카메라별 상태."""
        fresh, state = {}, {}
        for cam in self._coverage:
            got = self._batches.get(cam)
            if got is None:
                state[cam] = 'no_data'
                continue
            received, msg = got
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t - received > self._cctv_stale_s or t - stamp > self._cctv_stale_s or received > t + 1.0:
                state[cam] = 'stale'
            elif not msg.valid:
                state[cam] = 'invalid'
            else:
                state[cam] = 'ok'
                fresh[cam] = msg
        obs = [Observation(cam, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, (p.position.x, p.position.y),
                           p.confidence) for cam, m in fresh.items() for p in m.people if p.age_s <= self._max_age]
        people = [p.xy for p in fuse(obs, self._fusion_m, self._fusion_s,
                                     {c: self._coverage[c] for c in fresh})] if len(fresh) > 1 else [o.xy for o in obs]
        polygons = [self._coverage[c] for c in fresh]
        self._zone_coverage = [coverage_fraction(a, polygons) for a in self._areas]
        observed = [c >= self._min_coverage for c in self._zone_coverage]
        return people, observed, state

    def _publish_health(self, values: list[ZoneValue], state: dict, stamp):
        arr = DiagnosticArray()
        arr.header.stamp = stamp
        for cam, st in state.items():
            d = DiagnosticStatus(name=f'congestion/camera/{cam}', hardware_id=cam, message=st,
                                 level=DiagnosticStatus.OK if st == 'ok' else DiagnosticStatus.WARN)
            arr.status.append(d)
        for v, cover in zip(values, self._zone_coverage):
            d = DiagnosticStatus(name=f'congestion/zone/{v.zone_id}', message=v.health,
                                 level=DiagnosticStatus.OK if v.health == ZONE_VALID else DiagnosticStatus.WARN)
            d.values = [KeyValue(key='people_count', value=str(v.people_count)),
                        KeyValue(key='seen_count', value=str(v.seen_count)),
                        KeyValue(key='value', value=f'{v.value:.3f}'), KeyValue(key='coverage', value=f'{cover:.2f}')]
            arr.status.append(d)
        self._health_pub.publish(arr)

    def _tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self._source == 'cctv':
            people, observed, state = self._cctv_people(t)
            values = self._tracker.update(people, observed, self._unknown_value)
            unknown = [v.zone_id for v in values if v.health != ZONE_VALID]
            if unknown != self._unknown_logged:
                self._unknown_logged = unknown
                if unknown:
                    self.get_logger().warn(f'관측 불가 구역 {unknown} → 혼잡도 max(마지막 값, {self._unknown_value:g}) '
                                           f'(카메라 {state})')
                else:
                    self.get_logger().info(f'모든 구역 관측 정상 (카메라 {state})')
            self._publish_health(values, state, now.to_msg())
        else:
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
