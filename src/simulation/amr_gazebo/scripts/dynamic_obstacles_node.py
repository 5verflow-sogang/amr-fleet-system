#!/usr/bin/env python3
"""동적 장애물을 config/dynamic_obstacles.yaml의 경로대로 움직인다.

장애물마다 GT odom(/dynamic_obstacles/<id>/ground_truth/odom)을 받아 위치를 보고,
속도 명령(/dynamic_obstacles/<id>/cmd_vel)을 낸다. Gazebo와는 dynamic_obstacles.launch.py의 브리지가 잇는다.
이동 패턴은 amr_gazebo.obstacle_motion에 있다. yield_to_robots가 있는 장애물이 있으면
그 로봇들의 GT odom(/<ns>/ground_truth/odom, world 기준)도 받는다.

avoid_peers(파라미터)를 켜면 손님끼리 본다: /dynamic_obstacles/<id>/ground_truth/odom을 모두 찾아(다른 이동 노드가 띄운
손님 포함, 식당은 손님 파일과 staff 파일을 따로 띄운다) 각 장애물에 다른 손님 위치와, 같은 노드 손님이 비켜 가는 자리를 준다.

handoff_stations_file(파라미터, realism handoff)을 주면 음식·빈 그릇 주고받기의 사람 쪽을 맡는다 (amr_gazebo.handoff_story):
/fleet/task_status에서 로봇이 테이블에서 loading·unloading에 들어가면 그 테이블에 앉은 손님이 일어나 로봇을 보고 손을 뻗고
(몸을 더 내려 actor가 안다), 동작이 끝나면 /fleet/handoff_done(String JSON)을 낸다. 매장·퇴식구 직원 동작의 handoff_done도
같은 시각표로 여기서 낸다 (직원 몸·그릇은 Gazebo 플러그인 fleet_handoff_system). 새 프로세스 없음.
"""

import re

import math
import random

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from amr_gazebo import handoff_story
from amr_gazebo.guest_facing import GuestFacing
from amr_gazebo.guest_routes import EVADE_CLEARANCE_M, GridMap
from amr_gazebo.obstacle_motion import (ObstacleMotion, body_twist, height_hold, parse_yield_overrides, seat_hold,
                                        sit_ready)
from amr_gazebo.walk_gait import walk_gait

# 다른 노드 장애물 odom 토픽을 찾는 주기 [s]
PEER_DISCOVERY_S = 2.0
_PEER_TOPIC = re.compile(r'^/dynamic_obstacles/([^/]+)/ground_truth/odom$')

# 로봇 GT가 이보다 오래 [ns] 끊기면 그 로봇을 모르는 것으로 본다 (마지막 정지 값에 계속 비켜 서 있지 않게)
ROBOT_TIMEOUT_NS = 1_000_000_000
# yield_on announce 손님이 로봇 알림(/<ns>/announce)을 듣는 거리 [m] (로봇 중심 - 손님 중심). 식당 소리·말풍선이 닿는 거리
HEAR_M = 3.0
# seated_still: 이 속력 [m/s] 넘게 움직이면 아직 걷는 중이라 앉지 않는다 (guest_facing.MOVING_SPEED와 같음), 높이 이득
SEATED_STILL_MOVING = 0.05
SEATED_STILL_Z_GAIN = 10.0
HANDOFF_STEP_GAIN = 3.0      # 주고받기 한 걸음: 자리 오차 → 속도 (1/s)
HANDOFF_STEP_MAX_V = 0.7     # 그 걸음 최고 속도 (m/s, 0.45 m를 0.8 s 안에)


def _yaw(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class DynamicObstacles(Node):

    def __init__(self):
        super().__init__('dynamic_obstacles')
        config = self.declare_parameter('config', '').value
        # 0이면 실행마다 무작위 (amr_odometry encoder.seed와 같은 규칙). 반복 실험에서는 지정한다
        seed = self.declare_parameter('seed', 0).value
        # 움직일 장애물 id. 비우면 yaml의 전부
        only = [s for s in self.declare_parameter('only', ['']).value if s]
        rate = self.declare_parameter('control_rate_hz', 20.0).value
        # 로봇 중심이 이 반경 [m] 안에 있고 그쪽으로 걷는 중이면 선다 (0이면 끔). 볼 로봇은 keep_away_robots
        keep_away_m = float(self.declare_parameter('keep_away_m', 0.0).value)
        keep_away_robots = [s for s in self.declare_parameter('keep_away_robots', ['']).value if s]
        # 손님끼리 본다 (식당 시연). 끄면 예전처럼 서로 겹쳐 지나간다 (물류센터 회피 시험 조건)
        self._avoid_peers = bool(self.declare_parameter('avoid_peers', False).value)
        # 손님 몇 명의 비키기를 바꾼다 (obstacle_motion yield_on): 'routine_03=announce,routine_07=never:120'. 비우면 yaml 그대로
        yield_overrides = parse_yield_overrides(self.declare_parameter('yield_overrides', '').value)
        # 손님(type customer) 몸 방향을 사람처럼 (amr_gazebo.guest_facing: 겉모습만, 궤적은 그대로). 끄면 예전 body_twist
        natural_facing = bool(self.declare_parameter('natural_facing', False).value)
        # 앉은 손님 몸을 이만큼 [m] 내린다 (guest_look actor: actor 시스템이 앉음을 안다). 0이면 안 내림
        self._seated_dip = float(self.declare_parameter('seated_dip_m', 0.0).value)
        # 앉은 손님이 의자 위에서 몸을 돌리지 않고, 다 와서 선 뒤에만 앉고 다 일어난 뒤에만 걷는다 (realism handoff에서 켬).
        # 끄면(기본) 예전과 같다: 의자로 걸어 들어가는 마지막 0.3 s를 앉은 자세로 미끄러졌다 (맥 판 99be6967 일과 손님 9명 모두, 0.15~0.58 m)
        self._seated_still = bool(self.declare_parameter('seated_still', False).value)
        # 사람처럼 걷기 (realism handoff 시연 판에서 켬). 끄면(기본) 예전과 같다.
        # - 걷는 손님끼리 비켜 걷기 (obstacle_motion peer_steer: 오른쪽으로 미리 틀기·교차로 양보·자리 앞 줄 서기·오래 막히면 옆으로
        #   비켜 주기, 돌아서지 않음). 예전: 서서 기다리다 지난 경유점으로 되돌아갔다 (GCP 12/5 시연 판 되걸음 26건 중 22건)
        # - 로봇 앞 서기에 여유 간격 (keep_away_hold: 경계에서 0.1~0.2 s마다 섰다 걸었다 떨던 것, GCP 10~14번)
        # - 몸이 향한 쪽으로만 걷기 (walk_gait: 출발할 때 몸 먼저 돌리기, 꺾을 때 곡선. 로봇 비키기 중에는 안 씀)
        natural_walk = bool(self.declare_parameter('natural_walk', False).value)
        # 멈춘 로봇이 3 s 넘게 길을 막으면 돌아가기 (obstacle_motion robot_detour, 기본 끔: ① 영향이라 켬/끔 비교 뒤)
        robot_detour = bool(self.declare_parameter('robot_detour', False).value)
        self._natural_walk = natural_walk

        # 지도 yaml (map_server 형식, map = world인 지도만: 식당 restaurant_gt). 주면 움직이는 로봇에 길을 비킬 때 비킬 쪽이
        # 비었는지 보고, 막혔으면(테이블·벽) 서 있는다. 비우면 안 본다. 시작할 때 한 번 읽는다 (식당 지도 약 1 s),
        # 그 뒤로는 로봇이 keep_away_m 안에 있는 손님만 주기마다 칸 몇 개를 본다
        free_map = self.declare_parameter('free_map', '').value
        side_clear = None
        if free_map:
            grid = GridMap.load(free_map)

            def side_clear(a, b):
                return grid.segment_clear(a, b, EVADE_CLEARANCE_M)

        with open(config, encoding='utf-8') as f:
            specs = yaml.safe_load(f)['obstacles']
        unknown = set(yield_overrides) - {s['id'] for s in specs}
        if unknown:
            raise ValueError(f'yield_overrides에 yaml에 없는 장애물: {sorted(unknown)}')
        specs = [{**s, **yield_overrides.get(s['id'], {})} for s in specs]
        if only:
            unknown = set(only) - {s['id'] for s in specs}
            if unknown:
                raise ValueError(f'yaml에 없는 장애물: {sorted(unknown)}')
            specs = [s for s in specs if s['id'] in only]

        master = random.Random(seed or None)
        self._motions = {}
        self._pose = {}
        # 높이 (odometry dimensions 3): 모델 원점(발바닥)을 바닥 0에 붙잡는다 (height_hold). 처음 받은 높이를 기준으로 하면
        # 노드가 늦게·다시 떴을 때 이미 뜬 높이가 굳는다. 스폰은 늘 z 0 (dynamic_obstacles.launch.py)
        self._z = {}
        self._pose_ns = {}     # id → 마지막으로 받은 시각 [ns] (다른 노드 장애물이 사라지면 빼려고)
        self._cmd_pub = {}
        self._facing = {}      # id → GuestFacing (손님만)
        self._sit_since = {}   # id → 의자에 와서 앉기 전 맞추기를 시작한 시각 (seated_still)
        self._sat = set()      # 다 맞추고 앉은 손님
        self._last_v = {}      # id → 마지막으로 낸 월드 속도 (서 있는 손님 찾기)
        self._dt = 1.0 / rate
        for spec in specs:
            oid = spec['id']
            self._motions[oid] = ObstacleMotion(spec, random.Random(master.random()),
                                                keep_away_m=keep_away_m if keep_away_robots else 0.0,
                                                side_clear=side_clear, peer_steer=natural_walk,
                                                keep_away_hold=natural_walk, robot_detour=robot_detour)
            self._cmd_pub[oid] = self.create_publisher(Twist, f'/dynamic_obstacles/{oid}/cmd_vel', 10)
            if natural_facing and spec.get('type') == 'customer':
                self._facing[oid] = GuestFacing(oid, seated_still=self._seated_still)
            self.create_subscription(
                Odometry, f'/dynamic_obstacles/{oid}/ground_truth/odom',
                lambda msg, oid=oid: self._on_odom(oid, msg), 10)

        # 멈춘 로봇에 비키거나(yield_to_robots) 출발 신호로 볼(start_trigger) 로봇: 이름 → (x, y, yaw, 속력, 받은 시각 [ns])
        self._robots = {}
        yield_to = sorted({name for m in self._motions.values() for name in m.yield_to})
        triggers = {m.start_trigger[0] for m in self._motions.values() if m.start_trigger}
        for name in sorted(set(yield_to) | set(keep_away_robots) | triggers):
            self.create_subscription(
                Odometry, f'/{name}/ground_truth/odom',
                lambda msg, name=name: self._on_robot(name, msg), 10)

        # yield_on announce 손님이 있으면 그 로봇들의 알림을 듣는다 (amr_safety 탈출 노드가 손님 대기 때 낸다)
        if any(m.yield_on == 'announce' for m in self._motions.values()):
            for name in sorted(set(yield_to) | set(keep_away_robots)):
                self.create_subscription(String, f'/{name}/announce',
                                         lambda msg, name=name: self._on_announce(name), 10)

        if self._avoid_peers:
            self.create_timer(PEER_DISCOVERY_S, self._discover_peers)

        # 음식·빈 그릇 주고받기 (realism handoff): 정차 자리 파일을 주면 켠다
        self._story = None
        stations_file = self.declare_parameter('handoff_stations_file', '').value
        handoff_robots = [s for s in self.declare_parameter(
            'handoff_robots', ['amr_01', 'amr_02', 'amr_03', 'amr_04', 'amr_05']).value if s]
        if stations_file:
            from amr_msgs.msg import FleetTaskTable, TaskStatus
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            self._story = handoff_story.Story(handoff_story.load_stations(stations_file))
            self._done_pub = self.create_publisher(String, '/fleet/handoff_done', 10)
            self.create_subscription(TaskStatus, '/fleet/task_status', self._on_task_status,
                                     QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
            # 주문한 테이블 손님은 음식이 올 때까지 자리를 지킨다 (12/5 총괄): 작업 표에서 기다리는 테이블을 본다
            self._held = {}
            self.create_subscription(FleetTaskTable, '/fleet/task_table', self._on_task_table,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
            for name in handoff_robots:
                if name not in set(yield_to) | set(keep_away_robots) | triggers:
                    self.create_subscription(Odometry, f'/{name}/ground_truth/odom',
                                             lambda msg, name=name: self._on_robot(name, msg), 10)
            self.get_logger().info(f'음식 주고받기: 정차 자리 {len(self._story.stations)}곳 ({stations_file}), '
                                   f'로봇 {", ".join(handoff_robots)} → /fleet/handoff_done')

        # 시뮬레이션 시간 기준 (use_sim_time). sim이 멈추면 명령도 멈춘다
        self.create_timer(1.0 / rate, self._control)
        self.get_logger().info(
            f'동적 장애물 {len(self._motions)}개: '
            + ', '.join(f'{m.id}({m.pattern})' for m in self._motions.values())
            + f', seed={seed}'
            + (f', 로봇 {keep_away_m:g} m 안이면 섬: {", ".join(keep_away_robots)}'
               if keep_away_m > 0 and keep_away_robots else '')
            + (', 손님끼리 봄' if self._avoid_peers else '')
            + (', 사람처럼 걷기 natural_walk' if natural_walk else '')
            + (', 멈춘 로봇 돌아가기 robot_detour' if robot_detour else '')
            + (f', 비킬 쪽 지도 확인: {free_map}' if free_map else '')
            + ''.join(f', {m.id} 비키기 {m.yield_on}' + (f'(버티기 {m.stubborn_s:g} s)' if m.stubborn_s else '')
                      for m in self._motions.values() if m.yield_on != 'patience')
            + (f', 멈춘 로봇에 비킴: {", ".join(yield_to)}' if yield_to else '')
            + ''.join(f', {m.id}는 {m.start_trigger[0]}이 ({m.start_trigger[1][0]:g}, {m.start_trigger[1][1]:g}) '
                      f'{m.start_trigger[2]:g} m 안에 오면 출발' for m in self._motions.values() if m.start_trigger))

    def _on_odom(self, oid: str, msg: Odometry):
        p = msg.pose.pose
        self._pose[oid] = (p.position.x, p.position.y, _yaw(p.orientation))
        self._z[oid] = p.position.z
        self._pose_ns[oid] = self.get_clock().now().nanoseconds

    def _discover_peers(self):
        """다른 이동 노드가 움직이는 장애물의 odom도 받는다 (이미 받는 id는 건너뛴다)."""
        for topic, _ in self.get_topic_names_and_types():
            m = _PEER_TOPIC.match(topic)
            if m and m.group(1) not in self._pose_ns and m.group(1) not in self._motions:
                oid = m.group(1)
                self._pose_ns[oid] = 0
                self.create_subscription(Odometry, topic, lambda msg, oid=oid: self._on_odom(oid, msg), 10)

    def _on_robot(self, name: str, msg: Odometry):
        p, v = msg.pose.pose, msg.twist.twist.linear
        self._robots[name] = (p.position.x, p.position.y, _yaw(p.orientation), math.hypot(v.x, v.y),
                              self.get_clock().now().nanoseconds)

    def _on_announce(self, name: str):
        """로봇 name이 \"비켜 주세요\"를 냈다: HEAR_M 안의 yield_on announce 손님이 듣는다."""
        robot = self._robots.get(name)
        now_ns = self.get_clock().now().nanoseconds
        if robot is None or now_ns - robot[4] >= ROBOT_TIMEOUT_NS:
            return
        now = now_ns * 1e-9
        for oid, motion in self._motions.items():
            pose = self._pose.get(oid)
            if motion.yield_on != 'announce' or pose is None or math.dist(pose[:2], robot[:2]) > HEAR_M:
                continue
            motion.hear(now)
            self.get_logger().info(f'{oid}: {name} 알림을 듣고 비킨다 (t = {now:.2f} s)')

    def _on_task_status(self, msg):
        # 로봇 위치가 아직 없어도 작업 표의 정차 자리로 주고받기를 시작한다 (12/5 총괄 C: 사건을 놓치면 영구 대기)
        robot = self._robots.get(msg.robot_id)
        t = self.get_clock().now().nanoseconds * 1e-9
        h, note = self._story.on_status(msg.robot_id, msg.task_id, msg.state, msg.phase, t,
                                        robot[:2] if robot is not None else None, self._guest_seats())
        if note:
            self.get_logger().warn(note)
        if h is not None:
            who = h.guest or ('직원' if handoff_story.by_staff(h.kind) else '없음')
            self.get_logger().info(f'주고받기 시작: {h.robot} {h.phase} @ {h.station} ({h.kind}, {who}, t = {t:.2f} s)')

    def _on_task_table(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        self._story.on_table([(r.task.task_id, r.task.task_type, r.task.pickup_station_id,
                               r.task.dropoff_station_id, r.state) for r in msg.records], t)

    def _guest_seats(self):
        return {oid: (*self._pose[oid][:2], m.seated) for oid, m in self._motions.items() if oid in self._pose}

    def _control(self):
        now = self.get_clock().now().nanoseconds
        if self._story is not None and self._story.waiting():
            for note in self._story.tick(now * 1e-9, self._guest_seats()):
                self.get_logger().warn(note)
        robots = {name: r[:4] for name, r in self._robots.items() if now - r[4] < ROBOT_TIMEOUT_NS}
        if self._avoid_peers:
            spots = {oid: p[:2] for oid, p in self._pose.items() if now - self._pose_ns.get(oid, 0) < ROBOT_TIMEOUT_NS}
        for oid, motion in self._motions.items():
            pose = self._pose.get(oid)
            if pose is None:
                continue
            x, y, yaw = pose
            waiting, turn_backs, keeping = motion.waiting, motion.turn_backs, motion.keeping_away
            started, finished = motion.started, motion.finished
            peers = None
            if self._avoid_peers:
                # 다른 손님 위치 + 같은 노드 손님이 비켜 가는 자리 (앞 손님이 이번 주기에 고른 자리도 보인다)
                peers = [p for o, p in spots.items() if o != oid] + \
                    [m.claimed for o, m in self._motions.items() if o != oid and m.claimed is not None]
            held = None
            if self._story is not None and motion.seated:
                held = self._story.holds((x, y), now * 1e-9)
                if held != self._held.get(oid):
                    self.get_logger().info(f'{oid}: ' + (f'{held} 주문 — 음식이 올 때까지 자리를 지킨다' if held
                                                         else f'{self._held.get(oid)} 주문 끝 — 일과로 돌아간다')
                                           + f' (t = {now * 1e-9:.2f} s)')
                    self._held[oid] = held
            if held:
                vx, vy = 0.0, 0.0       # 일과(일어나 떠나기)를 멈춘다: 앉은 채로 있다
            else:
                vx, vy = motion.step((x, y), robots, now * 1e-9, peers)
            if motion.started != started:
                # 장면 편집이 이 시각을 찾는다 (손님이 나오는 순간)
                self.get_logger().info(f'{oid}: 출발 신호 — {motion.start_trigger[0]}이 들어와 걷기 시작한다 '
                                       f'(t = {now * 1e-9:.2f} s)')
            if motion.finished != finished:
                self.get_logger().info(f'{oid}: 경로 끝에 닿아 선다 (once, t = {now * 1e-9:.2f} s)')
            if motion.turn_backs != turn_backs:
                self.get_logger().info(f'{oid}: 로봇이 계속 멈춰 있어 돌아선다')
            elif motion.keeping_away != keeping:
                self.get_logger().info(
                    f'{oid}: ' + ('로봇이 가까워 선다' if motion.keeping_away else '로봇이 멀어져 다시 걷는다'))
            elif motion.waiting != waiting:
                self.get_logger().info(
                    f'{oid}: ' + ('멈춘 로봇이 앞길을 막아 선다' if motion.waiting else '앞길이 비어 다시 걷는다'))
            facing = self._facing.get(oid)
            if facing is None:
                bx, by, wz = body_twist(vx, vy, yaw)
            else:
                # 서 있는(걷지도 앉지도 않은) 다른 손님: 이야기 상대 후보 (이 노드 손님만 속도를 안다)
                idle = [self._pose[o][:2] for o, m in self._motions.items()
                        if o != oid and o in self._pose and not m.seated
                        and math.hypot(*self._last_v.get(o, (0.0, 0.0))) < 0.05]
                bx, by, wz = facing.twist((x, y), yaw, (vx, vy), now * 1e-9, motion.seated, robots, idle, self._dt)
                if self._natural_walk and not (motion.seated or motion.evading or motion.giving_way):
                    bx, by, _, _ = walk_gait((vx, vy), yaw, wz, self._dt)
            z_goal = -self._seated_dip if motion.seated else 0.0
            z_gain = 2.0
            if self._seated_still and self._seated_dip > 0.0:
                z_now = self._z.get(oid, 0.0)
                if motion.seated and math.hypot(vx, vy) > SEATED_STILL_MOVING:
                    z_goal = 0.0            # 아직 의자로 걸어 들어가는 중: 서서 걷는다
                elif not motion.seated and z_now < -0.5 * self._seated_dip:
                    bx = by = wz = 0.0      # 아직 일어나는 중: 다 일어난 뒤에 돌고 걷는다 (한두 주기, 12/5 의자 위에서 10° 돎)
                elif motion.seat is not None and oid not in self._sat:
                    # 의자에 왔다: 선 채 자리로 들어가고 식탁 축으로 돈 뒤 앉는다 (의자 위에서 미끄러지거나 돌지 않게,
                    # obstacle_motion.sit_ready). 앉은 뒤로는 그대로 둔다 (로봇이 와도 비키지 않음 — _dwell)
                    since = self._sit_since.setdefault(oid, now * 1e-9)
                    axis = facing.seated_axis(yaw) if facing is not None else yaw
                    if sit_ready((x, y), motion.seat, yaw, axis, now * 1e-9 - since):
                        self._sat.add(oid)
                    else:
                        z_goal = 0.0
                        hx, hy = seat_hold((x, y), motion.seat)
                        bx, by, _ = body_twist(hx, hy, yaw)
                if motion.seat is None:
                    self._sit_since.pop(oid, None)
                    self._sat.discard(oid)
                z_gain = SEATED_STILL_Z_GAIN  # 앉기·일어나기 높이를 한 주기 안에 바꾼다 (actor가 걷기·앉기를 바로 고른다)
            plan = self._story.guest_plan(oid, now * 1e-9, (x, y)) if self._story else None
            if plan is not None:
                # 주고받기: 일어나 로봇 쪽 한 걸음 → 손 뻗기 → 의자로 (handoff_story.GUEST). 몸을 더 내리면 actor가 손을 뻗는다
                goal, face, z_goal = plan
                bx = by = 0.0
                if goal is not None:
                    ex, ey = goal[0] - x, goal[1] - y
                    k = min(HANDOFF_STEP_GAIN, HANDOFF_STEP_MAX_V / max(math.hypot(ex, ey), 1e-6))
                    bx, by, _ = body_twist(ex * k, ey * k, yaw)
                err = math.atan2(math.sin(math.atan2(face[1] - y, face[0] - x) - yaw),
                                 math.cos(math.atan2(face[1] - y, face[0] - x) - yaw))
                w_max = self._story.turn_max(oid, now * 1e-9)   # 물러서기(C안 뒷걸음)는 1.2 rad/s
                wz = max(-w_max, min(w_max, handoff_story.HANDOFF_TURN_GAIN * err))
            self._last_v[oid] = (vx, vy)
            t = Twist()
            t.linear.x, t.linear.y, t.angular.z = bx, by, wz
            if plan is not None:
                t.linear.z = height_hold(self._z.get(oid, 0.0), z_goal, handoff_story.HANDOFF_Z_GAIN,
                                         handoff_story.HANDOFF_Z_MAX_V)
            else:
                t.linear.z = height_hold(self._z.get(oid, 0.0), z_goal, z_gain)
            self._cmd_pub[oid].publish(t)
        if self._story is not None:
            for h in self._story.due(now * 1e-9):
                self._done_pub.publish(String(data=h.message()))
                self.get_logger().info(f'handoff_done: {h.message()} (t = {now * 1e-9:.2f} s)')

    def stop_all(self):
        # VelocityControl은 마지막 명령을 유지하므로 끝낼 때 0을 보낸다
        for pub in self._cmd_pub.values():
            pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop_all()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
