"""장면 주행 (scene.py drive가 부른다, rclpy 필요): 목표를 보내고 정답 위치·손님·안전 상태를 기록한다.

목표를 가진 로봇이 모두 도착하면 2 s(시뮬) 더 보고 끝낸다. 못 끝내면 time_limit_s(시뮬)에서 끊는다.
Nav2가 목표를 포기(ABORTED)하면 retry_on_abort면 1 s 뒤 같은 목표를 다시 보낸다 (BT가 작업을 이어가는 것과 비슷하게,
전체 측정에서 갇힌 로봇은 같은 자리로 계속 다시 갔다). 판정은 scene.py judge가 이 기록으로 한다.
관제를 켠 장면은 로봇마다 구역 클라이언트 상태(zone_client/state)도 기록한다 (구역 허가를 기다린 시간).
모든 장면에서 로봇마다 정지 이유(stop_reason: since·이유·트랙·로봇·설명)를 바뀔 때만 기록한다 (갇힘 판정 K1).
leave가 있는 고정 손님은 정한 때가 되면 Gazebo set_pose로 조금씩 옮겨 걸어 비키게 한다 (이동 노드는 그 손님에 (0, 0)만 낸다).
leave.on_announce 손님은 hear_m 안 로봇의 손님 알림(<로봇>/announce)을 N번 들어야 비킨다. 알림은 로봇마다 기록한다.
관제를 켠 장면은 관제 예외 관리 사건(/fleet/events JSON)도 기록한다 (직원 호출·넘기기 판정).
"""

from __future__ import annotations

import json
import math
import shutil
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from scene import along

# 기록 간격 [시뮬 s] (정답 위치 100 Hz를 솎는다)
SAMPLE_DT = 0.1
TAIL_S = 2.0
RETRY_DELAY_S = 1.0
# 손님 걸어 비키기: set_pose 간격 [실제 s] (ign service 한 번이 0.1 s 안팎)
LEAVE_STEP_WALL_S = 0.2
WORLD = 'restaurant'


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


class SceneDriver(Node):
    def __init__(self, scene):
        super().__init__('scene_drive', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.scene = scene
        self.gt = {r['name']: [] for r in scene['robots']}
        self.guests = {g['id']: [] for g in scene['guests']}
        self.safety = {r['name']: [] for r in scene['robots']}
        self.goals = {}
        self.zone = {}
        self.stop_reason = {r['name']: [] for r in scene['robots']}
        self.guest_events = []
        self._leave = {g['id']: {'spec': g['leave'], 'hold_t': None, 'start_t': None, 'done': False,
                                 'last_wall': 0.0, 'proc': None, 'heard': 0}
                       for g in scene['guests'] if g.get('leave')}
        self._gz = shutil.which('ign') or shutil.which('gz')
        for r in scene['robots']:
            self.create_subscription(Odometry, f"/{r['name']}/ground_truth/odom",
                                     lambda m, n=r['name']: self._sample(self.gt[n], m), 20)
        for g in scene['guests']:
            self.create_subscription(Odometry, f"/dynamic_obstacles/{g['id']}/ground_truth/odom",
                                     lambda m, n=g['id']: self._sample(self.guests[n], m), 20)
        if scene['safety']:
            from amr_msgs.msg import SafetyStatus
            for r in scene['robots']:
                self.create_subscription(SafetyStatus, f"/{r['name']}/safety/status",
                                         lambda m, n=r['name']: self._on_safety(n, m), 20)
        # 정지 이유 (amr_safety escape 노드, 바뀌면 바로 + 1 Hz, transient_local): 갇힘 판정 K1
        try:
            from amr_msgs.msg import StopReason
        except ImportError:   # 정지 이유가 없는 옛 amr_msgs: 예전 판정(못 움직인 최장)으로
            StopReason = None
        if StopReason is not None:
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for r in scene['robots']:
                self.create_subscription(StopReason, f"/{r['name']}/stop_reason",
                                         lambda m, n=r['name']: self._on_stop_reason(n, m), latched)
        if scene.get('fleet'):
            from std_msgs.msg import String
            for r in scene['robots']:
                self.zone[r['name']] = []
                self.create_subscription(String, f"/{r['name']}/zone_client/state",
                                         lambda m, n=r['name']: self._on_zone(n, m), 20)
        # 손님 알림 (amr_safety escape 노드 announce, std_msgs/String JSON)
        from std_msgs.msg import String as _String
        self.announce = {r['name']: [] for r in scene['robots']}
        for r in scene['robots']:
            self.create_subscription(_String, f"/{r['name']}/announce",
                                     lambda m, n=r['name']: self._on_announce(n, m), 20)
        if scene.get('fleet'):
            self.fleet_events = []
            self.create_subscription(_String, '/fleet/events', self._on_fleet_event, 50)
        self.nav_clients = {}
        self.task_pub = None
        for r in scene['robots']:
            if 'goal' in r:
                self.nav_clients[r['name']] = ActionClient(self, NavigateToPose, f"/{r['name']}/navigate_to_pose")
        if scene.get('fleet'):
            from amr_msgs.msg import Task, TaskStatus
            qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
            self.task_pub = self.create_publisher(Task, '/fleet/task_requests', QoSProfile(
                depth=10, reliability=ReliabilityPolicy.RELIABLE))
            self.create_subscription(TaskStatus, '/fleet/task_status', self._on_task, qos)
            self._task_ids = {}

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _sample(self, series, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if series and t - series[-1][0] < SAMPLE_DT:
            return
        p = m.pose.pose
        series.append((round(t, 3), round(p.position.x, 3), round(p.position.y, 3), round(_yaw(p.orientation), 3)))

    def _on_safety(self, name, m):
        ev = self.safety[name]
        if ev and ev[-1][1] == m.level and ev[-1][2] == m.detail:
            return
        ev.append((round(self.now(), 2), int(m.level), m.detail))

    def _on_stop_reason(self, name, m):
        ev = self.stop_reason[name]
        if ev and ev[-1][1:4] == [m.reason, m.track_id, m.peer_id]:
            return
        since = m.since.sec + m.since.nanosec * 1e-9
        ev.append([round(since, 2), m.reason, m.track_id, m.peer_id, m.detail])

    def _on_zone(self, name, m):
        ev = self.zone[name]
        if ev and ev[-1][1] == m.data:
            return
        ev.append((round(self.now(), 2), m.data))

    def _on_fleet_event(self, m):
        try:
            e = json.loads(m.data)
        except ValueError:
            return
        self.fleet_events.append({k: e.get(k) for k in ('t', 'robot', 'event', 'action', 'task_id', 'detail',
                                                        'reason')})

    def _on_announce(self, name, m):
        try:
            n = int(json.loads(m.data).get('n', 0))
        except (ValueError, AttributeError):
            n = 0
        now = self.now()
        self.announce[name].append((round(now, 2), n))
        track = self.gt.get(name) or []
        if not track:
            return
        rx, ry = track[-1][1], track[-1][2]
        for g in self.scene['guests']:
            st = self._leave.get(g['id'])
            if st is None or st['hold_t'] is not None or not g['leave'].get('on_announce'):
                continue
            spec = g['leave']
            if math.hypot(rx - g['pose'][0], ry - g['pose'][1]) > spec['hear_m']:
                continue
            st['heard'] += 1
            self._event(g['id'], f'heard_{st["heard"]}')
            if st['heard'] >= spec['on_announce']:
                st['hold_t'] = now

    # ---- 손님 비키기 ----
    def _event(self, gid, event):
        self.guest_events.append({'guest': gid, 'event': event, 't': round(self.now(), 2)})

    def step_guests(self, t0):
        """leave 손님: 신호(로봇 접근) 뒤 after_s가 지나면 to까지 speed로 걷게 set_pose를 이어 보낸다."""
        now = self.now()
        for g in self.scene['guests']:
            st = self._leave.get(g['id'])
            if st is None or st['done']:
                continue
            spec = g['leave']
            if st['hold_t'] is None:
                if spec.get('on_announce'):
                    continue            # 알림을 들어야 시계가 선다 (_on_announce)
                near = spec.get('trigger_within_m')
                track = self.gt.get(spec['robot']) or []
                if near is None:
                    st['hold_t'] = t0
                elif track and math.hypot(track[-1][1] - g['pose'][0], track[-1][2] - g['pose'][1]) <= near:
                    st['hold_t'] = now
                    self._event(g['id'], 'robot_near')
                continue
            if now - st['hold_t'] < spec['after_s']:
                continue
            if st['start_t'] is None:
                st['start_t'] = now
                self._event(g['id'], 'leave_start')
            if st['proc'] is not None and st['proc'].poll() is None:
                continue        # 앞 set_pose가 아직 안 끝났다
            if time.monotonic() - st['last_wall'] < LEAVE_STEP_WALL_S:
                continue
            x, y, yaw, end = along([g['pose'][:2]] + spec['to'], (now - st['start_t']) * spec['speed'])
            st['last_wall'] = time.monotonic()
            st['proc'] = self._set_pose(g['id'], x, y, yaw)
            if end:
                st['done'] = True
                self._event(g['id'], 'left')

    def _set_pose(self, name, x, y, yaw):
        if self._gz is None:
            self.get_logger().error('ign/gz 명령이 없어 손님을 옮기지 못한다')
            return None
        req = (f'name: "{name}", position: {{x: {x:.3f}, y: {y:.3f}, z: 0.0}}, '
               f'orientation: {{z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')
        return subprocess.Popen([self._gz, 'service', '-s', f'/world/{WORLD}/set_pose',
                                 '--reqtype', 'ignition.msgs.Pose',
                                 '--reptype', 'ignition.msgs.Boolean', '--timeout', '1000', '--req', req],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # ---- Nav2 목표 ----
    def send_goal(self, r):
        name = r['name']
        g = self.goals.setdefault(name, {'sent_t': None, 'arrived_t': None, 'aborts': 0, 'events': []})
        client = self.nav_clients[name]
        if not client.wait_for_server(timeout_sec=30.0):
            g['events'].append((round(self.now(), 2), 'no_server'))
            return
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        x, y, yaw = r['goal']
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = _quat(yaw)
        if g['sent_t'] is None:
            g['sent_t'] = round(self.now(), 2)
        g['events'].append((round(self.now(), 2), 'sent'))
        client.send_goal_async(msg).add_done_callback(lambda fut, r=r: self._on_accept(r, fut))

    def _on_accept(self, r, fut):
        handle = fut.result()
        g = self.goals[r['name']]
        if not handle.accepted:
            g['events'].append((round(self.now(), 2), 'rejected'))
            g['retry_at'] = self.now() + RETRY_DELAY_S
            return
        handle.get_result_async().add_done_callback(lambda f, r=r: self._on_result(r, f))

    def _on_result(self, r, fut):
        status = fut.result().status
        g = self.goals[r['name']]
        t = round(self.now(), 2)
        if status == GoalStatus.STATUS_SUCCEEDED:
            g['arrived_t'] = t
            g['events'].append((t, 'succeeded'))
        else:
            g['aborts'] += 1
            g['events'].append((t, f'status_{status}'))
            if self.scene.get('retry_on_abort', True):
                g['retry_at'] = self.now() + RETRY_DELAY_S

    # ---- 관제 작업 ----
    def send_task(self, r):
        from amr_msgs.msg import Task
        t = r['task']
        g = self.goals.setdefault(r['name'], {'sent_t': None, 'arrived_t': None, 'aborts': 0, 'events': []})
        t0 = time.monotonic()
        while self.task_pub.get_subscription_count() < 1 and time.monotonic() - t0 < 30.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        msg = Task()
        msg.task_id = f"scene_{r['name']}"
        msg.task_type = {'delivery': Task.TYPE_DELIVERY, 'collect': Task.TYPE_COLLECT,
                         'return': Task.TYPE_RETURN}[t['type']]
        msg.item_type = Task.ITEM_SMALL if t['type'] == 'delivery' else Task.ITEM_NONE
        for key, pose in (('pickup', msg.pickup_pose), ('dropoff', msg.dropoff_pose)):
            if t.get(f'{key}_pose'):
                x, y, yaw = t[f'{key}_pose']
                pose.position.x, pose.position.y = x, y
                pose.orientation.z, pose.orientation.w = _quat(yaw)
        msg.pickup_station_id, msg.dropoff_station_id = t['pickup'], t['dropoff']
        msg.created_time = self.get_clock().now().to_msg()
        self._task_ids[msg.task_id] = r['name']
        g['sent_t'] = round(self.now(), 2)
        g['events'].append((g['sent_t'], 'task_sent'))
        self.task_pub.publish(msg)

    def _on_task(self, m):
        name = self._task_ids.get(m.task_id)
        if name is None:
            return
        g = self.goals[name]
        g.setdefault('runner', m.robot_id)
        if not g['events'] or g['events'][-1][1] != f'{m.robot_id}:{m.phase}:{m.state}':
            g['events'].append((round(self.now(), 2), f'{m.robot_id}:{m.phase}:{m.state}'))
        if m.state == 2 and g['arrived_t'] is None:
            g['arrived_t'] = round(self.now(), 2)
        elif m.state == 3:
            g['aborts'] += 1

    def done(self):
        return all(self.goals.get(r['name'], {}).get('arrived_t') is not None
                   for r in self.scene['robots'] if 'goal' in r or 'task' in r)


def drive(scene: dict) -> dict:
    rclpy.init()
    node = SceneDriver(scene)
    t_wait = time.monotonic()
    while node.now() == 0.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() - t_wait > 60:
            raise RuntimeError('시계(/clock)가 오지 않음')
    t0 = node.now()
    wall0 = time.monotonic()
    pending = [r for r in scene['robots'] if 'goal' in r or 'task' in r]
    ended_by, tail_until = 'time_limit', None
    while node.now() - t0 < scene['time_limit_s']:
        rclpy.spin_once(node, timeout_sec=0.05)
        node.step_guests(t0)
        el = node.now() - t0
        for r in list(pending):
            if el >= r.get('goal_at_s', 0.0):
                (node.send_task if 'task' in r else node.send_goal)(r)
                pending.remove(r)
        for r in scene['robots']:
            g = node.goals.get(r['name'])
            if g and g.get('retry_at') is not None and node.now() >= g['retry_at'] and g['arrived_t'] is None:
                g['retry_at'] = None
                node.send_goal(r)
        if not pending and node.done():
            if tail_until is None:
                tail_until = node.now() + TAIL_S
            elif node.now() >= tail_until:
                ended_by = 'all_arrived'
                break
    rec = {'start_t': round(t0, 2), 'end_t': round(node.now(), 2), 'sim_s': node.now() - t0,
           'wall_s': round(time.monotonic() - wall0, 1), 'ended_by': ended_by,
           'gt': node.gt, 'guests': node.guests, 'safety': node.safety, 'goals': node.goals,
           'zone': node.zone, 'stop_reason': node.stop_reason, 'guest_events': node.guest_events,
           'announce': node.announce}
    if scene.get('fleet'):
        rec['fleet_events'] = node.fleet_events
    rec['rtf'] = round(rec['sim_s'] / rec['wall_s'], 3) if rec['wall_s'] > 0 else None
    node.destroy_node()
    rclpy.try_shutdown()
    return rec
