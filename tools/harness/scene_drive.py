"""장면 주행 (scene.py drive가 부른다, rclpy 필요): 목표를 보내고 정답 위치·손님·안전 상태를 기록한다.

목표를 가진 로봇이 모두 도착하면 2 s(시뮬) 더 보고 끝낸다. 못 끝내면 time_limit_s(시뮬)에서 끊는다.
Nav2가 목표를 포기(ABORTED)하면 retry_on_abort면 1 s 뒤 같은 목표를 다시 보낸다 (BT가 작업을 이어가는 것과 비슷하게,
전체 측정에서 갇힌 로봇은 같은 자리로 계속 다시 갔다). 판정은 scene.py judge가 이 기록으로 한다.
"""

from __future__ import annotations

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy

# 기록 간격 [시뮬 s] (정답 위치 100 Hz를 솎는다)
SAMPLE_DT = 0.1
TAIL_S = 2.0
RETRY_DELAY_S = 1.0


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
           'gt': node.gt, 'guests': node.guests, 'safety': node.safety, 'goals': node.goals}
    rec['rtf'] = round(rec['sim_s'] / rec['wall_s'], 3) if rec['wall_s'] > 0 else None
    node.destroy_node()
    rclpy.try_shutdown()
    return rec
