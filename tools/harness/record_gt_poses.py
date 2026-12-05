#!/usr/bin/env python3
"""손님·로봇의 실제 위치(Gazebo GT)를 시뮬레이션 시각으로 gt_poses.jsonl에 남긴다. 하네스 시나리오의 프로세스로 띄운다
(SIGINT로 끝난다). 영상 편집 키트가 녹화를 Gazebo에 다시 놓고 찍을 때 쓴다 (rosbag에는 손님 위치가 없다).

    python3 tools/harness/record_gt_poses.py --out <실행 폴더>/gt_poses.jsonl --rate 10

토픽: /dynamic_obstacles/<id>/ground_truth/odom (손님·직원, 50 Hz, id = Gazebo 모델 이름)
      /amr_NN/ground_truth/odom (로봇, 100 Hz)
      /realism/staff/<id>/ground_truth/odom (판 월드 realism staff의 매장·퇴식구 직원, 10 Hz. 충돌체 없는 겉모습 모델이라
      물리 위치가 없어 fleet_handoff_system 플러그인이 대본 자리를 낸다, 12/5 — 로봇↔직원 거리 재기). 프레임은 Gazebo 월드다 (식당은 지도 원점이 [0, 0, 0]이라 지도와 같다).
줄마다 {"t": 기록 시각, "robots": {id: [x, y, yaw, 위치 시각, z]}, "guests": {...}, "staff": {...}} (시각은 시뮬레이션 s).
"staff"는 직원이 있을 때만 붙는다 (예전 줄 모양 그대로 읽힘). 직원 z는 손 뻗을 때 몸을 내린 값(-0.07)이다.
- 위치 시각은 메시지에 찍힌 시각이다. 처리가 밀려 옛 위치가 들어와도 읽는 쪽이 그 시각으로 보간하면 된다.
- 토픽마다 마지막 1개만 받는다 (밀린 메시지를 쌓지 않는다).
- 늦게 뜬 손님·로봇은 2 s마다 토픽을 찾아 붙는다. 줄마다 flush하므로 끊겨도 그때까지는 남는다.
"""

import argparse
import json
import math
import re
import sys

GUEST = re.compile(r'^/dynamic_obstacles/([^/]+)/ground_truth/odom$')
ROBOT = re.compile(r'^/(amr_\d\d)/ground_truth/odom$')
STAFF = re.compile(r'^/realism/staff/([^/]+)/ground_truth/odom$')


def classify(topic: str):
    """토픽 이름 → ('robots' | 'guests' | 'staff', id). 기록할 토픽이 아니면 None."""
    m = ROBOT.match(topic)
    if m:
        return 'robots', m.group(1)
    m = STAFF.match(topic)
    if m:
        return 'staff', m.group(1)
    m = GUEST.match(topic)
    if m:
        return 'guests', m.group(1)
    return None


def yaw_of(x: float, y: float, z: float, w: float) -> float:
    """쿼터니언 → z축 회전각 (rad)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pose_line(t: float, poses: dict) -> str:
    """한 줄 JSON. poses = {'robots': {id: (x, y, yaw, 위치 시각, z)}, 'guests': {...}, 'staff': {...}}
    (z는 손님 떠오름 확인용, 12/3). 'staff'는 비어 있으면 줄에 넣지 않는다"""
    def r3(d):
        return {k: [round(v, 3) for v in d[k]] for k in sorted(d)}
    out = {'t': round(t, 3), 'robots': r3(poses['robots']), 'guests': r3(poses['guests'])}
    if poses.get('staff'):
        out['staff'] = r3(poses['staff'])
    return json.dumps(out, separators=(',', ':'))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='손님·로봇·직원 실제 위치 기록 (영상 재생·거리 재기용)')
    ap.add_argument('--out', required=True, help='gt_poses.jsonl 경로')
    ap.add_argument('--rate', type=float, default=10.0, help='기록 주기 (Hz, 시뮬레이션 시각)')
    args = ap.parse_args(argv)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile

    class Recorder(Node):

        def __init__(self):
            super().__init__('gt_pose_recorder',
                             parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            self.f = open(args.out, 'w', encoding='utf-8')
            self.poses = {'robots': {}, 'guests': {}, 'staff': {}}
            self.topics = set()
            self.lines = 0
            self.last_t = -1.0
            self.create_timer(2.0, self.discover)
            self.create_timer(1.0 / args.rate, self.write)   # 노드 시계 = 시뮬레이션 시각
            self.discover()

        def discover(self):
            for name, types in self.get_topic_names_and_types():
                kind = classify(name)
                if kind is None or name in self.topics or 'nav_msgs/msg/Odometry' not in types:
                    continue
                self.topics.add(name)
                self.create_subscription(Odometry, name, lambda msg, k=kind: self.on_odom(k, msg), QoSProfile(depth=1))

        def on_odom(self, kind, msg):
            p, q, s = msg.pose.pose.position, msg.pose.pose.orientation, msg.header.stamp
            self.poses[kind[0]][kind[1]] = (p.x, p.y, yaw_of(q.x, q.y, q.z, q.w), s.sec + s.nanosec * 1e-9, round(p.z, 3))

        def write(self):
            t = self.get_clock().now().nanoseconds * 1e-9
            if t <= 0.0 or t <= self.last_t or not (self.poses['robots'] or self.poses['guests']):
                return                                       # 시계 전·멈춤·아직 아무것도 못 받음
            self.last_t = t
            self.f.write(pose_line(t, self.poses) + '\n')
            self.f.flush()
            self.lines += 1

        def close(self):
            self.f.close()
            print(f'gt_poses: {self.lines}줄, 로봇 {len(self.poses["robots"])}대, '
                  f'손님·직원 {len(self.poses["guests"])}명, 판 월드 직원 {len(self.poses["staff"])}명 → {args.out}', flush=True)

    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                                 # 하네스가 SIGINT로 끝낸다 (stop_first)
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
