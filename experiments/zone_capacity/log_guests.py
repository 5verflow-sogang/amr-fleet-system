#!/usr/bin/env python3
"""손님 정답 위치를 2 Hz로 CSV에 남긴다 (zone_pass 시나리오, 구역 안 실제 인원 계산용).

    python3 log_guests.py --guests <손님 yaml> --out <guests.csv> --ros-args -p use_sim_time:=true

열: time(노드 시계 = 시뮬레이션 s, nav_kpi gt_track.csv와 같은 시계), id, x, y (world = 식당 map)
"""

import argparse
import csv
import sys
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node


class GuestLog(Node):

    def __init__(self, ids, out: Path):
        super().__init__('zone_guest_log')
        self._pos = {}
        out.parent.mkdir(parents=True, exist_ok=True)
        self._file = out.open('w', newline='')
        self._csv = csv.writer(self._file)
        self._csv.writerow(['time', 'id', 'x', 'y'])
        for oid in ids:
            self.create_subscription(Odometry, f'/dynamic_obstacles/{oid}/ground_truth/odom',
                                     lambda m, oid=oid: self._pos.__setitem__(
                                         oid, (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
        self.create_timer(0.5, self._tick)

    def _tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        for oid, (x, y) in self._pos.items():
            self._csv.writerow([f'{t:.2f}', oid, f'{x:.3f}', f'{y:.3f}'])
        self._file.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--guests', required=True)
    ap.add_argument('--out', required=True)
    a, ros_args = ap.parse_known_args()
    ids = [str(o['id']) for o in (yaml.safe_load(Path(a.guests).read_text()) or {}).get('obstacles') or []]
    rclpy.init(args=ros_args)
    node = GuestLog(ids, Path(a.out))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
