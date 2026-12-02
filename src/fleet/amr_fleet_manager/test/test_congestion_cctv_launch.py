"""혼잡도 노드 source:=cctv (launch_testing): 카메라 묶음으로 세고, 시야 밖·끊김·invalid는 unknown, 정답 위치는 안 쓴다.

BT02(0명과 unknown 구분), BT04(카메라 stale·미관측 구역), BT07(cctv 모드에 정답 위치만 들어옴)을 노드에서 본다.
"""

import os
import tempfile
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from amr_msgs.msg import CctvPeople, CctvPerson, ZoneCongestionArray
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nav_msgs.msg import Odometry

ZONES = """zones:
  - {id: line, area: [0.0, 4.0, 0.0, 1.0], capacity: 2}
  - {id: hall, area: [4.0, 6.0, 0.0, 1.0], capacity: 1}
"""
OBSTACLES = """obstacles:
  - {id: guest_a}
"""
# 카메라 cam은 line만 본다 (hall은 시야 밖 → 늘 unknown)
COVERAGE = """cameras:
  cam: [[-1.0, -1.0], [4.0, -1.0], [4.0, 2.0], [-1.0, 2.0]]
"""


@pytest.mark.launch_test
def generate_test_description():
    tmp = tempfile.mkdtemp()
    paths = {}
    for name, text in (('zones', ZONES), ('obstacles', OBSTACLES), ('coverage', COVERAGE)):
        paths[name] = os.path.join(tmp, f'{name}.yaml')
        with open(paths[name], 'w', encoding='utf-8') as f:
            f.write(text)
    node = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_fleet_manager'), 'launch', 'congestion.launch.py')),
        # 손님 파일을 줘도 cctv 모드는 정답 위치를 구독하지 않는다
        launch_arguments={'zones_file': paths['zones'], 'obstacles_file': paths['obstacles'],
                          'coverage_file': paths['coverage'], 'source': 'cctv', 'map_origin_in_world': '[0, 0, 0]',
                          'use_sim_time': 'false'}.items(),
    )
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class TestCongestionCctv(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_congestion_cctv')
        self.got = {'congestion': [], 'health': []}
        self.node.create_subscription(ZoneCongestionArray, '/fleet/congestion',
                                      lambda m: self.got['congestion'].append(m), 10)
        self.node.create_subscription(DiagnosticArray, '/fleet/congestion_health',
                                      lambda m: self.got['health'].append(m), 10)
        self.cctv = self.node.create_publisher(CctvPeople, '/fleet/cctv_people', 10)
        self.gt = self.node.create_publisher(Odometry, '/dynamic_obstacles/guest_a/ground_truth/odom', 10)

    def tearDown(self):
        self.node.destroy_node()

    def batch(self, people, valid=True):
        m = CctvPeople(camera_id='cam', valid=valid)
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'map'
        for i, (x, y) in enumerate(people):
            p = CctvPerson(camera_id='cam', track_id=i, confidence=0.9)
            p.position.x, p.position.y = x, y
            m.people.append(p)
        return m

    def spin_until(self, publish, check, timeout=12.0):
        """check가 맞는 혼잡도와, 같은 틱(같은 stamp)의 상태 메시지까지 받을 때까지. 둘은 다른 토픽이라 따로 도착한다."""
        end = time.time() + timeout
        while time.time() < end:
            publish()
            rclpy.spin_once(self.node, timeout_sec=0.1)
            last = self.got['congestion'][-1] if self.got['congestion'] else None
            same_tick = last and self.got['health'] and self.got['health'][-1].header.stamp == last.header.stamp
            if same_tick and check(last):
                return last
        self.fail(f'조건을 못 맞춤. 마지막: {self.got["congestion"][-1] if self.got["congestion"] else None}')

    def health(self):
        last = self.got['health'][-1]
        return {s.name: s.message for s in last.status}

    def health_values(self, name):
        return {kv.key: kv.value for s in self.got['health'][-1].status if s.name == name for kv in s.values}

    def test_cctv_counts_unknown_and_ignores_ground_truth(self):
        gt = Odometry()
        gt.pose.pose.position.x, gt.pose.pose.position.y = 5.0, 0.5   # hall 안 (정답 위치) - 세면 안 된다

        # 정상 묶음 2명 → line 정원. hall은 시야 밖이라 unknown 0.7 (정답 위치 손님은 세지 않는다)
        def two():
            self.cctv.publish(self.batch([(1.0, 0.5), (3.0, 0.5)]))
            self.gt.publish(gt)

        msg = self.spin_until(two, lambda m: m.zones[0].value > 0.95)
        line, hall = msg.zones
        # unknown 구역 사람 수는 보수 값에 맞춘 추정 인원 (0.7 × 정원 1 → 1명, "혼잡 0명"이 아니다). 실제로 본 수는 상태 토픽
        self.assertEqual((line.people_count, hall.people_count), (2, 1))
        self.assertAlmostEqual(hall.value, 0.7, places=5)
        self.assertEqual(self.health()['congestion/zone/hall'], 'unknown')
        self.assertEqual(self.health_values('congestion/zone/hall')['seen_count'], '0')
        self.assertEqual(self.health()['congestion/zone/line'], 'valid')
        self.assertEqual(self.health()['congestion/camera/cam'], 'ok')

        # 정상 0명 → 0 (unknown이 아니다)
        msg = self.spin_until(lambda: self.cctv.publish(self.batch([])), lambda m: m.zones[0].value < 0.05)
        self.assertEqual(self.health()['congestion/zone/line'], 'valid')

        # valid=false → unknown: 0명으로 세지 않고 바로 0.7
        msg = self.spin_until(lambda: self.cctv.publish(self.batch([], valid=False)),
                              lambda m: abs(m.zones[0].value - 0.7) < 1e-5)
        self.assertEqual(self.health()['congestion/camera/cam'], 'invalid')

        # 정상으로 돌아온 뒤 묶음이 끊기면(stale 2 s) 다시 unknown
        self.spin_until(lambda: self.cctv.publish(self.batch([])), lambda m: m.zones[0].value < 0.05)
        msg = self.spin_until(lambda: self.gt.publish(gt), lambda m: abs(m.zones[0].value - 0.7) < 1e-5)
        self.assertEqual(self.health()['congestion/camera/cam'], 'stale')
