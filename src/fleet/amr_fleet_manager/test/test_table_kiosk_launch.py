"""테이블 키오스크 노드 + Fleet 서버 + 식당 가짜 로봇 2대 (launch_testing).

손님이 t05 키오스크에서 한식·카페를 주문하고 t11에서 빈 그릇 회수를 부르면:
- 주문은 조리(cook_s 2 s) 뒤에 작업이 나가고 화면에 '조리 중'이 먼저 보인다
- 매장마다 배달 작업(kiosk_t05_<주문>_stall_1 등)이 map 좌표로 나가 관제가 배정하고, 가짜 로봇이 끝낸다
- /kiosk/status에서 t05 두 품목·t11 회수가 'done'이 된다 (단계가 앞으로만 간다)
- 같은 request_id를 다시 보내도 작업이 더 나가지 않는다
"""

import json
import os
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from amr_msgs.msg import Task
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

ORDER = ('cooking', 'received', 'assigned', 'loading', 'coming', 'arrived', 'done')


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('amr_fleet_manager')
    server = launch_ros.actions.Node(
        package='amr_fleet_manager', executable='fleet_manager',
        parameters=[{'assignment.algorithm': 'hungarian'}])
    robots = [launch_ros.actions.Node(
        package='amr_fleet_manager', executable='fake_robot', namespace=rid,
        parameters=[{'robot_id': rid, 'start_xy': xy, 'speed_mps': 4.0, 'dwell_s': 0.3}])
        for rid, xy in (('amr_01', [6.9, 5.2]), ('amr_02', [8.0, 5.2]))]
    # 실제 launch 파일 (기본 = 식당 stations·kiosk 설정, map = world). 조리는 2 s로 줄인다 (설정 파일은 30 s)
    kiosk = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'table_kiosk.launch.py')),
        launch_arguments={'cook_s': '2.0'}.items())
    return launch.LaunchDescription([server, *robots, kiosk, launch_testing.actions.ReadyToTest()])


class TestTableKiosk(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_table_kiosk')

    def tearDown(self):
        self.node.destroy_node()

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not condition():
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return condition()

    def test_order_and_collect_complete(self):
        tasks, snaps = [], []
        self.node.create_subscription(
            Task, '/fleet/task_requests', lambda m: tasks.append(m) if m.task_id.startswith('kiosk_') else None, 50)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, '/kiosk/status', lambda m: snaps.append(json.loads(m.data)), latched)
        pub = self.node.create_publisher(String, '/kiosk/requests', 10)

        # 키오스크가 관제 서버를 찾았다고 알릴 때까지 (그 전 주문은 server_unavailable로 돌려준다)
        self.assertTrue(self.spin_until(lambda: snaps and snaps[-1]['server'], 30.0), '키오스크가 서버를 못 찾음')
        self.assertTrue(self.spin_until(lambda: pub.get_subscription_count() > 0, 10.0))

        def send(req):
            pub.publish(String(data=json.dumps(req)))

        send({'request_id': 'a1', 'table': 't05', 'kind': 'order', 'stalls': ['stall_1', 'stall_4']})
        send({'request_id': 'a1', 'table': 't05', 'kind': 'order', 'stalls': ['stall_1', 'stall_4']})   # 두 번 눌림
        send({'request_id': 'b1', 'table': 't11', 'kind': 'collect'})
        send({'request_id': 'z1', 'table': 't99', 'kind': 'order', 'stalls': ['stall_1']})

        def items(table):
            s = snaps[-1] if snaps else {}
            return [(o['kind'], i) for o in s.get('tables', {}).get(table, {}).get('orders', []) for i in o['items']]

        def all_done():
            got = items('t05') + items('t11')
            return len(got) == 3 and all(i['stage'] == 'done' for _, i in got)

        self.assertTrue(self.spin_until(all_done, 90.0), f'끝나지 않음: {snaps[-1] if snaps else None}')

        # 작업: 주문 2건(매장마다) + 회수 1건, 두 번 눌림·모르는 테이블은 작업 없음
        self.assertEqual(sorted(t.pickup_station_id for t in tasks), ['stall_1', 'stall_4', 't11'])
        by_pickup = {t.pickup_station_id: t for t in tasks}
        self.assertEqual(by_pickup['stall_1'].dropoff_station_id, 't05')
        self.assertEqual(by_pickup['stall_1'].task_type, Task.TYPE_DELIVERY)
        self.assertAlmostEqual(by_pickup['stall_1'].pickup_pose.position.x, -4.5)    # map = world
        self.assertAlmostEqual(by_pickup['stall_1'].dropoff_pose.position.y, 2.9)
        self.assertEqual((by_pickup['t11'].task_type, by_pickup['t11'].dropoff_station_id),
                         (Task.TYPE_COLLECT, 'return_1'))
        self.assertTrue(all(i['robot'] in ('amr_01', 'amr_02') for _, i in items('t05') + items('t11')))

        codes = {(r['request_id'], r['code']) for r in snaps[-1]['results']}
        self.assertIn(('a1', 'accepted'), codes)
        self.assertIn(('a1', 'duplicate'), codes)
        self.assertIn(('b1', 'accepted'), codes)
        self.assertIn(('z1', 'invalid'), codes)

        # 주문 품목은 조리 중부터 시작했다
        first = {i['task_id']: i['stage'] for s in reversed(snaps) for o in s['tables'].get('t05', {}).get('orders', [])
                 for i in o['items']}
        self.assertTrue(first and all(v == 'cooking' for v in first.values()), first)

        # 품목마다 단계가 뒤로 가지 않았다 (1 s 방송 + 요청마다 방송이라 모든 단계가 보이지는 않는다)
        for task_id in [i['task_id'] for _, i in items('t05') + items('t11')]:
            seen = [i['stage'] for s in snaps for o in s['tables'].get(task_id.split('_')[1], {}).get('orders', [])
                    for i in o['items'] if i['task_id'] == task_id]
            ranks = [ORDER.index(x) for x in seen]
            self.assertEqual(ranks, sorted(ranks), f'{task_id} 단계가 뒤로 감: {seen}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
