"""amr_bt_node 사람과 주고받기 (handoff_confirm) - 실제 노드, 자리채움 이동·도킹 (launch_testing).

params_file 쉼표 목록으로 amr_bt_handoff.yaml을 얹고(실제 launch 파일), 시간만 짧게 덮는다:
- 싣기에서 사람 신호를 기다린다 (2 s 머묾으로 떠나지 않는다). 다른 로봇·다른 작업·다른 단계 신호는 무시한다
- 맞는 신호(/fleet/handoff_done, 중계 prefix와 상관없이 원본 토픽)를 받으면 handoff_leave_s 뒤 출발한다
- 내리기에서 handoff_timeout_s 넘게 신호가 없으면 IN_PROGRESS + TASK_TIMEOUT(직원 호출) 한 번, 떠나지 않는다
- 그 뒤 신호를 받으면 끝낸다
"""

import itertools
import json
import os
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from amr_msgs.msg import ErrorInfo, Task, TaskAssignment, TaskAssignmentAck, TaskStatus
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

# amr_bt 패키지 도메인 (test_bt_actions.launch.py와 같다, .github/workflows/ci.yml 번호 표). 로봇 이름을 달리해 섞이지 않게 한다
os.environ['ROS_DOMAIN_ID'] = '11'

ROBOT = 'amr_07'
IDS = itertools.count(1)
TIMEOUT_S = 4.0
LEAVE_S = 0.5


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory('amr_bt')
    # 실제 launch 파일 + 쉼표 목록 (시작 배터리 파일 + 주고받기 켬). 시간 값만 config 파일로 하나 더 얹는다
    override = '/tmp/amr_bt_handoff_test.yaml'
    with open(override, 'w', encoding='utf-8') as f:
        f.write('/**:\n  ros__parameters:\n'
                f'    handoff_timeout_s: {TIMEOUT_S}\n    handoff_leave_s: {LEAVE_S}\n'
                '    stub_move_s: 0.5\n    stub_dock_s: 0.2\n    dwell_s: 0.3\n')
    bt = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'amr_bt.launch.py')),
        launch_arguments={'namespace': ROBOT, 'use_sim_time': 'false', 'relayed': 'false',
                          'params_file': f'amr_bt_battery_demo_s3.yaml,amr_bt_handoff.yaml,{override}'}.items())
    return launch.LaunchDescription([bt, launch_testing.actions.ReadyToTest()])


class TestHandoff(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_handoff')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cls.statuses = []
        cls.node.create_subscription(TaskStatus, '/fleet/task_status', cls.statuses.append, qos)
        cls.acks = []
        cls.node.create_subscription(TaskAssignmentAck, '/fleet/task_assignment_acks', cls.acks.append, qos)
        cls.assign_pub = cls.node.create_publisher(TaskAssignment, '/fleet/task_assignments', qos)
        cls.handoff_pub = cls.node.create_publisher(String, '/fleet/handoff_done', qos)
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.spin = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(0.05)
        return condition()

    def assign(self, task_id):
        msg = TaskAssignment()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.assignment_id = next(IDS)
        msg.robot_id = ROBOT
        msg.action = TaskAssignment.ACTION_ASSIGN
        msg.task = Task(task_id=task_id, task_type=Task.TYPE_DELIVERY, pickup_station_id='stall_1',
                        dropoff_station_id='t05')
        self.assertTrue(self.wait_until(lambda: self.assign_pub.get_subscription_count() > 0, 20.0))
        for _ in range(10):
            self.assign_pub.publish(msg)
            if self.wait_until(lambda: any(a.assignment_id == msg.assignment_id for a in self.acks), 1.0):
                return
        self.fail(f'{task_id} Ack 없음')

    def signal(self, task_id, phase, robot=ROBOT, by='staff'):
        self.assertTrue(self.wait_until(lambda: self.handoff_pub.get_subscription_count() > 0, 10.0),
                        '로봇이 /fleet/handoff_done을 구독하지 않음 (handoff_confirm이 안 실림?)')
        self.handoff_pub.publish(String(data=json.dumps(
            {'robot_id': robot, 'task_id': task_id, 'phase': phase, 'by': by, 'station': 'x'})))

    def mine(self, task_id):
        return [s for s in self.statuses if s.task_id == task_id]

    def phase_now(self, task_id):
        got = [s for s in self.mine(task_id) if s.state == TaskStatus.STATE_IN_PROGRESS]
        return got[-1].phase if got else ''

    def stamp_of(self, task_id, phase):
        got = [s for s in self.mine(task_id) if s.state == TaskStatus.STATE_IN_PROGRESS and s.phase == phase]
        return got[0].header.stamp.sec + got[0].header.stamp.nanosec * 1e-9 if got else None

    def test_waits_for_people_and_calls_staff_once(self):
        self.assign('h1')
        self.assertTrue(self.wait_until(lambda: self.phase_now('h1') == 'loading', 15.0), self.mine('h1'))
        # 다른 로봇·다른 작업·다른 단계 신호는 싣기를 끝내지 않는다. 신호 없이 dwell_s(0.3 s)보다 오래 서 있다
        self.signal('h1', 'loading', robot='amr_01')
        self.signal('other', 'loading')
        self.signal('h1', 'unloading', by='guest')        # 손님이 미리 누른 내리기 신호 - 로봇이 남겨 두었다가 테이블에서 쓴다
        time.sleep(2.0)
        self.assertEqual(self.phase_now('h1'), 'loading')
        sent = time.time()
        self.signal('h1', 'loading')
        self.assertTrue(self.wait_until(lambda: self.phase_now('h1') == 'move_to_dropoff', 5.0))
        left = self.stamp_of('h1', 'move_to_dropoff')
        self.assertGreaterEqual(left - sent, LEAVE_S - 0.2)
        # 내리기 신호는 미리 왔으므로 닿은 뒤 LEAVE_S 뒤 끝난다
        self.assertTrue(self.wait_until(lambda: any(s.state == TaskStatus.STATE_COMPLETED for s in self.mine('h1')),
                                        10.0), self.mine('h1'))

    def test_timeout_calls_staff_once_and_keeps_waiting(self):
        self.assign('h2')
        self.assertTrue(self.wait_until(lambda: self.phase_now('h2') == 'loading', 15.0))
        self.signal('h2', 'loading')
        self.assertTrue(self.wait_until(lambda: self.phase_now('h2') == 'unloading', 10.0))
        # 신호 없이 TIMEOUT_S 넘김 → 직원 호출 한 번, 떠나지 않는다
        time.sleep(TIMEOUT_S * 2 + 1.0)
        calls = [s for s in self.mine('h2') if s.state == TaskStatus.STATE_IN_PROGRESS
                 and s.error.code == ErrorInfo.TASK_TIMEOUT]
        self.assertEqual(len(calls), 1, [(s.phase, s.error.code) for s in self.mine('h2')])
        self.assertEqual(calls[0].phase, 'unloading')
        self.assertFalse(any(s.state in (TaskStatus.STATE_COMPLETED, TaskStatus.STATE_FAILED) for s in self.mine('h2')))
        self.signal('h2', 'unloading', by='guest')
        self.assertTrue(self.wait_until(lambda: any(s.state == TaskStatus.STATE_COMPLETED for s in self.mine('h2')),
                                        5.0))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
