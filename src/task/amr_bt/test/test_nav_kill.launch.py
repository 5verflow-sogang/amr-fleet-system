"""Nav2가 응답 없이 두 번 잇따르면 amr_bt가 자기 nav2_container 프로세스를 SIGKILL하는지 (launch_testing, 12/5).

진짜 Nav2 대신: navigate_to_pose 가짜 서버(이 테스트 노드, 목표를 받고 피드백 없이 섬) + 명령줄만 nav2_container처럼 생긴
잠자는 프로세스 둘(/amr_01 것과 이름이 비슷한 /amr_010 것). /amr_01 것만 끊겨야 하고, 첫 번째 응답 없음에서는 안 끊긴다.
끊긴 뒤 일하던 서버가 목표를 거절하면(다시 뜬 Nav2가 활성화 못 함) 그것도 응답 없음으로 친다.
끊긴 뒤 다시 띄우는 것은 launch respawn 몫이라 여기서는 안 본다 (amr_bringup test_nav2_respawn_live.py).
"""

import itertools
import os
import threading
import time
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from amr_msgs.msg import ErrorInfo, RobotState, Task, TaskAssignment, TaskAssignmentAck, TaskStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy

# amr_bt 패키지 도메인 (test_bt_actions.launch.py와 같은 11, ctest는 패키지 안에서 차례로 돈다)
os.environ['ROS_DOMAIN_ID'] = '11'

ROBOT = 'amr_01'
ASSIGNMENT_IDS = itertools.count(1000)
SLEEPER = 'import time; time.sleep(600)'


def fake_container(ns):
    return launch.actions.ExecuteProcess(
        cmd=['python3', '-c', SLEEPER, '--ros-args', '-r', '__node:=nav2_container', '-r', f'__ns:=/{ns}'],
        name=f'fake_nav2_container_{ns}')


@pytest.mark.launch_test
def generate_test_description():
    bt = launch_ros.actions.Node(
        package='amr_bt', executable='amr_bt_node', namespace=ROBOT,
        parameters=[{
            'use_sim_time': False, 'use_nav2': True, 'use_docking': False,
            'server_wait_s': 5.0, 'resume_hold_s': 0.3,
            'nav_progress_timeout_s': 1.5, 'nav_fault_hold_s': 3.0, 'nav_fault_hold_max_s': 6.0,
            'nav_kill_on_hang_n': 2,
        }])
    return launch.LaunchDescription([
        fake_container(ROBOT), fake_container('amr_010'), bt, launch_testing.actions.ReadyToTest()]), {'bt': bt}


def pids_of(ns):
    """명령줄에 __node:=nav2_container와 __ns:=/<ns>가 토큰으로 있는 살아 있는 프로세스."""
    found = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            with open(f'/proc/{name}/cmdline', 'rb') as f:
                args = f.read().split(b'\0')
            with open(f'/proc/{name}/stat') as f:
                state = f.read().rsplit(')', 1)[1].split()[0]
        except OSError:
            continue
        if state != 'Z' and b'__node:=nav2_container' in args and f'__ns:=/{ns}'.encode() in args:
            found.append(int(name))
    return found


class TestNavKill(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_nav_kill')
        cls.goals = 0
        cls.mode = 'ok'     # ok: 바로 성공 / hang: 받고 섬 / reject: 거절
        group = ReentrantCallbackGroup()
        ActionServer(
            cls.node, NavigateToPose, f'/{ROBOT}/navigate_to_pose', cls.execute_hang,
            goal_callback=lambda _: GoalResponse.REJECT if cls.mode == 'reject' else GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cls.statuses = []
        cls.node.create_subscription(TaskStatus, '/fleet/task_status', cls.statuses.append, qos)
        cls.acks = []
        cls.node.create_subscription(TaskAssignmentAck, '/fleet/task_assignment_acks', cls.acks.append, qos)
        cls.states = []
        cls.node.create_subscription(RobotState, '/fleet/robot_states', cls.states.append, qos)
        cls.assign_pub = cls.node.create_publisher(TaskAssignment, '/fleet/task_assignments', qos)
        cls.executor = MultiThreadedExecutor(num_threads=4)
        cls.executor.add_node(cls.node)
        threading.Thread(target=cls.executor.spin, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def execute_hang(cls, goal_handle):
        # 목표를 받고 피드백·결과 없이 선다 (굳은 bt_navigator). 취소되면 끝낸다
        cls.goals += 1
        if cls.mode == 'ok':
            time.sleep(0.2)
            goal_handle.succeed()
            return NavigateToPose.Result()
        while not goal_handle.is_cancel_requested:
            time.sleep(0.02)
        goal_handle.canceled()
        return NavigateToPose.Result()

    def wait_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(0.05)
        return condition()

    def assign(self, task_id):
        task = Task()
        task.task_id = task_id
        task.task_type = Task.TYPE_RETURN
        task.dropoff_station_id = 'wait_1'
        task.dropoff_pose.position.x = 1.0
        task.dropoff_pose.orientation.w = 1.0
        msg = TaskAssignment()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.assignment_id = next(ASSIGNMENT_IDS)
        msg.robot_id = ROBOT
        msg.action = TaskAssignment.ACTION_ASSIGN
        msg.task = task
        self.assertTrue(self.wait_until(lambda: self.assign_pub.get_subscription_count() > 0, 20.0))
        for _ in range(10):
            self.assign_pub.publish(msg)
            if self.wait_until(lambda: any(a.assignment_id == msg.assignment_id for a in self.acks), 1.0):
                return
        self.fail(f'{task_id} Ack 없음')

    def final(self, task_id, timeout):
        def done():
            return [s for s in self.statuses if s.task_id == task_id
                    and s.state in (TaskStatus.STATE_COMPLETED, TaskStatus.STATE_FAILED)]
        self.assertTrue(self.wait_until(lambda: bool(done()), timeout), f'{task_id} 끝나지 않음')
        return done()[0]

    def idle(self, timeout):
        return self.wait_until(lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_IDLE, timeout)

    def test_second_hang_kills_only_own_container(self, proc_output):
        self.assertTrue(self.wait_until(lambda: len(pids_of(ROBOT)) == 1 and len(pids_of('amr_010')) == 1, 10.0))
        decoy = pids_of('amr_010')
        self.assertTrue(self.idle(15.0))
        self.assign('k0')                        # 한 번은 일한 서버 (기동 중 거절과 가르는 기준)
        self.assertEqual(self.final('k0', 10.0).state, TaskStatus.STATE_COMPLETED)
        type(self).mode = 'hang'
        self.assign('k1')
        self.assertEqual(self.final('k1', 10.0).error.code, ErrorInfo.NAV_TIMEOUT)
        # 한 번은 부하 순간일 수 있다: 아직 안 끊는다
        time.sleep(0.5)
        self.assertEqual(len(pids_of(ROBOT)), 1)
        self.assertTrue(self.idle(8.0))            # nav_fault_hold_s 3 s 뒤 다시 받는다
        self.assign('k2')
        self.assertEqual(self.final('k2', 10.0).error.code, ErrorInfo.NAV_TIMEOUT)
        self.assertTrue(self.wait_until(lambda: not pids_of(ROBOT), 3.0), 'amr_01 nav2_container가 안 끊김')
        self.assertEqual(pids_of('amr_010'), decoy)   # 이름이 비슷한 다른 로봇 것은 그대로
        proc_output.assertWaitFor('nav2_container pid', timeout=5.0)
        # 끊은 뒤에는 쉬는 시간이 처음 값(3 s, 새 Nav2가 뜰 시간)부터 다시 잰다 - 두 배(6 s)가 아니다
        self.assertTrue(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_ERROR, 2.0))
        err = time.monotonic()
        self.assertTrue(self.idle(6.0))
        self.assertLess(time.monotonic() - err, 5.0)
        # 다시 뜬 Nav2가 목표를 거절하기만 하면(활성화 실패) 그것도 응답 없음: MODE_ERROR로 빠진다
        type(self).mode = 'reject'
        self.assign('k3')
        last = self.final('k3', 10.0)
        self.assertEqual(last.error.code, ErrorInfo.NAV_TIMEOUT)
        # 첫 시도의 거절이 응답 없음으로 세어져 MoveTo 재시도는 바로 'not responding'으로 끝난다 (요약 글엔 거절이 안 남음)
        self.assertIn('not responding', last.error.message)
        self.assertTrue(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_ERROR, 2.0))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info, bt):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15], process=bt)
