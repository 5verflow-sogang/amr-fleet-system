"""amr_bt_node를 가짜 Nav2(navigate_to_pose)·도킹(docking/dock) 액션 서버와 함께 띄워 한 사이클을 확인한다 (launch_testing).

작업 수신 → 이동 → 도킹 → 싣기 → 이동 → 도킹 → 내리기 → COMPLETED, 도킹 3회 실패 → FAILED(900번대),
zone_client/state가 waiting이면 Nav2 목표 취소 → 진행 상태로 돌아오면 다시 보냄, Nav2가 목표를 받고 굳으면(피드백 끊김)
nav_progress_timeout_s 뒤 실패 → nav_fault_hold_s 동안 MODE_ERROR. 서버는 이 테스트 노드가 흉내 낸다.
"""

import itertools
import os
import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from amr_msgs.action import Dock
from amr_msgs.msg import ErrorInfo, RobotState, Task, TaskAssignment, TaskAssignmentAck, TaskStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

# 이 테스트만의 ROS 도메인 (11). CI의 colcon test는 패키지 테스트를 병렬로 돌리는데, 같은 도메인이면 동시에 돌던
# amr_fleet_manager 테스트의 가짜 로봇 amr_01이 여기서 보낸 작업 t1을 같이 수행해 단계 목록이 섞였다 (10/16).
# rclpy.init(setUpClass)과 launch가 노드를 띄우기 전에 정해진다. 번호 표는 .github/workflows/ci.yml Test 단계 주석
os.environ['ROS_DOMAIN_ID'] = '11'

ROBOT = 'amr_01'
ASSIGNMENT_IDS = itertools.count(1)
BAD_STATION = 'bad_dock'   # 이 스테이션은 도킹이 항상 실패한다 (FAILED_TO_DETECT_DOCK)


@pytest.mark.launch_test
def generate_test_description():
    bt = launch_ros.actions.Node(
        package='amr_bt', executable='amr_bt_node', namespace=ROBOT,
        parameters=[{
            'use_sim_time': False, 'use_nav2': True, 'use_docking': True,
            'dwell_s': 0.3, 'server_wait_s': 5.0, 'resume_hold_s': 0.3,
            'kidnap_state_stale_s': 3.0,
            # 가짜 Nav2는 0.1 s마다 피드백을 낸다 (진짜 bt_navigator는 BT 한 바퀴마다)
            'nav_progress_timeout_s': 1.5, 'nav_fault_hold_s': 6.0, 'nav_fault_hold_max_s': 12.0,
        }])
    return launch.LaunchDescription([bt, launch_testing.actions.ReadyToTest()])


class FakeServers:
    """가짜 Nav2·도킹 액션 서버. 받은 목표와 취소를 기록한다."""

    def __init__(self, node, nav_node):
        self.node = node
        self.lock = threading.Lock()
        self.nav_goals = []       # (x, y)
        self.nav_canceled = 0
        self.dock_goals = []      # station_id
        self.nav_duration = 0.5
        self.nav_hang = False     # True면 목표를 받고 피드백·결과 없이 멈춘다 (12/4 시연 판 amr_05 nav2_container 굳음)
        group = ReentrantCallbackGroup()
        # Nav2 서버는 따로 노드에 둔다: test_9가 executor에서 노드째 빼고 지운다(spin 중 엔티티만 지우면 경합)
        ActionServer(
            nav_node, NavigateToPose, f'/{ROBOT}/navigate_to_pose', self.execute_nav,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        ActionServer(
            node, Dock, f'/{ROBOT}/docking/dock', self.execute_dock,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)

    def execute_nav(self, goal_handle):
        p = goal_handle.request.pose.pose.position
        with self.lock:
            self.nav_goals.append((round(p.x, 3), round(p.y, 3)))
            duration = self.nav_duration
        end = time.monotonic() + duration
        next_feedback = 0.0
        while time.monotonic() < end or self.nav_hang:
            if goal_handle.is_cancel_requested:
                with self.lock:
                    self.nav_canceled += 1
                goal_handle.canceled()
                return NavigateToPose.Result()
            if not self.nav_hang and time.monotonic() >= next_feedback:
                goal_handle.publish_feedback(NavigateToPose.Feedback())
                next_feedback = time.monotonic() + 0.1
            time.sleep(0.02)
        goal_handle.succeed()
        return NavigateToPose.Result()

    def execute_dock(self, goal_handle):
        station = goal_handle.request.station_id
        with self.lock:
            self.dock_goals.append(station)
            attempt = self.dock_goals.count(station)
        time.sleep(0.2)
        result = Dock.Result()
        result.attempts = attempt
        if station == BAD_STATION:
            result.success = False
            result.error_code = Dock.Result.FAILED_TO_DETECT_DOCK
            result.message = 'no marker'
            goal_handle.abort()
        else:
            result.success = True
            goal_handle.succeed()
        return result


class TestBtActions(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_bt_actions')
        cls.nav_node = rclpy.create_node('fake_nav2')
        cls.servers = FakeServers(cls.node, cls.nav_node)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        cls.statuses = []
        cls.node.create_subscription(TaskStatus, '/fleet/task_status', cls.statuses.append, qos)
        cls.acks = []
        cls.node.create_subscription(TaskAssignmentAck, '/fleet/task_assignment_acks', cls.acks.append, qos)
        cls.states = []
        cls.node.create_subscription(RobotState, '/fleet/robot_states', cls.states.append, qos)
        cls.assign_pub = cls.node.create_publisher(TaskAssignment, '/fleet/task_assignments', qos)
        cls.zone_pub = cls.node.create_publisher(String, f'/{ROBOT}/zone_client/state', 10)
        cls.kidnap_pub = cls.node.create_publisher(String, f'/{ROBOT}/kidnap_recovery/state', 10)
        cls.executor = MultiThreadedExecutor(num_threads=4)
        cls.executor.add_node(cls.node)
        cls.executor.add_node(cls.nav_node)
        cls.spin = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin.start()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        if cls.nav_node is not None:
            cls.nav_node.destroy_node()
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return True
            time.sleep(0.05)
        return condition()

    def assign(self, task_id, task_type, pickup='', dropoff='', pickup_xy=(0.0, 0.0),
               dropoff_xy=(0.0, 0.0), loaded=False):
        task = Task()
        task.task_id = task_id
        task.task_type = task_type
        task.pickup_station_id = pickup
        task.dropoff_station_id = dropoff
        task.pickup_pose.position.x, task.pickup_pose.position.y = pickup_xy
        task.dropoff_pose.position.x, task.dropoff_pose.position.y = dropoff_xy
        task.pickup_pose.orientation.w = task.dropoff_pose.orientation.w = 1.0
        msg = TaskAssignment()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.assignment_id = next(ASSIGNMENT_IDS)
        self.last_assignment_id = msg.assignment_id
        msg.robot_id = ROBOT
        msg.action = TaskAssignment.ACTION_ASSIGN
        msg.task = task
        msg.loaded = loaded
        # 노드가 구독을 붙일 때까지 기다린다
        self.assertTrue(self.wait_until(lambda: self.assign_pub.get_subscription_count() > 0, 20.0))
        # 구독이 보여도 노드 쪽 연결(discovery)이 덜 끝나면 첫 메시지가 버려진다 (volatile).
        # 서버처럼 Ack가 올 때까지 같은 assignment_id로 다시 보낸다. 노드는 중복이면 같은 Ack만 다시 보낸다
        for _ in range(10):
            self.assign_pub.publish(msg)
            if self.wait_until(
                    lambda: any(a.assignment_id == msg.assignment_id for a in self.acks), 1.0):
                return
        self.fail(f'{task_id} Ack 없음')

    def final(self, task_id, timeout):
        def done():
            return [s for s in self.statuses if s.task_id == task_id
                    and s.state in (TaskStatus.STATE_COMPLETED, TaskStatus.STATE_FAILED)]
        self.assertTrue(self.wait_until(lambda: bool(done()), timeout), f'{task_id} 끝나지 않음')
        return done()[0]

    def phases(self, task_id):
        return [s.phase for s in self.statuses
                if s.task_id == task_id and s.state == TaskStatus.STATE_IN_PROGRESS]

    def test_1_delivery_cycle(self):
        self.assign('t1', Task.TYPE_DELIVERY, 'dock_1', 'rack_a1', (1.0, 2.0), (3.0, 4.0))
        last = self.final('t1', 30.0)
        self.assertEqual(last.state, TaskStatus.STATE_COMPLETED)
        self.assertEqual(
            self.phases('t1'),
            ['move_to_pickup', 'docking', 'loading', 'move_to_dropoff', 'docking', 'unloading'])
        with self.servers.lock:
            self.assertEqual(self.servers.nav_goals, [(1.0, 2.0), (3.0, 4.0)])
            self.assertEqual(self.servers.dock_goals, ['dock_1', 'rack_a1'])

    # 서버가 '이미 실음'(TaskAssignment.loaded)이라 하면 픽업(이동·도킹·싣기) 없이 목적지부터 (12/5: amr_bt가 다시 떠
    # 로봇 쪽 기억이 없어도 음식이 두 번 나가지 않게)
    def test_1b_server_loaded_skips_pickup(self):
        with self.servers.lock:
            nav_before = list(self.servers.nav_goals)
        self.assign('t1b', Task.TYPE_DELIVERY, 'dock_1', 'rack_a1', (1.0, 2.0), (3.0, 4.0), loaded=True)
        last = self.final('t1b', 30.0)
        self.assertEqual(last.state, TaskStatus.STATE_COMPLETED)
        self.assertEqual(self.phases('t1b'), ['move_to_dropoff', 'docking', 'unloading'])
        with self.servers.lock:
            self.assertEqual(self.servers.nav_goals[len(nav_before):], [(3.0, 4.0)])

    def test_2_dock_fails_three_times(self):
        self.assign('t2', Task.TYPE_DELIVERY, BAD_STATION, 'rack_a1', (1.0, 0.0), (2.0, 0.0))
        last = self.final('t2', 30.0)
        self.assertEqual(last.state, TaskStatus.STATE_FAILED)
        self.assertEqual(last.phase, 'docking')
        self.assertEqual(last.error.code, Dock.Result.FAILED_TO_DETECT_DOCK)
        self.assertIn('failed 3 times', last.error.message)
        with self.servers.lock:
            self.assertEqual(self.servers.dock_goals.count(BAD_STATION), 3)

    def test_3_zone_waiting_pauses_nav(self):
        with self.servers.lock:
            self.servers.nav_duration = 3.0
            before = len(self.servers.nav_goals)
        self.assign('t3', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(5.0, 0.0))
        self.assertTrue(self.wait_until(lambda: len(self.servers.nav_goals) == before + 1, 10.0))
        time.sleep(0.5)
        self.zone_pub.publish(String(data='waiting'))
        self.assertTrue(self.wait_until(lambda: self.servers.nav_canceled == 1, 5.0), 'Nav2 목표 취소 안 됨')
        time.sleep(1.0)
        self.assertEqual(len(self.servers.nav_goals), before + 1)   # 기다리는 동안 다시 보내지 않는다
        with self.servers.lock:
            self.servers.nav_duration = 0.5
        self.zone_pub.publish(String(data='approaching'))
        last = self.final('t3', 15.0)
        self.assertEqual(last.state, TaskStatus.STATE_COMPLETED)
        self.assertEqual(len(self.servers.nav_goals), before + 2)
        self.assertEqual(last.error.code, ErrorInfo.NONE)

    # zone_client가 후진 안전 한도로 멈춘 상태(failed)면 MODE_ERROR를 내고 새 작업을 거부한다
    def test_4_zone_failed_rejects_tasks(self):
        self.zone_pub.publish(String(data='failed'))
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_ERROR, 5.0))
        self.assign('t4', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        ack_id = self.last_assignment_id
        self.assertTrue(self.wait_until(
            lambda: any(a.assignment_id == ack_id for a in self.acks), 5.0))
        ack = [a for a in self.acks if a.assignment_id == ack_id][0]
        self.assertEqual(ack.result, TaskAssignmentAck.RESULT_REJECTED)
        self.assertEqual(ack.error.code, ErrorInfo.TRAFFIC_BACKING_FAILED)

    # 위치 복구가 failed인 동안도 MODE_ERROR·할당 거부, tracking으로 돌아오면 다시 받는다 (#148)
    def test_5_kidnap_failed_rejects_until_tracking(self):
        # 앞 테스트의 zone failed를 풀고 MODE_IDLE이 된 걸 본 뒤 kidnap failed를 보낸다.
        # 바로 보내면 zone failed의 MODE_ERROR가 남아 있어 아래 할당이 TRAFFIC_BACKING_FAILED로 거부된다
        self.zone_pub.publish(String(data='idle'))
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_IDLE, 5.0))
        self.kidnap_pub.publish(String(data='failed'))
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_ERROR, 5.0))
        self.assign('t5', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        ack_id = self.last_assignment_id
        self.assertTrue(self.wait_until(lambda: any(a.assignment_id == ack_id for a in self.acks), 5.0))
        ack = [a for a in self.acks if a.assignment_id == ack_id][0]
        self.assertEqual(ack.result, TaskAssignmentAck.RESULT_REJECTED)
        self.assertEqual(ack.error.code, ErrorInfo.LOCALIZATION_LOST)
        self.assertIn('localization', ack.error.message)

        self.kidnap_pub.publish(String(data='tracking'))
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_IDLE, 5.0))
        with self.servers.lock:
            self.servers.nav_duration = 0.3
        self.assign('t6', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertEqual(self.final('t6', 15.0).state, TaskStatus.STATE_COMPLETED)

    # 복구 노드가 failed를 낸 뒤 죽으면(상태가 끊기면) kidnap_state_stale_s 뒤 MODE_IDLE로 돌아온다
    def test_6_kidnap_failed_expires_when_silent(self):
        self.kidnap_pub.publish(String(data='failed'))
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_ERROR, 2.0))
        self.assertTrue(self.wait_until(
            lambda: self.states[-1].mode == RobotState.MODE_IDLE, 6.0))

    # 작업 중 위치 복구가 failed가 되면 기다리지 않고 바로 FAILED(LOCALIZATION_LOST)
    def test_7_kidnap_failed_during_task_fails_now(self):
        self.kidnap_pub.publish(String(data='tracking'))
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_IDLE, 5.0))
        with self.servers.lock:
            self.servers.nav_duration = 30.0
            before = len(self.servers.nav_goals)
        self.assign('t7', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertTrue(self.wait_until(lambda: len(self.servers.nav_goals) == before + 1, 10.0))
        sent = time.monotonic()
        self.kidnap_pub.publish(String(data='failed'))
        last = self.final('t7', 10.0)
        self.assertLess(time.monotonic() - sent, 5.0)
        self.assertEqual(last.state, TaskStatus.STATE_FAILED)
        self.assertEqual(last.error.code, ErrorInfo.LOCALIZATION_LOST)
        self.kidnap_pub.publish(String(data='tracking'))

    # Nav2가 목표를 받은 뒤 굳으면(피드백·결과 없음) nav_progress_timeout_s(1.5 s) 뒤 실패. 재시도는 기다리지 않고 바로
    # 실패라 작업은 약 1.5 s에 FAILED(NAV_TIMEOUT). 그 뒤 nav_fault_hold_s(6 s) 동안 MODE_ERROR·할당 거부, 지나면 IDLE
    def test_8_nav_hang_fails_fast_then_error_hold(self):
        # test_7 끝의 kidnap 'tracking'과 이 할당은 다른 토픽이라 순서가 보장되지 않는다. 할당이 먼저 닿으면
        # 위치 잃음으로 조용히 거부된다(상태 주기 0.5 s 안에 풀려 MODE_ERROR도 안 보임). 새 상태를 두 번 받은 뒤 보낸다
        n = len(self.states)
        self.assertTrue(self.wait_until(
            lambda: len(self.states) >= n + 2 and self.states[-1].mode == RobotState.MODE_IDLE, 5.0))
        with self.servers.lock:
            self.servers.nav_duration = 0.3
            self.servers.nav_hang = True
            before = len(self.servers.nav_goals)
        self.assign('t8', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertTrue(self.wait_until(lambda: len(self.servers.nav_goals) == before + 1, 10.0))
        sent = time.monotonic()
        last = self.final('t8', 10.0)
        self.assertLess(time.monotonic() - sent, 4.0)
        self.assertEqual(last.state, TaskStatus.STATE_FAILED)
        self.assertEqual(last.error.code, ErrorInfo.NAV_TIMEOUT)
        self.assertIn('not responding', last.error.message)
        with self.servers.lock:
            self.assertEqual(len(self.servers.nav_goals), before + 1)   # 재시도는 다시 보내지 않았다
        self.assertTrue(self.wait_until(
            lambda: self.states[-1].mode == RobotState.MODE_ERROR, 2.0))
        self.assign('t9', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        ack_id = self.last_assignment_id
        self.assertTrue(self.wait_until(lambda: any(a.assignment_id == ack_id for a in self.acks), 5.0))
        ack = [a for a in self.acks if a.assignment_id == ack_id][0]
        self.assertEqual(ack.result, TaskAssignmentAck.RESULT_REJECTED)
        self.assertEqual(ack.error.code, ErrorInfo.NAV_TIMEOUT)
        # 서버가 살아나면 hold 뒤 IDLE로 돌아와 다시 받는다
        with self.servers.lock:
            self.servers.nav_hang = False
        self.assertTrue(self.wait_until(
            lambda: self.states[-1].mode == RobotState.MODE_IDLE, 9.0))
        self.assign('t10', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertEqual(self.final('t10', 15.0).state, TaskStatus.STATE_COMPLETED)

    # 굳은 채로 풀린 뒤 또 응답 없음이면 쉬는 시간이 두 배(6 → 12 s, 상한 12 s)가 된다 (12/4 v2a amr_01: 60 s마다 풀려
    # 굳은 로봇이 또 일을 받았다). 응답이 한 번 오면 처음(6 s)으로 돌아간다
    def test_8b_nav_hang_again_doubles_hold(self):
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_IDLE, 10.0))
        with self.servers.lock:
            self.servers.nav_duration = 0.3
            self.servers.nav_hang = True
        self.assign('t8b1', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertEqual(self.final('t8b1', 10.0).error.code, ErrorInfo.NAV_TIMEOUT)
        self.assertTrue(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_ERROR, 2.0))
        self.assertTrue(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_IDLE, 9.0))   # 첫 번째 6 s
        self.assign('t8b2', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertEqual(self.final('t8b2', 10.0).error.code, ErrorInfo.NAV_TIMEOUT)
        self.assertTrue(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_ERROR, 2.0))
        err = time.monotonic()
        self.assertFalse(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_IDLE, 8.0))  # 6 s로 안 풀림
        self.assertTrue(self.wait_until(lambda: self.states[-1].mode == RobotState.MODE_IDLE, 7.0))
        self.assertGreater(time.monotonic() - err, 10.0)
        with self.servers.lock:
            self.servers.nav_hang = False
        self.assign('t8b3', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        self.assertEqual(self.final('t8b3', 15.0).state, TaskStatus.STATE_COMPLETED)

    # 한 번 보였던 Nav2 서버가 그래프에서 사라진 뒤 받은 일(12/4 sigstop_r1 amr_05: 쉬다 굳어 빠진 뒤 일을 받아
    # "server not available"로만 끝나 MODE_ERROR가 안 됐다) → server_wait_s(5 s) 뒤 NAV_TIMEOUT 실패 + MODE_ERROR.
    # 서버를 되살리지 않으므로 마지막 시험이다
    def test_9_nav_server_gone_marks_error(self):
        self.assertTrue(self.wait_until(
            lambda: bool(self.states) and self.states[-1].mode == RobotState.MODE_IDLE, 10.0))
        nav_node = type(self).nav_node
        self.executor.remove_node(nav_node)
        nav_node.destroy_node()
        type(self).nav_node = None
        self.assign('t11', Task.TYPE_RETURN, '', 'wait_1', dropoff_xy=(1.0, 0.0))
        last = self.final('t11', 20.0)
        self.assertEqual(last.state, TaskStatus.STATE_FAILED)
        self.assertEqual(last.error.code, ErrorInfo.NAV_TIMEOUT)
        self.assertTrue(self.wait_until(
            lambda: self.states[-1].mode == RobotState.MODE_ERROR, 3.0))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
