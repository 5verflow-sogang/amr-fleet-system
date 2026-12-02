"""탈출 노드 + 안전 노드 사슬 (launch_testing, Gazebo 없이 합성 입력).

    cmd_vel_zone_limited(이 테스트, 전진 0.2 m/s) → escape → cmd_vel_escape → safety(식당 설정) → cmd_vel

카운터 면이 몸 앞 4 cm인 스캔을 계속 낸다 (로봇은 움직이지 않는다). 확인:
1. 안전 노드가 진행 경로 정지(CRITICAL·장애물 근접)를 낸다 → 최종 cmd_vel 0
2. 약 2 s 뒤 escape/status에 start가 오고, 최종 cmd_vel(안전 노드 출력)로 후진이 나온다 = 탈출 명령이 안전 노드를 거쳐 통과
3. 스캔이 그대로라 여유가 안 늘어 상한 4 s 뒤 fail
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster

from amr_msgs.msg import CollisionRiskArray, SafetyStatus, TrackedObstacleArray

NS = 'escape_amr'
RATE = 10.0
NUM_BEAMS = 720
ANGLE_MIN = -math.pi
ANGLE_INC = 2.0 * math.pi / NUM_BEAMS
HALF_LENGTH = 0.565 / 2
FACE_X = HALF_LENGTH + 0.04        # 카운터 면 (몸 앞 4 cm)


def counter_ranges():
    ranges = [math.inf] * NUM_BEAMS
    for i in range(NUM_BEAMS):
        a = ANGLE_MIN + ANGLE_INC * i
        if math.cos(a) > 0.0 and abs(FACE_X * math.tan(a)) <= 0.8:
            ranges[i] = FACE_X / math.cos(a)
    return ranges


def _launch_module():
    import importlib.util
    path = os.path.join(get_package_share_directory('amr_safety'), 'launch', 'safety.launch.py')
    spec = importlib.util.spec_from_file_location('safety_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.launch_test
def generate_test_description():
    module = _launch_module()
    share = get_package_share_directory('amr_safety')
    safety = launch_ros.actions.Node(
        package='amr_safety', executable='safety_node', name='safety', namespace=NS,
        parameters=module.config_files('restaurant') + [
            {'use_sim_time': False, 'publish_markers': False,
             'cmd_vel_in_topic': module.ESCAPE_OUT_TOPIC}],
        output='screen')
    escape = launch_ros.actions.Node(
        package='amr_safety', executable='escape_node', name='escape', namespace=NS,
        parameters=[os.path.join(share, 'config', 'escape.yaml'),
                    module.escape_parameters('restaurant', 'cmd_vel_zone_limited'),
                    {'use_sim_time': False}],
        output='screen')
    return launch.LaunchDescription([safety, escape, launch_testing.actions.ReadyToTest()])


class TestEscapeChain(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_escape_launch')
        node = cls.node
        cls.tf = StaticTransformBroadcaster(node)
        cls.tf.sendTransform([cls._transform(f'{NS}/odom', f'{NS}/base_footprint'),
                              cls._transform(f'{NS}/base_footprint', f'{NS}/lidar_link')])
        cls.statuses, cls.cmds, cls.events = [], [], []
        node.create_subscription(SafetyStatus, f'/{NS}/safety/status', cls.statuses.append, 10)
        node.create_subscription(Twist, f'/{NS}/cmd_vel', cls.cmds.append, 10)
        node.create_subscription(String, f'/{NS}/escape/status', cls.events.append, 10)
        cls.scan_pub = node.create_publisher(LaserScan, f'/{NS}/scan', qos_profile_sensor_data)
        cls.odom_pub = node.create_publisher(Odometry, f'/{NS}/odom', 10)
        cls.obstacles_pub = node.create_publisher(TrackedObstacleArray, f'/{NS}/perception/obstacles', 10)
        cls.risks_pub = node.create_publisher(CollisionRiskArray, f'/{NS}/perception/collision_risks', 10)
        cls.cmd_pub = node.create_publisher(Twist, f'/{NS}/cmd_vel_zone_limited', 10)
        node.create_timer(1.0 / RATE, cls._publish)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _transform(cls, parent, child):
        tf = TransformStamped()
        tf.header.stamp = cls.node.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.transform.rotation.w = 1.0
        return tf

    @classmethod
    def _publish(cls):
        stamp = cls.node.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, f'{NS}/lidar_link'
        scan.angle_min, scan.angle_increment = ANGLE_MIN, ANGLE_INC
        scan.angle_max = ANGLE_MIN + ANGLE_INC * (NUM_BEAMS - 1)
        scan.range_min, scan.range_max = 0.12, 12.0
        scan.ranges = counter_ranges()
        cls.scan_pub.publish(scan)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, f'{NS}/odom'
        odom.pose.pose.orientation.w = 1.0
        cls.odom_pub.publish(odom)
        obstacles, risks = TrackedObstacleArray(), CollisionRiskArray()
        obstacles.header.stamp, obstacles.header.frame_id = stamp, f'{NS}/odom'
        risks.header = obstacles.header
        cls.obstacles_pub.publish(obstacles)
        cls.risks_pub.publish(risks)
        cmd = Twist()
        cmd.linear.x = 0.2                # Nav2가 카운터 쪽으로 계속 민다
        cls.cmd_pub.publish(cmd)

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not condition():
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return condition()

    def test_1_path_stop_then_escape_reverses_through_safety(self):
        stopped = self.spin_until(lambda: any(
            (s.level, s.reason) == (SafetyStatus.LEVEL_CRITICAL, SafetyStatus.REASON_OBSTACLE_PROXIMITY)
            for s in self.statuses), 15.0)
        self.assertTrue(stopped, '진행 경로 정지가 오지 않았다')
        t_stop = time.monotonic()
        started = self.spin_until(lambda: any(e.data.startswith('start') for e in self.events), 10.0)
        self.assertTrue(started, f'탈출이 시작되지 않았다: {[e.data for e in self.events]}')
        self.assertGreater(time.monotonic() - t_stop, 1.5)        # 2 s 기다림 (메시지 지연 여유)
        self.cmds.clear()
        backed = self.spin_until(lambda: any(c.linear.x < -0.01 for c in self.cmds), 3.0)
        self.assertTrue(backed, '안전 노드 출력(cmd_vel)에 후진이 없다')
        # 전진은 하나도 통과하지 않는다
        self.assertFalse(any(c.linear.x > 1e-6 for c in self.cmds))

    def test_2_static_scan_ends_in_fail(self):
        ended = self.spin_until(lambda: any(e.data.startswith('fail') for e in self.events), 8.0)
        self.assertTrue(ended, f'탈출이 끝나지 않았다: {[e.data for e in self.events]}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
