"""안전 노드가 죽으면(SIGKILL) 바퀴가 선다: safety.launch.py가 바로 정지 명령(0)을 내고 다시 띄운다 (launch_testing).

Gazebo DiffDrive는 마지막 cmd_vel을 계속 따라서, 최종 cmd_vel을 내는 안전 노드가 움직이는 중에 죽으면 로봇이 그 속도로
계속 갔다 (12/3 점검). 파이썬 예외는 노드가 스스로 0을 내고 내려가지만, SIGKILL·OOM·segfault는 아무것도 못 낸다.
1. 안전 노드가 뜬 것을 본다 (입력이 없어 cmd_vel은 조용하다)
2. 안전 노드를 SIGKILL로 죽인다 → 다시 띄우기(2 s) 전에 cmd_vel에 0이 온다 (launch가 낸 것)
3. 안전 노드가 다시 그래프에 나타난다 (respawn)
"""

import os
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
import launch
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy

# 다른 테스트와 겹치지 않는 전용 네임스페이스
NS = 'respawn_amr'
WAIT_S = 20.0


@pytest.mark.launch_test
def generate_test_description():
    safety = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('amr_safety'), 'launch', 'safety.launch.py')),
        launch_arguments={'namespace': NS, 'use_sim_time': 'false', 'estop_button': 'false'}.items())
    return launch.LaunchDescription([safety, launch_testing.actions.ReadyToTest()])


def _safety_up(node):
    return any(name == 'safety' and ns == f'/{NS}' for name, ns in node.get_node_names_and_namespaces())


class TestSafetyRespawn(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('safety_respawn_test')
        cls.received = []
        cls.node.create_subscription(
            Twist, f'/{NS}/cmd_vel', lambda m: cls.received.append((time.monotonic(), m)), 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if cond():
                return True
        return False

    def test_kill_publishes_stop_and_respawns(self):
        self.assertTrue(self.spin_until(lambda: _safety_up(self.node), WAIT_S), '안전 노드가 안 떴다')
        # launch 쪽 정지 publisher와 짝이 맞을 시간 + 시작 때 메시지 비우기
        self.spin_until(lambda: False, 2.0)
        self.received.clear()
        old = _pids()
        self.assertEqual(len(old), 1, old)
        killed_at = time.monotonic()
        subprocess.run(['kill', '-KILL', old[0]], check=True)
        # 다시 띄우기(2 s) 전에 정지 명령이 와야 한다
        self.assertTrue(self.spin_until(lambda: bool(self.received), 1.5), '안전 노드가 죽은 뒤 정지 명령이 없다')
        t, msg = self.received[0]
        self.assertLess(t - killed_at, 1.5)
        self.assertEqual((msg.linear.x, msg.linear.y, msg.angular.z), (0.0, 0.0, 0.0))
        # 다시 뜬다: 다른 프로세스 번호로 안전 노드가 있고 그래프에도 보인다
        self.assertTrue(self.spin_until(lambda: bool(set(_pids()) - set(old)), WAIT_S), '안전 노드가 다시 뜨지 않았다')
        self.assertTrue(self.spin_until(lambda: _safety_up(self.node), WAIT_S))


def _pids():
    out = subprocess.run(['pgrep', '-f', f'safety_node.*__ns:=/{NS}'], capture_output=True, text=True)
    return out.stdout.split()
