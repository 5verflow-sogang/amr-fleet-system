"""진짜 Nav2 컨테이너를 SIGKILL하면 launch가 다시 띄우고, 부품을 다시 실어 lifecycle이 다시 active가 되는지 (12/5).

nav2.launch.py(식당 프로필, 컴포지션)를 로봇 한 대로 띄운다. 월드·지도·위치추정 없이 static TF(map → odom → base_footprint)만
준다 - costmap 활성화가 TF를 기다리기 때문. 판정은 lifecycle_manager_navigation/is_active(std_srvs/Trigger)와 navigate_to_pose
액션 서버가 보이는지. amr_bt가 굳은 Nav2를 끊으면(nav_kill_on_hang_n) 이 경로로 살아난다.
진짜 Nav2를 띄워 1~2분 걸리므로 AMR_LIVE_NAV2_TEST=1일 때만 돈다 (판이 도는 맥에서 전체 시험이 무거워지지 않게):

    AMR_LIVE_NAV2_TEST=1 colcon test --packages-select amr_bringup --pytest-args -k respawn_live
"""

import os
import signal
import subprocess
import time

import pytest


def _live_ready():
    # 모듈 단위 pytest.skip은 쓰지 않는다: colcon이 패키지 폴더째 모으면 패키지 전체 시험이 건너뛰어졌다 (12/5 확인)
    if os.environ.get('AMR_LIVE_NAV2_TEST') != '1':
        return False
    try:
        import rclpy  # noqa: F401
        from ament_index_python.packages import get_package_share_directory
        for pkg in ('nav2_controller', 'nav2_mppi_controller', 'nav2_lifecycle_manager', 'tf2_ros', 'amr_bringup'):
            get_package_share_directory(pkg)
    except Exception:  # noqa: BLE001 - 무엇이 없든 건너뛴다
        return False
    return True


pytestmark = pytest.mark.skipif(not _live_ready(), reason='AMR_LIVE_NAV2_TEST=1이고 진짜 Nav2가 있을 때만')

NS = 'amr_77'
DOMAIN = '21'   # 다른 패키지 테스트 도메인(11~20)과 겹치지 않게 (.github/workflows/ci.yml Test 단계 주석)


def container_pids():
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
        if state != 'Z' and b'__node:=nav2_container' in args and f'__ns:=/{NS}'.encode() in args:
            found.append(int(name))
    return found


@pytest.fixture
def stack(tmp_path):
    import rclpy
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    log = open(tmp_path / 'launch.log', 'w')
    procs = [subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True) for cmd in (
        ['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', 'map', '--child-frame-id', f'{NS}/odom'],
        ['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
         '--frame-id', f'{NS}/odom', '--child-frame-id', f'{NS}/base_footprint'],
        ['ros2', 'launch', 'amr_bringup', 'nav2.launch.py', f'namespace:={NS}', 'use_sim_time:=false',
         'nav2_profile:=restaurant', 'use_composition:=true', 'odom_topic:=odom'],
    )]
    old_domain = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    rclpy.init()
    node = rclpy.create_node('test_nav2_respawn_live')
    yield node, tmp_path / 'launch.log'
    node.destroy_node()
    rclpy.shutdown()
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    for p in procs:
        try:
            p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    log.close()
    if old_domain is None:
        os.environ.pop('ROS_DOMAIN_ID', None)
    else:
        os.environ['ROS_DOMAIN_ID'] = old_domain


def is_active(node, client):
    import rclpy
    from std_srvs.srv import Trigger
    if not client.wait_for_service(timeout_sec=1.0):
        return False
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
    return future.done() and future.result() is not None and future.result().success


def wait_active(node, client, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if is_active(node, client):
            return time.monotonic()
        time.sleep(0.5)
    return None


def test_killed_nav2_container_comes_back_active(stack):
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from std_srvs.srv import Trigger
    node, log = stack
    client = node.create_client(Trigger, f'/{NS}/lifecycle_manager_navigation/is_active')
    nav = ActionClient(node, NavigateToPose, f'/{NS}/navigate_to_pose')
    assert wait_active(node, client, 120.0), '처음 기동에서 active가 안 됨:\n' + log.read_text()[-4000:]
    assert nav.wait_for_server(timeout_sec=10.0)
    (old,) = container_pids()

    killed = time.monotonic()
    os.kill(old, signal.SIGKILL)
    end = time.monotonic() + 30.0
    while time.monotonic() < end and (not container_pids() or container_pids() == [old]):
        time.sleep(0.2)
    pids = container_pids()
    assert pids and old not in pids, '컨테이너가 다시 안 뜸:\n' + log.read_text()[-4000:]
    back = wait_active(node, client, 120.0)
    assert back, '다시 뜬 컨테이너가 active가 안 됨 (부품 다시 싣기·lifecycle):\n' + log.read_text()[-4000:]
    assert nav.wait_for_server(timeout_sec=10.0)
    text = log.read_text()
    assert 'nav2_container 다시 뜸' in text
    print(f'SIGKILL → 다시 active {back - killed:.1f} s (벽시계)')
