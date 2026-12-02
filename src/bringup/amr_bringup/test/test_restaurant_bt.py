"""식당 NavigateToPose BT (behavior_trees/restaurant_navigate_to_pose.xml)와 진행 감시 사다리 시간이 맞는지.

복구 역할 (12/3 설계 v2 ③): ~3 s MPPI → 3~20 s 사다리 풀기·지우기 → 20 s 막힌 자리 표시 → 45 s 관제 넘기기.
BT는 움직임 복구(회전·후진)를 내지 않고, 사다리 넘기기보다 먼저 abort하지 않으며, 재계획을 사다리 "경로 없음" 판정보다 짧게만 멈춘다.
"""

import os
import xml.etree.ElementTree as ET

import yaml

from amr_bringup import nav2_profile

HERE = os.path.dirname(__file__)
BT = os.path.join(HERE, '..', 'behavior_trees', nav2_profile.RESTAURANT_BT_XML)
ESCAPE_YAML = os.path.join(HERE, '..', '..', '..', 'perception', 'amr_safety', 'config', 'escape.yaml')
FLEET_TRAFFIC = os.path.join(HERE, '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config',
                             'fleet_manager_restaurant_traffic.yaml')
LAUNCH = os.path.join(HERE, '..', 'launch', 'nav2.launch.py')
# MPPI 실패 → FollowPath Context 지우기 → 다시 실패 → 바깥 복구까지 (12/3 stall1 로그 약 0.3 s)
FAILURE_CYCLE_S = 0.3
# 1 Hz 재계획 BT의 실제 주기 (stall1 로그 "Passing new path" 간격 1.15 s)
REPLAN_PERIOD_S = 1.15


def _tree():
    return ET.parse(BT).getroot()


def _ladder():
    with open(ESCAPE_YAML) as f:
        return yaml.safe_load(f)['/**/escape']['ros__parameters']['ladder']


def _outer(root):
    return root.find('./BehaviorTree/RecoveryNode')


def test_no_motion_recoveries():
    # 회전·후진은 사다리 풀기 몫 (같은 시각에 cmd_vel_nav로 나가 싸웠고, 키운 몸 검사로 거의 다 Collision Ahead)
    tags = {e.tag for e in _tree().iter()}
    assert not tags & {'Spin', 'BackUp', 'DriveOnHeading', 'AssistedTeleop'}
    waits = [float(e.get('wait_duration')) for e in _tree().iter('Wait')]
    assert waits == [1.0]


def test_keeps_replanning_and_costmap_clearing():
    root = _tree()
    rate = root.find('.//RateController')
    assert float(rate.get('hz')) == 1.0
    assert rate.find('.//ComputePathToPose') is not None
    services = [e.get('service_name') for e in root.iter('ClearEntireCostmap')]
    assert 'global_costmap/clear_entirely_global_costmap' in services     # 계획 실패 Context
    assert services.count('local_costmap/clear_entirely_local_costmap') == 2   # 따라가기 Context + 바깥 복구
    # 바깥 복구는 전역을 안 지운다 (사다리 막힌 자리 표시를 지우면 표시 없는 경로가 나온다)
    recovery = _outer(root).find('./ReactiveFallback')
    assert recovery.find('GoalUpdated') is not None
    assert all('global' not in e.get('service_name') for e in recovery.iter('ClearEntireCostmap'))


def test_bt_does_not_abort_before_ladder_handoff():
    ladder = _ladder()
    retries = int(_outer(_tree()).get('number_of_retries'))
    wait = float(next(_tree().iter('Wait')).get('wait_duration'))
    handoff_done = ladder['handoff_s'] + (ladder['handoff_cancels'] - 1) * ladder['handoff_retry_s']
    # 실패가 쉬지 않고 이어져도 바깥 복구 한 바퀴는 대기 + 실패 한 바퀴보다 길다
    assert retries * (wait + FAILURE_CYCLE_S) > handoff_done
    with open(FLEET_TRAFFIC) as f:
        stall_s = yaml.safe_load(f)['fleet_manager']['ros__parameters']['assignment']['stall_s']
    assert handoff_done < stall_s


def test_replanning_gap_is_shorter_than_ladder_no_plan_verdict():
    # 바깥 복구 한 바퀴 동안 재계획이 멈춘다: 실패 + 대기 + 다음 재계획까지. 사다리는 표시 뒤 이보다 길게 경로가 없을 때만
    # "다른 길 없음"으로 본다 (5 s 대기였던 기본 BT라면 잘못 넘겼다)
    wait = float(next(_tree().iter('Wait')).get('wait_duration'))
    ladder = _ladder()
    assert FAILURE_CYCLE_S + wait + REPLAN_PERIOD_S < ladder['detour_no_plan_s']
    # 표시가 전역 costmap(1 Hz)에 들어가고 재계획(1 Hz) 한 번 뒤부터 본다
    assert ladder['detour_settle_s'] >= 1.0 + REPLAN_PERIOD_S


def test_progress_checker_still_after_ladder():
    # Nav2 진행 실패(55 s)는 이제 지역 지우기 + 1 s 대기만 부른다. 그래도 사다리 넘기기 뒤
    ladder = _ladder()
    assert nav2_profile.RESTAURANT_PROGRESS_TIME_ALLOWANCE >= (
        ladder['handoff_s'] + (ladder['handoff_cancels'] - 1) * ladder['handoff_retry_s'])


def test_launch_uses_restaurant_bt_only_for_restaurant():
    with open(LAUNCH) as f:
        text = f.read()
    assert "FindPackageShare('amr_bringup'), 'behavior_trees', RESTAURANT_BT_XML" in text
    assert "if arg('nav2_profile') == 'restaurant':" in text
    # 물류센터 기본 BT는 그대로
    assert "'navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml'" in text


def test_bt_is_installed():
    with open(os.path.join(HERE, '..', 'setup.py')) as f:
        assert "glob('behavior_trees/*.xml')" in f.read()
