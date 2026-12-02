"""ekf.yaml TF 시각 규칙 (ROS 노드 없이 돈다).

식당 회전 shim(nav2_rotation_shim_controller)은 매 제어 주기 "지금" 시각의 map → odom 변환을 기다린다. ekf_global이 TF를
필터 시각 그대로 찍으면 제어 주기가 EKF 발행 간격에 묶인다(12/3 integ1·integ3peak: 주기 중앙값 = 20 ms / RTF). 그래서
map → odom은 한 발행 간격 이상 앞당겨 찍고, 로봇 움직임 그 자체인 odom → base_footprint는 앞당기지 않는다.
"""

import os

import yaml

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'ekf.yaml')


def _ekf(name):
    with open(CONFIG, encoding='utf-8') as f:
        return yaml.safe_load(f)['/**'][name]['ros__parameters']


def test_global_ekf_future_dates_map_to_odom_by_at_least_one_period():
    ekf = _ekf('ekf_global')
    assert ekf['publish_tf'] is True
    offset = ekf['transform_time_offset']
    # 다음 발행까지(1/frequency) 기다리지 않게. Nav2 TF 대기 한계(transform_tolerance 0.1 s)를 넘지는 않는다
    assert 1.0 / ekf['frequency'] <= offset <= 0.1


def test_local_ekf_does_not_future_date_robot_motion():
    # odom → base_footprint를 앞당기면 scan을 찍힌 시각 자세로 옮길 때 v × offset만큼 어긋난다
    assert _ekf('ekf_local').get('transform_time_offset', 0.0) == 0.0
