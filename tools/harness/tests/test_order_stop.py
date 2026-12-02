"""핵심 요청 단계에서 wait 주행 끝내기 (drive.py stop_on_t0_phase, ROS 없이)."""

import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from harness.order_stop import OrderPhaseStop  # noqa: E402

SCENARIOS = Path(__file__).resolve().parents[1] / 'scenarios'


def test_off_when_empty():
    assert OrderPhaseStop.parse('') is None and OrderPhaseStop.parse(None) is None
    with pytest.raises(ValueError):
        OrderPhaseStop([' ', ''])


def test_reaches_only_for_the_t0_task_and_phase():
    o = OrderPhaseStop.parse('loading')
    o.on_status('s12_busy_c01', 'loading')        # 시작 작업이 먼저 싣는다 (t0 전)
    o.on_t0('s12_buffet2_t11')
    assert not o.reached
    o.on_status('s12_buffet2_t11', 'move_to_pickup')
    o.on_status('s12_buffet2_t11', 'docking')
    assert not o.reached                           # 도킹 시작까지는 계속 녹화한다 (멈춤 세는 구간 끝)
    o.on_status('s12_busy_L04', 'loading')
    assert not o.reached
    o.on_status('s12_buffet2_t11', 'loading')
    assert o.reached and o.task == 's12_buffet2_t11'


def test_status_before_t0_is_remembered():
    o = OrderPhaseStop.parse('loading,unloading')
    o.on_status('k', 'unloading')
    assert not o.reached
    o.on_t0('k')
    assert o.reached


def test_first_t0_wins():
    o = OrderPhaseStop.parse('loading')
    o.on_t0('a')
    o.on_t0('b')                                   # latched 재수신 등
    o.on_status('b', 'loading')
    assert not o.reached
    o.on_status('a', 'loading')
    assert o.reached


def test_restaurant_scenario_passes_the_param_and_keeps_it_off_by_default():
    spec = yaml.safe_load((SCENARIOS / 'demo_restaurant.yaml').read_text(encoding='utf-8'))
    assert spec['params']['stop_at_order_phase'] == ''
    assert spec['driver']['stop_on_t0_phase'] == '{stop_at_order_phase}'
