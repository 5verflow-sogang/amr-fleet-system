"""자동 충전 배정 (charging). ROS 없이 돈다."""

import pytest

from amr_fleet_core.assignment import RobotInfo
from amr_fleet_core.charging import (ChargeConfig, ChargeOrder, Station, charge_target, max_charging, nearest_free,
                                     peak_phase, plan_charging)

CHARGERS = [Station('c1', (0.0, 0.0)), Station('c2', (2.0, 0.0)), Station('c3', (4.0, 0.0))]


def robot(robot_id, battery, xy=(10.0, 10.0)):
    return RobotInfo(robot_id=robot_id, xy=xy, battery_percent=battery, mode=0)


def ids(robots):
    return {r.robot_id for r in robots}


def test_config_validation():
    for kwargs in ({'low_percent': -1.0}, {'low_percent': 101.0}, {'min_in_service': -1},
                   {'occupied_radius_m': -0.1}):
        with pytest.raises(ValueError):
            ChargeConfig(**kwargs)


def test_max_charging_keeps_min_in_service():
    assert max_charging(5, ChargeConfig(min_in_service=3)) == 2
    assert max_charging(2, ChargeConfig(min_in_service=3)) == 0     # 이미 N대 밑이면 더 보내지 않는다
    assert max_charging(5, ChargeConfig()) == 5                     # 0이면 충전기 수로만 묶는다


def test_five_robots_drop_together_n3_sends_two_lowest_first():
    # 명세 완료 기준: 5대, N=3에서 배터리가 동시에 떨어져도 충전하러 가는 로봇은 2대를 넘지 않는다
    robots = [robot('amr_01', 25.0), robot('amr_02', 12.0), robot('amr_03', 28.0), robot('amr_04', 18.0),
              robot('amr_05', 22.0)]
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, ChargeConfig(low_percent=30.0, min_in_service=3))
    assert [o.robot_id for o in plan.orders] == ['amr_02', 'amr_04']
    assert plan.waiting == ['amr_05', 'amr_01', 'amr_03']


def test_slots_count_robots_already_charging():
    robots = [robot(f'amr_0{i}', 20.0) for i in range(1, 6)]
    plan = plan_charging(robots, ids(robots), {'amr_01': 'c1'}, CHARGERS, ChargeConfig(min_in_service=3))
    assert [o.robot_id for o in plan.orders] == ['amr_02']
    plan = plan_charging(robots, ids(robots), {'amr_01': 'c1', 'amr_02': 'c2'}, CHARGERS,
                         ChargeConfig(min_in_service=3))
    assert plan.orders == [] and plan.waiting == ['amr_03', 'amr_04', 'amr_05']


def test_charger_count_limits_without_min_in_service():
    robots = [robot(f'amr_0{i}', 10.0 + i) for i in range(1, 6)]
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, ChargeConfig())
    assert [o.robot_id for o in plan.orders] == ['amr_01', 'amr_02', 'amr_03']
    assert sorted(o.station for o in plan.orders) == ['c1', 'c2', 'c3']
    assert plan.waiting == ['amr_04', 'amr_05']


def test_nearest_free_charger_and_reserved_skipped():
    robots = [robot('amr_01', 10.0, xy=(2.1, 1.0)), robot('amr_02', 50.0)]
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, ChargeConfig())
    assert plan.orders == [ChargeOrder('amr_01', 'c2')]
    # 가장 가까운 c3는 amr_02가 예약 → 다음으로 가까운 c2
    robots = [robot('amr_01', 10.0, xy=(3.1, 1.0)), robot('amr_02', 50.0)]
    plan = plan_charging(robots, ids(robots), {'amr_02': 'c3'}, CHARGERS, ChargeConfig())
    assert plan.orders == [ChargeOrder('amr_01', 'c2')]


def test_busy_robot_waits_until_free():
    robots = [robot('amr_01', 10.0), robot('amr_02', 15.0)]
    plan = plan_charging(robots, {'amr_02'}, {}, CHARGERS, ChargeConfig())
    assert [o.robot_id for o in plan.orders] == ['amr_02']
    assert plan.waiting == ['amr_01']


def test_robot_standing_on_charger_blocks_it_for_others_only():
    # amr_02가 c1 위에 서 있다 (예약 없이: 충전을 마치고 일을 기다림). amr_01은 c1 옆이지만 c2로
    robots = [robot('amr_01', 10.0, xy=(0.5, 0.5)), robot('amr_02', 90.0, xy=(0.0, 0.0))]
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, ChargeConfig())
    assert plan.orders == [ChargeOrder('amr_01', 'c2')]
    # 서 있는 로봇 자신이 낮아지면 그 자리를 쓴다
    robots = [robot('amr_02', 10.0, xy=(0.0, 0.0))]
    assert plan_charging(robots, ids(robots), {}, CHARGERS, ChargeConfig()).orders == [ChargeOrder('amr_02', 'c1')]


def test_above_low_is_not_sent():
    robots = [robot('amr_01', 30.0), robot('amr_02', 29.9)]
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, ChargeConfig(low_percent=30.0))
    assert [o.robot_id for o in plan.orders] == ['amr_02'] and plan.waiting == []


def test_nearest_free_ties_by_name():
    stations = [Station('b', (1.0, 0.0)), Station('a', (-1.0, 0.0))]
    assert nearest_free((0.0, 0.0), stations, set()).name == 'a'
    assert nearest_free((0.0, 0.0), stations, {'a', 'b'}) is None


# ---- 피크 대비 (4단계) ----

PEAK = ChargeConfig(low_percent=30.0, min_in_service=3, peaks=((300.0, 600.0),), pre_peak_s=120.0,
                    pre_peak_percent=80.0, peak_max_charging=1, peak_target_percent=60.0)


def test_peak_phase_windows():
    assert peak_phase(None, PEAK) == ''
    assert peak_phase(100.0, PEAK) == ''
    assert peak_phase(180.0, PEAK) == 'pre_peak'
    assert peak_phase(300.0, PEAK) == 'peak' and peak_phase(599.9, PEAK) == 'peak'
    assert peak_phase(600.0, PEAK) == ''
    assert charge_target(400.0, PEAK) == 60.0 and charge_target(100.0, PEAK) is None
    assert charge_target(400.0, ChargeConfig(peaks=((300.0, 600.0),))) is None     # 100이면 로봇 기본


def test_peak_config_validation():
    for kwargs in ({'peaks': ((10.0, 5.0),)}, {'pre_peak_s': -1.0}, {'peak_max_charging': -1},
                   {'peaks': ((0.0, 1.0),), 'peak_target_percent': 20.0},
                   {'pre_peak_s': 10.0, 'pre_peak_percent': 10.0}):
        with pytest.raises(ValueError):
            ChargeConfig(**kwargs)


def test_pre_peak_tops_up_before_rush():
    # 피크 전에는 80 % 밑이면 미리 보낸다 (평소라면 30 % 위라 안 간다). 최소 운영 대수(5 − 3 = 2대)는 그대로
    robots = [robot('amr_01', 75.0), robot('amr_02', 50.0), robot('amr_03', 90.0), robot('amr_04', 60.0),
              robot('amr_05', 85.0)]
    assert plan_charging(robots, ids(robots), {}, CHARGERS, PEAK, t=100.0).orders == []
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, PEAK, t=200.0)
    assert [o.robot_id for o in plan.orders] == ['amr_02', 'amr_04'] and plan.waiting == ['amr_01']


def test_peak_limits_concurrent_charging_further():
    robots = [robot(f'amr_0{i}', 10.0 + i) for i in range(1, 6)]
    assert max_charging(5, PEAK, 400.0) == 1 and max_charging(5, PEAK, 100.0) == 2
    plan = plan_charging(robots, ids(robots), {}, CHARGERS, PEAK, t=400.0)
    assert [o.robot_id for o in plan.orders] == ['amr_01']


# ---- 수시 충전 (policy='opportunity') ----

from amr_fleet_core.charging import (PHASE_CHARGING, PHASE_DOCKING, PHASE_GO_CHARGE, PHASE_RESERVED,  # noqa: E402
                                     DemandEstimator, predicted_idle_s, recall_key, required_robots)

OPP = ChargeConfig(policy='opportunity', low_percent=30.0, min_in_service=2)


def test_unknown_policy_rejected():
    with pytest.raises(ValueError):
        ChargeConfig(policy='greedy')


def test_opportunity_config_validation():
    bad = ({'opportunity_start_percent': 30.0},          # low_percent보다 커야 한다
           {'opportunity_start_percent': 100.5},
           {'target_utilization': 0.0}, {'target_utilization': 1.2},
           {'reserve_robots': -1}, {'demand_window_s': 0.0}, {'cooldown_s': -1.0},
           {'recall_min_percent': 20.0},                 # low_percent 밑
           {'peaks': ((10.0, 20.0),)})                   # 고정 피크와 같이 쓰지 않는다
    for kwargs in bad:
        with pytest.raises(ValueError):
            ChargeConfig(policy='opportunity', low_percent=30.0, **kwargs)
    # legacy는 지금 검사만 받는다 (수시 충전 값이 이상해도 쓰지 않으니 거절하지 않는다)
    ChargeConfig(low_percent=90.0, opportunity_start_percent=50.0, target_utilization=0.0)


def test_demand_estimator_rate_window_and_service_default():
    d = DemandEstimator(window_s=120.0, default_service_s=60.0)
    assert d.rate(0.0) == 0.0 and d.mean_service_s() == 60.0
    for t in (0.0, 10.0, 20.0, 130.0):
        d.arrival(t)
    assert d.rate(130.0) == pytest.approx(3 / 120.0)      # t=0은 창(10~130 s) 밖
    d.completed(40.0)
    d.completed(80.0)
    d.completed(0.0)                                      # 0 이하는 표본이 아니다
    assert d.mean_service_s() == pytest.approx(60.0)
    # 시각이 거꾸로 가면(시뮬레이션 리셋) 지난 도착을 버린다
    assert d.rate(5.0) == 0.0


def test_required_robots_formula():
    # AT01: 수요 없음 → max(최소 운영 2, 0, 0 + 예비 1) = 2 → 5대 중 3대를 충전에 쓸 수 있다
    assert required_robots(5, 0, 0, 0.0, 60.0, OPP) == 2
    # 진행 중 2 + 대기 3
    assert required_robots(5, 2, 3, 0.0, 60.0, OPP) == 5
    # 예측: ceil(0.05 × 60 / 0.8) + 1 = ceil(3.75) + 1 = 5, 운영 가능 4대로 묶인다
    assert required_robots(4, 0, 0, 0.05, 60.0, OPP) == 4
    # ceil이 부동소수 오차로 하나 더 올리지 않는다: 0.04 × 60 / 0.8 = 3.0
    assert required_robots(9, 0, 0, 0.04, 60.0, OPP) == 4
    # 최소 운영 대수가 로봇 수보다 크면 운영 가능 대수로 묶는다
    assert required_robots(1, 0, 0, 0.0, 60.0, ChargeConfig(policy='opportunity', min_in_service=3)) == 1
    assert required_robots(0, 0, 0, 0.0, 60.0, OPP) == 0


def test_predicted_idle_is_bounded():
    assert predicted_idle_s(0.0, 3, OPP) == OPP.idle_horizon_s          # λ = 0이어도 무한이 아니다
    assert predicted_idle_s(0.1, 2, OPP) == pytest.approx(30.0)         # (2 + 1) / 0.1
    assert predicted_idle_s(0.001, 2, OPP) == OPP.idle_horizon_s        # 상한
    assert predicted_idle_s(0.1, -1, OPP) == pytest.approx(10.0)        # spare는 0으로 본다


def test_recall_key_order():
    rows = [('amr_05', 90.0, PHASE_CHARGING, True), ('amr_01', 70.0, PHASE_GO_CHARGE, True),
            ('amr_02', 95.0, PHASE_CHARGING, False), ('amr_03', 80.0, PHASE_CHARGING, True),
            ('amr_04', 60.0, PHASE_RESERVED, True), ('amr_06', 99.0, PHASE_DOCKING, True)]
    order = [r[0] for r in sorted(rows, key=lambda r: recall_key(*r))]
    # 업무 가능 먼저 → 단계(예약 < 이동 < 도킹 < 충전) → 배터리 높은 순 → 대기 작업을 못 맡는 로봇은 맨 뒤
    assert order == ['amr_04', 'amr_01', 'amr_06', 'amr_05', 'amr_03', 'amr_02']
