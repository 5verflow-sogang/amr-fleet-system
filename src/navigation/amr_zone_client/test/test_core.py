"""로봇 측 구역 진입 처리 상태 기계 (core.py). ROS 비의존, rclpy 없이 돈다."""

import math

import pytest

from amr_zone_client.core import (
    GRANT_GRANTED, GRANT_QUEUED, GRANT_REJECTED, GRANT_REVOKED, Phase, TYPE_ACCESS, TYPE_RELEASE,
    ZoneClientConfig, ZoneClientCore, ZoneConfig,
)
from amr_zone_client.geometry import speed_cap_for_stop

RECT = (5.0, 6.0, -1.0, 1.0)


def straight_path(x_from, x_to, step=0.1, y=0.0):
    n = int(round((x_to - x_from) / step))
    return [(x_from + i * step, y) for i in range(1, n + 1)]


def make_core(zones=None, **kwargs):
    zones = zones if zones is not None else [ZoneConfig('z1', RECT)]
    return ZoneClientCore(ZoneClientConfig(robot_id='amr_01', zones=zones, **kwargs))


def test_trigger_at_3m():
    core = make_core()
    outgoing, cap, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', 1, TYPE_ACCESS)]
    assert core.phase('z1') is Phase.APPROACHING
    assert cap is not None

    core2 = make_core()
    outgoing2, _, _, _ = core2.update(0.0, straight_path(1.99, 10.0), (1.99, 0.0))
    assert outgoing2 == []
    assert core2.phase('z1') is Phase.IDLE


def test_trigger_with_path_starting_behind_robot():
    # Nav2 /plan이 항상 로봇 바로 앞부터 시작하는 건 아니다 - 로봇이 지나온 뒤쪽 점도 담고 있을 수
    # 있다. 남은 거리는 로봇과 가장 가까운 점부터 재야 한다(#66 하연 리뷰)
    core = make_core()
    path = straight_path(0.0, 10.0)  # 0.1 ~ 10.0, 로봇(2.0) 뒤쪽 점(0.1~1.9)도 섞여 있다
    outgoing, cap, _, _ = core.update(0.0, path, (2.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', 1, TYPE_ACCESS)]
    assert cap == pytest.approx(speed_cap_for_stop(3.0, 0.5, 1.0))


def test_request_id_increment_and_resend_cadence():
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    assert outgoing[0].request_id == 1
    assert core.request_id('z1') == 1

    outgoing, _, _, _ = core.update(0.5, path, (2.0, 0.0))
    assert outgoing == []  # 1초가 안 지났으면 재전송하지 않는다

    outgoing, _, _, _ = core.update(1.0, path, (2.0, 0.0))
    assert [(o.request_id, o.type) for o in outgoing] == [(1, TYPE_ACCESS)]  # 같은 번호로 재전송(연장)

    outgoing, _, _, _ = core.update(1.9, path, (2.0, 0.0))
    assert outgoing == []

    outgoing, _, _, _ = core.update(2.0, path, (2.0, 0.0))
    assert [(o.request_id, o.type) for o in outgoing] == [(1, TYPE_ACCESS)]


def test_stop_speed_profile_without_grant():
    # Nav2 /plan은 매번 로봇 현재 위치에서부터 다시 나오므로, 매 호출마다 그 위치 앞쪽 경로를 새로 만든다
    core = make_core()

    _, cap, _, _ = core.update(0.0, straight_path(2.5, 10.0), (2.5, 0.0))  # 경계까지 2.5 m
    assert cap == pytest.approx(speed_cap_for_stop(2.5, 0.5, 1.0))

    _, cap, _, _ = core.update(0.1, straight_path(4.5, 10.0), (4.5, 0.0))  # 경계(5.0) 0.5 m 앞
    assert cap == 0.0


def test_queued_then_granted():
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, cap, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    assert cap is not None and cap > 0.0

    assert core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_QUEUED, None, 0, 'amr_02') is None
    assert core.grant('z1') == GRANT_QUEUED
    _, cap_queued, _, _ = core.update(1.0, path, (2.0, 0.0))
    assert cap_queued is not None  # 대기 중이라 여전히 0.5 m 앞에 멈춰야 한다

    assert core.on_grant(1.0, 'amr_01', 'z1', rid, GRANT_GRANTED, 100.0, 0, 'amr_01') is None
    assert core.grant('z1') == GRANT_GRANTED
    _, cap_granted, _, _ = core.update(2.0, path, (2.0, 0.0))
    assert cap_granted is None  # 허가되면 제한이 풀린다


def test_crosses_boundary_without_valid_grant_keeps_zero_cap_and_requesting():
    # 허가 없이(또는 QUEUED인 채로) 경계를 넘어가 버려도 INSIDE로 바뀌면 안 된다 - 상한 0을 유지하고
    # 같은 request_id로 계속 요청해야 한다(#66 하연 리뷰)
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_QUEUED, None, 0, 'amr_02')  # 아직 허가 안 됨

    # 제어가 정지를 못 지켜 구역 안(5.5)까지 들어가 버렸다고 가정
    outgoing_in, cap_in, _, _ = core.update(1.0, path, (5.5, 0.0))
    assert core.phase('z1') is Phase.APPROACHING  # INSIDE로 안 바뀐다
    assert cap_in == 0.0  # remaining=0 기준 상한도 0
    assert [(o.request_id, o.type) for o in outgoing_in] == [(rid, TYPE_ACCESS)]  # 같은 번호로 계속 요청


def test_lease_expires_outside_zone_reapplies_stop_cap():
    # 구역 밖에서 허가 lease가 지나면 허가 없음으로 보고 정지 상한을 다시 건다. request_id는 그대로다
    # (#66 하연 리뷰)
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_GRANTED, 2.0, 0, 'amr_01')  # lease 2.0초까지

    _, cap_before_expiry, _, _ = core.update(1.0, path, (2.0, 0.0))
    assert cap_before_expiry is None  # 아직 유효한 허가

    outgoing_after, cap_after_expiry, _, _ = core.update(3.0, path, (2.0, 0.0))  # lease(2.0) 지남, 아직 구역 밖
    assert cap_after_expiry is not None and cap_after_expiry > 0.0  # 정지 상한 다시 적용
    assert [(o.request_id, o.type) for o in outgoing_after] == [(rid, TYPE_ACCESS)]  # 같은 번호로 재요청


def test_rejected_blocks_entry_and_keeps_stop_cap():
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    warning = core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_REJECTED, None, 1, '')
    assert warning is not None and 'z1' in warning
    assert core.phase('z1') is Phase.BLOCKED

    outgoing, cap, _, _ = core.update(1.0, path, (2.0, 0.0))
    assert outgoing == []  # retry_period_s(기본 5초)가 안 지났으면 재시도하지 않는다
    assert cap is not None  # 그래도 들어가지 못하게 계속 멈춰 세운다


def test_blocked_retries_with_new_request_id_after_retry_period():
    # REJECTED 뒤 경로에 구역이 남아 있으면 retry_period_s 뒤 새 request_id로 다시 요청한다
    # (#66 하연 리뷰)
    core = make_core(retry_period_s=5.0)
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_REJECTED, None, 1, '')
    assert core.phase('z1') is Phase.BLOCKED

    outgoing, _, _, _ = core.update(4.9, path, (2.0, 0.0))
    assert outgoing == []  # 아직 5초가 안 지났다

    outgoing, _, _, _ = core.update(5.0, path, (2.0, 0.0))
    assert core.phase('z1') is Phase.APPROACHING  # 재시도하며 APPROACHING으로 돌아간다
    assert len(outgoing) == 1
    assert outgoing[0].type == TYPE_ACCESS
    assert outgoing[0].request_id == rid + 1  # 새 번호
    assert core.grant('z1') is None  # 이전 REJECTED가 안 남아 있다


def test_blocked_returns_to_idle_without_release_when_zone_leaves_path():
    # REJECTED 상태에서 경로가 바뀌어 그 구역을 더는 지나지 않고 로봇도 구역 밖이면 IDLE로 돌아간다.
    # 서버가 자리를 쥔 적이 없어서(REJECTED) 반납은 보내지 않는다(#66 하연 리뷰)
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_REJECTED, None, 1, '')
    assert core.phase('z1') is Phase.BLOCKED

    # 경로가 바뀌어 더는 z1을 지나지 않는다 (y=5로 우회)
    detour = straight_path(2.0, 10.0, y=5.0)
    outgoing, cap, _, _ = core.update(1.0, detour, (2.0, 5.0))
    assert outgoing == []  # 반납 없음 - 쥔 적이 없다
    assert cap is None
    assert core.phase('z1') is Phase.IDLE


def _queued_core():
    """z1(RECT, 로봇 앞 3 m)에 요청을 보내 QUEUED를 받은 상태."""
    core = make_core()
    outgoing, _, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_QUEUED, None, 0, 'amr_02')
    return core, rid


# 경로가 바뀌어 대기 중인 구역이 빠졌을 때 (10/15 하연·이진, #66의 "빠지면 즉시 반납"을 바꿈):
# 로봇이 trigger 거리(직선) 안이면 drop_grace_s 동안 반납하지 않고, 지나거나 멀어지면 반납한다

DETOUR = straight_path(2.0, 10.0, y=5.0)  # z1을 안 지나는 경로 (y=5로 우회)


def test_path_detour_near_zone_keeps_request_and_stop_cap_during_grace():
    core, rid = _queued_core()
    # 로봇은 그대로 z1 3 m 앞(직선 거리 3.0 = trigger 거리 안), 경로만 우회로 바뀐다
    outgoing, cap, _, _ = core.update(0.5, DETOUR, (2.0, 0.0))
    assert outgoing == []  # 반납하지 않는다
    assert core.phase('z1') is Phase.APPROACHING and core.grant('z1') == GRANT_QUEUED
    assert cap == pytest.approx(speed_cap_for_stop(3.0, 0.5, 1.0))  # 직선 거리로 정지 상한
    # 같은 request_id로 연장 요청을 계속 보낸다 (대기열 순서 유지)
    outgoing, _, _, _ = core.update(1.0, DETOUR, (2.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]
    # 그 사이 경로가 lookahead_m 안에서 다시 z1을 지나면 그대로 이어간다(새 request_id 없음) -
    # "경로에 있음" 판정 자체가 lookahead_m까지로 좁아져(10/18 하연 수정), 한 틱만 봐도 믿을 수
    # 있다(별도 유지 시간 없이 즉시 grace 취소)
    core.update(2.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert core.request_id('z1') == rid and core.grant('z1') == GRANT_QUEUED
    # 이어간 뒤 다시 우회해도 grace는 새로 잰다 (앞의 우회 시간을 이어 세지 않는다)
    outgoing, _, _, _ = core.update(2.0 + 2.0, DETOUR, (2.0, 0.0))
    assert all(o.type != TYPE_RELEASE for o in outgoing)
    assert core.phase('z1') is Phase.APPROACHING


def test_path_detour_near_zone_releases_after_grace():
    core, rid = _queued_core()
    core.update(1.0, DETOUR, (2.0, 0.0))   # 우회 시작
    outgoing, cap, _, _ = core.update(4.0, DETOUR, (2.0, 0.0))  # 3.0 s - 아직 grace 안
    assert all(o.type != TYPE_RELEASE for o in outgoing) and cap is not None
    outgoing, cap, _, _ = core.update(4.1, DETOUR, (2.0, 0.0))  # 3.1 s - grace(3.0 s) 넘음
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_RELEASE)]
    assert cap is None
    assert core.phase('z1') is Phase.IDLE and core.grant('z1') is None
    # 그 뒤로는 완전히 새 진입처럼 다룬다 (다음 트리거에서 새 request_id)
    outgoing, _, _, _ = core.update(5.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert outgoing[0].request_id == rid + 1


def test_path_detour_far_from_zone_releases_immediately():
    # 로봇이 z1에서 trigger 거리 밖(직선 5 m)으로 멀어졌으면 기다리지 않고 바로 반납한다
    core, rid = _queued_core()
    outgoing, cap, _, _ = core.update(1.0, DETOUR, (2.0, 5.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_RELEASE)]
    assert cap is None
    assert core.phase('z1') is Phase.IDLE


def test_drop_grace_s_is_configurable():
    core = make_core(drop_grace_s=1.0)
    outgoing, _, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    core.on_grant(0.0, 'amr_01', 'z1', outgoing[0].request_id, GRANT_QUEUED, None, 0, 'amr_02')
    core.update(1.0, DETOUR, (2.0, 0.0))
    outgoing, _, _, _ = core.update(2.1, DETOUR, (2.0, 0.0))
    assert [o.type for o in outgoing] == [TYPE_RELEASE]


def test_lease_expiry_inside_zone_continues_then_releases():
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_GRANTED, 10.0, 0, 'amr_01')

    # lease(10.0)가 아직 유효한 t=5에 경계(5.0)에 닿아 INSIDE로 전환된다
    core.update(5.0, straight_path(5.0, 10.0), (5.0, 0.0))
    assert core.phase('z1') is Phase.INSIDE

    # lease_expiry(10.0)가 이미 지난 시각(20.0)에도 구역 안(x=5.5)이면 안 멈추고, 계속 연장한다
    outgoing_in, cap_in, _, _ = core.update(20.0, path, (5.5, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing_in] == [('z1', rid, TYPE_ACCESS)]
    assert cap_in is None  # 구역 안에서는 lease가 지나도 멈추지 않는다
    assert core.phase('z1') is Phase.INSIDE

    outgoing_out, _, _, _ = core.update(21.0, path, (7.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing_out] == [('z1', rid, TYPE_RELEASE)]
    assert core.phase('z1') is Phase.IDLE


def test_ignores_other_robot_grant():
    core = make_core()
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    assert core.on_grant(0.0, 'amr_99', 'z1', rid, GRANT_GRANTED, 100.0, 0, 'amr_99') is None
    assert core.grant('z1') is None  # 다른 로봇 앞 허가라 내 상태는 안 바뀐다

    _, cap, _, _ = core.update(1.0, path, (2.0, 0.0))
    assert cap is not None  # 허가 못 받은 것으로 취급해 계속 멈춰 세운다


def test_consecutive_zones_independent():
    # Nav2 /plan은 매번 로봇 현재 위치에서부터 다시 나오므로, 매 호출마다 그 위치 앞쪽 경로를 새로 만든다
    core = make_core(zones=[ZoneConfig('z1', (5.0, 6.0, -1.0, 1.0)), ZoneConfig('z2', (8.0, 9.0, -1.0, 1.0))])

    outgoing, _, _, _ = core.update(0.0, straight_path(2.0, 15.0), (2.0, 0.0))
    assert [(o.zone_id, o.request_id) for o in outgoing] == [('z1', 1)]
    core.on_grant(0.0, 'amr_01', 'z1', 1, GRANT_GRANTED, 100.0, 0, 'amr_01')

    core.update(1.0, straight_path(5.5, 15.0), (5.5, 0.0))
    assert core.phase('z1') is Phase.INSIDE

    # z1을 막 벗어나면서(x=6.01) 동시에 z2 트리거 거리(8.0 - 6.01 = 1.99 m) 안으로 들어간다
    outgoing, _, _, _ = core.update(2.0, straight_path(6.01, 15.0), (6.01, 0.0))
    kinds = {(o.zone_id, o.type) for o in outgoing}
    assert ('z1', TYPE_RELEASE) in kinds
    assert ('z2', TYPE_ACCESS) in kinds
    z2_request = next(o for o in outgoing if o.zone_id == 'z2')
    assert z2_request.request_id == 2  # z1 반납과 상관없이 새 번호
    assert core.phase('z1') is Phase.IDLE
    assert core.phase('z2') is Phase.APPROACHING


def test_lookahead_defaults_to_trigger_distance_plus_margin():
    # lookahead_m을 안 주면 trigger_distance_m + 여유로 정한다. 직접 주면 그 값을 쓴다 (#66)
    core = make_core(trigger_distance_m=3.0)
    assert core.lookahead_m == pytest.approx(5.0)

    core_custom = make_core(trigger_distance_m=3.0, lookahead_m=10.0)
    assert core_custom.lookahead_m == pytest.approx(10.0)


# --- SafetyStatus.speed_limit 연동 (#69·#70): 구역 상한과 min(), 낮아질 때만 부드럽게 ---


def test_safety_speed_limit_inf_means_no_limit():
    core = make_core(zones=[])
    _, cap, _, _ = core.update(0.0, [], (0.0, 0.0), safety_speed_limit_mps=math.inf)
    assert cap is None


def test_safety_speed_limit_warning_ramps_down_from_no_limit():
    core = make_core(zones=[], decel_mps2=1.0, max_linear_velocity_mps=2.0)
    core.update(0.0, [], (0.0, 0.0))  # 시드 틱 (dt=0, 아직 램프를 시작할 기준 시각이 없다)
    _, cap, _, _ = core.update(0.5, [], (0.0, 0.0), safety_speed_limit_mps=0.6)
    # dt=0.5s, decel=1.0 -> 최고속 2.0에서 최대 0.5만큼만 내려간다(1.5) - 아직 목표(0.6) 위
    assert cap == pytest.approx(1.5)


def test_safety_speed_limit_critical_ramps_to_zero_over_multiple_ticks():
    core = make_core(zones=[], decel_mps2=1.0, max_linear_velocity_mps=2.0)
    core.update(0.0, [], (0.0, 0.0))
    _, cap_1s, _, _ = core.update(1.0, [], (0.0, 0.0), safety_speed_limit_mps=0.0)
    assert cap_1s == pytest.approx(1.0)  # 2.0 - 1.0*1.0
    _, cap_3s, _, _ = core.update(3.0, [], (0.0, 0.0), safety_speed_limit_mps=0.0)
    assert cap_3s == pytest.approx(0.0)  # 1.0 - 1.0*2.0 -> 0 아래로는 안 내려간다


def test_safety_speed_limit_critical_decelerates_from_actual_current_speed():
    # #93 연우 리뷰: 로봇이 실제로는 0.5m/s로만 가고 있는데(아직 제한이 없어서 prev가
    # 최고속 2.0으로 잡혀 있다) CRITICAL(0.0)이 오면, 가짜로 높은 2.0에서부터 내려가지
    # 않고 실제 속도 0.5에서 바로 decel_mps2(1.0)로 감속을 시작해 0.5초 안에 멈춘다.
    # (current_speed_mps 없이 2.0에서부터였다면 t=0.25에서 아직 1.75로, 0.5보다 높아
    # cmd_vel = min(명령, 상한)에 전혀 영향이 없었을 것.)
    core = make_core(zones=[], decel_mps2=1.0, max_linear_velocity_mps=2.0)
    core.update(0.0, [], (0.0, 0.0), current_speed_mps=0.5)  # 시드 틱 (dt=0)
    _, cap_mid, _, _ = core.update(
        0.25, [], (0.0, 0.0), safety_speed_limit_mps=0.0, current_speed_mps=0.5)
    assert cap_mid == pytest.approx(0.25)  # 0.5 - 1.0*0.25
    _, cap_stop, _, _ = core.update(
        0.5, [], (0.0, 0.0), safety_speed_limit_mps=0.0, current_speed_mps=0.5)
    assert cap_stop == pytest.approx(0.0)


def test_safety_speed_limit_combines_with_zone_cap_as_smaller():
    # 구역 상한(접근 중, sqrt(5)~=2.236)과 speed_limit(1.0) 중 더 작은 쪽을 쓴다
    core = make_core()
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0), safety_speed_limit_mps=1.0)
    _, cap, _, _ = core.update(1.0, straight_path(2.0, 10.0), (2.0, 0.0), safety_speed_limit_mps=1.0)
    assert cap == pytest.approx(1.0)  # 1.0 < sqrt(5) ~= 2.236이라 speed_limit 쪽이 더 빡빡하다


def test_safety_speed_limit_releases_immediately_after_disconnect():
    core = make_core(zones=[], decel_mps2=1.0, max_linear_velocity_mps=2.0)
    core.update(0.0, [], (0.0, 0.0), safety_speed_limit_mps=0.0)
    _, capped, _, _ = core.update(1.0, [], (0.0, 0.0), safety_speed_limit_mps=0.0)
    assert capped == pytest.approx(1.0)
    # 노드가 끊김(타임아웃)으로 보면 None을 넘긴다 - 완화라 바로 반영한다(제한 없음)
    _, released, _, _ = core.update(1.1, [], (0.0, 0.0), safety_speed_limit_mps=None)
    assert released is None


# --- GRANT_REVOKED(교착 해소, 10/11 결정): APPROACHING → BLOCKED(반납 후 재시도) ---


def test_approaching_revoked_releases_and_retries_like_blocked():
    core = make_core(retry_period_s=5.0)
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    warning = core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_REVOKED, None, 3, '')
    assert warning is not None and 'z1' in warning
    assert core.phase('z1') is Phase.BLOCKED

    # 다음 틱에 반납(RELEASE)을 보낸다 - REJECTED와 달리 이미 허가를 쥐고 있었어서다
    outgoing, _, _, _ = core.update(0.1, path, (2.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_RELEASE)]

    # retry_period_s 전에는 재시도하지 않고, 계속 멈춰 세운다
    outgoing, cap, _, _ = core.update(4.9, path, (2.0, 0.0))
    assert outgoing == []
    assert cap is not None

    # retry_period_s(5.0, REVOKED를 받은 시각부터) 뒤 새 request_id로 재시도
    outgoing, _, _, _ = core.update(5.0, path, (2.0, 0.0))
    assert core.phase('z1') is Phase.APPROACHING
    assert len(outgoing) == 1 and outgoing[0].type == TYPE_ACCESS
    assert outgoing[0].request_id == rid + 1
    assert core.grant('z1') is None


# --- GRANT_REVOKED: INSIDE → BACKING(직접 후진) → margin에서 반납 → IDLE ---


def _enter_zone_and_revoke(core, zone_id='z1', revoke_at=6.0):
    """구역 안(x=5.0)까지 들어가 INSIDE가 된 뒤 REVOKED를 받는다. request_id를 돌려준다."""
    path = straight_path(2.0, 10.0)
    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', zone_id, rid, GRANT_GRANTED, 100.0, 0, 'amr_01')
    core.update(5.0, straight_path(5.0, 10.0), (5.0, 0.0))
    assert core.phase(zone_id) is Phase.INSIDE
    warning = core.on_grant(revoke_at, 'amr_01', zone_id, rid, GRANT_REVOKED, None, 3, '')
    assert warning is not None and zone_id in warning
    assert core.phase(zone_id) is Phase.BACKING
    return rid


def test_inside_revoked_backs_out_decelerates_then_releases_and_returns_idle():
    # dt를 1.0 s씩 줘서(decel_mps2=1.0, backing_speed_mps=0.15) 매 틱 목표 속도에 바로 닿게 하고
    # - ramp 자체의 가감속 속도는 test_geometry.py의 ramp_speed 테스트가 따로 본다 - 여기서는
    # 구역을 벗어난 뒤 margin 앞에서 감속해 정확히 멈추고 반납하는 상태 기계만 본다.
    core = make_core(backing_speed_mps=0.15, backing_margin_m=0.3, decel_mps2=1.0)
    path = straight_path(2.0, 10.0)
    rid = _enter_zone_and_revoke(core)

    # 첫 BACKING 틱(x=5.0, 구역 안)은 시드 틱이다(dt=0, 아직 가속 기준 시각이 없다) - ramp_cap_down과
    # 같은 패턴. backing_since·backing_last_t가 여기서 7.0으로 잡힌다. last_sent(0.0, 처음 요청
    # 이후 한 번도 안 바뀜)로부터 resend_period_s(1.0)가 지나 ACCESS도 재전송된다(#137 하연
    # 두 번째 리뷰 - BACKING 중에도 계속 재전송해 서버가 구역을 안 넘기게 한다).
    outgoing, cap, backing, errors = core.update(7.0, path, (5.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]
    assert cap is None and errors == []
    assert backing == pytest.approx(0.0)
    assert core.phase('z1') is Phase.BACKING

    # dt=1.0 s(여전히 구역 안) - 목표 속도(0.15)까지 가속. resend_period_s가 또 지나 재전송
    outgoing, _, backing, _ = core.update(8.0, path, (5.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]
    assert backing == pytest.approx(-0.15)

    # 막 구역을 벗어났다(x=4.9) - margin(0.3 m)까지 아직 0.3 m 남아 그대로 순항
    outgoing, _, backing, _ = core.update(9.0, path, (4.9, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]
    assert backing == pytest.approx(-0.15)

    # margin까지 0.01 m 남음 - speed_cap_for_stop(0.01, 0, 1.0)로 감속
    outgoing, _, backing, _ = core.update(10.0, path, (4.61, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]
    assert backing == pytest.approx(-math.sqrt(2.0 * 1.0 * 0.01), abs=1e-6)

    # margin(0.3 m)에 닿았다 - 정지·반납·IDLE
    outgoing, cap, backing, errors = core.update(11.0, path, (4.6, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_RELEASE)]
    assert backing == pytest.approx(0.0)
    assert core.phase('z1') is Phase.IDLE

    # 그 뒤로는 평소처럼 새 request_id로 다시 접근한다
    outgoing, _, _, _ = core.update(12.0, path, (2.0, 0.0))
    assert outgoing[0].request_id == rid + 1


# --- BACKING 중 safety/status CRITICAL(speed_limit 0) (#137 지수 리뷰) ---


def test_backing_critical_speed_limit_holds_zero_until_timeout_then_failed():
    # safety/status가 CRITICAL(speed_limit 0)로 막혀 있으면 후진 속도는 0을 유지한다(실제로 못
    # 나가므로) - 그래도 backing_timeout_s가 지나면 (총 이동 거리는 0이어도) 경과 시간만으로
    # failed가 된다 - 영원히 멈춰 있지 않고 결국 수동 확인을 요청한다.
    core = make_core(backing_speed_mps=0.15, backing_timeout_s=10.0, backing_max_distance_m=100.0,
                      decel_mps2=1.0)
    path = straight_path(2.0, 10.0)
    _enter_zone_and_revoke(core)

    core.update(7.0, path, (5.0, 0.0), safety_speed_limit_mps=0.0)  # 시드 틱 - backing_since=7.0
    outgoing, cap, backing, errors = core.update(8.0, path, (5.0, 0.0), safety_speed_limit_mps=0.0)
    assert backing == pytest.approx(0.0)
    assert core.phase('z1') is Phase.BACKING  # 아직 시간 한도(10s)는 안 넘었다

    outgoing, cap, backing, errors = core.update(17.1, path, (5.0, 0.0), safety_speed_limit_mps=0.0)
    assert backing == pytest.approx(0.0)
    assert core.phase('z1') is Phase.FAILED  # 경과 10.1s > backing_timeout_s(10.0), 이동 거리는 0
    assert core.state_label(17.1) == 'failed'


def test_backing_critical_speed_limit_resumes_gradually_when_cleared():
    # CRITICAL이 중간에 풀리면(제한 없음) 후진을 다시 시작한다 - target 자체를 safety_cap으로
    # 묶어 둬서 ramp 상태가 CRITICAL 동안 0에 머물렀으므로, 풀렸을 때 바로 backing_speed_mps로
    # 급발진하지 않고 decel_mps2 이내로만 올라간다(0.05s 뒤엔 아직 0.05 m/s).
    core = make_core(backing_speed_mps=0.15, backing_margin_m=0.3, decel_mps2=1.0)
    path = straight_path(2.0, 10.0)
    _enter_zone_and_revoke(core)

    core.update(7.0, path, (5.0, 0.0), safety_speed_limit_mps=0.0)  # 시드 틱, CRITICAL
    outgoing, cap, backing, errors = core.update(8.0, path, (5.0, 0.0), safety_speed_limit_mps=0.0)
    assert backing == pytest.approx(0.0)  # CRITICAL 동안 0 유지

    outgoing, cap, backing, errors = core.update(8.05, path, (5.0, 0.0))  # CRITICAL 해제
    assert backing == pytest.approx(-0.05, abs=1e-6)  # 급발진(-0.15) 아니라 decel_mps2만큼만
    assert core.phase('z1') is Phase.BACKING


def test_backing_timeout_stops_with_error_and_becomes_failed():
    # #137 지수 리뷰: 안전 한도 초과 뒤에는 BACKING에 계속 머무는 대신 FAILED로 바뀐다 - 상태
    # 토픽에서 "아직 정상 후진 중"과 "한도를 넘어 멈춰 섰다"를 구분할 수 있게.
    core = make_core(backing_timeout_s=10.0, backing_max_distance_m=100.0)
    path = straight_path(2.0, 10.0)
    _enter_zone_and_revoke(core)

    core.update(7.0, path, (5.0, 0.0))  # 첫 BACKING 틱 - backing_since가 여기서 7.0으로 잡힌다
    outgoing, cap, backing, errors = core.update(17.1, path, (4.9, 0.0))  # 경과 10.1 s > 10.0 s
    # fail-closed: 반납하지 않고 멈춰 세운다. ACCESS 재전송은 여전히 나간다(#137 하연 두 번째
    # 리뷰 - FAILED여도 계속 보낸다)
    assert [(o.zone_id, o.type) for o in outgoing] == [('z1', TYPE_ACCESS)]
    assert backing == pytest.approx(0.0)
    assert len(errors) == 1 and 'z1' in errors[0]
    assert core.phase('z1') is Phase.FAILED  # 멈춰 선 채 그대로 - 수동 확인 필요
    assert core.state_label(17.1) == 'failed'

    # 계속 0만 내고, ERROR는 한 번만 남긴다
    outgoing2, _, backing2, errors2 = core.update(18.0, path, (4.9, 0.0))
    assert outgoing2 == [] and backing2 == pytest.approx(0.0) and errors2 == []
    assert core.phase('z1') is Phase.FAILED


def test_backing_max_distance_stops_with_error_and_becomes_failed():
    core = make_core(backing_max_distance_m=1.0, backing_timeout_s=1000.0)
    path = straight_path(2.0, 10.0)
    _enter_zone_and_revoke(core)

    core.update(7.0, path, (5.0, 0.0))  # backing_start_xy = (5.0, 0.0)
    outgoing, _, backing, errors = core.update(8.0, path, (3.9, 0.0))  # 1.1 m 이동 > 1.0 m
    # ACCESS 재전송은 여전히 나간다(#137 하연 두 번째 리뷰 - FAILED여도 계속 보낸다)
    assert [(o.zone_id, o.type) for o in outgoing] == [('z1', TYPE_ACCESS)]
    assert backing == pytest.approx(0.0)
    assert len(errors) == 1 and 'z1' in errors[0]
    assert core.phase('z1') is Phase.FAILED
    assert core.state_label(8.0) == 'failed'


def test_failed_outranks_inside_in_state_label():
    # 우선순위 failed > backing > blocked > waiting > inside > approaching > idle (state_label
    # 참고). FAILED는 REVOKED(BACKING)를 거쳐야만 닿는데, REVOKED를 받으면 이제 다른 구역은 전부
    # 반납·IDLE로 돌아가므로(#137 하연 두 번째 리뷰 - test_revoked_locks_down_...) "z1 inside +
    # z2 failed"는 평소 흐름으로는 더 안 만들어진다 - 우선순위 비교 자체(state_label)만 상태를
    # 직접 넣어 확인한다.
    core = make_core(zones=[ZoneConfig('z1', RECT), ZoneConfig('z2', RECT)])
    core._state['z1'].phase = Phase.INSIDE
    core._state['z2'].phase = Phase.FAILED
    assert core.state_label(0.0) == 'failed'


def test_waiting_outranks_inside_in_state_label():
    # #137 지수 리뷰: 우선순위에서 waiting이 inside보다 먼저다 - 구역 A가 inside여도 구역 B가
    # waiting이면 전체 상태는 waiting이다. (A·B를 같은 위치에 둬 로봇을 한 번만 옮기면 둘 다 동시에
    # "안"에 있게 했다 - A는 허가를 받아 inside로, B는 허가 없이 둬 remaining=0 ≤ 임계값이라
    # waiting이 된다.)
    core = make_core(zones=[ZoneConfig('A', RECT), ZoneConfig('B', RECT)])
    path = straight_path(2.0, 10.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid_a = next(o.request_id for o in outgoing if o.zone_id == 'A')
    core.on_grant(0.0, 'amr_01', 'A', rid_a, GRANT_GRANTED, 100.0, 0, 'amr_01')
    # B는 허가를 안 줘서 APPROACHING에 그대로 남는다

    core.update(5.0, path, (5.0, 0.0))
    assert core.phase('A') is Phase.INSIDE
    assert core.phase('B') is Phase.APPROACHING

    assert core.state_label(5.0) == 'waiting'


# --- state_label (zone_client/state 토픽, 10/11 결정) ---


def test_state_label_idle_initially():
    core = make_core()
    assert core.state_label(0.0) == 'idle'


def test_state_label_approaching_right_after_trigger_far_from_stop_line():
    # #137 지수 리뷰: 3m 앞 요청 순간은 아직 멀어서(stop_margin_m + waiting_margin_m = 0.65 m보다
    # 먼 3.0 m) waiting이 아니라 approaching이다 - 속도 상한만 걸릴 뿐 아직 멈춰 기다리는 중이 아니다.
    core = make_core()
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert core.state_label(0.0) == 'approaching'


def test_state_label_waiting_near_stop_line_without_valid_grant():
    # 경계(x=5.0)까지 0.6 m(= stop_margin_m 0.5 + waiting_margin_m 0.15 = 0.65 m 이내) 남았고
    # 아직 응답이 없다 - 이제서야 waiting이다(#137 지수 두 번째 리뷰 - waiting_margin_m 기본값을
    # 0.5 → 0.15로 줄여서 그 지점의 속도 상한이 거의 0이 되게 했다 - speed_cap_for_stop은
    # stop_margin_m만 기준으로 하므로 remaining이 stop_margin_m(0.5)에 더 가까워야 상한도 더 낮다).
    core = make_core()
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    core.update(1.0, straight_path(4.4, 10.0), (4.4, 0.0))
    assert core.state_label(1.0) == 'waiting'


def test_state_label_approaching_once_granted_but_not_yet_inside():
    core = make_core()
    outgoing, _, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_GRANTED, 100.0, 0, 'amr_01')
    assert core.state_label(0.0) == 'approaching'


def test_state_label_blocked():
    core = make_core()
    outgoing, _, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_REJECTED, None, 1, '')
    assert core.state_label(0.0) == 'blocked'


def test_state_label_inside():
    core = make_core()
    outgoing, _, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    rid = outgoing[0].request_id
    core.on_grant(0.0, 'amr_01', 'z1', rid, GRANT_GRANTED, 100.0, 0, 'amr_01')
    core.update(5.0, straight_path(5.0, 10.0), (5.0, 0.0))
    assert core.state_label(5.0) == 'inside'


def test_state_label_backing():
    core = make_core()
    _enter_zone_and_revoke(core)
    assert core.state_label(6.0) == 'backing'


# --- #137 하연·지수 두 번째 리뷰 ---


def test_backing_resends_access_periodically_and_ignores_repeated_revoked():
    # 1. BACKING(FAILED 포함) 중에도 resend_period_s마다 같은 request_id로 ACCESS를 보낸다 -
    # 서버가 last_seen을 갱신해 구역을 안 넘기게 한다. 서버가 같은 REVOKED로 다시 답해도
    # on_grant가 phase(BACKING은 APPROACHING/INSIDE가 아니다)로 걸러 무시한다.
    core = make_core(resend_period_s=1.0)
    path = straight_path(2.0, 10.0)
    rid = _enter_zone_and_revoke(core)  # revoke_at=6.0 - last_sent는 처음 요청(t=0.0) 이후 안 바뀌었다

    # 첫 BACKING 틱(시드, t=6.5) - last_sent(0.0)로부터 6.5s 지나 바로 재전송된다
    outgoing, _, _, _ = core.update(6.5, path, (5.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]

    # resend_period_s(1.0) 전에는 다시 안 보낸다
    outgoing, _, _, _ = core.update(7.0, path, (5.0, 0.0))
    assert outgoing == []

    # 또 지나면 재전송
    outgoing, _, _, _ = core.update(7.6, path, (5.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_ACCESS)]

    warning = core.on_grant(7.6, 'amr_01', 'z1', rid, GRANT_REVOKED, None, 3, '')
    assert warning is None  # BACKING은 on_grant의 phase 필터에 안 걸린다 - 그냥 무시
    assert core.phase('z1') is Phase.BACKING


def test_backing_safety_limits_default_to_longest_zone_margin():
    # 2. 가장 긴 구역(zones.yaml narrow_02, 길이 5.0 m)을 backing_speed_mps(0.15 m/s)로
    # 빠져나오는 데 걸리는 시간(5.0 / 0.15 ≈ 33.3 s)에 여유를 더해 45 s, 거리는 margin까지
    # 더해 6.0 m로 둔다 - 더는 서버 release_timeout_s(30 s)보다 작아야 할 필요가 없다(1번
    # 재전송 덕분에 서버가 구역을 넘겨버릴 일이 없어서다).
    config = ZoneClientConfig(robot_id='amr_01')
    assert config.backing_timeout_s == 45.0
    assert config.backing_max_distance_m == 6.0


def test_revoked_locks_down_other_zones_until_recovered():
    # 3. 구역 A가 REVOKED(BLOCKED로)면 구역 B의 대기 중 요청은 반납되고, A가 다시 IDLE로
    # 돌아갈 때까지 B는 새로 트리거되지 않는다 - 교착 해소에 집중한다.
    core = make_core(zones=[ZoneConfig('A', (5.0, 6.0, -1.0, 1.0)),
                             ZoneConfig('B', (8.0, 9.0, -1.0, 1.0))],
                      retry_period_s=5.0)
    path = straight_path(2.0, 12.0)

    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid_a = next(o.request_id for o in outgoing if o.zone_id == 'A')
    assert core.phase('B') is Phase.IDLE  # 아직 lookahead_m 밖

    core.on_grant(0.0, 'amr_01', 'A', rid_a, GRANT_REVOKED, None, 3, '')
    assert core.phase('A') is Phase.BLOCKED

    # B가 범위 안(remaining=3.0<=trigger_distance_m)에 들어와도 lockdown 중이라 안 트리거된다.
    # A의 pending_release(RELEASE)는 이 틱에 나간다.
    outgoing, _, _, _ = core.update(0.1, path, (5.0, 0.0))
    assert core.phase('B') is Phase.IDLE
    assert any(o.zone_id == 'A' and o.type == TYPE_RELEASE for o in outgoing)

    # 경로가 바뀌어 A를 더는 지나지 않는다 - BLOCKED가 바로 IDLE로 돌아간다(이미 반납했으니
    # 또 반납하지 않는다)
    other_path = [(20.0 + i * 0.1, 0.0) for i in range(100)]
    core.update(1.0, other_path, (20.0, 0.0))
    assert core.phase('A') is Phase.IDLE

    # lockdown이 풀렸다 - B가 다시 범위 안이면 이제 트리거된다
    outgoing, _, _, _ = core.update(1.1, path, (5.0, 0.0))
    assert core.phase('B') is Phase.APPROACHING
    assert any(o.zone_id == 'B' and o.type == TYPE_ACCESS for o in outgoing)


def test_approaching_revoked_already_inside_goes_to_backing_not_blocked():
    # 4. 응답이 오기 전에 이미 경계를 넘었으면(APPROACHING인데 실제로는 구역 안) BLOCKED(반납 후
    # 재시도)가 아니라 BACKING으로 간다 - 반납해도 이미 안에 있어서 의미가 없다.
    core = make_core()
    path = straight_path(2.0, 10.0)
    outgoing, _, _, _ = core.update(0.0, path, (2.0, 0.0))
    rid = outgoing[0].request_id

    # 허가가 없어 INSIDE는 못 되고 APPROACHING에 남지만, 실제 위치(self._last_robot_xy)는
    # 이미 구역 안(x=5.0)이다
    core.update(0.5, path, (5.0, 0.0))
    assert core.phase('z1') is Phase.APPROACHING

    warning = core.on_grant(0.5, 'amr_01', 'z1', rid, GRANT_REVOKED, None, 3, '')
    assert warning is not None and '이미 구역 안' in warning
    assert core.phase('z1') is Phase.BACKING


def test_waiting_margin_m_defaults_to_small_value_near_zero_speed():
    # 5. waiting_margin_m 기본값을 0.5 → 0.15로 줄였다(지수) - waiting이 뜨는 지점(remaining =
    # stop_margin_m + waiting_margin_m)의 속도 상한이 거의 0이어야 한다.
    config = ZoneClientConfig(robot_id='amr_01')
    assert config.waiting_margin_m == 0.15
    cap_at_waiting_threshold = speed_cap_for_stop(
        config.stop_margin_m + config.waiting_margin_m, config.stop_margin_m, config.decel_mps2)
    assert cap_at_waiting_threshold == pytest.approx(math.sqrt(2 * 1.0 * 0.15), abs=1e-6)
    assert cap_at_waiting_threshold < 0.6  # margin 0.5였을 때는 sqrt(2*1.0*0.5) = 1.0 m/s였다


# --- 붙어 있는 두 구역 (fleet_deadlock 실험: 통로 ②를 x -1.9에서 서쪽·동쪽 구역으로 나눔) ---
# 서쪽 구역 INSIDE인 채로 동쪽 구역 허가가 QUEUED면, 동쪽 경계 stop_margin_m(0.5 m) 앞에서 서야 한다.

WEST = (-4.4, -1.9, -1.4, -0.8)
EAST = (-1.9, 0.6, -1.4, -0.8)
CORRIDOR_Y = -1.1


def adjacent_core():
    return make_core(zones=[ZoneConfig('west', WEST), ZoneConfig('east', EAST)])


def answer(core, now, outgoing, lease_s=5.0):
    """서버 흉내: 서쪽은 허가, 동쪽은 다른 로봇이 쥐고 있어 대기열(QUEUED)."""
    for o in outgoing:
        if o.type != TYPE_ACCESS:
            continue
        if o.zone_id == 'west':
            core.on_grant(now, 'amr_01', 'west', o.request_id, GRANT_GRANTED, now + lease_s, 0, 'amr_01')
        else:
            core.on_grant(now, 'amr_01', 'east', o.request_id, GRANT_QUEUED, None, 0, 'amr_02')


def test_adjacent_zone_queued_cap_zero_at_stop_line_while_inside_west():
    core = adjacent_core()
    now = 0.0
    # 서쪽 구역 3 m 앞에서 출발해 서쪽 구역 안(동쪽 경계 0.5 m 앞)까지 순간이동하며 상태를 만든다
    for x in (-7.3, -5.0, -4.0, -3.0):
        now += 1.0
        outgoing, _, _, _ = core.update(now, straight_path(x, 2.0, y=CORRIDOR_Y), (x, CORRIDOR_Y))
        answer(core, now, outgoing)
    assert core.phase('west') is Phase.INSIDE
    assert core.phase('east') is Phase.APPROACHING
    assert core.grant('east') == GRANT_QUEUED

    now += 1.0
    stop_x = EAST[0] - 0.5
    _, cap, _, _ = core.update(now, straight_path(stop_x, 2.0, y=CORRIDOR_Y), (stop_x, CORRIDOR_Y))
    assert cap == pytest.approx(0.0)


def test_adjacent_zone_queued_robot_stops_before_east_boundary():
    # 주행 흉내: 매 틱 Nav2 경로(로봇 앞부터)를 새로 받고, 명령 선속도 0.5 m/s를 상한으로 자른 만큼 움직인다
    core = adjacent_core()
    dt, x, now = 0.1, -8.0, 0.0
    for _ in range(600):
        now += dt
        outgoing, cap, _, _ = core.update(now, straight_path(x, 2.0, step=0.05, y=CORRIDOR_Y), (x, CORRIDOR_Y))
        answer(core, now, outgoing)
        v = 0.5 if cap is None else min(0.5, cap)
        x += v * dt
    assert core.phase('west') is Phase.INSIDE
    assert core.grant('east') == GRANT_QUEUED
    # 정지선(동쪽 경계 0.5 m 앞)을 넘지 않는다. 한 틱 이동(0.05 m) 여유만 둔다
    assert x <= EAST[0] - 0.5 + 0.05, f'허가 없이 정지선을 넘음: x={x:.3f}'


def test_adjacent_zone_queued_detour_path_keeps_stop_cap():
    # 교착 중 상대 로봇(amr_02)이 동쪽 구역을 막고 있으면 Nav2가 북쪽으로 돌아가는 경로를 낼 수 있다.
    # 그동안 컨트롤러가 전진 명령을 계속 내도, 허가 없는 구역 앞 정지선은 지켜야 한다
    core = adjacent_core()
    dt, x, now, detour_ticks = 0.1, -8.0, 0.0, 0
    for _ in range(600):
        now += dt
        if x >= -3.5 and detour_ticks < 30:  # 정지선 1.1 m 앞부터 3초 동안 우회 경로
            path = [(x - 0.05 * i, CORRIDOR_Y) for i in range(1, 40)] + [(-6.0, 1.0), (2.0, 1.0)]
            detour_ticks += 1
        else:
            path = straight_path(x, 2.0, step=0.05, y=CORRIDOR_Y)
        outgoing, cap, _, _ = core.update(now, path, (x, CORRIDOR_Y))
        answer(core, now, outgoing)
        v = 0.5 if cap is None else min(0.5, cap)
        x += v * dt
    assert x <= EAST[0] - 0.5 + 0.05, f'허가 없이 정지선을 넘음: x={x:.3f}'


def test_dropped_from_path_persistent_far_revisit_releases_after_drop_grace():
    # fleet_deadlock #177/#189 회귀(10/18 하연 수정): "경로에 있음/없음" 판정 자체를 lookahead_m
    # 까지만 보게 좁혔다 - 예전엔(#66 원래 결정대로 끝까지 찾음) 뒤쪽 경유점에서나 다시 지나는 먼
    # 재방문도 "경로에 있음"으로 잡혀, 그게 매 틱 계속 발견되는 한 off_path_since가 한 번도 못
    # 차서 구역을 무기한 붙들 수 있었다(#189). 이 경로는 매 틱 계속 존재하되 lookahead_m(기본
    # 5.0)보다 훨씬 먼 재방문만 담고 있으니, 지금은 "경로에 없음"으로 보고 드롭 카운트가 쉬지
    # 않고 쌓여 drop_grace_s 뒤 반납해야 한다.
    core = make_core(drop_grace_s=3.0)
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert core.phase('z1') is Phase.APPROACHING

    # lookahead_m(기본 5.0)보다 훨씬 먼 재방문 - 로봇 바로 앞(2.0, 0.1)부터 시작해 멀리 돌아
    # 22.5 m 뒤에야 구역에 닿는다(_closest_index가 로봇과 가장 가까운 점부터 걷게 하려고 앞쪽에
    # 가까운 점을 둔다)
    far_revisit = [(2.0, 0.1), (2.0, 5.0), (2.0, 10.0), (5.5, 10.0), (5.5, 0.0)]
    for i in range(1, 50):  # 10 Hz 틱으로 drop_grace_s(3초)를 충분히 넘길 때까지
        now = round(float(i) * 0.1, 1)
        core.update(now, far_revisit, (2.0, 0.0))
        if core.phase('z1') is Phase.IDLE:
            break

    # drop_grace_s(3 초) 안에 반납하고 IDLE로 돌아가야 한다 - 계속 "발견"되는 먼 재방문에
    # 무기한 붙들려 있으면 안 된다
    assert core.phase('z1') is Phase.IDLE


def test_1hz_replan_flicker_keeps_waiting_without_release():
    # 전역 경로가 1 Hz로 다시 계산되면서, 구역이 경로에 1초 있었다 1초 없었다를 반복하는 현실적인
    # 흔들림(0.1초 틱 하나가 아니라 실제 재계획 주기 전체) - 10/18 하연 리뷰로 "경로에 있음/없음"
    # 판정을 lookahead_m까지로 좁힌 뒤로는, 있는 동안(1초)은 매 틱 정상적으로 다시 "경로에 있음"
    # 으로 잡혀 off_path_since를 바로 지우므로(별도 유지 시간 없음), 없는 동안(1초)이
    # drop_grace_s(3초)보다 짧은 한 반납이 일어나지 않아야 한다.
    core = make_core(drop_grace_s=3.0, resend_period_s=1.0)
    near_path = straight_path(2.0, 10.0)
    off_path = DETOUR

    now = 0.0
    sent_release = False
    for i in range(1, 61):  # 10 Hz 틱으로 6초(1초 on/off 3쌍)
        now = round(i * 0.1, 1)
        on = (int(now) % 2) == 0  # [0,1) on, [1,2) off, [2,3) on, ...
        path = near_path if on else off_path
        outgoing, cap, _, _ = core.update(now, path, (2.0, 0.0))
        if any(o.type == TYPE_RELEASE for o in outgoing):
            sent_release = True
        assert cap is not None  # 반납되지 않는 한 정지 상한(직선 또는 경로 거리)은 계속 걸린다

    assert not sent_release, '1초 on/off 흔들림만으로는 drop_grace_s(3초)를 못 채우니 반납하면 안 된다'
    assert core.phase('z1') is Phase.APPROACHING


def test_long_standing_wait_single_drop_tick_starts_grace_instead_of_releasing():
    # core.py 389행류 버그(스테일 off_path_since로 바로 반납) 재발 방지: 구역을 10초 동안 계속
    # 요청하며 기다린(이미 GRANT_QUEUED) 상태에서 경로가 '딱 한 틱'만 놓쳐도, 그 묵은 대기
    # 흔적 때문에 바로 반납하면 안 된다 - 그 틱에 off_path_since를 "지금"으로 새로 잡고 drop_grace_s
    # 부터 다시 센다("대기부터").
    core, rid = _queued_core()
    near_path = straight_path(2.0, 10.0)
    now = 0.0
    for i in range(1, 101):  # 10 Hz 틱으로 10초 동안 계속 경로에 잡혀 있다(흔적 축적)
        now = round(i * 0.1, 1)
        core.update(now, near_path, (2.0, 0.0))
    assert core.phase('z1') is Phase.APPROACHING and core.grant('z1') == GRANT_QUEUED

    # 한 틱만 경로에서 빠진다
    drop_tick = round(now + 0.1, 1)
    outgoing, cap, _, _ = core.update(drop_tick, DETOUR, (2.0, 0.0))
    assert outgoing == [], '10초짜리 대기 흔적 때문에 한 틱만 빠져도 바로 반납하면 안 된다'
    assert core.phase('z1') is Phase.APPROACHING and core.grant('z1') == GRANT_QUEUED

    # drop_grace_s(3초)가 새로 다 차야 반납한다 - 묵은 흔적을 이어 세면 더 일찍 반납될 것이다
    just_before = round(drop_tick + 3.0 - 0.1, 1)
    outgoing, _, _, _ = core.update(just_before, DETOUR, (2.0, 0.0))
    assert all(o.type != TYPE_RELEASE for o in outgoing), 'grace가 drop_tick부터 새로 시작해야 한다'
    assert core.phase('z1') is Phase.APPROACHING

    past_grace = round(drop_tick + 3.0 + 0.1, 1)
    outgoing, _, _, _ = core.update(past_grace, DETOUR, (2.0, 0.0))
    assert [(o.zone_id, o.request_id, o.type) for o in outgoing] == [('z1', rid, TYPE_RELEASE)]
    assert core.phase('z1') is Phase.IDLE


# 사각형 여러 개로 된 구역 (areas_world, 식당 '#'자 통로망): x 5~6 남북 통로와 x 7~8 남북 통로가 틈(6~7)을 두고 한 구역
SPLIT = ZoneConfig('net', (5.0, 6.0, -1.0, 1.0), ((7.0, 8.0, -1.0, 1.0),))


def enter_split(core, path):
    core.update(0.0, path, (2.0, 0.0))
    core.on_grant(0.0, 'amr_01', 'net', 1, GRANT_GRANTED, 100.0, 0, 'amr_01')
    core.update(0.1, path, (5.5, 0.0))
    assert core.phase('net') is Phase.INSIDE


def test_split_zone_triggers_on_the_nearest_part_and_counts_any_part_as_inside():
    core = make_core(zones=[ZoneConfig('net', (7.0, 8.0, -1.0, 1.0), ((5.0, 6.0, -1.0, 1.0),))])
    outgoing, cap, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert [(o.zone_id, o.type) for o in outgoing] == [('net', TYPE_ACCESS)]
    assert cap == pytest.approx(speed_cap_for_stop(3.0, 0.5, 1.0))    # 먼 사각형(7)이 아니라 가까운 사각형(5)까지
    core.on_grant(0.0, 'amr_01', 'net', 1, GRANT_GRANTED, 100.0, 0, 'amr_01')
    core.update(0.1, straight_path(5.5, 10.0), (5.5, 0.0))
    assert core.phase('net') is Phase.INSIDE


def test_split_zone_is_held_through_the_gap_when_the_path_goes_back_in():
    core = make_core(zones=[SPLIT])
    enter_split(core, straight_path(2.0, 10.0))
    outgoing, _, _, _ = core.update(0.2, straight_path(6.5, 10.0), (6.5, 0.0))    # 틈, 경로는 0.5 m 앞에서 다시 들어간다
    assert core.phase('net') is Phase.INSIDE
    assert all(o.type != TYPE_RELEASE for o in outgoing)
    core.update(0.3, straight_path(7.5, 10.0), (7.5, 0.0))
    assert core.phase('net') is Phase.INSIDE


def test_split_zone_is_released_after_leaving_the_last_part():
    core = make_core(zones=[SPLIT])
    enter_split(core, straight_path(2.0, 12.0))
    core.update(0.2, straight_path(7.5, 12.0), (7.5, 0.0))
    outgoing, _, _, _ = core.update(0.3, straight_path(8.5, 12.0), (8.5, 0.0))
    assert [(o.zone_id, o.type) for o in outgoing] == [('net', TYPE_RELEASE)]
    assert core.phase('net') is Phase.IDLE


def test_split_zone_is_released_in_the_gap_when_the_path_turns_away():
    core = make_core(zones=[SPLIT])
    enter_split(core, straight_path(2.0, 10.0))
    away = [(6.5, 0.1 * i) for i in range(1, 60)]     # 틈에서 북쪽으로 빠져나간다
    outgoing, _, _, _ = core.update(0.2, away, (6.5, 0.0))
    assert [(o.zone_id, o.type) for o in outgoing] == [('net', TYPE_RELEASE)]


# 허가를 받고도 못 들어감 (enter_timeout_s, 11/29 5대 블록 집중: 허가를 쥔 로봇이 입구 앞에서 멈춰 3대가 1,000 s 기다림)


def _granted_at_door(core, t=1.0, lease_s=5.0):
    path = straight_path(2.0, 10.0)
    core.update(0.0, path, (2.0, 0.0))
    core.on_grant(t, 'amr_01', 'z1', 1, GRANT_GRANTED, t + lease_s, 0, 'amr_01')
    return path


def test_holder_stuck_at_the_door_releases_and_queues_again():
    core = make_core(enter_timeout_s=30.0, retry_period_s=5.0)
    _granted_at_door(core, t=1.0)
    for t in range(2, 31):                                  # 4.4 m에서 움직이지 못한다 (lease는 재전송으로 연장)
        core.update(float(t), straight_path(4.4, 10.0), (4.4, 0.0))
        core.on_grant(float(t), 'amr_01', 'z1', 1, GRANT_GRANTED, t + 5.0, 0, 'amr_01')
    assert core.phase('z1') is Phase.APPROACHING
    outgoing, cap, _, errors = core.update(31.5, straight_path(4.4, 10.0), (4.4, 0.0))
    assert core.phase('z1') is Phase.BLOCKED and errors
    assert cap == pytest.approx(speed_cap_for_stop(0.6, 0.5, 1.0))      # 허가가 없으니 다시 정지선 감속
    outgoing, _, _, _ = core.update(31.6, straight_path(4.4, 10.0), (4.4, 0.0))
    assert [(o.request_id, o.type) for o in outgoing] == [(1, TYPE_RELEASE)]
    outgoing, _, _, _ = core.update(36.6, straight_path(4.4, 10.0), (4.4, 0.0))
    assert [(o.request_id, o.type) for o in outgoing] == [(2, TYPE_ACCESS)]      # 새 id로 줄 뒤에


def test_holder_that_enters_in_time_keeps_the_grant():
    core = make_core(enter_timeout_s=30.0)
    path = _granted_at_door(core, t=1.0, lease_s=100.0)
    core.update(20.0, path, (5.5, 0.0))
    assert core.phase('z1') is Phase.INSIDE
    _, _, _, errors = core.update(60.0, path, (5.5, 0.0))
    assert core.phase('z1') is Phase.INSIDE and not errors


def test_enter_timeout_zero_keeps_waiting_with_the_grant():
    core = make_core(enter_timeout_s=0.0)
    _granted_at_door(core, t=1.0)
    for t in range(2, 100, 5):
        core.update(float(t), straight_path(4.4, 10.0), (4.4, 0.0))
        core.on_grant(float(t), 'amr_01', 'z1', 1, GRANT_GRANTED, t + 5.0, 0, 'amr_01')
    assert core.phase('z1') is Phase.APPROACHING


# 통로망 묶음 예약 (group): A(x 5~6), B(x 7~8)가 경로 위, C는 경로 밖. 통로망에 들어가기 전에 A·B를 한꺼번에 받는다
NET = [ZoneConfig('A', (5.0, 6.0, -1.0, 1.0), group='g'), ZoneConfig('B', (7.0, 8.0, -1.0, 1.0), group='g'),
       ZoneConfig('C', (5.0, 6.0, 3.0, 4.0), group='g')]


def grant(core, zone, rid, t, lease=100.0):
    core.on_grant(t, 'amr_01', zone, rid, GRANT_GRANTED, t + lease, 0, 'amr_01')


def test_bundle_requests_every_zone_on_the_path_at_once():
    core = make_core(zones=NET)
    outgoing, cap, _, _ = core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    assert sorted((o.zone_id, o.type) for o in outgoing) == [('A', TYPE_ACCESS), ('B', TYPE_ACCESS)]   # C는 안 지난다
    assert cap == pytest.approx(speed_cap_for_stop(3.0, 0.5, 1.0))       # 통로망 입구(A, 3 m)에서 선다


def test_bundle_waits_at_the_entrance_until_every_zone_is_granted():
    core = make_core(zones=NET)
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    grant(core, 'A', core.request_id('A'), 0.1)
    _, cap, _, _ = core.update(0.2, straight_path(4.4, 10.0), (4.4, 0.0))
    assert cap == pytest.approx(speed_cap_for_stop(0.6, 0.5, 1.0))       # A만 받으면 아직 A 입구에서 (B를 기다린다)
    grant(core, 'B', core.request_id('B'), 0.3)
    _, cap, _, _ = core.update(0.4, straight_path(4.4, 10.0), (4.4, 0.0))
    assert cap is None


def test_bundle_releases_each_zone_as_the_robot_leaves_it():
    core = make_core(zones=NET)
    core.update(0.0, straight_path(2.0, 12.0), (2.0, 0.0))
    grant(core, 'A', core.request_id('A'), 0.1)
    grant(core, 'B', core.request_id('B'), 0.1)
    core.update(1.0, straight_path(5.5, 12.0), (5.5, 0.0))
    assert core.phase('A') is Phase.INSIDE and core.phase('B') is Phase.APPROACHING
    outgoing, cap, _, _ = core.update(2.0, straight_path(6.5, 12.0), (6.5, 0.0))       # A를 나와 B로 가는 중
    assert [o.zone_id for o in outgoing if o.type == TYPE_RELEASE] == ['A'] and cap is None
    assert core.phase('B') is Phase.APPROACHING                                          # B는 계속 쥔다 (연장 재전송)
    core.update(3.0, straight_path(7.5, 12.0), (7.5, 0.0))
    assert core.phase('B') is Phase.INSIDE
    outgoing, _, _, _ = core.update(4.0, straight_path(8.5, 12.0), (8.5, 0.0))
    assert [(o.zone_id, o.type) for o in outgoing] == [('B', TYPE_RELEASE)]


def test_bundle_granted_but_stuck_outside_releases_everything():
    core = make_core(zones=NET, enter_timeout_s=30.0)
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    grant(core, 'A', core.request_id('A'), 1.0)
    grant(core, 'B', core.request_id('B'), 20.0)      # 묶음이 다 된 시각은 20 s
    _, _, _, errors = core.update(45.0, straight_path(4.4, 10.0), (4.4, 0.0))
    assert not errors                                  # 20 s부터 25 s - 아직
    _, _, _, errors = core.update(51.0, straight_path(4.4, 10.0), (4.4, 0.0))
    assert errors and core.phase('A') is Phase.BLOCKED and core.phase('B') is Phase.BLOCKED
    outgoing, _, _, _ = core.update(51.1, straight_path(4.4, 10.0), (4.4, 0.0))
    assert sorted((o.zone_id, o.type) for o in outgoing) == [('A', TYPE_RELEASE), ('B', TYPE_RELEASE)]


def test_bundle_inside_the_network_does_not_time_out():
    core = make_core(zones=NET, enter_timeout_s=30.0)
    core.update(0.0, straight_path(2.0, 12.0), (2.0, 0.0))
    grant(core, 'A', core.request_id('A'), 0.1)
    grant(core, 'B', core.request_id('B'), 0.1)
    core.update(1.0, straight_path(5.5, 12.0), (5.5, 0.0))
    _, _, _, errors = core.update(60.0, straight_path(5.6, 12.0), (5.6, 0.0))      # A 안에서 오래 걸려도 B는 쥔다
    assert not errors and core.phase('B') is Phase.APPROACHING


def test_bundle_revoked_releases_the_rest_and_asks_again_after_retry():
    core = make_core(zones=NET, retry_period_s=5.0)
    core.update(0.0, straight_path(2.0, 10.0), (2.0, 0.0))
    grant(core, 'A', core.request_id('A'), 0.1)
    core.on_grant(0.2, 'amr_01', 'B', core.request_id('B'), GRANT_REVOKED, None, 3, 'amr_02')   # 교착 해소
    outgoing, _, _, _ = core.update(0.3, straight_path(3.0, 10.0), (3.0, 0.0))
    assert ('A', TYPE_RELEASE) in [(o.zone_id, o.type) for o in outgoing] and core.phase('A') is Phase.IDLE
    core.update(0.4, straight_path(3.0, 10.0), (3.0, 0.0))                         # B 반납 (BLOCKED)
    outgoing, _, _, _ = core.update(5.5, straight_path(3.0, 10.0), (3.0, 0.0))     # B 재시도
    outgoing += core.update(5.6, straight_path(3.0, 10.0), (3.0, 0.0))[0]          # 다음 틱에 A도 다시
    assert sorted((o.zone_id, o.type) for o in outgoing) == [('A', TYPE_ACCESS), ('B', TYPE_ACCESS)]
