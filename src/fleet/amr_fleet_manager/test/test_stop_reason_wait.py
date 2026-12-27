"""관제가 로봇 정지 이유 중 대기(WAIT_*)를 안 움직이는 로봇 판정에서 빼는 규칙 (fleet_manager_node, ROS 노드 없이)."""

import pytest

pytest.importorskip('amr_msgs')
from amr_fleet_manager.fleet_manager_node import WAIT_REASONS, is_wait_reason, stop_wait_counts  # noqa: E402
from amr_msgs.msg import StopReason  # noqa: E402


def test_only_waits_are_excluded():
    assert set(WAIT_REASONS) == {'WAIT_GUEST', 'WAIT_ROBOT', 'WAIT_ZONE'}
    for reason in (StopReason.RECOVERING, StopReason.BLOCKED, StopReason.SAFETY_STOP, StopReason.MOVING,
                   StopReason.LOCALIZATION, StopReason.IDLE):
        assert not is_wait_reason(reason)   # 막힘·복구·안전 정지는 서버가 세야 한다


def test_stale_or_too_long_wait_counts_again():
    assert stop_wait_counts('WAIT_GUEST', age_s=0.5, waited_s=40.0, stale_s=3.0, wait_cap_s=120.0)
    assert not stop_wait_counts('WAIT_GUEST', age_s=5.0, waited_s=40.0, stale_s=3.0, wait_cap_s=120.0)   # 끊김
    assert not stop_wait_counts('WAIT_GUEST', age_s=0.5, waited_s=130.0, stale_s=3.0, wait_cap_s=120.0)  # 비키지 않는 손님
    assert stop_wait_counts('WAIT_ZONE', age_s=0.5, waited_s=500.0, stale_s=3.0, wait_cap_s=0.0)         # 0이면 상한 없음
    assert not stop_wait_counts('RECOVERING', age_s=0.5, waited_s=1.0, stale_s=3.0, wait_cap_s=120.0)


def test_time_chain_with_waits_fits_under_server_stall():
    # 서버가 세는 시간 = 대기를 뺀 시간. 사다리 넘기기 45 s(대기 빼고) < 서버 stall 60 s 이므로 순서가 지켜진다.
    # 대기 상한 120 s를 넘으면 서버가 센다: 120 + 60 = 180 s 뒤 넘김 (비키지 않는 손님 앞 무한 대기 방지)
    ladder_handoff, stall_s, wait_cap = 45.0, 60.0, 120.0
    assert ladder_handoff < stall_s < wait_cap
