"""손님 알림 시계 (announce.py): 대기 2 s 뒤 첫 알림, 8 s마다 다시, 3 s 넘게 끊겨야 새 대기."""

import json

import pytest

from amr_safety.announce import TEXT, AnnounceParams, GuestAnnouncer


def feed(a, start, stop, reason='WAIT_GUEST', step=1.0, track=7):
    out, now = [], start
    while now <= stop + 1e-9:
        x = a.update(now, reason, track)
        if x is not None:
            out.append((x.n, x.t))
        now += step
    return out


def test_first_announcement_after_two_seconds_then_backs_off_to_a_minute():
    a = GuestAnnouncer('amr_01')
    out = feed(a, 10.0, 260.0)
    assert out == [(1, 12.0), (2, 20.0), (3, 36.0), (4, 68.0), (5, 128.0), (6, 188.0), (7, 248.0)]
    assert a.total == 7


def test_no_announcement_while_moving_or_waiting_for_other_reasons():
    a = GuestAnnouncer('amr_01')
    for reason in ('MOVING', 'WAIT_ROBOT', 'WAIT_ZONE', 'RECOVERING', 'IDLE'):
        assert feed(a, 0.0, 20.0, reason=reason) == []


def test_short_flicker_does_not_restart_the_count():
    # 트랙이 2 s 깜빡여도 같은 대기: 처음부터 다시 알리지 않고 8 s 박자 그대로
    a = GuestAnnouncer('amr_01')
    out = feed(a, 0.0, 5.0)
    out += feed(a, 6.0, 7.0, reason='MOVING')
    out += feed(a, 8.0, 17.0)
    assert out == [(1, 2.0), (2, 10.0)]


def test_wait_ends_after_a_gap_and_the_next_wait_starts_from_one():
    a = GuestAnnouncer('amr_01')
    feed(a, 0.0, 11.0)                                  # 1·2번째 (2 s·10 s)
    assert feed(a, 12.0, 16.0, reason='MOVING') == []   # 5 s 지나감 > 3 s: 끝
    assert a.wait_start is None and a.n == 0
    assert feed(a, 17.0, 19.0) == [(1, 19.0)]
    assert a.total == 3


def test_gap_seen_only_when_waiting_resumes_still_restarts():
    # 정지 이유가 한동안 안 들어오다(노드가 안 부름) 다시 손님 대기여도, 끊긴 시간이 길면 새 대기
    a = GuestAnnouncer('amr_01')
    feed(a, 0.0, 2.0)
    assert feed(a, 20.0, 22.0) == [(1, 22.0)]


def test_json_carries_robot_count_track_and_text():
    a = GuestAnnouncer('amr_03')
    assert a.update(4.0, 'WAIT_GUEST', 12) is None
    msg = json.loads(a.update(6.0, 'WAIT_GUEST', 12).to_json())
    assert msg == {'robot_id': 'amr_03', 'kind': 'guest_wait', 'n': 1, 't': 6.0, 'wait_start': 4.0,
                   'track_id': 12, 'text': TEXT}


def test_guest_crossing_the_path_gets_no_announcement():
    # 걸어서 가로지르는 손님: 1.5 s 띠 안에 있다 지나감 → 알림 없음
    a = GuestAnnouncer('amr_01')
    assert feed(a, 0.0, 1.5, step=0.5) == []
    assert feed(a, 2.0, 10.0, reason='MOVING') == []
    assert a.total == 0


def test_params_checked():
    with pytest.raises(ValueError):
        AnnounceParams(first_s=-1.0)
    with pytest.raises(ValueError):
        AnnounceParams(repeat_s=0.0)
    with pytest.raises(ValueError):
        AnnounceParams(gap_s=-1.0)
    with pytest.raises(ValueError):
        AnnounceParams(repeat_s=8.0, repeat_max_s=4.0)
