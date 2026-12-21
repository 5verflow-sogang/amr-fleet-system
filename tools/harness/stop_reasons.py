"""정지 이유 기록(/<로봇>/stop_reason, amr_msgs/StopReason)으로 K1(갇히지 않음)을 계산한다 (ROS 없음).

K1 = 정지 이유가 갇힘 단계(RECOVERING·BLOCKED)에 있던 시간 합. 대기(WAIT_ZONE·WAIT_ROBOT·WAIT_GUEST)는 따로 센다 —
손님 앞에서 40 s 기다린 로봇은 갇힌 게 아니다 (최종설계_로직_1203 2절 K1, U8·U17).
넘기기 = BLOCKED로 들어간 횟수 (0이어야 한다).
장면 판정(scene.py)과 측정 요약(mppi_metrics.py)이 이 함수 하나를 쓴다. stop_reason 토픽이 없는 옛 기록은 None을 받아
예전 판정("못 움직인 최장")으로 돌아간다.

이유 이름은 amr_safety.stop_reason (= amr_msgs/StopReason 상수)과 같다. 하네스는 ROS 패키지를 안 읽으므로 여기 다시 적고
tests/test_stop_reasons.py가 같은지 본다.
"""

from __future__ import annotations

STUCK_REASONS = ('RECOVERING', 'BLOCKED')
WAIT_REASONS = ('WAIT_ZONE', 'WAIT_ROBOT', 'WAIT_GUEST')
REASONS = ('ESTOP', 'SENSOR', 'LOCALIZATION', 'WAIT_ZONE', 'WAIT_ROBOT', 'WAIT_GUEST', 'SAFETY_STOP', 'RECOVERING',
           'BLOCKED', 'MOVING', 'DOCKING', 'CHARGING', 'IDLE')


def changes(events):
    """[(t, 이유, ...)] (같은 이유가 1 Hz로 되풀이될 수 있음, t는 since 또는 받은 시각) → 이유가 바뀐 점만 [(t, 이유)].
    시각 순으로 정렬한다."""
    out = []
    for ev in sorted(events, key=lambda e: e[0]):
        t, reason = ev[0], ev[1]
        if out and out[-1][1] == reason:
            continue
        out.append((t, reason))
    return out


def reason_times(events, end_t, start_t=None):
    """이유별 시간 합 [s]. 구간 [start_t, end_t] 안만 센다 (start_t None이면 첫 기록부터).
    마지막 이유는 end_t까지 이어진 것으로 본다."""
    pts = changes(events)
    totals = {}
    for k, (t, reason) in enumerate(pts):
        nxt = pts[k + 1][0] if k + 1 < len(pts) else end_t
        if nxt is None:
            continue
        a = t if start_t is None else max(t, start_t)
        b = nxt if end_t is None else min(nxt, end_t)
        if b > a:
            totals[reason] = totals.get(reason, 0.0) + (b - a)
    return totals


def longest(events, reasons, end_t, start_t=None):
    """reasons 중 하나에 잇달아 머문 가장 긴 구간 (시간, 시작) 또는 (0.0, None). RECOVERING → BLOCKED처럼 갇힘 안에서
    바뀌어도 이어진 것으로 본다. 구간 [start_t, end_t] 안만 센다 (end_t 뒤에 시작한 머묾은 세지 않고, 걸친 머묾은 end_t에서 끊는다)."""
    pts = changes(events)
    best, best_t, run_t = 0.0, None, None
    for t, reason in pts + [(end_t, None)]:
        if end_t is not None and t is not None and t > end_t:
            t = end_t
        if reason in reasons:
            if run_t is None and (end_t is None or t < end_t):
                run_t = t if start_t is None else max(t, start_t)
            continue
        if run_t is not None:
            end = t if t is not None else end_t
            if end is not None and end - run_t > best:
                best, best_t = end - run_t, run_t
            run_t = None
    return best, best_t


def k1(events, end_t, start_t=None):
    """{'stuck_s', 'stuck_longest_s', 'stuck_from_t', 'wait_s', 'wait_by_reason', 'handoffs', 'by_reason'} 또는 None
    (기록 없음 = 옛 bag)."""
    if not events:
        return None
    totals = reason_times(events, end_t, start_t)
    pts = changes(events)
    handoffs = sum(1 for t, reason in pts if reason == 'BLOCKED' and (start_t is None or t >= start_t)
                   and (end_t is None or t <= end_t))
    run, run_t = longest(events, STUCK_REASONS, end_t, start_t)
    return {
        'stuck_s': round(sum(totals.get(r, 0.0) for r in STUCK_REASONS), 1),
        'stuck_longest_s': round(run, 1),
        'stuck_from_t': None if run_t is None else round(run_t, 1),
        'wait_s': round(sum(totals.get(r, 0.0) for r in WAIT_REASONS), 1),
        'wait_by_reason': {r: round(totals[r], 1) for r in WAIT_REASONS if r in totals},
        'handoffs': handoffs,
        'by_reason': {r: round(v, 1) for r, v in sorted(totals.items())},
    }
