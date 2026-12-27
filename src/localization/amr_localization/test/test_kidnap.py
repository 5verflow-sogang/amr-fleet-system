import math

import numpy as np
import pytest

from amr_localization.kidnap import (LOCAL_REINIT, MARKER_REINIT, NOMOTION, REINIT, ROTATE, STOP, KidnapRecovery,
                                     RecoveryConfig, carry_forward, distance_field, endpoints, grid_from_occupancy,
                                     match_ratio)
from amr_localization.kidnap.match import GridMap


def corridor_grid(res=0.05):
    # 10 x 4 m, 아래(y=0.5)·위(y=3.5) 벽
    w, h = int(10 / res), int(4 / res)
    data = np.zeros((h, w), dtype=np.int16)
    data[int(0.5 / res), :] = 100
    data[int(3.5 / res), :] = 100
    return grid_from_occupancy(data.ravel().tolist(), w, h, res, 0.0, 0.0)


def wall_scan(pose, n=360):
    # 위·아래 벽까지의 거리를 정확히 계산한 360도 스캔 (센서는 로봇 중심)
    x, y, yaw = pose
    a = -math.pi + 2 * math.pi * np.arange(n) / n
    world = a + yaw
    r = np.full(n, np.inf)
    s = np.sin(world)
    r[s > 1e-3] = (3.5 + 0.025 - y) / s[s > 1e-3]
    r[s < -1e-3] = (0.5 + 0.025 - y) / s[s < -1e-3]
    return r, -math.pi, 2 * math.pi / n


def test_distance_field_grows_from_occupied():
    occ = np.zeros((7, 7), dtype=bool)
    occ[3, 3] = True
    d = distance_field(occ, 0.05, 0.5)
    assert d[3, 3] == 0.0
    assert d[3, 5] == pytest.approx(0.10)
    assert d[5, 5] == pytest.approx(0.10)   # 체비쇼프 근사
    assert d[0, 0] == pytest.approx(0.15)


def test_match_ratio_high_at_true_pose_low_when_shifted():
    grid = corridor_grid()
    true_pose = (5.0, 2.0, 0.0)
    r, amin, ainc = wall_scan(true_pose)
    # 최대 거리 4.9 m: 통로가 10 m라 더 먼 빔은 지도 밖으로 나간다
    good = match_ratio(grid, endpoints(true_pose, (0, 0, 0), r, amin, ainc, 0.12, 4.9))
    # 같은 스캔을 0.6 m 아래로 잘못 놓으면 벽에서 떨어진다
    bad = match_ratio(grid, endpoints((5.0, 1.4, 0.0), (0, 0, 0), r, amin, ainc, 0.12, 4.9))
    assert good > 0.95
    assert bad < 0.2


def test_match_ratio_out_of_map_counts_as_miss():
    grid = GridMap(0.05, 0.0, 0.0, np.zeros((10, 10), dtype=np.float32))
    assert match_ratio(grid, np.array([[0.1, 0.1], [5.0, 5.0]])) == pytest.approx(0.5)
    assert math.isnan(match_ratio(grid, np.zeros((0, 2))))


def run(machine, seq, t0=0.0, dt=0.5):
    actions = []
    for k, (ratio, std) in enumerate(seq):
        actions.append(machine.step(t0 + k * dt, ratio, std))
    return actions


def test_detects_lost_and_recovers_without_rotation():
    m = KidnapRecovery(RecoveryConfig(lost_checks=3, ok_checks=2))
    acts = run(m, [(0.9, 0.05), (0.3, 0.05), (0.3, 0.05), (0.3, 0.05)])
    # 첫 시도는 국소 재초기화
    assert acts[-1] == [STOP, LOCAL_REINIT, NOMOTION] and m.state == 'settling'
    acts = run(m, [(0.4, 1.0), (0.95, 0.1), (0.97, 0.1)], t0=2.0)
    assert acts[0] == [NOMOTION] and acts[-1] == [STOP] and m.state == 'tracking'
    assert [e.kind for e in m.events] == ['lost', 'local_reinit', 'recovered']


def test_one_low_reading_is_not_lost():
    m = KidnapRecovery(RecoveryConfig(lost_checks=3))
    run(m, [(0.3, 0.05), (0.9, 0.05), (0.3, 0.05), (0.3, 0.05), (0.9, 0.05)])
    assert m.state == 'tracking' and not m.events


def test_rotates_then_fails_after_max_attempts():
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, max_attempts=2, confirm_s=0.0)
    m = KidnapRecovery(cfg)
    acts = run(m, [(0.1, 1.0)] * 12)
    assert ROTATE in [a for step in acts for a in step]
    assert m.state == 'failed'
    kinds = [e.kind for e in m.events]
    # 1차 국소, 2차 전역
    assert kinds.count('local_reinit') == 1 and kinds.count('reinit') == 1


def test_failed_returns_to_tracking_when_relocalized():
    # 실패한 뒤 사람이 위치를 다시 잡아 주면(일치율·σ 회복) 정상 추적으로 돌아와 BT가 다음 작업을 받는다
    m = KidnapRecovery(RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, max_attempts=1, ok_checks=2,
                                      confirm_s=0.0))
    run(m, [(0.1, 1.0)] * 8)
    assert m.state == 'failed'
    run(m, [(0.95, 0.05)] * 2, t0=10.0)
    assert m.state == 'tracking' and m.events[-1].kind == 'restored'


def test_nomotion_requests_are_limited_per_attempt():
    # 제자리 갱신을 계속 부르면 파티클이 한 점에 몰린다 → 시도마다 nomotion_max번까지만
    m = KidnapRecovery(RecoveryConfig(lost_checks=1, settle_s=10.0, nomotion_max=3))
    acts = run(m, [(0.1, 1.0)] * 12)
    assert sum(step.count(NOMOTION) for step in acts) == 3


def test_confirms_after_rotation_before_next_attempt():
    # 회전 중에는 일치율이 낮게 나와 판정을 놓친다 → 멈추고 confirm_s 동안 한 번 더 보고, 수렴하면 다음 시도로 가지 않는다
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, confirm_s=2.0, ok_checks=2, max_attempts=2)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)] * 6)                       # 감지 → 정지 대기 → 회전 → 회전 끝
    assert m.state == 'settling' and m.events[-1].kind == 'confirm'
    run(m, [(0.95, 0.2), (0.95, 0.2)], t0=3.0)
    assert m.state == 'tracking' and m.events[-1].kind == 'recovered'
    assert [e.kind for e in m.events].count('reinit') == 0   # 맞던 자세를 전역 재초기화로 버리지 않음


def test_confirm_timeout_moves_to_next_attempt():
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, confirm_s=1.0, max_attempts=2)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)] * 10)
    assert [e.kind for e in m.events][:5] == ['lost', 'local_reinit', 'rotate', 'confirm', 'reinit']


def test_no_recovery_while_rotating_and_wrong_aisle_ratio_rejected():
    # 회전 중에는 판정하지 않고, 옆 통로 오수렴(일치율 0.87, 10/14)은 받지 않는다
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=2.0, confirm_s=2.0, ok_checks=2)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)] * 3)                        # 감지 → 정지 → 회전 시작
    assert m.state == 'rotating'
    run(m, [(0.99, 0.05)] * 3, t0=1.5)              # 회전 중 높은 일치율이어도 복구로 안 침
    assert m.state in ('rotating', 'settling') and 'recovered' not in [e.kind for e in m.events]
    run(m, [(0.87, 0.09)] * 4, t0=3.5)              # 멈춘 확인 단계에서 0.87은 거부
    assert 'recovered' not in [e.kind for e in m.events]


def test_marker_during_rotation_stops_and_recovers():
    # 다른 통로: 회전 중 마커판이 보이면 그 자세로 다시 뿌리고 멈춰서 판정한다 (전역 재초기화까지 가지 않음)
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=5.0, ok_checks=2)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)] * 3)                        # 감지 → 정지 → 회전
    assert m.state == 'rotating'
    assert m.marker_hint(1.6) == [STOP, MARKER_REINIT, NOMOTION] and m.state == 'settling'
    run(m, [(0.95, 0.2), (0.96, 0.2)], t0=2.0)
    assert m.state == 'tracking'
    assert [e.kind for e in m.events] == ['lost', 'local_reinit', 'rotate', 'marker_reinit', 'recovered']


def test_marker_ignored_when_tracking_or_failed():
    m = KidnapRecovery(RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, max_attempts=1, confirm_s=0.0))
    assert m.marker_hint(0.0) == []                 # tracking: 쓸 일 없음
    run(m, [(0.1, 1.0)] * 8)
    assert m.state == 'failed'
    assert m.marker_hint(10.0) == [] and m.state == 'failed'   # 포기한 뒤에는 사람·BT가 처리


def test_marker_waits_its_window_then_retries_around_marker():
    # 마커 판정 중에는 다음 마커를 받지 않고, 판정 시간이 지나도 미수렴이면 회전 없이 다음 시도로 간다.
    # 다음 시도는 전역이 아니라 마지막 마커 주변 (전역은 맞는 통로 후보를 지운다, far 10회 10/25)
    cfg = RecoveryConfig(lost_checks=1, settle_s=10.0, marker_settle_s=2.0, max_attempts=3)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])                            # 감지 → 1차 국소
    assert m.marker_hint(0.5) == [STOP, MARKER_REINIT, NOMOTION]
    assert m.marker_hint(1.0) == []                 # 판정 중
    acts = run(m, [(0.4, 1.0)] * 5, t0=1.0)         # 2초 지나도 미수렴
    kinds = [e.kind for e in m.events]
    assert kinds == ['lost', 'local_reinit', 'marker_reinit', 'marker_retry'] and m.state == 'settling'
    assert [STOP, MARKER_REINIT, NOMOTION] in acts and REINIT not in [a for step in acts for a in step]
    assert m.marker_hint(3.5) == [STOP, MARKER_REINIT, NOMOTION]   # 다음 시도에서는 새 마커를 다시 받는다


def test_more_nomotion_updates_after_marker():
    # 마커로 좁게 뿌린 뒤에는 갱신을 더 부른다 (seed 10: 4번에 3.8 → 1.1 m로 줄다 멈춤)
    cfg = RecoveryConfig(lost_checks=1, settle_s=10.0, marker_settle_s=10.0, nomotion_max=3, marker_nomotion_max=8)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])
    m.marker_hint(0.2)
    acts = run(m, [(0.4, 1.0)] * 15, t0=0.5)
    assert sum(step.count(NOMOTION) for step in acts) == 7    # 마커 재초기화 때 1번 + 7번 = 8


def test_marker_reinit_limited_per_loss():
    cfg = RecoveryConfig(lost_checks=1, settle_s=10.0, marker_settle_s=0.5, marker_max=2, max_attempts=5)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])
    used = 0
    for k in range(6):                              # 판정 시간마다 마커가 들어와도 한 번 잃은 동안 2번까지
        t = 0.1 + k * 1.0
        used += MARKER_REINIT in m.marker_hint(t)
        run(m, [(0.4, 1.0)] * 2, t0=t + 0.1, dt=0.4)
    assert used == 2


def test_last_attempt_after_marker_is_global_and_ignores_markers():
    # 마커가 틀렸으면(뒤집힌 해·다른 판) 마커 주변만 돌다 끝나지 않게: 마지막 시도는 전역이고 마커가 끊지 않는다 (#240)
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, confirm_s=1.0, marker_settle_s=1.0,
                         max_attempts=3, max_recovery_s=0.0)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])                            # 감지 → 1차 국소
    assert m.marker_hint(0.2) == [STOP, MARKER_REINIT, NOMOTION]
    acts = run(m, [(0.4, 1.0)] * 9, t0=0.5)         # 마커 판정 실패 → 2차 마커 주변 → 정지·회전·확인 실패 → 3차 (t 4.5)
    kinds = [e.kind for e in m.events]
    assert kinds == ['lost', 'local_reinit', 'marker_reinit', 'marker_retry', 'rotate', 'confirm', 'reinit']
    assert [STOP, REINIT, NOMOTION] in acts and m.attempts == 3
    assert m.marker_hint(4.7) == []                 # 3차(전역) 중에는 마커를 받지 않는다
    run(m, [(0.4, 1.0)] * 8, t0=5.0)
    assert m.state == 'failed'


def test_last_attempt_stays_on_marker_when_scan_fits():
    # 일치율은 높은데 σ만 기준을 조금 넘어 판정을 못 받은 경우(seed 19: 1.00, σ 0.33 m) 맞는 자세를 전역이 지우지 않는다
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, confirm_s=1.0, marker_settle_s=1.0,
                         max_attempts=3, max_recovery_s=0.0)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])
    m.marker_hint(0.2)
    acts = run(m, [(0.99, 0.35)] * 9, t0=0.5)       # 마커 → 2차 마커 주변 → 정지·회전·확인 → 3차
    kinds = [e.kind for e in m.events]
    assert kinds[-1] == 'marker_retry' and 'reinit' not in kinds and m.attempts == 3
    assert REINIT not in [a for step in acts for a in step]


def test_last_attempt_uses_best_ratio_of_confirm_window():
    # 직전 샘플 하나(0.85)가 아니라 정지 확인 구간 최댓값(0.95)으로 고른다. 0.9 근처에서 흔들려도 결정이 같게 (#240)
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, confirm_s=1.0, marker_settle_s=1.0,
                         max_attempts=3, max_recovery_s=0.0)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])
    m.marker_hint(0.2)
    run(m, [(0.4, 1.0)] * 7 + [(0.95, 1.0), (0.85, 1.0)], t0=0.5)    # 확인 구간 t 4.0·4.5 → 3차
    kinds = [e.kind for e in m.events]
    assert kinds[-1] == 'marker_retry' and 'reinit' not in kinds and m.attempts == 3


def test_global_last_attempt_after_marker_keeps_normal_nomotion_limit():
    # 마커 뒤 마지막 전역 시도는 넓게 뿌린 경우라 marker_nomotion_max가 아니라 nomotion_max (#240)
    cfg = RecoveryConfig(lost_checks=1, settle_s=5.0, rotate_s=1.0, confirm_s=1.0, marker_settle_s=1.0,
                         max_attempts=3, max_recovery_s=0.0, nomotion_max=3, marker_nomotion_max=8)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])
    m.marker_hint(0.2)
    t, acts = 0.5, []
    while m.state != 'rotating' or 'reinit' not in [e.kind for e in m.events]:
        step = m.step(t, 0.4, 1.0)
        if 'reinit' in [e.kind for e in m.events]:
            acts.append(step)
        t += 0.5
        assert t < 30.0
    assert [STOP, REINIT, NOMOTION] == acts[0]
    assert sum(s.count(NOMOTION) for s in acts) == 3


def test_marker_accepted_in_last_attempt_if_none_before():
    # 마커를 처음 본 게 마지막 시도면 받는다 (아직 틀린 마커로 시도를 쓴 적이 없다)
    cfg = RecoveryConfig(lost_checks=1, settle_s=1.0, rotate_s=1.0, confirm_s=1.0, max_attempts=2, max_recovery_s=0.0)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)] * 8)                        # 1차 국소 실패 → 2차 전역
    assert m.attempts == 2 and m.events[-1].kind == 'reinit'
    assert m.marker_hint(4.1) == [STOP, MARKER_REINIT, NOMOTION]


def test_marker_does_not_cut_converging_attempt():
    # 같은 통로: 국소 재초기화로 수렴 조건을 통과하는 중에 온 마커는 무시한다 (틀린 마커가 맞던 시도를 버리지 않게)
    m = KidnapRecovery(RecoveryConfig(lost_checks=1, ok_checks=3))
    run(m, [(0.1, 1.0)])
    run(m, [(0.95, 0.2)], t0=0.5)                   # 1번 통과
    assert m.marker_hint(0.7) == []
    run(m, [(0.95, 0.2)] * 2, t0=1.0)
    assert m.state == 'tracking' and 'marker_reinit' not in [e.kind for e in m.events]
    m2 = KidnapRecovery(RecoveryConfig(lost_checks=1, ok_checks=3))
    run(m2, [(0.1, 1.0), (0.4, 1.0)])               # 통과 중이 아니면 받는다
    assert m2.marker_hint(0.7) == [STOP, MARKER_REINIT, NOMOTION]


def test_recovery_time_limit_fails_even_mid_attempt():
    # 마커가 시도 끝 무렵에 오면 시도가 marker_settle_s만큼 늘어난다 → 잃은 뒤 max_recovery_s에서 끊는다
    cfg = RecoveryConfig(lost_checks=1, settle_s=10.0, rotate_s=15.0, max_recovery_s=5.0)
    m = KidnapRecovery(cfg)
    run(m, [(0.1, 1.0)])
    run(m, [(0.4, 1.0)] * 9, t0=0.5)                # t 4.5까지는 시도 중
    assert m.state == 'settling'
    assert m.step(5.0, 0.4, 1.0) == [STOP] and m.state == 'failed'
    assert m.events[-1].kind == 'failed' and '복구 시간' in m.events[-1].detail


def test_carry_forward_adds_odom_motion_in_robot_frame():
    # 영상 뒤 odom에서 로봇 기준 앞으로 1 m 가고 90° 돌았다 → map에서도 로봇 기준 앞으로 1 m, 90°
    then = (5.0, -2.0, math.pi / 2)                # odom 기준 그때 (북쪽을 봄)
    now = (5.0, -1.0, math.pi)                     # 북쪽으로 1 m, 서쪽을 봄
    x, y, yaw = carry_forward((10.0, 3.0, 0.0), then, now)    # map에서는 그때 동쪽을 봄
    assert (x, y) == pytest.approx((11.0, 3.0)) and yaw == pytest.approx(math.pi / 2)
    assert carry_forward((1.0, 2.0, 3.0), then, then) == pytest.approx((1.0, 2.0, 3.0))   # 안 움직였으면 그대로


def test_turning_samples_are_skipped_when_gated():
    # 식당: 회전 중 낮은 일치율은 세지 않고, 연속 횟수를 0으로 되돌리지도 않는다
    m = KidnapRecovery(RecoveryConfig(lost_checks=3, max_turn_rate=0.5))
    assert m.step(0.0, 0.3, 0.05, 1.4) == [] and m.step(0.5, 0.3, 0.05, -1.4) == []
    assert m.step(1.0, 0.3, 0.05, 1.0) == []
    assert m.state == 'tracking' and m._low == 0
    m.step(1.5, 0.3, 0.05, 0.1)
    m.step(2.0, 0.3, 0.05, 1.4)       # 회전 중 표본: 건너뜀 (1번 센 것 유지)
    m.step(2.5, 0.3, 0.05, 0.0)
    assert m.state == 'tracking' and m._low == 2
    assert m.step(3.0, 0.3, 0.05, 0.2) == [STOP, LOCAL_REINIT, NOMOTION] and m.state == 'settling'


def test_turn_gate_off_by_default():
    # 물류센터(max_turn_rate 0)는 예전처럼 회전 중에도 센다
    m = KidnapRecovery(RecoveryConfig(lost_checks=3))
    run(m, [(0.3, 0.05)] * 2)
    assert m.step(1.0, 0.3, 0.05, 1.4) == [STOP, LOCAL_REINIT, NOMOTION]


def test_no_rotation_goes_straight_to_next_attempt():
    # 식당(allow_rotate false): 정지 settle_s 뒤 회전 없이 다음 시도(전역)
    m = KidnapRecovery(RecoveryConfig(lost_checks=1, allow_rotate=False, settle_s=10.0, max_attempts=2))
    m.step(0.0, 0.3, 1.0)
    acts = [m.step(t, 0.3, 1.0) for t in (5.0, 10.0)]
    assert ROTATE not in sum(acts, []) and acts[-1] == [STOP, REINIT, NOMOTION]
    assert m.step(20.0, 0.3, 1.0) == [STOP] and m.state == 'failed'
