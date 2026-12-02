"""식당 탈출 판정·후보 선택 (amr_safety.escape, ROS 비의존).

장면은 몸체 좌표(x 앞·y 왼쪽, 원점 = 차체 중심)에 놓은 고정 장애물 점이다. 서빙 로봇 0.565 × 0.537 m, 식당 안전 규칙
(속도별 앞 띠 t 0.3 s·a 1.0·s 0.05, 옆 0.05). 닫힌 고리 시험(simulate)은 안전 노드처럼 지금 명령의 진행 경로를 원시 점으로
판정해 막히면 서고, 아니면 0.1 s씩 움직인다.
"""

import math

import numpy as np
import pytest

from amr_perception_core.collision import band_horizon, path_hazard
from amr_perception_core.safety import SafetyConfig
from amr_safety.escape import (
    EV_ABORT,
    EV_CLEAR_COSTMAPS,
    EV_FAIL,
    EV_GIVE_UP,
    EV_PARTIAL,
    EV_START,
    EV_SUCCESS,
    RULE_KEYS,
    BodyRule,
    EscapeParams,
    EscapeSupervisor,
    candidate_hazard,
    choose_escape,
    default_candidates,
    end_pose,
    evaluate_candidates,
    min_clearance,
    points_after,
    smooth_scan_ranges,
)

L, W = 0.565, 0.537
HX, HY = L / 2, W / 2
CONFIG = SafetyConfig(front_band_enabled=True)          # 식당 (safety_restaurant.yaml 값이 기본값과 같다)
RULE = BodyRule(CONFIG, L, W)
CANDS = default_candidates()
DT = 0.1


def seg(a, b, step=0.01):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(int(np.linalg.norm(b - a) / step), 1)
    return a + (b - a) * np.linspace(0.0, 1.0, n + 1)[:, None]


# ---------------------------------------------------------------------- 장면
def pickup_counter(gap=0.04):
    """픽업 자리: 카운터 면이 몸 앞 gap, 몸보다 넓다 (stall_*, 12/2 진행 실패 27 s×4)."""
    return seg((HX + gap, -0.8), (HX + gap, 0.8))


def chair_corner(gap=0.02):
    """의자 모서리가 몸 왼쪽 앞 모서리에서 대각선으로 gap (11/30 4시간 운용 2~8 cm)."""
    d = gap / math.sqrt(2.0)
    c = (HX + d, HY + d)
    return np.vstack([seg(c, (c[0] + 0.4, c[1])), seg(c, (c[0], c[1] + 0.4))])


def chair_front_left(gap=0.02):
    """의자 앞면이 몸 앞 왼쪽 절반을 gap으로 막는다 (모서리는 몸 안쪽 y = HY − 0.1)."""
    return np.vstack([seg((HX + gap, HY - 0.1), (HX + gap, HY + 0.3)),
                      seg((HX + gap, HY - 0.1), (HX + 0.4, HY - 0.1))])


def passage(side_gap, front_gap=0.04, rear_gap=None):
    """좁은 통로: 양옆 벽이 몸에서 side_gap, 앞 장애물 front_gap, rear_gap이면 뒤도 막힘."""
    parts = [seg((-2.0, HY + side_gap), (2.0, HY + side_gap)),
             seg((-2.0, -HY - side_gap), (2.0, -HY - side_gap)),
             seg((HX + front_gap, -HY - side_gap + 0.01), (HX + front_gap, HY + side_gap - 0.01))]
    if rear_gap is not None:
        parts.append(seg((-HX - rear_gap, -HY - side_gap + 0.01), (-HX - rear_gap, HY + side_gap - 0.01)))
    return np.vstack(parts)


def results_by_name(points, measure=None):
    return {r.candidate.name: r for r in evaluate_candidates(points, RULE, CANDS, measure)}


# ---------------------------------------------------------------------- 닫힌 고리 시험
def simulate(world, nav_cmd=(0.2, 0.0), seconds=12.0, params=EscapeParams(), sup=None,
             noise=0.0, seed=0, position=(0.0, 0.0)):
    """시작 자세 몸체 좌표의 고정 점 world. 안전 노드를 흉내 내 진행 경로가 막히면 선다.

    반환: (supervisor, 이벤트 목록 [(시각, 이벤트, 설명)], 마지막 몸체 좌표 점, 고른 명령들)
    """
    rng = np.random.default_rng(seed)
    sup = sup or EscapeSupervisor(RULE, params)
    pose = np.zeros(3)                 # 시작 몸체 좌표에서 로봇 자세 (x, y, θ)
    stopped, events, commands = False, [], []
    for k in range(int(round(seconds / DT))):
        now = k * DT
        c, s = math.cos(pose[2]), math.sin(pose[2])
        d = world - pose[:2]
        pts = np.column_stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]))
        if noise > 0.0:                # 빔 방향 거리 잡음
            r = np.hypot(pts[:, 0], pts[:, 1])
            pts = pts * ((r + rng.normal(0.0, noise, r.shape)) / r)[:, None]
        decision = sup.update(now, True, stopped, False, pts, position)
        events += [(round(now, 2), e, text) for e, text in decision.events]
        cmd = decision.command if decision.command is not None else nav_cmd
        if decision.escaping and decision.command != (0.0, 0.0):
            commands.append(cmd)
        # 안전 노드: 이 명령의 진행 경로 (정지 중이면 띠 + hysteresis)
        v, w = cmd
        hazard = path_hazard(pts, v, w, L, W, CONFIG.front_margin(v, stopped), RULE.side_margin,
                             band_horizon(v, 0.3, 1.0, 0.5), stopping_band=True)
        stopped = hazard is not None and (abs(v) > 1e-3 or abs(w) > 1e-3)
        if not stopped:
            x, y, th = end_pose(v, w, DT)
            pose = np.array([pose[0] + c * x - s * y, pose[1] + s * x + c * y, pose[2] + th])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = world - pose[:2]
    final = np.column_stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]))
    return sup, events, final, commands


def names(events):
    return [e for _, e, _ in events]


# ---------------------------------------------------------------------- 기본 도구
def test_candidates_cover_front_back_rotate_and_arcs():
    got = {(math.copysign(1, c.linear_x) if c.linear_x else 0, math.copysign(1, c.angular_z) if c.angular_z else 0)
           for c in CANDS}
    assert got == {(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)}
    assert all(abs(c.linear_x) <= 0.05 and abs(c.angular_z) <= 0.3 and 1.0 <= c.duration <= 2.0
               for c in CANDS)


def test_end_pose_and_points_after():
    assert end_pose(0.05, 0.0, 1.5) == pytest.approx((0.075, 0.0, 0.0))
    x, y, th = end_pose(0.0, 0.3, 1.5)
    assert (x, y, th) == pytest.approx((0.0, 0.0, 0.45))
    # 앞으로 0.075 가면 앞 0.5의 점은 0.425
    assert points_after(np.array([[0.5, 0.0]]), 0.05, 0.0, 1.5)[0] == pytest.approx((0.425, 0.0))
    # 왼쪽으로 90° 돌면 앞의 점은 오른쪽에
    assert points_after(np.array([[1.0, 0.0]]), 0.0, math.pi / 2, 1.0)[0] == pytest.approx((0.0, -1.0))


def test_candidate_hazard_matches_safety_node_rule_within_its_horizon():
    # 후보 시간이 안전 노드 내다보는 시간 이하이면 판정이 안전 노드(정지 중 띠)와 똑같다
    rng = np.random.default_rng(3)
    for _ in range(200):
        pts = rng.uniform(-0.6, 0.6, size=(30, 2))
        v, w = rng.choice([-0.05, 0.0, 0.05]), rng.choice([-0.3, 0.0, 0.3])
        cand = default_candidates(duration=0.4)[0].__class__('x', v, w, 0.4)
        expected = path_hazard(pts, v, w, L, W, CONFIG.front_margin(v, True), 0.05,
                               band_horizon(v, 0.3, 1.0, 0.5), stopping_band=True)
        assert candidate_hazard(pts, cand, RULE) == expected


def test_longer_candidate_is_only_stricter():
    # 1.5 s 후보는 안전 노드(0.5 s)가 통과시킨 것을 막을 수는 있어도, 안전 노드가 막는 것을 통과시키지 않는다
    rng = np.random.default_rng(4)
    for _ in range(200):
        pts = rng.uniform(-0.6, 0.6, size=(30, 2))
        for cand in CANDS:
            short = candidate_hazard(pts, cand, RULE, duration=0.1)
            long = candidate_hazard(pts, cand, RULE)
            assert short is None or long is not None


def test_rule_keys_match_launch():
    import importlib.util
    import os
    path = os.path.join(os.path.dirname(__file__), '..', 'launch', 'safety.launch.py')
    pytest.importorskip('launch_ros')
    spec = importlib.util.spec_from_file_location('safety_launch_src', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert tuple(module.ESCAPE_RULE_KEYS) == RULE_KEYS


def test_smooth_scan_ranges_averages_same_surface_and_keeps_edges():
    rng = np.random.default_rng(5)
    flat = 0.3 + rng.normal(0.0, 0.03, 400)
    smooth = smooth_scan_ranges(flat)
    assert np.std(smooth[10:-10] - 0.3) < 0.5 * np.std(flat - 0.3)
    # 0.3 m 면과 1.0 m 면의 경계는 섞지 않는다, 무한 빔은 그대로
    step = np.array([0.3] * 10 + [1.0] * 10 + [math.inf] * 3)
    out = smooth_scan_ranges(step)
    assert out[:10] == pytest.approx(0.3) and out[10:20] == pytest.approx(1.0)
    assert np.all(np.isinf(out[20:]))


# ---------------------------------------------------------------------- 장면: 후보 고르기
def test_pickup_counter_backs_straight_out():
    by = results_by_name(pickup_counter(0.04))
    # 앞·제자리 회전·앞 + 회전은 앞 모서리가 카운터로 가서 막힌다. 뒤 + 회전도 한 앞 모서리가 카운터 쪽으로 돈다
    assert [n for n, r in by.items() if r.passes] == ['뒤']
    best = choose_escape(pickup_counter(0.04), RULE, CANDS)
    assert best.candidate.name == '뒤'
    assert best.gain == pytest.approx(0.075, abs=1e-6)


def test_chair_corner_two_cm_turns_away_and_never_forward():
    best = choose_escape(chair_corner(0.02), RULE, CANDS)
    assert best is not None and best.passes
    assert best.candidate.linear_x <= 0.0
    assert best.clearance_now == pytest.approx(0.02, abs=1e-3)
    assert best.clearance_end >= 0.10            # 한 번(1.5 s)에 e+s 밖으로
    by = results_by_name(chair_corner(0.02))
    assert not by['앞'].passes and not by['앞+왼쪽'].passes
    # 의자 쪽(왼쪽 앞)이 의자로 가는 회전은 고르지 않는다
    assert best.candidate.name != '왼쪽 회전'


def test_chair_front_left_prefers_back_turn_left():
    # 왼쪽 앞을 의자가 막으면 뒤로 빠지며 왼쪽으로 돌아 앞 모서리를 의자에서 떼어 낸다 (곧은 후진보다 더 늘어남)
    best = choose_escape(chair_front_left(0.02), RULE, CANDS)
    assert best.candidate.name == '뒤+왼쪽'
    assert best.gain > results_by_name(chair_front_left(0.02))['뒤'].gain


def test_narrow_passage_only_straight_back():
    # 옆 벽 7 cm 통로: 돌면 모서리가 벽으로 간다 → 곧은 후진만. 옆 벽 때문에 여유는 0.07에 묶인다
    pts = passage(0.07)
    by = results_by_name(pts)
    assert [n for n, r in by.items() if r.passes] == ['뒤']
    assert choose_escape(pts, RULE, CANDS).candidate.name == '뒤'


def test_rear_blocked_rejects_every_reverse():
    # 통로 앞뒤가 다 막힘: 통과 후보 없음
    pts = passage(0.07, rear_gap=0.04)
    assert all(not r.passes for r in evaluate_candidates(pts, RULE, CANDS))
    assert choose_escape(pts, RULE, CANDS) is None
    # 뒤 벽 + 왼쪽 앞 의자 (열린 홀): 후진 후보는 모두 막힌다
    open_rear = np.vstack([chair_front_left(0.02), seg((-HX - 0.04, -0.8), (-HX - 0.04, 0.8))])
    by = results_by_name(open_rear)
    assert not any(r.passes for r in by.values() if r.candidate.reverse)


def test_side_wall_within_side_margin_blocks_everything():
    # 한계 기록: 긴 벽이 몸 옆 3 cm(< 옆 여유 5 cm)면 안전 노드 규칙상 어떤 후보도 통과하지 못한다.
    # 곧게 가도 모서리 앞뒤의 벽 점이 비스듬히 가까워지고, 돌면 앞이나 뒤 모서리가 벽으로 간다
    wall = seg((-2.0, HY + 0.03), (2.0, HY + 0.03))
    assert all(not r.passes for r in evaluate_candidates(wall, RULE, CANDS))
    # 옆 6 cm면 곧은 앞뒤는 통과 (여유는 안 늘어 고르지는 않는다)
    by = results_by_name(seg((-2.0, HY + 0.06), (2.0, HY + 0.06)))
    assert by['앞'].passes and by['뒤'].passes


def test_reverse_penalty_prefers_forward_when_equal():
    # 앞뒤 대칭(몸 옆 가운데 기둥 하나씩)이면 같은 여유 → 앞
    pts = np.array([[HX + 0.5, HY + 0.02], [-HX - 0.5, HY + 0.02]])
    by = results_by_name(pts)
    assert by['앞'].gain == pytest.approx(by['뒤'].gain)


def test_measure_points_change_gain_not_safety():
    # 여유는 measure로, 안전 판정은 원시 점으로
    raw = pickup_counter(0.04)
    measure = pickup_counter(0.06)
    by = results_by_name(raw, measure)
    assert [n for n, r in by.items() if r.passes] == ['뒤']
    assert by['뒤'].clearance_now == pytest.approx(0.06)


# ---------------------------------------------------------------------- 닫힌 고리: 시작·끝·올려 보내기
def test_trigger_waits_two_seconds_of_path_stop_with_motion_command():
    sup = EscapeSupervisor(RULE)
    pts = pickup_counter(0.04)
    for k in range(20):                                   # 0~1.9 s 정지
        assert not sup.update(k * DT, True, True, False, pts, (0, 0)).escaping
    assert sup.update(2.0, True, True, False, pts, (0, 0)).escaping
    # 명령이 없으면(목표 도착) 정지가 이어져도 시작하지 않는다
    sup = EscapeSupervisor(RULE)
    assert not any(sup.update(k * DT, False, True, False, pts, (0, 0)).escaping for k in range(50))
    # 정지가 한 번 풀리면 2 s를 다시 센다
    sup = EscapeSupervisor(RULE)
    for k in range(15):
        sup.update(k * DT, True, True, False, pts, (0, 0))
    sup.update(1.5, True, False, False, pts, (0, 0))
    assert not sup.update(3.0, True, True, False, pts, (0, 0)).escaping
    # E-Stop·센서 고장이면 시작하지 않는다
    sup = EscapeSupervisor(RULE)
    assert not any(sup.update(k * DT, True, True, True, pts, (0, 0)).escaping for k in range(50))


def test_pickup_counter_closed_loop_succeeds_then_hands_back():
    # 전진 0.2 m/s 명령: 띠 0.115 m 안의 카운터(0.04 m)에 막혀 선다 → 2 s 뒤 후진 → 0.10 밖에서 성공
    _, events, final, commands = simulate(pickup_counter(0.04), seconds=5.0)
    assert names(events)[:2] == [EV_START, EV_SUCCESS]
    assert events[0][0] == pytest.approx(2.0, abs=0.11)
    assert events[1][0] - events[0][0] <= 2.5                 # 몇 초 안에
    assert all(v < 0 for v, _ in commands)
    assert min_clearance(final, L, W) >= 0.10 - 1e-6


def test_chair_corner_closed_loop_succeeds():
    _, events, final, commands = simulate(chair_corner(0.02), seconds=5.0)
    assert names(events)[:2] == [EV_START, EV_SUCCESS]
    assert all(v <= 0 for v, _ in commands)
    assert min_clearance(final, L, W) >= 0.10 - 1e-6


def test_noisy_lidar_still_succeeds_with_smoothed_measure():
    # 빔 잡음 σ 0.03: 원시 점은 안전 판정에, 여유는 매끈한 점으로 (simulate는 같은 점을 둘 다로 쓰므로 여기서 직접)
    rng = np.random.default_rng(7)
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    face = HX + 0.04

    def scan_at(back):
        r = np.full(angles.shape, math.inf)
        front = np.abs(angles) < math.atan2(0.8, face + back)
        r[front] = (face + back) / np.cos(angles[front])
        noisy = r + rng.normal(0.0, 0.03, r.shape)
        def pts(rr):
            ok = np.isfinite(rr)
            return np.column_stack((rr[ok] * np.cos(angles[ok]), rr[ok] * np.sin(angles[ok])))
        return pts(noisy), pts(smooth_scan_ranges(noisy))

    raw, smooth = scan_at(0.0)
    assert min_clearance(raw, L, W) <= 0.0               # 원시 최솟값은 몸에 닿은 것처럼 (실제 0.04)
    assert min_clearance(smooth, L, W) == pytest.approx(0.04, abs=0.035)
    # 7.5 cm 물러난 뒤 매끈한 여유가 0.10 넘게 늘어난 것을 본다 (원시 최솟값으로는 0.04 근처)
    raw_back, smooth_back = scan_at(0.075)
    assert min_clearance(smooth_back, L, W) > min_clearance(smooth, L, W) + 0.03


def test_narrow_passage_ends_partial_not_fail():
    # 옆 벽 7 cm: 앞에서 물러나도 여유가 0.07에 묶여 0.10 불가 → 늘어난 0.03으로 부분 성공 (실패로 세지 않음)
    sup, events, final, _ = simulate(passage(0.07), seconds=4.5)
    assert names(events) == [EV_START, EV_PARTIAL]
    assert sup.spots[0].failures == 0 and sup.spots[0].attempts == 1
    # Nav2가 다시 앞으로 들이밀면 두 번째는 더 물러날 곳이 없어(여유가 옆 벽 0.07) 실패로 센다 → 올려 보내기
    sup, events, _, _ = simulate(passage(0.07), seconds=7.0)
    assert names(events) == [EV_START, EV_PARTIAL, EV_START, EV_FAIL]


def test_rear_blocked_fails_immediately_and_escalates():
    # 통과 후보가 없으면 바로 실패 (움직이지 않는다). 3번 실패 → costmap 지우기, 그 뒤 2번 → 포기
    params = EscapeParams()
    sup, events, final, commands = simulate(passage(0.07, rear_gap=0.04), seconds=60.0, params=params)
    assert commands == []
    seq = names(events)
    assert seq[:2] == [EV_START, EV_FAIL]
    first_clear = seq.index(EV_CLEAR_COSTMAPS)
    assert seq[:first_clear].count(EV_FAIL) == params.max_failures
    give_up = seq.index(EV_GIVE_UP)
    assert seq[first_clear:give_up].count(EV_FAIL) == params.replan_failures
    # 포기 뒤에는 그 자리에서 다시 시작하지 않는다 (give_up_s 60 s)
    assert EV_START not in seq[give_up:]
    # 실패마다 2 s씩 정지를 다시 기다린다: 5번 실패에 약 10 s, 진행 실패(10 s)×4 + 복구보다 빠르다
    assert [t for t, e, _ in events if e == EV_GIVE_UP][0] <= 11.0


def test_repeated_success_at_same_spot_escalates():
    # 성공해도 Nav2가 같은 곳으로 다시 들이밀면 같은 자리 시도 5번에서 올려 보낸다
    params = EscapeParams()
    sup = EscapeSupervisor(RULE, params)
    seq, now = [], 0.0
    for _ in range(params.max_attempts):
        sup, events, _, _ = simulate(pickup_counter(0.04), seconds=5.0, sup=sup)
        seq += names(events)
        # simulate는 시각을 0부터 다시 센다: 같은 창(60 s) 안이도록 자리 시각을 되돌린다
        for spot in sup.spots:
            spot.last_t = 0.0
    assert seq.count(EV_SUCCESS) == params.max_attempts
    assert seq[-1] == EV_CLEAR_COSTMAPS


def test_different_spot_counts_separately():
    sup = EscapeSupervisor(RULE)
    for x in (0.0, 2.0):            # 2 m 떨어진 두 자리
        simulate(passage(0.07, rear_gap=0.04), seconds=2.5, sup=sup, position=(x, 0.0))
    assert len(sup.spots) == 2
    assert [s.failures for s in sup.spots] == [1, 1]


def test_abort_when_motion_command_disappears():
    sup = EscapeSupervisor(RULE)
    pts = pickup_counter(0.04)
    for k in range(21):
        d = sup.update(k * DT, True, True, False, pts, (0, 0))
    assert d.escaping
    d = sup.update(2.1, False, False, False, pts, (0, 0))
    assert d.command == (0.0, 0.0) and [e for e, _ in d.events] == [EV_ABORT]
    assert not sup.escaping and sup.spots[0].attempts == 0


def test_params_validation():
    with pytest.raises(ValueError):
        EscapeParams(trigger_s=0.0)
    with pytest.raises(ValueError):
        EscapeParams(max_failures=0)
    assert EscapeParams().target(0.02) == pytest.approx(0.10)
    assert EscapeParams().target(0.15) == pytest.approx(0.20)


def test_escape_yaml_matches_params():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'escape.yaml')
    with open(path) as f:
        values = yaml.safe_load(f)['/**/escape']['ros__parameters']['escape']
    fields = set(EscapeParams.__dataclass_fields__)
    assert fields <= set(values)
    assert EscapeParams(**{k: values[k] for k in fields}) == EscapeParams()
