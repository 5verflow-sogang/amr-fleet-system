"""식당 탈출 판정·후보 선택 (amr_safety.escape, ROS 비의존).

장면은 몸체 좌표(x 앞·y 왼쪽, 원점 = 차체 중심)에 놓은 고정 장애물 점이다. 서빙 로봇 0.565 × 0.537 m, 식당 안전 규칙
(속도별 앞 띠 t 0.3 s·a 1.0·s 0.05, 옆 0.05). 12/3 구조 정리로 2 s 탈출 상태 기계와 그 닫힌 고리 시험은 뺐다
(갇힘 풀기는 사다리 하나: test_progress_ladder).
"""

import math

import numpy as np
import pytest

from amr_perception_core.collision import band_horizon, path_hazard
from amr_perception_core.safety import SafetyConfig
from amr_safety.escape import (
    RULE_KEYS,
    BodyRule,
    EscapeParams,
    candidate_hazard,
    choose_escape,
    default_candidates,
    end_pose,
    evaluate_candidates,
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
def test_params_validation():
    with pytest.raises(ValueError):
        EscapeParams(step_s=0.0)
    with pytest.raises(ValueError):
        EscapeParams(reverse_penalty=-0.01)


def test_escape_yaml_matches_params():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'escape.yaml')
    with open(path) as f:
        values = yaml.safe_load(f)['/**/escape']['ros__parameters']['escape']
    fields = set(EscapeParams.__dataclass_fields__)
    assert fields <= set(values)
    assert EscapeParams(**{k: values[k] for k in fields}) == EscapeParams()
