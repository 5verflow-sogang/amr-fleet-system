import json
import math
import os

import numpy as np
import pytest

from amr_perception_core.collision import (
    band_horizon,
    circumscribed_radius,
    front_band,
    footprint_clearance,
    footprint_time_to_collision,
    path_hazard,
    time_to_collision,
)

# 명세 차체 0.6 × 0.4 m
LENGTH, WIDTH = 0.6, 0.4


def test_circumscribed_radius_of_spec_body():
    assert circumscribed_radius(LENGTH, WIDTH) == pytest.approx(math.hypot(0.3, 0.2))


def test_footprint_clearance_front_side_corner_inside():
    points = [[1.0, 0.0],     # 앞: 1.0 − 0.3
              [0.0, -0.5],    # 오른쪽: 0.5 − 0.2
              [0.6, 0.6],     # 모서리 (0.3, 0.2)에서 (0.3, 0.4)만큼
              [0.1, 0.1]]     # 차체 안
    np.testing.assert_allclose(footprint_clearance(points, LENGTH, WIDTH),
                               [0.7, 0.3, 0.5, 0.0])


def test_footprint_clearance_empty():
    assert footprint_clearance(np.empty((0, 2)), LENGTH, WIDTH).shape == (0,)


def test_ttc_head_on_closed_form():
    # 5 m 앞 장애물이 1 m/s로 다가옴, 반지름 1 → (5 − 1) / 1
    assert time_to_collision([5.0, 0.0], [-1.0, 0.0], 1.0) == pytest.approx(4.0)


def test_ttc_off_axis_hit():
    # 옆으로 0.6 떨어져 지나가는데 반지름 1 → 원이 닿는다: x² + 0.36 = 1 → x = 0.8
    assert time_to_collision([5.0, 0.6], [-2.0, 0.0], 1.0) == pytest.approx((5.0 - 0.8) / 2.0)


def test_ttc_miss_receding_parallel_are_inf():
    assert time_to_collision([5.0, 2.0], [-1.0, 0.0], 1.0) == math.inf     # 비껴감
    assert time_to_collision([5.0, 0.0], [1.0, 0.0], 1.0) == math.inf      # 멀어짐
    assert time_to_collision([5.0, 0.0], [0.0, 0.0], 1.0) == math.inf      # 둘 다 정지
    assert time_to_collision([0.0, 5.0], [1.0, 0.0], 1.0) == math.inf      # 거리 그대로 (b = 0)


def test_ttc_overlap_is_zero():
    assert time_to_collision([0.5, 0.0], [1.0, 0.0], 1.0) == 0.0


def test_ttc_robot_approaching_static_obstacle():
    # 정지 장애물 쪽으로 로봇이 0.5 m/s: 상대 속도 = 0 − 0.5
    assert time_to_collision([3.0, 0.0], [-0.5, 0.0], 0.5) == pytest.approx(5.0)


def test_ttc_rejects_nan():
    with pytest.raises(ValueError):
        time_to_collision([math.nan, 0.0], [0.0, 0.0], 1.0)


# --- 차체 사각형 TTC ---

def test_footprint_ttc_head_on():
    # 앞 2 m 장애물(반경 0.2)이 1 m/s로 다가옴 → 앞면 0.3 + 반경 0.2에 닿을 때: (2 − 0.5) / 1
    ttc = footprint_time_to_collision([2.0, 0.0], [-1.0, 0.0], 0.2, LENGTH, WIDTH)
    assert ttc == pytest.approx(1.5, abs=1e-6)


def test_footprint_ttc_side_pass_in_narrow_gap_is_inf():
    # 옆 0.1 m 틈으로 나란히 지나감 (0.6 m 통로의 벽). 외접원(0.36 m) TTC는 충돌로 본다
    assert footprint_time_to_collision([1.0, 0.35], [-0.5, 0.0], 0.05, LENGTH, WIDTH) == math.inf
    assert math.isfinite(time_to_collision([1.0, 0.35], [-0.5, 0.0], 0.36 + 0.05))


def test_footprint_ttc_overlap_only_zero_when_approaching():
    assert footprint_time_to_collision([0.4, 0.0], [-0.5, 0.0], 0.2, LENGTH, WIDTH) == 0.0
    assert footprint_time_to_collision([0.4, 0.0], [0.5, 0.0], 0.2, LENGTH, WIDTH) == math.inf
    assert footprint_time_to_collision([0.4, 0.0], [0.0, 0.0], 0.2, LENGTH, WIDTH) == math.inf


def test_footprint_ttc_beyond_horizon_is_inf():
    assert footprint_time_to_collision([10.0, 0.0], [-1.0, 0.0], 0.2, LENGTH, WIDTH,
                                       horizon=5.0) == math.inf


def test_footprint_ttc_crossing_from_side():
    # 왼쪽 1.2 m에서 오른쪽으로 1 m/s: 옆면 0.2 + 반경 0.25 → (1.2 − 0.45) / 1
    ttc = footprint_time_to_collision([0.0, 1.2], [0.0, -1.0], 0.25, LENGTH, WIDTH)
    assert ttc == pytest.approx(0.75, abs=1e-6)


# --- 진행 경로 위험 ---

def _hazard(points, v, w, horizon=0.8):
    return path_hazard(np.asarray(points, float), v, w, LENGTH, WIDTH, front_margin=0.3,
                       side_margin=0.05, horizon=horizon)


def test_path_hazard_wall_ahead_blocks_forward_but_not_reverse():
    wall = [[0.5, y] for y in np.linspace(-1.0, 1.0, 41)]      # 앞면에서 0.2 m
    assert _hazard(wall, 0.5, 0.0) == pytest.approx(0.2)
    assert _hazard(wall, -0.3, 0.0) is None                       # 벽에서 멀어짐 (교착 해소)
    assert _hazard(wall, 0.0, 0.0) is None                        # 서 있으면 위험 없음


def test_path_hazard_obstacle_ahead_beyond_front_band():
    # 앞면 0.5 m 앞 점: 0.5 m/s로 0.8 s면 0.4 m 가서 띠(0.3 m) 안에 들어온다
    assert _hazard([[0.8, 0.0]], 0.5, 0.0) == pytest.approx(0.5)
    assert _hazard([[1.5, 0.0]], 0.5, 0.0) is None               # 아직 멀다


def test_path_hazard_narrow_corridor_side_walls_pass():
    # 0.6 m 통로: 양옆 벽이 차체 옆면에서 0.1 m. 직진은 막지 않는다
    walls = [[x, s * 0.3] for x in np.linspace(-1.0, 3.0, 81) for s in (1, -1)]
    assert _hazard(walls, 0.6, 0.0) is None


def test_path_hazard_rear_obstacle_blocks_reverse_only():
    rear = [[-0.5, 0.0]]
    assert _hazard(rear, -0.3, 0.0) == pytest.approx(0.2)
    assert _hazard(rear, 0.5, 0.0) is None


def test_path_hazard_rotation_sweeps_corner():
    # 앞 왼쪽 모서리 (0.3, 0.2) 근처 45° 방향 점 (중심에서 0.354 m < 모서리 회전 반경 0.36 m).
    # 왼쪽(반시계)으로 돌면 모서리가 쓸고 지나가고, 오른쪽으로 돌면 멀어진다
    point = [[0.25, 0.25]]
    assert _hazard(point, 0.0, 1.0) is not None
    assert _hazard(point, 0.0, -1.0) is None
    assert _hazard([[2.0, 0.0]], 0.0, 1.0) is None


def test_path_hazard_turning_into_wall():
    # 왼쪽 0.25 m 벽 (옆면에서 0.05 m 초과)을 향해 왼쪽으로 꺾으며 전진
    wall = [[x, 0.45] for x in np.linspace(-1.0, 2.0, 61)]
    assert _hazard(wall, 0.5, 1.0) is not None
    assert _hazard(wall, 0.5, 0.0) is None


def test_path_hazard_ignores_nan_and_empty():
    assert _hazard(np.empty((0, 2)), 0.5, 0.0) is None
    assert _hazard([[math.nan, 0.0]], 0.5, 0.0) is None


# --- 속도별 앞 띠 (식당, 서빙 로봇 공통 약속) ---

SERVING_LENGTH, SERVING_WIDTH = 0.565, 0.537
SERVING_HX = SERVING_LENGTH / 2
BAND = dict(reaction_time=0.3, decel=1.0, stop_margin=0.05, minimum=0.05)
VECTORS = os.path.join(os.path.dirname(__file__), 'data', 'path_hazard_band_vectors.json')


@pytest.mark.parametrize('v, band', [(0.8, 0.61), (0.3, 0.185), (0.05, 0.06625), (0.0, 0.05),
                                     (-0.3, 0.185), (-0.8, 0.61)])
def test_front_band_table(v, band):
    # d(v) = |v|·0.3 + v²/2 + 0.05 (후진도 |v|)
    assert front_band(v, **BAND) == pytest.approx(band)


def test_front_band_minimum_and_bad_input():
    assert front_band(0.0, 0.3, 1.0, 0.0, 0.05) == pytest.approx(0.05)
    with pytest.raises(ValueError):
        front_band(math.nan, **BAND)
    with pytest.raises(ValueError):
        front_band(0.5, 0.3, 0.0, 0.05, 0.05)


def test_band_horizon_matches_band_reach():
    # 등속으로 horizon 동안 간 거리 + 옆 여유 s = d(v) (최소 시간이 걸리지 않는 속도에서)
    for v in (0.6, 0.8):
        h = band_horizon(v, 0.3, 1.0, 0.5)
        assert v * h + 0.05 == pytest.approx(front_band(v, **BAND))
    assert band_horizon(0.0, 0.3, 1.0, 0.5) == 0.5


def _band_hazard(points, v, w=0.0, extra=0.0):
    margin = front_band(v, **BAND) + extra
    return path_hazard(np.asarray(points, float), v, w, SERVING_LENGTH, SERVING_WIDTH, margin, 0.05,
                       band_horizon(v, 0.3, 1.0, 0.5), stopping_band=True)


def test_band_pickup_creep_toward_counter_is_not_hazard():
    # 12/2 MPPI 측정: 픽업 자리에서 카운터가 몸 앞 0.25 m, 방향 맞추기 0.05 m/s 전진이 고정 0.3 m 띠에 막혔다
    counter = [[SERVING_HX + 0.25, y] for y in np.linspace(-0.6, 0.6, 25)]
    assert _band_hazard(counter, 0.05) is None
    fixed = path_hazard(np.asarray(counter), 0.05, 0.0, SERVING_LENGTH, SERVING_WIDTH, 0.3, 0.05, 0.5)
    assert fixed == pytest.approx(0.25)                          # 고정 띠는 막는다 (측정과 같다)


def test_band_fast_forward_stops_before_fixed_band():
    assert _band_hazard([[SERVING_HX + 0.5, 0.0]], 0.8) == pytest.approx(0.5)
    assert _band_hazard([[SERVING_HX + 0.65, 0.0]], 0.8) is None


def test_band_reverse_uses_same_formula():
    assert _band_hazard([[-SERVING_HX - 0.15, 0.0]], -0.3) == pytest.approx(0.15)
    assert _band_hazard([[-SERVING_HX - 0.25, 0.0]], -0.3) is None
    assert _band_hazard([[-SERVING_HX - 0.25, 0.0]], -0.05) is None
    # 앞 카운터에 붙어 있어도 후진은 막지 않는다
    assert _band_hazard([[SERVING_HX + 0.02, 0.0]], -0.3) is None


def test_band_does_not_count_travel_twice():
    # 띠를 매 시각 다시 붙이면 앞 끝이 d(v) + v·horizon (0.6 m/s: 0.41 + 0.36)까지 늘어난다
    assert _band_hazard([[SERVING_HX + 0.5, 0.0]], 0.6) is None
    assert path_hazard(np.asarray([[SERVING_HX + 0.5, 0.0]]), 0.6, 0.0, SERVING_LENGTH,
                       SERVING_WIDTH, 0.41, 0.05, 0.6) is not None


def test_band_hysteresis_extra_margin():
    counter = [[SERVING_HX + 0.08, y] for y in np.linspace(-0.6, 0.6, 25)]
    assert _band_hazard(counter, 0.05) is None
    assert _band_hazard(counter, 0.05, extra=0.03) == pytest.approx(0.08)


def _nan(value):
    return math.nan if value is None else value


def test_band_vectors_file():
    # C++ MPPI critic으로 옮길 때 쓰는 시험 벡터 (data/make_path_hazard_band_vectors.py로 만든다)
    with open(VECTORS) as f:
        vectors = json.load(f)['vectors']
    assert len(vectors) >= 20
    assert {'measured', 'boundary', 'rotation', 'reverse', 'side'} <= {v['kind'] for v in vectors}
    assert {True, False} == {v['expected']['hazard'] for v in vectors}
    for vec in vectors:
        i, e = vec['input'], vec['expected']
        points = np.array([[_nan(c) for c in p] for p in i['points']], float)
        margin = front_band(i['linear_x'], i['reaction_time'], i['decel'], i['stop_margin'],
                            i['minimum']) + i['extra_margin']
        horizon = band_horizon(i['linear_x'], i['reaction_time'], i['decel'], i['horizon_min'])
        assert margin == pytest.approx(e['front_margin'], abs=1e-12), vec['name']
        assert horizon == pytest.approx(e['horizon'], abs=1e-12), vec['name']
        result = path_hazard(points, i['linear_x'], i['angular_z'], i['length'], i['width'], margin,
                             i['side_margin'], horizon, i['dt'], stopping_band=True)
        assert (result is not None) == e['hazard'], vec['name']
        if e['hazard']:
            assert result == pytest.approx(e['clearance'], abs=1e-9), vec['name']
