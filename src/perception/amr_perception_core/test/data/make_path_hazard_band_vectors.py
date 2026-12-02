"""속도별 앞 띠 진행 경로 판정 시험 벡터를 만든다 (path_hazard_band_vectors.json).

다음 단계에서 같은 판정을 C++ MPPI critic으로 옮길 때 이 파일로 결과가 같은지 본다.
입력: 몸체 좌표 점, 명령 (v, w), 몸 크기, 띠 파라미터(t, a, s, minimum, 더할 여유), side_margin, 최소 시간, dt
결과: front_margin = front_band(v) + 여유, horizon = band_horizon(v), path_hazard(stopping_band=True) 위험 여부·거리.
각 경우의 기대(hazard)는 손으로 정한 값이고, 만들 때 실제 결과와 다르면 멈춘다.

    python3 make_path_hazard_band_vectors.py   (amr_perception_core가 import되는 곳에서)
"""

import json
import math
import os

import numpy as np

from amr_perception_core.collision import band_horizon, front_band, path_hazard

# 서빙 로봇 공통 약속 (몸 0.565 × 0.537 m, t 0.3 s, a 1.0 m/s², s 0.05 m, 최소 0.05 m)
LENGTH, WIDTH = 0.565, 0.537
HX, HY = LENGTH / 2, WIDTH / 2
BAND = dict(reaction_time=0.3, decel=1.0, stop_margin=0.05, minimum=0.05)
SIDE_MARGIN, HORIZON_MIN, DT = 0.05, 0.5, 0.05


def wall_x(x, half=0.6, n=25):
    """몸 앞(x > 0)이나 뒤(x < 0)에 y축과 나란한 벽 (카운터 면)."""
    return [[x, float(y)] for y in np.linspace(-half, half, n)]


def wall_y(y, x0=-1.0, x1=2.0, n=61):
    """몸 옆에 x축과 나란한 벽."""
    return [[float(x), y] for x in np.linspace(x0, x1, n)]


# (이름, 분류, 설명, 점들, v, w, 더할 여유, 기대 위험)
CASES = [
    ('pickup_creep_counter_025', 'measured', '12/2 측정: 0.05 m/s 방향 맞추기 전진, 카운터가 몸 앞 0.25 m (띠 0.066)',
     wall_x(HX + 0.25), 0.05, 0.0, 0.0, False),
    ('pickup_creep_counter_006', 'boundary', '0.05 m/s, 카운터 0.06 m < 띠 0.066',
     wall_x(HX + 0.06), 0.05, 0.0, 0.0, True),
    ('fast_080_point_050', 'speed', '0.8 m/s, 앞 0.5 m 점 (띠 0.61)', [[HX + 0.5, 0.0]], 0.8, 0.0, 0.0, True),
    ('fast_080_counter_062', 'boundary', '0.8 m/s, 앞 0.62 m 카운터 > 띠 0.61',
     wall_x(HX + 0.62), 0.8, 0.0, 0.0, False),
    ('mid_060_point_040', 'boundary', '0.6 m/s 띠 0.41, 앞 0.40 m', [[HX + 0.40, 0.0]], 0.6, 0.0, 0.0, True),
    ('mid_060_point_042', 'boundary', '0.6 m/s 띠 0.41, 앞 0.42 m', [[HX + 0.42, 0.0]], 0.6, 0.0, 0.0, False),
    ('mid_030_point_018', 'boundary', '0.3 m/s 띠 0.185, 앞 0.18 m', [[HX + 0.18, 0.1]], 0.3, 0.0, 0.0, True),
    ('mid_030_point_021', 'boundary',
     '0.3 m/s 띠 0.185, 앞 0.21 m (최소 시간 0.5 s의 옆 판정 앞 끝 0.2 m보다도 멀다)',
     [[HX + 0.21, 0.1]], 0.3, 0.0, 0.0, False),
    ('reverse_030_rear_015', 'reverse', '후진 0.3 m/s, 뒤 0.15 m 점 (띠 0.185)', [[-HX - 0.15, 0.0]], -0.3, 0.0, 0.0, True),
    ('reverse_030_rear_025', 'reverse', '후진 0.3 m/s, 뒤 0.25 m 벽', wall_x(-HX - 0.25), -0.3, 0.0, 0.0, False),
    ('reverse_005_rear_counter_025', 'reverse', '후진 0.05 m/s, 뒤 0.25 m 벽 (픽업 자리에서 빠지기)',
     wall_x(-HX - 0.25), -0.05, 0.0, 0.0, False),
    ('reverse_away_from_front_counter', 'reverse', '카운터 앞 0.02 m에서 후진: 멀어지므로 막지 않음 (11/30 후진 복구 거부)',
     wall_x(HX + 0.02), -0.3, 0.0, 0.0, False),
    ('forward_rear_point_close', 'reverse', '전진 중 뒤 0.03 m 점: 멀어짐', [[-HX - 0.03, 0.0]], 0.5, 0.0, 0.0, False),
    ('stopped_counter_002', 'speed', '정지 명령: 카운터 0.02 m여도 위험 아님', wall_x(HX + 0.02), 0.0, 0.0, 0.0, False),
    ('rotate_ccw_corner', 'rotation', '제자리 왼쪽 회전, 앞 왼쪽 모서리(43.5°) 옆 50° 점 (중심 0.38 m < 외접 0.39 m, 옆면 밖 0.023 m)',
     [[0.38 * math.cos(math.radians(50)), 0.38 * math.sin(math.radians(50))]], 0.0, 1.0, 0.0, True),
    ('rotate_cw_corner', 'rotation', '같은 점에서 오른쪽 회전: 모서리가 멀어짐',
     [[0.38 * math.cos(math.radians(50)), 0.38 * math.sin(math.radians(50))]], 0.0, -1.0, 0.0, False),
    ('rotate_far_point', 'rotation', '제자리 회전, 앞 2 m 점', [[2.0, 0.0]], 0.0, 1.0, 0.0, False),
    ('turn_into_side_wall', 'rotation', '0.5 m/s 왼쪽으로 꺾으며 왼쪽 0.1 m 벽 쪽으로', wall_y(HY + 0.1), 0.5, 1.0, 0.0, True),
    ('straight_along_side_wall', 'side', '0.5 m/s 직진, 왼쪽 0.1 m 벽과 나란히', wall_y(HY + 0.1), 0.5, 0.0, 0.0, False),
    ('narrow_aisle_080', 'side', '0.8 m/s 직진, 양옆 0.06 m 벽 (좁은 통로)',
     wall_y(HY + 0.06) + wall_y(-HY - 0.06), 0.8, 0.0, 0.0, False),
    ('side_graze_003', 'side', '0.3 m/s 직진, 앞 0.12 m·옆면 밖 0.03 m 점 (모서리 스침, 0.5 s 안에 닿음)',
     [[HX + 0.12, HY + 0.03]], 0.3, 0.0, 0.0, True),
    ('side_graze_008', 'side', '0.3 m/s 직진, 앞 0.12 m·옆면 밖 0.08 m 점', [[HX + 0.12, HY + 0.08]], 0.3, 0.0, 0.0, False),
    ('arc_left_point_on_arc', 'rotation', '0.4 m/s·0.8 rad/s 왼쪽 원호 위 점 (반경 0.5 m, 0.3 rad 앞)',
     [[0.5 * math.sin(0.3) + HX * math.cos(0.3) + 0.02, 0.5 * (1 - math.cos(0.3)) + HX * math.sin(0.3)]],
     0.4, 0.8, 0.0, True),
    ('arc_right_point_left', 'rotation', '같은 점에서 오른쪽 원호: 점이 이미 앞 띠(0.25 m) 안이라 위험',
     [[0.5 * math.sin(0.3) + HX * math.cos(0.3) + 0.02, 0.5 * (1 - math.cos(0.3)) + HX * math.sin(0.3)]],
     0.4, -0.8, 0.0, True),
    ('arc_left_point_right', 'rotation', '0.4 m/s 왼쪽 원호, 오른쪽 앞 옆면 밖 0.1 m 점: 멀어짐',
     [[HX + 0.1, -HY - 0.1]], 0.4, 0.8, 0.0, False),
    ('hysteresis_off_008', 'hysteresis', '0.05 m/s, 카운터 0.08 m, 정지 전 (띠 0.066)', wall_x(HX + 0.08), 0.05, 0.0, 0.0, False),
    ('hysteresis_on_008', 'hysteresis', '같은 자리, 진행 경로 정지 중 (띠 0.066 + 0.03)', wall_x(HX + 0.08), 0.05, 0.0, 0.03, True),
    ('nan_point_ignored', 'input', 'NaN 점은 뺀다, 남은 점은 멀다', [[float('nan'), 0.0], [HX + 1.5, 0.0]], 0.5, 0.0, 0.0, False),
]


def build():
    vectors = []
    for name, kind, note, points, v, w, extra, expect in CASES:
        margin = front_band(v, **BAND) + extra
        horizon = band_horizon(v, BAND['reaction_time'], BAND['decel'], HORIZON_MIN)
        result = path_hazard(np.asarray(points, float), v, w, LENGTH, WIDTH, margin, SIDE_MARGIN,
                             horizon, DT, stopping_band=True)
        if (result is not None) != expect:
            raise SystemExit(f'{name}: 기대 {expect}, 결과 {result}')
        vectors.append({
            'name': name, 'kind': kind, 'note': note,
            'input': {'points': [[None if math.isnan(c) else c for c in p] for p in points],
                      'linear_x': v, 'angular_z': w, 'length': LENGTH, 'width': WIDTH,
                      **BAND, 'extra_margin': extra, 'side_margin': SIDE_MARGIN,
                      'horizon_min': HORIZON_MIN, 'dt': DT},
            'expected': {'front_margin': margin, 'horizon': horizon, 'hazard': result is not None,
                         'clearance': result},
        })
    return vectors


if __name__ == '__main__':
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'path_hazard_band_vectors.json')
    doc = {'description': '속도별 앞 띠 진행 경로 판정 (collision.front_band·band_horizon·path_hazard stopping_band=True). '
                          'points는 몸체 좌표 [x, y] (null = NaN, 버림). 만든 곳: make_path_hazard_band_vectors.py',
           'vectors': build()}
    with open(out, 'w') as f:
        json.dump(doc, f, ensure_ascii=False, indent=1)
        f.write('\n')
    print(f'{len(doc["vectors"])}개 → {out}')
