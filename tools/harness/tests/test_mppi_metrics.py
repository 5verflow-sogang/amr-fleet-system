"""식당 MPPI 측정 분석(mppi_metrics) 계산 - 가짜 데이터로, ROS 없이."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mppi_metrics as mm  # noqa: E402

REPO = Path(__file__).resolve().parents[3]


def test_percentile_matches_linear_interpolation():
    assert mm.percentile([], 50) is None
    assert mm.percentile([3.0], 95) == 3.0
    assert mm.percentile([1, 2, 3, 4, 5], 50) == 3
    assert mm.percentile([0.0, 10.0], 95) == pytest.approx(9.5)


def test_clock_map_interpolates_and_extends():
    to_sim = mm.ClockMap([(100.0, 0.0), (104.0, 1.0)])     # 벽시계 4 s에 시뮬 1 s (RTF 0.25)
    assert to_sim(102.0) == pytest.approx(0.5)
    assert to_sim(105.0) == pytest.approx(2.0)                # 끝 뒤는 기울기 1
    assert mm.ClockMap([])(7.0) == 7.0                        # /clock 없으면 그대로


def test_interp_pose_and_last_before():
    s = [(0.0, 0.0, 0.0, 0.0), (1.0, 1.0, 2.0, math.pi / 2)]
    assert mm.interp_pose(s, 0.5) == pytest.approx((0.5, 1.0, math.pi / 4))
    assert mm.interp_pose(s, 1.5) is None
    assert mm.last_before(s, 0.9)[0] == 0.0
    assert mm.last_before(s, 0.9, max_dt=0.5) is None
    # -179°→179°는 짧은 쪽(2°)으로 돈다
    wrap = [(0.0, 0, 0, math.radians(179)), (1.0, 0, 0, math.radians(-179))]
    assert abs(mm.interp_pose(wrap, 0.5)[2]) == pytest.approx(math.pi, abs=1e-6)


def _ramp(rate, dt=0.05, n=20, w=0.0):
    """컨트롤러 20 Hz, 선속도를 rate [m/s²]로 올리는 명령."""
    return [(i * dt, rate * i * dt, w) for i in range(n)]


def test_smoother_not_clipped_when_request_within_limits():
    ctrl = _ramp(0.5)
    nav = [(t + 0.01, v, w) for t, v, w in ctrl]                # 평활기가 그대로 통과
    s = mm.smoother_stats(ctrl, nav)
    assert s['paired'] == 20 and s['unpaired'] == 0
    assert s['clipped_ratio'] == 0.0
    assert s['accel_over_ratio'] == 0.0
    assert s['requested_accel']['max'] == pytest.approx(0.5)


def test_smoother_clipping_and_over_accel_requests_are_counted():
    ctrl = _ramp(2.0)                                         # MPPI가 2.0 m/s²로 요청
    nav = [(t + 0.01, min(v, 1.0 * t), w) for t, v, w in ctrl]   # 평활기가 1.0 m/s²로 자름
    s = mm.smoother_stats(ctrl, nav)
    assert s['accel_over_ratio'] == 1.0
    assert s['clipped_ratio'] == pytest.approx(19 / 20)       # t=0 하나만 같고 나머지는 차 0.05 이상
    assert s['abs_dv']['max'] == pytest.approx(2.0 * 0.95 - 0.95)
    # 짝이 너무 먼 평활 후 명령(복구 행동·감속 꼬리)은 뺀다
    s2 = mm.smoother_stats(ctrl, nav + [(5.0, 0.0, 0.3)])
    assert s2['unpaired'] == 1 and s2['paired'] == 20


def test_smoother_angular_accel_and_gaps():
    ctrl = [(0.0, 0.0, 0.0), (0.05, 0.0, 0.5), (1.0, 0.0, 0.5)]   # 0.05 s에 0.5 rad/s → 10 rad/s², 다음은 쉼(간격 0.95 s)
    s = mm.smoother_stats(ctrl, [])
    assert s['accel_steps'] == 1 and s['ang_accel_over_ratio'] == 1.0
    assert s['clipped_ratio'] is None


def test_speed_stats_by_stage():
    s = mm.speed_stats([0.0, 0.0, 0.4, 0.58, 0.5], {
        'controller': [(0, 0.8, 0), (1, 0.7, 0)], 'nav': [(0, 0.6, 0)], 'cmd_vel': []})
    assert s['gt_max'] == pytest.approx(0.58)
    assert s['gt_mean_moving'] == pytest.approx((0.4 + 0.58 + 0.5) / 3)
    assert s['moving_ratio'] == pytest.approx(0.6)
    assert s['controller_v_max'] == 0.8 and s['nav_v_max'] == 0.6 and s['cmd_vel_v_max'] is None


def test_peer_tracker_extrapolates_like_fleet_peer_layer():
    tr = mm.PeerTracker()
    tr.update('amr_02', 0.0, 0.0, 0.0)
    tr.update('amr_02', 0.5, 0.25, 0.0)                      # 0.5 m/s로 x 방향
    assert tr.predict('amr_02', 1.0) == pytest.approx((0.5, 0.0))
    assert tr.predict('amr_02', 2.0) == pytest.approx((0.75, 0.0))   # 외삽은 최대 1 s
    assert tr.predict('amr_02', 3.0) is None                          # 2 s 넘게 소식 없으면 뺀다
    tr.update('amr_02', 0.5, 9.0, 9.0)                       # 같은 시각 상태는 무시
    assert tr.predict('amr_02', 0.5) == pytest.approx((0.25, 0.0))
    tr.update('amr_03', 0.0, 0.0, 0.0)
    tr.update('amr_03', 0.5, 5.0, 0.0)                       # 10 m/s 튐 → 2.0 m/s로 자름
    assert tr.peers['amr_03'][3] == pytest.approx(2.0)


def test_peer_box_error_zero_when_states_exact_and_grows_with_localization_offset():
    # amr_02가 x 방향 0.5 m/s 등속. 상태 2 Hz, 도착 지연 0.1 s
    gt = {'amr_02': [(i * 0.01, 0.5 * i * 0.01, 0.0, 0.0) for i in range(1001)]}
    exact = [(k * 0.5 + 0.1, k * 0.5, 'amr_02', 0.25 * k, 0.0) for k in range(20)]
    err = mm.peer_box_errors(exact, gt)['amr_02']
    assert max(err['state_error']) == pytest.approx(0.0, abs=1e-9)
    # 등속이면 외삽이 맞는다. 두 번째 상태가 오기 전(속도 모름, 처음 3 표본)만 뒤처진다
    assert err['box_error'][:3] == pytest.approx([0.05, 0.15, 0.25])
    assert max(err['box_error'][3:]) == pytest.approx(0.0, abs=1e-6)
    shifted = [(a, s, r, x, y + 0.2) for a, s, r, x, y in exact]   # 위치추정이 옆으로 20 cm 틀림
    err2 = mm.peer_box_errors(shifted, gt)['amr_02']
    assert mm.percentile(err2['state_error'], 50) == pytest.approx(0.2)
    assert mm.percentile(err2['box_error'], 50) == pytest.approx(0.2)


def test_rect_gap_and_point_gap():
    a = mm.body_corners(0.0, 0.0, 0.0)
    b = mm.body_corners(1.0, 0.0, 0.0)                        # 앞뒤로 1 m: 사이 1 - 0.565
    assert mm.rect_gap(a, b) == pytest.approx(1.0 - 0.565)
    assert mm.rect_gap(a, mm.body_corners(0.2, 0.0, 0.3)) == 0.0     # 겹침
    c = mm.body_corners(0.0, 1.0, math.pi / 2)                # 옆, 90° 돌아 있음: 1 - 0.537/2 - 0.565/2
    assert mm.rect_gap(a, c) == pytest.approx(1.0 - 0.537 / 2 - 0.565 / 2)
    assert mm.point_body_gap(1.0, 0.0, 0.0, 0.0, 0.0) == pytest.approx(1.0 - 0.565 / 2)
    assert mm.point_body_gap(0.0, 1.0, 0.0, 0.0, math.pi / 2) == pytest.approx(1.0 - 0.565 / 2)
    assert mm.point_body_gap(0.1, 0.1, 0.0, 0.0, 0.0) == 0.0


def test_robot_gaps_finds_closest_moment():
    gt = {'amr_01': [(t, 0.0, 0.0, 0.0) for t in (0.0, 1.0, 2.0)],
          'amr_02': [(0.0, 3.0, 0.0, 0.0), (1.0, 1.0, 0.0, 0.0), (2.0, 3.0, 0.0, 0.0)]}
    gaps = mm.robot_gaps(gt, sample_dt=0.5)
    assert gaps[('amr_01', 'amr_02')]['min'] == pytest.approx(1.0 - 0.565)
    assert gaps[('amr_01', 'amr_02')]['t'] == pytest.approx(1.0)


def test_static_gap_uses_nearest_cell_within_search():
    poses = [(0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.5, 0.0)]
    cells = [(0.0, 1.0), (5.0, 5.0)]
    g = mm.static_gap(poses, cells)
    assert g['min'] == pytest.approx(0.5 - 0.537 / 2) and g['t'] == 1.0
    assert mm.static_gap(poses, [(9.0, 9.0)]) is None          # 찾는 반경 밖뿐


def test_occupied_cells_reads_pgm_edges(tmp_path):
    # 4 x 3 지도: 가운데 2 x 1 블록 + 꽉 찬 3 x 3 안쪽 칸은 빠지는지
    w, h = 5, 5
    px = [254] * (w * h)
    for r in range(1, 4):
        for c in range(1, 4):
            px[r * w + c] = 0                                  # 3 x 3 점유 블록
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# comment\n5 5\n255\n' + bytes(px))
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nresolution: 1.0\norigin: [10.0, 20.0, 0]\nnegate: 0\n'
                                     'occupied_thresh: 0.65\n')
    cells = mm.occupied_cells(tmp_path / 'm.yaml')
    assert len(cells) == 8                                     # 가운데 하나는 안쪽
    assert (12.5, 22.5) not in cells
    assert (11.5, 23.5) in cells                               # 이미지 1행 1열 = 지도 위쪽
    assert mm.occupied_cells(tmp_path / 'm.yaml', (1.0, 0.0))[0][0] == pytest.approx(cells[0][0] + 1.0)


def test_count_missed_rate_by_robot():
    lines = [
        '[component_container_isolated-7] [WARN] [1733.1] [amr_01.controller_server]: '
        'Control loop missed its desired rate of 20.0000Hz',
        '[component_container_isolated-8] [WARN] [1733.2] [amr_02.controller_server]: '
        'Control loop missed its desired rate of 20.0000Hz',
        '[component_container_isolated-7] [WARN] [1733.3] [amr_01.controller_server]: '
        'Control loop missed its desired rate of 20.0000Hz',
        '[controller_server-3] [WARN] [1733.4] [controller_server]: Control loop missed its desired rate of 20.0000Hz',
        '[amr_01.controller_server]: Received a goal, begin computing control effort.',
    ]
    assert mm.count_missed_rate(lines) == {'total': 4, 'by_robot': {'amr_01': 2, 'amr_02': 1, 'unknown': 1}}


def test_summarize_and_text_on_fake_run():
    ctrl = _ramp(2.0)
    data = {
        'cmd': {'amr_01': {'controller': ctrl, 'nav': [(t + 0.01, min(v, t), w) for t, v, w in ctrl],
                           'cmd_vel': [(t + 0.02, min(v, t), w) for t, v, w in ctrl]}},
        'gt': {'amr_01': [(i * 0.1, 0.05 * i, 0.0, 0.0) for i in range(21)],
               'amr_02': [(i * 0.1, 3.0, 0.0, 0.0) for i in range(21)]},
        'gt_speed': {'amr_01': [0.5] * 21, 'amr_02': [0.0] * 21},
        'states': [(0.1 + k * 0.5, k * 0.5, rid, x, 0.0) for k in range(4)
                   for rid, x in (('amr_01', 0.25 * k), ('amr_02', 3.0))],
    }
    s = mm.summarize(data, occupied=[(0.0, 1.0)])
    assert set(s['robots']) == {'amr_01', 'amr_02'}
    assert s['robots']['amr_01']['smoother']['accel_over_ratio'] == 1.0
    assert s['closest_pair']['pair'] == 'amr_01-amr_02'
    assert s['closest_pair']['min'] == pytest.approx(3.0 - 1.0 - 0.565)
    assert s['robots']['amr_01']['static_gap']['min'] == pytest.approx(1.0 - 0.537 / 2)
    assert s['peer_state_error_all']['max'] == pytest.approx(0.0, abs=1e-9)
    text = mm.to_text(s, {'total': 3, 'by_robot': {'amr_01': 3}})
    assert '(a) 평활기' in text and 'amr_01 3' in text


def test_restaurant_map_loads():
    cells = mm.occupied_cells(REPO / 'src/localization/amr_mapping/maps/restaurant_gt.yaml')
    xs = [c[0] for c in cells]
    assert cells and -12.5 <= min(xs) and max(xs) <= 30.0


def test_stop_breakdown_splits_critical_time_by_cause_and_counts_recoveries():
    log_lines = [
        '[safety_node-1] [WARN] [100.0] [amr_01.safety]: CRITICAL (limit 0.0): 진행 경로에 장애물 0.25 m',
        '[safety_node-1] [WARN] [101.0] [amr_01.safety]: CRITICAL (limit 0.0): 진행 경로에 장애물 0.24 m',
        '[safety_node-1] [INFO] [104.0] [amr_01.safety]: NORMAL (limit inf): ',
        '[safety_node-2] [WARN] [110.0] [amr_02.safety]: CRITICAL (limit 0.0): 진행 경로에 장애물 0.3 m',
        '[safety_node-2] [INFO] [112.0] [amr_02.safety]: WARNING (limit 0.6): 근접 0.26 m',
        '[c-3] [ERROR] [105.0] [amr_01.controller_server]: Failed to make progress',
        '[c-4] [INFO] [106.0] [amr_01.behavior_server]: Running spin',
        '[safety_node-3] [WARN] [120.0] [amr_03.safety]: CRITICAL (limit 0.0): TTC 0.9 s (track 5)',
        '[c-5] [INFO] [130.0] [amr_03.controller_server]: Received a goal',
    ]
    log = mm.parse_stop_log(log_lines)
    assert mm.critical_episodes(log['safety']['amr_01'], log['end']) == [(100.0, 104.0, '(limit 0.0): 진행 경로에 장애물 0.25 m')]
    # amr_01: 벽 앞(점유 칸이 몸 앞 0.2 m), amr_02: 다른 로봇 1 m 옆, amr_03: 혼자 열린 곳 (끝까지 CRITICAL → 로그 끝까지)
    gt = {
        'amr_01': [(0.0, 0.0, 0.0, 0.0), (100.0, 0.0, 0.0, 0.0)],
        'amr_02': [(0.0, 5.0, 0.0, 0.0), (100.0, 5.0, 0.0, 0.0)],
        'amr_03': [(0.0, 10.0, 5.0, 0.0), (100.0, 10.0, 5.0, 0.0)],
        'amr_04': [(0.0, 6.0, 0.0, 0.0), (100.0, 6.0, 0.0, 0.0)],
    }
    occupied = [(0.2825 + 0.2, 0.0)]
    to_sim = mm.ClockMap([(100.0, 10.0), (140.0, 20.0)])      # 벽시계 4 s에 시뮬 1 s
    out = mm.stop_breakdown(log, gt, to_sim, occupied)
    r1, r2, r3 = (out['robots'][k] for k in ('amr_01', 'amr_02', 'amr_03'))
    assert r1['by_cause']['static'] == {'count': 1, 'time': pytest.approx(1.0)}
    assert r1['progress_fail'] == 1 and r1['recovery'] == {'spin': 1}
    assert r2['by_cause']['robot']['time'] == pytest.approx(0.5)
    assert r3['by_cause']['other']['time'] == pytest.approx(2.5)
    assert out['by_cause']['static']['count'] == 1
    assert out['top_spots'][0]['cause'] == 'other'


def test_stop_breakdown_drops_stops_before_measurement_window():
    # 띄우는 중 scan이 오기 전 정지(scan 끊김)는 측정 구간 밖: 다 앞이면 빼고, 걸치면 구간 시작부터 센다
    log = mm.parse_stop_log([
        '[safety_node-1] [WARN] [90.0] [amr_01.safety]: CRITICAL (limit 0.0): scan 끊김',
        '[safety_node-1] [INFO] [94.0] [amr_01.safety]: NORMAL (limit inf): ',
        '[safety_node-2] [WARN] [96.0] [amr_02.safety]: CRITICAL (limit 0.0): scan 끊김',
        '[safety_node-2] [INFO] [104.0] [amr_02.safety]: NORMAL (limit inf): ',
    ])
    gt = {'amr_01': [(10.0, 0.0, 0.0, 0.0), (20.0, 0.0, 0.0, 0.0)],
          'amr_02': [(10.0, 9.0, 0.0, 0.0), (20.0, 9.0, 0.0, 0.0)]}
    to_sim = mm.ClockMap([(80.0, 5.0), (120.0, 15.0)])      # 벽시계 4 s에 시뮬 1 s, 벽 100 = 시뮬 10
    out = mm.stop_breakdown(log, gt, to_sim, None, window_start=10.0)
    assert out['robots']['amr_01']['by_cause'] == {}
    assert out['robots']['amr_02']['by_cause']['other']['time'] == pytest.approx(1.0)
    assert 'unknown' not in out['by_cause']


def test_moving_object_stop_next_to_wall_is_not_static():
    # 손님 TTC 정지는 카운터 옆이어도 정적 장애물 정지가 아니다 (12/3 integ3peak 5호)
    gt = {'amr_01': [(0.0, 0.0, 0.0, 0.0), (100.0, 0.0, 0.0, 0.0)]}
    occupied = [(0.2825 + 0.2, 0.0)]
    assert mm.classify_stop('amr_01', 50.0, gt, occupied, '(limit 0.0): TTC 0.9 s (track 521)')[0] == 'other'
    assert mm.classify_stop('amr_01', 50.0, gt, occupied, '(limit 0.0): 진행 경로에 장애물 0.25 m')[0] == 'static'
