"""목표 자리 검사 스크립트(tools/check_stations.py): 작은 가짜 지도로 세 검사와 옮기기 제안, 그리고 식당 자리 전체.

기준값(12/2 공통 약속): 몸 0.565 x 0.537 m, e 0.05, s 0.05 → (a) 회전 0.4897 m, (b) 앞 0.10 m, (c) 몸 0.05 m.
"""
import importlib.util
import math
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / 'tools' / 'check_stations.py'
_spec = importlib.util.spec_from_file_location('check_stations', TOOLS)
cs = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cs)

UP, DOWN = math.pi / 2, -math.pi / 2


def make_map(tmp_path, name, res, size, occupied=(), unknown=(), origin=(-2.0, -2.0)):
    """size x size m 빈 지도에 상자 [(xmin, ymin, xmax, ymax)]를 칠한다 (칸 중심이 상자 안이면, 지도 도구와 같은 규칙)."""
    n = int(round(size / res))
    img = bytearray([cs.FREE]) * (n * n)
    for boxes, val in ((occupied, 0), (unknown, 205)):
        for xmin, ymin, xmax, ymax in boxes:
            for j in range(n):
                cy = origin[1] + (j + 0.5) * res
                if not ymin <= cy <= ymax:
                    continue
                for c in range(n):
                    cx = origin[0] + (c + 0.5) * res
                    if xmin <= cx <= xmax:
                        img[(n - 1 - j) * n + c] = val
    (tmp_path / f'{name}.pgm').write_bytes(f'P5\n{n} {n}\n255\n'.encode() + bytes(img))
    (tmp_path / f'{name}.yaml').write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{origin[0]}, {origin[1]}, 0]\nnegate: 0\n',
        encoding='utf-8')
    return cs.GridMap.load(str(tmp_path / f'{name}.yaml'))


def test_params_follow_the_shared_values():
    p = cs.Params()
    assert p.circumscribed == pytest.approx(0.3897, abs=1e-4)
    assert p.need_rotate == pytest.approx(0.4897, abs=1e-4)   # 0.39 + e + s
    assert p.need_front == pytest.approx(0.10)                # 띠 최솟값 s + e
    assert p.need_body == pytest.approx(0.05)
    assert p.band(0.8) == pytest.approx(0.8 * 0.3 + 0.32 + 0.05)  # 안전 노드 앞 띠와 같은 식


def test_load_stations_reads_pose_lines_only(tmp_path):
    f = tmp_path / 's.yaml'
    f.write_text('# 머리말 a: [1, 2, 3]\nstations:\n  a: [1.5, -2, 1.57079633]  # 주석\n  # b: [0, 0, 0]\n'
                 '  c: [ -0.5 , 4.0e0, 0.0 ]\nother: 3\n', encoding='utf-8')
    assert cs.load_stations(str(f)) == {'a': (1.5, -2.0, 1.57079633), 'c': (-0.5, 4.0, 0.0)}


def test_wall_ahead_far_enough_passes(tmp_path):
    # 북쪽 벽 아래면 y 0.70: 중심에서 0.70, 몸 앞면에서 0.4175
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(-2, 0.70, 2, 0.80)])
    meas = cs.measure_pose((0.0, 0.0, UP), [m])
    assert meas['rotate'].value == pytest.approx(0.70)
    assert meas['front'].value == pytest.approx(0.70 - 0.2825)
    assert meas['body'].value == pytest.approx(0.70 - 0.2825)
    assert cs.passes(meas)


def test_wall_too_close_to_turn_fails_with_shortfall(tmp_path):
    # 벽 0.45: 서 있는 건 되지만(앞 0.1675, 몸 0.1675) 돌 공간이 4 cm 모자란다
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(-2, 0.45, 2, 0.55)])
    meas = cs.measure_pose((0.0, 0.0, UP), [m])
    assert meas['front'].ok and meas['body'].ok
    assert not meas['rotate'].ok
    assert meas['rotate'].short == pytest.approx(0.4897 - 0.45, abs=1e-4)
    assert not cs.passes(meas)


def test_front_gap_only_counts_obstacles_in_body_width(tmp_path):
    # 몸 폭(반폭 0.2685) 바깥 옆쪽 앞 기둥은 앞 여유에 안 들어가고, 몸 여유·회전 공간에는 들어간다
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(0.35, 0.10, 0.45, 0.60)])
    meas = cs.measure_pose((0.0, 0.0, UP), [m])   # 북쪽을 보면 로봇 오른쪽 = +x
    assert math.isinf(meas['front'].value)
    assert meas['body'].value == pytest.approx(0.35 - 0.2685)
    assert meas['rotate'].value == pytest.approx(math.hypot(0.35, 0.10))


def test_front_follows_heading(tmp_path):
    # 같은 벽(서쪽 x -0.6)이라도 바라보는 쪽일 때만 앞 여유다
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(-0.7, -1, -0.6, 1)])
    assert cs.measure_pose((0.0, 0.0, math.pi), [m])['front'].value == pytest.approx(0.6 - 0.2825)
    assert math.isinf(cs.measure_pose((0.0, 0.0, 0.0), [m])['front'].value)


def test_body_overlap_is_zero(tmp_path):
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(0.1, 0.1, 0.2, 0.2)])
    meas = cs.measure_pose((0.0, 0.0, 0.0), [m])
    assert meas['body'].value == 0.0 and not cs.passes(meas)
    assert meas['rotate'].value == pytest.approx(math.hypot(0.1, 0.1))   # 중심에서 상자 모서리까지


def test_unknown_cells_are_obstacles(tmp_path):
    # 미관측(205, 외벽 밖)도 장애물로 본다
    m = make_map(tmp_path, 'm', 0.05, 4.0, unknown=[(-2, -2, 2, -0.40)])
    assert cs.measure_pose((0.0, 0.0, UP), [m])['rotate'].value == pytest.approx(0.40)


def test_worse_of_two_maps(tmp_path):
    # 경로 지도는 벽 0.70, LiDAR 단면 지도는 0.60에 다리가 보인다 → 0.60과 그 지도 이름
    gt = make_map(tmp_path, 'gt', 0.05, 4.0, occupied=[(-2, 0.70, 2, 0.80)])
    loc = make_map(tmp_path, 'loc', 0.025, 4.0, occupied=[(-0.1, 0.60, 0.1, 0.65)])
    meas = cs.measure_pose((0.0, 0.0, UP), [gt, loc])
    assert meas['rotate'].value == pytest.approx(0.60)
    assert meas['rotate'].map_name == 'loc' and meas['rotate'].map_res == 0.025


def test_diagonal_heading_uses_rotated_body(tmp_path):
    # 45° 자세: 몸 모서리가 벽 쪽으로 가장 많이 나온다. 몸 사각형과 x = 0.5 벽 사이 = 0.5 - 모서리 x
    m = make_map(tmp_path, 'm', 0.025, 4.0, occupied=[(0.5, -2, 0.6, 2)])
    yaw = math.pi / 4
    corner_x = max(abs(0.2825 * math.cos(yaw)) + abs(0.2685 * math.sin(yaw)), 0)
    assert cs.measure_pose((0.0, 0.0, yaw), [m])['body'].value == pytest.approx(0.5 - corner_x, abs=1e-6)


def test_suggest_backs_off_away_from_what_it_faces(tmp_path):
    # 남쪽(-y)을 보고 서 있는데 벽이 0.45: 북쪽(+y)으로 4 cm 물러나면 회전 공간이 생긴다. 방향은 그대로
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(-2, -0.55, 2, -0.45)])
    pose, back, side, meas = cs.suggest_move((0.0, 0.0, DOWN), [m])
    assert back == pytest.approx(0.04) and side == 0.0
    assert pose[0] == pytest.approx(0.0, abs=1e-9) and pose[1] == pytest.approx(0.04) and pose[2] == DOWN
    assert cs.passes(meas)


def test_suggest_moves_sideways_when_backing_off_cannot_help(tmp_path):
    # 동쪽 옆 기둥 때문에 못 돈다: 뒤로 물러나도 기둥과 거리는 거의 그대로라 옆(서쪽)으로 비킨다
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(0.45, -1.0, 0.55, 1.0)])
    r = cs.suggest_move((0.0, 0.0, UP), [m], max_back=0.1)
    assert r is not None
    pose, back, side, meas = r
    assert side > 0 and pose[0] < 0       # 북쪽을 볼 때 왼쪽(+) = 서쪽(-x)
    assert cs.passes(meas)


def test_table_lists_failures_with_shortfall(tmp_path):
    m = make_map(tmp_path, 'm', 0.05, 4.0, occupied=[(-2, 0.45, 2, 0.55)])
    pose = (0.0, 0.0, UP)
    table = cs.format_table([('x1', pose, cs.measure_pose(pose, [m]))])
    assert '**실패**' in table and 'a 4.0' in table


STATIONS = TOOLS.parents[1] / 'config' / 'stations_restaurant.yaml'


@pytest.mark.skipif(not all(Path(p).exists() for p in cs.DEFAULT_MAPS), reason='amr_mapping 지도가 없는 체크아웃')
def test_restaurant_stations_all_pass():
    # 식당 자리 전부(매장·테이블·부스·2인석·퇴식구·충전·대기)가 세 검사를 통과한다 (12/2 기준값, 두 지도 중 나쁜 값).
    # 자리나 지도를 바꾸면 `python3 tools/check_stations.py --suggest`로 표와 옮길 자리를 본다
    maps = [cs.GridMap.load(p) for p in cs.DEFAULT_MAPS]
    stations = cs.load_stations(str(STATIONS))
    assert len(stations) >= 39
    failed = {n: {k: round(v.short, 3) for k, v in m.items() if not v.ok}
              for n, p in stations.items() for m in [cs.measure_pose(p, maps)] if not cs.passes(m)}
    assert failed == {}
