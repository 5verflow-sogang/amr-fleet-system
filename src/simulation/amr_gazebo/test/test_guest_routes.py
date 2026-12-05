"""guest_routes 단위 테스트: 작은 격자 지도에서 경로·자리 옮기기·비킬 방향."""

import math
from pathlib import Path

import pytest
import yaml

from amr_gazebo.guest_routes import GridMap, _read_pgm, build_obstacles


def _grid(rows):
    # rows: 위쪽(y 큰 쪽)부터 문자열, '#' 점유. 칸 0.1 m, 원점 (0, 0)
    occ = [[ch == '#' for ch in row] for row in reversed(rows)]
    return GridMap(occ, 0.1, (0.0, 0.0))


ROOM = [
    '####################',
    '#..................#',
    '#..................#',
    '#..................#',
    '#........#.........#',
    '#........#.........#',
    '#........#.........#',
    '#........#.........#',
    '#........#.........#',
    '#..................#',
    '#..................#',
    '#..................#',
    '####################',
]


def test_plan_goes_around_wall_and_keeps_clearance():
    g = _grid(ROOM)
    a, b = g.snap((0.45, 0.65), 0.2), g.snap((1.55, 0.65), 0.2)
    path = g.plan(a, b, 0.2)
    assert path[-1] == b
    pts = [a] + path
    assert all(g.segment_clear(p, q, 0.2) for p, q in zip(pts, pts[1:]))
    assert sum(math.dist(p, q) for p, q in zip(pts, pts[1:])) > math.dist(a, b) + 0.1   # 벽을 돌아간다


def test_snap_moves_point_off_obstacle():
    g = _grid(ROOM)
    p = g.snap((0.95, 0.65), 0.2)
    assert g.clear_at(p) >= 0.2 and math.dist(p, (0.95, 0.65)) < 0.5


def test_no_path_raises():
    g = _grid(['#######', '#..#..#', '#######'])
    with pytest.raises(ValueError):
        g.plan((0.15, 0.15), (0.45, 0.15), 0.05)


def test_evade_dirs_skip_walls():
    g = _grid(ROOM)
    dirs = g.evade_dirs((0.25, 0.25), step_m=0.3, clearance=0.05)
    assert [1, 0] in dirs and [0, 1] in dirs and [-1, 0] not in dirs and [0, -1] not in dirs


def test_build_rejects_broken_loop_and_unknown_place():
    g = _grid(ROOM)
    spec = {'places': {'a': [0.5, 0.5], 'b': [1.5, 0.5]},
            'guests': [{'id': 'x', 'start': 'a', 'steps': [{'go': 'b', 'wait_s': [1, 2]}], 'loop_from': 0}]}
    with pytest.raises(ValueError):
        build_obstacles(spec, g)                       # 마지막 b와 start a가 달라 되풀이가 끊긴다
    spec['guests'][0]['steps'].append({'go': 'c', 'wait_s': [1, 2]})
    with pytest.raises(ValueError):
        build_obstacles(spec, g)


def test_build_makes_a_looping_routine():
    g = _grid(['#' * 40] + ['#' + '.' * 38 + '#'] * 28 + ['#' * 40])      # 4 x 3 m 빈 방
    spec = {'places': {'a': [0.75, 0.75], 'b': [3.05, 2.05]},
            'defaults': {'speed_range_mps': [0.5, 0.8]},
            'guests': [{'id': 'x', 'start': 'a', 'loop_from': 1,
                        'steps': [{'go': 'a', 'wait_s': [1, 2]}, {'go': 'b', 'wait_s': [1, 2]},
                                  {'go': 'a', 'wait_s': [3, 4]}]}]}
    (ob,) = build_obstacles(spec, g)
    assert ob['pattern'] == 'routine' and ob['loop_from'] == 1 and ob['speed_range_mps'] == [0.5, 0.8]
    assert [st['name'] for st in ob['steps']] == ['a', 'b', 'a']
    assert ob['steps'][0]['path'] == [[0.75, 0.75]] and ob['steps'][1]['path'][-1] == [3.05, 2.05]


def test_build_seat_place_sits_on_chair_and_leaves_via_approach():
    # 자리에 seat가 있으면: at(여유 칸으로 옮긴 다가갈 점)까지 걸어 seat(의자 위, 칠한 칸이어도 그대로)에 앉는다.
    # 앉은 단계는 seated, 비킬 방향 없음. 떠날 때는 다가갈 점을 먼저 지난다 (12/3 v3 단계 0: 시뮬 손님이 의자선 밖 통로에 앉아 있었다)
    g = _grid(['#' * 40] + ['#' + '.' * 38 + '#'] * 28 + ['#' * 40])
    spec = {'places': {'a': [0.75, 0.75], 'chair': {'at': [3.05, 2.05], 'seat': [3.6, 2.05]}},
            'guests': [{'id': 'x', 'start': 'a', 'loop_from': 0,
                        'steps': [{'go': 'chair', 'wait_s': [1, 2]}, {'go': 'a', 'wait_s': [1, 2]}]}]}
    (ob,) = build_obstacles(spec, g)
    sit, back = ob['steps']
    assert sit['path'][-2] == [3.05, 2.05] and sit['path'][-1] == [3.6, 2.05]
    assert sit['seated'] is True and sit['evade_dirs'] == []
    assert back['path'][0] == [3.05, 2.05] and back['path'][-1] == [0.75, 0.75]
    assert 'seated' not in back


def test_build_starts_on_seat():
    g = _grid(['#' * 40] + ['#' + '.' * 38 + '#'] * 28 + ['#' * 40])
    spec = {'places': {'a': [0.75, 0.75], 'chair': {'at': [3.05, 2.05], 'seat': [3.6, 2.05]}},
            'guests': [{'id': 'x', 'start': 'chair', 'loop_from': 0,
                        'steps': [{'go': 'a', 'wait_s': [1, 2]}, {'go': 'chair', 'wait_s': [1, 2]}]}]}
    (ob,) = build_obstacles(spec, g)
    assert (ob['spawn']['x'], ob['spawn']['y']) == (3.6, 2.05)
    assert ob['steps'][0]['path'][0] == [3.05, 2.05]


def test_build_seat_start_faces_the_table():
    # 의자에서 시작하는 손님은 다가갈 점 → 의자 방향(식탁 쪽)을 보고 놓인다. 늘 yaw 0이던 때 동쪽 의자(식탁이 서쪽)
    # 손님이 식탁을 등지고 앉았다 (12/5 연우). 의자에서 시작하지 않으면 그대로 0
    g = _grid(['#' * 40] + ['#' + '.' * 38 + '#'] * 28 + ['#' * 40])
    spec = {'places': {'a': [0.75, 0.75], 'east': {'at': [3.6, 2.05], 'seat': [3.05, 2.05]},
                       'north': {'at': [2.0, 2.4], 'seat': [2.0, 1.9]}},
            'guests': [{'id': g_id, 'start': start, 'loop_from': 0,
                        'steps': [{'go': start, 'wait_s': [1, 2]}]}
                       for g_id, start in (('e', 'east'), ('n', 'north'), ('w', 'a'))]}
    e, n, w = build_obstacles(spec, g)
    assert e['spawn']['yaw'] == pytest.approx(math.pi, abs=1e-3)
    assert n['spawn']['yaw'] == pytest.approx(-math.pi / 2, abs=1e-3)
    assert w['spawn']['yaw'] == 0.0


def _repo_file(rel):
    for up in Path(__file__).resolve().parents:
        if (up / rel).exists():
            return up / rel
    return None


def _world_tables(sdf):
    # 월드의 식탁 = 위판 충돌(collision "top") 상자가 있는 모델: 이름 → (x, y, yaw, 가로, 세로)
    import re
    out = {}
    for m in re.finditer(r'<model name="([^"]+)"><static>true</static><pose>([^<]+)</pose>(.*?)</model>',
                         sdf.read_text(encoding='utf-8')):
        top = re.search(r'<collision name="top"><pose>[^<]+</pose><geometry><box><size>([^<]+)</size>', m.group(3))
        if top:
            x, y, _, _, _, yaw = (float(v) for v in m.group(2).split())
            sx, sy, _ = (float(v) for v in top.group(1).split())
            out[m.group(1)] = (x, y, yaw, sx, sy)
    return out


@pytest.mark.parametrize('name', ['', '_peak', '_demo', '_demo3', '_demo3_mix'])
def test_generated_seated_guests_face_their_table(name):
    # 만든 손님 파일 모두: 앉는 단계마다 앉은 몸 방향(처음부터 앉아 있으면 스폰 yaw, 걸어 와 앉으면 마지막 걸음 방향,
    # 둘 다 seated_still이 쓰는 가까운 90° 축으로도)의 시선이 의자에서 1 m 안에 자기 식탁(가장 가까운 식탁) 위판을 지나고,
    # 식탁 가운데 방향에서 40° 안이다. 사람은 4인석 모서리 의자에서 식탁 가운데가 아니라 앞 가장자리를 본다 (12/5 총괄 기준)
    world = _repo_file('src/simulation/amr_gazebo/worlds/restaurant.sdf')
    cfg = _repo_file(f'src/simulation/amr_gazebo/config/dynamic_obstacles_restaurant_routine{name}.yaml')
    if world is None or cfg is None:
        pytest.skip('원본 트리가 아니다')
    tables = _world_tables(world)
    assert len(tables) >= 15

    def over_table(t, p):
        x, y, yaw, sx, sy = t
        dx, dy = p[0] - x, p[1] - y
        lx, ly = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
        return abs(lx) <= sx / 2 and abs(ly) <= sy / 2

    with open(cfg, encoding='utf-8') as f:
        obstacles = yaml.safe_load(f)['obstacles']
    checked, bad = 0, []
    for ob in obstacles:
        for i, st in enumerate(ob['steps']):
            if not st.get('seated'):
                continue
            sx, sy = st['path'][-1]
            if len(st['path']) >= 2:
                ax, ay = st['path'][-2]
                yaw = math.atan2(sy - ay, sx - ax)
            else:
                assert (ob['spawn']['x'], ob['spawn']['y']) == (sx, sy), ob['id']
                yaw = ob['spawn']['yaw']
            own = min(tables.values(), key=lambda t: math.dist((t[0], t[1]), (sx, sy)))
            to_center = math.atan2(own[1] - sy, own[0] - sx)
            for h in (yaw, round(yaw / (math.pi / 2)) * (math.pi / 2)):
                hits = any(over_table(own, (sx + d * math.cos(h), sy + d * math.sin(h)))
                           for d in [k * 0.02 for k in range(51)])
                off = abs(math.degrees(math.atan2(math.sin(to_center - h), math.cos(to_center - h))))
                if not hits or off > 40.0:
                    bad.append((ob['id'], i, round(h, 2), round(off)))
            checked += 1
    assert checked > 0 and bad == []

def test_read_pgm_with_comment():
    raw = b'P5\n# c\n2 1\n255\n' + bytes([0, 254])
    assert _read_pgm(raw) == (2, 1, 255, bytes([0, 254]))


def test_guest_overrides_change_look_and_speed_only(tmp_path):
    from amr_gazebo.guest_routes import load_spec
    (tmp_path / 'base.yaml').write_text(
        'places: {a: [0.5, 0.5], b: [1.5, 0.5]}\n'
        'guests:\n  - {id: g1, start: a, steps: [{go: b, wait_s: [1, 2]}, {go: a, wait_s: [1, 2]}], loop_from: 0}\n',
        encoding='utf-8')
    (tmp_path / 'mix.yaml').write_text(
        'include: [base.yaml]\nguest_overrides: {g1: {look: ef0, speed_range_mps: [0.3, 0.45]}}\n', encoding='utf-8')
    g = load_spec(tmp_path / 'mix.yaml')['guests'][0]
    assert g['look'] == 'ef0' and g['speed_range_mps'] == [0.3, 0.45] and g['steps'][0]['go'] == 'b'
    assert 'look' not in load_spec(tmp_path / 'base.yaml')['guests'][0]
    for bad in ('{nobody: {look: m0}}', '{g1: {steps: []}}'):
        (tmp_path / 'bad.yaml').write_text(f'include: [base.yaml]\nguest_overrides: {bad}\n', encoding='utf-8')
        with pytest.raises(ValueError):
            load_spec(tmp_path / 'bad.yaml')


def test_demo3_mix_kids_never_sit_on_the_robot_side():
    """아이는 받는 사람으로 뽑히면 안 된다 (손이 쟁반 1.06 m에 안 닿는다): 같은 테이블 어른보다 로봇 정차 자리에서 멀어야 한다."""
    import os
    import yaml
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    obs = yaml.safe_load(open(os.path.join(here, 'config', 'dynamic_obstacles_restaurant_routine_demo3_mix.yaml'),
                              encoding='utf-8'))['obstacles']
    rel = os.path.join('src', 'fleet', 'amr_fleet_manager', 'config', 'stations_restaurant.yaml')
    up = here
    while not os.path.isfile(os.path.join(up, rel)) and os.path.dirname(up) != up:
        up = os.path.dirname(up)          # 저장소 루트를 위로 찾는다 (설치본에서 돌아도)
    if not os.path.isfile(os.path.join(up, rel)):
        pytest.skip('정차 자리 파일(저장소)이 없다')
    st = yaml.safe_load(open(os.path.join(up, rel), encoding='utf-8'))
    stations = {k: v for k, v in (st.get('stations') or st).items() if isinstance(v, list) and len(v) == 3}
    kids = [o for o in obs if str(o.get('look', '')).startswith('k')]
    assert kids
    for kid in kids:
        kx, ky = kid['spawn']['x'], kid['spawn']['y']
        sx, sy, _ = min(stations.values(), key=lambda s: math.hypot(s[0] - kx, s[1] - ky))
        d_kid = math.hypot(sx - kx, sy - ky)
        adults = [o for o in obs if not str(o.get('look', '')).startswith('k')
                  and math.hypot(o['spawn']['x'] - kx, o['spawn']['y'] - ky) < 1.5]
        assert adults, kid['id']
        assert all(math.hypot(sx - o['spawn']['x'], sy - o['spawn']['y']) < d_kid - 0.3 for o in adults), kid['id']
