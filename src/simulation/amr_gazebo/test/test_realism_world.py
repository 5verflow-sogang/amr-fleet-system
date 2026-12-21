"""시연 월드 사람·물건 층 (amr_gazebo.realism_world, world.launch.py realism:=...). 기본 off = 원래 월드 그대로,
붙인 것은 모두 충돌체가 없다 (로봇·손님 물리에 안 닿음)"""
import math
import os
import re
import xml.etree.ElementTree as ET

import pytest

from amr_gazebo import handoff_story
from amr_gazebo import realism_world as rw

HERE = os.path.dirname(__file__)
WORLD = os.path.join(HERE, '..', 'worlds', 'restaurant.sdf')
STATIONS_FILE = os.path.join(HERE, '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config', 'stations_restaurant.yaml')
ROBOTS = ['amr_01', 'amr_02', 'amr_03', 'amr_04', 'amr_05']


@pytest.fixture(scope='module')
def src():
    return open(WORLD, encoding='utf-8').read()


@pytest.fixture(scope='module')
def stations():
    return handoff_story.load_stations(STATIONS_FILE)


def added(out, src, tag):
    before = {m.get('name') for m in ET.fromstring(src).iter(tag)}
    return [m for m in ET.fromstring(out).iter(tag) if m.get('name') not in before]


def test_off_keeps_world(src, tmp_path):
    assert rw.parse('off') == {} and rw.parse('') == {}
    assert rw.build(src, {}, ROBOTS) == src
    assert rw.write(WORLD, 'off', ROBOTS, str(tmp_path)) == WORLD


def test_parse_rejects_unknown():
    with pytest.raises(ValueError):
        rw.parse('handoff,sparkle')
    with pytest.raises(ValueError):
        rw.parse('follow')
    assert rw.parse('handoff,staff,kiosk') == {'handoff': True, 'staff': True, 'kiosk': True}


def test_all_items_visual_only(src, stations):
    out = rw.build(src, rw.parse('handoff,staff,kiosk,follow=amr_02'), ROBOTS, stations)
    root = ET.fromstring(out)                                   # 올바른 XML
    models = added(out, src, 'model')
    names = {m.get('name') for m in models}
    for r in ROBOTS:
        assert {f'food_{r}', f'dirty_{r}', f'food_left_{r}', f'dirty_left_{r}'} <= names
    assert sum(n.startswith('kiosk_t') for n in names) == 15
    # 식탁 접시: 식탁마다 3자리 (손님이 받은 음식이 일행이 떠날 때까지 남는다, 12/5 총괄 5)
    tables = sorted(n for n in stations if rw.TABLE_RE.match(n))
    assert {f'plate_{t}_{k}' for t in tables for k in range(3)} <= names
    assert sum(n.startswith('plate_') for n in names) == 3 * len(tables)
    assert {f'staff_stall_{i}' for i in range(1, 7)} | {'staff_return'} <= names
    assert all(m.find('.//collision') is None for m in models)  # 몸·그릇·키오스크 모두 충돌체 없음
    actors = {a.get('name') for a in added(out, src, 'actor')}
    assert actors == {f'staff_stall_{i}_look' for i in range(1, 7)} | {'staff_return_look'}
    plugin = [p for p in root.iter('plugin') if p.get('name') == 'amr_gazebo::FleetHandoff']
    assert len(plugin) == 1
    p = plugin[0]
    assert [r.text for r in p.iter('robot')] == ROBOTS
    assert [t.text for t in p.iter('table')] == tables
    assert len(list(p.iter('station'))) == len(stations)
    paths = {t.text.split()[0]: t.text.split() for t in p.iter('staff_path')}
    assert set(paths) == {f'stall_{i}' for i in range(1, 7)} | {'return_1', 'return_2'}
    assert len(paths['stall_3']) == 14 and paths['stall_3'][2] == '1'   # 기본 (가): 제자리 → 주방(집음) → 칸 → 카운터 앞 → 로봇 옆
    assert paths['return_1'][1] == 'staff_return' and paths['return_1'][2] == '1' and len(paths['return_1']) == 10
    tops = {round(float(s.text.split()[5]), 3) for s in p.iter('surface')}
    assert {0.727, 0.9, 0.935} <= tops                          # 식탁·카운터·퇴식 선반


def test_staff_and_kiosk_positions(src, stations):
    staff = {n: (x, y, yaw) for n, x, y, yaw in rw.staff_poses(src)}
    x, y, yaw = staff['staff_stall_1']                          # 카운터 (-4.5, 5.0) 뒤 = 주방 쪽(+y), 카운터를 봄(-y)
    assert abs(x + 4.5) < 0.05 and abs(y - (5.0 + 0.37 + rw.STAFF_BACK_M)) < 0.05 and abs(yaw + 1.5708) < 0.05
    x, y, yaw = staff['staff_return']                           # 선반 둘 가운데 홀 쪽 (장면표 W7 y 약 -6.9), 홀을 봄
    assert abs(x) < 0.05 and abs(y + 6.9) < 0.02 and abs(yaw - 1.5708) < 0.05
    for rx in (-1.15, 1.15):                                    # 퇴식 정차 자리에서 직원 몸까지 0.8 m 넘게 (돌 때 몸 모서리 0.39 m)
        assert ((rx - x) ** 2 + (-6.6 - y) ** 2) ** 0.5 > 0.8
    kiosks = {n: (x, y, z, yaw) for n, x, y, z, yaw in rw.kiosk_poses(src, stations)}
    x, y, z, yaw = kiosks['kiosk_t01']                          # t01 (-8.8, 1.7) 남쪽 끝, 상판 위, 화면은 북쪽(테이블 가운데)
    assert abs(x + 8.8) < 1e-6 and abs(y - (1.7 - rw.KIOSK_END_M)) < 1e-6 and abs(z - 0.727) < 1e-6 and abs(yaw - 1.5708) < 1e-3


def _rect(cx, cy, yaw, hx, hy):
    """yaw가 90°의 배수인 직사각형 → (xmin, xmax, ymin, ymax)"""
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    ex, ey = hx * c + hy * s, hx * s + hy * c
    return cx - ex, cx + ex, cy - ey, cy + ey


def _gap(a, b):
    """두 축 정렬 직사각형 사이 거리 (겹치면 음수)"""
    return max(b[0] - a[1], a[0] - b[1], b[2] - a[3], a[2] - b[3])


def test_kiosk_clear_of_seat_trays(src, stations):
    """태블릿 받침·화면이 손님 자리 앞 쟁반(handoff.hpp seat_spot: 의자 앞 가장자리 kMargin 0.15 안, 쟁반 방향 = 식탁을 보는 손님)과 겹치지 않는다 (12/5 총괄)"""
    ms = {n: (x, y, yaw) for n, x, y, _, yaw, _ in rw._models(src)}
    kiosks = rw.kiosk_poses(src, stations)
    assert len(kiosks) == 15
    for name, kx, ky, _, kyaw in kiosks:
        t = name[len('kiosk_'):]
        cx, cy, _ = ms[t]
        base = _rect(kx, ky, kyaw, 0.06, 0.05)                   # KIOSK base 0.12 × 0.10
        bezel = _rect(kx, ky, kyaw, 0.03, 0.12)                  # bezel 0.24 폭, 0.17 높이를 0.35 rad 눕힘 → 앞뒤 ±0.03
        assert cy - 0.6 <= base[2] and base[3] <= cy + 0.6      # 상판(0.75 × 1.2) 안
        chairs = [(x, y, yaw) for n, (x, y, yaw) in ms.items() if n.startswith(f'{t}_chair_')]
        assert len(chairs) == 4
        for x, y, yaw in chairs:
            tx = min(max(x, cx - 0.375 + 0.15), cx + 0.375 - 0.15)
            ty = min(max(y, cy - 0.6 + 0.15), cy + 0.6 - 0.15)
            tray = _rect(tx, ty, yaw, 0.21, 0.16)                # _TRAY 0.42 × 0.32
            assert _gap(base, tray) >= 0.005 and _gap(bezel, tray) >= 0.005, (t, x, y)


def test_staff_paths(src, stations):
    staff = rw.staff_poses(src)
    # 기본 (12/5 연우 (가)): 카운터 +x 끝 칸(x 2.345, 겉모양만 열림)으로 나와 로봇 옆(2.22, 4.3)에서. 손님 통로(3.45) 위.
    # 옛 길(x 3.0 = 매장 칸막이·앞 기둥 가운데)은 벽을 뚫고 지나갔다 (12/5 총괄)
    paths = rw.staff_paths(src, stations, staff)
    name, pick, _, pts = paths['stall_3']
    # 12/5 총괄 3: 주방 윗면 앞(1.5, 6.95)에서 음식을 집어 들고(pick 1) 나온다 — 주방 앞면 7.26 − 몸 0.25 − 0.06
    assert name == 'staff_stall_3' and pick == 1 and len(pts) == 5
    assert abs(pts[1][0] - 1.5) < 1e-6 and abs(pts[1][1] - 6.95) < 1e-6
    assert abs(pts[2][0] - 2.345) < 0.01 and abs(pts[3][0] - 2.345) < 0.01 and abs(pts[3][1] - 4.454) < 0.01
    assert abs(pts[4][0] - 2.22) < 1e-6 and abs(pts[4][1] - 4.3) < 1e-6
    gaps = [paths[f'stall_{i}'][3][2][0] for i in range(1, 7)]
    assert len(set(gaps)) == 6 and all(g < 11.8 for g in gaps)  # 동쪽 벽 12.0 안
    # 나오는 길(제자리 → 칸 → 카운터 앞)이 매장 칸막이·앞 기둥(벽)에 몸(0.25)이 안 닿는다
    walls = [(float(m.group(1)), float(m.group(2)) / 2) for m in re.finditer(
        r'name="(?:front|divider)_[^"]*_collision"><pose>(-?[\d.]+) [^<]*</pose><geometry><box><size>([\d.]+) ', src)]
    assert len(walls) >= 12
    for i in range(1, 7):
        _, _, _, p = paths[f'stall_{i}']
        assert min(abs(x - w) - half for x, _ in p[1:4] for w, half in walls) >= 0.25 - 1e-6
    assert all(p[3][-1][1] - 0.25 > 3.45 for p in paths.values() if p[0].startswith('staff_stall'))
    # 로봇 옆에 선 몸(반지름 0.25)이 카운터 앞면(4.63)에 안 닿는다
    assert all(p[3][-1][1] + 0.25 < 4.63 for p in paths.values() if p[0].startswith('staff_stall'))
    # (나) staffreach: 카운터 뒤 제자리에서만
    reach = rw.staff_paths(src, stations, staff, out=False)
    assert reach['stall_3'][1] == 0 and len(reach['stall_3'][3]) == 1
    # 퇴식구: 제자리 → 로봇 옆(정차 자리 x에서 0.45 m) → 선반 옆
    name, pick, _, pts = paths['return_1']
    assert name == 'staff_return' and pick == 1
    assert abs(pts[1][0] + 0.45) < 1e-6 and abs(pts[1][1] + 6.75) < 1e-6
    assert abs(pts[2][0] + 0.45) < 1e-6 and abs(pts[2][1] + 7.1) < 1e-6
    # 12/5 총괄 ②: 선반 옆에 선 몸(반지름 0.2)이 선반 사이 카운터(dish_return_counter) 충돌 상자 안으로 빠지지 않는다
    boxes = _return_counter_boxes(src)
    assert boxes and all(_clear_of(boxes, x, y, 0.2) for p in paths.values() if p[0] == 'staff_return' for x, y in p[3])
    assert abs(paths['return_2'][3][1][0] - 0.45) < 1e-6


def _return_counter_boxes(src):
    m = re.search(r'<model name="dish_return_counter">(.*?)</model>', src, re.S)
    out = []
    for c in re.finditer(r'<collision name="[^"]*"><pose>([^<]+)</pose><geometry><box><size>([^<]+)</size>', m.group(1)):
        (x, y, *_), (sx, sy, *_) = map(float, c.group(1).split()), map(float, c.group(2).split())
        out.append((x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return out


def _clear_of(boxes, x, y, r):
    return all(x < x0 - r or x > x1 + r or y < y0 - r or y > y1 + r for x0, x1, y0, y1 in boxes)


def test_pass_counters_keep_collision(src):
    # 카운터 +x 끝 칸은 겉모양만 비운다(문 없음): 충돌체(0.74 x 2.29)는 그대로, mesh는 긴 쪽으로 줄이고 -x 쪽으로 붙인다
    out = rw.pass_counters(src)
    for i in range(1, 7):
        m = re.search(rf'<model name="stall_{i}_counter">(.*?)</model>', out, re.S).group(1)
        assert '<box><size>0.74 2.29 0.9</size></box>' in m and m.count('<collision') == 1 and m.count('<visual') == 1
        assert '<scale>1 0.7380 1</scale>' in m and '<pose>0 -0.300 0 0 0 0</pose>' in m
    assert out.count('<scale>1 0.7380 1</scale>') == 6
    # 걸어 나오는 staff만 비우고, 손 뻗는 staffreach·끔은 카운터를 그대로 둔다
    assert '0.7380' in rw.build(src, rw.parse('staff'), [])
    assert '0.7380' not in rw.build(src, rw.parse('staffreach'), []) and rw.build(src, {}, []) == src


def test_walkout_staff_keeps_off_other_robot_stops(src, stations):
    # 12/5 총괄 4: 나온 직원 길(선분)이 다른 로봇 정차 자리에서 0.85 m 넘게 (로봇 몸 모서리 0.39 + 직원 몸 0.25 + 여유 0.2)
    # — 가장 가까운 곳은 stall_4 직원 길과 대기 자리 wait_1 (6.9, 5.2) 1.56 m (12/5 카운터 끝 칸 길, 옛 틈 길은 0.9 m)
    from amr_gazebo.guest_routes import _seg_point_dist
    paths = rw.staff_paths(src, stations, rw.staff_poses(src))
    for st, (_, _, _, pts) in paths.items():
        if not st.startswith('stall_'):
            continue
        for other, (ox, oy, _) in stations.items():
            if other != st:
                d = min(_seg_point_dist(a, b, (ox, oy)) for a, b in zip(pts, pts[1:]))
                assert d > 0.85, (st, other, round(d, 2))


def test_staffreach_keeps_stall_staff_behind_counter(src, stations):
    world = rw.build(src, rw.parse('handoff,staffreach'), ROBOTS, stations)
    paths = {l.split('>')[1].split()[0]: l.split('>')[1].split('<')[0].split()
             for l in world.splitlines() if '<staff_path>' in l}
    assert len(paths['stall_3']) == 6 and len(paths['return_1']) == 10       # 매장만 점 하나, 퇴식구는 그대로
    assert rw.parse('staffout') == {'staffout': True}                        # 옛 이름도 받는다 (= staff)


def test_handoff_needs_stations(src):
    with pytest.raises(ValueError):
        rw.build(src, rw.parse('handoff'), ROBOTS)
    out = rw.build(src, rw.parse('staff'), ROBOTS)              # 직원만: 플러그인 없음 (손 뻗기 없이 서 있기만)
    assert 'FleetHandoff' not in out and 'staff_stall_1_look' in out


def test_write_uses_stations_file(tmp_path):
    out = rw.write(WORLD, 'handoff,kiosk', ROBOTS, str(tmp_path), STATIONS_FILE)
    assert out != WORLD and 'kiosk_t15' in open(out, encoding='utf-8').read()


def test_staff_idle_option(src, stations):
    # 12/5 총괄 1 (시안): 퇴식구 직원 한가할 때 동작은 staffidle=tidy|look로만 켠다 (기본 끔)
    assert rw.parse('handoff,staff,staffidle=tidy')['staffidle'] == 'tidy'
    with pytest.raises(ValueError):
        rw.parse('staffidle=dance')
    off = rw.build(src, rw.parse('handoff,staff'), ROBOTS, stations)
    assert '<staff_idle>' not in off
    on = rw.build(src, rw.parse('handoff,staff,staffidle=look'), ROBOTS, stations)
    line = [l for l in on.splitlines() if '<staff_idle>' in l][0].split('>')[1].split('<')[0].split()
    assert line[:2] == ['staff_return', 'look'] and len(line) == 2 + 3 * 2          # 선반 둘 옆 자리
    spots = sorted((float(line[i]), float(line[i + 1]), float(line[i + 2])) for i in (2, 5))
    assert abs(spots[0][0] + 0.45) < 1e-6 and abs(spots[1][0] - 0.45) < 1e-6
    # 카운터 앞(y -7.1)에 서서 선반 앞면 안쪽 칸을 본다: 손(몸 앞 0.43 m)이 선반 위 상자 근처, 몸은 카운터 밖 (12/5 총괄 ②)
    boxes = _return_counter_boxes(src)
    for x, y, a in spots:
        assert abs(y + 7.1) < 1e-6 and _clear_of(boxes, x, y, 0.2)
        hx, hy = x + 0.43 * math.cos(a), y + 0.43 * math.sin(a)
        assert abs(abs(hx) - 1.15) < 0.4 + 0.05 and -7.94 - 0.05 < hy < -7.26 + 0.1


def test_carry_option(src, stations):
    # 12/5 연우 A안: carry를 켤 때만 들기 신호·쟁반 자리를 넣는다 (기본 끔)
    off = rw.build(src, rw.parse('handoff,staff'), ROBOTS, stations)
    assert '<carry_signal>' not in off and '<carry_hold>' not in off
    on = rw.build(src, rw.parse('handoff,staff,carry'), ROBOTS, stations)
    assert '<carry_signal>true</carry_signal>' in on
    hold = [float(v) for v in re.search(r'<carry_hold>([^<]+)</carry_hold>', on).group(1).split()]
    assert hold[:2] == [0.24, 0.988] and abs(hold[3] - math.pi / 2) < 1e-3


def test_carry_staff_actor_gets_carry_clips(src, stations, monkeypatch):
    # 12/5 guest-mix 요청 ②: carry를 켜면 직원 actor도 들기 클립을 갖는다 (actor_element(..., carry=True), guest-mix 갈래 인자)
    seen = []

    def fake(oid, variant=None, carry=False):
        seen.append((oid, carry))
        return f'<actor name="{oid}_look"/>'
    monkeypatch.setattr(rw, 'actor_element', fake)
    rw.build(src, rw.parse('handoff,staff,carry'), ROBOTS, stations)
    assert seen and all(c for _, c in seen)
    seen.clear()
    rw.build(src, rw.parse('handoff,staff'), ROBOTS, stations)
    assert seen and not any(c for _, c in seen)
    monkeypatch.setattr(rw, 'actor_element', lambda oid, variant=None: f'<actor name="{oid}_look"/>')   # 인자 없는 갈래
    assert '<actor name="staff_return_look"/>' in rw.build(src, rw.parse('handoff,staff,carry'), ROBOTS, stations)


def test_log_line_names_items_for_gate():
    # 12/5 시연 검토: 판 관문 story_gate.py가 'realism: ' 줄에서 handoff·staff·kiosk를 센다 (world.launch LogInfo)
    line = rw.log_lines(rw.parse('handoff,staff,kiosk,carry,staffidle=look'), '/tmp/amr_realism/restaurant.sdf')[0]
    assert line == 'realism: carry,handoff,kiosk,staff,staffidle → /tmp/amr_realism/restaurant.sdf'
    assert rw.log_lines(rw.parse('off'), 'restaurant.sdf') == ['realism: off → restaurant.sdf']
    src = open(os.path.join(os.path.dirname(__file__), '..', 'launch', 'world.launch.py'), encoding='utf-8').read()
    assert 'LogInfo(msg=line) for line in realism_world.log_lines(opts, world)' in src
