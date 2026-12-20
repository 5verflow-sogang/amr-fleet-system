"""좌석 띠 속도 (seat_speed.py) - 식과 식당 좌석 사각형 파일."""

import math
import os
import xml.etree.ElementTree as ET

import pytest

from amr_zone_client.seat_speed import SeatSpeed, load_seat_areas, speed_for_room, stop_distance

_PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SEAT_FILE = os.path.join(_PKG, 'config', 'seat_areas_restaurant.yaml')
_WORLD = os.path.join(_PKG, '..', '..', 'simulation', 'amr_gazebo', 'worlds', 'restaurant.sdf')
HALF_W = 0.2685     # 서빙 로봇 반폭 (zone_client_restaurant.yaml)


def _seat_groups_from_world(path):
    """restaurant.sdf에서 좌석 묶음의 바깥 사각형 (world): 식탁 tNN·cNN은 그 의자(tNN_chair_*) 충돌 상자만, 부스 bNN은
    앉는 자리·등받이(seat_*·back_*), 긴 식탁 LNN은 양쪽 벤치(LNN_bench_*)의 앉는 자리·등받이. 식탁 상판 끝은 사람이 앉는
    곳이 아니라 뺀다 (상판은 costmap이 본다)."""
    world = ET.parse(path).getroot().find('world')
    groups = {}
    for model in world.findall('model'):
        name = model.get('name') or ''
        key = name.split('_')[0]
        if not (len(key) == 3 and key[0] in 'tcbL' and key[1:].isdigit()):
            continue
        if key[0] in 'tc' and '_chair_' not in name:
            continue
        if key[0] == 'L' and '_bench_' not in name:
            continue
        mx, my, _, _, _, myaw = (float(v) for v in model.find('pose').text.split())
        c, s = math.cos(myaw), math.sin(myaw)
        for col in model.iter('collision'):
            size = col.find('.//box/size')
            if size is None or (key[0] in 'bL' and not col.get('name', '').startswith(('seat', 'back'))):
                continue
            sx, sy, _ = (float(v) for v in size.text.split())
            pose = col.find('pose')
            px, py = (0.0, 0.0) if pose is None else (float(v) for v in pose.text.split()[:2])
            for dx in (-sx / 2, sx / 2):
                for dy in (-sy / 2, sy / 2):
                    lx, ly = px + dx, py + dy
                    groups.setdefault(key, []).append((mx + c * lx - s * ly, my + s * lx + c * ly))
    return {k: (min(p[0] for p in v), max(p[0] for p in v), min(p[1] for p in v), max(p[1] for p in v))
            for k, v in sorted(groups.items())}


def test_stop_distance_matches_speed_note():
    # 속도_근거_1205.md: 0.8 → 0.61, 0.5 → 0.325, 0.4 → 0.25 m
    for v, d in ((0.8, 0.61), (0.5, 0.325), (0.4, 0.25)):
        assert stop_distance(v, 0.3, 1.0, 0.05) == pytest.approx(d, abs=1e-3)
        assert speed_for_room(d, 0.3, 1.0, 0.05) == pytest.approx(v, abs=1e-6)
    assert speed_for_room(0.04, 0.3, 1.0, 0.05) == 0.0


def test_seat_file_matches_world():
    """config 사각형 = restaurant.sdf 좌석 묶음 충돌 상자 바깥선 (월드가 바뀌면 여기서 잡는다)."""
    if not os.path.exists(_WORLD):
        pytest.skip('restaurant.sdf 없음 (패키지만 설치된 곳)')
    world = _seat_groups_from_world(_WORLD)
    import yaml
    with open(_SEAT_FILE, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    got = {a['id']: tuple(a['area_world']) for a in data['seat_areas']}
    assert set(got) == set(world)
    for key, rect in world.items():
        assert got[key] == pytest.approx(rect, abs=0.01), key


@pytest.fixture
def seats():
    return SeatSpeed(load_seat_areas(_SEAT_FILE), half_width_m=HALF_W)


def test_ns_aisle_between_tables_is_floor(seats):
    # t01 동쪽 의자 등(-8.08)과 t02 서쪽 의자 등(-6.47) 사이 남북 통로 가운데: 틈 0.54, 뻗음 0.3 빼면 0.24 → 바닥 0.4
    assert seats.update((-7.275, 1.7)) == pytest.approx(0.4)


def test_main_corridor_free_cross_aisle_reduced(seats):
    # 카운터 앞 복도(y 3.8)는 제한 없음. 가로 통로 가운데(의자 바깥선 1.22·-0.82 사이, 틈 0.75)는 0.6
    assert seats.update((-7.275, 3.8)) is None
    assert seats.update((-5.75, 0.2)) == pytest.approx(0.6)


def test_long_table_bench_aisle_is_floor(seats):
    # L01·L02 벤치 등 사이 남북 통로(x 7.453~8.453, 폭 1.0 m) 가운데: 틈 0.5 − 반폭 0.27 = 0.23 < 뻗음 0.3 → 바닥 0.4.
    # 벤치 남북 끝 밖 십자 통로(y 0.15, 위아래 벤치 끝 0.664·-0.336에서 약 0.5)도 띠 안
    assert seats.update((7.95, 1.6)) == pytest.approx(0.4)
    assert seats.update((7.95, 0.15)) == pytest.approx(0.4)


def test_table_stop_point_is_floor_not_zero(seats):
    # t02 내려놓는 자리 (-5.75, 2.9): 의자 바깥선에서 0.72 → 틈 0.45 → 바닥 0.4 (0으로 세우지 않는다)
    assert seats.update((-5.75, 2.9)) == pytest.approx(0.4)


def test_speed_rises_smoothly_away_from_seat():
    # 좌석에서 멀어질수록 상한이 줄지 않고 오른다 (경로 앞을 따로 안 보는 이유: 띠가 이어져 있다)
    seat = SeatSpeed([(0.0, 1.0, 0.0, 1.0)], half_width_m=HALF_W)
    caps = [seat.allowed_at((-0.3 - 0.05 * i, 0.5)) for i in range(30)]
    assert all(b >= a for a, b in zip(caps, caps[1:]))
    assert caps[0] == pytest.approx(0.4) and math.isinf(caps[-1])
    # 바닥 0.4에서 0.75까지 오르는 거리 → 필요한 감속이 정지 식 1.0 m/s²보다 작다
    first_free = next(i for i, c in enumerate(caps) if c >= 0.75)
    last_floor = max(i for i, c in enumerate(caps) if c <= 0.4 + 1e-9)
    ramp = 0.05 * (first_free - last_floor)
    assert (0.75 ** 2 - 0.4 ** 2) / (2 * ramp) < 1.0


def test_looks_ahead_along_heading(seats):
    # 카운터 앞 복도에서 세로 통로 쪽(남쪽)을 보고 서 있으면 앞 0.3 m가 좌석 쪽이라 미리 낮춘다. 반대(북쪽)를 보면 그대로
    here = (-7.275, 2.75)
    assert seats.update(here, -math.pi / 2) < seats.update(here, math.pi / 2)
    assert seats.update(here, math.pi / 2) == seats.update(here)


def test_empty_areas_is_off():
    assert SeatSpeed([], half_width_m=HALF_W).update((0.0, 0.0)) is None
    assert load_seat_areas('') == []
