"""config/zones.yaml 읽기 (zones_config.py). amr_fleet_manager.records.load_zones와 같은 파일을 읽는다."""

import math
import tempfile

import pytest

from amr_zone_client.core import ZoneConfig
from amr_zone_client.zones_config import load_zone_configs, transform_zones

ZONES_YAML = """
zones:
  - id: narrow_01
    capacity: 1
    area_world: [-5.0, -4.4, -2.6, -1.4]
  - id: narrow_02
    capacity: 1
    area_world: [-4.4, 0.6, -1.4, -0.8]
"""


def test_load_zone_configs():
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        f.write(ZONES_YAML)
        path = f.name

    zones = load_zone_configs(path)
    assert [z.zone_id for z in zones] == ['narrow_01', 'narrow_02']
    assert zones[0].area == (-5.0, -4.4, -2.6, -1.4)


def test_load_zone_configs_empty_path():
    assert load_zone_configs('') == []


def test_transform_zones_world_to_map_translation():
    # 지도 원점이 world (0, 1.5): map = world - (0, 1.5) → TF map ← world 평행이동 (0, -1.5)
    [narrow_02] = transform_zones([ZoneConfig('narrow_02', (-4.4, 0.6, -1.4, -0.8))], 0.0, -1.5, 0.0)
    assert narrow_02.zone_id == 'narrow_02'
    assert narrow_02.area == pytest.approx((-4.4, 0.6, -2.9, -2.3))


def test_transform_zones_rotation_keeps_bounding_box():
    # 90도 회전: (x, y) → (-y, x). 1×2 사각형이 2×1로
    [z] = transform_zones([ZoneConfig('z', (0.0, 1.0, 0.0, 2.0))], 0.0, 0.0, math.pi / 2)
    assert z.area == pytest.approx((-2.0, 0.0, 0.0, 1.0))


def test_load_zone_with_several_rects_and_move_them_all():
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        f.write('zones:\n  - id: net\n    areas_world:\n'
                '      - [7.2, 7.7, -1.65, 1.1]\n      - [4.45, 7.4, 0.9, 1.45]\n')
        path = f.name
    [z] = load_zone_configs(path)
    assert z.areas == ((7.2, 7.7, -1.65, 1.1), (4.45, 7.4, 0.9, 1.45))
    [moved] = transform_zones([z], 0.0, -1.5, 0.0)
    assert moved.area == pytest.approx((7.2, 7.7, -3.15, -0.4))
    assert moved.extra_areas[0] == pytest.approx((4.45, 7.4, -0.6, -0.05))


def test_load_zone_group():
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        f.write('zones:\n  - id: n_s1\n    group: n\n    area_world: [0, 1, 0, 1]\n'
                '  - id: solo\n    area_world: [2, 3, 0, 1]\n')
        path = f.name
    zones = load_zone_configs(path)
    assert [(z.zone_id, z.group) for z in zones] == [('n_s1', 'n'), ('solo', '')]
    assert transform_zones(zones, 1.0, 0.0, 0.0)[0].group == 'n'
