"""guest_occupancy.py (손님만 돌려 구역 인원 보기) 시험. python3 -m pytest experiments/restaurant_demo -q"""

import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import guest_occupancy as go  # noqa: E402


def test_in_rect_matches_simple_cases():
    assert go.in_rect((0, 0), (10, 0), [2, 4, -1, 1]) == pytest.approx(2.0)
    assert go.in_rect((0, 0), (10, 0), [2, 4, 1, 2]) == 0.0
    assert go.in_rect((3, 0), (3, 0.5), [2, 4, -1, 1]) == pytest.approx(0.5)


def test_first_count_is_the_spawn_layout_and_runs_repeat_with_the_seed():
    specs = yaml.safe_load(go.GUESTS.read_text(encoding='utf-8'))['obstacles']
    zones = yaml.safe_load(go.ZONES.read_text(encoding='utf-8'))['zones']
    a = go.simulate(specs, zones, 101, 3.0)
    t, pos, _, counts, values = a[0]
    assert t == 0.0
    spawn = [(float(s['spawn']['x']), float(s['spawn']['y'])) for s in specs]
    for z in zones:
        assert counts[z['id']] == sum(go.inside(z['area'], p) for p in spawn)
        assert values[z['id']] == pytest.approx(min(1.0, counts[z['id']] / z['capacity']))
    assert [r[0] for r in a] == [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0]     # 2 Hz
    assert go.simulate(specs, zones, 101, 3.0)[-1][1] == a[-1][1]       # 같은 seed면 같은 자리


def test_main_prints_tables(capsys):
    assert go.main(['--seeds', '101', '--duration', '4', '--every', '2', '--window', '0', '4',
                    '--who', 'west_aisle', '--no-map']) == 0
    out = capsys.readouterr().out
    assert '| west_aisle | 3 |' in out and 'west_aisle 안 손님' in out and '| 4 |' in out
