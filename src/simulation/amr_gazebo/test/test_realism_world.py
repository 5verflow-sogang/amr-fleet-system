"""판 월드 진짜같이: 늘 켜진 층(restaurant.sdf 장식·기즈모 끔·그림자)과 스위치 층(realism_world.py, 기본 off).
붙인 것은 모두 충돌체가 없다"""
import os
import xml.etree.ElementTree as ET

import pytest

from amr_gazebo import realism_world as rw

WORLD = os.path.join(os.path.dirname(__file__), '..', 'worlds', 'restaurant.sdf')
ROBOTS = ['amr_01', 'amr_02', 'amr_03', 'amr_04', 'amr_05']


@pytest.fixture(scope='module')
def src():
    return open(WORLD, encoding='utf-8').read()


def added_models(out, src):
    before = {m.get('name') for m in ET.fromstring(src).iter('model')}
    return [m for m in ET.fromstring(out).iter('model') if m.get('name') not in before]


def test_off_keeps_world(src, tmp_path):
    assert rw.parse('off') == {} and rw.parse('') == {}
    assert rw.build(src, {}, ROBOTS) == src
    assert rw.write(WORLD, 'off', ROBOTS, str(tmp_path)) == WORLD


def test_parse_rejects_unknown():
    with pytest.raises(ValueError):
        rw.parse('handoff,sparkle')
    with pytest.raises(ValueError):
        rw.parse('decor')                             # 장식은 월드에 늘 켜짐 (스위치 아님)
    with pytest.raises(ValueError):
        rw.parse('follow')
    assert rw.parse('handoff,follow=amr_02') == {'handoff': True, 'follow': 'amr_02'}


def test_always_on_layer_in_world(src):
    root = ET.fromstring(src)
    lights = [l for l in root.iter('light') if l.get('type') == 'point']
    assert lights and all(l.findtext('visualize') == 'false' for l in lights)
    assert root.find('.//scene/shadows').text == 'true'
    assert [i.findtext('uri') for i in root.iter('include')].count('model://restaurant_map_decor') == 1
    decor = ET.parse(os.path.join(os.path.dirname(WORLD), '..', 'models', 'restaurant_map_decor', 'model.sdf')).getroot()
    assert decor.find('.//collision') is None and len(list(decor.iter('visual'))) == 128


def test_switch_layer_adds_visual_only_models(src):
    out = rw.build(src, rw.parse('handoff,staff,follow=amr_02'), ROBOTS)
    root = ET.fromstring(out)                         # 올바른 XML
    new = added_models(out, src)
    names = {m.get('name') for m in new}
    assert {f'food_{r}' for r in ROBOTS} <= names and {f'dirty_{r}' for r in ROBOTS} <= names
    assert 'realism_follow' in names
    assert sum(n.startswith('staff_stall_') for n in names) == 6
    assert all(m.find('.//collision') is None for m in new)     # 판 몸(라이다 충돌·로봇 접촉)에 안 닿음
    plugin = [p for p in root.iter('plugin') if p.get('name') == 'amr_gazebo::FleetHandoff']
    assert len(plugin) == 1
    assert [r.text for r in plugin[0].iter('robot')] == ROBOTS
    assert plugin[0].findtext('follow_robot') == 'amr_02'
    assert len(list(plugin[0].iter('surface'))) >= 13          # 식탁 13개 이상 + 카운터 + 퇴식대


def test_staff_only_has_no_plugin(src):
    out = rw.build(src, rw.parse('staff'), ROBOTS)
    assert 'FleetHandoff' not in out and 'food_amr_01' not in out


def test_surfaces_and_staff_positions(src):
    s = rw.surfaces(src)
    tops = sorted({round(f[5], 2) for f in s})
    assert 0.73 in tops and 0.9 in tops                        # 식탁 0.727·카운터 0.9
    staff = dict((n, (x, y, yaw)) for n, x, y, yaw in rw.staff_poses(src))
    x, y, yaw = staff['staff_stall_1_counter']                 # 카운터 (-4.5, 5.0) 뒤 = 주방 쪽(+y), 카운터를 봄(-y)
    assert abs(x + 4.5) < 0.05 and abs(y - (5.0 + 0.37 + 0.45)) < 0.05 and abs(yaw + 1.5708) < 0.05
