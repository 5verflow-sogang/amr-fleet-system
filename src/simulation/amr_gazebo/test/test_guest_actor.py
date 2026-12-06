import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from amr_gazebo.guest_actor_pose import Skel, idle, sit
from amr_gazebo.guest_actor_sdf import ANIMATIONS, LIVELY_ANIMATIONS, VARIANTS, actor_sdf, variant_of

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MESHES = os.path.join(PKG, 'models', 'guest_actor', 'meshes')


def test_actor_sdf_follows_its_body_and_has_all_animations():
    root = ET.fromstring(actor_sdf('routine_01'))
    actor = root.find('actor')
    assert actor.get('name') == 'routine_01_look'
    assert actor.find("plugin[@name='amr_gazebo::GuestActor']/target").text == 'routine_01'
    assert [a.get('name') for a in actor.findall('animation')] == list(ANIMATIONS) + list(LIVELY_ANIMATIONS)   # 늘 다 넣는다 (직원이 먼저 뼈대를 만들어도 앉은 동작이 있게, 12/7)
    # 의자 자리에 그리기·lively는 기본 끔 (라이다가 actor 메시를 본다), 판 인자 guest_seat_snap·guest_lively로 따로 켠다
    plug = "plugin[@name='amr_gazebo::GuestActor']"
    assert actor.find(f'{plug}/seat_snap_m') is None and actor.find(f'{plug}/lively') is None
    snap = ET.fromstring(actor_sdf('routine_01', seat_snap=True)).find('actor')
    assert float(snap.find(f'{plug}/seat_snap_m').text) == pytest.approx(0.25)
    assert snap.find(f'{plug}/lively') is None and [a.get('name') for a in snap.findall('animation')] == list(ANIMATIONS) + list(LIVELY_ANIMATIONS)
    live = ET.fromstring(actor_sdf('routine_01', lively=True)).find('actor')
    assert live.find(f'{plug}/lively').text == 'true' and live.find(f'{plug}/seat_snap_m') is None
    assert [a.get('name') for a in live.findall('animation')] == list(ANIMATIONS) + list(LIVELY_ANIMATIONS)
    # 같은 손님은 늘 같은 옷, 20명이면 여러 가지가 섞인다
    assert variant_of('routine_01') == variant_of('routine_01')
    assert len({variant_of(f'routine_{i:02d}') for i in range(1, 11)} | {variant_of(f'crowd_{i:02d}') for i in range(1, 11)}) >= 5


def test_generated_files_exist():
    for a in ANIMATIONS:
        assert os.path.isfile(os.path.join(MESHES, f'anim_{a}.dae'))
    for k in range(VARIANTS):
        assert os.path.isfile(os.path.join(MESHES, f'guest_{k}.dae'))
        assert os.path.isfile(os.path.join(PKG, 'models', 'guest_actor', 'materials', 'textures', f'guest_{k}.png'))


@pytest.fixture(scope='module')
def skel():
    return Skel(os.path.join(MESHES, 'anim_walk.dae'))


def test_standing_feet_on_floor_and_sitting_on_a_chair(skel):
    v = skel.skin(idle(skel, 2.0))
    assert v[:, 2].min() == pytest.approx(0.0, abs=1e-6) and v[:, 2].max() > 1.7
    v = skel.skin(sit(skel, 1.0))
    assert v[:, 2].min() == pytest.approx(0.0, abs=1e-6)
    # 앉으면 키가 1.3 m 남짓, 허벅지·무릎은 앞(+x, 테이블 쪽)으로 0.4 m 넘게 나간다
    assert 1.2 < v[:, 2].max() < 1.45
    assert v[:, 0].max() > 0.4



def test_sit_fits_the_restaurant_chair_and_table(skel):
    # 12/5: 발을 바닥에 맞추면 허벅지가 의자 앉는 면(0.435 m) 6.5 cm 아래로 꺼지고 아래팔이 식탁 위판을 뚫었다.
    # 앉은 동작 한 바퀴 내내: 허벅지 밑 = 앉는 면, 발 = 바닥, 무릎 < 위판 밑, 팔은 위판(가장자리부터) 안에 없다
    from amr_gazebo.guest_actor_pose import (SEAT_TOP_Z, TABLE_EDGE_X, TABLE_TOP_Z, _mask, seat_thigh_bottom)
    arm = _mask(skel, 'UpperArm', 'LowerArm', 'Hand', 'Fingers', 'Thumb')
    leg = _mask(skel, 'UpperLeg', 'LowerLeg')
    for t in np.linspace(0.0, 12.0, 7):
        loc = sit(skel, 1.0, t)
        v = skel.skin(loc)
        assert seat_thigh_bottom(skel, loc) == pytest.approx(SEAT_TOP_Z, abs=0.005)
        assert v[:, 2].min() == pytest.approx(0.0, abs=0.005)
        assert v[leg, 2].max() < TABLE_TOP_Z[0] - 0.05
        a = v[arm]
        assert not ((a[:, 0] > TABLE_EDGE_X) & (a[:, 2] > TABLE_TOP_Z[0]) & (a[:, 2] < TABLE_TOP_Z[1])).any()   # 가까운 의자(0.5 m)도

def test_generated_sit_loop_matches_pose(skel):
    s = Skel(os.path.join(MESHES, 'anim_sit.dae'))
    assert s.T == pytest.approx(12.0)
    np.testing.assert_allclose(s.skin(s.locals_at(0.0)), skel.skin(sit(skel, 1.0, 0.0)), atol=1e-4)


def test_replay_elements_body_named_like_guest():
    import xml.dom.minidom
    from amr_gazebo.guest_actor_sdf import replay_guest_elements
    s = replay_guest_elements('routine_01')
    doc = xml.dom.minidom.parseString('<w>' + s + '</w>')
    models = doc.getElementsByTagName('model')
    actors = doc.getElementsByTagName('actor')
    assert [m.getAttribute('name') for m in models] == ['routine_01']
    assert [a.getAttribute('name') for a in actors] == ['routine_01_look']
    # 몸은 보이지 않는다 (라이다·카메라에 이중으로 안 잡히게)
    assert not models[0].getElementsByTagName('visual')


def test_replay_track_faces_heading_and_marks_seated():
    import importlib.util
    import math
    import os
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    spec = importlib.util.spec_from_file_location('grt', os.path.join(here, 'scripts', 'guest_replay_track.py'))
    grt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(grt)
    rows = []
    for i in range(60):          # 0~3 s 북쪽으로 걷기(0.6 m/s), 3~6 s 의자 끝점에 멈춤
        t = i * 0.1
        y = min(t, 3.0) * 0.6
        rows.append({'t': t, 'robots': {}, 'guests': {'routine_01': [0.0, y, 0.0, t, 0.0], 'staff_01': [5, 5, 1.0, t, 0]}})
    out = grt.rewrite(rows, {'routine_01': [(0.0, 1.8)]})
    walk = out[20]['guests']['routine_01']
    assert abs(math.remainder(walk[2] - math.pi / 2, 2 * math.pi)) < math.radians(10)
    assert walk[5] == 0.0
    assert out[-1]['guests']['routine_01'][5] == grt.SEATED_Z
    assert out[-1]['guests']['staff_01'] == [5, 5, 1.0, 5.9, 0]   # 직원은 그대로


def test_replay_scripts_keep_party_guests():
    # 시연 3의 앉은 일행(party_*)이 재생 손님에서 빠지지 않는다 (12/5 guest-mix 발견). 직원(staff_*)은 계속 뺀다
    import importlib.util
    import json
    import os
    import subprocess
    import sys
    import tempfile
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    row = {'t': 0.0, 'robots': {}, 'guests': {g: [0, 0, 0, 0, 0] for g in
                                              ('party_t05_ne', 'routine_01', 'crowd_02', 'staff_01')}}
    with tempfile.NamedTemporaryFile('w', suffix='.jsonl', delete=False) as f:
        f.write(json.dumps(row) + '\n')
    out = subprocess.run([sys.executable, os.path.join(here, 'scripts', 'guest_replay_sdf.py'), f.name],
                         capture_output=True, text=True, check=True).stdout
    os.unlink(f.name)
    for g in ('party_t05_ne', 'routine_01', 'crowd_02'):
        assert f'<model name="{g}"' in out, g
    assert 'staff_01' not in out
    spec = importlib.util.spec_from_file_location('grt', os.path.join(here, 'scripts', 'guest_replay_track.py'))
    grt = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(grt)
    out = grt.rewrite([dict(row, guests=dict(row['guests']))], {})
    assert len(out[0]['guests']['party_t05_ne']) == 6 and len(out[0]['guests']['staff_01']) == 5


def test_lively_sit_loops_join_and_keep_legs(skel):
    # lively 앉은 동작(먹기·대화·쉬기): ① t 0·12 s 자세가 바탕(sit_table)과 같아 바퀴 경계에서 바꿔도 안 끊김
    # ② 다리는 sit 그대로 (라이다 평면 0.33~0.405 m엔 정강이뿐 — 동작을 바꿔도 라이다 점이 같다)
    # ③ 팔이 위판을 뚫지 않는다 ④ 만든 파일 = 자세
    from amr_gazebo.guest_actor_pose import SIT_KINDS, TABLE_EDGE_X, TABLE_TOP_Z, _mask, sit_act, sit_table
    from amr_gazebo.guest_actor_sdf import LIVELY_ANIMATIONS
    base = skel.skin(sit_table(skel, 1.0, 0.0))
    legs = _mask(skel, 'UpperLeg', 'LowerLeg', 'Foot', 'Toe')
    arm = _mask(skel, 'UpperArm', 'LowerArm', 'Hand', 'Fingers', 'Thumb')
    v_sit = skel.skin(sit(skel, 1.0, 0.0))
    for k in SIT_KINDS:
        np.testing.assert_allclose(skel.skin(sit_act(skel, k, 0.0)), base, atol=1e-6)
        np.testing.assert_allclose(skel.skin(sit_act(skel, k, 12.0)), base, atol=1e-6)
        for t in np.linspace(0.0, 12.0, 25):
            v = skel.skin(sit_act(skel, k, t))
            np.testing.assert_allclose(v[legs], v_sit[legs], atol=1e-6)
            a = v[arm]
            assert not ((a[:, 0] > TABLE_EDGE_X) & (a[:, 2] > TABLE_TOP_Z[0] - 0.005) & (a[:, 2] < TABLE_TOP_Z[1] + 0.005)).any(), (k, t)
    for a in LIVELY_ANIMATIONS:
        assert os.path.isfile(os.path.join(MESHES, f'anim_{a}.dae'))
    s = Skel(os.path.join(MESHES, 'anim_sit_eat.dae'))
    np.testing.assert_allclose(s.skin(s.locals_at(2.0)), skel.skin(sit_act(skel, 'eat', 2.0)), atol=2e-3)


# ---- 섞은 손님 (guest_mix, 12/5) ----

def test_look_picks_body_files_and_no_look_is_unchanged():
    from amr_gazebo.guest_actor_sdf import MIX_BODIES, parse_look
    # look이 없으면 이전과 똑같은 글 (스위치 끔 = 이전과 같음)
    assert actor_sdf('routine_01', look=None) == actor_sdf('routine_01')
    assert 'walk_anim_speed' not in actor_sdf('routine_01')
    a = ET.fromstring(actor_sdf('party_t09_sw', look='k1')).find('actor')
    assert a.find('skin/filename').text.endswith('meshes/guest_k1.dae')
    assert [e.text.rsplit('/', 1)[1] for e in a.findall('animation/filename')] == [f'anim_k_{n}.dae' for n in ANIMATIONS + LIVELY_ANIMATIONS]
    assert float(a.find("plugin[@name='amr_gazebo::GuestActor']/walk_anim_speed").text) == MIX_BODIES['k'][2]
    # 남자 몸(m)은 남자 동작 파일을 쓴다
    m = ET.fromstring(actor_sdf('x', look='m2')).find('actor')
    assert m.find('animation/filename').text.endswith('meshes/anim_walk.dae')
    assert parse_look('ef1') == ('ef', 1)
    for bad in ('k9', 'z0', 'f', ''):
        with pytest.raises(ValueError):
            parse_look(bad)


def test_mix_files_exist_for_every_body():
    from amr_gazebo.guest_actor_sdf import MIX_BODIES
    tex = os.path.join(PKG, 'models', 'guest_actor', 'materials', 'textures')
    for body, (n, head, _) in MIX_BODIES.items():
        for k in range(n):
            assert os.path.isfile(os.path.join(MESHES, f'guest_{body}{k}.dae'))
            assert os.path.isfile(os.path.join(tex, f'guest_{body}{k}.png'))
        for a in ANIMATIONS:
            assert os.path.isfile(os.path.join(MESHES, f'{head}{a}.dae'))


def test_kid_sits_on_the_chair_with_feet_off_the_floor_and_cane_is_put_down():
    from amr_gazebo.guest_actor_pose import SEAT_TOP_Z, seat_thigh_bottom
    # 모든 몸이 의자 앉는 면에 앉는다 (허벅지 밑 = 0.435 m). 어른은 발이 바닥, 어린이는 발이 뜬다 (다리가 짧다)
    for body in ('', 'f_', 'k_', 'ef_', 'em_'):
        s = Skel(os.path.join(MESHES, f'anim_{body}sit.dae'))
        loc = s.locals_at(0.0)
        assert seat_thigh_bottom(s, loc) == pytest.approx(SEAT_TOP_Z, abs=0.005), body
        feet = s.skin(loc)[:, 2].min() if body != 'ef_' else s.skin(loc)[s.W.argmax(1) != s.joint_names.index('Cane'), 2].min()
        assert (feet > 0.08) if body == 'k_' else feet == pytest.approx(0.0, abs=0.005), body
    stand_kid = Skel(os.path.join(MESHES, 'anim_k_idle.dae'))
    assert 1.05 < stand_kid.skin(stand_kid.locals_at(0.0))[:, 2].max() < 1.2
    # 지팡이 할머니: 서 있을 때는 지팡이가 보이고, 앉거나 손을 뻗으면 지팡이 뼈가 줄어 안 보인다
    for name, seen in (('anim_ef_idle', True), ('anim_ef_sit', False), ('anim_ef_reach', False)):
        s = Skel(os.path.join(MESHES, f'{name}.dae'))
        cane_z = s.world(s.locals_at(0.0))['Cane'][2, 3]
        assert (cane_z > 0.0) == seen, name


def test_elder_man_walk_is_stooped():
    man = Skel(os.path.join(MESHES, 'anim_walk.dae'))
    old = Skel(os.path.join(MESHES, 'anim_em_walk.dae'))
    for t in (0.0, 0.5):
        hm = man.world(man.locals_at(t))['Head'][:3, 3]
        ho = old.world(old.locals_at(t))['Head'][:3, 3]
        assert ho[2] < hm[2] and ho[0] > hm[0] + 0.03     # 머리가 앞으로 나오고 조금 낮다 (가슴 10° 숙임)
