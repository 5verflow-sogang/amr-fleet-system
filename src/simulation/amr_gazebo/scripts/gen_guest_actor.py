#!/usr/bin/env python3
"""식당 손님 actor 파일을 만든다: models/guest_actor/ (손으로 고치지 말고 이 스크립트를 고쳐 다시 만든다).

    python3 src/simulation/amr_gazebo/scripts/gen_guest_actor.py          # 저장소 루트에서 (numpy, Pillow 필요)

원본: models/dynamic_worker/meshes/MaleVisitorWalk.dae (OpenRobotics MaleVisitor, CC-BY 4.0. 뼈대·스킨·걷기 1.125 s).
만드는 것:
- meshes/guest_<k>.dae : 스킨 (원본 그대로, 그림 파일만 guest_<k>.png) — 손님마다 옷·피부·머리 색이 다르게 보이도록 VARIANTS개
- meshes/anim_walk.dae : 걷기 (원본 애니메이션)
- meshes/anim_idle.dae : 서서 기다리기 12 s 고리 (체중 옮김·숨·고개 돌리기, amr_gazebo.guest_actor_pose.idle)
- meshes/anim_sit.dae : 앉아 먹고 이야기하기 12 s 고리 (guest_actor_pose.sit)
- meshes/anim_sit_down.dae / anim_stand_up.dae : 앉는·일어서는 동작 1.2 s
- meshes/anim_reach.dae : 두 손을 앞으로 뻗어 쟁반을 건네고 받기 12 s 고리 (guest_actor_pose.reach, realism handoff)
- meshes/anim_reach_in.dae / anim_reach_out.dae : 서 있다가 손을 뻗는·거두는 동작 1.2 s
- materials/textures/guest_<k>.png : 몸 부위(머리카락·피부·셔츠·바지·신발)를 뼈 가중치로 나눠 UV에 칠한 그림
원본 그림 MaleVisitor.png는 저장소에 없어서(dynamic_worker는 흰 사람으로 보였다) 부위 색으로 새로 칠한다.
"""

import copy
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
from amr_gazebo.guest_actor_pose import NS, Skel, SIT_KINDS, idle, reach, sit, sit_act, sit_table, stand  # noqa: E402

SRC = os.path.join(PKG, 'models', 'dynamic_worker', 'meshes', 'MaleVisitorWalk.dae')
OUT = os.path.join(PKG, 'models', 'guest_actor')
TEX = 1024
LOOP_S, LOOP_KEYS = 12.0, 97          # 서기·앉기 고리 (8 키/s)
TRANS_S, TRANS_KEYS = 1.2, 13         # 앉는·일어서는 동작

# 피부, 머리카락, 셔츠, 바지, 신발 (RGB), 반팔 여부 — 식당 손님처럼 흔한 옷 색
VARIANTS = [
    ((224, 182, 150), (40, 30, 25), (52, 84, 140), (45, 45, 52), (30, 30, 30), False),
    ((200, 158, 122), (25, 22, 20), (236, 236, 230), (60, 76, 110), (240, 240, 240), True),
    ((236, 200, 170), (90, 60, 35), (150, 40, 45), (205, 190, 160), (70, 50, 40), False),
    ((180, 135, 100), (20, 18, 16), (60, 110, 75), (40, 40, 40), (25, 25, 25), True),
    ((230, 190, 160), (55, 40, 30), (230, 180, 60), (35, 55, 90), (250, 250, 250), True),
    ((215, 172, 140), (120, 115, 110), (95, 95, 100), (25, 25, 30), (60, 40, 30), False),
    ((240, 205, 180), (30, 25, 22), (235, 140, 150), (90, 90, 95), (235, 235, 235), True),
    ((195, 150, 115), (45, 35, 28), (30, 30, 35), (150, 130, 100), (40, 30, 25), False),
]


def _part(s: Skel, v_rest: np.ndarray, short_sleeve: bool):
    """삼각형마다 부위 번호 (0 피부, 1 머리카락, 2 셔츠, 3 바지, 4 신발)."""
    jn = s.joint_names
    dom = np.array([jn[j] for j in s.W.argmax(1)])
    parts = []
    for tri in s.tris:
        names = list(dom[tri])
        name = max(set(names), key=names.count)
        z = v_rest[tri][:, 2].mean()
        x = v_rest[tri][:, 0].mean()
        if name in ('Head', 'Neck'):
            parts.append(1 if (z > 1.64 or (z > 1.52 and x < -0.03)) and name == 'Head' else 0)
        elif name.startswith(('Hand', 'Fingers', 'Thumb')):
            parts.append(0)
        elif name.startswith('LowerArm'):
            parts.append(0 if short_sleeve else 2)
        elif name.startswith(('Spine', 'UpperArm')):
            parts.append(2)
        elif name.startswith(('UpperLeg', 'LowerLeg')):
            parts.append(3)
        else:
            parts.append(4)
    return parts


def _texture(s: Skel, v_rest, variant, path):
    skin, hair, shirt, pants, shoes, short = variant
    colors = [skin, hair, shirt, pants, shoes]
    img = Image.new('RGB', (TEX, TEX), shirt)
    d = ImageDraw.Draw(img)
    for tri_uv, part in zip(s.tri_uv, _part(s, v_rest, short)):
        uv = s.UV[tri_uv]
        pts = [(u * TEX, (1 - v) * TEX) for u, v in uv]
        c = colors[part]
        # 이음매가 비지 않게 테두리도 같은 색으로 조금 넓게
        d.polygon(pts, fill=c, outline=c)
        d.line(pts + [pts[0]], fill=c, width=3)
    img.save(path)


def _set_anim(tree_root, s: Skel, frames, times):
    """원본 트리 복사본의 애니메이션 키를 frames(시각별 뼈 지역 행렬)로 바꾼다."""
    anim_by_target = {}
    for a in tree_root.iter(f'{{{NS["c"]}}}animation'):
        ch = a.find('c:channel', NS)
        if ch is not None:
            anim_by_target[ch.get('target').split('/')[0]] = a
    n = len(times)
    for sid in s.anim:
        a = [v for k, v in anim_by_target.items() if k.endswith(sid)]
        a = max(a, key=lambda e: 0) if a else None
        if a is None:
            continue
        samp = a.find('c:sampler', NS)
        ins = {i.get('semantic'): i.get('source')[1:] for i in samp.findall('c:input', NS)}
        srcs = {e.get('id'): e for e in a.findall('c:source', NS)}
        mats = np.stack([f[sid] for f in frames])
        for sem, data, stride in (('INPUT', np.asarray(times), 1), ('OUTPUT', mats.reshape(-1), 16)):
            src = srcs[ins[sem]]
            fa = src.find('c:float_array', NS)
            fa.text = ' '.join(f'{x:.7g}' for x in data)
            fa.set('count', str(len(data)))
            src.find('c:technique_common/c:accessor', NS).set('count', str(n))
        na = srcs[ins['INTERPOLATION']].find('c:Name_array', NS)
        na.text = ' '.join(['LINEAR'] * n)
        na.set('count', str(n))
        srcs[ins['INTERPOLATION']].find('c:technique_common/c:accessor', NS).set('count', str(n))


def _add_root_joint(root):
    """Armature 아래에 움직이지 않는 뿌리 뼈 Root를 넣고 <skeleton>을 그것으로 바꾼다.
    Gazebo는 actor를 궤적(TrajectoryPose)으로 움직일 때 뼈대 뿌리의 애니메이션을 버리고 처음 자세에 고정한다
    (ign-gazebo6 RenderUtil, followTrajectory). 원본은 뿌리가 골반(Spine1)이라 앉아도 엉덩이가 0.9 m에 남는다
    → 뿌리를 단위 행렬 Root로 바꿔 Spine1의 내려앉음(0.90 → 0.45 m)이 그대로 보이게 한다."""
    c = NS['c']
    for arm in root.iter(f'{{{c}}}node'):
        joints = [n for n in arm.findall(f'{{{c}}}node') if n.get('type') == 'JOINT']
        if arm.get('type') == 'JOINT' or not joints:
            continue
        rj = ET.Element(f'{{{c}}}node', {'id': f'{arm.get("id")}_Root', 'name': 'Root', 'sid': 'Root', 'type': 'JOINT'})
        m = ET.SubElement(rj, f'{{{c}}}matrix', {'sid': 'transform'})
        m.text = '1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1'
        for n in joints:
            arm.remove(n)
            rj.append(n)
        arm.append(rj)
        for sk in root.iter(f'{{{c}}}skeleton'):
            sk.text = f'#{rj.get("id")}'
        return
    raise RuntimeError('뼈대(Armature) 노드를 못 찾음')


def _write(tree, path, texture):
    root = copy.deepcopy(tree.getroot())
    _add_root_joint(root)
    for e in root.iter(f'{{{NS["c"]}}}init_from'):
        if e.text and e.text.endswith('.png'):
            e.text = f'../materials/textures/{texture}'
    ET.ElementTree(root).write(path, xml_declaration=True, encoding='utf-8')
    return root


def main():
    ET.register_namespace('', NS['c'])
    s = Skel(SRC)
    tree = ET.parse(SRC)
    os.makedirs(os.path.join(OUT, 'meshes'), exist_ok=True)
    os.makedirs(os.path.join(OUT, 'materials', 'textures'), exist_ok=True)
    v_rest = s.skin(stand(s))
    for k, var in enumerate(VARIANTS):
        _texture(s, v_rest, var, os.path.join(OUT, 'materials', 'textures', f'guest_{k}.png'))
        _write(tree, os.path.join(OUT, 'meshes', f'guest_{k}.dae'), f'guest_{k}.png')
    _write(tree, os.path.join(OUT, 'meshes', 'anim_walk.dae'), 'guest_0.png')
    loops = {
        'anim_idle': [idle(s, t, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)],
        'anim_sit': [sit(s, 1.0, t, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)],
        'anim_reach': [reach(s, t, 1.0, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)],
    }
    # lively 판의 앉은 동작 (guest_actor_sdf.LIVELY_ANIMATIONS): 먹기·대화(왼·오른·앞)·쉬기, 팔을 식탁 위에 둔 앉기·일어서기
    for k in SIT_KINDS:
        loops[f'anim_sit_{k}'] = [sit_act(s, k, t, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)]
    ease = lambda x: x * x * (3 - 2 * x)  # noqa: E731
    trans = {
        'anim_sit_down': [sit(s, ease(f), 0.0, LOOP_S) for f in np.linspace(0, 1, TRANS_KEYS)],
        'anim_stand_up': [sit(s, ease(f), 0.0, LOOP_S) for f in np.linspace(1, 0, TRANS_KEYS)],
        'anim_reach_in': [reach(s, 0.0, ease(f), LOOP_S) for f in np.linspace(0, 1, TRANS_KEYS)],
        'anim_reach_out': [reach(s, 0.0, ease(f), LOOP_S) for f in np.linspace(1, 0, TRANS_KEYS)],
        'anim_sit_down_t': [sit_table(s, ease(f), 0.0, LOOP_S) for f in np.linspace(0, 1, TRANS_KEYS)],
        'anim_stand_up_t': [sit_table(s, ease(f), 0.0, LOOP_S) for f in np.linspace(1, 0, TRANS_KEYS)],
    }
    for name, frames in loops.items():
        root = copy.deepcopy(tree.getroot())
        _set_anim(root, s, frames, np.linspace(0, LOOP_S, LOOP_KEYS))
        _write(ET.ElementTree(root), os.path.join(OUT, 'meshes', f'{name}.dae'), 'guest_0.png')
    for name, frames in trans.items():
        root = copy.deepcopy(tree.getroot())
        _set_anim(root, s, frames, np.linspace(0, TRANS_S, TRANS_KEYS))
        _write(ET.ElementTree(root), os.path.join(OUT, 'meshes', f'{name}.dae'), 'guest_0.png')
    print(f'{OUT}: 스킨 {len(VARIANTS)}개, 애니메이션 walk·idle·sit·sit_down·stand_up·reach·reach_in·reach_out + lively 앉음 7')


if __name__ == '__main__':
    main()
