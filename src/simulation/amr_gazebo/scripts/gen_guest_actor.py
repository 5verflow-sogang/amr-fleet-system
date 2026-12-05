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

섞은 손님 (guest_mix, 12/5): 여자·어린이·할머니·할아버지 몸을 원본(models/guest_actor/source, 출처 ATTRIBUTION.md)에서 만든다.
몸마다 뼈대가 달라 동작도 몸마다 만든다. 위 남자 파일(guest_<k>·anim_<동작>)은 그대로 둔다.
- meshes/guest_<몸><k>.dae, materials/textures/guest_<몸><k>.png : 몸 m(남자)·f(여자)·k(어린이)·ef(할머니)·em(할아버지)
- meshes/anim_<몸>_<동작>.dae : 몸 f·k·ef·em의 동작 (m은 위 anim_<동작>을 쓴다)
    --mix-style flat (기본, 12/5 연우 B안) : 위 남자처럼 부위 색으로 칠한다 / photo : 원본 그림(얼굴·옷 주름)에 옷 색만 바꾼다 (저장소에 안 넣음)
"""

import argparse
import colorsys
import copy
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
from amr_gazebo.guest_actor_pose import NS, Skel, SIT_KINDS, idle, reach, sit, sit_act, sit_table, stand, stoop  # noqa: E402
from amr_gazebo.guest_actor_sdf import MIX_BODIES  # noqa: E402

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


SRCDIR = os.path.join(OUT, 'source')
# 몸: 원본 dae, 원본 그림, 등 굽힘 [deg], 옷 색 (셔츠·바지·신발·피부·머리카락 RGB; photo는 피부를 원본 그대로 둔다),
# hair: photo에서 머리카락도 variant 색으로 바꿀지 (원본 남자 그림은 회색 머리라 젊은 남자·여자는 바꾼다)
# f는 원피스라 바지 = 셔츠 색. ef 원본은 분홍 윗옷·바지, em은 남자 몸에 회색 머리·굽은 등
MIX_SPEC = {
    'm': dict(src=SRC, tex='MaleVisitor.png', stoop=0.0, hair=True, var=[
        ((52, 84, 140), (45, 45, 52), (30, 30, 30), (224, 182, 150), (40, 30, 25)),
        ((236, 236, 230), (60, 76, 110), (240, 240, 240), (200, 158, 122), (25, 22, 20)),
        ((60, 110, 75), (40, 40, 40), (25, 25, 25), (236, 200, 170), (55, 40, 30)),
        ((30, 30, 35), (150, 130, 100), (40, 30, 25), (215, 172, 140), (30, 25, 22))]),
    'f': dict(src=os.path.join(SRCDIR, 'FemaleVisitorWalk.dae'), tex='FemaleVisitor.png', stoop=0.0, hair=True, var=[
        ((40, 62, 112), (40, 62, 112), (35, 35, 40), (236, 200, 170), (40, 30, 25)),
        ((214, 184, 112), (214, 184, 112), (90, 60, 40), (224, 182, 150), (70, 45, 30)),
        ((70, 112, 84), (70, 112, 84), (30, 30, 30), (240, 205, 180), (25, 22, 20)),
        ((150, 40, 55), (150, 40, 55), (40, 30, 30), (215, 172, 140), (90, 60, 35))]),
    'k': dict(src=os.path.join(SRCDIR, 'VisitorKidWalk.dae'), tex='VisitorKid.png', stoop=0.0, hair=False, var=[
        ((230, 190, 50), (50, 70, 120), (235, 235, 235), (236, 200, 170), (30, 25, 22)),
        ((205, 60, 60), (60, 60, 70), (240, 240, 240), (224, 182, 150), (45, 35, 28))]),
    'ef': dict(src=os.path.join(SRCDIR, 'PatientWalkingCane.dae'), tex='PatientWalkingCane_Diffuse.png', stoop=0.0,
               hair=True, var=[
        ((190, 120, 140), (110, 100, 105), (60, 50, 50), (224, 190, 165), (175, 172, 170)),
        ((140, 125, 170), (80, 80, 90), (50, 45, 45), (215, 180, 155), (195, 192, 188))]),
    'em': dict(src=SRC, tex='MaleVisitor.png', stoop=10.0, hair=True, var=[
        ((185, 165, 130), (85, 70, 60), (50, 40, 35), (215, 175, 145), (185, 183, 180)),
        ((120, 120, 128), (50, 50, 58), (30, 30, 30), (225, 185, 155), (200, 198, 195))]),
}
assert set(MIX_SPEC) == set(MIX_BODIES)
SKIN, HAIR, SHIRT, PANTS, SHOES, KEEP = range(6)


def _skin_like(rgb) -> bool:
    r, g, b = (float(x) for x in rgb[:3])
    h, sat, v = colorsys.rgb_to_hsv(r / 255, g / 255, b / 255)
    # 피부는 주황 쪽이고 초록이 빨강의 55~78 %다 (원본 그림 잼: 피부 g/r 0.63~0.72 — 짙은 자주 원피스 0.33,
    # 남자 카키 바지 0.83은 피부 아님)
    return v > 0.33 and 0.15 < sat < 0.7 and (h < 0.11 or h > 0.97) and r > g > b and 0.55 * r < g < 0.78 * r


def _mix_parts(s: Skel, img: Image.Image, main_tris: int):
    """삼각형마다 부위: 원본 그림의 그 자리 색(피부인가)과 가장 큰 뼈로 정한다. main_tris 뒤(손가방 등 다른 재질)는 KEEP."""
    jn = s.joint_names
    dom = [jn[j] for j in s.W.argmax(1)]
    W, H = img.size
    px = img.load()
    parts = []
    for i, (tri, tri_uv) in enumerate(zip(s.tris, s.tri_uv)):
        if i >= main_tris:
            parts.append(KEEP)
            continue
        names = [dom[v] for v in tri]
        name = max(sorted(set(names)), key=names.count)    # 동점이면 이름순 (set 순서는 판마다 달라 그림이 바뀜)
        u, v = s.UV[tri_uv].mean(0)
        c = px[min(W - 1, max(0, int(u % 1.0 * W))), min(H - 1, max(0, int((1 - v % 1.0) * H)))]
        grey = max(c) - min(c) < 0.22 * max(max(c), 1) and 20 < max(c) < 215
        if name == 'Cane':
            parts.append(KEEP)
        elif _skin_like(c):
            parts.append(SKIN)
        elif name in ('Head', 'Neck'):
            parts.append(HAIR if grey else SKIN)        # 머리 뼈에서 회색이 아닌 곳은 눈·입·그늘진 턱
        elif grey and name.startswith(('Spine', 'Clavicle')):
            parts.append(HAIR)                          # 어깨까지 내려온 머리카락 (여자)
        elif name.startswith(('Hand', 'Fingers', 'Thumb')):
            parts.append(SKIN)
        elif name.startswith(('Spine', 'UpperArm', 'LowerArm', 'Clavicle')):
            parts.append(SHIRT)
        elif name.startswith(('UpperLeg', 'LowerLeg')):
            parts.append(PANTS)
        else:
            parts.append(SHOES)
    return parts


def _main_tri_count(path) -> int:
    """첫 재질(몸) polylist의 삼각형 수 — Skel.tris는 polylist 차례로 잇는다."""
    prim = ET.parse(path).getroot().find('.//c:geometry/c:mesh/c:polylist', NS)
    return int(sum(n - 2 for n in np.array(prim.find('c:vcount', NS).text.split(), int)))


BLEED_PX = 12   # 칠한 조각을 바깥으로 넓히는 화소 (멀리서 밉맵이 조각 밖 옷 색을 섞어 아이 머리에 옷 색 줄이 보였다, 12/5)


def _bleed(img: Image.Image, painted: Image.Image, n: int) -> Image.Image:
    """칠하지 않은 화소를 가장 가까운 칠한 화소 색으로 n번 넓힌다 (UV 이음매 번짐 막기). KEEP(원본 그대로) 자리는 그대로."""
    a = np.asarray(img).copy()
    m = np.asarray(painted) > 0
    for _ in range(n):
        grow = np.zeros_like(m)
        acc = np.zeros(a.shape, np.int32)
        cnt = np.zeros(m.shape, np.int32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            mm = np.roll(m, (dy, dx), (0, 1))
            aa = np.roll(a, (dy, dx), (0, 1))
            add = mm & ~m
            acc[add] += aa[add]
            cnt[add] += 1
            grow |= add
        a[grow] = (acc[grow] / cnt[grow][:, None]).astype(np.uint8)
        m = m | grow
    return Image.fromarray(a)


def _mix_texture(s: Skel, body: str, var, style: str, path):
    spec = MIX_SPEC[body]
    src = Image.open(os.path.join(SRCDIR, spec['tex'])).convert('RGB')
    main = _main_tri_count(spec['src'])
    parts = _mix_parts(s, src, main)[:main]     # 뒤(손가방)는 다른 그림의 UV라 이 그림에 그리지 않는다
    tri_uvs = s.tri_uv[:main]
    shirt, pants, shoes, skin, hair = var
    if style == 'flat':
        img = src.copy() if any(p == KEEP for p in parts) else Image.new('RGB', src.size, shirt)
        d = ImageDraw.Draw(img)
        painted = Image.new('L', src.size, 0)
        dm = ImageDraw.Draw(painted)
        color = {SKIN: skin, HAIR: hair, SHIRT: shirt, PANTS: pants, SHOES: shoes}
        for tri_uv, part in zip(tri_uvs, parts):
            pts = [(u * src.size[0], (1 - v) * src.size[1]) for u, v in s.UV[tri_uv]]
            if part == KEEP:                            # 원본 그대로 둘 자리(지팡이)도 넓히기에서 지킨다
                dm.polygon(pts, fill=255, outline=255)
                continue
            d.polygon(pts, fill=color[part], outline=color[part])
            d.line(pts + [pts[0]], fill=color[part], width=3)
            dm.polygon(pts, fill=255, outline=255)
            dm.line(pts + [pts[0]], fill=255, width=3)
        _bleed(img, painted, BLEED_PX).save(path)
        return
    # photo: 부위 가면을 그려 옷(·머리카락) 자리만 밝기를 살려 새 색으로
    mask = Image.new('L', src.size, 255)
    head = Image.new('L', src.size, 0)
    d, dh = ImageDraw.Draw(mask), ImageDraw.Draw(head)
    for tri_uv, part in zip(tri_uvs, parts):
        pts = [(u * src.size[0], (1 - v) * src.size[1]) for u, v in s.UV[tri_uv]]
        d.polygon(pts, fill=part, outline=part)
        d.line(pts + [pts[0]], fill=part, width=3)
        if part in (HAIR, SKIN):
            dh.polygon(pts, fill=1, outline=1)
    a = np.asarray(src, np.float64)
    m = np.asarray(mask).copy()
    # 머리카락은 화소로 고른다: 머리·피부 자리 중 회색 화소 (눈 흰자처럼 아주 밝은 것과 검은 바탕은 뺀다)
    mx, mn = a.max(-1), a.min(-1)
    grey = ((mx - mn) < 0.22 * np.maximum(mx, 1)) & (mx > 20) & (mx < 215)
    m[m == HAIR] = KEEP
    m[(np.asarray(head) == 1) & grey] = HAIR
    lum = a[..., 0] * 0.299 + a[..., 1] * 0.587 + a[..., 2] * 0.114
    out = a.copy()
    targets = {SHIRT: shirt, PANTS: pants, SHOES: shoes}
    if spec['hair']:
        targets[HAIR] = hair
    for part, rgb in targets.items():
        sel = m == part
        if not sel.any():
            continue
        rel = lum[sel] / max(np.median(lum[sel]), 1.0)
        out[sel] = np.clip(np.outer(np.clip(rel, 0.4, 1.6), rgb), 0, 255)
    Image.fromarray(out.astype(np.uint8)).save(path)


def _mix_write(tree, path, texture):
    """_write와 같되 몸 그림만 바꾼다. 몸 재질 밖의 조각(여자 손가방)은 뺀다 — 손가방에는 따로 뼈가 없어 앉을 때
    손목에 붙은 채 가슴 앞에 떠 보였다 (12/5 가까이 찍은 판). 그러면 다른 재질 그림도 필요 없다."""
    root = copy.deepcopy(tree.getroot())
    for mesh in root.iter(f'{{{NS["c"]}}}mesh'):
        for extra in mesh.findall('c:polylist', NS)[1:]:
            mesh.remove(extra)
    _add_root_joint(root)
    for e in root.iter(f'{{{NS["c"]}}}init_from'):
        if e.text and e.text.endswith('.png'):
            e.text = f'../materials/textures/{texture}'
    ET.ElementTree(root).write(path, xml_declaration=True, encoding='utf-8')


def gen_mix(style: str):
    """섞은 손님 몸·동작 (머리말 '섞은 손님')."""
    ease = lambda x: x * x * (3 - 2 * x)  # noqa: E731
    for body, spec in MIX_SPEC.items():
        s = Skel(spec['src'])
        tree = ET.parse(spec['src'])
        for k, var in enumerate(spec['var']):
            _mix_texture(s, body, var, style, os.path.join(OUT, 'materials', 'textures', f'guest_{body}{k}.png'))
            _mix_write(tree, os.path.join(OUT, 'meshes', f'guest_{body}{k}.dae'), f'guest_{body}{k}.png')
        if body == 'm':
            continue      # 남자 동작은 anim_<동작>.dae
        st = spec['stoop']
        bend = (lambda loc: stoop(s, loc, st)) if st else (lambda loc: loc)  # noqa: E731
        loops = {
            'idle': [bend(idle(s, t, LOOP_S)) for t in np.linspace(0, LOOP_S, LOOP_KEYS)],
            'sit': [sit(s, 1.0, t, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)],
            'reach': [reach(s, t, 1.0, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)],
        }
        for kd in SIT_KINDS:      # lively 판 앉은 동작 (남자와 같음)
            loops[f'sit_{kd}'] = [sit_act(s, kd, t, LOOP_S) for t in np.linspace(0, LOOP_S, LOOP_KEYS)]
        trans = {
            'sit_down_t': [sit_table(s, ease(f), 0.0, LOOP_S) for f in np.linspace(0, 1, TRANS_KEYS)],
            'stand_up_t': [sit_table(s, ease(f), 0.0, LOOP_S) for f in np.linspace(1, 0, TRANS_KEYS)],
            'sit_down': [sit(s, ease(f), 0.0, LOOP_S) for f in np.linspace(0, 1, TRANS_KEYS)],
            'stand_up': [sit(s, ease(f), 0.0, LOOP_S) for f in np.linspace(1, 0, TRANS_KEYS)],
            'reach_in': [reach(s, 0.0, ease(f), LOOP_S) for f in np.linspace(0, 1, TRANS_KEYS)],
            'reach_out': [reach(s, 0.0, ease(f), LOOP_S) for f in np.linspace(1, 0, TRANS_KEYS)],
        }
        ref = f'guest_{body}0.png'
        if st:   # 걷기도 등을 굽힌다 (원본 키 시각 그대로)
            ts = next(iter(s.anim.values()))[0]
            root = copy.deepcopy(tree.getroot())
            _set_anim(root, s, [bend(s.locals_at(t)) for t in ts], ts)
            _mix_write(ET.ElementTree(root), os.path.join(OUT, 'meshes', f'anim_{body}_walk.dae'), ref)
        else:
            _mix_write(tree, os.path.join(OUT, 'meshes', f'anim_{body}_walk.dae'), ref)
        for name, frames in loops.items():
            root = copy.deepcopy(tree.getroot())
            _set_anim(root, s, frames, np.linspace(0, LOOP_S, LOOP_KEYS))
            _mix_write(ET.ElementTree(root), os.path.join(OUT, 'meshes', f'anim_{body}_{name}.dae'), ref)
        for name, frames in trans.items():
            root = copy.deepcopy(tree.getroot())
            _set_anim(root, s, frames, np.linspace(0, TRANS_S, TRANS_KEYS))
            _mix_write(ET.ElementTree(root), os.path.join(OUT, 'meshes', f'anim_{body}_{name}.dae'), ref)
    print(f'{OUT}: 섞은 손님 ({style}) 몸 ' + ', '.join(f'{b}×{len(v["var"])}' for b, v in MIX_SPEC.items()))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--mix-style', choices=('photo', 'flat'), default='flat')
    ap.add_argument('--mix-only', action='store_true', help='섞은 손님 파일만 다시 만든다')
    a = ap.parse_args()
    ET.register_namespace('', NS['c'])
    os.makedirs(os.path.join(OUT, 'meshes'), exist_ok=True)
    os.makedirs(os.path.join(OUT, 'materials', 'textures'), exist_ok=True)
    gen_mix(a.mix_style)
    if a.mix_only:
        return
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
