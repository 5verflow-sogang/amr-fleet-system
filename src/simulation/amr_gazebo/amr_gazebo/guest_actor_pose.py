"""식당 손님 actor(뼈대 있는 사람)의 자세를 만든다. rclpy를 import하지 않는다 (생성기·단위 테스트용).

뼈대·스킨·걷기 애니메이션은 models/dynamic_worker/meshes/MaleVisitorWalk.dae(OpenRobotics MaleVisitor, CC-BY 4.0)를 쓴다.
여기서는 그 뼈대로 서 있기(숨·체중 옮김·고개 돌리기), 앉기, 앉는 동작·일어서는 동작을 뼈 지역 행렬로 만든다.
COLLADA 파일로 쓰는 일은 scripts/gen_guest_actor.py가 한다.

좌표: Z 위, 사람은 +x를 본다 (걷기 애니메이션 진행 방향). 발바닥이 z 0, 골반 중심이 x·y 0 근처다.
앉은 자세는 골반이 원점(의자 가운데)에 있고 허벅지·종아리는 +x(테이블 쪽)로 나간다.
애니메이션이 있는 뼈(Spine1·Spine3·Neck·Head·팔·다리)만 바꾼다 — 나머지 뼈는 파일에 키가 없어 바꿔도 Gazebo에 안 실린다.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from typing import Dict

import numpy as np

NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def _floats(e) -> np.ndarray:
    return np.array(e.text.split(), float)


class Skel:
    """COLLADA 한 파일의 메시·UV·스킨·뼈 트리·애니메이션."""

    def __init__(self, path: str):
        self.path = path
        r = self.root = ET.parse(path).getroot()
        g = r.find('.//c:geometry', NS)
        srcs = {s.get('id'): s for s in g.findall('.//c:source', NS)}
        pos_id = g.find('.//c:vertices/c:input[@semantic="POSITION"]', NS).get('source')[1:]
        self.V = _floats(srcs[pos_id].find('c:float_array', NS)).reshape(-1, 3)
        uv_in = None
        tris, tri_uv = [], []
        for prim in g.findall('c:mesh/c:polylist', NS):
            inputs = prim.findall('c:input', NS)
            stride = max(int(i.get('offset')) for i in inputs) + 1
            voff = int([i for i in inputs if i.get('semantic') == 'VERTEX'][0].get('offset'))
            tin = [i for i in inputs if i.get('semantic') == 'TEXCOORD'][0]
            uv_in, toff = tin.get('source')[1:], int(tin.get('offset'))
            p = np.array(prim.find('c:p', NS).text.split(), int).reshape(-1, stride)
            k = 0
            for n in np.array(prim.find('c:vcount', NS).text.split(), int):
                poly = p[k:k + n]
                k += n
                for j in range(1, n - 1):
                    tris.append((poly[0, voff], poly[j, voff], poly[j + 1, voff]))
                    tri_uv.append((poly[0, toff], poly[j, toff], poly[j + 1, toff]))
        self.tris, self.tri_uv = np.array(tris), np.array(tri_uv)
        self.UV = _floats(srcs[uv_in].find('c:float_array', NS)).reshape(-1, 2)
        sk = r.find('.//c:skin', NS)
        self.bsm = _floats(sk.find('c:bind_shape_matrix', NS)).reshape(4, 4)
        ss = {s.get('id'): s for s in sk.findall('c:source', NS)}
        vw = sk.find('c:vertex_weights', NS)
        jsrc = vw.find('c:input[@semantic="JOINT"]', NS).get('source')[1:]
        wsrc = vw.find('c:input[@semantic="WEIGHT"]', NS).get('source')[1:]
        self.joint_names = ss[jsrc].find('c:Name_array', NS).text.split()
        ibm_src = sk.find('c:joints/c:input[@semantic="INV_BIND_MATRIX"]', NS).get('source')[1:]
        self.ibm = _floats(ss[ibm_src].find('c:float_array', NS)).reshape(-1, 4, 4)
        wts = _floats(ss[wsrc].find('c:float_array', NS))
        v = np.array(vw.find('c:v', NS).text.split(), int).reshape(-1, 2)
        self.W = np.zeros((len(self.V), len(self.joint_names)))
        k = 0
        for i, n in enumerate(np.array(vw.find('c:vcount', NS).text.split(), int)):
            for j, wi in v[k:k + n]:
                self.W[i, j] += wts[wi]
            k += n
        self.parent: Dict[str, str] = {}
        self.local0: Dict[str, np.ndarray] = {}
        self.order = []
        self.root_mat = np.eye(4)

        def walk(n, par):
            par2 = par
            if n.get('type') == 'JOINT':
                sid = n.get('sid')
                self.parent[sid] = par
                self.local0[sid] = _floats(n.find('c:matrix', NS)).reshape(4, 4)
                self.order.append(sid)
                par2 = sid
            for ch in n.findall('c:node', NS):
                walk(ch, par2)

        for n in r.findall('.//c:visual_scene/c:node', NS):
            if n.find('.//c:node[@type="JOINT"]', NS) is not None:
                walk(n, None)
        # 애니메이션: 뼈 sid → (시각들, 지역 행렬들, <animation> 요소)
        self.anim = {}
        for a in r.findall('.//c:animation', NS):
            ch = a.find('c:channel', NS)
            if ch is None:
                continue
            tgt = ch.get('target').split('/')[0]
            sid = max((s for s in self.order if tgt.endswith(s)), key=len, default=None)
            samp = a.find('c:sampler', NS)
            ins = {i.get('semantic'): i.get('source')[1:] for i in samp.findall('c:input', NS)}
            asrc = {s.get('id'): s for s in a.findall('c:source', NS)}
            t = _floats(asrc[ins['INPUT']].find('c:float_array', NS))
            m = _floats(asrc[ins['OUTPUT']].find('c:float_array', NS)).reshape(-1, 4, 4)
            if sid:
                self.anim[sid] = (t, m, a)
        self.T = max(t[-1] for t, _, _ in self.anim.values()) if self.anim else 0.0

    def locals_at(self, t: float) -> Dict[str, np.ndarray]:
        loc = dict(self.local0)
        for sid, (ts, ms, _) in self.anim.items():
            tt = t % ts[-1]
            i = int(np.searchsorted(ts, tt))
            if i <= 0:
                loc[sid] = ms[0]
            elif i >= len(ts):
                loc[sid] = ms[-1]
            else:
                f = (tt - ts[i - 1]) / (ts[i] - ts[i - 1])
                loc[sid] = (1 - f) * ms[i - 1] + f * ms[i]
        return loc

    def world(self, loc) -> Dict[str, np.ndarray]:
        out = {}
        for sid in self.order:
            p = self.parent[sid]
            out[sid] = (out[p] if p else self.root_mat) @ loc[sid]
        return out

    def skin(self, loc) -> np.ndarray:
        wm = self.world(loc)
        m = np.stack([wm[n] @ self.ibm[i] @ self.bsm for i, n in enumerate(self.joint_names)])
        vh = np.c_[self.V, np.ones(len(self.V))]
        return np.einsum('vj,jab,vb->va', self.W, m, vh)[:, :3]


def _rot(axis, ang) -> np.ndarray:
    a = np.asarray(axis, float)
    x, y, z = a / np.linalg.norm(a)
    c, s = np.cos(ang), np.sin(ang)
    m = np.eye(4)
    m[:3, :3] = [[c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
                 [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
                 [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)]]
    return m


def world_rot(s: Skel, loc, joint, axis, ang):
    """뼈 joint를 월드 축 axis로 ang [rad]만큼 그 뼈 원점을 중심으로 돌린다. 자식 뼈는 따라간다."""
    w = s.world(loc)
    p = s.parent[joint]
    wp = w[p] if p else s.root_mat
    t, ti = np.eye(4), np.eye(4)
    t[:3, 3], ti[:3, 3] = w[joint][:3, 3], -w[joint][:3, 3]
    loc = dict(loc)
    loc[joint] = np.linalg.inv(wp) @ (t @ _rot(axis, ang) @ ti) @ w[joint]
    return loc


def world_move(s: Skel, loc, joint, d):
    w = s.world(loc)
    p = s.parent[joint]
    wp = w[p] if p else s.root_mat
    t = np.eye(4)
    t[:3, 3] = d
    loc = dict(loc)
    loc[joint] = np.linalg.inv(wp) @ t @ w[joint]
    return loc


def ground(s: Skel, loc):
    """가장 낮은 정점(발바닥)이 z 0에 오게 골반(Spine1)을 올리거나 내린다."""
    return world_move(s, loc, 'Spine1', [0, 0, -s.skin(loc)[:, 2].min()])


def stand(s: Skel):
    """곧게 선 다리(바인드 자세) + 내린 팔(걷기 애니메이션에서 두 발이 모이는 순간 0.28 s)."""
    w = s.locals_at(0.28)
    loc = dict(s.local0)
    for k in ('UpperArm_L', 'LowerArm_L', 'UpperArm_R', 'LowerArm_R', 'Spine1', 'Spine3', 'Neck', 'Head'):
        loc[k] = w[k]
    return loc


def idle(s: Skel, t: float, period: float = 12.0):
    """서서 기다리는 사람: 체중 옮김(골반 좌우 2 cm, period/3), 숨(가슴 1.2°, period/4), 고개 돌리기(±14°, period).
    주기가 모두 period를 나눠 고리가 이어진다."""
    loc = stand(s)
    a = np.sin(2 * np.pi * t / (period / 3))
    b = np.sin(2 * np.pi * t / (period / 4))
    h = np.sin(2 * np.pi * t / period)
    loc = world_move(s, loc, 'Spine1', [0, 0.02 * a, 0])
    loc = world_rot(s, loc, 'Spine1', [1, 0, 0], np.radians(2.0) * a)
    loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(1.2) * b)
    loc = world_rot(s, loc, 'Head', [0, 0, 1], np.radians(14) * h)
    return ground(s, loc)


def sit(s: Skel, f: float = 1.0, t: float = 0.0, period: float = 12.0):
    """앉기. f 0 = 서 있음 ~ 1 = 앉음 (앉는·일어서는 동작은 f를 바꾼다). t: 앉아 있는 동안의 움직임
    (숨 period/4, 먹기 — 오른 팔뚝 위아래 period/3, 고개 period/2. 모두 period를 나눠 고리가 이어진다)."""
    loc = stand(s)
    for side in ('L', 'R'):
        loc = world_rot(s, loc, f'UpperLeg_{side}', [0, 1, 0], np.radians(-88) * f)
        loc = world_rot(s, loc, f'LowerLeg_{side}', [0, 1, 0], np.radians(88) * f)
        loc = world_rot(s, loc, f'UpperArm_{side}', [0, 1, 0], np.radians(-35) * f)
        loc = world_rot(s, loc, f'LowerArm_{side}', [0, 1, 0], np.radians(-55) * f)
    b = np.sin(2 * np.pi * t / (period / 4))
    e = np.sin(2 * np.pi * t / (period / 3))
    h = np.sin(2 * np.pi * t / (period / 2))
    loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(6 + 1.5 * b) * f)
    loc = world_rot(s, loc, 'LowerArm_R', [0, 1, 0], np.radians(-12) * max(e, 0) * f)
    loc = world_rot(s, loc, 'Head', [0, 0, 1], np.radians(15) * h * f)
    return ground(s, loc)



def aim(s: Skel, loc, joint: str, child: str, direction, f: float = 1.0):
    """joint→child 뼈가 세계 방향 direction을 보게 joint를 돌린다 (f 0 = 그대로 ~ 1 = 다 돌림)."""
    w = s.world(loc)
    cur = w[child][:3, 3] - w[joint][:3, 3]
    cur = cur / np.linalg.norm(cur)
    d = np.asarray(direction, float)
    d = d / np.linalg.norm(d)
    axis = np.cross(cur, d)
    n = np.linalg.norm(axis)
    if n < 1e-9:
        return loc
    ang = np.arctan2(n, float(np.dot(cur, d)))
    return world_rot(s, loc, joint, axis / n, ang * f)


def reach(s: Skel, t: float = 0.0, f: float = 1.0, period: float = 12.0):
    """선 채로 두 손을 앞으로 뻗어 쟁반을 건네거나 받는 자세 (음식 주고받기, realism handoff).
    f 0 = 서 있음 ~ 1 = 뻗음. 가슴을 앞으로 숙이고(22°, 다리는 곧게) 두 위팔은 앞아래(아래로 50°), 아래팔은 거의 수평 —
    두 손이 같은 높이(약 1.1 m, 쟁반 1.06 m 바로 위)·어깨 너비로 앞 0.45 m쯤에 온다.
    t: 뻗은 채 쟁반을 맞추는 작은 움직임 (손 ±2 cm 위아래, period/3 — period를 나눠 고리가 이어진다)."""
    loc = stand(s)
    w = np.sin(2 * np.pi * t / (period / 3))
    loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(22) * f)
    for side in ('L', 'R'):
        loc = aim(s, loc, f'UpperArm_{side}', f'LowerArm_{side}', [0.64, 0.0, -0.77], f)
        loc = aim(s, loc, f'LowerArm_{side}', f'Hand_{side}', [0.97, 0.0, -0.2 + 0.08 * w], f)
    loc = world_rot(s, loc, 'Head', [0, 1, 0], np.radians(12) * f)
    return ground(s, loc)
