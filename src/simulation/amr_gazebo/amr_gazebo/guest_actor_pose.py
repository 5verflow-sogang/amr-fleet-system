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


# 식당 의자·식탁 (worlds/restaurant.sdf, 의자 원점 = 앉은 손님 골반 = 원점, 손님은 +x 식탁 쪽):
#   의자 앉는 면 충돌 상자 위 0.435 m, 앞 끝 +0.18 m / 식탁 위판 0.697~0.727 m, 가까운 가장자리 +0.125 m — 4인석 의자 64개 중
#   12개는 식탁 가운데에서 0.5 m(나머지 0.62 m)라 가까운 쪽에 맞춘다 (0.5 − 0.75/2)
SEAT_TOP_Z = 0.435
SEAT_FRONT_X = 0.18
TABLE_EDGE_X = 0.125
TABLE_TOP_Z = (0.697, 0.727)
THIGH_TILT_MAX = np.radians(18.0)    # 무릎을 엉덩이보다 이만큼까지 내려 발을 바닥에 댄다 (넘으면 발이 뜬 채 — 어린이)
ARM_RAISE_MAX = np.radians(60.0)
_FIT: Dict[str, tuple] = {}


def _mask(s: Skel, *prefix) -> np.ndarray:
    names = np.array(s.joint_names)[s.W.argmax(1)]
    return np.array([n.startswith(prefix) for n in names])


def seat_thigh_bottom(s: Skel, loc) -> float:
    """의자 앉는 면 위(앞 끝 안쪽)에 있는 허벅지 정점 가운데 가장 낮은 z — 앉는 면에 닿는 높이."""
    v = s.skin(loc)
    m = _mask(s, 'UpperLeg') & (v[:, 0] < SEAT_FRONT_X - 0.02)
    return float(v[m, 2].min())


def _sit_raw(s: Skel, f: float, t: float, period: float, tilt: float, arm=(0.0, 0.0)):
    loc = stand(s)
    for side in ('L', 'R'):
        # 허벅지 앞으로(-88°) + 무릎 내리기(tilt). 정강이는 허벅지를 따라 tilt만큼 뒤로 기운다 (발이 무릎 밑 조금 뒤)
        loc = world_rot(s, loc, f'UpperLeg_{side}', [0, 1, 0], (np.radians(-88) + tilt) * f)
        loc = world_rot(s, loc, f'LowerLeg_{side}', [0, 1, 0], np.radians(88) * f)
        loc = world_rot(s, loc, f'UpperArm_{side}', [0, 1, 0], (np.radians(-35) - arm[0]) * f)
        loc = world_rot(s, loc, f'LowerArm_{side}', [0, 1, 0], (np.radians(-55) + arm[1]) * f)
    b = np.sin(2 * np.pi * t / (period / 4))
    e = np.sin(2 * np.pi * t / (period / 3))
    h = np.sin(2 * np.pi * t / (period / 2))
    loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(6 + 1.5 * b) * f)
    loc = world_rot(s, loc, 'LowerArm_R', [0, 1, 0], np.radians(-12) * max(e, 0) * f)
    loc = world_rot(s, loc, 'Head', [0, 0, 1], np.radians(15) * h * f)
    loc = hide_bone(s, ground(s, loc), 'Cane', f)       # 바닥 맞춘 뒤에 숨긴다 (먼저 숨기면 지팡이에 맞춰 몸이 뜬다)
    return loc


HIDE_DROP_M = 3.0   # 숨길 뼈를 바닥 아래로 내리는 깊이


def hide_bone(s: Skel, loc, joint: str, f: float = 1.0):
    """joint 뼈(와 자식)를 f × HIDE_DROP_M 만큼 바닥 아래로 내려 안 보이게 한다. 뼈가 없는 몸은 그대로.
    지팡이 짚은 노인(Cane 뼈)이 앉거나 손을 뻗을 때 지팡이를 내려놓은 것처럼 보이게 쓴다.
    (뼈 크기를 줄이는 방법은 Gazebo가 애니메이션 키의 크기를 버려 지팡이가 바닥에 뉘어 보였다 — 12/5 시안 판)"""
    if joint not in s.local0 or f <= 0:
        return loc
    return world_move(s, loc, joint, [0, 0, -HIDE_DROP_M * f])


def seat_fit(s: Skel) -> tuple:
    """몸마다 의자에 맞춘 값 (무릎 내림 tilt [rad], 골반 올림 lift [m], 팔 올림 arm [rad]).
    ① 허벅지 밑이 의자 앉는 면(SEAT_TOP_Z)에 닿게 하고 발은 바닥에 댄다: 다리가 길면 무릎을 내려(tilt) 맞추고,
       THIGH_TILT_MAX로도 안 닿으면(어린이) 무릎은 그대로 두고 발이 뜬다. 12/5 전에는 발을 바닥에 맞춰 남자 허벅지가
       의자 면 6.5 cm 아래로, 여자 8.7 cm 아래로 꺼져 있었다.
    ② 팔(위팔·아래팔·손)이 식탁 위판(가장자리 TABLE_EDGE_X부터, 두께 TABLE_TOP_Z ± 1~2 cm)을 뚫지 않고 손이 어깨보다
       높지 않게, 위팔·아래팔 각도를 가장 작게 바꾼다 (먹는 손 움직임 한 바퀴 전체에서 본다). arm = (위팔 듦, 아래팔 폄) [rad]."""
    key = s.path
    if key in _FIT:
        return _FIT[key]

    def gap(tilt):
        return SEAT_TOP_Z - seat_thigh_bottom(s, _sit_raw(s, 1.0, 0.0, 12.0, tilt))

    if gap(THIGH_TILT_MAX) > 0.0:
        tilt = 0.0                              # 다리가 짧다 (어린이): 무릎 그대로, 발이 뜬다
    else:
        lo, hi = 0.0, THIGH_TILT_MAX
        for _ in range(20):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if gap(mid) > 0 else (lo, mid)
        tilt = hi
    lift = max(0.0, gap(tilt))
    arm_m = _mask(s, 'UpperArm', 'LowerArm', 'Hand', 'Fingers', 'Thumb')

    def arm_hand(arm):
        """위판을 뚫으면 None, 아니면 13 순간 중 (손 높이 − 어깨 높이)의 가장 큰 값 [m]."""
        hz = -9.0
        for t in np.linspace(0.0, 12.0, 13):
            loc = _sit_raw(s, 1.0, t, 12.0, tilt, arm)
            v = s.skin(loc)[arm_m]
            z = v[:, 2] + lift
            if ((v[:, 0] > TABLE_EDGE_X - 0.01) & (z > TABLE_TOP_Z[0] - 0.01) & (z < TABLE_TOP_Z[1] + 0.02)).any():
                return None
            w = s.world(loc)
            hz = max(hz, *(w[f'Hand_{k}'][2, 3] - w[f'UpperArm_{k}'][2, 3] for k in ('L', 'R')))
        return hz

    # 가장 작게 바꾸는 (위팔 듦, 아래팔 폄) [°]: 위팔 - = 내림 / + = 팔꿈치를 식탁 쪽으로 듦, 아래팔 + = 덜 굽힘(식탁 위에 눕힘).
    # 손이 어깨보다 2 cm 넘게 높으면 손을 든 것처럼 보인다 (어린이 팔 50° 들기, 12/5). 그런 값이 없으면 (등 굽은 지팡이 할머니:
    # 어깨가 낮아 숨 쉬는 동안 손이 어깨를 살짝 넘는다) 위판을 안 뚫는 값 중 손이 가장 낮은 것.
    cands = sorted(((ua, fa) for ua in range(-20, 62, 4) for fa in range(-20, 61, 5)), key=lambda c: (abs(c[0]) + abs(c[1]), c))
    arm, best = None, None
    for c in cands:
        a = tuple(np.radians(c))
        hz = arm_hand(a)
        if hz is None:
            continue
        if hz <= 0.02:
            arm = a
            break
        if best is None or hz < best[0]:
            best = (hz, a)
    if arm is None:
        arm = best[1] if best else (ARM_RAISE_MAX, 0.0)
    _FIT[key] = (tilt, lift, arm)
    return _FIT[key]


def sit(s: Skel, f: float = 1.0, t: float = 0.0, period: float = 12.0):
    """앉기. f 0 = 서 있음 ~ 1 = 앉음 (앉는·일어서는 동작은 f를 바꾼다). t: 앉아 있는 동안의 움직임
    (숨 period/4, 먹기 — 오른 팔뚝 위아래 period/3, 고개 period/2. 모두 period를 나눠 고리가 이어진다).
    허벅지는 식당 의자 앉는 면에, 발은 바닥에, 팔은 식탁 위판 위에 온다 (seat_fit)."""
    tilt, lift, arm = seat_fit(s)
    loc = _sit_raw(s, f, t, period, tilt, arm)
    if lift > 0:
        loc = world_move(s, loc, 'Spine1', [0, 0, lift * f])
    return loc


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

# ── 살아 있는 앉은 손님 (lively, 12/5 총괄 '복제처럼 같은 자세로 8분 정지') ─────────────────────────────────────────
# 앉음 바탕: 두 팔뚝을 식탁 위에 올려놓는다 (지금 sit은 팔 맞추기로 오른손이 식탁 위 허공에 떠 있다). 그 위에 먹기·대화·쉬기.
# 모든 고리는 t = 0과 t = period에서 바탕 자세(sit_table(f=1))와 같다 → 플러그인이 고리 경계에서 끊김 없이 바꾼다.
# 다리는 sit 그대로 둔다 (라이다 평면 0.33~0.405 m에는 정강이만 있다 — 동작을 바꿔도 라이다 점은 같다).
LIVELY_AMP = 0.5           # 동작 크기 (1 = 시안 A '뚜렷하게', 0.5 = B '잔잔하게')
TABLE_REST_Z = 0.78        # 식탁 위에 올린 손 목표 높이 (팔뚝 밑이 위판 0.727 위 1 cm 넘게 — 0.765면 1 cm 뚫음)
SIT_KINDS = ('eat', 'talk_l', 'talk_r', 'talk_f', 'rest')


def _bump(t: float, period: float, up: float, hold: float) -> float:
    """한 주기 안에서 0→1→0 (올림 up·머묾 hold·내림 up, 주기 비율). 주기 시작·끝은 0이다."""
    x = (t % period) / period
    if x < up:
        return 0.5 - 0.5 * np.cos(np.pi * x / up)
    if x < up + hold:
        return 1.0
    if x < 2 * up + hold:
        return 0.5 + 0.5 * np.cos(np.pi * (x - up - hold) / up)
    return 0.0


def _joint(s: Skel, loc, j: str) -> np.ndarray:
    return s.world(loc)[j][:3, 3]


def _place_arm(s: Skel, loc, sd: str, elbow, hand, f: float = 1.0):
    """위팔을 팔꿈치 목표 쪽으로, 아래팔을 손 목표 쪽으로 돌린다 (방향만 — 뼈 길이 그대로). f: 돌림 비율."""
    loc = aim(s, loc, f'UpperArm_{sd}', f'LowerArm_{sd}', np.asarray(elbow) - _joint(s, loc, f'UpperArm_{sd}'), f)
    return aim(s, loc, f'LowerArm_{sd}', f'Hand_{sd}', np.asarray(hand) - _joint(s, loc, f'LowerArm_{sd}'), f)


_LAT: Dict[str, float] = {}
SHOULDER_M = 0.171         # 남자 몸 앉은 어깨 반폭 [m] — 옆(y) 목표는 이 몸 기준 값이다


def _lat(s: Skel) -> float:
    """팔 옆(y) 목표 비율 = 이 몸 어깨 반폭 / 남자 어깨 반폭 (남자·할아버지 1.0, 어린이 0.67). 좁은 어깨에 남자 폭
    목표를 주면 팔꿈치가 옆으로 벌어져 옆 자리 아이와 닿았다 (12/5 섞은 손님 lively, t09 어린이 둘 0.3 cm)."""
    if s.path not in _LAT:
        _LAT[s.path] = round(abs(float(_joint(s, sit(s, 1.0, 0.0), "UpperArm_R")[1])) / SHOULDER_M, 2)   # 두 자리: 남자 1.00 그대로
    return _LAT[s.path]


def _side(s: Skel, loc, sd: str) -> float:
    """사람 왼쪽 +1·오른쪽 −1에 몸 어깨 비율(_lat)을 곱한 옆 목표 배율."""
    return float(np.sign(_joint(s, loc, f'UpperArm_{sd}')[1])) * _lat(s)


def _table_arms(s: Skel, loc, f: float = 1.0, right_hand=None, right_elbow=None, pull: float = 0.0):
    """두 팔뚝을 식탁 위에. pull 0~1: 손을 몸 쪽(식탁 가장자리)으로 끌어옴. right_*: 오른팔만 다른 목표."""
    for sd in ('L', 'R'):
        y = _side(s, loc, sd)
        elbow = (0.16 - 0.06 * pull, y * 0.24, 0.78)
        hand = (0.42 - 0.12 * pull, y * (0.10 - 0.05 * pull), TABLE_REST_Z + 0.04 * pull)   # 끌어올 때 조금 들어 위판 가장자리를 안 뚫게 (등 굽은 할머니 12/5)
        if sd == 'R' and right_hand is not None:
            hand = right_hand
            elbow = right_elbow if right_elbow is not None else elbow
        loc = _place_arm(s, loc, sd, elbow, hand, f)
    return loc


def sit_table(s: Skel, f: float = 1.0, t: float = 0.0, period: float = 12.0, lean_deg: float = 8.0):
    """lively 앉음 바탕: sit(다리·높이 그대로) + 상체 조금 앞으로 + 두 팔뚝을 식탁 위에. 숨(가슴 1.2°, period/4)만 움직인다.
    f 0 = 서 있음 ~ 1 = 앉음 (sit_down_t·stand_up_t)."""
    loc = sit(s, f, 0.0, period)
    loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(lean_deg + 1.2 * np.sin(2 * np.pi * t / (period / 4))) * f)
    return _table_arms(s, loc, f)


def sit_act(s: Skel, kind: str, t: float, period: float = 12.0, amp: float = LIVELY_AMP):
    """앉아서 하는 동작 한 바퀴 (period). kind:
    eat     4 s마다 오른손(숟가락)을 식탁에서 입 쪽으로 (amp 1 = 입, 0.5 = 가슴 높이), 손이 오를 때 고개를 조금 숙임
    talk_l·talk_r  옆 일행 쪽(사람 왼쪽·오른쪽)으로 상체 12°·고개 30° × amp 돌았다 돌아옴, 끄덕임, 오른손 작은 손짓
    talk_f  건너편 일행과: 돌지 않고 끄덕임·손짓만
    rest    등을 뒤로 기대고(-18° × amp) 손을 식탁 가장자리로 끌어왔다가 돌아옴, 천천히 둘러봄"""
    assert kind in SIT_KINDS, kind
    if kind == 'eat':
        b = _bump(t, period / 3, 0.18, 0.12) * amp
        loc = sit(s, 1.0, 0.0, period)
        loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(8 + 1.2 * np.sin(2 * np.pi * t / (period / 4)) + 4 * b))
        loc = world_rot(s, loc, 'Head', [0, 1, 0], np.radians(10 * b))
        y = _side(s, loc, 'R')
        mouth = _joint(s, loc, 'Head') + np.array([0.12, y * 0.04, -0.05])
        rest = np.array([0.42, y * 0.10, TABLE_REST_Z])
        hand = (1 - b) * rest + b * mouth
        elbow = (1 - b) * np.array([0.16, y * 0.24, 0.78]) + b * np.array([0.12, y * 0.26, 0.80])
        return _table_arms(s, loc, right_hand=hand, right_elbow=elbow)
    if kind == 'rest':
        r = _bump(t, period, 0.2, 0.6) * amp
        loc = sit(s, 1.0, 0.0, period)
        loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(8 + 1.2 * np.sin(2 * np.pi * t / (period / 4)) - 18 * r))
        loc = _table_arms(s, loc, pull=r)
        return world_rot(s, loc, 'Head', [0, 0, 1], np.radians(25) * r * np.sin(2 * np.pi * t / period))
    side = {'talk_l': 1.0, 'talk_r': -1.0, 'talk_f': 0.0}[kind]
    w = (0.5 - 0.5 * np.cos(2 * np.pi * t / period)) * amp
    loc = sit_table(s, 1.0, t, period)
    loc = world_rot(s, loc, 'Spine3', [0, 0, 1], np.radians(12) * side * w)
    loc = world_rot(s, loc, 'Head', [0, 0, 1], np.radians(30) * side * w)
    nod = np.sin(2 * np.pi * t / (period / 8)) * (0.5 - 0.5 * np.cos(2 * np.pi * t / period))
    loc = world_rot(s, loc, 'Head', [0, 1, 0], np.radians(5) * nod * amp * 2)
    g = _bump(t, period / 4, 0.2, 0.4) * amp
    y = _side(s, loc, 'R')
    wave = 0.03 * np.sin(2 * np.pi * t / (period / 16))
    return _table_arms(s, loc, right_hand=(0.42 - 0.02 * g, y * (0.10 - 0.06 * g), TABLE_REST_Z + (0.12 + wave) * g))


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
    return hide_bone(s, ground(s, loc), 'Cane', f)


def stoop(s: Skel, loc, deg: float = 10.0):
    """나이 든 사람의 굽은 등: 가슴을 앞으로 deg 숙이고 고개는 반만큼 든다 (앞을 보게). 발 높이는 그대로."""
    loc = world_rot(s, loc, 'Spine3', [0, 1, 0], np.radians(deg))
    return world_rot(s, loc, 'Head', [0, 1, 0], np.radians(-deg / 2))
