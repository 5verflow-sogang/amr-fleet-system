"""판 기록 재생 촬영의 계산 부분 (ROS·Gazebo 없이 시험한다). tools/replay/replay_video.sh가 쓴다.

판 기록:
  gt_poses.jsonl  줄마다 {"t", "robots": {id: [x, y, yaw, 위치 시각, z]}, "guests": {...}} 10 Hz (tools/harness/record_gt_poses.py)
  rosbag/         관제 토픽 (받은 벽시계 시각으로 남는다 → bag 안 /clock으로 시뮬레이션 시각에 맞춘다)
재생 시각 = 판의 시뮬레이션 시각 (gt의 t, 위치 시각과 같은 시계).
"""
from __future__ import annotations

import bisect
import json
import math
import re
import xml.etree.ElementTree as ET
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

# actor 플러그인(amr_guest_actor)의 몸 높이 띠: 서기 > -0.015 ≥ 앉기 ≥ -0.05 > 손 뻗기
SIT_Z = -0.015
REACH_Z = -0.05


# ---------------------------------------------------------------- 위치 기록
class Track:
    """한 물체의 시각별 자세. 위치 시각(메시지에 찍힌 시각)으로 보간한다."""

    def __init__(self):
        self.t: List[float] = []
        self.v: List[Tuple[float, float, float, float]] = []   # x, y, yaw, z

    def add(self, t: float, x: float, y: float, yaw: float, z: float):
        if self.t and t <= self.t[-1]:
            return      # 같은 위치 시각이 다시 들어오면(처리가 밀림) 앞 것만 쓴다
        self.t.append(t)
        self.v.append((x, y, yaw, z))

    def at(self, t: float) -> Optional[Tuple[float, float, float, float]]:
        """t의 자세. x·y·yaw는 앞뒤 표본 사이를 곧게 잇고, z는 앞 표본 값을 그대로 둔다 (손 뻗기·앉기 높이를 보간하면
        몸이 앉기 띠를 천천히 지나 actor가 잠깐 앉는다 — 판 노드는 0.05 s 안에 지나도록 빨리 바꾼다, handoff_story)."""
        if not self.t:
            return None
        i = bisect.bisect_right(self.t, t) - 1
        if i < 0:
            return self.v[0]
        if i >= len(self.t) - 1:
            return self.v[-1]
        (xa, ya, wa, za), (xb, yb, wb, _) = self.v[i], self.v[i + 1]
        k = (t - self.t[i]) / (self.t[i + 1] - self.t[i])
        dw = math.atan2(math.sin(wb - wa), math.cos(wb - wa))
        return xa + (xb - xa) * k, ya + (yb - ya) * k, wa + dw * k, za


def load_gt(lines: Iterable[str]) -> Tuple[Dict[str, Track], Dict[str, Track], float, float]:
    """gt_poses 줄들 → (로봇 궤적, 손님 궤적, 첫 시각, 끝 시각). 끊긴 마지막 줄은 버린다."""
    robots: Dict[str, Track] = {}
    guests: Dict[str, Track] = {}
    t0 = t1 = None
    for line in lines:
        line = line.strip()
        if not line:
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        t0 = row['t'] if t0 is None else t0
        t1 = row['t']
        for key, out in (('robots', robots), ('guests', guests)):
            for oid, v in row.get(key, {}).items():
                z = v[4] if len(v) > 4 else 0.0
                out.setdefault(oid, Track()).add(v[3], v[0], v[1], v[2], z)
    if t0 is None:
        raise ValueError('gt_poses에 줄이 없다')
    return robots, guests, t0, t1


def seat_yaws(routines: dict) -> Dict[str, Tuple[float, Tuple[float, float]]]:
    """손님 일과 파일(guest_routines_*.yaml을 읽은 dict) → {손님 id: (앉은 yaw, 의자 xy)}.
    yaw = atan2(seat − at): 통로(at)에서 의자(seat) 쪽 = 테이블 모서리에 바로 앉아 건너편을 본다 (4인석 구석 의자는
    테이블 가운데와 약 30° 어긋나지만 사람은 가운데가 아니라 앞을 본다). 시작 자리(start)가 places에 있는 손님만."""
    places = routines.get('places') or {}
    out = {}
    for g in routines.get('guests') or []:
        p = places.get(g.get('start'))
        if not p or 'seat' not in p or 'at' not in p:
            continue
        (ax, ay), (sx, sy) = p['at'][:2], p['seat'][:2]
        out[g['id']] = (math.atan2(sy - ay, sx - ax), (sx, sy))
    return out


def face_seated(track: Track, yaw: float, seat: Tuple[float, float], radius: float = 0.5) -> int:
    """앉아 있는(z가 앉기·손 뻗기 띠) 동안 의자 radius [m] 안이면 yaw를 앉은 방향으로 바꾼다. 바꾼 표본 수.
    판 시작부터 앉아 있던 일행이 spawn yaw(0)·몸 방향 흔들림으로 테이블을 등지던 것 (12/5 총괄)."""
    n = 0
    for i, (x, y, _, z) in enumerate(track.v):
        if z <= SIT_Z and math.hypot(x - seat[0], y - seat[1]) <= radius:
            track.v[i] = (x, y, yaw, z)
            n += 1
    return n


def z_bands(track: Track) -> List[Tuple[str, float, float]]:
    """z 기록을 actor 높이 띠 구간 [(띠, 시작, 끝)]으로 (10 Hz로 손 뻗기·앉기가 되살아나는지 보는 데 쓴다)."""
    def band(z):
        return 'stand' if z > SIT_Z else ('sit' if z >= REACH_Z else 'reach')
    out = []
    for t, (_, _, _, z) in zip(track.t, track.v):
        b = band(z)
        if out and out[-1][0] == b:
            out[-1] = (b, out[-1][1], t)
        else:
            if out:
                out[-1] = (out[-1][0], out[-1][1], t)
            out.append((b, t, t))
    return out


# ---------------------------------------------------------------- bag 시각
class ClockMap:
    """bag이 받은 벽시계 시각(ns) → 판의 시뮬레이션 시각(s). bag 안 /clock 표본 사이를 곧게 잇는다."""

    def __init__(self, pairs: Sequence[Tuple[int, float]]):
        pairs = sorted(pairs)
        if not pairs:
            raise ValueError('bag에 /clock이 없다 — 시뮬레이션 시각을 알 수 없다')
        self.w = [p[0] for p in pairs]
        self.s = [p[1] for p in pairs]

    def sim(self, wall_ns: int) -> float:
        i = bisect.bisect_right(self.w, wall_ns) - 1
        if i < 0:
            return self.s[0]
        if i >= len(self.w) - 1:
            return self.s[-1]
        k = (wall_ns - self.w[i]) / max(self.w[i + 1] - self.w[i], 1)
        return self.s[i] + (self.s[i + 1] - self.s[i]) * k


REPLAY_TOPICS = re.compile(r'^(/fleet/(task_status|robot_states|task_table|task_assignments|handoff_done|events)'
                           r'|/amr_\d\d/stop_reason)$')


# ---------------------------------------------------------------- 카메라
def look_at(cam: Sequence[float], target: Sequence[float]) -> Tuple[float, float, float]:
    """카메라 자리에서 target을 보는 roll, pitch, yaw (Gazebo 카메라는 +x를 본다)."""
    dx, dy, dz = (target[i] - cam[i] for i in range(3))
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    return 0.0, pitch, yaw


def camera_model(name: str, pose: Sequence[float], fov: float, width: int, height: int, fps: float,
                 topic: str) -> str:
    """보이지 않는 static 모델 + 카메라 하나 (재생 중에 /world/<w>/create로 넣는다)."""
    x, y, z, r, p, w = pose
    return (f'<sdf version="1.8"><model name="{name}"><static>true</static>'
            f'<pose>{x:.4f} {y:.4f} {z:.4f} {r:.5f} {p:.5f} {w:.5f}</pose><link name="link">'
            f'<sensor name="cam" type="camera"><always_on>true</always_on><update_rate>{fps}</update_rate>'
            f'<topic>{topic}</topic><camera><horizontal_fov>{fov:.5f}</horizontal_fov>'
            f'<image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>'
            '<clip><near>0.05</near><far>80</far></clip></camera></sensor></link></model></sdf>')


# ---------------------------------------------------------------- 걸음 계획
def times(t_from: float, t_to: float, step: float) -> List[float]:
    """t_from부터 step 간격으로 t_to까지 (끝 포함, 어긋남이 쌓이지 않게 곱으로 센다)."""
    n = int(math.floor((t_to - t_from) / step + 1e-9))
    return [t_from + k * step for k in range(n + 1)]


def steps_to(t: float, origin: float, dt: float, done: int) -> int:
    """재생 월드가 이미 done번 반복했을 때 판 시각 t(재생 0초 = origin)까지 더 돌릴 반복 수.
    누적 시각을 반올림하므로 30 fps·dt 1 ms에서 33·34·33...이 되고 끝에 어긋남이 쌓이지 않는다."""
    return max(0, round((t - origin) / dt) - done)


# ---------------------------------------------------------------- 로봇 모델
def static_robot(sdf_text: str, name: str, pose: Optional[Sequence[float]] = None) -> str:
    """xacro → ign sdf로 만든 로봇 SDF → 재생용 <model>: 센서·플러그인을 빼고 static으로 (겉모습·링크 이름은 그대로,
    상태 표시 플러그인이 canonical 링크에 판을 붙이고 주고받기 플러그인이 모델 자세를 읽는다)."""
    root = ET.fromstring(sdf_text)
    model = root.find('model') if root.tag == 'sdf' else root
    if model is None:
        raise ValueError('SDF에 model이 없다')
    model.set('name', name)
    for parent in list(model.iter()):
        for child in list(parent):
            if child.tag in ('plugin', 'sensor'):
                parent.remove(child)
    for tag in ('static',) + (('pose',) if pose is not None else ()):
        for old in model.findall(tag):
            model.remove(old)
    st = ET.Element('static')
    st.text = 'true'
    model.insert(0, st)
    if pose is not None:
        pe = ET.Element('pose')
        pe.text = ' '.join(f'{v:.4f}' for v in pose)
        model.insert(1, pe)
    return ET.tostring(model, encoding='unicode')


# ---------------------------------------------------------------- 자세 묶음
def quat(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def pose_vector(poses: Dict[str, Tuple[float, float, float, float]]) -> str:
    """{이름: (x, y, yaw, z)} → set_pose_vector 요청 글 (ignition.msgs.Pose_V)."""
    items = []
    for name in sorted(poses):
        x, y, yaw, z = poses[name]
        qx, qy, qz, qw = quat(0.0, 0.0, yaw)
        items.append(f'{{name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
                     f'orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}}}')
    return 'pose: [' + ', '.join(items) + ']'
