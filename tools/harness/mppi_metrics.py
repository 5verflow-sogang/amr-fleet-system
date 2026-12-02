#!/usr/bin/env python3
"""식당 MPPI 측정(restaurant_soak_mppi) 실행 하나에서 MPPI 다음 단계 결정에 쓸 숫자를 뽑는다.

    python3 mppi_metrics.py <run_dir> [--map restaurant_gt.yaml] [--out <run_dir>/mppi_metrics.json]

<run_dir>/rosbag과 <run_dir>/logs/stack.log를 읽는다. 로봇마다:
  (a) 평활기: cmd_vel_controller(MPPI 출력, 평활 전)와 바로 뒤 cmd_vel_nav(평활 후)의 선속도·각속도 차이,
      잘린 비율, MPPI가 가속 한계(평활기 max_accel 1.0 m/s², 회전 3.2 rad/s²)를 넘게 요청한 비율
  (b) 주행 속도: ground_truth/odom 속력의 최고·p95·움직일 때 평균, 명령 단계별(평활 전·후·최종) 최고 선속도
      - 느린 원인이 MPPI 요청인지, 평활기인지, 안전 노드(cmd_vel)인지 가른다
  (c) 다른 로봇 상자 어긋남: fleet_peer_layer와 같은 방식(/fleet/robot_states 2 Hz를 마지막 두 상태 속도로 최대 1 s
      외삽)으로 그린 상자 중심이 실제 위치(ground_truth/odom)에서 얼마나 떨어졌나 p50/p95/최대. 상태 자체의 위치
      오차(상태 시각 기준 = 위치추정 오차)도 따로 낸다
  (d) 최소 간격: 로봇끼리(서빙 로봇 몸 사각형 사이, 정답 위치), 정적 장애물(정답 지도 점유 칸과 몸 사각형 사이)
  (e) 안전 정지: stack.log 안전 노드 단계 로그로 CRITICAL 시간을 원인별(정적 장애물·로봇끼리·그 밖)로 나누고, 진행 실패
      ("Failed to make progress")·복구 행동(behavior_server "Running …") 횟수, 정지가 몰린 자리를 낸다.
      정적 장애물 때문의 정지는 0이어야 한다 (바깥 층이 먼저 비켜야 함, 12/2: 정지 90 %가 매장 픽업 자리)
  (f) 갇힘 K1: stop_reason(amr_safety escape 노드의 정지 이유)이 갇힘 단계(RECOVERING·BLOCKED)에 있던 시간 합·최장, 넘기기 횟수,
      대기(WAIT_ZONE·WAIT_ROBOT·WAIT_GUEST) 시간은 따로 (stop_reasons.py). stop_reason이 없는 옛 bag이면 빈칸
그리고 stack.log의 "Control loop missed its desired rate" 경고 횟수(로봇별)를 센다.

시각: 명령(Twist)은 header가 없어 bag 수신 시각을 bag 안 /clock으로 시뮬레이션 시각에 맞춘다. 정답 위치·상태는 header.stamp.
지도 좌표 = 월드 좌표다 (식당 map_origin_in_world [0, 0, 0]). 다르면 --map-origin.
ROS 없이 도는 계산(아래 함수들)은 tests/test_mppi_metrics.py가 가짜 데이터로 본다. bag 읽기만 rosbag2_py가 필요하다.
"""

import argparse
import bisect
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stop_reasons  # noqa: E402

# 서빙 로봇 몸 반길이·반폭 [m] (amr_bringup nav2_profile.py _RESTAURANT_HALF_LENGTH/WIDTH와 같다)
HALF_LENGTH = 0.565 / 2
HALF_WIDTH = 0.537 / 2
# nav2_params.yaml velocity_smoother max_accel (선속도, 회전)
MAX_ACCEL = 1.0
MAX_ANG_ACCEL = 3.2
# 평활 전·후 명령이 이보다 다르면 "잘렸다"로 센다 (부동소수 잡음 무시)
CLIP_TOL_V = 0.01
CLIP_TOL_W = 0.02
# 평활 후 명령의 짝(바로 앞 평활 전 명령)으로 인정하는 최대 시간 차 [s]. 컨트롤러 20 Hz의 4주기.
# 이보다 멀면 복구 행동·평활기 감속 꼬리(velocity_timeout)라 짝 없음으로 뺀다
PAIR_MAX_DT = 0.2
# 같은 로봇 연속 명령 사이로 가속을 셀 최대 간격 [s] (그보다 길면 컨트롤러가 쉬었다 다시 시작한 것)
ACCEL_MAX_DT = 0.2
MOVING_SPEED = 0.05
# fleet_peer_layer (nav2_params.yaml fleet_peer_layer timeout·max_extrapolation, fleet_peers.hpp max_speed)
PEER_TIMEOUT = 2.0
PEER_MAX_EXTRAP = 1.0
PEER_MAX_SPEED = 2.0
PEER_MAX_VEL_DT = 2.0
# 상자 어긋남·간격을 볼 주기 [s] (local costmap 갱신 5 Hz)
SAMPLE_DT = 0.2

ROBOT_TOPIC = re.compile(r'^/(amr_\d\d)/(cmd_vel_controller|cmd_vel_nav|cmd_vel|ground_truth/odom|stop_reason)$')
MISSED_RATE = 'Control loop missed its desired rate'
# (e) 정지 원인: 안전 노드 단계 로그·진행 실패·복구 행동 (stack.log, 벽시계 시각)
SAFETY_LOG = re.compile(r'\[(\d+\.\d+)\] \[(amr_\d\d)\.safety\]: (NORMAL|WARNING|CRITICAL|ESTOP)\b(.*)')
PROGRESS_LOG = re.compile(r'\[(\d+\.\d+)\] \[(amr_\d\d)\.controller_server\]: Failed to make progress')
ANY_STAMP = re.compile(r'\] \[(\d+\.\d+)\] \[')
RECOVERY_LOG = re.compile(r'\[(\d+\.\d+)\] \[(amr_\d\d)\.behavior_server\]: Running (spin|backup|wait|drive_on_heading|assisted_teleop)\b')
# 정지 원인 가르기: 다른 로봇 중심이 이 안이면 '로봇끼리', 아니고 몸에서 정적 장애물이 이 안이면 '정적' [m].
# 1.3 = 두 몸 외접(0.39 × 2) + 0.5 여유. 0.35 = 안전 앞 띠 0.3 + 지도 칸 0.05 (12/2 픽업 자리 정지가 몸 앞 0.25 m)
STOP_ROBOT_NEAR = 1.3
STOP_STATIC_NEAR = 0.35
# 정지가 몰린 자리를 묶는 칸 [m]
STOP_SPOT_CELL = 0.5
LOGGER_ROBOT = re.compile(r'\b(amr_\d\d)[./]')


# ---------------- 공통 계산 (ROS 없음) ----------------

def percentile(values, q):
    """선형 보간 백분위 (numpy.percentile 기본과 같다). 빈 목록이면 None."""
    if not values:
        return None
    s = sorted(values)
    k = (len(s) - 1) * q / 100.0
    lo = math.floor(k)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def stats(values):
    return {'n': len(values), 'p50': percentile(values, 50), 'p95': percentile(values, 95),
            'max': max(values) if values else None,
            'mean': sum(values) / len(values) if values else None}


class ClockMap:
    """bag 수신 시각(벽시계 s) → 시뮬레이션 시각(s). /clock 표본 사이를 선형 보간, 양끝은 기울기 1로 늘인다."""

    def __init__(self, samples):
        pts = sorted(samples)
        self.wall = [p[0] for p in pts]
        self.sim = [p[1] for p in pts]

    def __call__(self, wall):
        if not self.wall:
            return wall
        i = bisect.bisect_right(self.wall, wall)
        if i == 0:
            return self.sim[0] - (self.wall[0] - wall)
        if i == len(self.wall):
            return self.sim[-1] + (wall - self.wall[-1])
        w0, w1, s0, s1 = self.wall[i - 1], self.wall[i], self.sim[i - 1], self.sim[i]
        return s0 if w1 == w0 else s0 + (s1 - s0) * (wall - w0) / (w1 - w0)


def last_before(series, t, max_dt=None, ts=None):
    """시각 순 [(t, ...)]에서 t 이전(같은 시각 포함) 마지막 항목. max_dt보다 오래됐으면 None.

    ts: 미리 뽑은 시각 목록 (여러 번 부를 때 넘기면 매번 목록을 다시 만들지 않는다)."""
    i = bisect.bisect_right(ts if ts is not None else [s[0] for s in series], t) - 1
    if i < 0 or (max_dt is not None and t - series[i][0] > max_dt):
        return None
    return series[i]


def interp_pose(series, t, ts=None):
    """시각 순 [(t, x, y, yaw)]를 t에서 선형 보간한 (x, y, yaw). 범위 밖이면 None. ts는 last_before와 같다."""
    ts = ts if ts is not None else [s[0] for s in series]
    i = bisect.bisect_left(ts, t)
    if i < len(ts) and ts[i] == t:
        return series[i][1:]
    if i == 0 or i == len(ts):
        return None
    a, b = series[i - 1], series[i]
    r = (t - a[0]) / (b[0] - a[0])
    dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    return a[1] + (b[1] - a[1]) * r, a[2] + (b[2] - a[2]) * r, a[3] + dyaw * r


def thin(series, dt):
    """시각 순 목록을 dt 간격 이상으로 솎는다 (첫 항목부터)."""
    out = []
    for item in series:
        if not out or item[0] - out[-1][0] >= dt:
            out.append(item)
    return out


def yaw_of(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


# ---------------- (a) 평활기 ----------------

def smoother_stats(controller, nav, max_accel=MAX_ACCEL, max_ang_accel=MAX_ANG_ACCEL):
    """controller·nav = 시각 순 [(t, v, w)]. 평활 후 명령마다 바로 앞 평활 전 명령과 비교한다."""
    dv, dw, clipped, unpaired = [], [], 0, 0
    cts = [c[0] for c in controller]
    for t, v, w in nav:
        pair = last_before(controller, t, PAIR_MAX_DT, cts)
        if pair is None:
            unpaired += 1
            continue
        ev, ew = abs(pair[1] - v), abs(pair[2] - w)
        dv.append(ev)
        dw.append(ew)
        clipped += ev > CLIP_TOL_V or ew > CLIP_TOL_W
    acc, ang_acc, over, ang_over = [], [], 0, 0
    for (t0, v0, w0), (t1, v1, w1) in zip(controller, controller[1:]):
        dt = t1 - t0
        if dt <= 0 or dt > ACCEL_MAX_DT:
            continue
        a, aw = abs(v1 - v0) / dt, abs(w1 - w0) / dt
        acc.append(a)
        ang_acc.append(aw)
        over += a > max_accel + 1e-9
        ang_over += aw > max_ang_accel + 1e-9
    paired = len(dv)
    return {
        'controller_msgs': len(controller), 'nav_msgs': len(nav), 'paired': paired, 'unpaired': unpaired,
        'clipped_ratio': clipped / paired if paired else None,
        'abs_dv': stats(dv), 'abs_dw': stats(dw),
        'accel_steps': len(acc),
        'accel_over_ratio': over / len(acc) if acc else None,
        'ang_accel_over_ratio': ang_over / len(ang_acc) if ang_acc else None,
        'requested_accel': stats(acc), 'requested_ang_accel': stats(ang_acc),
    }


# ---------------- (b) 주행 속도 ----------------

def speed_stats(gt_speeds, cmds):
    """gt_speeds = [속력]. cmds = {'controller': [(t, v, w)], 'nav': ..., 'cmd_vel': ...} 단계별 명령."""
    moving = [s for s in gt_speeds if s >= MOVING_SPEED]
    out = {
        'gt_max': max(gt_speeds) if gt_speeds else None,
        'gt_p95': percentile(gt_speeds, 95),
        'gt_mean_moving': sum(moving) / len(moving) if moving else None,
        'moving_ratio': len(moving) / len(gt_speeds) if gt_speeds else None,
    }
    for name, series in cmds.items():
        vs = [c[1] for c in series]
        out[f'{name}_v_max'] = max(vs) if vs else None
        out[f'{name}_v_p95'] = percentile([v for v in vs if v > MOVING_SPEED], 95)
    return out


# ---------------- (c) 다른 로봇 상자 어긋남 ----------------

class PeerTracker:
    """amr_nav2_plugins fleet_peers.hpp PeerTracker를 그대로 옮겼다 (속도 = 마지막 두 상태 차분, 최대 1 s 외삽)."""

    def __init__(self):
        self.peers = {}

    def update(self, rid, t, x, y):
        p = self.peers.get(rid)
        if p is None:
            self.peers[rid] = (t, x, y, 0.0, 0.0)
            return
        dt = t - p[0]
        if dt <= 0:
            return
        vx = vy = 0.0
        if dt <= PEER_MAX_VEL_DT:
            vx, vy = (x - p[1]) / dt, (y - p[2]) / dt
            speed = math.hypot(vx, vy)
            if speed > PEER_MAX_SPEED:
                vx, vy = vx * PEER_MAX_SPEED / speed, vy * PEER_MAX_SPEED / speed
        self.peers[rid] = (t, x, y, vx, vy)

    def predict(self, rid, now):
        p = self.peers.get(rid)
        if p is None or now - p[0] > PEER_TIMEOUT:
            return None
        dt = min(max(now - p[0], 0.0), PEER_MAX_EXTRAP)
        return p[1] + p[3] * dt, p[2] + p[4] * dt


def peer_box_errors(states, gt, sample_dt=SAMPLE_DT):
    """states = 시각 순 [(도착 시각, 상태 시각, robot_id, x, y)], gt = {robot_id: [(t, x, y, yaw)]}.

    반환 {robot_id: {'state_error': [...], 'box_error': [...]}}.
    state_error = 상태 위치 - 상태 시각의 실제 위치 (위치추정 오차 + TF 지연).
    box_error = sample_dt마다, 그때까지 도착한 상태로 fleet_peer_layer처럼 외삽한 중심 - 그 시각 실제 위치.
    """
    out = {rid: {'state_error': [], 'box_error': []} for rid in gt}
    gts = {rid: [g[0] for g in series] for rid, series in gt.items()}
    for _, stamp, rid, x, y in states:
        if rid in gt:
            p = interp_pose(gt[rid], stamp, gts[rid])
            if p is not None:
                out[rid]['state_error'].append(math.hypot(x - p[0], y - p[1]))
    if not states:
        return out
    tracker = PeerTracker()
    arrivals = sorted(states, key=lambda s: s[0])
    t, end, i = arrivals[0][0], max(s[0] for s in arrivals), 0
    while t <= end:
        while i < len(arrivals) and arrivals[i][0] <= t:
            _, stamp, rid, x, y = arrivals[i]
            tracker.update(rid, stamp, x, y)
            i += 1
        for rid in gt:
            pred = tracker.predict(rid, t)
            real = interp_pose(gt[rid], t, gts[rid])
            if pred is not None and real is not None:
                out[rid]['box_error'].append(math.hypot(pred[0] - real[0], pred[1] - real[1]))
        t += sample_dt
    return out


# ---------------- (d) 최소 간격 ----------------

def body_corners(x, y, yaw, hl=HALF_LENGTH, hw=HALF_WIDTH):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def _point_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    L = ax * ax + ay * ay
    r = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / L))
    return math.hypot(p[0] - a[0] - r * ax, p[1] - a[1] - r * ay)


def _inside(p, poly):
    """볼록 다각형(꼭짓점 순서 일정) 안인가."""
    sign = 0
    for a, b in zip(poly, poly[1:] + poly[:1]):
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if cross != 0:
            if sign == 0:
                sign = 1 if cross > 0 else -1
            elif (cross > 0) != (sign > 0):
                return False
    return True


def rect_gap(a, b):
    """두 몸 사각형(body_corners) 사이 최소 거리. 겹치면 0."""
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b):
        return 0.0
    edges = lambda poly: list(zip(poly, poly[1:] + poly[:1]))  # noqa: E731
    return min(min(_point_segment(p, *e) for p in a for e in edges(b)),
               min(_point_segment(p, *e) for p in b for e in edges(a)))


def point_body_gap(px, py, x, y, yaw, hl=HALF_LENGTH, hw=HALF_WIDTH):
    """점(장애물 칸 중심)과 몸 사각형 사이 거리. 몸 안이면 0."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - x, py - y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    return math.hypot(max(abs(lx) - hl, 0.0), max(abs(ly) - hw, 0.0))


def robot_gaps(gt, sample_dt=SAMPLE_DT):
    """로봇 쌍마다 정답 위치 몸 사각형 사이 최소 간격 {('amr_01', 'amr_02'): {'min', 't'}}."""
    ids = sorted(gt)
    if len(ids) < 2:
        return {}
    t0 = max(gt[r][0][0] for r in ids)
    t1 = min(gt[r][-1][0] for r in ids)
    gts = {r: [g[0] for g in gt[r]] for r in ids}
    out = {}
    t = t0
    while t <= t1:
        poses = {r: interp_pose(gt[r], t, gts[r]) for r in ids}
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                if poses[a] is None or poses[b] is None:
                    continue
                g = rect_gap(body_corners(*poses[a]), body_corners(*poses[b]))
                if (a, b) not in out or g < out[(a, b)]['min']:
                    out[(a, b)] = {'min': g, 't': t}
        t += sample_dt
    return out


def static_gap(poses, occupied, search=1.0, bucket=0.5):
    """poses = [(t, x, y, yaw)], occupied = [(x, y)] 점유 칸 중심. 몸 사각형과 가장 가까운 칸 {'min', 't', 'x', 'y'}.

    search: 몸 외접 반지름 밖 이 거리 안의 칸만 본다 (그보다 멀면 "가장 가까운 간격"에 들 일이 없다). 없으면 None.
    """
    if not poses or not occupied:
        return None
    r = search + math.hypot(HALF_LENGTH, HALF_WIDTH)
    grid = {}
    for ox, oy in occupied:
        grid.setdefault((math.floor(ox / bucket), math.floor(oy / bucket)), []).append((ox, oy))
    n = math.ceil(r / bucket)
    best = None
    for t, x, y, yaw in poses:
        gx, gy = math.floor(x / bucket), math.floor(y / bucket)
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                for ox, oy in grid.get((gx + i, gy + j), ()):
                    g = point_body_gap(ox, oy, x, y, yaw)
                    if g <= search and (best is None or g < best['min']):
                        best = {'min': g, 't': t, 'x': x, 'y': y}
    return best


def read_pgm(path):
    """P5(바이너리) 또는 P2 PGM → (너비, 높이, 값 목록, 최댓값). 주석(#) 줄 허용."""
    data = Path(path).read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b'P5':
        pixels = list(data[i + 1:i + 1 + w * h])
    elif magic == b'P2':
        pixels = [int(v) for v in data[i:].split()][:w * h]
    else:
        raise ValueError(f'{path}: PGM(P5·P2)만 읽는다 ({magic!r})')
    return w, h, pixels, maxval


def occupied_cells(map_yaml, origin_in_world=(0.0, 0.0)):
    """map_server yaml(trinary·scale) → 점유 칸 중 가장자리(상하좌우 이웃에 빈 칸이 있는) 칸 중심 월드 좌표 목록.

    바깥에 있는 몸과 가장 가까운 점유 칸은 언제나 가장자리라 안쪽 칸은 뺀다 (계산량). 이미지 첫 줄이 지도 위쪽(y 최대)이다."""
    import yaml
    meta = yaml.safe_load(Path(map_yaml).read_text(encoding='utf-8'))
    w, h, pixels, maxval = read_pgm(Path(map_yaml).parent / meta['image'])
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    thresh, negate = float(meta.get('occupied_thresh', 0.65)), int(meta.get('negate', 0))

    def occ(row, col):
        if not (0 <= row < h and 0 <= col < w):
            return False
        p = pixels[row * w + col] / maxval
        return (p if negate else 1.0 - p) > thresh

    cells = []
    for row in range(h):
        for col in range(w):
            if occ(row, col) and not all(occ(row + dr, col + dc) for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1))):
                cells.append((origin_in_world[0] + ox + (col + 0.5) * res,
                              origin_in_world[1] + oy + (h - row - 0.5) * res))
    return cells


# ---------------- 제어 주기 놓침 ----------------

def count_missed_rate(lines):
    """launch 로그 줄들에서 "Control loop missed its desired rate" 경고를 센다 {'total', 'by_robot'}.

    로거 이름(amr_01.controller_server 등)에서 로봇을 가른다. 못 가르면 'unknown'.
    """
    by_robot = {}
    for line in lines:
        if MISSED_RATE not in line:
            continue
        m = LOGGER_ROBOT.search(line)
        key = m.group(1) if m else 'unknown'
        by_robot[key] = by_robot.get(key, 0) + 1
    return {'total': sum(by_robot.values()), 'by_robot': dict(sorted(by_robot.items()))}


def parse_stop_log(lines):
    """stack.log 줄들 → {'safety': {rid: [(벽시계, 단계, 내용)]}, 'progress_fail': {rid: [벽시계]},
    'recovery': {rid: [(벽시계, 이름)]}, 'end': 로그 마지막 벽시계(아무 노드)}. 끝까지 CRITICAL인 구간은 'end'에서 닫는다."""
    out = {'safety': {}, 'progress_fail': {}, 'recovery': {}, 'end': None}
    for line in lines:
        m = ANY_STAMP.search(line)
        if m:
            wall = float(m.group(1))
            out['end'] = wall if out['end'] is None else max(out['end'], wall)
        for pat, key in ((SAFETY_LOG, 'safety'), (PROGRESS_LOG, 'progress_fail'), (RECOVERY_LOG, 'recovery')):
            m = pat.search(line)
            if not m:
                continue
            wall, rid = float(m.group(1)), m.group(2)
            if key == 'safety':
                out[key].setdefault(rid, []).append((wall, m.group(3), m.group(4).strip(' :')))
            elif key == 'recovery':
                out[key].setdefault(rid, []).append((wall, m.group(3)))
            else:
                out[key].setdefault(rid, []).append(wall)
            break
    return out


def critical_episodes(events, end):
    """안전 단계 바뀜 [(시각, 단계, 내용)] → CRITICAL 구간 [(시작, 끝, 내용)]. 같은 단계가 다시 찍혀도 이어 본다."""
    eps, start, detail = [], None, ''
    for t, level, text in sorted(events):
        if level == 'CRITICAL' and start is None:
            start, detail = t, text
        elif level != 'CRITICAL' and start is not None:
            eps.append((start, t, detail))
            start = None
    if start is not None and end is not None and end > start:
        eps.append((start, end, detail))
    return eps


# 안전 노드가 움직이는 물체(추적 트랙)로 세운 정지: 사람(손님). 정적 장애물 옆이어도 정적으로 세지 않는다
# (12/3 integ3peak: 5호가 손님 track 521 TTC로 선 6.6 s가 카운터 옆이라 '정적'으로 잡혔다)
MOVING_STOP = re.compile(r'TTC|움직이는|track \d+')


def classify_stop(rid, t, gt, occupied, detail=''):
    """정지 시각 t(시뮬)에 로봇 위치로 원인 가르기 → ('robot'|'static'|'other', x, y). 위치를 모르면 ('unknown', None, None).
    detail(안전 노드 정지 이유)이 움직이는 물체면 다른 로봇이 가깝지 않은 한 'other'(손님)."""
    pose = interp_pose(gt.get(rid, []), t) or (last_before(gt.get(rid, []), t) or (None,) * 4)[1:]
    if pose[0] is None:
        return 'unknown', None, None
    x, y, yaw = pose
    moving = bool(MOVING_STOP.search(detail or ''))
    for other, series in gt.items():
        if other == rid:
            continue
        q = interp_pose(series, t) or (last_before(series, t) or (None,) * 4)[1:]
        if q[0] is not None and math.hypot(q[0] - x, q[1] - y) < STOP_ROBOT_NEAR:
            return 'robot', x, y
    if not moving and occupied and static_gap([(t, x, y, yaw)], occupied, search=STOP_STATIC_NEAR):
        return 'static', x, y
    return 'other', x, y


def stop_breakdown(log, gt, to_sim, occupied=None, window_start=None):
    """(e) 로봇별 안전 정지(CRITICAL) 시간을 원인별로, 진행 실패·복구 횟수, 정지가 몰린 자리. 시간은 시뮬레이션 초.
    window_start(시뮬 s)보다 앞은 자른다: 띄우는 중 scan이 오기 전 정지(scan 끊김)는 측정 구간 밖이다
    (12/3 integ1: 시작 전 3·4호 29 s가 '위치 모름'으로 잡혔다)."""
    robots, spots = {}, {}
    for rid in sorted(set(log['safety']) | set(log['progress_fail']) | set(log['recovery'])):
        by_cause = {}
        for start, end, detail in critical_episodes(log['safety'].get(rid, []), log['end']):
            t0, t1 = to_sim(start), to_sim(end)
            if window_start is not None:
                if t1 <= window_start:
                    continue
                t0 = max(t0, window_start)
            cause, x, y = classify_stop(rid, t0, gt, occupied, detail)
            c = by_cause.setdefault(cause, {'count': 0, 'time': 0.0})
            c['count'] += 1
            c['time'] += t1 - t0
            if x is not None:
                key = (cause, round(x / STOP_SPOT_CELL) * STOP_SPOT_CELL, round(y / STOP_SPOT_CELL) * STOP_SPOT_CELL)
                spot = spots.setdefault(key, {'time': 0.0, 'count': 0, 'robots': set()})
                spot['time'] += t1 - t0
                spot['count'] += 1
                spot['robots'].add(rid)
        rec = {}
        for _, name in log['recovery'].get(rid, []):
            rec[name] = rec.get(name, 0) + 1
        robots[rid] = {
            'critical_time': sum(c['time'] for c in by_cause.values()),
            'by_cause': by_cause,
            'progress_fail': len(log['progress_fail'].get(rid, [])),
            'recovery': rec,
        }
    total = {}
    for r in robots.values():
        for cause, c in r['by_cause'].items():
            tc = total.setdefault(cause, {'count': 0, 'time': 0.0})
            tc['count'] += c['count']
            tc['time'] += c['time']
    top = sorted(spots.items(), key=lambda kv: -kv[1]['time'])[:5]
    return {
        'robots': robots,
        'by_cause': total,
        'top_spots': [{'cause': k[0], 'x': k[1], 'y': k[2], 'time': v['time'], 'count': v['count'],
                       'robots': sorted(v['robots'])} for k, v in top],
    }


# ---------------- 합치기 ----------------

def summarize(data, occupied=None):
    """data = read_bag() 모양: {'cmd': {rid: {'controller'|'nav'|'cmd_vel': [(t, v, w)]}},
    'gt': {rid: [(t, x, y, yaw)]}, 'gt_speed': {rid: [속력]}, 'states': [(도착, 상태 시각, rid, x, y)]}."""
    robots = sorted(set(data['gt']) | set(data['cmd']))
    peer = peer_box_errors(data['states'], data['gt'])
    per_robot = {}
    for rid in robots:
        cmd = data['cmd'].get(rid, {})
        ctrl, nav, out = cmd.get('controller', []), cmd.get('nav', []), cmd.get('cmd_vel', [])
        gt = data['gt'].get(rid, [])
        per_robot[rid] = {
            'smoother': smoother_stats(ctrl, nav),
            'speed': speed_stats(data['gt_speed'].get(rid, []), {'controller': ctrl, 'nav': nav, 'cmd_vel': out}),
            'peer_state_error': stats(peer.get(rid, {}).get('state_error', [])),
            'peer_box_error': stats(peer.get(rid, {}).get('box_error', [])),
            'static_gap': static_gap(thin(gt, SAMPLE_DT), occupied) if occupied else None,
        }
    reasons = data.get('stop_reason') or {}
    if reasons:
        end_t = max((s[-1][0] for s in data['gt'].values() if s), default=None)
        if end_t is None and data.get('clock'):
            end_t = data['clock'][-1][1]
        for rid in robots:
            per_robot[rid]['k1'] = stop_reasons.k1(reasons.get(rid, []), end_t)
    all_box = [e for r in peer.values() for e in r['box_error']]
    all_state = [e for r in peer.values() for e in r['state_error']]
    gaps = robot_gaps(data['gt'])
    closest = min(gaps.items(), key=lambda kv: kv[1]['min']) if gaps else None
    return {
        'robots': per_robot,
        'peer_box_error_all': stats(all_box),
        'peer_state_error_all': stats(all_state),
        'robot_gaps': {f'{a}-{b}': v for (a, b), v in sorted(gaps.items())},
        'closest_pair': {'pair': f'{closest[0][0]}-{closest[0][1]}', **closest[1]} if closest else None,
    }


# ---------------- bag 읽기 (ROS 필요) ----------------

def read_bag(bag_dir):
    import yaml
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = yaml.safe_load((Path(bag_dir) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=meta.get('storage_identifier', 'sqlite3')),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [n for n in types if n in ('/clock', '/fleet/robot_states') or ROBOT_TOPIC.match(n)]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    cls = {n: get_message(types[n]) for n in wanted}
    clock, raw_cmd, raw_states = [], [], []
    data = {'cmd': {}, 'gt': {}, 'gt_speed': {}, 'states': [], 'stop_reason': {}}
    stage = {'cmd_vel_controller': 'controller', 'cmd_vel_nav': 'nav', 'cmd_vel': 'cmd_vel'}
    last_clock = None
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        msg = deserialize_message(raw, cls[topic])
        wall = t_ns * 1e-9
        if topic == '/clock':
            sim = msg.clock.sec + msg.clock.nanosec * 1e-9
            if last_clock is None or sim - last_clock >= 0.05:   # 1 kHz /clock을 20 Hz로 솎는다
                clock.append((wall, sim))
                last_clock = sim
            continue
        if topic == '/fleet/robot_states':
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            raw_states.append((wall, stamp, msg.robot_id, msg.pose.position.x, msg.pose.position.y))
            continue
        rid, kind = ROBOT_TOPIC.match(topic).groups()
        if kind == 'stop_reason':        # since = 그 이유가 시작된 시뮬 시각 (1 Hz 되풀이는 stop_reasons가 접는다)
            data['stop_reason'].setdefault(rid, []).append(
                (msg.since.sec + msg.since.nanosec * 1e-9, msg.reason))
            continue
        if kind == 'ground_truth/odom':
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
            data['gt'].setdefault(rid, []).append((stamp, p.x, p.y, yaw_of(q.x, q.y, q.z, q.w)))
            data['gt_speed'].setdefault(rid, []).append(math.hypot(v.x, v.y))
        else:
            raw_cmd.append((wall, rid, stage[kind], msg.linear.x, msg.angular.z))
    to_sim = ClockMap(clock)
    for wall, rid, kind, v, w in raw_cmd:
        data['cmd'].setdefault(rid, {}).setdefault(kind, []).append((to_sim(wall), v, w))
    # 상태 도착 시각도 시뮬레이션 시각으로 (fleet_peer_layer는 받은 뒤에야 쓴다 - 지연 delay_ms 포함)
    data['states'] = [(to_sim(wall), stamp, rid, x, y) for wall, stamp, rid, x, y in raw_states]
    data['clock'] = clock
    for series in data['gt'].values():
        series.sort()
    return data


# ---------------- 출력 ----------------

def _f(v, nd=3):
    return '-' if v is None else f'{v:.{nd}f}'


def to_text(summary, missed):
    lines = ['# 식당 MPPI 측정 요약', '']
    lines.append('## (a) 평활기 (평활 전 cmd_vel_controller vs 평활 후 cmd_vel_nav)')
    lines.append('로봇 | 잘린 비율 | |dv| p95/최대 | |dw| p95/최대 | 가속>1.0 요청 | 회전가속>3.2 요청 | 짝 없음')
    for rid, r in summary['robots'].items():
        s = r['smoother']
        lines.append(f"{rid} | {_f(s['clipped_ratio'])} | {_f(s['abs_dv']['p95'])}/{_f(s['abs_dv']['max'])} | "
                     f"{_f(s['abs_dw']['p95'])}/{_f(s['abs_dw']['max'])} | {_f(s['accel_over_ratio'])} | "
                     f"{_f(s['ang_accel_over_ratio'])} | {s['unpaired']}")
    lines += ['', '## (b) 주행 속도 [m/s]',
              '로봇 | 정답 최고 | 정답 p95 | 움직일 때 평균 | 움직인 비율 | MPPI 최고 | 평활 후 최고 | 최종 최고']
    for rid, r in summary['robots'].items():
        s = r['speed']
        lines.append(f"{rid} | {_f(s['gt_max'])} | {_f(s['gt_p95'])} | {_f(s['gt_mean_moving'])} | "
                     f"{_f(s['moving_ratio'])} | {_f(s['controller_v_max'])} | {_f(s['nav_v_max'])} | "
                     f"{_f(s['cmd_vel_v_max'])}")
    lines += ['', '## (c) 다른 로봇 상자 어긋남 [m] (fleet_peer_layer padding 0.1 m와 비교)',
              '로봇 | 상자 p50 | 상자 p95 | 상자 최대 | 상태 위치 오차 p95']
    for rid, r in summary['robots'].items():
        b, s = r['peer_box_error'], r['peer_state_error']
        lines.append(f"{rid} | {_f(b['p50'])} | {_f(b['p95'])} | {_f(b['max'])} | {_f(s['p95'])}")
    b = summary['peer_box_error_all']
    state_p95 = summary['peer_state_error_all']['p95']
    lines.append(f"전체 | {_f(b['p50'])} | {_f(b['p95'])} | {_f(b['max'])} | {_f(state_p95)}")
    lines += ['', '## (d) 최소 간격 [m] (몸 사각형 기준, 정답 위치)']
    cp = summary['closest_pair']
    if cp:
        lines.append(f"로봇끼리 가장 가까움: {cp['pair']} {_f(cp['min'])} m (t={_f(cp['t'], 1)} s)")
    for rid, r in summary['robots'].items():
        g = r['static_gap']
        if g:
            lines.append(f"{rid} 정적 장애물: {_f(g['min'])} m (t={_f(g['t'], 1)} s, ({_f(g['x'], 2)}, {_f(g['y'], 2)}))")
    st = summary.get('stops')
    if st:
        names = {'static': '정적', 'robot': '로봇끼리', 'other': '그 밖(손님 등)', 'unknown': '위치 모름'}
        lines += ['', '## (e) 안전 정지(CRITICAL) 원인 [시뮬 s] (정적 장애물 정지는 0이어야 한다 - 층이 포개졌는지)',
                  '전체: ' + ', '.join(f"{names.get(k, k)} {v['count']}번 {_f(v['time'], 1)} s"
                                      for k, v in sorted(st['by_cause'].items())),
                  '로봇 | 정지 합 | 정적 | 로봇끼리 | 그 밖 | 진행 실패 | 복구']
        for rid, r in st['robots'].items():
            bc = r['by_cause']
            cell = [_f(bc.get(k, {}).get('time', 0.0), 1) for k in ('static', 'robot', 'other')]
            rec = ', '.join(f'{k} {v}' for k, v in sorted(r['recovery'].items())) or '-'
            lines.append(f"{rid} | {_f(r['critical_time'], 1)} | {' | '.join(cell)} | {r['progress_fail']} | {rec}")
        if st['top_spots']:
            lines.append('정지가 몰린 자리 (0.5 m 칸):')
            for sp in st['top_spots']:
                lines.append(f"  ({_f(sp['x'], 1)}, {_f(sp['y'], 1)}) {names.get(sp['cause'], sp['cause'])} "
                             f"{_f(sp['time'], 1)} s {sp['count']}번 {','.join(sp['robots'])}")
    k1_rows = [(rid, r['k1']) for rid, r in summary['robots'].items() if r.get('k1')]
    if k1_rows:
        lines += ['', '## (f) 갇힘 K1 [시뮬 s] (정지 이유 RECOVERING·BLOCKED 합, 대기는 따로. 넘기기는 0이어야 한다)',
                  '로봇 | 갇힘 합 | 갇힘 최장 (시작) | 넘기기 | 대기 합 | 구역 | 로봇 | 손님 | 안전 정지 | 그 밖']
        for rid, k in k1_rows:
            w = k['wait_by_reason']
            other = {n: v for n, v in k['by_reason'].items() if n not in stop_reasons.STUCK_REASONS
                     and n not in stop_reasons.WAIT_REASONS and n not in ('MOVING', 'SAFETY_STOP')}
            lines.append(f"{rid} | {_f(k['stuck_s'], 1)} | {_f(k['stuck_longest_s'], 1)} ({_f(k['stuck_from_t'], 1)}) | "
                         f"{k['handoffs']} | {_f(k['wait_s'], 1)} | {_f(w.get('WAIT_ZONE'), 1)} | "
                         f"{_f(w.get('WAIT_ROBOT'), 1)} | {_f(w.get('WAIT_GUEST'), 1)} | "
                         f"{_f(k['by_reason'].get('SAFETY_STOP'), 1)} | "
                         f"{', '.join(f'{n} {v:g}' for n, v in other.items()) or '-'}")
    lines += ['', '## 제어 주기 놓침 ("Control loop missed its desired rate")',
              f"전체 {missed['total']}번: " + ', '.join(f'{k} {v}' for k, v in missed['by_robot'].items())]
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--bag', type=Path, help='기본 <run_dir>/rosbag')
    ap.add_argument('--log', type=Path, help='기본 <run_dir>/logs/stack.log')
    ap.add_argument('--map', type=Path, help='정답 지도 yaml (주면 정적 장애물 간격을 잰다)')
    ap.add_argument('--map-origin', default='0,0', help='지도 원점의 월드 좌표 x,y (식당 0,0)')
    ap.add_argument('--out', type=Path, help='기본 <run_dir>/mppi_metrics.json (+ .md)')
    a = ap.parse_args(argv)
    bag = a.bag or a.run_dir / 'rosbag'
    log = a.log or a.run_dir / 'logs' / 'stack.log'
    out = a.out or a.run_dir / 'mppi_metrics.json'
    occupied = None
    if a.map:
        ox, oy = (float(v) for v in a.map_origin.split(','))
        occupied = occupied_cells(a.map, (ox, oy))
    data = read_bag(bag)
    summary = summarize(data, occupied)
    if log.exists():
        with log.open(encoding='utf-8', errors='replace') as f:
            lines = f.readlines()
        missed = count_missed_rate(lines)
        starts = [series[0][0] for series in data['gt'].values() if series]
        summary['stops'] = stop_breakdown(parse_stop_log(lines), data['gt'], ClockMap(data.get('clock', [])), occupied,
                                          window_start=min(starts) if starts else None)
    else:
        print(f'로그 없음: {log} (제어 주기 놓침은 세지 않음)', file=sys.stderr)
        missed = {'total': None, 'by_robot': {}}
    summary['control_loop_missed'] = missed
    out.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    text = to_text(summary, {**missed, 'total': missed['total'] if missed['total'] is not None else '-'})
    out.with_suffix('.md').write_text(text + '\n', encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()
