#!/usr/bin/env python3
"""목표 자리(stations_*.yaml) 검사: 로봇이 그 자리에 서고, 방향을 맞추고, 제자리에서 돌아 떠날 공간이 있나.

    python3 check_stations.py [--stations ../config/stations_restaurant.yaml] \\
        [--map ../../../localization/amr_mapping/maps/restaurant_gt.yaml] \\
        [--map ../../../localization/amr_mapping/maps/restaurant_loc.yaml] [--suggest]

왜 (12/2 식당 MPPI 측정, 5대 300 s): 정지 910 s 중 817 s가 정적 장애물 앞이었고 거의 전부 매장 픽업 자리였다.
평소 앞으로만 가는 로봇(MPPI vx_min 0)은 자리에서 제자리 회전으로 방향을 맞추고 떠나므로, 자리마다 회전 공간이 있어야 한다.
자리 좌표는 손으로 정하니 지도와 몸 크기가 바뀔 때마다 이 스크립트로 다시 확인한다.

검사 세 가지 (모든 층이 같은 기준값에서 계산: 몸 0.565 x 0.537 m, 위치 오차 e 0.05 m, 안전선 s 0.05 m,
안전 앞 띠 d(v) = |v|·t + v²/(2a) + s, t 0.3 s, a 1.0 m/s²):
  (a) 회전 공간: 자리 중심에서 가장 가까운 장애물 >= 외접 반경(0.390) + e + s = 0.49 m.
      제자리에서 돌면 몸 모서리가 외접 원을 쓸고, 정차 오차 e만큼 중심이 어긋나도 안전선 s가 남아야 한다
  (b) 앞 여유: 자리 방향으로 몸 앞면에서 (몸 폭 띠 안) 첫 장애물까지 >= d(v_arrive) + e (기본 v_arrive 0 → 0.10 m).
      도착 직전 안전 노드의 앞 띠(최솟값 s)에 걸려 서지 않게, 정차 오차 e만큼 앞으로 더 가도 띠 밖이어야 한다
  (c) 몸 여유: 서 있는 몸 사각형과 장애물 사이 >= s (0.05 m). (a)를 통과하면 (c)는 늘 통과한다 — (a)가 실패할 때
      "서 있는 것부터 문제인지, 돌 때만 문제인지" 가르는 진단용

지도 두 개 중 더 나쁜(작은) 값을 쓴다:
  - restaurant_gt (0.05 m): 충돌 상자를 통째로(테이블 상판 포함) 칠한 경로용 지도. 몸(키 1.29 m)이 실제로 부딪히는 모양
  - restaurant_loc (0.025 m): LiDAR 높이(0.37~0.39 m) 단면. 안전 노드·AMCL이 보는 모양
  - 빈 칸(254)만 비었다고 본다. 점유(0)와 미관측(205, 외벽 밖)은 장애물

지도 칸 크기 오차: 거리는 "점유 칸 상자의 가장 가까운 점"까지다.
  - restaurant_gt는 칸 중심이 충돌 상자 안이면 칠하므로, 실제 물체 경계는 점유 칸 상자 경계에서 ±res/2(±2.5 cm) 안에 있다
  - restaurant_loc는 메시 단면 선분이 지나간 칸을 칠하므로 실제 점은 칸 안이다: 상자 거리 <= 실제 거리 (+0 ~ +res·√2 = 3.5 cm)
  - 칸 하나보다 얇은 물체(gt에서 어느 칸 중심도 덮지 않는 것)는 안 보일 수 있다
  표의 "오차" 칸이 더 나쁜 값을 낸 지도의 ±res/2이고, 여유가 그보다 작으면 판정이 칸 크기에 달려 있다는 뜻이다.

PyYAML·numpy 없이 돈다 (자리 파일은 `이름: [x, y, yaw]` 줄, 지도 yaml은 image·resolution·origin만 읽는다).
"""
import argparse
import math
import os
import re
import sys
from dataclasses import dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_STATIONS = os.path.normpath(os.path.join(HERE, '..', 'config', 'stations_restaurant.yaml'))
_MAPS_DIR = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'localization', 'amr_mapping', 'maps'))
DEFAULT_MAPS = (os.path.join(_MAPS_DIR, 'restaurant_gt.yaml'), os.path.join(_MAPS_DIR, 'restaurant_loc.yaml'))

FREE = 254           # 지도 도구(amr_mapping tools/restaurant_map.py)가 칠하는 빈 칸 값. 나머지는 장애물로 본다
SEARCH_RADIUS = 1.5  # 자리 중심에서 이만큼 안의 칸만 본다 (회전 0.49 m + 앞 여유를 넉넉히 덮는다)


@dataclass(frozen=True)
class Params:
    """공통 약속 값 (12/2, 모든 병렬 작업이 같은 값). 서빙 로봇 body:=serving."""
    half_length: float = 0.2825  # 몸 0.565 m의 반
    half_width: float = 0.2685   # 몸 0.537 m의 반
    pos_error: float = 0.05      # e: amcl 위치 오차 + 정차 오차
    safety: float = 0.05         # s: 안전선 (= 앞 띠 최솟값)
    react: float = 0.3           # t: 반응 + 명령 지연 (s)
    decel: float = 1.0           # a: 감속 (m/s²)
    v_arrive: float = 0.0        # (b)에서 앞 띠를 잴 도착 속도 (m/s). 0이면 띠 최솟값

    @property
    def circumscribed(self):
        return math.hypot(self.half_length, self.half_width)  # 0.3897 m

    def band(self, v):
        """안전 앞 띠 d(v) = |v|·t + v²/(2a) + s (안전 노드와 같은 식)."""
        v = abs(v)
        return v * self.react + v * v / (2.0 * self.decel) + self.safety

    @property
    def need_rotate(self):   # (a) 0.49 m
        return self.circumscribed + self.pos_error + self.safety

    @property
    def need_front(self):    # (b) 0.10 m
        return self.band(self.v_arrive) + self.pos_error

    @property
    def need_body(self):     # (c) 0.05 m
        return self.safety


# ---------- 파일 읽기 ----------

def load_stations(path):
    """`이름: [x, y, yaw]` 줄만 읽는다 (주석·다른 키는 건너뜀). 순서 유지."""
    pat = re.compile(r'^\s*([A-Za-z0-9_]+)\s*:\s*\[\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*,\s*([-+0-9.eE]+)\s*\]')
    out = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            m = pat.match(line.split('#', 1)[0])
            if m:
                out[m.group(1)] = (float(m.group(2)), float(m.group(3)), float(m.group(4)))
    return out


class GridMap:
    """map_server 형식(yaml + P5 pgm, negate 0). 칸 (col, row), row 0이 위(y 최대)."""

    def __init__(self, name, resolution, origin, width, height, data):
        self.name = name
        self.res = resolution
        self.ox, self.oy = origin[0], origin[1]
        self.w, self.h = width, height
        self.data = data  # bytes, 길이 w*h

    @classmethod
    def load(cls, yaml_path):
        meta = {}
        with open(yaml_path, encoding='utf-8') as f:
            for line in f:
                line = line.split('#', 1)[0].strip()
                if ':' in line:
                    k, v = line.split(':', 1)
                    meta[k.strip()] = v.strip()
        res = float(meta['resolution'])
        origin = [float(x) for x in meta['origin'].strip('[]').split(',')]
        if meta.get('negate', '0') not in ('0', 'false', 'False'):
            raise ValueError(f'{yaml_path}: negate 1은 지원 안 함')
        img = os.path.join(os.path.dirname(yaml_path), meta['image'])
        w, h, data = read_pgm(img)
        return cls(os.path.splitext(os.path.basename(yaml_path))[0], res, origin, w, h, data)

    def obstacle_boxes(self, x, y, radius):
        """(x, y)에서 radius 안의 장애물 칸 상자 [(xmin, ymin, xmax, ymax)]. 지도 밖은 없다고 본다."""
        r = self.res
        c0 = max(0, int(math.floor((x - radius - self.ox) / r)))
        c1 = min(self.w - 1, int(math.floor((x + radius - self.ox) / r)))
        # 아래쪽 칸 번호 j = (y - oy)/res, pgm row = h-1-j
        j0 = max(0, int(math.floor((y - radius - self.oy) / r)))
        j1 = min(self.h - 1, int(math.floor((y + radius - self.oy) / r)))
        out = []
        for j in range(j0, j1 + 1):
            row = (self.h - 1 - j) * self.w
            by = self.oy + j * r
            for c in range(c0, c1 + 1):
                if self.data[row + c] != FREE:
                    bx = self.ox + c * r
                    out.append((bx, by, bx + r, by + r))
        return out


def read_pgm(path):
    with open(path, 'rb') as f:
        raw = f.read()
    # 머리말: P5 w h maxval (사이 공백·주석)
    tokens, i = [], 0
    while len(tokens) < 4:
        while raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            while raw[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        s = i
        while not raw[i:i + 1].isspace():
            i += 1
        tokens.append(raw[s:i])
    if tokens[0] != b'P5' or int(tokens[3]) > 255:
        raise ValueError(f'{path}: 8비트 P5 pgm만 읽는다')
    w, h = int(tokens[1]), int(tokens[2])
    data = raw[i + 1:i + 1 + w * h]
    if len(data) != w * h:
        raise ValueError(f'{path}: 화소 수가 모자란다')
    return w, h, data


# ---------- 기하 (로봇 좌표: x 앞, y 왼쪽) ----------

def _to_robot(pose, px, py):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - x, py - y
    return c * dx + s * dy, -s * dx + c * dy


def _box_poly(pose, box):
    xmin, ymin, xmax, ymax = box
    return [_to_robot(pose, px, py) for px, py in ((xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax))]


def _point_box_dist(px, py, box):
    xmin, ymin, xmax, ymax = box
    dx = max(xmin - px, 0.0, px - xmax)
    dy = max(ymin - py, 0.0, py - ymax)
    return math.hypot(dx, dy)


def _seg_point_dist(ax, ay, bx, by, px, py):
    vx, vy = bx - ax, by - ay
    L = vx * vx + vy * vy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / L))
    return math.hypot(ax + t * vx - px, ay + t * vy - py)


def _rect_poly_dist(hl, hw, poly):
    """축 정렬 몸 사각형 [-hl,hl]x[-hw,hw]와 볼록 사각형 poly 사이 거리 (겹치면 0)."""
    # 분리축 검사로 겹침 먼저: 몸 축 2개 + poly 변 축 2개
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    if max(xs) < -hl or min(xs) > hl or max(ys) < -hw or min(ys) > hw:
        overlap = False
    else:
        overlap = True
        rect = ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))
        for k in range(2):
            ex, ey = poly[k + 1][0] - poly[k][0], poly[k + 1][1] - poly[k][1]
            nx, ny = -ey, ex
            pr = [nx * p[0] + ny * p[1] for p in poly]
            rr = [nx * p[0] + ny * p[1] for p in rect]
            if max(pr) < min(rr) or max(rr) < min(pr):
                overlap = False
                break
    if overlap:
        return 0.0
    rect = ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))
    best = math.inf
    for i in range(4):
        a, b = rect[i], rect[(i + 1) % 4]
        for p in poly:
            best = min(best, _seg_point_dist(a[0], a[1], b[0], b[1], p[0], p[1]))
        a, b = poly[i], poly[(i + 1) % 4]
        for p in rect:
            best = min(best, _seg_point_dist(a[0], a[1], b[0], b[1], p[0], p[1]))
    return best


def _clip_band(poly, hw):
    """poly를 -hw <= y <= hw 띠로 자른다 (Sutherland-Hodgman). 몸 폭 안에서 앞으로 얼마나 먼지 볼 때."""
    def clip(pts, inside, cross):
        out = []
        for i, cur in enumerate(pts):
            prev = pts[i - 1]
            if inside(cur):
                if not inside(prev):
                    out.append(cross(prev, cur))
                out.append(cur)
            elif inside(prev):
                out.append(cross(prev, cur))
        return out

    def cross_at(yl):
        def f(p, q):
            t = (yl - p[1]) / (q[1] - p[1])
            return (p[0] + t * (q[0] - p[0]), yl)
        return f

    pts = clip(list(poly), lambda p: p[1] <= hw, cross_at(hw))
    if pts:
        pts = clip(pts, lambda p: p[1] >= -hw, cross_at(-hw))
    return pts


# ---------- 검사 ----------

@dataclass
class Measure:
    value: float       # 잰 거리 (m), 장애물이 없으면 inf
    need: float        # 기준 (m)
    map_name: str = ''  # 더 나쁜 값을 낸 지도
    map_res: float = 0.0

    @property
    def ok(self):
        return self.value >= self.need - 1e-9

    @property
    def short(self):
        return max(0.0, self.need - self.value)


def measure_pose(pose, maps, params=Params(), radius=SEARCH_RADIUS):
    """한 자세의 (a) 회전 공간, (b) 앞 여유, (c) 몸 여유. 지도마다 재고 더 나쁜 값."""
    hl, hw = params.half_length, params.half_width
    res = {'rotate': Measure(math.inf, params.need_rotate),
           'front': Measure(math.inf, params.need_front),
           'body': Measure(math.inf, params.need_body)}
    for m in maps:
        rot = front = body = math.inf
        for box in m.obstacle_boxes(pose[0], pose[1], radius):
            d = _point_box_dist(pose[0], pose[1], box)
            rot = min(rot, d)
            if d > radius:
                continue
            poly = _box_poly(pose, box)
            body = min(body, _rect_poly_dist(hl, hw, poly))
            band = _clip_band(poly, hw)
            if band and max(p[0] for p in band) > hl:  # 몸 폭 띠 안, 몸 앞면보다 앞에 걸친 칸
                front = min(front, min(p[0] for p in band) - hl)
        for key, v in (('rotate', rot), ('front', front), ('body', body)):
            if v < res[key].value:
                res[key] = Measure(v, res[key].need, m.name, m.res)
    return res


def passes(meas):
    return all(x.ok for x in meas.values())


def suggest_move(pose, maps, params=Params(), max_back=0.6, max_side=0.2, step=0.01):
    """실패한 자리를 가장 적게 옮겨 통과시키는 자세. 바라보는 방향 반대로 물러나기를 먼저, 안 되면 옆으로도.

    방향(yaw)은 그대로 둔다 (같은 카운터·테이블을 바라봐야 하므로). 못 찾으면 None.
    돌려주는 값: (새 자세, 뒤로 m, 옆으로 m (왼쪽 +), 측정)
    """
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)

    def at(back, side):
        return (round(x - c * back - s * side, 3), round(y - s * back + c * side, 3), yaw)

    def try_pose(back, side):
        p = at(back, side)
        # (a)는 싸므로 먼저 걸러낸다
        quick = min((_point_box_dist(p[0], p[1], b) for m in maps
                     for b in m.obstacle_boxes(p[0], p[1], params.need_rotate + 0.01)), default=math.inf)
        if quick < params.need_rotate - 1e-9:
            return None
        meas = measure_pose(p, maps, params)
        return (p, back, side, meas) if passes(meas) else None

    n_back = int(round(max_back / step))
    for i in range(n_back + 1):
        r = try_pose(i * step, 0.0)
        if r:
            return r
    cands = []
    n_side = int(round(max_side / step))
    for i in range(0, n_back + 1, 2):
        for j in range(1, n_side + 1, 2):
            for side in (j * step, -j * step):
                cands.append((math.hypot(i * step, side), i * step, side))
    cands.sort()
    for _, back, side in cands:
        r = try_pose(back, side)
        if r:
            return r
    return None


# ---------- 출력 ----------

def _cm(v):
    return f'>{SEARCH_RADIUS * 100:.0f}' if math.isinf(v) else f'{v * 100:.1f}'  # 찾는 반경 안에 장애물 없음


def format_table(rows, params=Params()):
    """rows: [(이름, 자세, 측정)]. 마크다운 표."""
    head = (f'| 자리 | x | y | yaw | (a) 회전 cm (>= {params.need_rotate * 100:.0f}) | '
            f'(b) 앞 cm (>= {params.need_front * 100:.0f}) | (c) 몸 cm (>= {params.need_body * 100:.0f}) | '
            '판정 | 부족 cm | 나쁜 지도 (오차 ±cm) |')
    lines = [head, '|' + '---|' * 10]
    for name, pose, meas in rows:
        a, b, c = meas['rotate'], meas['front'], meas['body']
        short = ', '.join(f'{k} {v.short * 100:.1f}' for k, v in (('a', a), ('b', b), ('c', c)) if not v.ok)
        worst = min((a, b, c), key=lambda m: m.value - m.need)
        maps = worst.map_name and f'{worst.map_name} ({worst.map_res * 50:.2g})'
        lines.append(f'| {name} | {pose[0]:.3f} | {pose[1]:.3f} | {pose[2]:.4f} | {_cm(a.value)} | {_cm(b.value)} | '
                     f'{_cm(c.value)} | {"통과" if passes(meas) else "**실패**"} | {short or "-"} | {maps} |')
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--stations', default=DEFAULT_STATIONS)
    ap.add_argument('--map', action='append', help='지도 yaml (여러 번). 기본 restaurant_gt + restaurant_loc')
    ap.add_argument('--v-arrive', type=float, default=0.0, help='(b) 앞 띠를 잴 도착 속도 m/s (기본 0 = 띠 최솟값)')
    ap.add_argument('--pos-error', type=float, default=Params.pos_error,
                    help='e: 위치·정차 오차 m (기본 0.05). Nav2 xy_goal_tolerance(지금 0.25)를 넣어 최악을 볼 수 있다')
    ap.add_argument('--suggest', action='store_true', help='실패한 자리마다 가장 적게 옮긴 통과 자세를 찾는다')
    ap.add_argument('--only', nargs='*', help='이 이름의 자리만')
    args = ap.parse_args(argv)

    params = Params(v_arrive=args.v_arrive, pos_error=args.pos_error)
    maps = [GridMap.load(p) for p in (args.map or DEFAULT_MAPS)]
    stations = load_stations(args.stations)
    if args.only:
        stations = {k: v for k, v in stations.items() if k in args.only}
    rows = [(n, p, measure_pose(p, maps, params)) for n, p in stations.items()]
    print(f'자리 {len(rows)}개, 지도 {", ".join(f"{m.name} ({m.res} m)" for m in maps)}')
    print(format_table(rows, params))
    failed = [(n, p) for n, p, m in rows if not passes(m)]
    print(f'\n통과 {len(rows) - len(failed)} / 실패 {len(failed)}')
    if args.suggest and failed:
        print('\n| 자리 | 지금 | 제안 | 뒤로 cm | 옆으로 cm | (a) | (b) 앞 cm | (c) |\n|---|---|---|---|---|---|---|---|')
        for n, p in failed:
            r = suggest_move(p, maps, params)
            if r is None:
                print(f'| {n} | {p[0]}, {p[1]} | 못 찾음 (뒤 0.6 m·옆 0.2 m 안) | | | | | |')
                continue
            q, back, side, meas = r
            print(f'| {n} | {p[0]}, {p[1]} | {q[0]}, {q[1]} | {back * 100:.0f} | {side * 100:.0f} | '
                  f'{_cm(meas["rotate"].value)} | {_cm(meas["front"].value)} | {_cm(meas["body"].value)} |')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
