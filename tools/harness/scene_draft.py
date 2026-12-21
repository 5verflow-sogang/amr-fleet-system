#!/usr/bin/env python3
"""측정 결과 폴더(bag) + 사건 시각·로봇 → 장면 파일 초안 (scenes/<이름>.yaml, 형식은 scene.py 머리말).

    python3 tools/harness/scene_draft.py <run_dir> --robot amr_05 --t 125 --name s1_corridor_stuck \\
        [--lead 12] [--window 40] [--radius 3.0] [--out tools/harness/scenes/s1_corridor_stuck.yaml]

뽑는 것 (시각은 시뮬레이션 초, mppi_metrics.md와 같은 시계):
- 주인공 로봇: t - lead의 정답 위치(ground_truth/odom)에서 출발, 목표 = t 직전 전역 경로(plan)의 끝 자세
  (스테이션 0.3 m 안이면 그 이름을 주석으로)
- 다른 로봇: [t - lead, t + window] 동안 주인공 경로에서 radius 안에 온 로봇을 t의 자리에 서 있는 로봇으로
- 손님: 주인공 scan에서 위치추정 지도(restaurant_loc, LiDAR 높이)에 없는 점을 묶은 덩어리. 표본 시각 대부분에 같은 자리
  (0.4 m 안)면 fixed 손님, 아니면 관측 자리·시각을 주석으로 남긴다 (손님 정답 위치는 측정 bag에 없다 - 움직이는 손님은
  사람이 path로 옮겨 적는다)
로봇 이름은 장면 안에서 amr_01(주인공), amr_02, …로 바뀐다 (원래 이름은 주석).
bag 읽기에 rosbag2_py가 필요하다 (docker amr-fleet-system:latest에서 source /ros2_ws/install/setup.bash 또는 하네스 빌드).
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from mppi_metrics import ClockMap, interp_pose, occupied_cells, point_body_gap, yaw_of  # noqa: E402

REPO = HERE.parents[1]
LIDAR_X = 0.15            # amr_description extrinsics.yaml lidar xyz[0] (base_link 앞)
STATIC_NEAR = 0.12        # 지도 점유 칸에서 이 안의 스캔 점은 정적
CLUSTER_LINK = 0.4        # 손님 다리 둘을 한 덩어리로
STABLE_NEAR = 0.4         # 표본 사이 같은 손님으로 볼 거리
SAMPLE_EVERY = 2.0        # 스캔 표본 간격 [시뮬 s]
STATION_SNAP = 0.3
ROBOT_TOPIC = re.compile(r'^/(amr_\d\d)/(ground_truth/odom|plan|scan)$')


def cluster(points, link=CLUSTER_LINK):
    """점 목록 → 덩어리 [(cx, cy, 점 수)] (단일 연결, 점 수백 개라 단순하게)."""
    left, out = list(points), []
    while left:
        group = [left.pop()]
        i = 0
        while i < len(group):
            px, py = group[i]
            near = [q for q in left if math.hypot(q[0] - px, q[1] - py) <= link]
            for q in near:
                left.remove(q)
            group += near
            i += 1
        out.append((sum(p[0] for p in group) / len(group), sum(p[1] for p in group) / len(group), len(group)))
    return out


def scan_world(ranges, angle_min, angle_inc, pose, range_max=8.0):
    x, y, yaw = pose
    lx, ly = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    out = []
    for i, r in enumerate(ranges):
        if not (0.05 < r < range_max) or math.isinf(r) or math.isnan(r):
            continue
        a = yaw + angle_min + i * angle_inc
        out.append((lx + r * math.cos(a), ly + r * math.sin(a)))
    return out


def unknown_points(points, occupied_grid, near=STATIC_NEAR, bucket=0.5):
    """지도 점유 칸(격자 사전)에서 near 넘게 떨어진 점만."""
    out = []
    for px, py in points:
        gx, gy = math.floor(px / bucket), math.floor(py / bucket)
        static = False
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                for ox, oy in occupied_grid.get((gx + i, gy + j), ()):
                    if abs(ox - px) <= near and abs(oy - py) <= near and math.hypot(ox - px, oy - py) <= near:
                        static = True
                        break
                if static:
                    break
            if static:
                break
        if not static:
            out.append((px, py))
    return out


def grid_of(cells, bucket=0.5):
    g = {}
    for x, y in cells:
        g.setdefault((math.floor(x / bucket), math.floor(y / bucket)), []).append((x, y))
    return g


def stable_guests(samples, min_share=0.6, near=STABLE_NEAR):
    """samples = [(t, [(x, y, n)])] → (고정 손님 [(x, y, 본 비율)], 나머지 관측 [(t, x, y)]).
    첫 표본부터 차례로 자리를 모아, 표본 min_share 이상에 near 안으로 보인 자리를 고정으로 본다."""
    spots = []   # [x, y, [(t, x, y)]]
    for t, clusters in samples:
        for cx, cy, _ in clusters:
            for s in spots:
                if math.hypot(s[0] - cx, s[1] - cy) <= near:
                    s[2].append((t, cx, cy))
                    s[0] = sum(p[1] for p in s[2]) / len(s[2])
                    s[1] = sum(p[2] for p in s[2]) / len(s[2])
                    break
            else:
                spots.append([cx, cy, [(t, cx, cy)]])
    n = max(1, len(samples))
    fixed, moving = [], []
    for x, y, seen in spots:
        share = len({t for t, _, _ in seen}) / n
        if share >= min_share:
            fixed.append((round(x, 2), round(y, 2), round(share, 2)))
        else:
            moving += [(round(t, 1), round(px, 2), round(py, 2)) for t, px, py in seen]
    return fixed, sorted(moving)


def nearest_station(pose, stations, snap=STATION_SNAP):
    best = None
    for name, (x, y, _) in stations.items():
        d = math.hypot(x - pose[0], y - pose[1])
        if d <= snap and (best is None or d < best[1]):
            best = (name, d)
    return best[0] if best else None


def draft(name, run_dir, robot, t, lead, window, gt, plans, scans, stations, occupied, radius):
    """bag에서 읽은 것 → (장면 사전, 주석 줄 목록). 계산만 (ROS 없음, tests/test_scene.py)."""
    t_start = t - lead
    hero = gt[robot]
    start = interp_pose(hero, t_start)
    if start is None:
        raise ValueError(f'{robot}의 {t_start:.1f} s 정답 위치가 없다')
    plan = [p for p in plans.get(robot, []) if p[0] <= t]
    if not plan:
        raise ValueError(f'{robot}의 {t:.1f} s 전 전역 경로(plan)가 없다')
    goal = plan[-1][1]
    notes = [f'원래 실행: {Path(run_dir).name}, {robot}, 사건 t={t:g} s (시뮬), 출발 t={t_start:g} s']
    st = nearest_station(goal, stations)
    notes.append(f'목표 = t 직전 전역 경로 끝 {[round(v, 3) for v in goal]}' + (f' (스테이션 {st})' if st else ''))
    hero_path = [p for p in hero if t_start <= p[0] <= t + window]
    robots = [{'pose': [round(v, 3) for v in start], 'goal': [round(v, 4) for v in goal],
               'note': f'주인공 (원래 {robot})'}]
    for other in sorted(gt):
        if other == robot:
            continue
        near = [p for p in gt[other] if t_start <= p[0] <= t + window and
                any(math.hypot(p[1] - h[1], p[2] - h[2]) <= radius for h in hero_path[::10])]
        if not near:
            continue
        at = interp_pose(gt[other], t) or near[0][1:]
        robots.append({'pose': [round(v, 3) for v in at], 'note': f'원래 {other}: t의 자리에 서 있음 '
                       f'(창 안에서 {len(near)}표본 가까움 - 움직였으면 goal을 손으로 준다)'})
    occ_grid = grid_of(occupied)
    other_bodies = [(r['pose'][0], r['pose'][1], r['pose'][2]) for r in robots[1:]]
    samples, last = [], None
    for ts, pts in scans:
        if not (t_start <= ts <= t + window) or (last is not None and ts - last < SAMPLE_EVERY):
            continue
        last = ts
        hp = interp_pose(hero, ts)
        if hp is None:
            continue
        unk = [p for p in unknown_points(pts, occ_grid)
               if math.hypot(p[0] - hp[0], p[1] - hp[1]) <= radius
               and all(point_body_gap(p[0], p[1], *b) > 0.1 for b in other_bodies)
               and point_body_gap(p[0], p[1], *hp) > 0.05]
        samples.append((ts, [c for c in cluster(unk) if c[2] >= 2]))
    fixed, moving = stable_guests(samples)
    guests = [{'pose': [x, y], 'mode': 'fixed', 'note': f'scan 표본 {share:.0%}에 보임'} for x, y, share in fixed]
    notes.append(f'scan 표본 {len(samples)}개 (간격 {SAMPLE_EVERY:g} s, 반경 {radius:g} m), 고정 덩어리 {len(fixed)}개')
    if moving:
        seen = ', '.join(f'({a:g}, {b:g}, {c:g})' for a, b, c in moving[:30])
        notes.append(f'움직인 덩어리 관측 (t, x, y) - 손님이면 path로: {seen}')
    scene = {'name': name, 'note': notes[0], 'expect': 'fail', 'time_limit_s': max(60.0, float(round(lead + window))),
             'localization': 'amcl', 'source': {'run': Path(run_dir).name, 'robot': robot, 't_sim': t},
             'robots': robots, 'guests': guests,
             'judge': {'arrive_s': max(45.0, float(round(lead + window - 5)))}}
    return scene, notes


# ---------------- bag 읽기 (ROS 필요) ----------------

def read_bag(bag_dir, robot, t_from, t_to):
    import yaml
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = yaml.safe_load((Path(bag_dir) / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=meta.get('storage_identifier', 'sqlite3')),
                rosbag2_py.ConverterOptions('', ''))
    types = {x.name: x.type for x in reader.get_all_topics_and_types()}
    wanted = ['/clock'] + [n for n in types if (m := ROBOT_TOPIC.match(n)) and
                           (m.group(2) == 'ground_truth/odom' or m.group(1) == robot)]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    cls = {n: get_message(types[n]) for n in wanted}
    gt, plans, raw_scans, clock = {}, {}, [], []
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        msg = deserialize_message(raw, cls[topic])
        if topic == '/clock':
            sim = msg.clock.sec + msg.clock.nanosec * 1e-9
            if not clock or sim - clock[-1][1] >= 0.05:
                clock.append((t_ns * 1e-9, sim))
            continue
        rid, kind = ROBOT_TOPIC.match(topic).groups()
        if kind == 'ground_truth/odom':
            s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            series = gt.setdefault(rid, [])
            if series and s - series[-1][0] < 0.05:
                continue
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            series.append((s, p.x, p.y, yaw_of(q.x, q.y, q.z, q.w)))
        elif kind == 'plan':
            if msg.poses:
                e = msg.poses[-1].pose
                plans.setdefault(rid, []).append(
                    (t_ns * 1e-9, (e.position.x, e.position.y,
                                   yaw_of(e.orientation.x, e.orientation.y, e.orientation.z, e.orientation.w))))
        else:
            s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if t_from <= s <= t_to:
                raw_scans.append((s, list(msg.ranges), msg.angle_min, msg.angle_increment, msg.range_max))
    to_sim = ClockMap(clock)
    plans = {rid: [(to_sim(w), g) for w, g in v] for rid, v in plans.items()}
    for series in gt.values():
        series.sort()
    scans = []
    for s, ranges, amin, ainc, rmax in raw_scans:
        pose = interp_pose(gt.get(robot, []), s)
        if pose is not None:
            scans.append((s, scan_world(ranges, amin, ainc, pose, rmax)))
    return gt, plans, scans


def main(argv=None):
    import yaml
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--robot', required=True)
    ap.add_argument('--t', type=float, required=True, help='사건 시각 (시뮬 s, mppi_metrics.md와 같은 시계)')
    ap.add_argument('--name', required=True)
    ap.add_argument('--lead', type=float, default=12.0, help='사건 몇 초 전 자리에서 출발할지')
    ap.add_argument('--window', type=float, default=40.0, help='사건 뒤 손님·로봇을 볼 시간 [s]')
    ap.add_argument('--radius', type=float, default=3.0)
    ap.add_argument('--map', type=Path, default=REPO / 'src/localization/amr_mapping/maps/restaurant_loc.yaml',
                    help='정적으로 볼 지도 (LiDAR 높이 단면 restaurant_loc)')
    ap.add_argument('--stations', type=Path,
                    default=REPO / 'src/fleet/amr_fleet_manager/config/stations_restaurant.yaml')
    ap.add_argument('--out', type=Path)
    a = ap.parse_args(argv)
    gt, plans, scans = read_bag(a.run_dir / 'rosbag', a.robot, a.t - a.lead, a.t + a.window)
    stations = yaml.safe_load(a.stations.read_text(encoding='utf-8'))['stations']
    scene, notes = draft(a.name, a.run_dir, a.robot, a.t, a.lead, a.window, gt, plans, scans, stations,
                         occupied_cells(a.map), a.radius)
    text = ''.join(f'# {n}\n' for n in notes) + '# 초안 (scene_draft.py): 확인하고 expect·judge를 정한다\n' + \
        yaml.safe_dump(scene, allow_unicode=True, sort_keys=False, default_flow_style=None)
    if a.out:
        a.out.write_text(text, encoding='utf-8')
        print(f'썼다: {a.out}', file=sys.stderr)
    print(text)


if __name__ == '__main__':
    main()
