#!/usr/bin/env python3
"""restaurant_aisle(또는 restaurant_avoidance) rosbag에서 로봇이 멈춘 구간마다 원인을 가른다.

    python3 aisle_timeline.py <run_dir>/rosbag [--csv out.csv] [--x0 3.4 --x1 5.4 --y0 -5.0 --y1 2.99]

멈춤 = 지면 정답 속력 < 0.03 m/s가 0.5 s 넘게. 구간마다 그 동안의
- 안전 노드 상태(safety/status): 가장 높은 단계, 사유(근접·충돌 위험), detail, related_track_id
- DWA 명령(cmd_vel_nav): 0 명령 비율 - 안전 노드가 막았는지(DWA는 가는데 cmd_vel이 0) DWA가 섰는지(cmd_vel_nav부터 0)
- 회피 모드(dwa/avoid_mode)가 켜진 비율
- 동적 트랙(perception/obstacles is_dynamic): 개수, 로봇에서 가장 가까운 동적 트랙의 거리·속력
을 낸다. 사람이 없는 장면(restaurant_aisle)에서 동적 트랙은 모두 오판정이다.
시각은 bag 안 /clock이 없어 수신 시각(실제 시간) 기준이다 - 구간 길이는 RTF만큼 늘어난다.
"""

import argparse
import bisect
import csv
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

NS = '/amr_01'


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = {f'{NS}/{s}' for s in ('ground_truth/odom', 'cmd_vel', 'cmd_vel_nav', 'safety/status', 'dwa/avoid_mode',
                                  'perception/obstacles')}
    out = {k: [] for k in want}
    cls = {k: get_message(types[k]) for k in want if k in types}
    while r.has_next():
        topic, data, t = r.read_next()
        if topic in cls:
            out[topic].append((t * 1e-9, deserialize_message(data, cls[topic])))
    return out


def at(series, t):
    """t 이전 마지막 메시지 (없으면 None)."""
    ts = [s[0] for s in series]
    i = bisect.bisect_right(ts, t) - 1
    return series[i][1] if i >= 0 else None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--csv')
    ap.add_argument('--stop-speed', type=float, default=0.03)
    ap.add_argument('--min-stop-s', type=float, default=0.5)
    ap.add_argument('--zone', default='3.4,5.4,-5.0,2.99', help='x0,x1,y0,y1 (aisle_5)')
    a = ap.parse_args(argv)
    zx0, zx1, zy0, zy1 = map(float, a.zone.split(','))
    d = read(a.bag)
    odom = d[f'{NS}/ground_truth/odom']
    if not odom:
        sys.exit('ground_truth/odom 없음')
    status, nav, out_cmd = d[f'{NS}/safety/status'], d[f'{NS}/cmd_vel_nav'], d[f'{NS}/cmd_vel']
    avoid, obs = d[f'{NS}/dwa/avoid_mode'], d[f'{NS}/perception/obstacles']
    t_start = odom[0][0]

    # 1) 프레임별 표 (odom 시각, 10 Hz로 솎음)
    rows, last = [], -1.0
    for t, m in odom:
        if t - last < 0.1:
            continue
        last = t
        p, v = m.pose.pose.position, m.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        st = at(status, t)
        nv = at(nav, t)
        oc = at(out_cmd, t)
        am = at(avoid, t)
        ob = at(obs, t)
        dyn = [o for o in (ob.obstacles if ob else []) if o.is_dynamic]
        near = None
        for o in dyn:
            q = o.pose.pose.position
            dist = math.hypot(q.x - p.x, q.y - p.y) - o.radius
            if near is None or dist < near[0]:
                near = (dist, math.hypot(o.twist.twist.linear.x, o.twist.twist.linear.y), o.track_id, q.x, q.y)
        rows.append({
            't': round(t - t_start, 2), 'x': round(p.x, 3), 'y': round(p.y, 3), 'speed': round(speed, 3),
            'in_zone': zx0 <= p.x <= zx1 and zy0 <= p.y <= zy1,
            'nav_v': round(nv.linear.x, 3) if nv else '', 'nav_w': round(nv.angular.z, 3) if nv else '',
            'out_v': round(oc.linear.x, 3) if oc else '',
            'safety_level': st.level if st else '', 'safety_reason': st.reason if st else '',
            'safety_detail': st.detail if st else '', 'safety_track': st.related_track_id if st else '',
            'safety_min_dist': round(st.min_obstacle_distance, 3) if st else '',
            'avoid': int(am.data) if am else '',
            'n_dynamic': len(dyn),
            'dyn_dist': round(near[0], 3) if near else '', 'dyn_speed': round(near[1], 3) if near else '',
            'dyn_id': near[2] if near else '', 'dyn_x': round(near[3], 2) if near else '',
            'dyn_y': round(near[4], 2) if near else '',
        })
    if a.csv:
        with open(a.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

    # 2) 멈춤 구간 (출발 전·도착 뒤 제외: 처음 움직인 뒤 ~ 마지막으로 움직이기 전)
    moving = [i for i, r in enumerate(rows) if r['speed'] >= a.stop_speed]
    if not moving:
        print('한 번도 움직이지 않았다')
        return
    first, lastm = moving[0], moving[-1]
    stops, cur = [], None
    for i in range(first, len(rows)):
        stopped = rows[i]['speed'] < a.stop_speed
        if stopped and cur is None:
            cur = [i, i]
        elif stopped:
            cur[1] = i
        elif cur is not None:
            stops.append(cur)
            cur = None
    if cur is not None:
        stops.append(cur)
    stops = [s for s in stops if rows[s[1]]['t'] - rows[s[0]]['t'] >= a.min_stop_s]

    zone_rows = [r for r in rows if r['in_zone']]
    print(f'프레임 {len(rows)}, 처음 움직임 {rows[first]["t"]} s, 마지막 움직임 {rows[lastm]["t"]} s, '
          f'끝 위치 ({rows[-1]["x"]}, {rows[-1]["y"]})')
    if zone_rows:
        print(f'aisle_5 안 {zone_rows[0]["t"]} ~ {zone_rows[-1]["t"]} s, 그 동안 동적 트랙 있는 프레임 '
              f'{sum(r["n_dynamic"] > 0 for r in zone_rows)}/{len(zone_rows)}, 회피 모드 '
              f'{sum(r["avoid"] == 1 for r in zone_rows)}/{len(zone_rows)}, 안전 단계 ≥1 '
              f'{sum(r["safety_level"] not in ("", 0) for r in zone_rows)}/{len(zone_rows)}')
    print(f'멈춤 {len(stops)}번 (속력 < {a.stop_speed} m/s, {a.min_stop_s} s 이상)')
    for s0, s1 in stops:
        seg = rows[s0:s1 + 1]
        n = len(seg)
        lv = max((r['safety_level'] for r in seg if r['safety_level'] != ''), default='')
        reasons = sorted({(r['safety_reason'], r['safety_detail']) for r in seg if r['safety_level'] not in ('', 0)})
        nav0 = sum(1 for r in seg if r['nav_v'] != '' and abs(r['nav_v']) < 0.01 and abs(r['nav_w']) < 0.05)
        av = sum(1 for r in seg if r['avoid'] == 1)
        dyn = [r for r in seg if r['n_dynamic'] > 0]
        nd = min((r['dyn_dist'] for r in dyn), default='')
        who = '안전 노드가 막음' if nav0 < n / 2 and lv not in ('', 0) else ('DWA가 섬(cmd_vel_nav 0)' if nav0 >= n / 2
                                                                         else '기타')
        print(f'  {seg[0]["t"]:7.1f}~{seg[-1]["t"]:7.1f} s ({seg[0]["x"]}, {seg[0]["y"]}) {"aisle_5" if seg[0]["in_zone"] else ""}'
              f' | {who} | 안전 최고 단계 {lv} 사유 {reasons[:3]} | DWA 0명령 {nav0}/{n} | 회피 모드 {av}/{n}'
              f' | 동적 트랙 프레임 {len(dyn)}/{n}, 최근접 {nd} m'
              f' {"id " + str(dyn[0]["dyn_id"]) + " @(" + str(dyn[0]["dyn_x"]) + "," + str(dyn[0]["dyn_y"]) + ")" if dyn else ""}')


if __name__ == '__main__':
    main()
