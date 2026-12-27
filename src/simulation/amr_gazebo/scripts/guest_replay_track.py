#!/usr/bin/env python3
"""재생 렌더용 손님 궤적: 판 기록 gt_poses.jsonl의 손님 몸 방향·앉음을 다시 계산해 같은 형식으로 쓴다.

    python3 guest_replay_track.py <판 결과>/gt_poses.jsonl <손님 yaml> -o gt_poses_guests.jsonl

- 손님 yaml = 그 판의 dynamic_obstacles_file (meta.json의 "guests", 예: dynamic_obstacles_restaurant_routine_peak.yaml).
  앉는 자리(steps의 seated: true 끝점)를 거기서 읽는다.
- 위치 x·y·시각은 기록 그대로 (정직성: 궤적은 판에서 실제 일어난 것). 바꾸는 것은 손님(crowd_·routine_) 몸 방향 yaw와
  앉음 표시 하나뿐: 걸으면 가는 방향, 서 있으면 가까운 로봇·도착 방향·옆 손님을 보며 가끔 둘러봄 (amr_gazebo.guest_facing,
  판 노드와 같은 규칙). 직원(staff_ 등)은 그대로 둔다.
- 줄 형식은 gt_poses 그대로 {"t", "robots", "guests": {id: [x, y, yaw, 위치 시각, ...]}}에 손님마다 6번째 값 z를 붙인다:
  앉아 있으면 -0.03, 아니면 0.0. 재생 도구가 손님 몸 모델을 set_pose로 옮길 때 z로 쓰면 actor 플러그인(amr_guest_actor)이
  앉는 동작을 고른다 (seated_z -0.015).
- 판 로직(obstacle_motion·노드)은 건드리지 않는다. rclpy 없이 돈다 (numpy·pyyaml).
"""

import argparse
import json
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from amr_gazebo.guest_facing import MOVING_SPEED, GuestFacing  # noqa: E402

SEAT_R = 0.3          # 앉는 자리 끝점에서 이 거리 [m] 안에 멈춰 있으면 앉음
SEATED_Z = -0.03      # 앉은 손님 몸 z (actor 플러그인 seated_z -0.015보다 낮게)
CUSTOMER = ('crowd_', 'routine_', 'party_')     # party_ = 시연 3 앉은 일행 (12/5 빠지던 것)


def seats_of(spec_path):
    specs = yaml.safe_load(open(spec_path))['obstacles']
    return {s['id']: [tuple(st['path'][-1][:2]) for st in s.get('steps', []) if st.get('seated')] for s in specs}


def rewrite(rows, seats):
    """rows(gt_poses 줄 dict들)의 손님 yaw를 다시 계산하고 z를 붙인다 (rows를 고쳐서 돌려준다)."""
    if not rows:
        return rows
    ids = [g for g in rows[0]['guests'] if g.startswith(CUSTOMER)]
    fac = {g: GuestFacing(g, rows[0]['guests'][g][2]) for g in ids}
    yaw = {g: rows[0]['guests'][g][2] for g in ids}
    prev = {g: rows[0]['guests'][g][:2] for g in ids}
    tprev = rows[0]['t']
    for r in rows:
        dt = max(r['t'] - tprev, 1e-3)
        tprev = r['t']
        robots = {n: tuple(v[:2]) for n, v in r.get('robots', {}).items()}
        pos, vel, seated = {}, {}, {}
        for g in ids:
            if g not in r['guests']:
                continue
            x, y = r['guests'][g][:2]
            vx, vy = (x - prev[g][0]) / dt, (y - prev[g][1]) / dt
            if math.hypot(vx, vy) < MOVING_SPEED:
                vx = vy = 0.0
            prev[g] = (x, y)
            pos[g], vel[g] = (x, y), (vx, vy)
            seated[g] = vx == 0.0 and vy == 0.0 and any(math.dist((x, y), s) < SEAT_R for s in seats.get(g, []))
        idle = [g for g in pos if not seated[g] and vel[g] == (0.0, 0.0)]
        for g in pos:
            peers = [pos[o] for o in idle if o != g]
            _, _, wz = fac[g].twist(pos[g], yaw[g], vel[g], r['t'], seated[g], robots, peers, dt)
            yaw[g] = math.atan2(math.sin(yaw[g] + wz * dt), math.cos(yaw[g] + wz * dt))
            v = list(r['guests'][g])
            v[2] = round(yaw[g], 4)
            while len(v) < 5:
                v.append(0.0)
            r['guests'][g] = v[:5] + [SEATED_Z if seated[g] else 0.0]
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('gt_poses')
    ap.add_argument('guests_yaml')
    ap.add_argument('-o', '--out', required=True)
    a = ap.parse_args()
    rows = [json.loads(line) for line in open(a.gt_poses) if line.strip()]
    rows = rewrite(rows, seats_of(a.guests_yaml))
    with open(a.out, 'w') as f:
        for r in rows:
            f.write(json.dumps(r, separators=(',', ':')) + '\n')
    n_seat = sum(1 for r in rows for v in r['guests'].values() if len(v) > 5 and v[5] < 0)
    print(f'{a.out}: {len(rows)}줄, 앉은 손님-줄 {n_seat}개')


if __name__ == '__main__':
    main()
