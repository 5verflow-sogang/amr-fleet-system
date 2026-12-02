#!/usr/bin/env python3
"""장면 실행 하나를 위에서 본 짧은 영상으로: 지도 + 로봇 몸(정답 위치) + 손님 + 지나온 자국. 자연스러움을 눈으로 본다.

    python3 tools/harness/scene_clip.py <run_dir>                 # <run_dir>/scene_clip.mp4 (ffmpeg 없으면 .gif)
    python3 tools/harness/scene_clip.py <run_dir> --speed 4 --fps 10 --pad 2.0 --out clip.mp4

scene_drive.json(정답 위치 10 Hz)만 읽고 ROS가 필요 없다 (맥에서 numpy·matplotlib·pyyaml, 예: uv run --with ...).
지도는 저장소 amr_mapping restaurant_gt (--map으로 바꾼다). 보이는 범위는 로봇·손님이 지나간 곳 + pad [m].
시각은 시뮬레이션 초, --speed배로 빠르게 (기본 2배). 그림 글자는 영어 (이미지에 한글 글꼴이 없다).
Gazebo 화면 영상(카메라 시점)이 필요하면 rosbag을 Gazebo로 다시 재생해 찍는다 (시나리오 영상 도구, 이 파일 범위 밖).
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
MAP = HERE.parents[1] / 'src' / 'localization' / 'amr_mapping' / 'maps' / 'restaurant_gt.yaml'
BODY = (0.565, 0.537)       # 서빙 로봇 몸 길이 x 폭 [m]
GUEST_R = 0.25
COLORS = ['tab:blue', 'tab:orange', 'tab:green', 'tab:purple', 'tab:brown']


def read_pgm(path: Path):
    import numpy as np
    data = path.read_bytes()
    parts, pos = [], 0
    while len(parts) < 4:       # P5, w, h, max (주석 줄 건너뜀)
        end = data.index(b'\n', pos)
        line = data[pos:end]
        pos = end + 1
        if line.startswith(b'#'):
            continue
        parts += line.split()
    w, h = int(parts[1]), int(parts[2])
    return np.frombuffer(data[pos:pos + w * h], np.uint8).reshape(h, w)


def at(series, t):
    """[(t, x, y, yaw?)] 중 t 이하 마지막 표본 (없으면 None)."""
    lo, hi = 0, len(series)
    while lo < hi:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            lo = mid + 1
        else:
            hi = mid
    return series[lo - 1] if lo else None


def body_corners(x, y, yaw, length=BODY[0], width=BODY[1]):
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(length / 2, width / 2), (length / 2, -width / 2), (-length / 2, -width / 2), (-length / 2, width / 2)]
    return [(x + px * c - py * s, y + px * s + py * c) for px, py in pts]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir')
    ap.add_argument('--map', default=str(MAP))
    ap.add_argument('--speed', type=float, default=2.0, help='시뮬레이션 시간 몇 배로 (기본 2)')
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--pad', type=float, default=1.5, help='지나간 곳 바깥 여백 [m]')
    ap.add_argument('--out', default=None)
    a = ap.parse_args(argv)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import yaml
    from matplotlib import animation
    from matplotlib.patches import Circle, Polygon

    run = Path(a.run_dir)
    drive = json.loads((run / 'scene_drive.json').read_text(encoding='utf-8'))
    title = run.name
    res_path = run / 'scene_result.json'
    if res_path.exists():
        res = json.loads(res_path.read_text(encoding='utf-8'))
        title = f"{res['scene']}: {'PASS' if res['passed'] else 'FAIL'}"
    gt = {k: v for k, v in drive['gt'].items() if v}
    guests = {k: v for k, v in drive.get('guests', {}).items() if v}
    meta = yaml.safe_load(Path(a.map).read_text(encoding='utf-8'))
    img = read_pgm(Path(a.map).parent / meta['image'])
    res_m, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = img.shape
    pts = [(p[1], p[2]) for s in list(gt.values()) + list(guests.values()) for p in s]
    x0, x1 = min(p[0] for p in pts) - a.pad, max(p[0] for p in pts) + a.pad
    y0, y1 = min(p[1] for p in pts) - a.pad, max(p[1] for p in pts) + a.pad
    t_start = drive.get('start_t') or min(s[0][0] for s in gt.values())
    t_end = drive.get('end_t') or max(s[-1][0] for s in gt.values())
    dt = a.speed / a.fps
    frames = max(1, int((t_end - t_start) / dt) + 1)
    goals = {r: g for r, g in drive.get('goals', {}).items()}

    fig, ax = plt.subplots(figsize=(7, 7 * (y1 - y0) / max(x1 - x0, 1e-3) + 0.6), dpi=100)
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=(ox, ox + w * res_m, oy, oy + h * res_m), origin='upper')
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    trails, bodies, labels = {}, {}, {}
    for i, rid in enumerate(sorted(gt)):
        col = COLORS[i % len(COLORS)]
        trails[rid], = ax.plot([], [], '-', color=col, lw=1.2, alpha=0.7)
        bodies[rid] = ax.add_patch(Polygon(body_corners(0, 0, 0), closed=True, fc=col, ec='k', alpha=0.8))
        labels[rid] = ax.text(0, 0, rid[-2:], fontsize=8, ha='center', va='center', color='w')
    gpatch = {gid: ax.add_patch(Circle((0, 0), GUEST_R, fc='tab:red', ec='k', alpha=0.8)) for gid in guests}
    clock = ax.text(0.01, 0.99, '', transform=ax.transAxes, va='top', fontsize=10,
                    bbox={'fc': 'w', 'alpha': 0.8, 'lw': 0})
    ax.set_title(f'{title}  (x{a.speed:g})', fontsize=10)

    def draw(k):
        t = t_start + k * dt
        for rid, s in gt.items():
            p = at(s, t)
            if p is None:
                continue
            past = [q for q in s if q[0] <= t]
            trails[rid].set_data([q[1] for q in past], [q[2] for q in past])
            bodies[rid].set_xy(body_corners(p[1], p[2], p[3]))
            labels[rid].set_position((p[1], p[2]))
            g = goals.get(rid) or {}
            if g.get('arrived_t') is not None and t >= g['arrived_t']:
                bodies[rid].set_alpha(0.4)
        for gid, s in guests.items():
            p = at(s, t)
            if p is not None:
                gpatch[gid].center = (p[1], p[2])
        clock.set_text(f't = {t - t_start:5.1f} s')
        return []

    anim = animation.FuncAnimation(fig, draw, frames=frames, blit=False)
    out = Path(a.out) if a.out else run / ('scene_clip.mp4' if shutil.which('ffmpeg') else 'scene_clip.gif')
    if out.suffix == '.mp4':
        anim.save(out, writer=animation.FFMpegWriter(fps=a.fps, bitrate=1800))
    else:
        anim.save(out, writer=animation.PillowWriter(fps=a.fps))
    # 마지막 장면 한 장 (보고서·메시지용)
    draw(frames - 1)
    fig.savefig(out.with_suffix('.png'))
    print(f'{out} ({frames} 장, 시뮬 {t_end - t_start:.1f} s, x{a.speed:g})')


if __name__ == '__main__':
    main()
