#!/usr/bin/env python3
"""식당 위치추정 지도: LiDAR가 실제로 보는 모양(보이는 메시)을 스캔 높이에서 잘라 그린다 (AMCL 전용, SLAM 아님).

    python3 restaurant_loc_map.py ../../simulation/amr_gazebo/worlds/restaurant.sdf maps/restaurant_loc.yaml \\
        [--png maps/restaurant_loc.png]

왜 따로 만드나: 경로용 정답 지도(restaurant_gt, restaurant_map.py)는 충돌 상자를 바닥부터 상판까지 통째로 칠한다
(테이블 0.75 x 1.2 m, 의자 0.40 x 0.36 m 덩어리). Gazebo LiDAR(gpu_lidar)는 충돌체가 아니라 보이는 메시를 보므로,
스캔 높이(지면 0.38 m)에는 테이블·의자 다리만 걸린다. AMCL likelihood field는 덩어리 안쪽이 모두 "장애물에 맞음"이라
다리 점이 덩어리 어디에 떨어져도 똑같이 맞다고 보고, 위치가 10~20 cm 미끄러진다 (12/2 실측, docs/algorithms/driving-budget.md).
그래서 경로는 restaurant_gt, 위치추정은 이 지도로 나눈다 (실제 현장도 위치추정 지도 ≠ 금지 구역 지도).

- 보이는 모양(visual)만 쓴다. 상자·원기둥은 스캔 높이에 걸리면 바닥 면을 칠하고, 저장소 안 OBJ 메시(model://)는
  삼각형을 높이 z에서 잘라 나온 선분을 칠한다. 저장소에 없는 Fuel 메시(https://, 주방 카운터·키오스크·자판기·
  쓰레기통)는 그 링크의 충돌 상자로 대신한다 (모두 속이 찬 물체라 단면 ≈ 충돌 상자)
- 높이 0.37·0.38·0.39 m 세 단면을 합친다 (LiDAR 0.38 m, 바퀴 흔들림 여유)
- 칸 0.025 m (얇은 다리가 칸 하나 넘게 남게), 원점·범위는 restaurant_gt와 같다 (map = world)
- 외벽 안쪽 바닥은 빈 칸(254), 바깥은 미관측(205), 물체는 점유(0)

PyYAML·numpy가 필요하다 (PNG는 PIL). ROS 없이 돈다.
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import restaurant_map as rm  # noqa: E402  (같은 폴더: 자세 읽기·원점·외벽 범위를 같이 쓴다)

RESOLUTION = 0.025
SCAN_HEIGHTS = (0.37, 0.38, 0.39)
SIZE = (int(round(rm.SIZE[0] * rm.RESOLUTION / RESOLUTION)), int(round(rm.SIZE[1] * rm.RESOLUTION / RESOLUTION)))
OCCUPIED, FREE, UNKNOWN = rm.OCCUPIED, rm.FREE, rm.UNKNOWN

_obj_cache = {}


def load_obj(path):
    """OBJ → (꼭짓점 N×3, 삼각형 M×3 인덱스). 다각형 면은 부채꼴로 나눈다."""
    if path not in _obj_cache:
        verts, faces = [], []
        with open(path, encoding='utf-8', errors='replace') as f:
            for line in f:
                if line.startswith('v '):
                    verts.append([float(v) for v in line.split()[1:4]])
                elif line.startswith('f '):
                    idx = [int(t.split('/')[0]) for t in line.split()[1:]]
                    idx = [i - 1 if i > 0 else len(verts) + i for i in idx]
                    faces += [(idx[0], idx[k], idx[k + 1]) for k in range(1, len(idx) - 1)]
        _obj_cache[path] = (np.array(verts, float), np.array(faces, int))
    return _obj_cache[path]


def slice_mesh(verts, faces, z):
    """삼각형을 평면 z로 잘라 나온 선분 (K×2×2, x·y)."""
    tri = verts[faces]                       # M×3×3
    d = tri[:, :, 2] - z
    above = d > 0
    n_above = above.sum(1)
    cut = (n_above == 1) | (n_above == 2)
    tri, d, above = tri[cut], d[cut], above[cut]
    segs = []
    for t, dd, ab in zip(tri, d, above):
        pts = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if ab[a] != ab[b]:
                s = dd[a] / (dd[a] - dd[b])
                pts.append(t[a, :2] + s * (t[b, :2] - t[a, :2]))
        if len(pts) == 2:
            segs.append(pts)
    return np.array(segs, float).reshape(-1, 2, 2)


def _place(xy, pose):
    x, y, _, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * xy[..., 0] - s * xy[..., 1], y + s * xy[..., 0] + c * xy[..., 1]], -1)


def _visuals(model, pose, models_dir, out):
    """모델 안 visual → out['prims'] [(cx, cy, yaw, hx, hy, zmin, zmax, kind)], out['segs'] [K×2×2 world],
    Fuel 메시면 그 링크 충돌체를 out['prims']에 (out['fallback'] 셈)."""
    for link in model.findall('link'):
        lp = rm._compose(pose, rm._pose(link))
        for vis in link.findall('visual'):
            vp = rm._compose(lp, rm._pose(vis))
            g = vis.find('geometry')
            box, cyl, mesh = g.find('box'), g.find('cylinder'), g.find('mesh')
            if box is not None:
                sx, sy, sz = (float(v) for v in box.find('size').text.split())
                out['prims'].append((vp[0], vp[1], vp[3], sx / 2, sy / 2, vp[2] - sz / 2, vp[2] + sz / 2, 'box'))
            elif cyl is not None:
                r, h = float(cyl.find('radius').text), float(cyl.find('length').text)
                out['prims'].append((vp[0], vp[1], 0.0, r, r, vp[2] - h / 2, vp[2] + h / 2, 'cyl'))
            elif mesh is not None:
                uri = mesh.find('uri').text.strip()
                if not uri.startswith('model://'):
                    out['prims'] += rm._model_shapes(_one_link(link), pose, models_dir)
                    out['fallback'].append(model.get('name'))
                    continue
                verts, faces = load_obj(os.path.join(models_dir, uri[len('model://'):]))
                sc = mesh.find('scale')
                scale = np.array([float(v) for v in sc.text.split()]) if sc is not None else np.ones(3)
                v = verts * scale
                v[:, 2] += vp[2]
                for z in SCAN_HEIGHTS:
                    segs = slice_mesh(v, faces, z)
                    if len(segs):
                        out['segs'].append(_place(segs, vp))
    for inc in model.findall('include'):
        uri = inc.find('uri').text.strip()
        sdf = ET.parse(os.path.join(models_dir, uri[len('model://'):], 'model.sdf')).getroot()
        m = sdf.find('model')
        _visuals(m, rm._compose(rm._compose(pose, rm._pose(inc)), rm._pose(m)), models_dir, out)


def _one_link(link):
    """링크 하나만 든 임시 모델 (rm._model_shapes에 넘기려고)."""
    m = ET.Element('model')
    m.append(link)
    return m


def load_visuals(sdf_path):
    world = ET.parse(sdf_path).getroot().find('world')
    models_dir = os.path.join(os.path.dirname(os.path.abspath(sdf_path)), '..', 'models')
    out = {'prims': [], 'segs': [], 'fallback': []}
    for m in world.findall('model'):
        _visuals(m, rm._pose(m), models_dir, out)
    for inc in world.findall('include'):
        root = ET.Element('model')
        root.append(inc)
        _visuals(root, (0.0, 0.0, 0.0, 0.0), models_dir, out)
    return out


def cell_centers():
    w, h = SIZE
    xs = rm.ORIGIN[0] + (np.arange(w) + 0.5) * RESOLUTION
    ys = rm.ORIGIN[1] + (h - 1 - np.arange(h) + 0.5) * RESOLUTION
    return np.meshgrid(xs, ys)


def rasterize(vis):
    wx, wy = cell_centers()
    img = np.where((np.abs(wx) < rm.INSIDE[0]) & (np.abs(wy) < rm.INSIDE[1]), FREE, UNKNOWN).astype(np.uint8)
    n_prim = 0
    for cx, cy, yaw, hx, hy, zmin, zmax, kind in vis['prims']:
        if not any(zmin <= z <= zmax for z in SCAN_HEIGHTS):
            continue
        n_prim += 1
        dx, dy = wx - cx, wy - cy
        if kind == 'cyl':
            inside = dx * dx + dy * dy < hx * hx
        else:
            c, s = math.cos(-yaw), math.sin(-yaw)
            inside = (np.abs(c * dx - s * dy) < hx) & (np.abs(s * dx + c * dy) < hy)
        # 칸보다 얇은 물체도 남게: 칸 중심이 안이 아니어도 중심 칸은 칠한다
        inside[_cell(cx, cy)] = True
        img[inside] = OCCUPIED
    n_seg = 0
    for segs in vis['segs']:
        for (x0, y0), (x1, y1) in segs:
            k = max(2, int(math.hypot(x1 - x0, y1 - y0) / (RESOLUTION / 4)) + 1)
            for t in np.linspace(0.0, 1.0, k):
                r, c = _cell(x0 + t * (x1 - x0), y0 + t * (y1 - y0))
                if 0 <= r < SIZE[1] and 0 <= c < SIZE[0]:
                    img[r, c] = OCCUPIED
            n_seg += 1
    return img, n_prim, n_seg


def _cell(x, y):
    col = int(math.floor((x - rm.ORIGIN[0]) / RESOLUTION))
    row = SIZE[1] - 1 - int(math.floor((y - rm.ORIGIN[1]) / RESOLUTION))
    return min(max(row, 0), SIZE[1] - 1), min(max(col, 0), SIZE[0] - 1)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('sdf')
    ap.add_argument('out_yaml')
    ap.add_argument('--png', help='README 표시용 PNG')
    a = ap.parse_args(argv)

    vis = load_visuals(a.sdf)
    img, n_prim, n_seg = rasterize(vis)
    base = os.path.splitext(a.out_yaml)[0]
    with open(base + '.pgm', 'wb') as f:
        f.write(f'P5\n{SIZE[0]} {SIZE[1]}\n255\n'.encode() + img.tobytes())
    with open(a.out_yaml, 'w', encoding='utf-8') as f:
        f.write('# 식당 위치추정 지도: 보이는 메시를 LiDAR 높이(0.37~0.39 m)에서 자른 단면 - AMCL 전용, 경로는 restaurant_gt\n'
                '# (amr_mapping tools/restaurant_loc_map.py, SLAM 아님). map = world, map_origin_in_world [0, 0, 0]\n'
                f'image: {os.path.basename(base)}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
                f'origin: [{rm.ORIGIN[0]}, {rm.ORIGIN[1]}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'{base}.pgm: {SIZE[0]}x{SIZE[1]} 칸, {RESOLUTION} m, 상자·원기둥 {n_prim}개, 메시 단면 선분 {n_seg}개, '
          f'Fuel 메시 → 충돌 상자 {len(vis["fallback"])}개, 점유 {int((img == OCCUPIED).sum())}칸')
    if a.png:
        from PIL import Image
        Image.fromarray(img).save(a.png)
        print(f'PNG: {a.png}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
