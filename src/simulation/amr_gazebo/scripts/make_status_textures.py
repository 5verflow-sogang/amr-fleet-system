#!/usr/bin/env python3
"""로봇 위 상태 표시 글자판 텍스처를 미리 그린다 (config/robot_status_display.yaml → models/robot_status/materials/textures).

    python3 scripts/make_status_textures.py            # 나눔스퀘어라운드 굵게 (apt fonts-nanum, OFL)

시뮬 중에는 글을 그리지 않는다: 시스템(src/robot_status_system.cpp)이 이 판들을 바꿔 끼우기만 해서 RTF를 깎지 않는다.
판 하나 = 한 칸 (번호 / 상태 글 / 목적지·배터리). 텍스처 위쪽 = 로봇 앞(+x), 왼쪽 = 로봇 왼쪽(+y).
"""
import argparse
import os
import re
import sys

import yaml
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
FONT = '/usr/share/fonts/truetype/nanum/NanumSquareRoundEB.ttf'
FONT_FALLBACK = '/usr/share/fonts/truetype/nanum/NanumSquareRoundB.ttf'
# number_label.xacro plate_colors와 같다 (1~10)
PLATE_COLORS = [(0.95, 0.75, 0.10), (0.15, 0.55, 0.95), (0.25, 0.75, 0.30), (0.95, 0.35, 0.30), (0.65, 0.40, 0.90),
                (0.10, 0.75, 0.75), (0.95, 0.55, 0.15), (0.90, 0.45, 0.70), (0.60, 0.60, 0.60), (0.55, 0.80, 0.20)]
SCREEN_BG = (18, 22, 30)


def rgb(c):
    return tuple(int(round(255 * v)) for v in c)


def station_label(name, rules):
    """스테이션 이름 → 목적지 글. 맞는 규칙이 없으면 None (긴 접두어 먼저, 한 글자 접두어는 뒤가 숫자일 때만)"""
    for rule in sorted(rules, key=lambda r: -len(r['prefix'])):
        p = rule['prefix']
        if not name.startswith(p):
            continue
        rest = name[len(p):]
        m = re.search(r'(\d+)$', rest)
        if len(p) == 1 and not rest.isdigit():
            continue
        n = str(int(m.group(1))) if m else ''
        return rule['text'].replace('{n}', n)
    return None


def font_of(size):
    path = FONT if os.path.exists(FONT) else FONT_FALLBACK
    return ImageFont.truetype(path, size)


def fit_text(draw, text, box_w, box_h, max_size):
    """여러 줄 글이 상자에 들어가는 가장 큰 글자 크기"""
    size = max_size
    while size > 8:
        f = font_of(size)
        l, t, r, b = draw.multiline_textbbox((0, 0), text, font=f, spacing=size // 6, align='center')
        if r - l <= box_w and b - t <= box_h:
            return f, (l, t, r, b)
        size -= 2
    f = font_of(size)
    return f, draw.multiline_textbbox((0, 0), text, font=f, spacing=size // 6, align='center')


def cell(w_m, h_m, ppm, text, bg, fg, accent=None, pad=0.08):
    """한 칸 그림. w_m = 로봇 y 방향(텍스처 가로), h_m = 로봇 x 방향(세로). accent: 왼쪽 색 띠"""
    w, h = int(round(w_m * ppm)), int(round(h_m * ppm))
    im = Image.new('RGB', (w, h), bg)
    d = ImageDraw.Draw(im)
    x0 = 0
    if accent is not None:
        x0 = int(h * 0.12)
        d.rectangle([0, 0, x0, h], fill=accent)
    pw, ph = int((w - x0) * pad), int(h * pad)
    f, (l, t, r, b) = fit_text(d, text, w - x0 - 2 * pw, h - 2 * ph, int(h * 0.9))
    cx = x0 + (w - x0) / 2
    d.multiline_text((cx - (r - l) / 2 - l, h / 2 - (b - t) / 2 - t), text, font=f, fill=fg,
                     spacing=f.size // 6, align='center')
    return im


def build(cfg, stations, out):
    os.makedirs(out, exist_ok=True)
    s = cfg['screen']
    ppm = s['px_per_m']
    row1, row2 = s['row1_x'], s['size_x'] - s['row1_x']
    num_w, state_w, dest_w = s['number_y'], s['size_y'] - s['number_y'], s['size_y']
    made = []

    def save(im, name):
        im.save(os.path.join(out, name), optimize=True)
        made.append(name)

    for n in range(1, 11):
        bg = rgb(PLATE_COLORS[(n - 1) % len(PLATE_COLORS)])
        save(cell(num_w, row1, ppm, str(n), bg, (15, 15, 15), pad=0.06), f'num_{n}.png')
    for key, st in cfg['states'].items():
        col = rgb(cfg['colors'][st['color']])
        save(cell(state_w, row1, ppm, st['text'].replace('\\n', '\n'), SCREEN_BG, (255, 255, 255), accent=col),
             f'state_{key}.png')
    for name in stations:
        label = station_label(name, cfg['destinations'])
        if label:
            save(cell(dest_w, row2, ppm, '→ ' + label, SCREEN_BG, (255, 236, 150), pad=0.12), f'dest_{name}.png')
    step = cfg['battery_step']
    for p in range(0, 101, step):
        save(cell(dest_w, row2, ppm, f'배터리 {p} %', SCREEN_BG, (150, 240, 245), pad=0.12), f'batt_{p}.png')
    save(Image.new('RGB', (8, 8), SCREEN_BG), 'blank.png')
    return made


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=os.path.join(PKG, 'config', 'robot_status_display.yaml'))
    ap.add_argument('--stations', default=None, help='스테이션 yaml (기본: 설정의 stations_file을 amr_fleet_manager/config에서)')
    ap.add_argument('--out', default=os.path.join(PKG, 'models', 'robot_status', 'materials', 'textures'))
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.config, encoding='utf-8'))
    st_path = a.stations or os.path.join(PKG, '..', '..', 'fleet', 'amr_fleet_manager', 'config', cfg['stations_file'])
    st = yaml.safe_load(open(st_path, encoding='utf-8'))
    names = list((st.get('stations') or st).keys()) if isinstance(st, dict) else []
    made = build(cfg, names, a.out)
    print(f'{len(made)}개 → {a.out}')


if __name__ == '__main__':
    sys.exit(main())
