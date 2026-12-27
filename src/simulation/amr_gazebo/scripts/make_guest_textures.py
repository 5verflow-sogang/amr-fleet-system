#!/usr/bin/env python3
"""재생 키트 손님 옷 8벌: 원본 MaleVisitor.png(얼굴·주름·머리결 있음)를 바탕으로 셔츠·바지·머리·피부 색만 바꾼다.
    python3 make_guest_textures.py <MaleVisitor.png> <키트>/models/guest_actor/materials/textures
밝기(주름·그림자)는 그대로 두고 색만 바꾼다: 새 색 × (픽셀 밝기 / 그 부위 밝기 중앙값).
부위 나누기(색·위치)는 sim-realism make_textures.py와 같은 규칙 (셔츠 보라, 바지 오른쪽 가운데 베이지 상자, 머리 오른쪽 아래 회색)."""
import colorsys
import os
import sys

import numpy as np
from PIL import Image

src, out = sys.argv[1], sys.argv[2]
img = np.asarray(Image.open(src).convert('RGB')).astype(float) / 255
H, W, _ = img.shape
hsv = np.vectorize(colorsys.rgb_to_hsv)(img[..., 0], img[..., 1], img[..., 2])
h, s, v = hsv[0] * 360, hsv[1], hsv[2]
y, x = np.mgrid[0:H, 0:W]
shirt = (h > 230) & (h < 300) & (s > 0.2) & (y > 520)
pants = (x > 868) & (y > 222) & (y < 648) & (v > 0.25) & ~shirt
hair = (x > 595) & (y > 425) & (s < 0.2) & (v > 0.08) & ~pants
skin = (h < 40) & (s > 0.15) & (v > 0.3) & ~shirt & ~pants & ~hair
print({k: int(m.sum()) for k, m in dict(shirt=shirt, pants=pants, hair=hair, skin=skin).items()})

# 셔츠, 바지, 머리, 피부 배율(1 = 원본 피부) — 식당 손님처럼 흔한 옷
V = [((52, 84, 140), (45, 45, 52), (40, 30, 25), 1.00),
     ((236, 236, 230), (60, 76, 110), (25, 22, 20), 0.88),
     ((150, 40, 45), (205, 190, 160), (90, 60, 35), 1.03),
     ((60, 110, 75), (40, 40, 40), (20, 18, 16), 0.78),
     ((230, 180, 60), (35, 55, 90), (55, 40, 30), 0.95),
     ((95, 95, 100), (25, 25, 30), (120, 115, 110), 0.92),
     ((235, 140, 150), (90, 90, 95), (30, 25, 22), 1.02),
     ((30, 30, 35), (150, 130, 100), (45, 35, 28), 0.84)]
os.makedirs(out, exist_ok=True)
for k, (sh, pa, ha, sk) in enumerate(V):
    o = img.copy()
    for m, col in ((shirt, sh), (pants, pa), (hair, ha)):
        ref = np.median(v[m])
        o[m] = np.clip(np.array(col)[None] / 255 * (v[m] / ref)[:, None], 0, 1)
    o[skin] = np.clip(o[skin] * sk, 0, 1)
    Image.fromarray((o * 255).astype(np.uint8)).save(os.path.join(out, f'guest_{k}.png'))
print('ok', len(V))
