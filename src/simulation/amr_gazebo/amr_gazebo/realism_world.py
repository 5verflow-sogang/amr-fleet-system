"""시연 월드에 사람이 일하는 모습을 붙인 월드 파일을 만든다 (world.launch.py realism:=...). 원래 월드 파일은 바꾸지 않는다.

12/5 연우: "테이블마다 키오스크, 매장마다 직원. 매장에선 직원이 음식을 로봇에 싣고, 테이블에선 배달이면 손님이 음식을 내리고
회수면 빈 그릇을 올린다." 계약 ~/Downloads/시연이야기_1205/계약_주고받기.md. 바탕 = 옛 식당 월드(restaurant.sdf, 기둥 있음).

항목 (쉼표로 고름, 기본 off = 원래 월드 그대로). 표시 = ① 로봇 라이다(0.38 m)·CCTV에 보이나 ② RTF ③ 판 사건 연동
  handoff  음식·빈 그릇 모형이 카운터 → 쟁반 → 식탁, 식탁 → 쟁반 → 퇴식 선반으로 옮겨진다 (플러그인 amr_fleet_handoff_system이
           Gazebo 안에서 /fleet/task_status 구독). 그릇은 충돌체 없음·0.73 m 이상.         ① 안 보임 ② 작음 ③ 있음
           사람 쪽(손님이 일어나 받기·/fleet/handoff_done)은 dynamic_obstacles_node가 같은 손님 시각표(handoff_story.GUEST)로 한다 —
           system.launch가 realism에 handoff가 있으면 손님 노드에 정차 자리 파일을 넘긴다.
  staff    매장 카운터 뒤마다 직원 한 명(6) + 퇴식구 직원 한 명: 걷고 서고 손 뻗는 사람 actor (손님과 같은 models/guest_actor).
           몸은 보이지 않는 static 모델(충돌체 없음), 플러그인이 대본대로 옮기고 내려 손을 뻗게 한다 (handoff.hpp Script).
           매장 직원은 카운터 +x 끝 칸(PASS_M)으로 나와 로봇 옆(정차 자리 x+0.72, y+0.3)에서 음식을 싣고 '출발'을 누른 뒤 돌아간다
           (12/5 연우가 (가)를 고름, 정지 화면 비교). 매장은 벽으로 닫혀 있어 그 칸을 겉모양으로만 비운다(문 없는 빈칸,
           12/5 연우; 충돌체 그대로). 싣는 동안 로봇은 서 있고, 로봇이 떠날 때(신호 + 2 s) 직원은 로봇 가운데에서
           0.89 m 넘게·떠나는 길 옆 0.8 m 넘게 물러나 있다 (test_handoff WalkOutStaffClearsDepartingRobots).
           ① 나온 직원·퇴식구 직원은 로봇 라이다에 보인다 — 추적 노드가 사람 트랙으로 잡는다(현실과 같음). 카운터 뒤 제자리에서는
              카운터(0.9 m)에 가려 안 보인다. CCTV YOLO는 사람으로 센다(label 1) — 현실과 같음.
           ② actor 7개 (손님 20 + 7)  ③ 사람 동작만 (로봇 판 사건으로 움직인다)
  staffreach staff와 같되 매장 직원이 카운터 뒤에서 팔만 뻗는다 (10:0x 안, 정지 화면 (나)). 카운터 깊이 때문에 실제 손은 쟁반에
           안 닿아 그릇이 약 1 m 미끄러진다. staffout은 staff의 옛 이름 (같은 것)
  staffidle=tidy|look  (시안, 12/5 총괄 1) 퇴식구 직원이 한가할 때 30 s마다 움직인다: tidy = 선반 옆으로 가 그릇 정리,
           look = 제자리에서 두 선반을 둘러보고 손을 뻗어 정리. 로봇이 3.5 m 안에 오면 그쪽을 본다 (handoff.hpp Idle).
           ① 걸어 나가면 라이다에 보임(퇴식구 정차 자리 옆 0.7 m 안) ② 없음 ③ 없음
  carry    (12/5 연우 A안) 그릇을 든 직원·손님이 두 손으로 허리 앞에 받친다: 플러그인이 든 사람 이름을 gz 토픽
           /guest_actor/carry/staff·/guest로 내고(actor가 carry·carry_walk를 고름, guest-mix), 쟁반 가운데를 몸 앞 0.24 m·
           밑면 0.98 m에, 긴 변을 몸 좌우로 둔다 (CARRY_HOLD). handoff와 같이 쓴다.
           ① 없음(actor 팔만, 다리·몸 그대로) ② 없음 ③ gz 토픽 2개 (ROS·DDS 아님)
  kiosk    4인 테이블 t01~t15마다 주문 태블릿 거치대 (로봇 반대쪽 끝, 상판 위). ① 안 보임(0.73 m 위) ② 작음 ③ 없음
  follow=<로봇>  그 로봇을 따라가는 카메라 (토픽 /realism/follow/image).     ① 없음 ② 카메라 1대 렌더 ③ 로봇 자세만 읽음
"""
import inspect
import math
import os
import re

from amr_gazebo import handoff_story
from amr_gazebo.guest_actor_sdf import actor_element

FOLLOW_TOPIC = '/realism/follow/image'
ITEMS = ('handoff', 'staff', 'staffout', 'staffreach', 'staffidle', 'carry', 'kiosk', 'follow')
IDLE_STYLES = ('tidy', 'look')
STAFF_BACK_M = 0.25          # 카운터 뒷면에서 직원 몸 가운데까지
STAFF_REACH_Z = -0.07        # 손 뻗는 직원 몸 높이 (amr_guest_actor reach_z -0.05 아래)
RETURN_STAFF = 'staff_return'
RETURN_STAFF_FWD_M = 0.7     # 퇴식구 직원 제자리: 선반 가운데에서 홀 쪽으로 (선반 y -7.6 → -6.9, 장면표 W7)
STAFF_SIDE_M = 0.72          # 직원이 서는 자리 = 정차 자리에서 틈 쪽으로 (로봇 몸 반폭 0.27 + 0.45)
STAFF_SIDE_Y_M = 0.3         # 정차 자리보다 카운터 쪽으로: 0.1이면 로봇이 떠날 때 동남쪽 배달 길 옆 0.76 m로 사람 대기(옆 0.72 m)
                             # 바로 바깥이었다 → 0.3이면 0.87 m. 카운터 앞면(4.63)까지 몸(0.25) 뒤 0.08 m 남는다 (12/5)
KITCHEN_GAP_M = 0.06         # 주방 윗면 앞에서 직원 몸까지 (몸 반지름 STAFF_BACK_M 밖)
TABLE_RE = re.compile(r't\d\d$')
RETURN_RACK_FRONT_M = 0.5    # 퇴식구 직원이 선반 옆에 서는 y: 선반 가운데에서 홀 쪽으로 (선반 반깊이 0.34 + 0.16). 선반 y(-7.6)에 서면
                             # 선반 사이 카운터(dish_return_counter 1, y -8.0~-7.4) 안으로 몸이 빠진다 (12/5 총괄 ②)
CARRY_HOLD = (0.24, 0.988, 0.0, round(math.pi / 2, 4))  # 든 쟁반 (앞, 윗면 높이 = 밑면 0.98 + 두께 0.008, 왼쪽, 방향) — 쟁반들기 A안
RETURN_SIDE_M = 0.7          # 퇴식구 직원이 그릇을 받는 자리: 선반 x에서 제자리 쪽으로
PASS_M = 0.6                 # 나오는 직원이 지나는 카운터 +x 끝 칸 폭. 매장은 칸막이·앞 기둥·뒷벽으로 닫혀 있고 카운터(2.29 m)가
                             # 앞 기둥 사이를 꽉 채워 돌아 나올 길이 없다 (12/5). 겉모양만 이 칸을 열고 충돌체(0.74 x 2.29)는 그대로


def parse(spec):
    """'handoff,staff,kiosk,follow=amr_02' → {'handoff': True, ..., 'follow': 'amr_02'}. off·빈 값 → {}"""
    spec = (spec or '').strip()
    if spec in ('', 'off', 'false'):
        return {}
    out = {}
    for item in spec.split(','):
        k, _, v = item.strip().partition('=')
        if k not in ITEMS:
            raise ValueError(f'realism 항목 {k!r}를 모른다 (가능: {", ".join(ITEMS)})')
        if k == 'follow' and not v:
            raise ValueError('follow=<로봇 이름>으로 쓴다')
        if k == 'staffidle' and v not in IDLE_STYLES:
            raise ValueError(f'staffidle={"|".join(IDLE_STYLES)}로 쓴다')
        out[k] = v or True
    return out


def _rot(x, y, a):
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


def _models(src):
    """정적 모델 (이름, x, y, z, yaw, 몸체) 목록 (pose가 있는 것만)"""
    out = []
    for m in re.finditer(r'<model name="([^"]+)">(.*?)</model>', src, re.S):
        p = re.search(r'<pose>([^<]+)</pose>', m.group(2))
        if p:
            x, y, z, _, _, a = map(float, p.group(1).split())
            out.append((m.group(1), x, y, z, a, m.group(2)))
    return out


def surfaces(src):
    """그릇을 놓을 윗면 [(cx, cy, yaw, hx, hy, top)]: 높이 0.65~1.0 m·넓이 0.2 m² 넘는 충돌 상자 (식탁·카운터)
    + 퇴식 선반(dish_return_rack_N, 위에서 둘째 칸 0.935 m — 쟁반 높이와 비슷)"""
    out = []
    for name, X, Y, Z, A, body in _models(src):
        if 'chair' in name or 'bench' in name:
            continue
        if name.startswith('dish_return_rack_'):
            out.append((X, Y, A, 0.4, 0.34, 0.935))
            continue
        for c in re.finditer(r'<collision name="[^"]*">(?:<pose>([^<]+)</pose>)?<geometry><box><size>([^<]+)</size>', body):
            lx, ly, lz = map(float, (c.group(1) or '0 0 0 0 0 0').split()[:3])
            sx, sy, sz = map(float, c.group(2).split())
            top = Z + lz + sz / 2
            if 0.65 < top < 1.0 and sx * sy > 0.2:
                dx, dy = _rot(lx, ly, A)
                out.append((round(X + dx, 4), round(Y + dy, 4), round(A, 6), sx / 2, sy / 2, round(top, 4)))
    return out


def staff_poses(src, back=STAFF_BACK_M):
    """매장 카운터(stall_N_counter)마다 주방(stall_N_kitchen) 쪽으로 카운터 반폭 + back m, 카운터를 보고 선다.
    퇴식구 직원은 선반 둘(dish_return_rack_1·2) 가운데, 선반 앞면에서 0.2 m 앞에 북쪽(홀)을 보고 선다. [(이름, x, y, yaw)]"""
    ms = {n: (x, y, b) for n, x, y, _, _, b in _models(src)}
    out = []
    for n, (x, y, body) in sorted(ms.items()):
        k = ms.get(n.replace('_counter', '_kitchen')) if n.startswith('stall_') and n.endswith('_counter') else None
        if not k:
            continue
        ux, uy = k[0] - x, k[1] - y
        d = math.hypot(ux, uy) or 1.0
        box = re.search(r'<box><size>([^<]+)</size>', body)
        half = min(map(float, box.group(1).split()[:2])) / 2 if box else 0.37
        out.append(('staff_' + n[:-len('_counter')], round(x + ux / d * (half + back), 3),
                    round(y + uy / d * (half + back), 3), round(math.atan2(-uy, -ux), 4)))
    racks = sorted((x, y) for n, (x, y, _) in ms.items() if n.startswith('dish_return_rack_'))
    if len(racks) >= 2:
        x = (racks[0][0] + racks[-1][0]) / 2
        y = racks[0][1] + RETURN_STAFF_FWD_M
        out.append((RETURN_STAFF, round(x, 3), round(y, 3), round(math.pi / 2, 4)))
    return out


def staff_paths(src, stations, staff, out=True):
    """정차 자리마다 직원 길 {자리: (직원, 집는 점 번호, 제자리 방향, [(x, y), ...])} — 0 = 제자리, 마지막 = 놓는 점.
    매장(기본 out=True, 12/5 연우 (가)): 카운터 +x 끝 칸(PASS_M, 겉모양만 열림)으로 나와 로봇 옆(정차 자리 x+0.72, y+0.3)에서 싣는다.
    매장 out=False (realism staffreach, (나)): 카운터 뒤 제자리에서 팔을 뻗어 싣는다 (길 = 제자리 하나). 카운터가 깊어(0.74 m)
      실제 손은 쟁반에 안 닿는다 — 그릇이 손에서 쟁반까지 약 1 m 미끄러진다.
    퇴식구: 제자리(두 선반 사이) → 로봇 옆(선반 x에서 0.7 m 안쪽, 정차 자리 y-0.15)에서 받고 → 선반 옆으로 가 넣는다."""
    home = {n: (x, y, a) for n, x, y, a in staff}
    ms = {n: (x, y, b) for n, x, y, _, _, b in _models(src)}
    out_paths = {}
    for st, (sx, sy, _) in sorted(stations.items()):
        if st.startswith('stall_') and 'staff_' + st in home:
            hx, hy, ha = home['staff_' + st]
            pts = [(hx, hy)]
            c = ms.get(st + '_counter')
            if out and c:
                box = re.search(r'<box><size>([^<]+)</size>', c[2])
                dims = sorted(map(float, box.group(1).split()[:2])) if box else [0.74, 2.29]
                front = c[1] + math.copysign(dims[0] / 2, sy - c[1])      # 카운터 앞면 (로봇 쪽)
                gx = round(c[0] + dims[1] / 2 - PASS_M / 2, 3)               # 카운터 +x 끝 칸 가운데 (pass_counters)
                pick = 0
                k = ms.get(st + '_kitchen')
                if k:
                    # 주방 윗면에서 음식을 집어 들고 나온다 (12/5 총괄 3: 쟁반이 카운터 위에 손 없이 생겼다)
                    kb = re.search(r'<box><size>([^<]+)</size>', k[2])
                    kd = sorted(map(float, kb.group(1).split()[:2]))[0] if kb else 0.74
                    kf = k[1] - math.copysign(kd / 2 + STAFF_BACK_M + KITCHEN_GAP_M, k[1] - hy)
                    pts.append((hx, round(kf, 3)))
                    pick = 1
                pts += [(gx, hy), (gx, round(front + math.copysign(0.17, sy - c[1]), 3)), (round(sx + STAFF_SIDE_M, 3), round(sy + STAFF_SIDE_Y_M, 3))]
            else:
                pick = 0
            out_paths[st] = ('staff_' + st, pick, ha, pts)
        elif st.startswith('return_') and RETURN_STAFF in home:
            hx, hy, ha = home[RETURN_STAFF]
            racks = sorted((x, y) for n, (x, y, _) in ms.items() if n.startswith('dish_return_rack_'))
            if not racks:
                continue
            rx, ry = min(racks, key=lambda r: abs(r[0] - sx))
            px = round(rx + math.copysign(RETURN_SIDE_M, hx - rx), 3)
            out_paths[st] = (RETURN_STAFF, 1, ha, [(hx, hy), (px, round(sy - 0.15, 3)), (px, round(ry + RETURN_RACK_FRONT_M, 3))])
    return out_paths


def idle_spots(src, staff):
    """퇴식구 직원이 한가할 때 정리하는 자리 [(x, y, yaw)]: 선반마다 제자리 쪽 RETURN_SIDE_M 옆, 선반을 본다 (그릇 넣는 자리와 같다)"""
    home = {n: (x, y) for n, x, y, _ in staff}
    if RETURN_STAFF not in home:
        return []
    hx, _ = home[RETURN_STAFF]
    out = []
    for n, x, y, _, _, _ in sorted(_models(src)):
        if n.startswith('dish_return_rack_'):
            px = round(x + math.copysign(RETURN_SIDE_M, hx - x), 3)
            py = round(y + RETURN_RACK_FRONT_M, 3)
            ax, ay = x + math.copysign(0.3, px - x), y + 0.2              # 선반 앞면 안쪽 칸을 본다 (손 0.43 m 앞이 닿음)
            out.append((px, py, round(math.atan2(ay - py, ax - px), 4)))
    return out


def pass_counters(src):
    """매장 카운터(stall_N_counter) +x 끝 PASS_M을 겉모양으로 비운다: 카운터 모양(mesh)을 긴 쪽으로 줄여 -x 쪽에 붙인다.
    문 모델은 없다 (12/5 연우 "빈칸으로" — 반문 시안은 주방 쪽으로 열려 화면에 안 보였다). 충돌체는 그대로라
    라이다·지도·로봇 정차는 바뀌지 않는다. 모델 틀: +y = 카운터 긴 쪽(월드 +x)"""
    def one(m):
        head, rest = m.group(1), m.group(2)
        box = re.search(r'<box><size>([^<]+)</size>', rest)
        l = float(box.group(1).split()[1]) if box else 2.29
        return head + re.sub(r'<visual name="visual">(<pose>[^<]*</pose>)?<geometry><mesh>(<uri>[^<]+</uri>)</mesh>',
                             lambda v: f'<visual name="visual"><pose>0 {-PASS_M / 2:.3f} 0 0 0 0</pose><geometry><mesh>'
                                       f'{v.group(2)}<scale>1 {(l - PASS_M) / l:.4f} 1</scale></mesh>', rest, count=1)

    return re.sub(r'(<model name="stall_\d+_counter">)(.*?</model>)', one, src, flags=re.S)


# 태블릿 자리: 테이블 가운데에서 로봇 정차 반대쪽 끝으로 (m). 상판 반길이 0.6, 받침 반깊이 0.06 → 끝에서 1 cm 안.
# 0.42였을 때 끝 쪽 두 자리(w1·e1) 쟁반(0.42×0.32, 가운데 = 의자 앞 가장자리 0.15 안)과 받침 3.5×10 cm·화면 10.5 cm가 겹쳤다 (12/5 총괄).
# 0.53이면 받침 −0.59~−0.47, 쟁반 끝 −0.46 → 1 cm 띄움. 쟁반 자리를 옮기면 손님 앞에서 벗어나므로 태블릿을 옮긴다
KIOSK_END_M = 0.53


def kiosk_poses(src, stations):
    """4인 테이블 tNN마다 주문 태블릿: 로봇 정차 반대쪽 끝(가운데에서 KIOSK_END_M), 상판 위, 화면은 테이블 가운데 쪽. [(이름, x, y, z, yaw)]"""
    ms = {n: (x, y, b) for n, x, y, _, _, b in _models(src)}
    out = []
    for name, (sx, sy, syaw) in sorted(stations.items()):
        if not (len(name) == 3 and name[0] == 't' and name[1:].isdigit()) or name not in ms:
            continue
        cx, cy, body = ms[name]
        top = re.search(r'<collision name="top"><pose>[^<]*?([\d.]+) 0 0 0</pose><geometry><box><size>[^<]*? ([\d.]+)</size>', body)
        z = (float(top.group(1)) + float(top.group(2)) / 2) if top else 0.727
        ux, uy = math.cos(syaw), math.sin(syaw)          # 로봇이 보는 쪽 = 테이블 쪽
        out.append((f'kiosk_{name}', round(cx + ux * KIOSK_END_M, 3), round(cy + uy * KIOSK_END_M, 3), round(z, 3),
                    round(math.atan2(-uy, -ux), 4)))
    return out


def _cyl(name, x, y, z, r, h, rgb):
    c = ' '.join(f'{v:.3f}' for v in rgb)
    return (f'<visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length>'
            f'</cylinder></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>')


def _box(name, pose, size, rgb, emissive=None):
    c = ' '.join(f'{v:.3f}' for v in rgb)
    em = f'<emissive>{" ".join(f"{v:.3f}" for v in emissive)} 1</emissive>' if emissive else ''
    return (f'<visual name="{name}"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry>'
            f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>{em}</material></visual>')


_W = (0.95, 0.94, 0.92)
DISHES = {  # 원점 = 쟁반(또는 윗면) 가운데
    'a': [_cyl('bowl_rice', -0.08, 0.10, 0.035, 0.065, 0.07, _W), _cyl('rice', -0.08, 0.10, 0.071, 0.058, 0.004, (0.98, 0.98, 0.95)),
          _cyl('bowl_soup', -0.08, -0.08, 0.035, 0.075, 0.07, (0.25, 0.18, 0.12)), _cyl('soup', -0.08, -0.08, 0.068, 0.068, 0.004, (0.75, 0.35, 0.15)),
          _cyl('plate_side', 0.10, 0.0, 0.008, 0.09, 0.016, _W), _cyl('side', 0.10, 0.0, 0.022, 0.06, 0.014, (0.35, 0.6, 0.25))],
    'b': [_cyl('bowl_noodle', -0.02, 0.0, 0.045, 0.11, 0.09, (0.15, 0.15, 0.17)), _cyl('broth', -0.02, 0.0, 0.088, 0.10, 0.004, (0.85, 0.62, 0.35)),
          _cyl('topping', 0.0, 0.03, 0.092, 0.035, 0.006, (0.95, 0.85, 0.3)), _cyl('cup', 0.15, -0.14, 0.05, 0.035, 0.10, (0.8, 0.85, 0.9))],
    'c': [_cyl('plate', -0.03, 0.0, 0.008, 0.14, 0.016, _W), _cyl('meal', -0.06, 0.03, 0.03, 0.07, 0.03, (0.65, 0.38, 0.18)),
          _cyl('veg', 0.02, -0.05, 0.026, 0.045, 0.02, (0.3, 0.62, 0.25)), _cyl('sauce', 0.15, 0.13, 0.02, 0.03, 0.04, _W)],
    'dirty': [_cyl('stack1', -0.08, 0.08, 0.008, 0.12, 0.016, _W), _cyl('stack2', -0.08, 0.08, 0.024, 0.115, 0.016, _W),
              _cyl('stack3', -0.08, 0.08, 0.040, 0.11, 0.016, (0.9, 0.88, 0.85)), _cyl('bowl1', 0.10, -0.08, 0.035, 0.07, 0.07, (0.25, 0.18, 0.12)),
              _cyl('cup', 0.12, 0.14, 0.05, 0.035, 0.10, (0.8, 0.85, 0.9))],
}
# 쟁반 (그릇 아래 깔리는 갈색 쟁반, 음식·빈 그릇 공통)
_TRAY = _box('tray', '0 0 -0.004 0 0 0', '0.42 0.32 0.008', (0.42, 0.27, 0.15))

# 주문 태블릿 거치대: 원점 = 상판 위, +x = 화면이 보는 쪽. 받침 → 기둥 → 70° 세운 화면(검은 테·밝은 화면)
KIOSK = ''.join([
    _box('base', '0 0 0.006 0 0 0', '0.12 0.10 0.012', (0.18, 0.18, 0.2)),
    _box('stem', '-0.01 0 0.06 0 0 0', '0.02 0.03 0.1', (0.18, 0.18, 0.2)),
    _box('bezel', '0 0 0.15 0 -0.35 0', '0.012 0.24 0.17', (0.08, 0.08, 0.09)),
    _box('screen', '0.007 0 0.15 0 -0.35 0', '0.002 0.22 0.15', (0.85, 0.92, 1.0), emissive=(0.35, 0.45, 0.6)),
    _box('menu_band', '0.0085 0 0.205 0 -0.35 0', '0.001 0.22 0.03', (0.95, 0.55, 0.15), emissive=(0.5, 0.25, 0.05)),
])


def _free_model(name, visuals, pose='0 0 -5 0 0 0'):
    """충돌체 없는 움직이는 겉모습 모델 (중력 끔). 플러그인이 WorldPoseCmd로 옮긴다"""
    return (f'    <model name="{name}"><pose>{pose}</pose><link name="link"><gravity>false</gravity>'
            '<inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>'
            f'{visuals}</link></model>')


def _staff_elements(name, x, y, yaw, variant, carry=False):
    """보이지 않는 static 몸(충돌체 없음, 플러그인이 내리고 돌림) + 그 몸을 따라가는 actor.
    carry: realism carry일 때 actor에 들기 클립(carry_*·walk_back)과 <carry>를 넣는다 (12/5 guest-mix 요청 ②).
    actor_element의 carry 인자는 guest-mix 갈래에 있어, 없는 갈래에서는 넘기지 않는다 (합친 뒤에는 늘 넘김)"""
    body = (f'    <model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose>'
            '<link name="link"/></model>')
    kw = {'carry': True} if carry and 'carry' in inspect.signature(actor_element).parameters else {}
    return body + '\n    ' + actor_element(name, variant, **kw)


def build(src, opts, robots, stations=None):
    """원래 월드 SDF 글 → 항목을 붙인 월드 SDF 글. opts = parse() 결과, stations = 정차 자리 {이름: (x, y, yaw)}"""
    if not opts:
        return src
    if (opts.get('handoff') or opts.get('kiosk')) and not stations:
        raise ValueError('realism handoff·kiosk는 정차 자리(stations_restaurant.yaml)가 필요하다')
    add = []
    if (opts.get('staff') or opts.get('staffout')) and not opts.get('staffreach'):
        src = pass_counters(src)
    staff = staff_poses(src) if opts.get('staff') or opts.get('staffout') or opts.get('staffreach') else []
    for i, (name, x, y, yaw) in enumerate(staff):
        add.append(_staff_elements(name, x, y, yaw, (i * 3 + 1) % 8, bool(opts.get('carry'))))
    if opts.get('kiosk'):
        for name, x, y, z, yaw in kiosk_poses(src, stations):
            add.append(f'    <model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 {yaw}</pose>'
                       f'<link name="link">{KIOSK}</link></model>')
    follow = opts.get('follow')
    if opts.get('handoff') or follow:
        plugin = ['    <plugin filename="amr_fleet_handoff_system" name="amr_gazebo::FleetHandoff">',
                  '      <topic>/fleet/task_status</topic>']
        if opts.get('handoff'):
            for i, r in enumerate(robots):
                food = _TRAY + ''.join(DISHES['abc'[i % 3]])
                dirty = _TRAY + ''.join(DISHES['dirty'])
                add += [_free_model(f'food_{r}', food), _free_model(f'dirty_{r}', dirty),
                        _free_model(f'food_left_{r}', food), _free_model(f'dirty_left_{r}', dirty)]
                plugin.append(f'      <robot>{r}</robot>')
            # 식탁 접시: 식탁마다 3자리 (모양 a·b·c), 손님이 받은 음식이 일행이 떠날 때까지 남는다
            for tb in sorted(n for n in stations if TABLE_RE.match(n)):
                for k in range(3):
                    add.append(_free_model(f'plate_{tb}_{k}', _TRAY + ''.join(DISHES['abc'[k]])))
                plugin.append(f'      <table>{tb}</table>')
            plugin += [f'      <surface>{" ".join(map(str, f))}</surface>' for f in surfaces(src)]
            plugin += [f'      <station>{n} {x} {y} {a}</station>' for n, (x, y, a) in sorted(stations.items())]
            for st, (name, pick, yaw, pts) in staff_paths(src, stations, staff, not opts.get('staffreach')).items():
                xy = ' '.join(f'{x} {y}' for x, y in pts)
                plugin.append(f'      <staff_path>{st} {name} {pick} {yaw} {xy}</staff_path>')
            idle = opts.get('staffidle')
            if idle and staff:
                plugin.append(f'      <staff_idle>{RETURN_STAFF} {idle} {" ".join(f"{x} {y} {a}" for x, y, a in idle_spots(src, staff))}</staff_idle>')
            if opts.get('carry'):
                plugin += ['      <carry_signal>true</carry_signal>', f'      <carry_hold>{" ".join(map(str, CARRY_HOLD))}</carry_hold>']
            plugin.append(f'      <reach_z>{STAFF_REACH_Z}</reach_z>')
            plugin.append(f'      <guest_reach_z>{-0.05}</guest_reach_z>')
        if follow:
            add.append(_free_model('realism_follow',
                                   '<sensor name="follow" type="camera"><pose>0 0 0 0 0.36 0</pose><always_on>true</always_on>'
                                   f'<update_rate>30</update_rate><topic>{FOLLOW_TOPIC}</topic><camera><horizontal_fov>1.13446</horizontal_fov>'
                                   '<image><width>1920</width><height>1080</height><format>R8G8B8</format></image>'
                                   '<clip><near>0.1</near><far>60</far></clip></camera></sensor>', pose='0 0 3 0 0 0'))
            plugin += [f'      <follow_robot>{follow}</follow_robot>', '      <follow_model>realism_follow</follow_model>']
        plugin.append('    </plugin>')
        add.append('\n'.join(plugin))
    if not add:
        return src
    return src.replace('</world>', '\n'.join(add) + '\n  </world>', 1)


def log_lines(opts, world):
    """world.launch가 판 로그에 남길 줄. 판 관문(story_gate.py)이 'realism: ' 줄에서 handoff·staff·kiosk를 센다 (12/5 시연 검토)"""
    return [f'realism: {",".join(sorted(opts)) or "off"} → {world}']


def write(world_path, spec, robots, out_dir, stations_file=''):
    """꾸민 월드를 out_dir에 쓰고 경로를 돌려준다. spec이 off면 world_path 그대로"""
    opts = parse(spec)
    if not opts:
        return world_path
    stations = handoff_story.load_stations(stations_file) if stations_file else None
    src = open(world_path, encoding='utf-8').read()
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, 'realism_' + os.path.basename(world_path))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(build(src, opts, robots, stations))
    return out
