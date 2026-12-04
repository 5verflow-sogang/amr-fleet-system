"""판 월드를 '진짜같이' 꾸민 월드 파일을 만든다 (world.launch.py realism:=...). 원래 월드 파일은 바꾸지 않는다.

항목 (쉼표로 고름, 기본 off = 원래 월드 그대로). 라이다(0.38 m)·CCTV에 보일 수 있는 것만 여기 스위치로 둔다.
라이다 위로만 보이는 층(장식·조명 기즈모 끔·그림자)은 worlds/restaurant.sdf에 늘 켜져 있다.
  handoff  쟁반 음식: 판 /fleet/task_status에 맞춰 카운터 → 쟁반 → 식탁 (플러그인 amr_fleet_handoff_system).
           접시는 충돌체 없음·0.73 m 이상.                                ① 없음 ② 작음 ③ 판 사건 연동 (Gazebo 안 구독, 새 프로세스 없음)
  staff    카운터마다 직원 한 명 (카운터 뒤, 서 있는 사람 메시, 충돌체 없음).
           ① 로봇 라이다는 카운터(0.9 m)에 가려 못 볼 것(모름). CCTV YOLO는 사람으로 센다 — 혼잡도 구역(y ≤ 4.63) 밖이지만
           발이 가려 바닥 투영이 당겨지면 매장 앞 구역에 들어갈 수 있음 → 입구 시험에서 켬/끔 비교  ② 작음  ③ 없음
  follow=<로봇>  그 로봇을 따라가는 카메라 (토픽 /realism/follow/image).     ① 없음 ② 카메라 1대 렌더 ③ 로봇 자세만 읽음
"""
import math
import os
import re

FOLLOW_TOPIC = '/realism/follow/image'
ITEMS = ('handoff', 'staff', 'follow')


def parse(spec):
    """'handoff,staff,follow=amr_02' → {'handoff': True, 'staff': True, 'follow': 'amr_02'}. off·빈 값 → {}"""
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
        out[k] = v or True
    return out


def _rot(x, y, a):
    return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


def _models(src):
    """정적 모델 (이름, x, y, z, yaw, 몸체) 목록"""
    out = []
    for m in re.finditer(r'<model name="([^"]+)">(.*?)</model>', src, re.S):
        p = re.search(r'<pose>([^<]+)</pose>', m.group(2))
        if p:
            x, y, z, _, _, a = map(float, p.group(1).split())
            out.append((m.group(1), x, y, z, a, m.group(2)))
    return out


def surfaces(src):
    """접시를 놓을 윗면: 높이 0.65~1.0 m·넓이 0.2 m² 넘는 충돌 상자 (식탁·카운터) + 퇴식대. [(cx, cy, yaw, hx, hy, top)]"""
    out = []
    for name, X, Y, Z, A, body in _models(src):
        if 'chair' in name:
            continue
        for c in re.finditer(r'<collision name="[^"]*">(?:<pose>([^<]+)</pose>)?<geometry><box><size>([^<]+)</size>', body):
            lx, ly, lz = map(float, (c.group(1) or '0 0 0 0 0 0').split()[:3])
            sx, sy, sz = map(float, c.group(2).split())
            top = Z + lz + sz / 2
            if 0.65 < top < 1.0 and sx * sy > 0.2:
                dx, dy = _rot(lx, ly, A)
                out.append((round(X + dx, 4), round(Y + dy, 4), round(A, 6), sx / 2, sy / 2, round(top, 4)))
    for inc in re.finditer(r'<include><uri>model://restaurant_dish_return</uri><name>[^<]+</name><pose>([^<]+)</pose>', src):
        X, Y, _, _, _, A = map(float, inc.group(1).split())
        out.append((X, Y, A, 0.3, 0.3, 0.9))
    return out


def staff_poses(src, back=0.45):
    """카운터(stall_N_counter)마다 주방(stall_N_kitchen) 쪽으로 카운터 반폭 + back m, 카운터를 보고 선다. [(이름, x, y, yaw)]"""
    ms = {n: (x, y, b) for n, x, y, _, _, b in _models(src)}
    out = []
    for n, (x, y, body) in sorted(ms.items()):
        k = ms.get(n.replace('_counter', '_kitchen')) if n.endswith('_counter') else None
        if not k:
            continue
        ux, uy = k[0] - x, k[1] - y
        d = math.hypot(ux, uy) or 1.0
        box = re.search(r'<box><size>([^<]+)</size>', body)
        half = min(map(float, box.group(1).split()[:2])) / 2 if box else 0.37
        out.append((f'staff_{n}', round(x + ux / d * (half + back), 3), round(y + uy / d * (half + back), 3),
                    round(math.atan2(-uy, -ux), 4)))
    return out


def _cyl(name, x, y, z, r, h, rgb):
    c = ' '.join(f'{v:.3f}' for v in rgb)
    return (f'<visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose><geometry><cylinder><radius>{r}</radius><length>{h}</length>'
            f'</cylinder></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual>')


_W = (0.95, 0.94, 0.92)
DISHES = {  # 원점 = 쟁반 윗면 가운데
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


def _free_model(name, visuals, pose='0 0 -5 0 0 0'):
    """충돌체 없는 움직이는 겉모습 모델 (중력 끔). 플러그인이 WorldPoseCmd로 옮긴다"""
    return (f'    <model name="{name}"><pose>{pose}</pose><link name="link"><gravity>false</gravity>'
            '<inertial><mass>1</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>'
            f'{visuals}</link></model>')


def build(src, opts, robots):
    """원래 월드 SDF 글 → 스위치 층을 붙인 월드 SDF 글. opts = parse() 결과"""
    if not opts:
        return src
    s = src
    add = []
    if opts.get('staff'):
        for name, x, y, yaw in staff_poses(src):
            add.append(f'    <model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose><link name="link">'
                       '<visual name="visual"><pose>0 0 0 0 0 1.5707963</pose><geometry><mesh>'
                       '<uri>model://dynamic_customer/meshes/FemaleVisitor.obj</uri></mesh></geometry></visual></link></model>')
    follow = opts.get('follow')
    if opts.get('handoff') or follow:
        plugin = ['    <plugin filename="amr_fleet_handoff_system" name="amr_gazebo::FleetHandoff">',
                  '      <topic>/fleet/task_status</topic>']
        if opts.get('handoff'):
            for i, r in enumerate(robots):
                add.append(_free_model(f'food_{r}', ''.join(DISHES['abc'[i % 3]])))
                add.append(_free_model(f'dirty_{r}', ''.join(DISHES['dirty'])))
                plugin.append(f'      <robot>{r}</robot>')
            plugin += [f'      <surface>{" ".join(map(str, f))}</surface>' for f in surfaces(src)]
        if follow:
            add.append(_free_model('realism_follow',
                                   '<sensor name="follow" type="camera"><pose>0 0 0 0 0.36 0</pose><always_on>true</always_on>'
                                   f'<update_rate>30</update_rate><topic>{FOLLOW_TOPIC}</topic><camera><horizontal_fov>1.13446</horizontal_fov>'
                                   '<image><width>1920</width><height>1080</height><format>R8G8B8</format></image>'
                                   '<clip><near>0.1</near><far>60</far></clip></camera></sensor>', pose='0 0 3 0 0 0'))
            plugin += [f'      <follow_robot>{follow}</follow_robot>', '      <follow_model>realism_follow</follow_model>']
        plugin.append('    </plugin>')
        add.append('\n'.join(plugin))
    return s.replace('</world>', '\n'.join(add) + '\n  </world>', 1)


def write(world_path, spec, robots, out_dir):
    """꾸민 월드를 out_dir에 쓰고 경로를 돌려준다. spec이 off면 world_path 그대로"""
    opts = parse(spec)
    if not opts:
        return world_path
    src = open(world_path, encoding='utf-8').read()
    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, 'realism_' + os.path.basename(world_path))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(build(src, opts, robots))
    return out
