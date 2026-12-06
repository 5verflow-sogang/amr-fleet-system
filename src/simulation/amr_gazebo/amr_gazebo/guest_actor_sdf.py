"""식당 손님 겉모습 actor의 SDF (guest_look:=actor). rclpy를 import하지 않는다 (단위 테스트용).

손님 몸(models/dynamic_customer_body, 보이지 않음) 하나마다 이 actor 하나를 띄운다. 시스템 amr_guest_actor
(src/guest_actor_system.cpp)가 actor를 몸에 붙이고 걷기·서기·앉기 애니메이션을 고른다.
옷·피부·머리 색은 손님 id로 고른다 (같은 id는 늘 같은 사람, models/guest_actor/meshes/guest_<k>.dae).

섞은 손님 (12/5, 기본 끔): 손님 파일에 look: "<몸><k>"를 적은 손님만 그 몸으로 띄운다 (look이 없으면 위와 똑같다).
몸 MIX_BODIES — m 남자·f 여자·k 어린이·ef 지팡이 할머니·em 할아버지 (scripts/gen_guest_actor.py, 출처 models/guest_actor/source).
몸마다 뼈대 비율이 달라 동작 파일(anim_<몸>_<동작>.dae)과 걷기 발 속도(walk_anim_speed)가 따로다.
"""

import zlib

VARIANTS = 8
ANIMATIONS = ('walk', 'idle', 'sit', 'sit_down', 'stand_up', 'reach', 'reach_in', 'reach_out')
# lively 판(판 인자 guest_lively)만 더 넣는 앉은 동작 (amr_guest_actor가 손님·바퀴마다 고른다, guest_actor_pose.sit_act)
LIVELY_ANIMATIONS = ('sit_eat', 'sit_talk_l', 'sit_talk_r', 'sit_talk_f', 'sit_rest', 'sit_down_t', 'stand_up_t')
SUFFIX = '_look'


# 몸 → (변형 수, 동작 파일 머리, 걷기 발 속도 [m/s]). 발 속도는 남자 1.6 m/s에 걷기 한 주기 보폭/주기 비를 곱했다
# (MaleVisitor 0.596 m/1.125 s, 여자 0.545/1.125, 어린이 0.366/1.125, 지팡이 할머니 0.213/1.583 — 12/5 원본 잼)
MIX_BODIES = {
    'm': (4, 'anim_', 1.6),
    'f': (4, 'anim_f_', 1.46),
    'k': (2, 'anim_k_', 0.98),
    'ef': (2, 'anim_ef_', 0.41),
    'em': (2, 'anim_em_', 1.6),
}


def parse_look(look: str):
    """'f2' → ('f', 2). 모르는 몸이나 없는 변형이면 ValueError."""
    body = look.rstrip('0123456789')
    k = look[len(body):]
    if body not in MIX_BODIES or not k or int(k) >= MIX_BODIES[body][0]:
        raise ValueError(f'손님 look은 <몸><번호> (몸 {sorted(MIX_BODIES)}): {look!r}')
    return body, int(k)


def variant_of(oid: str) -> int:
    return zlib.crc32(oid.encode()) % VARIANTS


SEAT_SNAP_M = 0.25  # 앉은 손님을 이 안의 의자 자리에 그린다 (판 인자 guest_seat_snap, 아래 actor_sdf seat_snap)


def actor_sdf(oid: str, variant: int = None, look: str = None, seat_snap: bool = False, lively: bool = False) -> str:
    """look(섞은 손님 '<몸><k>')이 있으면 그 몸, 없으면 남자 guest_<variant 또는 id 해시>.
    두 스위치 모두 기본 끔, 판 인자 guest_seat_snap·guest_lively로만 켠다 (시연 스위치는 시나리오 한 곳: demo_s3_story).
    seat_snap: 앉아 있는 동안 가까운 의자 자리에 그린다 (amr_guest_actor seat_snap_m). gpu_lidar는 actor 메시를
    보므로 켜면 앉은 손님 정강이의 라이다 점이 최대 약 11 cm 옮겨진다.
    lively: 손님마다 앉은 동작 박자·처음 위상을 다르게, 앉음을 먹기·대화·쉬기로 섞는다 (애니메이션 7개를 더 넣음).
    다리는 sit 그대로라 라이다 점은 그대로다."""
    head, speed = 'anim_', ''
    snap = (f'<seat_snap_m>{SEAT_SNAP_M}</seat_snap_m>' if seat_snap else '') + ('<lively>true</lively>' if lively else '')
    if look:
        body, k = parse_look(look)
        skin = f'guest_{body}{k}'
        head = MIX_BODIES[body][1]
        speed = f'<walk_anim_speed>{MIX_BODIES[body][2]}</walk_anim_speed>'
    else:
        skin = f'guest_{variant_of(oid) if variant is None else variant}'
    # 앉은 동작(LIVELY_ANIMATIONS)은 lively가 꺼진 actor에도 넣는다 (12/7): 그리기 엔진은 같은 skin 파일의 뼈대를 처음 한 번만
    # 만든다. 월드에 먼저 들어가는 매장 직원(realism_world, lively 없음)이 동작 8개로 뼈대를 만들면, 같은 skin의 손님이 나중에
    # 더한 앉은 동작을 못 찾아 선 자세로 그려진다 (stack.log 'Skeleton animation name not found: sit_eat', 12/6 demo_s3_loop).
    # 어느 동작을 틀지는 plugin의 <lively>가 정하므로 넣기만 해서는 움직임이 안 바뀐다
    anims = ''.join(
        f'<animation name="{a}"><filename>model://guest_actor/meshes/{head}{a}.dae</filename>'
        f'<interpolate_x>false</interpolate_x></animation>' for a in ANIMATIONS + LIVELY_ANIMATIONS)   # 늘 다 넣는다: 아래 설명
    return (
        '<?xml version="1.0"?><sdf version="1.8">'
        f'<actor name="{oid}{SUFFIX}"><pose>0 0 0 0 0 0</pose>'
        f'<skin><filename>model://guest_actor/meshes/{skin}.dae</filename><scale>1.0</scale></skin>'
        f'{anims}'
        f'<plugin filename="amr_guest_actor" name="amr_gazebo::GuestActor"><target>{oid}</target>{speed}{snap}</plugin>'
        # YOLO 라벨 1 = 사람 (dynamic_customer와 같은 라벨)
        '<plugin filename="ignition-gazebo-label-system" name="ignition::gazebo::systems::Label"><label>1</label></plugin>'
        '</actor></sdf>')


def actor_element(oid: str, variant: int = None, look: str = None) -> str:
    """월드 SDF 안에 바로 넣을 <actor> 요소 (xml·sdf 머리 없이)."""
    s = actor_sdf(oid, variant, look)
    return s[s.index('<actor'):s.rindex('</sdf>')]


def replay_guest_elements(oid: str, variant: int = None, look: str = None) -> str:
    """재생 월드용 손님 하나: 보이지 않는 static 몸 모델(이름 = 손님 id, 재생 도구가 set_pose로 옮김) + actor.
    actor 플러그인이 몸 자세를 따라가고, 몸이 움직인 거리로 걷기 박자를, 몸 z < -0.015면 앉기를 고른다
    (scripts/guest_replay_track.py가 앉은 손님 z를 -0.03으로 써 준다)."""
    body = (f'<model name="{oid}"><static>true</static><pose>0 0 0 0 0 0</pose>'
            '<link name="link"/></model>')
    return body + actor_element(oid, variant, look)
