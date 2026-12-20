"""정지 이유 판정 (amr_safety.stop_reason, ROS 비의존).

1. 규칙 표: 위에서 먼저 맞는 것, 같은 단계면 트랙이 있는 쪽, 움직이면 MOVING (1~3은 움직여도 그 이유)
2. 손님 띠: 경로 앞 2 m, 몸 반폭 + 0.35 안 사람 트랙 (서 있든 움직이든), 가구·다른 로봇 몸·큰 트랙은 뺀다
3. 사다리: 서 있는 손님은 대기로 시계를 30 s 멈추고, 단계·넘기기가 RECOVERING·BLOCKED로 나온다
4. 값 일치: 몸 크기 = amr_bringup nav2_profile 식당 몸, 메시지 상수, 시간 사슬 2 < 3 < 8 < 30 < 45 < 55 < 60
"""

import importlib.util
import math
import os

import numpy as np
import pytest
import yaml

from amr_safety.progress_ladder import ACT_CANCEL, ACT_UNLOCK, LadderInput, LadderParams, ProgressLadder
from amr_safety.stop_reason import (
    BLOCKED,
    CHARGING,
    DOCKING,
    ESTOP,
    IDLE,
    LADDER_HOLD_REASONS,
    LOCALIZATION,
    MOVING,
    REASONS,
    RECOVERING,
    ROBOT_MODE_CHARGING,
    ROBOT_MODE_ESTOP,
    SAFETY_LEVEL_CRITICAL,
    SAFETY_LEVEL_ESTOP,
    SAFETY_LEVEL_WARNING,
    SAFETY_REASON_COLLISION_RISK,
    SAFETY_REASON_ESTOP_REQUEST,
    SAFETY_REASON_SENSOR_FAULT,
    SAFETY_STOP,
    SENSOR,
    STUCK_REASONS,
    WAIT_GUEST,
    WAIT_REASONS,
    WAIT_ROBOT,
    WAIT_ZONE,
    GuestTrack,
    StaticMap,
    StopInput,
    StopReasonParams,
    StopReasonTracker,
    decide,
    guest_on_path,
    path_front,
    peer_on_path,
    safety_track_peer,
    wait_reason,
)

HERE = os.path.dirname(__file__)
CONFIG_DIR = os.path.join(HERE, '..', 'config')
P = StopReasonParams()
NORMAL = (0, 0, -1)
STATIC_STOP = (SAFETY_LEVEL_CRITICAL, 1, -1)          # 정적 근접 정지 (트랙 없음)
STRAIGHT = np.column_stack((np.linspace(0.0, 5.0, 101), np.zeros(101)))


def guest(track_id=7, s=1.0, side=0.3):
    return (GuestTrack(track_id, s, side), s, side)


# ---------------------------------------------------------------------- 1. 규칙 표
RULES = [
    # (설명, 입력, 이유, 트랙, 로봇)
    ('안전 상태 끊김', StopInput(None, has_goal=True), SENSOR, -1, ''),
    ('E-Stop이 모든 것보다 먼저', StopInput((SAFETY_LEVEL_ESTOP, 0, -1), zone='waiting', has_goal=True,
                                       guest=guest(), localization='lost'), ESTOP, -1, ''),
    ('E-Stop 요청', StopInput((SAFETY_LEVEL_CRITICAL, SAFETY_REASON_ESTOP_REQUEST, -1)), ESTOP, -1, ''),
    ('관제 E-Stop 모드', StopInput(NORMAL, robot_mode=ROBOT_MODE_ESTOP), ESTOP, -1, ''),
    ('센서 고장', StopInput((SAFETY_LEVEL_CRITICAL, SAFETY_REASON_SENSOR_FAULT, -1), has_goal=True), SENSOR, -1, ''),
    ('위치 잃음이 구역보다 먼저', StopInput(NORMAL, localization='settling', zone='waiting', has_goal=True),
     LOCALIZATION, -1, ''),
    ('위치 tracking은 좋음', StopInput(NORMAL, localization='tracking', has_goal=True), MOVING, -1, ''),
    ('구역 대기가 로봇·손님보다 먼저', StopInput(NORMAL, zone='waiting', has_goal=True, peer=('amr_02', 1.0),
                                       guest=guest()), WAIT_ZONE, -1, ''),
    ('구역 후진은 움직여도 대기', StopInput(NORMAL, zone='backing', has_goal=True, speed=0.15), WAIT_ZONE, -1, ''),
    ('구역 접근 중은 대기 아님', StopInput(NORMAL, zone='approaching', has_goal=True), MOVING, -1, ''),
    ('경로 앞 로봇이 손님보다 먼저', StopInput(STATIC_STOP, has_goal=True, peer=('amr_02', 1.4), guest=guest()),
     WAIT_ROBOT, -1, 'amr_02'),
    ('서 있는 손님 (안전 노드는 정적 점을 골랐다: 트랙이 있는 쪽)', StopInput(STATIC_STOP, has_goal=True, guest=guest(11)),
     WAIT_GUEST, 11, ''),
    ('안전 노드 TTC 정지 (띠 밖 손님)', StopInput((SAFETY_LEVEL_CRITICAL, SAFETY_REASON_COLLISION_RISK, 521),
                                           has_goal=True), WAIT_GUEST, 521, ''),
    ('움직이는 물체 근접 감속', StopInput((SAFETY_LEVEL_WARNING, 1, 77), has_goal=True), WAIT_GUEST, 77, ''),
    ('안전 노드 TTC 정지 트랙이 다른 로봇 몸',
     StopInput((SAFETY_LEVEL_CRITICAL, SAFETY_REASON_COLLISION_RISK, 521), has_goal=True, safety_peer='amr_03'),
     WAIT_ROBOT, -1, 'amr_03'),
    ('다른 로봇 몸 근접 감속', StopInput((SAFETY_LEVEL_WARNING, 1, 77), has_goal=True, safety_peer='amr_03'),
     WAIT_ROBOT, -1, 'amr_03'),
    ('경로 띠 손님이 안전 노드 로봇 트랙보다 먼저',
     StopInput((SAFETY_LEVEL_WARNING, 1, 77), has_goal=True, guest=guest(11), safety_peer='amr_03'),
     WAIT_GUEST, 11, ''),
    ('정적 근접 정지', StopInput(STATIC_STOP, has_goal=True), SAFETY_STOP, -1, ''),
    ('정적 정지가 복구보다 먼저', StopInput(STATIC_STOP, has_goal=True, stage='unlock', acting=True),
     SAFETY_STOP, -1, ''),
    ('사다리 단계', StopInput(NORMAL, has_goal=True, stage='clear'), RECOVERING, -1, ''),
    ('풀기 움직임은 움직여도 복구', StopInput(NORMAL, has_goal=True, stage='unlock', acting=True, speed=0.05),
     RECOVERING, -1, ''),
    ('복구가 넘기기보다 먼저', StopInput(NORMAL, has_goal=True, stage='stall', handed_off=True), RECOVERING, -1, ''),
    ('넘긴 뒤', StopInput(NORMAL, handed_off=True), BLOCKED, -1, ''),
    ('지운 뒤 다시 달림', StopInput(NORMAL, has_goal=True, stage='clear', speed=0.6), MOVING, -1, ''),
    ('손님이 앞에 있어도 움직이면 주행', StopInput(NORMAL, has_goal=True, guest=guest(), speed=0.3), MOVING, -1, ''),
    ('제자리 회전도 움직임', StopInput(NORMAL, has_goal=True, turn=0.8), MOVING, -1, ''),
    ('목표 중 잠깐 섬', StopInput(NORMAL, has_goal=True), MOVING, -1, ''),
    ('도킹', StopInput(NORMAL, docking=True, speed=0.02), DOCKING, -1, ''),
    ('도킹 중 손님', StopInput(NORMAL, docking=True, guest=guest(3)), WAIT_GUEST, 3, ''),
    ('충전', StopInput(NORMAL, robot_mode=ROBOT_MODE_CHARGING), CHARGING, -1, ''),
    ('일 없는 로봇 옆 손님은 대기가 아님', StopInput((SAFETY_LEVEL_WARNING, 1, 77)), IDLE, -1, ''),
    ('일 없는 로봇의 정적 근접은 안전 정지가 아님', StopInput(STATIC_STOP), IDLE, -1, ''),
]


@pytest.mark.parametrize('name,obs,reason,track,peer', RULES, ids=[r[0] for r in RULES])
def test_rule_table(name, obs, reason, track, peer):
    v = decide(obs, P)
    assert (v.reason, v.track_id, v.peer_id) == (reason, track, peer), v


def test_wait_reason_ignores_motion_for_ladder():
    # 사다리는 움직임과 상관없이 대기 이유를 본다 (제자리 회전 중이어도 손님 앞이면 시계를 멈춘다)
    v = wait_reason(StopInput(NORMAL, has_goal=True, guest=guest(5), turn=0.8), P)
    assert v.reason == WAIT_GUEST and v.track_id == 5
    assert wait_reason(StopInput(STATIC_STOP, has_goal=True), P) is None   # 정적 정지는 대기가 아니다
    assert wait_reason(StopInput(NORMAL, has_goal=True, stage='clear'), P) is None


def test_reason_groups():
    assert set(WAIT_REASONS) <= set(LADDER_HOLD_REASONS)
    assert set(STUCK_REASONS) == {RECOVERING, BLOCKED}
    assert not set(STUCK_REASONS) & set(LADDER_HOLD_REASONS)
    assert len(set(REASONS)) == 13


# ---------------------------------------------------------------------- 2. 손님 띠
def test_guest_band_is_body_half_width_plus_035():
    assert P.guest_band == pytest.approx(0.537 / 2 + 0.45)
    inside = GuestTrack(1, 1.0, P.guest_band - 0.01)
    outside = GuestTrack(2, 1.0, P.guest_band + 0.01)
    assert guest_on_path(STRAIGHT, [inside], P, (0.0, 0.0))[0].track_id == 1
    assert guest_on_path(STRAIGHT, [outside], P, (0.0, 0.0)) is None


def test_guest_only_two_meters_ahead_and_not_behind():
    assert guest_on_path(STRAIGHT, [GuestTrack(1, 1.95, 0.0)], P, (0.0, 0.0)) is not None
    assert guest_on_path(STRAIGHT, [GuestTrack(1, 2.5, 0.0)], P, (0.0, 0.0)) is not None   # 끝은 둥글게 (띠 반폭 0.72)
    assert guest_on_path(STRAIGHT, [GuestTrack(1, 2.8, 0.0)], P, (0.0, 0.0)) is None
    assert guest_on_path(STRAIGHT, [GuestTrack(1, -0.5, 0.0)], P, (0.0, 0.0)) is None      # 몸 뒤
    assert guest_on_path(STRAIGHT, [GuestTrack(1, -0.1, 0.5)], P, (0.0, 0.0)) is not None  # 몸 옆 (반길이 안)
    # 경로가 몇 초 전 것이라도 로봇 자리부터 잰다: 로봇이 2 m 와 있으면 3.9 m 손님이 앞 2 m 안
    assert guest_on_path(STRAIGHT, [GuestTrack(1, 3.9, 0.0)], P, (2.0, 0.05)) is not None
    assert guest_on_path(STRAIGHT, [GuestTrack(1, 3.9, 0.0)], P, None) is None


def test_guest_band_follows_a_bend():
    bend = np.vstack([np.column_stack((np.linspace(0, 1, 21), np.zeros(21))),
                      np.column_stack((np.ones(20), np.linspace(0.05, 2, 20)))])
    hit = guest_on_path(bend, [GuestTrack(4, 1.4, 0.8)], P, (0.0, 0.0))     # 꺾인 뒤 0.8 m, 옆 0.4 m
    assert hit is not None and hit[1] == pytest.approx(1.8, abs=0.06) and hit[2] == pytest.approx(0.4, abs=1e-6)


def test_nearest_guest_along_path_wins():
    tracks = [GuestTrack(9, 1.8, 0.0), GuestTrack(3, 0.9, -0.4)]
    assert guest_on_path(STRAIGHT, tracks, P, (0.0, 0.0))[0].track_id == 3


def test_guest_filters_match_people_layer():
    occ = np.zeros((40, 40), dtype=np.int8)
    occ[10, 20] = 100                               # 칸 (x 1.00~1.05, y 0.50~0.55) - 의자 다리
    static = StaticMap(occ.ravel(), 40, 40, 0.05, (0.0, -1.0))
    peers = [(1.5, 0.0)]
    tracks = {
        'chair_class': GuestTrack(1, 0.8, 0.0, 0.2, 'chair'),
        'too_big': GuestTrack(2, 0.8, 0.0, 0.5),
        'peer_body': GuestTrack(3, 1.55, 0.1),
        'leg_on_map': GuestTrack(4, 1.02, -0.45, 0.05, 'unknown'),
        'nan': GuestTrack(5, math.nan, 0.0),
    }
    for name, t in tracks.items():
        assert guest_on_path(STRAIGHT, [t], P, (0.0, 0.0), peers, static) is None, name
    person_on_map = GuestTrack(6, 1.02, -0.45, 0.2, 'person')                # 카메라가 사람으로 본 트랙은 지도 위여도
    assert guest_on_path(STRAIGHT, [person_on_map], P, (0.0, 0.0), peers, static) is not None
    standing = GuestTrack(7, 0.8, 0.3, 0.25, '')                             # 서 있는 손님 (추적이 정적으로 봐도)
    assert guest_on_path(STRAIGHT, [standing], P, (0.0, 0.0), peers, static)[0].track_id == 7


def test_static_map_near():
    occ = np.zeros((10, 10), dtype=np.int8)
    occ[2, 3] = 100                                  # 중심 (0.175, 0.125)
    m = StaticMap(occ.ravel(), 10, 10, 0.05, (0.0, 0.0))
    assert m.near(0.175, 0.125, 0.01)
    assert m.near(0.30, 0.125, 0.15)
    assert not m.near(0.35, 0.125, 0.15)
    assert not m.near(5.0, 5.0, 0.15)                # 지도 밖


def test_peer_on_path_and_path_front():
    assert peer_on_path(STRAIGHT, [('amr_02', 1.2, 0.69), ('amr_03', 0.5, 0.2)])[0] == 'amr_03'
    assert peer_on_path(STRAIGHT, [('amr_02', 1.2, 0.75)]) is None
    assert peer_on_path(STRAIGHT, [('amr_02', 2.6, 0.0)]) is not None        # 몸 원(0.7)이 앞 2 m 끝에 걸침
    assert peer_on_path(STRAIGHT, [('amr_02', 2.8, 0.0)]) is None
    front = path_front(STRAIGHT, (1.0, 0.1), 2.0)
    assert front[0, 0] == pytest.approx(1.0) and front[-1, 0] == pytest.approx(3.0)


# ---------------------------------------------------------------------- 3. 사다리와 발행
def run(ladder, seconds, obs):
    log, t = [], 0.0
    while t <= seconds + 1e-9:
        step = ladder.update(t, obs(t))
        log.append((round(t, 1), step.actions, ladder.recovery_stage(), ladder.handed_off))
        t = round(t + 0.1, 10)
    return log


def first(log, action):
    return next((t for t, acts, _, _ in log if action in acts), None)


def ladder_wait(stop_in):
    v = wait_reason(stop_in, P)
    return None if v is None or v.reason not in LADDER_HOLD_REASONS else v.reason


def test_standing_guest_on_path_freezes_ladder_and_calls_staff():
    # 12/3 이전 사다리는 서 있는 손님(안전 노드가 정적 점을 골라 트랙 없음)을 대기로 안 봐 3 s에 풀었다
    ladder = ProgressLadder()
    standing = GuestTrack(42, 0.9, 0.2, 0.25, 'unknown')

    def obs(t):
        hit = guest_on_path(STRAIGHT, [standing], P, (0.0, 0.0))
        return LadderInput('g', 5.0, (0.0, 0.0), 0.0, ladder_wait(StopInput(STATIC_STOP, has_goal=True, guest=hit)))
    log = run(ladder, 62.0, obs)
    # 12/3 운용 개념 행동 2·7 (단순화): 손님 앞에서는 풀기·취소 없이 기다리고, 60 s에 직원 호출 (목표는 그대로)
    assert first(log, ACT_UNLOCK) is None
    assert first(log, ACT_CANCEL) is None
    assert ladder.staff_call
    assert log[-1][3] is False                          # 넘기지 않는다 (목표 그대로)
    assert all(stage is None for _, _, stage, _ in log)


def test_ladder_stage_and_handoff_become_recovering_then_blocked():
    ladder = ProgressLadder()

    def obs(t):
        return LadderInput('g' if t < 46.0 else None, None if t >= 46.0 else 5.0, (0.0, 0.0), 0.0)
    log = run(ladder, 60.0, obs)
    stages = {t: s for t, _, s, _ in log}
    assert stages[2.0] is None and stages[3.5] in ('stall', 'unlock')
    assert stages[10.0] == 'clear' and stages[25.0] == 'clear'
    assert first(log, ACT_CANCEL) == pytest.approx(45.0, abs=0.11)
    handed = {t: h for t, _, _, h in log}
    assert not handed[44.0] and handed[45.5] and handed[60.0]
    verdicts = {t: decide(StopInput(NORMAL, has_goal=t < 46.0, stage=s, handed_off=h), P).reason
                for t, _, s, h in log}
    assert verdicts[1.0] == MOVING and verdicts[10.0] == RECOVERING and verdicts[50.0] == BLOCKED


def test_new_goal_after_handoff_clears_blocked():
    ladder = ProgressLadder(LadderParams())
    for k in range(460):
        ladder.update(k * 0.1, LadderInput('g', 5.0, (0.0, 0.0), 0.0))
    assert ladder.handed_off
    ladder.update(46.0, LadderInput(None))
    ladder.update(52.0, LadderInput('g2', 5.0, (0.0, 0.0), 0.0))             # 재시도 창(3 s) 밖 새 목표
    assert not ladder.handed_off


def test_tracker_publishes_on_change_and_every_second():
    tr = StopReasonTracker(period=1.0)
    out = []
    for k in range(31):
        t = k * 0.1
        if t < 1.05:
            v = decide(StopInput(NORMAL, has_goal=True, speed=0.5), P)
        elif t < 2.05:
            v = decide(StopInput(NORMAL, has_goal=True, guest=guest(5)), P)
        else:
            v = decide(StopInput(NORMAL, has_goal=True, guest=guest(6)), P)    # 다른 손님: 바로 내지만 since 그대로
        if tr.update(t, v):
            out.append((round(t, 1), v.reason, v.track_id, round(tr.since, 1)))
    assert out == [(0.0, MOVING, -1, 0.0), (1.0, MOVING, -1, 0.0), (1.1, WAIT_GUEST, 5, 1.1),
                   (2.1, WAIT_GUEST, 6, 1.1)]


# ---------------------------------------------------------------------- 4. 값 일치
def _nav2_profile():
    try:
        from amr_bringup import nav2_profile
        return nav2_profile
    except ImportError:
        path = os.path.join(HERE, '..', '..', '..', 'bringup', 'amr_bringup', 'amr_bringup', 'nav2_profile.py')
        if not os.path.exists(path):
            pytest.skip('amr_bringup nav2_profile 없음')
        spec = importlib.util.spec_from_file_location('nav2_profile_src', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module


def _params(name, node):
    with open(os.path.join(CONFIG_DIR, name)) as f:
        return yaml.safe_load(f)[f'/**/{node}']['ros__parameters']


def test_body_matches_restaurant_geometry_source():
    # 손님 띠의 몸 반폭은 escape_node가 안전 노드와 같은 robot_width에서 받는다 → 그 값 = 식당 기하 원본
    nav = _nav2_profile()
    restaurant = _params('safety_restaurant.yaml', 'safety')
    assert restaurant['robot_length'] / 2 == pytest.approx(nav.RESTAURANT_HALF_LENGTH)
    assert restaurant['robot_width'] / 2 == pytest.approx(nav.RESTAURANT_HALF_WIDTH)
    assert (P.body_half_length, P.body_half_width) == pytest.approx(
        (nav.RESTAURANT_HALF_LENGTH, nav.RESTAURANT_HALF_WIDTH))
    # 손님 띠 = 사람 층이 로봇을 막는 거리: 벽(몸 + 개인 공간 LETHAL) + MPPI 키운 몸 여유. 사람 거르기도 사람 층과 같은 값
    sr = _params('escape.yaml', 'escape')['stop_reason']
    blocking = nav.RESTAURANT_PERSON_RADIUS + nav.RESTAURANT_PERSONAL_SPACE + nav.RESTAURANT_BODY_CLEARANCE
    assert sr['guest_margin'] == pytest.approx(blocking)
    assert P.guest_margin == pytest.approx(blocking)
    assert sr['max_guest_radius'] == pytest.approx(nav.RESTAURANT_PERSON_MAX_RADIUS)
    assert sr['peer_exclusion'] == pytest.approx(nav.RESTAURANT_PERSON_PEER_EXCLUSION)


def test_yaml_stop_reason_keys_are_params():
    sr = _params('escape.yaml', 'escape')['stop_reason']
    node_only = {'enabled', 'publish_period', 'tracks_timeout', 'localization_timeout', 'robot_state_timeout',
                 'map_topic'}
    fields = set(StopReasonParams.__dataclass_fields__) - {'body_half_length', 'body_half_width'}
    assert set(sr) - node_only == fields
    StopReasonParams(**{k: v for k, v in sr.items() if k in fields})
    ladder = _params('escape.yaml', 'escape')['ladder']
    LadderParams(**{k: v for k, v in ladder.items() if k in LadderParams.__dataclass_fields__})


def test_time_chain_invariant():
    # 켜 있는 시계만 순서대로: 3(풀기) < 30(대기 상한) < 55(Nav2 진행 검사). 순서가 뒤집혀 사고가 두 번 났다.
    # 막힌 뒤 행동은 한 곳만 맡는다 (v3): 관제 예외 관리가 켜 있으면 사다리 넘기기·직원 호출은 꺼져 있고
    # 풀기 < 관제 판단(20 s) < 관제 직원 호출(60 s). 꺼 있으면 옛 사다리 사슬(… < 넘기기 < 55 < 관제 stall_s)
    esc = _params('escape.yaml', 'escape')
    lad = esc['ladder']
    nav = _nav2_profile()
    fleet = os.path.join(HERE, '..', '..', '..', 'fleet', 'amr_fleet_manager', 'config',
                         'fleet_manager_restaurant_traffic.yaml')
    params = {}
    if os.path.exists(fleet):
        with open(fleet) as f:
            params = yaml.safe_load(f).get('fleet_manager', {}).get('ros__parameters', {})
    exc = params.get('exception_manager', {})
    chain = [lad[k] for k in ('unlock_s', 'clear_s', 'wait_cap_s', 'handoff_s') if lad[k] > 0.0]
    chain.append(nav.RESTAURANT_PROGRESS_TIME_ALLOWANCE)
    if exc.get('enabled'):
        assert lad['clear_s'] == 0.0 and lad['handoff_s'] == 0.0 and lad['guest_call_s'] == 0.0, lad
        assert lad['unlock_s'] < exc.get('decide_s', 20.0) < exc.get('call_s', 60.0)
    else:
        stall = params.get('assignment', {}).get('stall_s')
        if stall is not None:
            chain.append(stall)
        # 넘기기 + amr_bt 재시도 취소(재시도마다 최대 3 s × 2)도 Nav2 진행 검사보다 먼저
        assert lad['handoff_s'] + 2 * lad['handoff_retry_s'] < nav.RESTAURANT_PROGRESS_TIME_ALLOWANCE
    assert chain == sorted(chain) and len(set(chain)) == len(chain), chain


def test_constants_match_messages():
    msg = pytest.importorskip('amr_msgs.msg')
    sr = getattr(msg, 'StopReason', None)
    if sr is None:
        pytest.skip('amr_msgs StopReason 아직 빌드 안 됨')
    for name in REASONS:
        assert getattr(sr, name) == name
    s = msg.SafetyStatus
    assert (SAFETY_LEVEL_WARNING, SAFETY_LEVEL_CRITICAL, SAFETY_LEVEL_ESTOP) == (
        s.LEVEL_WARNING, s.LEVEL_CRITICAL, s.LEVEL_ESTOP)
    assert (SAFETY_REASON_COLLISION_RISK, SAFETY_REASON_ESTOP_REQUEST, SAFETY_REASON_SENSOR_FAULT) == (
        s.REASON_COLLISION_RISK, s.REASON_ESTOP_REQUEST, s.REASON_SENSOR_FAULT)
    r = msg.RobotState
    assert (ROBOT_MODE_CHARGING, ROBOT_MODE_ESTOP) == (r.MODE_CHARGING, r.MODE_ESTOP)


def test_safety_track_peer_uses_the_same_robot_body_rule_as_guests():
    """안전 노드 원인 트랙이 다른 로봇 중심 peer_exclusion 안이면 그 로봇, 아니거나 트랙을 모르면 None (사람 쪽)."""
    p = StopReasonParams()
    tracks = [GuestTrack(7, 1.0, 0.0), GuestTrack(8, 3.0, 0.0)]
    peers = [('amr_02', 1.3, 0.0), ('amr_03', 1.1, 0.1)]
    assert safety_track_peer(7, tracks, peers, p) == 'amr_03'
    assert safety_track_peer(8, tracks, peers, p) is None
    assert safety_track_peer(9, tracks, peers, p) is None
    assert safety_track_peer(-1, tracks, peers, p) is None
    assert safety_track_peer(7, tracks, [], p) is None
