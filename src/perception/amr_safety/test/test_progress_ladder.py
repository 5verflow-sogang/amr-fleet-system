"""진행 감시 사다리 (amr_safety.progress_ladder, ROS 비의존).

사건 다섯 가지:
1. integ3peak 5호 (실측 스캔·경로, test/data/integ3peak_amr05_stall.json): MPPI 스스로 (0, 0), 안전 정지 없음
2. integ1 1호 (반대 방향 대기 자리): 목표 0.31 m가 등 뒤, MPPI가 목표 방향으로 돌고 선다
3. 손님 앞 정상 대기 (TTC·움직이는 물체): 사다리가 움직이지 않는다
4. 관제 대치 양보 대기 (구역 클라이언트 backing, 경로 앞 다른 로봇): 사다리가 움직이지 않는다
5. 좁은 통로: 느려도 진행하면 조용하고, 옆 벽이 몸 5 cm 안이라 아무 움직임도 못 하면 단계대로 넘긴다
6. 가다 서기 (Gazebo 장면 stall1, test/data/stall1_scene_75ec422.json): 작은 진행이 있어도 제대로 된 진행이 없으면 단계가 오른다
7. 표시 뒤 다른 길 없음 (stall1·integ3peak 5호): 새 경로가 잇달아 표시를 지나거나 경로가 안 오면 바로 거두고 넘긴다
닫힌 고리 시험은 장애물 점을 map에 고정하고, 풀기 명령을 0.1 s씩 적분해 몸 좌표 점을 다시 만든다. 매 주기 그 명령이 안전 노드
규칙(path_hazard, 안전 노드 내다보는 시간)에 걸리지 않는지 본다.
"""

import json
import math
import os

import numpy as np
import pytest

from amr_perception_core.safety import SafetyConfig
from amr_safety.escape import (
    BodyRule,
    Candidate,
    EscapeParams,
    candidate_hazard,
    choose_escape,
    default_candidates,
    min_clearance,
    smooth_scan_ranges,
)
from amr_safety.progress_ladder import (
    EV_DETOUR_OK,
    ACT_BLOCK,
    ACT_CANCEL,
    ACT_CLEAR,
    ACT_UNBLOCK,
    ACT_UNLOCK,
    EV_HANDOFF_DONE,
    EV_WAIT_CAP,
    MODE_CLEARANCE,
    MODE_PATH,
    LadderInput,
    LadderParams,
    ProgressLadder,
    Unlocker,
    barrier_points,
    choose_unlock,
    path_length,
    point_along,
    route_crosses,
    to_body,
    unlock_target,
    wrap,
)
from amr_safety.stop_reason import (
    LADDER_HOLD_REASONS,
    SAFETY_LEVEL_WARNING,
    SAFETY_REASON_COLLISION_RISK,
    StopInput,
    peer_on_path,
    wait_reason,
)


def classify_wait(safety, zone, peer):
    """사다리 대기 입력 = 정지 이유 판정의 대기 (escape_node와 같은 규칙, 목표 수행 중)."""
    v = wait_reason(StopInput(safety=safety, zone=zone, has_goal=True, peer=None if peer is None else (peer, 1.0)))
    return None if v is None or v.reason not in LADDER_HOLD_REASONS else f'{v.reason} {v.detail}'

L, W = 0.565, 0.537
HX, HY = L / 2, W / 2
RULE = BodyRule(SafetyConfig(front_band_enabled=True), L, W)     # 식당 규칙 (test_escape와 같다)
CANDS = default_candidates()
DT = 0.1
DATA = os.path.join(os.path.dirname(__file__), 'data')


# ---------------------------------------------------------------------- 도구
def run(ladder, seconds, obs_at, t0=0.0, on_unlock=None):
    """t0부터 DT마다 ladder.update. obs_at(t) → LadderInput. [(t, 동작, 이벤트)]"""
    out = []
    for k in range(int(round(seconds / DT)) + 1):
        t = t0 + k * DT
        step = ladder.update(t, obs_at(t))
        if step.actions or step.events:
            out.append((round(t, 2), step.actions, step.events))
        if on_unlock is not None and ACT_UNLOCK in step.actions:
            on_unlock(t)
    return out


def actions(log):
    return [(t, a) for t, acts, _ in log for a in acts]


def first(log, action):
    return next((t for t, a in actions(log) if a == action), None)


def to_world(points_body, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(points_body, float)
    return np.column_stack((x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]))


def to_body_points(points_world, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = points_world[:, 0] - x, points_world[:, 1] - y
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy))


def integrate(pose, v, w, dt=DT):
    x, y, yaw = pose
    return x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, wrap(yaw + w * dt)


def safety_node_blocks(points_body, v, w):
    """안전 노드 진행 경로 판정 (내다보는 시간 = 안전 노드 그 명령 시간)."""
    return candidate_hazard(points_body, Candidate('cmd', v, w, RULE.horizon(v)), RULE,
                            duration=RULE.horizon(v)) is not None


def closed_loop_unlock(raw_world, smooth_world, pose, path, goal_yaw, seconds=4.5, near_goal=False,
                       mode=MODE_PATH):
    """풀기 움직임 한 번을 끝까지. (끝 자세, 끝난 이유, 명령들)"""
    unlocker = Unlocker(RULE, CANDS, attempt_s=EscapeParams().attempt_s)
    unlocker.start(0.0, mode)
    commands = []
    for k in range(int(round(seconds / DT)) + 1):
        t = k * DT
        raw, smooth = to_body_points(raw_world, pose), to_body_points(smooth_world, pose)
        target = unlock_target(path, pose, goal_yaw)
        cmd, finished = unlocker.step(t, raw, smooth, target, near_goal)
        if finished is not None:
            return pose, finished, commands
        assert not safety_node_blocks(raw, *cmd), f'{t:.1f} s 명령 {cmd}가 안전 노드에 막힌다'
        commands.append(cmd)
        pose = integrate(pose, *cmd)
    raise AssertionError('풀기가 끝나지 않았다')


def seg(a, b, step=0.01):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(int(np.linalg.norm(b - a) / step), 1)
    return a + (b - a) * np.linspace(0.0, 1.0, n + 1)[:, None]


# ---------------------------------------------------------------------- 1. integ3peak 5호 (실측)
def load_integ3peak():
    with open(os.path.join(DATA, 'integ3peak_amr05_stall.json')) as f:
        d = json.load(f)
    r = np.array([math.inf if v is None else v for v in d['ranges']])
    ang = d['angle_min'] + d['angle_increment'] * np.arange(len(r))

    def body(rr):
        ok = np.isfinite(rr) & (rr < 10.0)
        return np.column_stack((rr[ok] * np.cos(ang[ok]) + d['lidar_x'], rr[ok] * np.sin(ang[ok])))

    pose = tuple(d['robot_map'])
    return (to_world(body(r), pose), to_world(body(smooth_scan_ranges(r)), pose), pose,
            np.array(d['plan_head']), d)


def test_integ3peak_old_escape_criterion_finds_nothing():
    # 몸 여유는 이미 0.2 m 안팎이라 늘어나는 움직임이 없다 - 기존 탈출 기준(여유 늘리기)으로는 못 푼다
    raw_w, smooth_w, pose, _, _ = load_integ3peak()
    raw, smooth = to_body_points(raw_w, pose), to_body_points(smooth_w, pose)
    assert min_clearance(smooth, L, W) == pytest.approx(0.23, abs=0.03)
    assert choose_escape(raw, RULE, CANDS, measure=smooth) is None


def test_integ3peak_target_is_path_heading_to_the_right():
    raw_w, smooth_w, pose, path, d = load_integ3peak()
    x, y, yaw = unlock_target(path, pose, None)
    # 경로(서쪽으로 휘어 들어감) 0.3 m 앞 방향은 지금 방향(−138°)에서 오른쪽 35~42°
    assert math.degrees(yaw) == pytest.approx(-38.0, abs=6.0)
    assert math.hypot(x, y) < 0.35
    assert path_length(path) < d['plan_length']                    # 앞부분만 (테스트 자료)


def test_integ3peak_unlock_turns_right_toward_path_and_ends_aligned():
    raw_w, smooth_w, pose, path, _ = load_integ3peak()
    raw, smooth = to_body_points(raw_w, pose), to_body_points(smooth_w, pose)
    pick = choose_unlock(raw, RULE, CANDS, unlock_target(path, pose, None), smooth)
    assert pick is not None and pick.candidate.angular_z < 0          # 오른쪽 (경로 쪽)
    end, why, commands = closed_loop_unlock(raw_w, smooth_w, pose, path, None)
    assert '경로 방향' in why
    _, _, yaw_err = unlock_target(path, end, None)
    assert abs(math.degrees(yaw_err)) <= 15.0
    assert all(w < 0 for _, w in commands)
    assert min_clearance(to_body_points(smooth_w, end), L, W) >= 0.10
    assert len(commands) * DT <= 4.0


def test_integ3peak_ladder_starts_unlock_at_three_seconds_without_safety_stop():
    # 실측: MPPI (0, 0), 안전 노드는 정적 근접 경고(트랙 없음)만, 다시 계획한 경로 길이는 14.4~15.8 m로 흔들림, 몸은 3 cm 안
    lengths = [14.82, 14.95, 14.39, 14.83, 14.82, 14.84, 14.96, 15.80, 14.88, 15.62, 15.44]
    ladder = ProgressLadder()
    unlock_times = []

    def obs(t):
        wait = classify_wait((SAFETY_LEVEL_WARNING, 1, -1), 'idle', None)
        return LadderInput('g5', lengths[int(t) % len(lengths)], (7.72 + 0.001 * math.sin(t), 0.25), -2.40,
                           wait)
    log = run(ladder, 50.0, obs, on_unlock=lambda t: (unlock_times.append(t), ladder.unlock_finished(t + 0.0)))
    assert classify_wait((SAFETY_LEVEL_WARNING, 1, -1), 'idle', None) is None
    assert first(log, ACT_UNLOCK) == pytest.approx(3.0, abs=0.11)
    assert first(log, ACT_CLEAR) == pytest.approx(8.0, abs=0.11)
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    assert first(log, ACT_CANCEL) == pytest.approx(45.0, abs=0.11)
    assert len(unlock_times) == 3 and all(b - a >= 2.0 for a, b in zip(unlock_times, unlock_times[1:]))


def test_integ3peak_short_moving_object_warnings_only_pause_the_clock():
    # 실측: 서 있는 동안 "움직이는 물체(확정 전) 0.35 m (track 372)" 경고가 1 s쯤씩 → 그만큼 늦게 (사다리는 그대로 간다)
    ladder = ProgressLadder()

    def obs(t):
        moving = 1.0 <= t < 2.0
        safety = (SAFETY_LEVEL_WARNING, 1, 372 if moving else -1)
        return LadderInput('g5', 14.8, (7.72, 0.25), -2.40, classify_wait(safety, None, None))
    log = run(ladder, 10.0, obs)
    # 1~2 s 대기 + 끊긴 뒤 1 s 유지 = 2 s 멈춤 → 3 + 2 = 5 s
    assert first(log, ACT_UNLOCK) == pytest.approx(5.0, abs=0.11)


# ---------------------------------------------------------------------- 2. integ1 1호 (반대 방향 자리)
def integ1_scene():
    """wait_1 (7.04, 5.21, −90°) 31 cm 앞, 로봇은 목표를 등지고 남쪽(−90°)을 본다. 양옆 벽 0.3 m, 뒤(북) 2.9 m 비어 있음."""
    pose = (7.03, 4.91, -math.pi / 2)
    goal = (7.04, 5.21)
    walls = np.vstack([seg((7.03 - HY - 0.3, 3.5), (7.03 - HY - 0.3, 6.0)),
                       seg((7.03 + HY + 0.3, 3.5), (7.03 + HY + 0.3, 6.0)),
                       seg((6.0, 8.1), (8.0, 8.1)), seg((6.0, 3.0), (8.0, 3.0))])
    path = np.vstack([np.linspace(pose[0], goal[0], 8), np.linspace(pose[1], goal[1], 8)]).T
    return walls, pose, path, -math.pi / 2


def test_integ1_rotation_counts_then_stall_starts_unlock_three_seconds_after():
    # 들어오며 진행 → 0.43 m에서 MPPI가 제자리에서 남쪽으로 180° 돌고(약 3.3 s, Nav2 회전 = 진행) → 0.31 m 앞에서 섬
    ladder = ProgressLadder()

    def obs(t):
        if t < 5.0:                                            # 북쪽으로 들어옴 0.3 m/s
            y = 3.9 + 0.3 * t
            return LadderInput('g1', 5.21 - y, (7.03, y), math.pi / 2)
        if t < 8.3:                                            # 제자리 회전 +90° → −90°
            yaw = wrap(math.pi / 2 - (t - 5.0) / 3.3 * math.pi)
            return LadderInput('g1', 0.31, (7.03, 4.90), yaw)
        return LadderInput('g1', 0.31, (7.03, 4.91), -math.pi / 2)
    log = run(ladder, 14.0, obs)
    assert first(log, ACT_UNLOCK) == pytest.approx(8.3 + 3.0, abs=0.35)


def test_integ1_unlock_backs_up_into_goal_tolerance():
    walls, pose, path, goal_yaw = integ1_scene()
    target = unlock_target(path, pose, goal_yaw)
    assert target[0] == pytest.approx(-0.30, abs=0.02)                 # 목표가 등 뒤 0.30 m, 방향은 같다
    assert abs(target[2]) < 1e-6
    end, why, commands = closed_loop_unlock(walls, walls, pose, path, goal_yaw, near_goal=True)
    assert '경로 방향' in why                                          # 목표 자세 xy 0.20·방향 15° 안
    assert all(v < 0 and w == 0 for v, w in commands)                 # 곧게 뒤로 (목표 쪽)
    assert math.hypot(end[0] - 7.04, end[1] - 5.21) <= 0.20


# ---------------------------------------------------------------------- 3. 손님 앞 정상 대기
def test_guest_ttc_wait_does_not_trigger_anything():
    # 손님 앞 정상 대기 (20 s 안에 비킴): 아무 움직임·표시 없음 (12/3 운용 개념 행동 2)
    ladder = ProgressLadder()

    def obs(t):
        if t < 18.0:                                           # 손님 track 521 TTC 정지 18 s
            wait = classify_wait((2, SAFETY_REASON_COLLISION_RISK, 521), None, None)
            return LadderInput('g', 6.0, (0.0, 0.0), 0.0, wait)
        return LadderInput('g', 6.0 - 0.4 * (t - 18.0), (0.4 * (t - 18.0), 0.0), 0.0)
    log = run(ladder, 35.0, obs)
    assert actions(log) == []


def test_guest_wait_over_20s_marks_for_other_lane_never_pushes():
    # 행동 2: 서 있는 손님이 20 s 넘게 막으면 막힌 자리 표시로 다른 길을 찾는다. 손님 쪽으로 미는 풀기는 없다.
    # 손님이 비켜 다시 가면 표시를 거둔다
    ladder = ProgressLadder()

    def obs(t):
        if t < 25.0:
            wait = classify_wait((2, SAFETY_REASON_COLLISION_RISK, 521), None, None)
            return LadderInput('g', 6.0, (0.0, 0.0), 0.0, wait)
        if t < 28.5:                                           # 손님이 비킴, 로봇은 아직 그 자리
            return LadderInput('g', 6.0, (0.0, 0.0), 0.0)
        return LadderInput('g', 6.0 - 0.4 * (t - 28.5), (0.4 * (t - 28.5), 0.0), 0.0)
    log = run(ladder, 40.0, obs)
    acts = actions(log)
    assert acts[0] == (pytest.approx(20.0, abs=0.11), ACT_BLOCK)
    assert [a for _, a in acts] == [ACT_BLOCK, ACT_UNBLOCK]
    assert acts[1][0] == pytest.approx(28.0, abs=0.2)           # 손님 끊김 3 s 뒤 거둠 (원래 길로)


def test_guest_mark_held_while_detouring_past_standing_guest():
    # 12/3 guest1: 표시 뒤 돌아가는 길로 1 m 들어서자 표시를 거둬 NavFn이 손님 쪽 원래 길로 되돌렸다 → 손님 때문에 낸 표시는
    # 돌아가는 동안 유지 (손님이 시야에서 사라져도 그 자리에서 멀면 그대로). 목표가 끝날 때 거둔다
    ladder = ProgressLadder()

    straight = np.array([[x, 0.0] for x in np.linspace(0.0, 6.0, 25)])
    detour = np.array([[0.0, -y] for y in np.linspace(0.0, 3.0, 13)] + [[x, -3.0] for x in np.linspace(0.25, 6.0, 24)])

    def obs(t):
        if t < 25.0:                                           # 손님 앞 대기. 표시 뒤 1 s에 NavFn이 돌아가는 길을 낸다
            plan = straight if t < 21.0 else detour
            return LadderInput('g', 6.0, (0.0, 0.0), 0.0, classify_wait((1, 1, 77), None, None),
                               plan_xy=plan, plan_t=t)
        d = 0.4 * (t - 25.0)                                   # 표시를 피한 길로 남쪽으로 (손님은 시야에서 빠짐)
        return LadderInput('g', 12.0 - d, (0.0, -d), -math.pi / 2, plan_xy=detour, plan_t=t)
    log = run(ladder, 70.0, obs)
    acts = actions(log)
    assert acts[0] == (pytest.approx(20.0, abs=0.11), ACT_BLOCK)
    assert any(e == EV_DETOUR_OK for _, _, evs in log for e, _ in evs)
    assert ACT_UNBLOCK not in [a for _, a in acts]              # 20 + 60 s 전에는 거두지 않는다 (70 s까지 봄)


def test_guest_standing_long_hands_off_at_60s_without_unlock():
    # 행동 2·7: 손님이 계속 서 있으면 30 s 대기 상한으로 다시 세지 않는다 (12/3 guest1: 30 s 뒤 풀기가 손님 옆으로 밀어
    # 0.012 m까지 붙음). 20 s 표시 → 60 s 관제로 넘김, 그 사이 풀기·지우기 없음
    ladder = ProgressLadder()

    def obs(t):
        return LadderInput('g', 6.0, (0.0, 0.0), 0.0, classify_wait((1, 1, 77), None, None))
    log = run(ladder, 65.0, obs)
    assert first(log, ACT_UNLOCK) is None and first(log, ACT_CLEAR) is None
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    assert first(log, ACT_CANCEL) == pytest.approx(60.0, abs=0.11)


def test_following_walking_guest_while_progressing_never_marks():
    # 12/3 검토 4: 천천히 걷는 손님 뒤를 따라가며(0.1 m/s) 진행하면 손님 대기 시계가 계속 처음부터 → 표시·넘기기 없음
    ladder = ProgressLadder()

    def obs(t):
        wait = classify_wait((1, 1, 88), None, None)
        return LadderInput('g', 10.0 - 0.1 * t, (0.1 * t, 0.0), 0.0, wait)
    log = run(ladder, 70.0, obs)
    assert actions(log) == []


def test_guest_track_flicker_keeps_guest_clock():
    # 12/3 검토 5: 서 있는 손님 트랙이 5 s마다 2 s 끊겨도 20 s 표시·60 s 넘기기 시계는 이어진다
    ladder = ProgressLadder()

    def obs(t):
        seen = (t % 5.0) < 3.0
        wait = classify_wait((1, 1, 77 if seen else -1), None, None)
        return LadderInput('g', 6.0, (0.0, 0.0), 0.0, wait)
    log = run(ladder, 62.0, obs)
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=1.1)
    assert first(log, ACT_CANCEL) == pytest.approx(60.0, abs=1.1)


def test_guest_mark_withdrawn_when_guest_leaves_before_robot_moves():
    # 12/3 검토 6: 20 s 표시 뒤 손님이 비키고 로봇이 아직 그 자리면 표시를 거둬 원래 길로 간다
    ladder = ProgressLadder()

    def obs(t):
        if t < 23.0:
            return LadderInput('g', 6.0, (0.0, 0.0), 0.0, classify_wait((1, 1, 77), None, None))
        return LadderInput('g', 6.0, (0.0, 0.0), 0.0)
    log = run(ladder, 30.0, obs)
    acts = actions(log)
    assert [a for _, a in acts][:2] == [ACT_BLOCK, ACT_UNBLOCK]
    assert acts[1][0] == pytest.approx(23.0 + 3.0, abs=0.2)


def test_turning_in_place_does_not_restart_guest_clock():
    # 12/3 새 눈 검토 2-1: 손님 앞에서 MPPI가 0.3 rad씩 좌우로 흔들어도 손님 대기 시계는 이어진다 (20 s 표시·60 s 넘기기)
    ladder = ProgressLadder()

    def obs(t):
        yaw = 0.35 if int(t // 8) % 2 else 0.0                 # 8 s마다 0.35 rad 돌았다 돌아옴
        return LadderInput('g', 6.0, (0.0, 0.0), yaw, classify_wait((1, 1, 77), None, None))
    log = run(ladder, 62.0, obs)
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    assert first(log, ACT_CANCEL) == pytest.approx(60.0, abs=0.11)


def test_guest_mark_not_expired_by_time_during_long_detour():
    # 12/3 새 눈 검토 2-2: 손님 표시는 block_hold_s(60 s)로 거두지 않는다. 거두면 긴 돌아가기 도중 NavFn이 손님 쪽 원래 길로
    # 되돌아가 표시→대기를 되풀이한다
    ladder = ProgressLadder()
    straight = np.array([[x, 0.0] for x in np.linspace(0.0, 6.0, 25)])
    detour = np.array([[0.0, -y] for y in np.linspace(0.0, 3.0, 13)] + [[x, -3.0] for x in np.linspace(0.25, 40.0, 160)])

    def obs(t):
        if t < 25.0:
            plan = straight if t < 21.0 else detour
            return LadderInput('g', 6.0, (0.0, 0.0), 0.0, classify_wait((1, 1, 77), None, None),
                               plan_xy=plan, plan_t=t)
        d = 0.3 * (t - 25.0)
        return LadderInput('g', 43.0 - d, (0.0, -d), -math.pi / 2, plan_xy=detour, plan_t=t)
    log = run(ladder, 110.0, obs)
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    assert first(log, ACT_UNBLOCK) is None                      # 20 + 60 s 지나도 (110 s까지) 그대로


def test_brief_passerby_delays_unlock_only_by_its_own_length():
    # 1 s 지나간 행인(움직이는 물체 경고) 뒤에는 풀기 금지가 10 s가 아니라 1 s
    ladder = ProgressLadder()

    def obs(t):
        safety = (SAFETY_LEVEL_WARNING, 1, 372 if 1.0 <= t < 2.0 else -1)
        return LadderInput('g5', 14.8, (7.72, 0.25), -2.40, classify_wait(safety, None, None))
    log = run(ladder, 10.0, obs)
    assert first(log, ACT_UNLOCK) == pytest.approx(5.0, abs=0.11)


# ---------------------------------------------------------------------- 4. 관제 대치 양보 대기
def test_standoff_yield_backing_is_not_a_stall():
    # 관제 standoff: 0.6 m 비키고(남은 거리 +0.6 = 새 길 기준) 8 s 서 있기 (zone_client/state backing) → 다시 진행
    ladder = ProgressLadder()

    def obs(t):
        if t < 4.0:
            return LadderInput('g', 5.0, (0.0, 0.0), 0.0, 'zone:backing' if t >= 2.0 else None)
        if t < 16.0:
            back = min(0.15 * (t - 4.0), 0.6)
            return LadderInput('g', 5.0 + back, (-back, 0.0), 0.0, 'zone:backing')
        return LadderInput('g', 5.6 - 0.3 * (t - 16.0), (-0.6 + 0.3 * (t - 16.0), 0.0), 0.0)
    log = run(ladder, 30.0, obs)
    assert actions(log) == []


def test_peer_robot_ahead_waits_for_fleet_standoff():
    path = np.column_stack((np.linspace(0, 5, 51), np.zeros(51)))
    assert peer_on_path(path, [('amr_02', 1.2, 0.3)])[0] == 'amr_02'
    assert peer_on_path(path, [('a', 1.2, 1.2), ('b', 3.5, 0.0)]) is None    # 옆 통로, 2 m보다 멀리
    ladder = ProgressLadder()

    def obs(t):
        peer = 'amr_02' if t < 40.0 else None                            # 관제 양보 두 바퀴 약 42 s 안쪽
        if t < 40.0:
            return LadderInput('g', 5.0, (0.0, 0.0), 0.0, classify_wait((0, 0, -1), 'idle', peer))
        return LadderInput('g', 5.0 - 0.3 * (t - 40.0), (0.3 * (t - 40.0), 0.0), 0.0)
    log = run(ladder, 50.0, obs)
    # 30 s까지는 대기로 빼고, 그 뒤 3 s에 풀기 (로봇이 아직 앞에 있으면 안전 규칙이 다가가는 후보를 거른다), 8 s에 지우기.
    # 막힌 자리 표시·넘기기까지는 가지 않는다 (상대가 비키면 진행)
    assert first(log, ACT_UNLOCK) == pytest.approx(33.0, abs=0.11)
    assert {a for _, a in actions(log)} == {ACT_UNLOCK, ACT_CLEAR}


# ---------------------------------------------------------------------- 5. 좁은 통로
def test_narrow_aisle_slow_progress_stays_quiet():
    # 몸 하나 폭 통로를 0.1 m/s로 (MPPI가 띠에 묶여 느림): 1 s마다 0.1 m 진행
    ladder = ProgressLadder()
    log = run(ladder, 60.0, lambda t: LadderInput('g', 8.0 - 0.1 * t, (0.1 * t, 0.0), 0.0))
    assert actions(log) == []


def test_narrow_aisle_side_walls_block_every_unlock_then_ladder_hands_off():
    # 옆 벽 4 cm (안전 노드 옆 여유 5 cm 안): 어떤 후보도 안전 규칙을 못 지난다 → 풀기 실패, 단계대로
    walls = np.vstack([seg((-2.0, HY + 0.04), (2.0, HY + 0.04)), seg((-2.0, -HY - 0.04), (2.0, -HY - 0.04)),
                       seg((HX + 0.15, -HY), (HX + 0.15, HY))])
    path = np.column_stack((np.linspace(0, 4, 41), np.zeros(41)))
    target = unlock_target(path, (0.0, 0.0, 0.3), None)                      # 경로에서 17° 틀어져 섰다
    assert choose_unlock(walls, RULE, CANDS, target) is None
    _, why, commands = closed_loop_unlock(walls, walls, (0.0, 0.0, 0.0), path, None)
    assert why.startswith('경로 방향') or '없음' in why
    assert commands == [] or all(c == (0.0, 0.0) for c in commands)

    ladder = ProgressLadder()
    ids = iter(['g', 'g-retry1', 'g-retry2'])
    state = {'goal': next(ids), 'cancel_t': None}

    def obs(t):
        if state['cancel_t'] is not None and t >= state['cancel_t'] + 0.5:
            state['goal'], state['cancel_t'] = next(ids, None), None       # amr_bt가 0.5 s 뒤 다시 보냄
        return LadderInput(state['goal'], 4.0, (0.0, 0.0), 0.0) if state['goal'] else LadderInput(None)
    log = []
    for k in range(int(60 / DT) + 1):
        t = k * DT
        step = ladder.update(t, obs(t))
        if ACT_UNLOCK in step.actions:
            ladder.unlock_finished(t)
        if ACT_CANCEL in step.actions:
            state['cancel_t'] = t
        if step.actions or step.events:
            log.append((round(t, 2), step.actions, step.events))
    acts = actions(log)
    assert first(log, ACT_CLEAR) == pytest.approx(8.0, abs=0.11)
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    cancels = [t for t, a in acts if a == ACT_CANCEL]
    assert cancels[0] == pytest.approx(45.0, abs=0.11) and len(cancels) == 3
    assert cancels[-1] - cancels[0] < 2.0                                    # 관제 stall 60 s보다 먼저 끝
    assert any(e == EV_HANDOFF_DONE for _, _, evs in log for e, _ in evs)
    assert (45.0, ACT_UNBLOCK) in [(round(t), a) for t, a in acts]           # 넘기며 표시를 거둔다


def test_new_unrelated_goal_after_handoff_is_not_cancelled():
    ladder = ProgressLadder()
    log = run(ladder, 46.0, lambda t: LadderInput('g', 4.0, (0.0, 0.0), 0.0))
    assert first(log, ACT_CANCEL) == pytest.approx(45.0, abs=0.11)
    run(ladder, 5.0, lambda t: LadderInput(None), t0=46.1)                  # 목표 끝, 3 s 넘게 지남
    log2 = run(ladder, 5.0, lambda t: LadderInput('return', 9.0, (0.0, 0.0), 0.0), t0=51.2)
    assert ACT_CANCEL not in [a for _, a in actions(log2)]


# ---------------------------------------------------------------------- 6. 가다 서기 (Gazebo 장면 stall1, 75ec422)
def load_stall1_scene():
    with open(os.path.join(DATA, 'stall1_scene_75ec422.json')) as f:
        return json.load(f)['rows']


def replay(rows, ladder):
    """기록 그대로 0.1 s씩 (풀기 명령은 기록에 이미 들어 있어 바로 끝난 것으로). [(t, y, 이벤트, 설명)]"""
    out = []
    for t, x, y, yaw, remaining in rows:
        step = ladder.update(t, LadderInput('g', remaining, (x, y), yaw))
        if ACT_UNLOCK in step.actions:
            ladder.unlock_finished(t)
        out += [(t, y, e, detail) for e, detail in step.events]
    return out


def test_stall1_stop_and_go_reaches_detour_before_leaving_the_spot():
    # 75ec422 Gazebo: 1.0 m 통로(키운 몸 0.737 m)에서 MPPI가 0.2~0.6 m 가다 "경로 계산 실패"로 서기를 되풀이, 90 s에 1.5 m.
    # 옛 사다리는 작은 진행마다 처음으로 돌아가 지우기를 두 번 하고 막힌 자리 표시·넘기기는 한 번도 못 갔다(최장 정지 30 s).
    # 단계 시계는 작은 진행 동안만 멈추므로 시작 자리 1 m 안에서 20 s 표시까지 간다
    rows = load_stall1_scene()
    assert rows[-1][0] == pytest.approx(89.8, abs=0.2)
    assert max(r[2] for r in rows) - rows[0][2] == pytest.approx(1.55, abs=0.05)     # 90 s에 1.5 m
    log = replay(rows, ProgressLadder())
    when = {}
    for t, y, e, _ in log:
        when.setdefault(e, (t, y))
    assert when[ACT_CLEAR][0] == pytest.approx(15.7, abs=0.5)
    t_block, y_block = when[ACT_BLOCK]
    assert t_block == pytest.approx(36.6, abs=0.5)
    assert y_block - rows[0][2] < 1.0                                   # 아직 시작 자리 1 m 안
    resets = [(t, y) for t, y, e, _ in log if e == 'progress']
    assert resets and all(y - rows[0][2] >= 1.0 for _, y in resets)    # 처음으로는 1 m 벗어난 뒤에만
    assert resets[0][0] > t_block


def test_circling_within_one_metre_goes_all_the_way_to_handoff():
    # 같은 자리에서 0.6 m 앞으로 갔다 돌아오기(남은 거리도 따라 흔들림)를 되풀이: 작은 진행은 많지만 제대로 된 진행은 없다
    ladder = ProgressLadder()

    def obs(t):
        phase = (t % 8.0)
        x = 0.3 * phase if phase < 2.0 else (0.6 if phase < 4.0 else max(0.6 - 0.3 * (phase - 4.0), 0.0))
        return LadderInput('g', 6.0 - x, (x, 0.0), 0.0)
    log = run(ladder, 120.0, obs, on_unlock=ladder.unlock_finished)
    assert first(log, ACT_CLEAR) is not None and first(log, ACT_BLOCK) is not None
    assert first(log, ACT_CANCEL) is not None and first(log, ACT_CANCEL) < 120.0
    assert not [e for _, _, evs in log for e, _ in evs if e == 'progress']


def test_slow_steady_progress_resets_the_stage_clock():
    # 0.1 m/s로 꾸준히 (10 s에 1 m): 작은 진행이 1 s마다라 시계가 안 가고, 1 m마다 처음으로 - 아무 동작 없음
    ladder = ProgressLadder()
    log = run(ladder, 60.0, lambda t: LadderInput('g', 8.0 - 0.1 * t, (0.1 * t, 0.0), 0.0))
    assert actions(log) == []
    assert ladder.episode.stalled < 1.0


# ---------------------------------------------------------------------- 그 밖의 정상 주행
def test_start_rotation_180_is_progress():
    # 새 경로가 등 뒤: shim이 1.07 rad/s로 180° 돈다(약 3.3 s, 남은 거리는 안 준다) → 출발
    ladder = ProgressLadder()

    def obs(t):
        if t < 3.3:
            return LadderInput('g', 6.0, (0.0, 0.0), wrap(t / 3.3 * math.pi))
        return LadderInput('g', 6.0 - 0.5 * (t - 3.3), (-0.5 * (t - 3.3), 0.0), math.pi)
    assert actions(run(ladder, 10.0, obs)) == []


def test_spinning_forever_is_not_progress():
    # 거리 진행 없이 빙빙 돌기는 2π까지만 진행으로 친다
    ladder = ProgressLadder()
    log = run(ladder, 20.0, lambda t: LadderInput('g', 6.0, (0.0, 0.0), wrap(1.0 * t)))
    assert first(log, ACT_UNLOCK) == pytest.approx(2 * math.pi + 3.0, abs=0.4)


def test_detour_to_longer_route_while_driving_is_progress():
    # 손님이 통로를 막아 3 m 더 긴 길로 다시 계획 → 그 길을 달린다
    ladder = ProgressLadder()

    def obs(t):
        x = 0.4 * t
        remaining = 6.0 - x if t < 5.0 else 9.0 - (x - 2.0)
        return LadderInput('g', remaining, (x, 0.0), 0.0)
    assert actions(run(ladder, 15.0, obs)) == []


def test_replan_shorter_without_moving_is_not_progress():
    ladder = ProgressLadder()
    log = run(ladder, 5.0, lambda t: LadderInput('g', 6.0 - 0.05 * t, (0.0, 0.0), 0.0))
    assert first(log, ACT_UNLOCK) == pytest.approx(3.0, abs=0.11)


def test_block_released_after_moving_away_and_on_goal_change():
    ladder = ProgressLadder()
    run(ladder, 20.0, lambda t: LadderInput('g', 6.0, (0.0, 0.0), 0.0))
    assert ladder.blocking

    def obs(t):                                                       # 돌아가는 길 (8 m, 새 길 기준) 달리기
        return LadderInput('g', 8.0 - 0.4 * (t - 20.1), (0.0, -0.4 * (t - 20.1)), 0.0)
    log = run(ladder, 5.0, obs, t0=20.1)
    assert first(log, ACT_UNBLOCK) == pytest.approx(20.1 + 2.5, abs=0.15)  # 진행 뒤 1.0 m
    ladder = ProgressLadder()
    run(ladder, 20.0, lambda t: LadderInput('g', 6.0, (0.0, 0.0), 0.0))
    log = run(ladder, 0.2, lambda t: LadderInput('other', 3.0, (0.0, 0.0), 0.0), t0=20.1)
    assert first(log, ACT_UNBLOCK) == pytest.approx(20.1)


def test_acting_holds_new_actions_and_ignores_own_rotation():
    # 풀기·탈출이 명령을 내는 동안 새 동작은 미루고, 그 회전은 진행으로 세지 않는다
    ladder = ProgressLadder()
    run(ladder, 3.0, lambda t: LadderInput('g', 6.0, (0.0, 0.0), 0.0))
    log = run(ladder, 6.0, lambda t: LadderInput('g', 6.0, (0.0, 0.0), wrap(0.3 * (t - 3.1)), acting=True),
              t0=3.1)
    assert actions(log) == []
    log = run(ladder, 0.1, lambda t: LadderInput('g', 6.0, (0.0, 0.0), wrap(0.3 * 6.0)), t0=9.2)
    assert ACT_CLEAR in [a for _, a in actions(log)]                       # 미룬 8 s 지우기


# ---------------------------------------------------------------------- 기하·설정
def test_point_along_and_barrier_points():
    path = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 2.0]])
    assert point_along(path, 0.5) == pytest.approx((0.5, 0.0, 0.0))
    assert point_along(path, 1.5) == pytest.approx((1.0, 0.5, math.pi / 2))
    assert point_along(path, 10.0) == pytest.approx((1.0, 2.0, math.pi / 2))
    b = barrier_points(path, ahead=0.6, half_width=0.8, spacing=0.05)
    assert b.shape == (33, 2)
    assert np.allclose(b[:, 0], 0.6) and b[0, 1] == pytest.approx(-0.8) and b[-1, 1] == pytest.approx(0.8)
    assert to_body((1.0, 1.0, math.pi / 2), (1.0, 2.0, math.pi)) == pytest.approx((1.0, 0.0, math.pi / 2))


def test_clearance_mode_uses_escape_criterion():
    # 안전 노드 정지 중(카운터 몸 앞 4 cm): 여유 기준 = 탈출과 같은 후진
    counter = seg((HX + 0.04, -0.8), (HX + 0.04, 0.8))
    unlocker = Unlocker(RULE, CANDS)
    unlocker.start(0.0, MODE_CLEARANCE)
    cmd, finished = unlocker.step(0.0, counter, None, None)
    assert finished is None and cmd[0] < 0
    with pytest.raises(ValueError):
        unlocker.start(0.0, 'x')


def test_params_validation():
    with pytest.raises(ValueError):
        LadderParams(clear_s=2.0)                       # 풀기보다 먼저
    with pytest.raises(ValueError):
        LadderParams(handoff_cancels=0)
    with pytest.raises(ValueError):
        LadderParams(progress_distance=0.0)


def test_escape_yaml_ladder_matches_params():
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'escape.yaml')
    with open(path) as f:
        values = yaml.safe_load(f)['/**/escape']['ros__parameters']['ladder']
    fields = set(LadderParams.__dataclass_fields__) - {'max_turn_credit', 'max_dt'}
    assert fields <= set(values)
    assert LadderParams(**{k: values[k] for k in fields}) == LadderParams()
    assert values['enabled'] is True


def test_handoff_cancels_match_amr_bt_retries():
    # amr_bt는 Nav2 취소를 실패로 보고 nav_retries번 다시 보낸다. 모두 취소해야 작업 실패 → 관제가 다시 맡긴다
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'task', 'amr_bt', 'config', 'amr_bt.yaml')
    with open(path) as f:
        retries = yaml.safe_load(f)['/**']['ros__parameters']['nav_retries']
    assert LadderParams().handoff_cancels == retries + 1


# ---------------------------------------------------------------------- 7. 표시 뒤 다른 길 없음 → 바로 넘기기 (12/3 stall1 교훈)
# stall1 사다리 실행(progress-ladder 작업 폴더 결과 _20261203-024050, rosbag /amr_01/plan): 20 s 표시 뒤 30 s 동안 경로 62개가
# 모두 같은 길 - 0.6 m 앞 (7.92, 1.04), 1.5 m 앞 (7.94, 1.94), 3 m 앞 (7.74, 3.31). 표시 자리를 그대로 지나는 경로뿐이라
# 로봇은 45 s 넘기기까지 서 있었다 (표시 토픽이 전역 costmap에 닿지 않은 것도 원인, amr_bringup nav2_profile 고침)
STALL1_ROUTE_TAIL = [(7.94, 1.94), (7.74, 3.31), (7.30, 3.60), (-4.5, 4.0)]


def stall1_route(x, y):
    """그 실행의 경로 모양: 로봇에서 x 7.92 통로로 북쪽, 매장 앞 통로(y 3.6)로 서쪽."""
    north = [(7.92, yy) for yy in np.arange(y + 0.05, 1.94, 0.05)]
    return np.array([(x, y)] + north + STALL1_ROUTE_TAIL)


def stall1_detour(x, y):
    """표시를 피한 경로 (남쪽 통로로 돌아감, 표시 선에서 멀다)."""
    return np.array([(x, y), (x, y - 0.5), (7.9, -2.0), (2.0, -2.0), (-4.5, 4.0)])


def replay_with_plans(rows, ladder, route_after_block, plan_period=1.15):
    """stall1 기록 + 경로를 plan_period마다 받은 것으로. 표시 뒤 경로 모양은 route_after_block(x, y).
    [(t, 동작들, 이벤트들)]"""
    out, plan_t, plan = [], -math.inf, None
    for t, x, y, yaw, remaining in rows:
        if t - plan_t >= plan_period - 1e-9:
            plan_t = t
            # 표시 다음 경로부터 표시 뒤 모양 (표시 순간에 받은 경로는 표시 앞 모양)
            plan = route_after_block(x, y) if ladder.blocking else stall1_route(x, y)
        step = ladder.update(t, LadderInput('g', remaining, (x, y), yaw, plan_xy=plan, plan_t=plan_t))
        if ACT_UNLOCK in step.actions:
            ladder.unlock_finished(t)
        if step.actions or step.events:
            out.append((t, step.actions, step.events))
    return out


def test_stall1_block_on_the_only_route_hands_off_right_away():
    rows = load_stall1_scene()
    ladder = ProgressLadder()
    log = replay_with_plans(rows, ladder, stall1_route)
    t_block = first(log, ACT_BLOCK)
    # 기록에서 표시 순간엔 3 s 안 경로가 없었다(Nav2 5 s 대기 복구) - 표시 선은 가장 최근 경로로 만든다
    assert next(r[4] for r in rows if r[0] >= t_block) is None
    assert t_block == pytest.approx(36.6, abs=0.5)               # 표시 시각은 그대로 (test_stall1_stop_and_go…)
    t_cancel = first(log, ACT_CANCEL)
    # 표시 뒤 2.5 s부터 받은 경로 두 개(1.15 s 간격)가 표시 선을 지남 → 45 s 단계(기록에서 약 61 s)를 기다리지 않는다
    assert t_block + 2.5 < t_cancel <= t_block + 2.5 + 2 * 1.15 + 0.11
    step = next(acts for t, acts, _ in log if t == t_cancel)
    assert step[:2] == (ACT_UNBLOCK, ACT_CANCEL)                  # 표시를 먼저 거두고 넘긴다
    assert not ladder.blocking
    events = [e for _, _, evs in log for e, _ in evs]
    assert 'detour_none' in events and 'detour_ok' not in events


def test_stall1_block_with_a_detour_keeps_the_mark():
    rows = load_stall1_scene()
    ladder = ProgressLadder()
    log = replay_with_plans(rows, ladder, stall1_detour)
    t_block = first(log, ACT_BLOCK)
    events = [(t, e) for t, _, evs in log for e, _ in evs]
    assert any(e == 'detour_ok' and t_block + 2.5 <= t <= t_block + 4.0 for t, e in events)
    assert not any(e == 'detour_none' for _, e in events)
    cancel = first(log, ACT_CANCEL)
    assert cancel is None or cancel >= t_block + 20.0             # 기록은 서 있으니 45 s 단계는 그대로


def integ3peak_ladder(plan_at, seconds=50.0):
    """integ3peak 5호 자리(실측 경로 앞부분)에 서 있다. plan_at(t) → (경로, 받은 시각)."""
    _, _, pose, path, _ = load_integ3peak()
    ladder = ProgressLadder()

    def obs(t):
        plan, plan_t = plan_at(t, path, pose)
        return LadderInput('g5', 14.82, pose[:2], pose[2], plan_xy=plan, plan_t=plan_t)
    return ladder, run(ladder, seconds, obs, on_unlock=lambda t: ladder.unlock_finished(t)), path, pose


def test_integ3peak_barrier_crosses_the_measured_route():
    _, _, pose, path, _ = load_integ3peak()
    barrier = barrier_points(path)
    assert route_crosses(path, barrier)
    north = np.array([pose[:2], (7.95, 0.6), (7.95, 3.6), (-4.5, 4.0)])    # 들어온 북쪽 통로로 되돌아가는 길
    assert not route_crosses(north, barrier)


def test_integ3peak_no_plan_after_block_hands_off_four_seconds_later():
    # 표시가 유일한 길을 닫아 NavFn이 실패: 경로가 더 안 온다 (마지막은 표시 전 19 s)
    def plan_at(t, path, pose):
        return path, math.floor(min(t, 19.0))
    ladder, log, _, _ = integ3peak_ladder(plan_at)
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    assert first(log, ACT_CANCEL) == pytest.approx(24.0, abs=0.11)
    assert first(log, ACT_UNBLOCK) == pytest.approx(24.0, abs=0.11)
    assert len(actions(log)) == len(set(actions(log)))              # 같은 시각 같은 동작 두 번 없음


def test_integ3peak_plans_through_the_mark_hand_off_after_two():
    def plan_at(t, path, pose):                                     # 1 Hz로 같은 길
        return path, math.floor(t)
    ladder, log, _, _ = integ3peak_ladder(plan_at)
    # 표시 20 s, 볼 수 있는 경로 22.5 s 뒤 → 23 s·24 s 경로 두 개가 표시를 지남
    assert first(log, ACT_CANCEL) == pytest.approx(24.0, abs=0.11)


def test_integ3peak_one_plan_through_the_mark_is_not_enough():
    # 전역 costmap 지우기 직후 한 번은 표시 없이 계획될 수 있다: 23 s만 같은 길, 그 뒤 북쪽으로 돌아가는 길
    def plan_at(t, path, pose):
        k = math.floor(t)
        if k <= 20 or k == 23:                                      # 표시 순간(20 s)까지는 원래 길
            return path, k
        return np.array([pose[:2], (7.95, 0.6), (7.95, 3.6), (-4.5, 4.0)]), k
    ladder, log, _, _ = integ3peak_ladder(plan_at)
    events = [(t, e) for t, _, evs in log for e, _ in evs]
    assert not any(e == 'detour_none' for _, e in events)
    assert any(e == 'detour_ok' for _, e in events)
    assert first(log, ACT_CANCEL) == pytest.approx(45.0, abs=0.11)   # 서 있으니 45 s 넘기기는 그대로


def test_detour_check_is_skipped_without_plan_info():
    # 경로 정보를 안 주면(plan_t None) 예전과 같다: 20 s 표시, 45 s 넘기기
    ladder = ProgressLadder()
    log = run(ladder, 46.0, lambda t: LadderInput('g', 6.0, (0.0, 0.0), 0.0))
    assert first(log, ACT_BLOCK) == pytest.approx(20.0, abs=0.11)
    assert first(log, ACT_CANCEL) == pytest.approx(45.0, abs=0.11)


def test_route_crosses_uses_segments_not_only_vertices():
    barrier = np.array([[0.0, y] for y in np.linspace(-0.8, 0.8, 33)])
    assert route_crosses(np.array([[-1.0, 0.0], [1.0, 0.0]]), barrier)          # 꼭짓점은 멀어도 선분이 지남
    assert not route_crosses(np.array([[-1.0, 1.2], [1.0, 1.2]]), barrier)      # 끝 0.4 m 밖
    assert not route_crosses(np.zeros((0, 2)), barrier)
