"""식당 진행 감시 사다리 (ROS 비의존). escape_node가 매 주기 ProgressLadder.update()를 부른다.

왜 필요한가 (실측): 측정마다 "목표가 남았는데 안 움직이는" 새 원인이 나왔다 (12/2 픽업 자리 띠 → 12/3 integ1 반대 방향 자리
제자리 회전 → integ3peak 5호). 원인별로 고치는 대신 원인과 상관없이 "진행이 없다"만 보고 단계적으로 푼다.
지금까지 장치 셋은 사이에 구멍이 있었다:
- 탈출(escape.py)은 안전 노드 진행 경로 정지 + 이동 명령일 때만 시작한다. integ3peak 5호는 안전 정지 없이(근접 0.17~0.20 m는
  "진행 경로 밖" 경고) MPPI가 스스로 (0, 0)을 내서 탈출이 한 번도 안 돌았다
- Nav2 progress checker(0.5 m/10 s) → BT 복구(지우기 → 회전 → 5 s → 후진)는 순서가 고정이라 이 자리에 맞는 후진이 4번째
  (약 60 s 뒤)다. 회전은 키운 몸으로 검사해 "Collision Ahead"로 실패했다
- 관제 갇힘(stall_s 60 s, 0.5 m)은 짐을 실은 로봇은 로그만 남긴다

integ3peak 5호 (bag으로 확인, 시뮬 시각): 시뮬 111 s 출발, 북쪽 통로(x 7.95)로 내려와 + 자 교차점에서 서쪽 팔로 일찍 꺾다가
(7.72, 0.25), 방향 −138°(대각선)로 섰다(시뮬 약 131~181 s). 로컬 costmap(원시 LiDAR + 5 cm 칸)에서 키운 몸(몸 ⊕ 0.10)은
경로 방향(서쪽, −42° 더)으로 15°만 돌아도 LETHAL 칸에 닿고, 앞으로 가면 모서리 쪽이라 비용이 오르고, MPPI는 뒤로 못 간다
(vx_min 0) → 출력 (0, 0). 실제 몸 여유는 0.20 m(매끈한 스캔으로 회전 쓸고 가는 여유 0.15 m)라 안전 노드는 막지 않았다.
기존 탈출 기준(몸–장애물 최소 여유를 늘리는 움직임)으로는 늘어나는 후보가 없다(앞·뒤 +0.000, 회전은 줄어듦) — 여유가 아니라
"경로를 따라갈 자세"가 문제였다. 그래서 1단 움직임은 같은 후보·같은 안전 규칙으로 고르되, 기준을 경로(또는 목표 자세)에
가까워지는 것으로 바꾼다 (choose_unlock). 안전 정지 중이면 기존 여유 기준(escape.choose_escape)이 맞다.

기준 하나: Nav2가 목표를 수행 중인데 남은 거리(1 Hz로 다시 계획한 경로 길이)가 progress_distance(0.10 m) 넘게 줄면서
몸도 progress_move(0.10 m) 넘게 움직인 일이 없는 시간. 두 조건을 같이 보는 까닭: 5호는 서 있는 동안 다시 계획한 경로 길이가
14.4~15.8 m로 흔들렸다 (경로 길이만 보면 가짜 진행). 몸만 보면 제자리 왔다 갔다를 진행으로 본다.
- 더 긴 경로로 바뀌면(route_jump 0.5 m 넘게 늘면) 그 길이를 새 기준으로 잡는다 (돌아가는 길을 달리면 다시 줄어든다). 시계는 그대로
- 제자리 회전은 Nav2가 낸 것만 progress_turn(0.3 rad)마다 진행으로 친다 (출발 회전 180°는 약 3.3 s라 3 s 단계에 걸린다).
  목표 하나에 거리 진행 없이 2π까지만 (빙빙 도는 것은 진행이 아니다). 사다리·탈출이 낸 회전은 세지 않는다
- 정상 대기는 시계를 멈춘다 (wait): 정지 이유 판정(amr_safety.stop_reason.wait_reason)이 WAIT_ZONE·WAIT_ROBOT·WAIT_GUEST
  (서 있는 손님 포함)이거나 사다리 몫이 아닌 정지(ESTOP·SENSOR·LOCALIZATION)일 때. 대기 판정은 그 한 곳에만 있다.
  손님이 오래 서 있으면 다른 길이 필요하므로 대기가 wait_cap_s(30 s) 넘게 이어지면 다시 센다

시계 둘 (12/3 장면 stall1_bench_gap_stuck, 75ec422: 처음엔 "작은 진행 한 번이면 처음으로"였다. 1.0 m 통로에서 MPPI가 0.2~0.6 m
가다 서기를 되풀이하자 그때마다 1단계로 돌아가 90 s에 1.5 m, 지우기·표시·넘기기까지 한 번도 못 갔다):
- 풀기 시계(idle): 마지막 작은 진행 뒤 시간. unlock_s(3 s)면 풀기 움직임. 작은 진행마다 0 - 조금 가다 다시 서면 그 자리에서 또 푼다
- 단계 시계(stalled): 지우기·표시·넘기기. 작은 진행 뒤 progress_hold_s(1.5 s)만 멈추고(0.10 m를 1.5 s 안에 = 0.067 m/s 넘게
  가는 동안은 안 센다) 0으로는 "제대로 된 진행"에서만 돌린다: 최근 rate_window_s(10 s)에 남은 거리가 rate_distance(0.5 m, 평균
  0.05 m/s = 순항 0.8 m/s의 6 %) 넘게 줄고, 시계를 잡은 자리에서 몸이 spot_radius(1.0 m, 탈출 spot_radius와 같다) 넘게 벗어났을 때.
  같은 자리를 맴돌거나(1 m 안) 조금씩 기면 시계가 계속 가서 20 s 막힌 자리 표시·45 s 넘기기까지 반드시 간다.
  보통 주행(0.3 m/s)은 0.33 s마다 작은 진행이라 시계가 멈춰 있고 3.3 s마다 0으로 돌아간다

단계 (단계 시계, 정상 대기 뺌):
  3 s  풀기 움직임: 탈출 후보 8개 중 안전 노드 규칙에 안 걸리는 것으로 경로 방향·목표 자세로 (attempt_s 4 s, 끝나면 settle_s 2 s
       MPPI에 돌려주고, 진행이 없으면 다시, 최대 max_unlocks 3번)
       근거: 진행 없음 3 s는 MPPI가 사람·로봇 없이 서는 정상 경우(제동 1 s 안팎, 출발 회전은 회전 진행으로 셈)보다 길고
       탈출 시작(안전 정지 2 s)과 비슷하다. 5호는 이 단계에서 풀린다 (test_progress_ladder: 오른쪽 회전 두 번에 경로 방향 15° 안)
  8 s  costmap 지우기 (로컬·전역): LiDAR 잡음·지나간 손님 자국이 남은 칸. 1 s 재계획 BT가 새 costmap으로 다시 계획한다.
       풀기 한 번(3 + 4 s) 뒤, Nav2 기본 진행 실패(10 s)가 있던 자리보다 먼저
  20 s 막힌 자리 표시 → 돌아가기: 경로 block_ahead(0.6 m) 앞에 경로와 직각으로 가로막는 가상 점(폭 ±0.8 m)을 전역 costmap
       장애물 층(관측원 progress_ladder)에 낸다 → NavFn이 다른 길로. 풀기 세 번·지우기 뒤에도 같은 자리면 그 길은 이 로봇에게
       못 지나가는 곳으로 본다. 표시는 진행이 이어져 표시 자리에서 1 m 멀어지거나, 목표가 바뀌거나, block_hold_s(60 s)면 거둔다
       (빈 점 + 전역 costmap 지우기: 장애물 층 칸은 스캔이 그 자리를 다시 볼 때까지 남는다)
       표시 뒤 다른 길이 없으면 바로 거두고 넘긴다 (_check_detour, 12/3 stall1 교훈: 표시가 유일한 길을 닫자 로봇이 45 s
       넘기기까지 서 있었다). 다른 길 없음 = 표시가 전역 costmap에 들어간 뒤(detour_settle_s 2.5 s = 전역 갱신 1 Hz +
       재계획 1 Hz 한 번씩) 받은 경로가 detour_cross_plans(2)번 잇달아 표시 선을 지남, 또는 표시 뒤 detour_no_plan_s(4 s)
       동안 경로가 하나도 안 옴(NavFn 실패. 식당 BT 복구는 지역 지우기 + 1 s 대기라 재계획 틈이 약 2.5 s다)
  45 s 넘기기: Nav2 목표 취소. amr_bt는 취소를 실패로 보고 nav_retries(2)번 다시 보내므로 같은 사다리에서 handoff_retry_s(3 s) 안에
       다시 온 목표도 취소한다 (모두 handoff_cancels 3번) → amr_bt FAILED(NAV_NO_PATH) → 관제가 다른 로봇(짐을 실었으면 같은
       로봇 새로)에 맡긴다. 관제 갇힘 stall_s 60 s보다 먼저(45 + 재시도 약 1 s), 돌아가기에 25 s
Nav2 기본 복구와 싸우지 않게: 식당은 progress checker를 이 사다리 뒤(55 s, amr_bringup nav2_profile)로 미루고, 식당 BT
(amr_bringup behavior_trees/restaurant_navigate_to_pose.xml)는 회전·후진·5 s 대기 복구를 빼고 지역 costmap 지우기 + 1 s
대기만 한다. 서 있는 로봇에 Nav2가 움직임을 내는 곳은 MPPI 하나, 풀기는 사다리 하나다.
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .escape import (BodyRule, Candidate, candidate_hazard, choose_escape, end_pose, min_clearance,
                     points_after)


# ---------------------------------------------------------------------- 경로 기하 (map 좌표)
def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def path_length(path_xy) -> float:
    p = np.asarray(path_xy, dtype=float).reshape(-1, 2)
    if p.shape[0] < 2:
        return 0.0
    return float(np.sum(np.hypot(*np.diff(p, axis=0).T)))


def point_along(path_xy, distance: float) -> Tuple[float, float, float]:
    """경로 시작에서 distance [m] 떨어진 점과 그 자리 접선 방향 (x, y, yaw). 경로보다 길면 끝 점·마지막 구간 방향."""
    p = np.asarray(path_xy, dtype=float).reshape(-1, 2)
    if p.shape[0] == 0:
        raise ValueError('빈 경로')
    if p.shape[0] == 1:
        return float(p[0, 0]), float(p[0, 1]), 0.0
    seg = np.diff(p, axis=0)
    lengths = np.hypot(seg[:, 0], seg[:, 1])
    walked = 0.0
    last_yaw = 0.0
    for i, length in enumerate(lengths):
        if length < 1e-9:
            continue
        last_yaw = math.atan2(seg[i, 1], seg[i, 0])
        if walked + length >= distance:
            u = (distance - walked) / length
            return float(p[i, 0] + u * seg[i, 0]), float(p[i, 1] + u * seg[i, 1]), last_yaw
        walked += length
    return float(p[-1, 0]), float(p[-1, 1]), last_yaw


def to_body(pose: Tuple[float, float, float], target: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """map 자세 target을 로봇 pose(map) 몸체 좌표로."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = target[0] - x, target[1] - y
    return c * dx + s * dy, -s * dx + c * dy, wrap(target[2] - yaw)


# 목표 근처 [m]: MPPI GoalCritic·FootprintObstaclesCritic near_goal_distance와 같은 거리 (nav2_params.yaml MPPI)
NEAR_GOAL = 0.5


def unlock_target(path_xy, robot_pose, goal_yaw: Optional[float], lookahead: float = 0.3,
                  near_goal: float = NEAR_GOAL) -> Tuple[float, float, float]:
    """풀기 움직임이 다가갈 자세 (몸체 좌표 x, y, yaw).

    목표 근처(남은 경로 ≤ near_goal)이고 목표 방향을 알면 목표 자세 그대로 (integ1: 0.31 m 뒤 목표는 후진이 가장 가깝다).
    그 밖에는 경로 lookahead 앞 점과 그 자리 경로 방향 (MPPI PathAlign·PathAngle이 따르는 자세)."""
    p = np.asarray(path_xy, dtype=float).reshape(-1, 2)
    if p.shape[0] > 1:
        # 경로 중 로봇에서 가장 가까운 점부터 (Nav2 복구 중이면 몇 초 전 경로라 시작 점이 로봇 자리가 아닐 수 있다)
        k = int(np.argmin(np.hypot(p[:, 0] - robot_pose[0], p[:, 1] - robot_pose[1])))
        p = p[min(k, p.shape[0] - 2):]
    remaining = path_length(p)
    if remaining <= near_goal and goal_yaw is not None:
        target = (float(p[-1, 0]), float(p[-1, 1]), goal_yaw)
    else:
        target = point_along(p, lookahead)
    return to_body(robot_pose, target)


def pose_error(target_body: Tuple[float, float, float], radius: float) -> float:
    """자세 오차 [m] = 위치 거리 + radius × 방향 차. radius = 몸 외접 반지름: 방향 1 rad를 모서리가 가는 거리로 바꾼다."""
    x, y, yaw = target_body
    return math.hypot(x, y) + radius * abs(wrap(yaw))


def target_after(target_body, cand: Candidate) -> Tuple[float, float, float]:
    """후보를 끝까지 낸 뒤 몸체 좌표에서 본 target."""
    return to_body(end_pose(cand.linear_x, cand.angular_z, cand.duration), target_body)


@dataclass(frozen=True)
class UnlockChoice:
    candidate: Candidate
    error_now: float
    error_end: float
    clearance_end: float

    @property
    def gain(self) -> float:
        return self.error_now - self.error_end


def choose_unlock(points: np.ndarray, rule: BodyRule, candidates: Sequence[Candidate],
                  target_body: Tuple[float, float, float], measure: Optional[np.ndarray] = None,
                  clearance_floor: float = 0.10, min_gain: float = 0.02,
                  reverse_penalty: float = 0.01) -> Optional[UnlockChoice]:
    """안전 노드 규칙에 안 걸리고(원시 점) 몸 여유를 floor 아래로 줄이지 않는(매끈한 점, 이미 아래면 지금보다 안 줄이는)
    후보 중 target까지 자세 오차를 가장 많이 줄이는 것. min_gain [m]보다 덜 줄면 None."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    meas = pts if measure is None else np.asarray(measure, dtype=float).reshape(-1, 2)
    meas = meas[np.all(np.isfinite(meas), axis=1)]
    radius = math.hypot(rule.length / 2.0, rule.width / 2.0)
    now_clear = min_clearance(meas, rule.length, rule.width)
    floor = min(clearance_floor, now_clear)
    error_now = pose_error(target_body, radius)
    best, best_score = None, -math.inf
    for cand in candidates:
        if candidate_hazard(pts, cand, rule) is not None:
            continue
        end_clear = min_clearance(points_after(meas, cand.linear_x, cand.angular_z, cand.duration),
                                  rule.length, rule.width)
        if end_clear < floor - 1e-9:
            continue
        error_end = pose_error(target_after(target_body, cand), radius)
        gain = error_now - error_end
        if gain < min_gain - 1e-9:
            continue
        score = gain - (reverse_penalty if cand.reverse else 0.0)
        if score > best_score + 1e-9:
            best, best_score = UnlockChoice(cand, error_now, error_end, end_clear), score
    return best


def unlock_done(target_body, near_goal_target: bool, yaw_ok: float = 0.26, xy_ok: float = 0.20) -> bool:
    """풀기를 끝낼 자세: 경로 방향 15° 안 (5호 costmap에서 키운 몸이 LETHAL 없이 돌 수 있던 각), 목표 자세면 위치도 xy_ok 안."""
    x, y, yaw = target_body
    if abs(wrap(yaw)) > yaw_ok:
        return False
    return not near_goal_target or math.hypot(x, y) <= xy_ok


# ---------------------------------------------------------------------- 막힌 자리 표시
def barrier_points(path_xy, ahead: float = 0.6, half_width: float = 0.8,
                   spacing: float = 0.05) -> np.ndarray:
    """경로 시작(로봇)에서 ahead 앞 점을 지나 경로와 직각인 선분 위 점들 (N, 2), map 좌표.

    ahead 0.6 m: 몸 반길이 0.28 + 키운 여유 0.10 + 칸 두 개 - 로봇이 선 칸은 막지 않는다(NavFn 출발 칸이 LETHAL이면 계획 실패).
    half_width 0.8 m: 식당 넓은 통로 반폭(0.825)까지 - 그 통로를 이 로봇 몫에서 닫는다. spacing은 costmap 칸(0.05)."""
    x, y, yaw = point_along(path_xy, ahead)
    n = int(round(2 * half_width / spacing)) + 1
    offsets = np.linspace(-half_width, half_width, n)
    nx, ny = -math.sin(yaw), math.cos(yaw)
    return np.column_stack((x + offsets * nx, y + offsets * ny))


def route_crosses(path_xy, barrier_xy, radius: float = 0.10) -> bool:
    """경로(선분 사슬)가 표시 점 중 하나에 radius [m] 안으로 지나가는가.

    표시가 전역 costmap에 들어갔으면 NavFn 경로는 그 칸에서 몸 내접 반지름(0.27 m) 넘게 떨어진다. 그 안(0.10 m = 칸 두 개)을
    지나면 경로가 표시를 모르고 같은 자리로 가는 것이다 (12/3 stall1: 표시 뒤 30 s 동안 경로 0.6 m 앞 점이 (7.92, 1.04) 그대로)."""
    p = np.asarray(path_xy, dtype=float).reshape(-1, 2)
    b = np.asarray(barrier_xy, dtype=float).reshape(-1, 2)
    if p.shape[0] == 0 or b.shape[0] == 0:
        return False
    if p.shape[0] == 1:
        return bool(np.min(np.hypot(b[:, 0] - p[0, 0], b[:, 1] - p[0, 1])) <= radius + 1e-9)
    a, d = p[:-1], np.diff(p, axis=0)                                 # 선분 시작·방향 (S, 2)
    dd = np.maximum(np.sum(d * d, axis=1), 1e-12)
    rel = b[:, None, :] - a[None, :, :]                               # (M, S, 2)
    u = np.clip(np.sum(rel * d[None, :, :], axis=2) / dd[None, :], 0.0, 1.0)
    gap = rel - u[:, :, None] * d[None, :, :]
    return bool(np.min(np.hypot(gap[:, :, 0], gap[:, :, 1])) <= radius + 1e-9)


# ---------------------------------------------------------------------- 사다리
# 사다리 입력 wait 문자열이 이것으로 시작하면 손님 대기 (escape_node가 정지 이유 이름을 앞에 붙인다)
GUEST_WAIT_PREFIX = 'WAIT_GUEST'


@dataclass(frozen=True)
class LadderParams:
    unlock_s: float = 3.0             # 진행 없음 → 풀기 움직임 [s]
    clear_s: float = 8.0              # → costmap 지우기 [s]
    detour_s: float = 20.0            # → 막힌 자리 표시·돌아가기 [s]
    handoff_s: float = 45.0           # → Nav2 목표 취소(관제에 넘기기) [s]
    progress_distance: float = 0.10   # 남은 거리가 이만큼 줄어야 진행 [m]
    progress_move: float = 0.10       # 그리고 몸이 이만큼 움직여야 [m]
    progress_turn: float = 0.3        # Nav2 제자리 회전 진행 [rad]
    max_turn_credit: float = 2 * math.pi   # 거리 진행 없이 회전으로 칠 수 있는 합 [rad]
    route_jump: float = 0.5           # 경로가 이만큼 길어지면 새 길로 보고 기준을 다시 잡는다 [m]
    wait_hold_s: float = 1.0          # 대기 신호가 끊긴 뒤에도 이만큼 대기로 [s] (안전 상태 경계 깜빡임)
    wait_cap_s: float = 30.0          # 대기가 이보다 길면 다시 센다 [s] (손님 대기는 아래 guest_* 규칙)
    # 손님 대기 (운용 개념 12/3 행동 2·7·8): 서 있는 손님 앞에서는 비집거나 미는 움직임 없이 기다리고, guest_reroute_s 뒤
    # 막힌 자리 표시로 정해진 다른 길을 찾고, 다른 길이 없으면 계속 기다리다 guest_handoff_s에 관제로 넘긴다
    guest_reroute_s: float = 20.0     # 손님 대기 → 막힌 자리 표시·다른 길 [s]
    guest_handoff_s: float = 60.0     # 손님 대기 → 관제에 넘기기 [s]
    # 손님 대기가 끝난 뒤 min(이 값, 그 손님 대기 길이) 안에는 풀기 움직임을 내지 않는다 [s] (손님 쪽으로 밀지 않게).
    # 대기 길이로 줄이는 이유: 1 s 지나간 행인 때문에 풀기가 10 s 늦어지지 않게 (오래 막은 손님만 10 s)
    guest_no_unlock_s: float = 10.0
    # 손님 대기가 이만큼 끊겨야 끝난 것으로 본다 [s]. wait_hold_s(1 s)보다 길게: 서 있는 손님 트랙이 잠깐 끊겨도(가구 대조·
    # 가려짐) 20 s·60 s 시계를 처음부터 다시 세지 않게 (12/3 검토 5). 몸이 진행하면 이 값과 상관없이 처음부터
    guest_gap_s: float = 3.0
    settle_s: float = 2.0             # 풀기 뒤 MPPI에 돌려주는 시간 [s]
    max_unlocks: int = 3              # 한 번 서 있는 동안 풀기 횟수
    block_ahead: float = 0.6          # [m] (barrier_points)
    block_half_width: float = 0.8     # [m]
    block_release_move: float = 1.0   # 진행이 이어져 표시 자리에서 이만큼 멀어지면 거둔다 [m]
    block_hold_s: float = 60.0        # 표시 상한 [s]
    handoff_retry_s: float = 3.0      # 취소 뒤 이 안에 다시 온 목표는 amr_bt 재시도로 본다 [s]
    handoff_cancels: int = 3          # amr_bt nav_retries(2) + 1
    max_dt: float = 1.0               # 한 주기 시간 상한 [s] (실행이 밀려 생긴 큰 틈을 서 있는 시간으로 세지 않게)
    progress_hold_s: float = 1.5      # 작은 진행 한 번이 단계 시계를 멈추는 시간 [s]
    rate_window_s: float = 10.0       # 진행 속도를 보는 창 [s]
    rate_distance: float = 0.5        # 창 안에 남은 거리가 이만큼 줄어야 제대로 된 진행 [m]
    spot_radius: float = 1.0          # 그리고 시계를 처음 잡은 자리에서 몸이 이만큼 벗어나야 [m] (같은 자리 맴돌기는 진행 아님)
    # 표시 뒤 다른 길 확인 (_check_detour)
    detour_settle_s: float = 2.5      # 표시 뒤 이만큼 지나 받은 경로부터 본다 [s] (전역 갱신 1 Hz + 재계획 1 Hz ≈ 2.2 s)
    detour_cross_plans: int = 2       # 이만큼 잇달아 표시 선을 지나면 다른 길 없음 (전역 지우기 직후 한 번은 표시 없이 계획될 수 있다)
    detour_cross_radius: float = 0.10  # [m] (route_crosses)
    detour_no_plan_s: float = 4.0     # 표시 뒤 경로가 이만큼 안 오면 다른 길 없음 [s] (식당 BT 복구 중 재계획 틈 약 2.5 s + 여유)
    # 풀기 움직임 (Unlocker·unlock_target·unlock_done 값, escape.yaml ladder.*)
    unlock_clearance_floor: float = 0.10   # 몸 여유를 이 아래로 줄이는 후보는 안 고른다 [m] (e + s)
    unlock_min_gain: float = 0.02     # 자세 오차가 이만큼은 줄어야 고른다 [m]
    unlock_lookahead: float = 0.3     # 경로 이만큼 앞 자세로 [m]
    near_goal: float = NEAR_GOAL      # 남은 경로가 이 안이면 목표 자세로 [m] (MPPI near_goal_distance)
    unlock_yaw_ok: float = 0.26       # 경로 방향 이 안이면 풀기 끝 [rad] (15°)
    unlock_xy_ok: float = 0.20        # 목표 자세면 위치도 이 안 [m]

    def __post_init__(self):
        steps = (self.unlock_s, self.clear_s, self.detour_s, self.handoff_s)
        if not all(math.isfinite(v) and v > 0.0 for v in steps) or list(steps) != sorted(steps):
            raise ValueError(f'단계 시간은 양수이고 차례대로 커야 한다: {steps}')
        for name in ('progress_distance', 'progress_move', 'progress_turn', 'max_turn_credit', 'route_jump',
                     'wait_cap_s', 'guest_reroute_s', 'guest_handoff_s', 'block_release_move', 'block_hold_s', 'handoff_retry_s', 'max_dt',
                     'rate_window_s', 'rate_distance', 'spot_radius', 'detour_cross_radius', 'detour_no_plan_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name}는 양수여야 한다: {value}')
        if self.guest_reroute_s >= self.guest_handoff_s:
            raise ValueError(f'guest_reroute_s < guest_handoff_s: {self.guest_reroute_s}, {self.guest_handoff_s}')
        for name in ('wait_hold_s', 'settle_s', 'guest_no_unlock_s', 'guest_gap_s', 'block_ahead', 'block_half_width', 'progress_hold_s',
                     'detour_settle_s', 'unlock_clearance_floor', 'unlock_min_gain', 'unlock_lookahead', 'near_goal',
                     'unlock_yaw_ok', 'unlock_xy_ok'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0.0):
                raise ValueError(f'{name}는 0 이상이어야 한다: {value}')
        if self.max_unlocks < 0 or self.handoff_cancels < 1 or self.detour_cross_plans < 1:
            raise ValueError(f'max_unlocks ≥ 0, handoff_cancels ≥ 1, detour_cross_plans ≥ 1: {self.max_unlocks}, '
                             f'{self.handoff_cancels}, {self.detour_cross_plans}')


@dataclass(frozen=True)
class LadderInput:
    goal_id: Optional[str]                        # 수행 중인 Nav2 목표 (없으면 None)
    remaining: Optional[float] = None             # 남은 경로 길이 [m] (계획이 아직 없으면 None)
    position: Optional[Tuple[float, float]] = None   # 몸 위치 (odom 등 고정 좌표)
    yaw: Optional[float] = None                   # 같은 좌표 방향 [rad]
    wait: Optional[str] = None                    # 정상 대기 이유 (없으면 None)
    acting: bool = False                          # 사다리 풀기·탈출이 명령을 내는 중
    # 가장 최근 받은 경로 (map, 나이 상관없이)와 받은 시각. 막힌 자리 표시 선을 만들고, 표시 뒤 다른 길이 있는지 본다.
    # plan_t None = 경로 정보를 주지 않음(확인 건너뜀), -inf = 이 목표에서 아직 경로를 못 받음
    plan_xy: Optional[np.ndarray] = None
    plan_t: Optional[float] = None


# 동작 (escape_node가 한다)
ACT_UNLOCK, ACT_CLEAR, ACT_BLOCK, ACT_UNBLOCK, ACT_CANCEL = 'unlock', 'clear_costmaps', 'block', 'unblock', 'cancel_goal'
# 이벤트만 (escape/status 로그)
EV_STALL, EV_PROGRESS, EV_WAIT_CAP, EV_HANDOFF_DONE = 'stall', 'progress', 'wait_cap', 'handoff_done'
EV_DETOUR_OK, EV_DETOUR_NONE = 'detour_ok', 'detour_none'


@dataclass(frozen=True)
class LadderStep:
    actions: Tuple[str, ...] = ()
    events: Tuple[Tuple[str, str], ...] = ()
    stalled_s: float = 0.0
    waiting: bool = False


@dataclass
class _Episode:
    """목표 하나 동안의 진행 기준."""
    goal_id: str
    best: Optional[float] = None
    anchor: Optional[Tuple[float, float]] = None
    anchor_yaw: Optional[float] = None
    turn_credit: float = 0.0
    stalled: float = 0.0              # 단계 시계 (지우기·표시·넘기기): 제대로 된 진행에서만 0으로
    idle: float = 0.0                 # 마지막 작은 진행 뒤 시간 (풀기 움직임): 작은 진행마다 0으로
    last_small: float = -math.inf     # 마지막 작은 진행 시각
    spot: Optional[Tuple[float, float]] = None     # 단계 시계를 0으로 잡은 자리
    history: List[Tuple[float, float]] = field(default_factory=list)   # (시각, 남은 거리) rate_window_s 안
    unlocks: int = 0
    last_unlock_end: float = -math.inf
    cleared: bool = False
    blocked: bool = False
    handed_off: bool = False
    stall_reported: bool = False
    wait_since: Optional[float] = None
    wait_capped: bool = False
    detour_seen_t: float = -math.inf  # 표시 뒤 마지막으로 본 경로의 받은 시각
    detour_cross: int = 0             # 잇달아 표시 선을 지난 경로 수
    detour_ok: bool = False           # 표시를 피한 경로를 한 번 봤다
    guest_since: Optional[float] = None   # 손님 대기 시작 (끊기면 None)
    last_guest_t: float = -math.inf   # 마지막 손님 대기 시각
    guest_len: float = 0.0            # 가장 최근 손님 대기 길이 [s]
    guest_seen_since: Optional[float] = None  # 손님이 처음 보인 때 (진행으로 다시 세지 않음; 풀기 막기 길이용)
    guest_blocked: bool = False       # 이 손님 대기에서 표시를 냈다
    guest_no_detour: bool = False     # 손님 대기 표시 뒤 다른 길이 없었다 (계속 기다린다)


class ProgressLadder:
    """진행 감시 사다리 (ROS 비의존, 시각은 호출자가 준다)."""

    def __init__(self, params: LadderParams = LadderParams()):
        self.params = params
        self.episode: Optional[_Episode] = None
        self._last_t: Optional[float] = None
        self._wait_until = -math.inf
        # 막힌 자리 표시 (목표가 바뀌어도 거둘 때까지 남는다)
        self.block_t: Optional[float] = None
        self.block_guest = False          # 지금 표시가 손님 때문에 낸 것 (1 m 진행으로 거두지 않는다)
        self.block_at: Optional[Tuple[float, float]] = None
        self.block_points: Optional[np.ndarray] = None   # 표시 선 (map). 표시할 때 신선한 경로가 없으면 None
        # 넘기기 (목표 id가 바뀌어도 이어진다: amr_bt 재시도는 새 id로 온다)
        self.cancels = 0
        self.last_cancel_t = -math.inf
        # 넘긴 뒤 (정지 이유 BLOCKED): 넘기기부터 재시도 취소가 아닌 새 목표가 올 때까지
        self.handed_off = False

    @property
    def blocking(self) -> bool:
        return self.block_t is not None

    def recovery_stage(self) -> Optional[str]:
        """정지 이유 RECOVERING의 단계: 'block'(표시)·'clear'(지우기)·'unlock'(풀기)·'stall'(멈춤 unlock_s 넘음) 또는 None."""
        e = self.episode
        if e is None or e.handed_off:
            return None
        if e.blocked:
            return 'block'
        if e.cleared:
            return 'clear'
        if e.unlocks > 0:
            return 'unlock'
        if e.stall_reported or e.stalled >= self.params.unlock_s:
            return 'stall'
        return None

    def unlock_finished(self, now: float):
        """escape_node: 풀기 움직임이 끝났다 (성공·실패 상관없이). settle_s 동안 MPPI에 돌려준다."""
        if self.episode is not None:
            self.episode.last_unlock_end = now
            self._rebase_turn()

    def update(self, now: float, obs: LadderInput) -> LadderStep:
        p = self.params
        dt = 0.0 if self._last_t is None else min(max(now - self._last_t, 0.0), p.max_dt)
        self._last_t = now
        actions: List[str] = []
        events: List[Tuple[str, str]] = []

        if obs.goal_id is None:
            self._end_episode(now, actions, events, '목표 없음')
            return LadderStep(tuple(actions), tuple(events))
        e = self.episode
        if e is None or e.goal_id != obs.goal_id:
            self._end_episode(now, actions, events, '새 목표')
            e = self.episode = _Episode(obs.goal_id)
            if self.cancels and now - self.last_cancel_t <= p.handoff_retry_s and self.cancels < p.handoff_cancels:
                # amr_bt가 취소를 실패로 보고 같은 목표를 다시 보냈다 → 이어서 취소 (넘기기 끝까지)
                self.cancels += 1
                self.last_cancel_t = now
                e.handed_off = True
                actions.append(ACT_CANCEL)
                events.append((ACT_CANCEL, f'넘기기 재시도 목표도 취소 ({self.cancels}/{p.handoff_cancels})'))
                if self.cancels >= p.handoff_cancels:
                    events.append((EV_HANDOFF_DONE, 'amr_bt 재시도를 다 썼다 → 작업 실패 보고, 관제가 다시 맡긴다'))
                    self.cancels = 0
                return LadderStep(tuple(actions), tuple(events))
            if now - self.last_cancel_t > p.handoff_retry_s:
                self.cancels = 0
            self.handed_off = False           # 재시도가 아닌 새 목표: 넘긴 일은 관제가 다시 맡겼다

        if e.handed_off:
            return LadderStep(tuple(actions), tuple(events), e.stalled)

        self._check_progress(now, obs, e, actions, events)
        self._check_block_release(now, obs, actions, events)
        if self._check_detour(now, obs, e, actions, events):
            return LadderStep(tuple(actions), tuple(events), e.stalled)

        # 정상 대기: 시계를 멈춘다 (대기가 wait_cap_s 넘게 이어지면 다시 센다)
        if obs.wait is not None:
            self._wait_until = now + p.wait_hold_s
        waiting = now < self._wait_until
        guest = obs.wait is not None and obs.wait.startswith(GUEST_WAIT_PREFIX)
        if guest:
            e.last_guest_t = now
            if e.guest_since is None:
                e.guest_since = now
            if e.guest_seen_since is None:
                e.guest_seen_since = now
            e.guest_len = now - e.guest_seen_since
        elif e.guest_since is not None and now - e.last_guest_t > p.guest_gap_s:
            # 손님이 비켰다. 손님 때문에 낸 표시는 아직 돌아가는 길을 받지 않았으면 거둔다 (비킨 손님 대신 돌아가지 않게).
            # 돌아가기를 시작했으면 그대로 둔다: 몸을 돌리면 손님이 시야에서 빠져 '비킴'과 구별이 안 된다 (12/3 guest1)
            if e.guest_blocked and self.blocking and not e.detour_ok:
                e.blocked = False
                self._unblock(actions, events, '손님이 비킴')
            e.guest_since, e.guest_seen_since, e.guest_blocked, e.guest_no_detour = None, None, False, False
        if e.guest_since is not None and waiting:
            # 손님 대기: 단계 시계를 멈춘 채 손님 규칙만 (풀기·지우기 없음)
            held = now - e.guest_since
            if held >= p.guest_handoff_s:
                self._handoff(now, e, actions, events, f'손님 대기 {held:.0f} s')
                return LadderStep(tuple(actions), tuple(events), e.stalled, True)
            if (held >= p.guest_reroute_s and not e.guest_blocked and not e.guest_no_detour
                    and not self.blocking):
                e.guest_blocked = e.blocked = True
                e.detour_seen_t, e.detour_cross, e.detour_ok = now, 0, False
                self.block_t, self.block_at, self.block_guest = now, obs.position, True
                self.block_points = (barrier_points(obs.plan_xy, p.block_ahead, p.block_half_width)
                                     if obs.plan_xy is not None and len(obs.plan_xy) else None)
                actions.append(ACT_BLOCK)
                events.append((ACT_BLOCK, f'손님 대기 {held:.0f} s → 경로 앞 막힌 자리 표시, 정해진 다른 길로'))
            return LadderStep(tuple(actions), tuple(events), e.stalled, True)
        if waiting:
            if e.wait_since is None:
                e.wait_since = now
            if not e.wait_capped and now - e.wait_since >= p.wait_cap_s:
                e.wait_capped = True
                events.append((EV_WAIT_CAP, f'대기 {p.wait_cap_s:.0f} s 넘음 ({obs.wait or "대기 끝 직후"}) → 다시 센다'))
        else:
            e.wait_since, e.wait_capped = None, False
        frozen = waiting and not e.wait_capped
        # 작은 진행(0.10 m·회전 0.3 rad) 뒤 progress_hold_s 동안은 움직이는 중으로 본다: 단계 시계를 멈춘다(0으로 돌리지 않음)
        moving = now - e.last_small < p.progress_hold_s
        if not frozen:
            e.idle += dt
            if not moving:
                e.stalled += dt
        if frozen or obs.acting:
            return LadderStep(tuple(actions), tuple(events), e.stalled, waiting)

        t = e.stalled
        if e.idle >= p.unlock_s and not e.stall_reported:
            e.stall_reported = True
            events.append((EV_STALL, f'진행 없음 {e.idle:.1f} s, 단계 시계 {t:.1f} s (남은 거리 '
                                     f'{self._fmt(obs.remaining)}, 기준 {self._fmt(e.best)})'))
        if t >= p.handoff_s:
            self._handoff(now, e, actions, events, f'제대로 된 진행 없음 {t:.0f} s')
            return LadderStep(tuple(actions), tuple(events), t)
        if t >= p.detour_s and not e.blocked and not self.blocking:
            e.blocked = True
            e.detour_seen_t, e.detour_cross, e.detour_ok = now, 0, False
            self.block_t, self.block_at = now, obs.position
            # 표시 선은 이 목표의 가장 최근 경로 앞 (나이 상관없이: 서 있는 동안 경로 모양은 그대로다. 12/3 stall1은 표시 순간
            # Nav2 5 s 대기 복구 중이라 3 s 안 경로가 없었다). 경로를 한 번도 못 받았으면 선 없이 "경로 없음" 확인만 한다
            self.block_points = (barrier_points(obs.plan_xy, p.block_ahead, p.block_half_width)
                                 if obs.plan_xy is not None and len(obs.plan_xy) else None)
            actions.append(ACT_BLOCK)
            events.append((ACT_BLOCK, f'제대로 된 진행 없음 {t:.0f} s → 경로 앞 막힌 자리 표시, 돌아가는 길로'))
        if t >= p.clear_s and not e.cleared:
            e.cleared = True
            actions.append(ACT_CLEAR)
            events.append((ACT_CLEAR, f'제대로 된 진행 없음 {t:.0f} s → costmap 지우고 재계획'))
        if (e.idle >= p.unlock_s and e.unlocks < p.max_unlocks and now - e.last_unlock_end >= p.settle_s
                and now - e.last_guest_t >= min(p.guest_no_unlock_s, e.guest_len)):
            e.unlocks += 1
            e.last_unlock_end = now           # 끝나면 unlock_finished가 끝 시각으로 다시 적는다
            actions.append(ACT_UNLOCK)
            events.append((ACT_UNLOCK, f'진행 없음 {e.idle:.1f} s → 풀기 움직임 ({e.unlocks}/{p.max_unlocks})'))
        return LadderStep(tuple(actions), tuple(events), t)

    # ------------------------------------------------------------------ 내부
    @staticmethod
    def _fmt(v) -> str:
        return '-' if v is None else f'{v:.2f} m'

    def _rebase_turn(self):
        # 사다리·탈출이 낸 회전은 진행으로 세지 않게 다음 update에서 지금 방향을 기준으로 잡는다
        if self.episode is not None:
            self.episode.anchor_yaw = None

    def _check_progress(self, now, obs: LadderInput, e: _Episode, actions, events):
        p = self.params
        if obs.position is not None and e.anchor is None:
            e.anchor = obs.position
        if obs.yaw is not None and (e.anchor_yaw is None or obs.acting):
            e.anchor_yaw = obs.yaw
        progressed = None
        advanced = False
        if obs.remaining is not None:
            if e.best is None:
                e.best = obs.remaining
            elif obs.remaining > e.best + p.route_jump:
                e.best = obs.remaining          # 더 긴 길로 바뀌었다: 그 길을 달리면 다시 준다
            moved = (math.hypot(obs.position[0] - e.anchor[0], obs.position[1] - e.anchor[1])
                     if obs.position is not None and e.anchor is not None else 0.0)
            # 기준(best)은 마지막 진행 때 남은 거리. 서 있는 동안 다시 계획한 길이가 흔들려 줄어도(5호 14.4~15.8 m) 몸이
            # 안 움직였으면 진행이 아니다
            if obs.remaining <= e.best - p.progress_distance + 1e-9 and moved >= p.progress_move - 1e-9:
                progressed = f'남은 거리 {e.best:.2f} → {obs.remaining:.2f} m, {moved:.2f} m 움직임'
                e.turn_credit = 0.0
                e.best = obs.remaining
                advanced = True
        if progressed is None and obs.yaw is not None and e.anchor_yaw is not None and not obs.acting:
            turned = abs(wrap(obs.yaw - e.anchor_yaw))
            if turned >= p.progress_turn - 1e-9 and e.turn_credit + turned <= p.max_turn_credit + 1e-9:
                e.turn_credit += turned
                progressed = f'제자리 회전 {math.degrees(turned):.0f}° (회전 합 {math.degrees(e.turn_credit):.0f}°)'
        if progressed is not None:
            # 작은 진행: 풀기 움직임은 다시 셀 수 있게(MPPI가 조금 가다 다시 서면 그 자리에서 또 푼다), 단계 시계는 잠깐 멈춘다
            e.anchor, e.anchor_yaw = obs.position, obs.yaw
            e.last_small, e.idle, e.unlocks, e.stall_reported = now, 0.0, 0, False
            e.last_unlock_end = -math.inf
            # 손님 뒤를 따라 실제로 앞으로 가는 중이면 손님 대기 시계(20 s 표시·60 s 넘기기)를 처음부터 (12/3 검토 4).
            # 제자리 회전은 다시 세지 않는다: MPPI가 0.3 rad씩 흔들면 시계가 계속 밀려 몇 분 넘기지 못한다 (12/3 새 눈 검토 2-1)
            if advanced and e.guest_since is not None:
                e.guest_since = now
        self._check_rate(now, obs, e, events)

    def _check_rate(self, now, obs: LadderInput, e: _Episode, events):
        """제대로 된 진행: 최근 rate_window_s에 남은 거리가 rate_distance 넘게 줄고, 단계 시계를 잡은 자리에서 몸이
        spot_radius 넘게 벗어났다 → 단계 시계를 0으로 (지우기·표시를 다시 쓸 수 있게)."""
        p = self.params
        if e.spot is None:
            e.spot = obs.position
        if obs.remaining is None:
            return
        e.history.append((now, obs.remaining))
        while len(e.history) > 1 and e.history[1][0] <= now - p.rate_window_s + 1e-9:
            e.history.pop(0)
        if obs.position is None or e.spot is None:
            return
        gained = max(r for _, r in e.history) - obs.remaining
        away = math.hypot(obs.position[0] - e.spot[0], obs.position[1] - e.spot[1])
        if gained < p.rate_distance - 1e-9 or away < p.spot_radius - 1e-9:
            return
        if e.stalled >= p.unlock_s or e.cleared or e.blocked:
            events.append((EV_PROGRESS, f'진행 다시 (최근 {p.rate_window_s:.0f} s에 남은 거리 {gained:.2f} m 줆, '
                                        f'자리에서 {away:.2f} m) - 단계 시계 {e.stalled:.1f} s, 사다리 처음으로'))
        e.spot = obs.position
        e.stalled, e.cleared, e.blocked = 0.0, False, False

    def _check_block_release(self, now, obs: LadderInput, actions, events):
        if not self.blocking:
            return
        p = self.params
        # 손님 표시는 시간으로 거두지 않는다: 긴 돌아가기 도중 거두면 NavFn이 손님이 서 있는 원래 길로 되돌아가 표시→대기를
        # 끝없이 되풀이한다 (12/3 새 눈 검토 2-2). 손님이 비키거나 목표가 끝날 때 거둔다
        if now - self.block_t >= p.block_hold_s and not self.block_guest:
            self._unblock(actions, events, f'{p.block_hold_s:.0f} s 지남')
            return
        e = self.episode
        # 손님 때문에 낸 표시는 돌아가는 길 1 m 들어섰다고 거두지 않는다: 거두면 NavFn이 아직 서 있는 손님 쪽 원래 길로 되돌려
        # 돌아가기가 끝나지 않는다 (12/3 guest1 두 판). 손님이 비키면(그 자리 앞) 또는 block_hold_s에 거둔다
        if (e is not None and not e.blocked and not self.block_guest and obs.position is not None
                and self.block_at is not None
                and math.hypot(obs.position[0] - self.block_at[0],
                               obs.position[1] - self.block_at[1]) >= p.block_release_move):
            self._unblock(actions, events, f'진행해 표시 자리에서 {p.block_release_move:.1f} m 벗어남')

    def _check_detour(self, now, obs: LadderInput, e: _Episode, actions, events) -> bool:
        """표시 뒤 다른 길이 있는가. 없으면 표시를 거두고 바로 넘긴다 (True). 경로 정보가 없으면(plan_t None) 안 본다."""
        p = self.params
        if not (e.blocked and self.blocking) or e.handed_off or obs.plan_t is None:
            return False
        ready = self.block_t + p.detour_settle_s
        why = None
        if (obs.plan_t > e.detour_seen_t and obs.plan_t >= ready - 1e-9 and obs.plan_xy is not None
                and self.block_points is not None):     # 선이 없으면 경로를 판정하지 않는다 (경로 없음 확인만)
            e.detour_seen_t = obs.plan_t
            length = path_length(obs.plan_xy)
            if route_crosses(obs.plan_xy, self.block_points, p.detour_cross_radius):
                e.detour_cross += 1
                if e.detour_cross >= p.detour_cross_plans:
                    why = f'표시 뒤 새 경로 {e.detour_cross}개가 잇달아 표시 자리를 지남 ({length:.2f} m)'
            else:
                e.detour_cross = 0
                if not e.detour_ok:
                    e.detour_ok = True
                    events.append((EV_DETOUR_OK, f'표시를 피한 경로 {length:.2f} m - 돌아간다'))
        if why is None and now - max(obs.plan_t, self.block_t) >= p.detour_no_plan_s - 1e-9:
            why = f'표시 뒤 {now - max(obs.plan_t, self.block_t):.1f} s 동안 경로 없음 (재계획 실패)'
        if why is None:
            return False
        if e.guest_blocked:
            # 손님 때문에 낸 표시: 다른 길이 없으면 표시만 거두고 손님이 비키길 계속 기다린다 (넘기기는 guest_handoff_s)
            events.append((EV_DETOUR_NONE, f'다른 길 없음: {why} → 표시 거두고 손님 대기 계속'))
            e.guest_no_detour, e.blocked = True, False
            self._unblock(actions, events, '손님 대기 다른 길 없음')
            return False
        events.append((EV_DETOUR_NONE, f'다른 길 없음: {why} → 표시 거두고 바로 넘긴다'))
        self._unblock(actions, events, '다른 길 없음')
        self._handoff(now, e, actions, events, f'표시 뒤 다른 길 없음 (단계 시계 {e.stalled:.0f} s)')
        return True

    def _handoff(self, now, e: _Episode, actions, events, why: str):
        e.handed_off = True
        self.handed_off = True
        self.cancels, self.last_cancel_t = 1, now
        actions.append(ACT_CANCEL)
        events.append((ACT_CANCEL, f'{why} → Nav2 목표 취소, 관제에 넘긴다 (1/{self.params.handoff_cancels})'))
        if self.blocking:
            self._unblock(actions, events, '넘기기')

    def _unblock(self, actions, events, why: str):
        self.block_t = self.block_at = self.block_points = None
        self.block_guest = False
        actions.append(ACT_UNBLOCK)
        events.append((ACT_UNBLOCK, f'막힌 자리 표시 거둠 ({why})'))

    def _end_episode(self, now, actions, events, why: str):
        if self.episode is not None and self.blocking:
            self._unblock(actions, events, why)
        self.episode = None
        self._wait_until = -math.inf


# ---------------------------------------------------------------------- 풀기 움직임 (한 번)
# 풀기 기준: 경로·목표 자세로(MPPI가 스스로 섬) / 몸 여유 늘리기(안전 노드 진행 경로 정지 중, escape.choose_escape 그대로)
MODE_PATH, MODE_CLEARANCE = 'path', 'clearance'


@dataclass
class Unlocker:
    """풀기 움직임 한 번: 후보 시간마다 다시 고르고, attempt_s 또는 끝 자세·더 나아질 후보 없음에서 끝.

    mode MODE_PATH: choose_unlock (경로 방향·목표 자세에 가까워지는 것). MODE_CLEARANCE: choose_escape (몸–장애물 여유가
    느는 것, 안전 노드가 진행 경로를 막고 있을 때 - 탈출 노드와 같은 판정)."""
    rule: BodyRule
    candidates: Tuple[Candidate, ...]
    attempt_s: float = 4.0
    clearance_floor: float = 0.10
    min_gain: float = 0.02
    reverse_penalty: float = 0.01
    yaw_ok: float = 0.26
    xy_ok: float = 0.20
    start_t: Optional[float] = None
    choice: Optional[Candidate] = None
    step_t: float = 0.0
    moves: List[str] = field(default_factory=list)
    mode: str = MODE_PATH

    @property
    def active(self) -> bool:
        return self.start_t is not None

    def start(self, now: float, mode: str = MODE_PATH):
        if mode not in (MODE_PATH, MODE_CLEARANCE):
            raise ValueError(f'풀기 기준은 {MODE_PATH}·{MODE_CLEARANCE}: {mode!r}')
        self.start_t, self.choice, self.moves, self.mode = now, None, [], mode

    def step(self, now: float, points: Optional[np.ndarray], measure: Optional[np.ndarray],
             target_body: Optional[Tuple[float, float, float]], near_goal_target: bool = False
             ) -> Tuple[Optional[Tuple[float, float]], Optional[str]]:
        """(명령, 끝났으면 결과 설명). 명령 None이면 이번 주기는 아무것도 내지 않는다(끝)."""
        if not self.active:
            return None, None
        path_mode = self.mode == MODE_PATH
        if points is None or (path_mode and target_body is None):
            return self._finish('스캔·경로·자세 없음')
        if path_mode and unlock_done(target_body, near_goal_target, self.yaw_ok, self.xy_ok):
            return self._finish(f'경로 방향 맞춤 ({"·".join(self.moves) or "움직임 없음"})')
        if now - self.start_t >= self.attempt_s - 1e-9:
            return self._finish(f'{self.attempt_s:.1f} s 상한 ({"·".join(self.moves) or "움직임 없음"})')
        expired = self.choice is None or now - self.step_t >= self.choice.duration - 1e-9
        unsafe = False
        if not expired:
            remaining = self.choice.duration - (now - self.step_t)
            unsafe = candidate_hazard(points, self.choice, self.rule, remaining) is not None
        if expired or unsafe:
            if path_mode:
                pick = choose_unlock(points, self.rule, self.candidates, target_body, measure,
                                     self.clearance_floor, self.min_gain, self.reverse_penalty)
            else:
                pick = choose_escape(points, self.rule, self.candidates, reverse_penalty=self.reverse_penalty,
                                     measure=measure)
            if pick is None:
                return self._finish(f'더 나아지는 후보 없음 ({"·".join(self.moves) or "움직임 없음"})')
            self.choice, self.step_t = pick.candidate, now
            self.moves.append(pick.candidate.name)
        return (self.choice.linear_x, self.choice.angular_z), None

    def stop(self, why: str):
        """밖에서 멈춘다 (E-Stop·목표 끝). 끝났으면 (None, None)."""
        if not self.active:
            return None, None
        return self._finish(f'중단: {why}')

    def _finish(self, why: str):
        self.start_t, self.choice = None, None
        return (0.0, 0.0), why
