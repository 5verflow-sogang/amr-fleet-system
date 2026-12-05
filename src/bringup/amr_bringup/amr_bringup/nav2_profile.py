"""Nav2 식당 프로필(footprint·로컬 플래너 MPPI·로컬 창·속도 평활기·다른 로봇 레이어)과 혼잡도 costmap 필터 오버레이.

nav2.launch.py nav2_profile·congestion_filter 인자가 고른다.

nav2_params.yaml 전체를 복사하지 않고 바뀌는 키만 돌려준다 - nav2.launch.py가 controller_server의
FollowPath override와 같은 방식으로, 로봇별 임시 yaml에 이 값만 더 써서 RewrittenYaml 뒤에
추가 parameters 소스로 얹는다 (ROS2 Node parameters는 여러 소스를 나중 것이 이기는 순서로 합친다).
기본(warehouse·none)은 아무 것도 덮어쓰지 않아 지금 물류센터 동작(FollowPath = DWA)과 완전히 같다. ROS 없이 돈다.

식당(restaurant)은 로컬 플래너가 Nav2 MPPI(nav2_mppi_controller)다 (12/2 팀 결정, docs/algorithms/driving-budget.md 4절).
MPPI가 내다보는 거리 H = vx_max × time_steps × model_dt에서 로컬 창·장애물 거리·prune_distance를 계산하고,
이 관계는 test_nav2_profile.py가 불변 조건으로 고정한다 - 속도나 time_steps를 바꾸면 창도 따라 바뀐다.
몸·위치 오차 e·안전선 s·반응 t·가속 a·최고 속도는 아래 "식당 기준 원본" 한 곳에 두고, 로컬 footprint(몸 ⊕ e+s)·로컬/전역 팽창·
MPPI 몸 모양 충돌 검사·목표 방향 제자리 회전(rotation shim)·평활기 가속을 거기서 계산한다 (driving-budget.md 4-1절).
"""

import math

PROFILES = ('warehouse', 'restaurant')

# 프로필 → FollowPath 이름으로 등록할 nav2_params.yaml controller_server 블록 (bt_navigator 기본 트리가 FollowPath를 부른다)
CONTROLLER_BLOCK = {'warehouse': 'DWA', 'restaurant': 'MPPI'}

# ===== 식당 기준 원본 (driving-budget.md 3·4절) =====
# 식당의 거리·속도 값(costmap footprint·팽창, MPPI 충돌 여유, 목표 회전, 평활기 가속)은 모두 아래 상수에서 계산한다.
# 층마다 다른 "가까움" 기준(12/2 소크 2호: DWA가 의자 1~2 cm까지 들어간 뒤 안전 노드·복구가 못 나오게 막음)을 없애려고
# 한 곳에 둔다. 다른 세션(안전 노드 앞 띠, 목표 자리 검사)도 같은 값을 쓴다.

# 서빙 로봇(Pudu BellaBot 크기, #299) 바닥 0.565 x 0.537 m -> 중심 기준 반길이(x)·반폭(y).
RESTAURANT_HALF_LENGTH = 0.565 / 2
RESTAURANT_HALF_WIDTH = 0.537 / 2
# 몸 외접 반지름 [m] (중심에서 모서리까지, 약 0.39). 회전할 때 몸이 쓸고 가는 원
RESTAURANT_CIRCUMSCRIBED_RADIUS = math.hypot(RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH)
# 위치 오차 e [m]: amcl p95 3~5 cm (driving-budget.md 2-1절, 빔 건너뛰기 뒤)
RESTAURANT_LOCALIZATION_ERROR = 0.05
# 안전선 s [m]: 안전 노드가 원시 LiDAR로 지키는 몸–장애물 최소 거리 (side_margin)
RESTAURANT_SAFETY_MARGIN = 0.05
# MPPI가 몸 모양으로 지키는 여유 e + s [m]: 추정 위치로 계획해도 실제 몸이 안전선 밖에 남게
RESTAURANT_BODY_CLEARANCE = RESTAURANT_LOCALIZATION_ERROR + RESTAURANT_SAFETY_MARGIN
# 반응 + 지연 t [s]: 명령→실제 속도 지연 0.1 s(실측) + 제어 주기·costmap 갱신 여유 (안전 앞 띠 d(v)와 같은 값)
RESTAURANT_REACTION_TIME = 0.3
# 가속·감속 한계 a [m/s²], 회전 가속 [rad/s²] = 로봇 스펙. 평활기 max_accel·max_decel이 이 값이다
RESTAURANT_ACCEL = 1.0
RESTAURANT_ANGULAR_ACCEL = 3.2
# 식당 순항 속도 [m/s]. 물류센터 DWA max_v(0.5)는 Nav KPI 기준 속도라 그대로 두고 식당만 올린다.
# 사람이 가까우면 안전 노드가 따로 묶는다(amr_safety config/safety.yaml warning_speed_limit)
RESTAURANT_MAX_V = 0.8
# MPPI 선속도 샘플 잡음 vx_std [m/s]. 0.2(yaml)면 순항이 0.58 m/s에서 멈춘다 (12/5 시연 3 GCP 판 gt: 달릴 때 중앙 0.50·0.7 넘은 적 없음,
# 벤치 mppi_cycle_bench 넓은 길 vx p50 0.58 - vx_max 1.0으로 올려도 0.59). 원인은 MPPI 제어 비용 항 gamma/σ²(0.015/0.04)이
# 빠른 샘플을 깎는 힘이 PathFollowCritic이 앞으로 당기는 힘과 0.58에서 맞서는 것 (σ 0.1이면 0.14로 더 느려짐).
# 0.3이면 곧은 길(넓은 길·1.0 m 통로·손님 곁 1.5 m 통로) 모두 0.80, 몸–장애물 최소 간격·모퉁이 경로 오차 p95(0.085 m)는 0.2와 같다.
# PathFollow 가중치를 올려도 0.8에 닿지만 모퉁이를 깎는다(8이면 경로 오차 p95 0.18 m > 길 따라가기 예산 RESTAURANT_LANE_TRACKING).
# 사람 곁 속도는 이 값이 아니라 안전 노드(0.4 m 원 0.3 m/s·TTC·옆 0.3 m 근접 0.6 m/s)와 사람 층이 묶는다
RESTAURANT_VX_STD = 0.3
# 식당 전역 costmap 팽창 반경 [m] (#392). 공통값 0.55는 식당 넓은 통로(테이블 열 사이 의자~의자 1.65 m)에서 가운데 ±0.27 m가
# 전부 비용 0이라 planner가 그 띠의 아무 끝으로 경로를 붙였다(11/30 1-2 켬: 의자 몇 cm 옆에서 105 s 정지). 0.85면 통로
# 반폭(0.825)까지 비용이 남아 가운데가 가장 싸다. 층 순서: 전역 팽창 0.85 > MPPI 몸 여유 e+s 0.10 > 안전선 s 0.05
RESTAURANT_GLOBAL_INFLATION_RADIUS = 0.85
# 식당 전역 costmap의 다른 로봇 (FleetPeerLayer, 12/5): "비켜 줄 로봇인가, 머무를 로봇인가"를 상태로 본다.
# CHARGING·ERROR·ESTOP은 곧바로 벽, IDLE은 IDLE_STILL_S 넘게 제자리면 벽, 작업 중(BUSY: 움직임·WAIT_ROBOT·WAIT_GUEST·
# 싣기·내리기)은 아래 비용으로 그린다 (MIN_STILL_S 대비 전까지). 지나가는 로봇을 벽으로 그리면 NavFn이 먼 길로 바꿨다가 그 로봇이 빠지면 되돌아와, 매장에서
# 싣고 떠나는 로봇이 제자리 U턴을 두 번 했다 (GCP 이야기 판: 8.3 → 14.3 → 9.8 m, stall_4 5.4 → 11.1 → 6.2 → 13.5 → 4.8 m).
# 시간 문턱만으로는 고칠 수 없었다: 2 s는 양보하며 기어가는 로봇이, 8 s는 마주 서서 기다리는 로봇이 관제 대치 해소(10 s)·양보
# (8 s)보다 먼저 벽이 되어 뒤집혔다 (맥 pick1 36.6 s 14.3 m → 39.8 s 8.9 m → 49.9 s 14.7 m). 어떤 시간이든 기다림이 그보다
# 길면 다시 뒤집힌다.
RESTAURANT_GLOBAL_PEER_STAY_BY_MODE = True
# 위 상태 기준은 스위치로만 켠다 (launch fleet_peer_mode): wall = 다른 로봇을 모두 곧바로 벽(기본, 12/5 앞과 같음), state = 위 규칙.
# 기본이 wall인 까닭 (12/5 맥 장면, 움직이는 로봇 모두 BUSY): state는 경로 뒤집힘을 없앴지만 작업 중인 두 대가 마주치면 서로를
# 비용 200으로만 봐 18~31 s 함께 서 있다가 관제 대치 해소·30 s 대비로 풀렸다 (pick1 30.6·pick2 17.8·aisle1 28.8 s).
# 같은 SHA에서 켬/끔 ×3(장면·30분 운용)으로 작업당 정지 시간을 재고 정한다
FLEET_PEER_MODES = ('state', 'wall')
# BUSY인데 이만큼 [s] 제자리(아래 반경 안)면 벽 (대비): 관제 대치 해소 한 번(still_s 10 + 비키기 약 4 + 서 있기 8 ≈ 22 s)이 끝난 뒤,
# 직원 호출(60 s)보다 충분히 먼저 — 대치 해소로도 안 풀린 로봇은 머무를 로봇으로 보고 돌아갈 길을 찾는다. 60 s면 싣는 중·WAIT_GUEST
# 로봇 뒤에서 직원 호출과 겹쳐 한 작업에 호출이 하나 더 붙을 수 있었다 (12/5 총괄 검토)
RESTAURANT_GLOBAL_PEER_MIN_STILL_S = 30.0
# IDLE 로봇은 이만큼 [s] 제자리면 벽: 관제 배달 뒤 복귀(idle_return_s 10 s)보다 길게. 배달을 끝내고 테이블 앞에서 잠깐 IDLE인
# 로봇을 곧바로 벽으로 그리면 10 s 뒤 복귀(BUSY)로 비용 200이 되어 지나가는 로봇 경로가 벽→먼 길→원래 길로 뒤집힌다
RESTAURANT_GLOBAL_PEER_IDLE_STILL_S = 15.0
# 제자리 반경 [m]: 대치 양보 거리(zone_client yield_distance_m 0.6)보다 크게. 0.10이면 양보로 0.6 m 물릴 때마다 제자리 시각이
# 새로 잡혀 대비 문턱이 영영 안 왔다 (한 대 폭 통로에서 BUSY 둘이 번갈아 비키는 고리). 1 m를 30 s 넘게 못 벗어나면 막힌 것으로 본다
RESTAURANT_GLOBAL_PEER_STILL_RADIUS_M = 1.0
# 벽이 아닌 로봇 칸 비용 (254 아래). 빼 버리면(0) 좁은 틈에서 마주 오는 로봇을 전역이 못 봐 더 나빴다 (맥 장면 pick1: 경로/직선
# 2.46, 추가 회전 3번). NavFn 칸 비용 = 50 + 0.8 × 비용이라 200이면 보통 칸의 4.2배: 몸(약 0.77 m)을 지나는 값 ≈ 2.4 m 더 가기.
# 2.4 m 안쪽으로 돌 수 있으면 돌고, 그보다 먼 길로는 뒤집지 않는다
RESTAURANT_GLOBAL_PEER_MOVING_COST = 200
# 안전 노드 진행 경로 판정 값 (amr_safety safety.yaml·safety_restaurant.yaml과 같은 값, test_nav2_profile이 맞는지 본다).
# 앞 띠 d(v) = |v|·t + v²/(2a) + s의 최소 [m], 내다보는 시간 t + |v|/(2a)의 최소 [s](제자리 회전),
# 진행 경로로 멈춰 있을 때 띠에 더하는 여유 [m](LiDAR 잡음 σ 0.03 m). MPPI SafetyBandCritic이 같은 규칙으로 미리 피한다
RESTAURANT_BAND_MINIMUM = 0.05
RESTAURANT_PATH_HORIZON_MIN = 0.5
RESTAURANT_BAND_HYSTERESIS = 0.03
# --- 진행 감시 사다리와 Nav2 기본 복구 (amr_safety progress_ladder, escape.yaml ladder) ---
# 식당은 "목표가 남았는데 진행이 없음"을 탈출 노드 안 사다리 하나가 푼다: 3 s 풀기 움직임 → 8 s 전역 costmap 지우기
# → 45 s Nav2 목표 취소(관제에 넘김). 막힌 자리 표시·돌아가기·2 s 탈출 밀기는 12/3 뺐다 (손님 앞은 기다림).
# Nav2 progress checker는 BT 복구(지역 지우기 + 1 s 대기)만 부른다 - 움직임은 내지 않는다. 사다리 넘기기(45 s) + amr_bt 재시도
# 취소(최대 3 s × 2 = 6 s)보다 뒤로 미룬다 - 사다리가 안 돌 때의 마지막 받침. 관제 갇힘(stall_s 60 s)보다는 먼저.
# 이 시계는 정상 대기(손님 앞 등)도 세어 55 s마다 BT가 지역 costmap을 한 번 지울 수 있다 (사람 층은 다음 트랙으로 바로 다시 그린다)
RESTAURANT_PROGRESS_TIME_ALLOWANCE = 55.0
# 식당 NavigateToPose BT (amr_bringup share/behavior_trees). 바깥 복구는 지역 costmap 지우기 + 1 s 대기뿐: 회전·후진·5 s 대기는
# 사다리 풀기와 겹쳐 뺐다 (파일 머리말). 그래서 progress checker 55 s가 사다리 중에 와도 움직임 명령이 끼어들지 않는다
RESTAURANT_BT_XML = 'restaurant_navigate_to_pose.xml'


def _rect_footprint(half_length: float, half_width: float) -> list:
    return [[half_length, half_width], [half_length, -half_width], [-half_length, -half_width],
            [-half_length, half_width]]


def grown_footprint(half_length: float, half_width: float, clearance: float) -> list:
    """몸 사각형을 모든 방향으로 clearance만큼 키운 모양(사각형 ⊕ 원)을 꼭짓점 12개 다각형으로.

    Nav2 footprint_padding은 꼭짓점 좌표를 x·y로 각각 밀어 모서리가 대각선으로 clearance·√2만큼 나간다(외접 0.39 → 0.53).
    목표 자리 검사는 회전 반경 외접 + e + s = 0.49를 쓰므로, 모서리는 원호(0°·45°·90°)로 둥글게 해 외접을 정확히 0.49로 맞춘다.
    호를 현으로 잇는 안쪽 오차 clearance·(1 − cos 22.5°) = 0.8 cm는 costmap 칸(5 cm)보다 작다.
    """
    points = []
    # 시계 방향: 앞왼쪽(+x,+y) 모서리 호 90°→0°, 앞오른쪽 0°→-90°, 뒤오른쪽 -90°→-180°, 뒤왼쪽 180°→90°
    for sx, sy, start_deg in ((1, 1, 90), (1, -1, 0), (-1, -1, -90), (-1, 1, 180)):
        cx, cy = sx * half_length, sy * half_width
        for k in range(3):
            angle = math.radians(start_deg - 45 * k)
            points.append((cx + clearance * math.cos(angle), cy + clearance * math.sin(angle)))
    return [[round(x, 4) + 0.0, round(y, 4) + 0.0] for x, y in points]


def _footprint_str(points: list) -> str:
    return '[' + ', '.join(f'[{x}, {y}]' for x, y in points) + ']'


# 전역 costmap은 몸 사각형 그대로 (nav2_params.yaml footprint_padding 0.01 유지 - #402 전역 출발 탈출이 내접 + padding을 쓴다)
_RESTAURANT_FOOTPRINT = _footprint_str(_rect_footprint(RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH))
# 로컬 costmap(= MPPI 충돌 검사·회전 shim·복구 행동이 보는 모양)은 몸 ⊕ (e + s). 여유가 모양에 들어 있어 padding은 0
_RESTAURANT_LOCAL_FOOTPRINT = _footprint_str(
    grown_footprint(RESTAURANT_HALF_LENGTH, RESTAURANT_HALF_WIDTH, RESTAURANT_BODY_CLEARANCE))
# 로컬 팽창 반경 = 키운 몸의 외접(0.49) + 한 칸, 0.05 단위로 올림 -> 0.55.
# ObstaclesCritic은 중심 칸 비용이 "외접 거리의 팽창 비용" 이상일 때만 몸 모양 전체를 검사한다(Humble 1.1.20
# obstacles_critic.cpp findCircumscribedCost). 팽창 반경이 외접보다 짧으면 외접~팽창 끝 사이 칸이 비용 0이라 모서리 검사를
# 건너뛴다 - 그래서 외접보다 한 칸 넉넉해야 한다
_INFLATION_STEP = 0.05


def restaurant_local_inflation_radius(resolution: float) -> float:
    """로컬 팽창 반경 [m] = 키운 몸 외접(외접 + e + s) + costmap 한 칸, _INFLATION_STEP 단위로 올림."""
    return round(_ceil_to(
        RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE + resolution, _INFLATION_STEP), 4)


# --- 목표 방향 맞추기 (nav2_rotation_shim_controller, Humble 1.1.20에 rotate_to_goal_heading 있음) ---
# 12/2 측정: 정지 시간 90 %가 매장 픽업 자리에서 마지막 방향 맞추기 중 MPPI가 조금씩 전진해 안전 띠에 막힌 것.
# MPPI는 vx_min 0이라 제자리 회전 대신 앞으로 조금 가며 돈다. shim은 xy 허용(goal_checker 0.25 m) 안에 들면 선속도 0으로
# 목표 방향까지 돈다(나머지는 MPPI 그대로). 그래서 MPPI GoalAngleCritic도 그 안에서만 켠다(위치 먼저, 방향은 나중).
# 회전 속도 w: 도착 판정(yaw 허용 안) 뒤에도 반응 t 동안 돌고, 평활기가 회전 가속으로 세우며 더 돈다.
#   더 돈 각 = w·t + w²/(2·회전 가속). 허용 끝(+tol)에서 판정돼도 반대편 끝(−tol) 안에 멈추려면 더 돈 각 ≤ 2·tol
#   -> w = 그 2차식의 근 (t 0.3, 3.2 rad/s², tol 0.25 → 1.07 rad/s, 180°에 약 3 s)
# 출발 회전(새 경로가 로봇 방향과 크게 다를 때)은 경로 0.5 m 앞이 옆보다 뒤(> 90°)일 때만: MPPI는 뒤로 못 가(vx_min 0)
# 앞으로 가며 크게 돌아 경로에서 멀어진다. 90° 이하는 MPPI가 곡선으로 돈다(모퉁이마다 서서 돌지 않게)
_SHIM_ANGULAR_DIST_THRESHOLD = math.pi / 2
# 회전 시작 뒤 MPPI로 넘기는 각 (shim 기본 45°)
_SHIM_ANGULAR_DISENGAGE_THRESHOLD = math.pi / 4


def goal_rotation_speed(yaw_goal_tolerance: float) -> float:
    """제자리 회전 속도 [rad/s]: w·t + w²/(2α) = 2·yaw 허용의 양의 근 (멈춘 방향이 yaw 허용 안에 남는 최고 속도)."""
    a = 1.0 / (2.0 * RESTAURANT_ANGULAR_ACCEL)
    b = RESTAURANT_REACTION_TIME
    c = -2.0 * yaw_goal_tolerance
    return round((-b + math.sqrt(b * b - 4 * a * c)) / (2 * a), 3)

# --- MPPI 창 불변 조건 (driving-budget.md 4절) ---
# 로컬 창 반폭 ≥ H + 키운 몸 외접(외접 + e + s, 로컬 footprint) + 한 갱신 동안 가는 거리(vx_max / local_costmap update_frequency
# = 0.16 m). 내다본 끝 자세의 몸 모양 전체가 창 안에 있어야 ObstaclesCritic이 그 칸을 본다.
# 반폭은 1 m 단위로 올린다 - local_costmap width·height는 정수 [m] 파라미터다
_WINDOW_HALF_STEP = 1
# 장애물 지우기(raytrace) 거리 = 표시(obstacle) 거리 + 이만큼. 표시 끝의 장애물이 지나간 자리도 지운다
_CLEARING_EXTRA = 0.5
# prune_distance(MPPI가 잘라 쓰는 전역 경로 길이)는 H 이상, 0.5 m 단위로 올린다
_PRUNE_STEP = 0.5


def _ceil_to(value: float, step: float) -> float:
    # 부동소수 오차로 2.5000000001이 3.0이 되지 않게 아주 작은 값을 빼고 올린다
    return math.ceil(value / step - 1e-9) * step


def mppi_horizon(vx_max: float, time_steps: int, model_dt: float) -> float:
    """MPPI가 내다보는 거리 H [m] = vx_max × time_steps × model_dt (최고 속도로 예측 시간 동안 가는 거리)."""
    return vx_max * time_steps * model_dt


def restaurant_mppi_window(nav2_params: dict) -> dict:
    """원본(최고 속도·MPPI time_steps·model_dt·키운 몸 외접·local costmap 갱신 주기)에서 계산한 창 값.

    {'horizon', 'update_travel', 'min_half_width', 'half_width', 'width', 'obstacle_max_range',
     'raytrace_max_range', 'prune_distance'}. 값은 손으로 박지 않고 여기서만 계산한다.
    """
    mppi = nav2_params['controller_server']['ros__parameters']['MPPI']
    local = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    horizon = mppi_horizon(RESTAURANT_MAX_V, mppi['time_steps'], mppi['model_dt'])
    update_travel = RESTAURANT_MAX_V / local['update_frequency']
    min_half_width = horizon + RESTAURANT_CIRCUMSCRIBED_RADIUS + RESTAURANT_BODY_CLEARANCE + update_travel
    half_width = int(_ceil_to(min_half_width, _WINDOW_HALF_STEP))
    return {
        'horizon': horizon,
        'update_travel': update_travel,
        'min_half_width': min_half_width,
        'half_width': half_width,
        'width': 2 * half_width,
        'obstacle_max_range': float(half_width),
        'raytrace_max_range': float(half_width) + _CLEARING_EXTRA,
        'prune_distance': _ceil_to(horizon, _PRUNE_STEP),
    }


def _restaurant_costmap(obstacle_scan: dict, footprint: str = _RESTAURANT_FOOTPRINT) -> dict:
    return {
        'footprint': footprint,
        # 바닥에서 0.38 m 높이의 LiDAR 관측을 식당에서만 장애물로 반영한다.
        'obstacle_layer': {'scan': {'max_obstacle_height': 2.0, **obstacle_scan}},
        # 다른 서빙 로봇은 LiDAR에 지름 8 cm 원통(봉) 하나로만 보인다 - 12/2 실측: 0.6~1.5 m 거리에서 빔 중앙값 7개
        # (몸 전체가 보이면 약 85개). 그래서 식당도 /fleet/robot_states 위치로 몸 전체를 그린다. 크기는 서빙 로봇 몸
        'fleet_peer_layer': {
            'enabled': True,
            'peer_half_length': RESTAURANT_HALF_LENGTH,
            'peer_half_width': RESTAURANT_HALF_WIDTH,
        },
    }


# --- 안전 노드 규칙을 MPPI가 미리 보기 (amr_nav2_plugins SafetyBandCritic, 설계 원칙 3) ---
# 12/2 측정: 안전 노드 정지 대부분이 MPPI가 앞 띠·옆 s 규칙을 몰라 막힐 명령을 계속 고른 "조용한 정지"였다.
# 막히는 스텝마다 비용 100: MPPI temperature 0.3에서 비용 차 100은 가중치 e^-333이라 막히지 않는 샘플이 하나라도 있으면
# 막히는 샘플은 평균에서 빠진다. 모두 막히면(점이 이미 띠 안) 막힌 스텝 수로 줄을 세운다. 최대 3 × 100 = 300은
# ObstaclesCritic collision_cost 10000보다 작아 실제 충돌 궤적이 늘 더 나쁘다. 다른 critic(가중치 2~14 × 거리·각)보다는 크다
_SAFETY_BAND_COST_WEIGHT = 100.0
# 판정할 스텝 간격 (model_dt 0.05 × 3 = 0.15 s). 계산량은 스텝 수에 비례한다: 좁은 통로(aisle_5) 장면 batch 2000에서
# 1스텝 약 6 ms, 0.15 s 간격 3스텝 약 10 ms, 0.1 s 간격 4스텝 11~17 ms (docker -O2, test_safety_band CriticCycleCostInNarrowAisle).
# 0.15 s 간격 3스텝(0·0.15·0.3 s)으로
# t까지 보면서 ObstaclesCritic 몸 모양 검사(~14 ms)와 합쳐 20 Hz 주기(50 ms) 안에 둔다. 사이 스텝은 MPPI 제어가 평활(Savitzky-Golay)이라
# 앞뒤 스텝과 명령이 비슷하고, 0 s 스텝(실제로 나가는 명령)은 늘 본다
_SAFETY_BAND_STEP_STRIDE = 3


# --- 몸 모양 충돌 검사 계산량 (amr_nav2_plugins FootprintObstaclesCritic) ---
# 12/3 integ1(몸 ⊕ 0.10 12각형 검사 켬)에서 제어 주기 놓침이 12/2의 20배(875 → 17,488번)였다. Gazebo 없는 벤치
# (amr_nav2_plugins mppi_cycle_bench, tools/dev/mppi_cycle_bench.py)로 좁은 통로 한 주기 CPU를 나누면 몸 모양 검사가 절반이다:
# Humble ObstaclesCritic은 자세마다 footprint vector를 세 번 복사하고 돌린 점을 push_back으로 새로 만든다(11만 자세 × 할당 7~8번).
# 같은 비용(비트 단위, test_footprint_obstacles_critic)을 할당 없이 내는 critic으로 바꾼다 - 몸 ⊕ e+s 여유·가중치·파라미터 이름은 그대로
RESTAURANT_OBSTACLES_CRITIC = 'FootprintObstaclesCritic'


def safety_band_critic(model_dt: float) -> dict:
    """SafetyBandCritic 파라미터: 안전 노드와 같은 띠·옆 여유·몸 크기를 기준 원본에서, 앞 t(반응+지연)까지 스텝 수."""
    # 지금(0)부터 반응 t 뒤까지 간격 _SAFETY_BAND_STEP_STRIDE 스텝마다: 0.3 s / 0.15 s + 1 = 3개 (0, 0.15, 0.3 s)
    steps = int(math.floor(RESTAURANT_REACTION_TIME / (_SAFETY_BAND_STEP_STRIDE * model_dt) + 1e-9)) + 1
    return {
        'enabled': True,
        'cost_power': 1,
        'cost_weight': _SAFETY_BAND_COST_WEIGHT,
        'reaction_time': RESTAURANT_REACTION_TIME,
        'decel': RESTAURANT_ACCEL,
        'angular_accel': RESTAURANT_ANGULAR_ACCEL,
        'stop_margin': RESTAURANT_SAFETY_MARGIN,
        'band_minimum': RESTAURANT_BAND_MINIMUM,
        # 안전 노드는 멈춰 있을 때만 더하지만 critic은 늘 더한다: 안 더하면 MPPI가 띠 끝까지 다가가고, 한 번 세워지면
        # 넓어진 띠 안에 남아 막힌 명령을 계속 고른다
        'extra_margin': RESTAURANT_BAND_HYSTERESIS,
        'side_margin': RESTAURANT_SAFETY_MARGIN,
        'horizon_min': RESTAURANT_PATH_HORIZON_MIN,
        'half_length': RESTAURANT_HALF_LENGTH,
        'half_width': RESTAURANT_HALF_WIDTH,
        'check_steps': steps,
        'step_stride': _SAFETY_BAND_STEP_STRIDE,
    }


# --- 사람 층 (amr_nav2_plugins PeopleLayer, 식당 로컬 costmap만) ---
# 손님은 LiDAR(0.38 m)에 다리 몇 점으로만 보여 MPPI가 손님 옆 0.65 m 틈으로 비집고 들어가 끼었다(12/3 guest1_block40,
# 손님 간격 0.086 m). 추적 노드 perception/obstacles를 몸 + 개인 공간으로 칠해 그 틈을 닫는다 (주행설계 종합해법 3절).
# 사람 몸 반경 [m] = 추적 노드 사람 최소 반경(amr_tracking tracking.yaml min_radius_values·dynamic_min_radius 0.25)
RESTAURANT_PERSON_RADIUS = 0.25
# 몸 밖 LETHAL 폭 [m] = 추적 위치 오차 몫 0.10 (12/3 개정: 벽은 이것까지, 개인 공간은 아래 경사 비용).
# 손님 실제 간격 = 이 값 + MPPI 키운 몸 여유(e + s 0.10) - 위치 오차 e 0.05 ≥ 0.15 m → K3(≥ 0.10)을 벽만으로 지킨다.
# 0.35(개인 공간까지 벽)였을 때: 앉은 손님 자리 11곳 중 9곳이 1.15 m 통로 옆이라 1.15 - 0.6 = 0.55 m < 키운 몸 폭 0.737 m,
# 손님이 앉아 있는 40~120 s 동안 통로가 닫혔다(정답 지도 계산). 0.10이면 0.80 - 0.737 = 0.06 m 남는다(좁음 - 측정에서 확인).
# 안전 노드 정지 띠보다 바깥이다: 0.3 m/s 띠 0.185 m < 벽 0.10 + 키운 몸 0.10 (다리 점은 몸 표면보다 약 0.1 m 안쪽)
RESTAURANT_PERSONAL_SPACE = 0.10
# 그 바깥 비용 경사 폭 [m] (252 → 1 선형) = 개인 공간. 넓으면 MPPI가 멀리 비키고 좁으면 천천히 붙어 지나간다.
# 몸 표면에서 0.6 m까지 = 안전 노드 경고 원(움직이는 트랙 1.0 m, 0.6 m/s 상한) 안쪽
RESTAURANT_PERSON_RAMP = 0.5
# 움직이는 사람을 속도 방향으로 늘려 LETHAL로 그릴 시간 [s] = 반응 + 지연 t (0.3 s): 로봇이 사람의 다음 관측에 반응하기 전까지
# 사람이 갈 자리만 벽이다. 그보다 먼 앞날은 안전 노드 TTC 정지(ttc_critical 1.0 s, 로봇 움직임까지 본 상대 속도)가 지킨다.
# 1.0 s(= TTC)였을 때 1시간 운용(bv3_3600, 12/4) 컨트롤러 실패(MPPI 모든 궤적 충돌 → follow_path abort) 91번 중 약 2/3가
# 사람 층이었고, 걷는 손님 34번 중 26번은 손님 지금 몸까지 0.26 m 넘게 남았는데 1 s 뒤 꼬리가 키운 몸에 닿아서였다(13번은
# 로봇 뒤·옆에서 오는 손님). 꼬리 0.3 s면 0번. costmap은 시간 축이 없어 꼬리 전체를 "지금 벽"으로 본다 - 길수록 로봇이 지금
# 서 있는 자리까지 막혀 서서 기다리는 대신 실패한다. 늘릴 최소 속력 = 안전 노드 moving_min_speed 0.15 m/s
RESTAURANT_PERSON_PREDICT_TIME = RESTAURANT_REACTION_TIME
RESTAURANT_PERSON_MOVING_MIN_SPEED = 0.15
# 다른 로봇 자리(/fleet/robot_states, FleetPeerLayer와 같은 외삽)에서 이 거리 안 트랙은 로봇 (서빙 로봇은 LiDAR에 가운데 봉 하나)
RESTAURANT_PERSON_PEER_EXCLUSION = 0.4
# 이보다 큰 트랙은 사람이 아니다 (테이블·벽 덩어리) [m] = amr_perception_core body.PERSON_TRACK_MAX_RADIUS.
# 식당 녹화 17회 손님 트랙 반경 최대 0.302, 0.40~0.45 사이 0.03 % (12/3 인지 상수 정리)
RESTAURANT_PERSON_MAX_RADIUS = 0.40
# 유령·오래된 트랙: 처음 보인 뒤 0.5 s(추적 10 Hz 5번, 확정 3번 뒤) 지나야 그리고, 추적이 1.0 s(안전 노드 tracks_timeout) 끊기면 지운다
RESTAURANT_PERSON_MIN_AGE = 0.5
RESTAURANT_PERSON_TRACK_TIMEOUT = 1.0
# 한 번 그린 사람은 가구 대조(0.15 m)·반경 거르기에 걸려도 1.5 s 더 그린다 - 앉은 손님 중심이 가구에서 0.20~0.25 m라
# 다리 점이 흔들리면 사람↔가구가 바뀌어 MPPI 길이 흔들린다 (12/3 설계 U4)
RESTAURANT_PERSON_HOLD_TIME = 1.5
RESTAURANT_PEOPLE_LAYER = 'people_layer'


def restaurant_people_layer(base_plugins: list) -> dict:
    """costmap 하나에 덮어쓸 plugins(팽창 층 바로 앞에 사람 층) + people_layer 블록.

    팽창 층 앞: 팽창 층이 core 둘레 비용을 다른 장애물과 같은 규칙으로 얹는다.
    """
    plugins = [p for p in base_plugins if p != RESTAURANT_PEOPLE_LAYER]
    at = plugins.index('inflation_layer') if 'inflation_layer' in plugins else len(plugins)
    plugins.insert(at, RESTAURANT_PEOPLE_LAYER)
    return {
        'plugins': plugins,
        RESTAURANT_PEOPLE_LAYER: {
            'plugin': 'amr_nav2_plugins::PeopleLayer',
            'enabled': True,
            'body_radius': RESTAURANT_PERSON_RADIUS,
            'personal_space': RESTAURANT_PERSONAL_SPACE,
            'ramp_width': RESTAURANT_PERSON_RAMP,
            'predict_time': RESTAURANT_PERSON_PREDICT_TIME,
            'moving_min_speed': RESTAURANT_PERSON_MOVING_MIN_SPEED,
            'peer_exclusion': RESTAURANT_PERSON_PEER_EXCLUSION,
            'max_radius': RESTAURANT_PERSON_MAX_RADIUS,
            'min_age': RESTAURANT_PERSON_MIN_AGE,
            'track_timeout': RESTAURANT_PERSON_TRACK_TIMEOUT,
            'hold_time': RESTAURANT_PERSON_HOLD_TIME,
        },
    }


def profile_overrides(nav2_params: dict, profile: str, fleet_peer_mode: str = 'wall') -> dict:
    """{'global_costmap', 'local_costmap', 'MPPI', 'progress_checker', 'velocity_smoother'}에 덮어쓸 키만.

    warehouse면 빈 dict. 식당 값 중 창·장애물 거리·prune_distance는 restaurant_mppi_window()가 원본에서 계산한다.
    """
    if profile not in PROFILES:
        raise ValueError(f'nav2_profile은 {", ".join(PROFILES)} 중 하나: {profile!r}')
    if fleet_peer_mode not in FLEET_PEER_MODES:
        raise ValueError(f'fleet_peer_mode는 {", ".join(FLEET_PEER_MODES)} 중 하나: {fleet_peer_mode!r}')
    if profile == 'warehouse':
        return {}
    window = restaurant_mppi_window(nav2_params)
    controller = nav2_params['controller_server']['ros__parameters']
    mppi = controller['MPPI']
    base_local = nav2_params['local_costmap']['local_costmap']['ros__parameters']
    local = _restaurant_costmap({
        'obstacle_max_range': window['obstacle_max_range'],
        'raytrace_max_range': window['raytrace_max_range'],
    }, footprint=_RESTAURANT_LOCAL_FOOTPRINT)
    local['width'] = window['width']
    local['height'] = window['width']
    # 여유 e + s는 키운 모양에 이미 들어 있다 (padding을 더하면 모서리만 대각선으로 더 나간다)
    local['footprint_padding'] = 0.0
    local['resolution'] = RESTAURANT_LOCAL_RESOLUTION
    local['inflation_layer'] = {'inflation_radius': restaurant_local_inflation_radius(RESTAURANT_LOCAL_RESOLUTION)}
    global_costmap = _restaurant_costmap({})
    global_costmap['inflation_layer'] = {'inflation_radius': RESTAURANT_GLOBAL_INFLATION_RADIUS}
    if fleet_peer_mode == 'state':
        global_costmap['fleet_peer_layer']['stay_by_mode'] = RESTAURANT_GLOBAL_PEER_STAY_BY_MODE
        global_costmap['fleet_peer_layer']['min_still_s'] = RESTAURANT_GLOBAL_PEER_MIN_STILL_S
        global_costmap['fleet_peer_layer']['idle_still_s'] = RESTAURANT_GLOBAL_PEER_IDLE_STILL_S
        global_costmap['fleet_peer_layer']['still_radius'] = RESTAURANT_GLOBAL_PEER_STILL_RADIUS_M
        global_costmap['fleet_peer_layer']['moving_cost'] = RESTAURANT_GLOBAL_PEER_MOVING_COST
    # 길 지도 (식당 길 지도 블록): 전역만. 로컬은 MPPI가 그 경로를 따른다
    global_costmap['plugins'] = restaurant_global_plugins(
        nav2_params['global_costmap']['global_costmap']['ros__parameters']['plugins'])
    global_costmap[RESTAURANT_LANE_LAYER] = {
        'plugin': 'amr_nav2_plugins::LaneCostLayer', 'enabled': True, 'mask_yaml': RESTAURANT_LANE_MASK}
    # 사람 층 (식당 사람 층 블록): 로컬만, 팽창 층 바로 앞. 전역에는 그리지 않는다 (12/3 설계 U5: 잠깐 선 손님에도 멀리 돌고
    # 1 Hz 재계획마다 길이 흔들리며 가짜 사람이 전역 경로까지 흔든다. 서서 막은 손님은 로컬이 막고 로봇은 기다린다)
    local.update(restaurant_people_layer(base_local['plugins']))
    # critic 팽창 값은 실제로 뜨는 local_costmap 값(원본 yaml + 이 프로필 오버레이를 합친 것)에서 읽는다.
    # 원본만 읽으면 프로필이 inflation_layer를 바꿀 때 critic이 옛 값으로 비용을 거리로 되돌린다
    local_inflation = _deep_update(base_local['inflation_layer'], local.get('inflation_layer', {}))
    goal_checker = controller['general_goal_checker']
    return {
        # 전역 costmap은 지도 전체라 창·거리는 그대로 둔다
        'global_costmap': global_costmap,
        'local_costmap': local,
        'MPPI': {
            # FollowPath = 회전 shim, 그 안의 primary가 MPPI. MPPI 파라미터는 같은 FollowPath.* 이름 아래에서 읽힌다
            # (shim이 primary를 자기 이름으로 configure한다 - nav2_rotation_shim_controller.cpp configure)
            'plugin': 'nav2_rotation_shim_controller::RotationShimController',
            'primary_controller': mppi['plugin'],
            'rotate_to_goal_heading': True,
            'rotate_to_heading_angular_vel': goal_rotation_speed(goal_checker['yaw_goal_tolerance']),
            'max_angular_accel': RESTAURANT_ANGULAR_ACCEL,
            'angular_dist_threshold': _SHIM_ANGULAR_DIST_THRESHOLD,
            'angular_disengage_threshold': _SHIM_ANGULAR_DISENGAGE_THRESHOLD,
            # 경로 앞 점을 xy 허용 거리에서 본다(기본 0.5 m). shim은 그만큼 앞 점이 없으면 MPPI에 넘기는데, 0.5면
            # xy 허용(0.25) ~ 0.5 m 사이에서 방향을 잡아 주는 것이 없다: 목표를 등진 로봇에 MPPI(vx_min 0)는 거의 0만 낸다
            # (12/3 기준선 aisle2 amr_02, 목표 0.31 m 앞 60 s). 같은 거리로 두면 그 사이도 90° 넘게 틀어지면 서서 돈다
            'forward_sampling_distance': goal_checker['xy_goal_tolerance'],
            # MPPI가 목표 방향을 보기 시작하는 거리 = shim이 넘겨받는 거리(goal_checker xy 허용). 더 멀면(Nav2 기본 0.5 m)
            # 위치에 닿기 전 제자리에서 목표 방향부터 맞추고, 들어온 방향과 반대인 자리는 목표가 등 뒤에 남아 뒤로 못 가는
            # MPPI(vx_min 0)가 0만 낸다 (12/3 integ1: amr_01이 wait_1 31 cm 앞에서 약 400 s(벽시계) 섬, 후진 복구로 풀림)
            'GoalAngleCritic': {'threshold_to_consider': goal_checker['xy_goal_tolerance']},
            # 경로 방향으로 몸을 돌리는 critic도 xy 허용까지 켠다 (Nav2 기본 0.5 m에서 꺼짐). 0.5 ~ 0.25 m 사이에는 방향을 잡아 주는
            # 것이 없어(PathAngle 꺼짐·shim은 90° 넘을 때만·GoalAngle은 0.25 안) 옆으로 와서 꺾어 들어가는 마지막 구간에서 MPPI가
            # vx를 0까지 줄이고 섰다 (12/4 소크 근처 멈춤 30번, 매장 카운터 23: jemalloc_charge amr_03 stall_4 — 서쪽으로 오다 0.37 m 남기고
            # 경로가 북쪽 90°로 꺾이자 몸 175°·경로 90°(85° 차) 그대로 vx 0.02·wz +0.05, 사다리 풀기가 돌려서야 도착)
            'PathAngleCritic': {'threshold_to_consider': goal_checker['xy_goal_tolerance']},
            # 회전 가속을 실제 각속도(odom)에서 잰다 - 안전 노드가 세웠다 풀어도 0에서 다시 가속 (평활기 CLOSED_LOOP와 같은 이유)
            'closed_loop': True,
            'vx_max': RESTAURANT_MAX_V,
            'vx_std': RESTAURANT_VX_STD,
            'prune_distance': window['prune_distance'],
            # Nav2 기본 critic 구성. 물류센터(DWA)는 그대로. SafetyBandCritic은 넣지 않는다(#404와 같게): 효과 측정이 없고
            # 제어 주기 CPU를 쓴다 (점수판 12/3 14시). 켜 볼 때는 safety_band_critic()을 그대로 쓴다
            # PreferForward는 뺀다: vx_min 0이라 뒤로 가는 궤적이 없어 비용이 늘 0인데 2000 궤적마다 계산만 쓴다 (설계 U6)
            'critics': _with_footprint_obstacles(
                [c for c in mppi['critics'] if c != 'PreferForwardCritic']),
            # yaml ObstaclesCritic 블록(Nav2 기본 가중치) + 식당 값을 같은 파라미터 이름 그대로 새 critic 이름 아래로
            RESTAURANT_OBSTACLES_CRITIC: _deep_update(mppi['ObstaclesCritic'], {
                # 몸을 원(내접 0.27)으로 보면 모서리 약 12 cm를 모른다. 키운 몸 모양(로컬 footprint)으로 검사한다
                'consider_footprint': True,
                # e + s. 단, Humble 1.1.20은 consider_footprint면 이 값이 효과가 없다: 몸 모양 비용을 거리로 되돌릴 때
                # 내접 반지름을 빼지 않아(distanceToObstacle) 거리가 늘 내접 이상으로 나온다. 실제 여유는 키운 footprint가 지킨다.
                # 같은 원본 값으로 두어 Nav2를 올렸을 때(거리 계산이 고쳐지면) 같은 기준이 되게 한다
                'collision_margin_distance': RESTAURANT_BODY_CLEARANCE,
                # Humble ObstaclesCritic은 costmap 비용을 거리로 되돌릴 때 팽창 값을 직접 받는다 - local_costmap과 같아야 한다
                'inflation_radius': local_inflation['inflation_radius'],
                'cost_scaling_factor': local_inflation['cost_scaling_factor'],
            }),
        },
        # 진행 실패는 진행 감시 사다리 뒤 (RESTAURANT_PROGRESS_TIME_ALLOWANCE). 반경 0.5 m는 원본 그대로
        'progress_checker': {'movement_time_allowance': RESTAURANT_PROGRESS_TIME_ALLOWANCE},
        # 평활기 속도 한계 = MPPI 한계 (평활기가 MPPI보다 빠듯하면 MPPI가 낸 궤적과 실제 움직임이 어긋난다), 가속 = 원본 a·회전 가속
        'velocity_smoother': {
            'max_velocity': [RESTAURANT_MAX_V, 0.0, float(mppi['wz_max'])],
            'min_velocity': [float(mppi['vx_min']), 0.0, -float(mppi['wz_max'])],
            'max_accel': [RESTAURANT_ACCEL, 0.0, RESTAURANT_ANGULAR_ACCEL],
            'max_decel': [-RESTAURANT_ACCEL, 0.0, -RESTAURANT_ANGULAR_ACCEL],
        },
    }


def _with_footprint_obstacles(critics: list) -> list:
    return [RESTAURANT_OBSTACLES_CRITIC if c == 'ObstaclesCritic' else c for c in critics]


def uses_velocity_smoother(profile: str) -> bool:
    """controller_server와 cmd_vel 사슬 사이에 nav2_velocity_smoother를 넣는가 (식당만, MPPI 출력 가속 제한)."""
    if profile not in PROFILES:
        raise ValueError(f'nav2_profile은 {", ".join(PROFILES)} 중 하나: {profile!r}')
    return profile == 'restaurant'


def _deep_update(base: dict, over: dict) -> dict:
    merged = dict(base)
    for key, value in over.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_update(merged[key], value)
        else:
            merged[key] = value
    return merged


# ===== 식당 길 지도 (전역 길 비용 층 LaneCostLayer, 12/3 설계 v2 "검사한 길로 다닌다") =====
# 통로 폭 기준과 길 비용 층 설정을 이 블록 하나에 모은다. 폭은 위 식당 기준 원본에서 계산한다 (손 숫자 금지).
# 로컬 costmap 한 칸 [m] (식당만, 기본 0.05). 점이 든 칸을 통째로 칠하므로 통로 양쪽이 최대 한 칸씩 좁게 보인다:
# 0.05 칸이면 1.0 m 통로가 0.85~0.9 m로 보여 키운 몸 0.737 m 양옆 6 cm만 남고 5° 비틀림에 MPPI가 길을 못 찾았다
# (12/3 장면 stall1, 지도·LiDAR 단면은 1.000·0.975 m로 맞았다 - narrow-aisle 조사). 0.025면 깎이는 몫이 절반
RESTAURANT_LOCAL_RESOLUTION = 0.025
# 길 파일·마스크 생성·오프라인 검사: amr_bringup lane_map (lanes/restaurant_lanes.yaml → lanes/restaurant_lane_mask.*)
# MPPI가 지키는 몸 폭 [m] = 몸 폭 + 양옆 e + s (로컬 footprint 키운 몸의 폭, 0.737)
RESTAURANT_MPPI_BODY_WIDTH = 2 * RESTAURANT_HALF_WIDTH + 2 * RESTAURANT_BODY_CLEARANCE
# 통로를 따라갈 때 몸 방향 오차 [rad] 5°: 긴 변(0.565 m)이 옆으로 L·sin 5° = 0.049 m 더 쓴다
RESTAURANT_LANE_YAW_ERROR = math.radians(5.0)
# 경로 따라가기 옆 오차 [m] (MPPI 경로 추종 ±0.05 → 폭에 양쪽 0.10)
RESTAURANT_LANE_TRACKING = 0.05
# 전역 costmap 한 칸 [m] (nav2_params.yaml global_costmap resolution, test_lane_map이 같은지 본다): 통로 벽이 칸으로 잘리는 몫
RESTAURANT_LANE_CELL = 0.05
# 한 대가 지나갈 폭 [m] ≈ 0.94 = MPPI 몸 0.737 + 비틀림 0.049 + 따라가기 ±0.05 + 칸 0.05. 이보다 좁으면 "못 감"(길에서 뺀다)
RESTAURANT_SINGLE_LANE_WIDTH = (
    RESTAURANT_MPPI_BODY_WIDTH + 2 * RESTAURANT_HALF_LENGTH * math.sin(RESTAURANT_LANE_YAW_ERROR)
    + 2 * RESTAURANT_LANE_TRACKING + RESTAURANT_LANE_CELL)
# 두 대가 엇갈릴 폭 [m] ≈ 1.47 = 2 × MPPI 몸. 이보다 좁으면 "한 대 폭"(구역 허가가 순서를 정한다)
RESTAURANT_TWO_LANE_WIDTH = 2 * RESTAURANT_MPPI_BODY_WIDTH
# 전역 costmap 길 비용 층: planner_server 안 플러그인이라 새 프로세스가 없다 (KeepoutFilter는 마스크 서버 + 필터 정보
# 서버 2개가 더 떠 DDS 참가자 한계를 넘는다). 마스크 경로는 package:// 로 주고 플러그인이 share 폴더에서 푼다
RESTAURANT_LANE_LAYER = 'lane_cost_layer'
RESTAURANT_LANE_MASK = 'package://amr_bringup/lanes/restaurant_lane_mask.yaml'


def restaurant_global_plugins(base_plugins: list) -> list:
    """식당 전역 costmap plugins: 기본 목록 + 길 비용 층(맨 뒤 - 팽창까지 끝난 비용과 max로 합친다)."""
    return [p for p in base_plugins if p != RESTAURANT_LANE_LAYER] + [RESTAURANT_LANE_LAYER]


CONGESTION_FILTERS = ('none', 'keepout', 'speed')

# 민지 혼잡도 노드(#296)가 내는 필터 정보 토픽 - 절대 이름이라 로봇 네임스페이스와 무관하게 같은
# 값을 그대로 쓴다(#296 PR 리뷰 답). 마스크 자체(/fleet/congestion_mask)는 info 메시지의
# filter_mask_topic 필드로 알려주므로 여기서 따로 설정할 게 없다.
_KEEPOUT_INFO_TOPIC = '/fleet/congestion_keepout_info'
_SPEED_INFO_TOPIC = '/fleet/congestion_speed_info'
# nav2_params.yaml global_costmap plugins와 같아야 한다 (필터를 붙이면 목록 전체를 다시 준다)
_BASE_GLOBAL_PLUGINS = ['static_layer', 'obstacle_layer', 'fleet_peer_layer', 'inflation_layer']


def congestion_filter_overrides(filter_choice: str, speed_limit_topic: str = '', base_plugins: list = None,
                                keepout_info_topic: str = '') -> dict:
    """global_costmap에 덧붙일 costmap_filters 플러그인(plugins 리스트 전체 + 플러그인 블록).

    plugins는 리스트라 항목만 더하는 병합이 안 되므로(YAML 오버레이는 키 단위) 전체 목록을
    새로 준다 - 그래도 바뀌는 건 이 키 하나뿐이다. none이면 빈 dict(물류센터 그대로).

    speed_limit_topic: SpeedFilter가 속도 제한을 낼 절대 토픽. 비우면 SpeedFilter 기본값
    ("speed_limit", costmap 자신의 노드 네임스페이스 기준 - 즉 <ns>/global_costmap/speed_limit)을
    쓰는데, controller_server가 구독하는 기본 토픽은 <ns>/speed_limit라 서로 안 만난다(실측
    확인 - SpeedFilter 쪽 publisher count 0). nav2.launch.py가 로봇 네임스페이스로 절대 경로를
    만들어 넘겨준다.

    keepout_info_topic: KeepoutFilter가 읽을 필터 정보 토픽. 비우면 공용(/fleet/congestion_keepout_info).
    혼잡도 노드에 robots를 주면 /<로봇>/congestion_keepout_info가 그 로봇이 있는 구역·목적지 구역을 푼 마스크를 알려 준다.
    """
    if filter_choice not in CONGESTION_FILTERS:
        raise ValueError(f'congestion_filter는 {", ".join(CONGESTION_FILTERS)} 중 하나: {filter_choice!r}')
    if filter_choice == 'none':
        return {}
    # 필터 앞 목록: 프로필이 plugins를 바꾸면(식당 길 비용 층) 그 목록, 아니면 기본 목록
    base = list(base_plugins) if base_plugins else list(_BASE_GLOBAL_PLUGINS)
    if filter_choice == 'keepout':
        return {
            'plugins': base + ['keepout_filter'],
            'keepout_filter': {
                'plugin': 'nav2_costmap_2d::KeepoutFilter',
                'enabled': True,
                'filter_info_topic': keepout_info_topic or _KEEPOUT_INFO_TOPIC,
            },
        }
    speed_filter = {
        'plugin': 'nav2_costmap_2d::SpeedFilter',
        'enabled': True,
        'filter_info_topic': _SPEED_INFO_TOPIC,
    }
    if speed_limit_topic:
        speed_filter['speed_limit_topic'] = speed_limit_topic
    return {'plugins': base + ['speed_filter'], 'speed_filter': speed_filter}


def planner_profile_overrides(nav2_params: dict, profile: str, planner: str = 'navfn') -> dict:
    """planner_server에 덮어쓸 키 (GridBased 블록). warehouse면 빈 dict.

    식당은 nav2_params.yaml planner_server.EscapePlanner 블록(출발 탈출, navigation.md 3-8)을 GridBased 자리에 얹는다.
    11/30 4시간 운용에서 추정 위치가 테이블·벤치 팽창 안에 들어간 로봇이 NavFn 경로를 끝까지 못 받았다(13,657번).
    planner:=astar면 우리 A*(AStar 블록의 plugin)를 inner로 감싼다 - nav2.launch.py가 AStar 블록을 GridBased.*로 이미 얹는다.
    """
    if profile not in PROFILES:
        raise ValueError(f'nav2_profile은 {", ".join(PROFILES)} 중 하나: {profile!r}')
    if profile == 'warehouse':
        return {}
    blocks = nav2_params['planner_server']['ros__parameters']
    escape = dict(blocks['EscapePlanner'])
    if planner == 'astar':
        escape['inner_plugin'] = blocks['AStar']['plugin']
    return {'GridBased': escape}


def build_overrides(
    nav2_params: dict, profile: str, filter_choice: str, odom_topic: str, speed_limit_topic: str = '',
    planner: str = 'navfn',
    keepout_info_topic: str = '',
    fleet_peer_mode: str = 'wall',
) -> dict:
    """로봇 하나의 controller_server(FollowPath)·global_costmap·local_costmap(·velocity_smoother)에 덧붙일 오버레이 전체.

    nav2.launch.py가 {ns: 이 dict}로 감싸 임시 yaml에 써서, 로봇별 RewrittenYaml 뒤에 추가
    parameters 소스로 얹는다. FollowPath에는 프로필의 컨트롤러 블록(CONTROLLER_BLOCK: 물류센터 DWA, 식당 MPPI)을
    등록한다. 기본(warehouse, none)은 지금 controller_server override와 똑같고 global_costmap·local_costmap 쪽은
    빈 dict(변경 없음), velocity_smoother 키는 없다.
    식당은 planner_server(출발 탈출 EscapePlanner, PR #402)도 덮어쓴다. planner: 그 안쪽 플래너(navfn/astar).
    """
    params = nav2_params['controller_server']['ros__parameters']
    profile_over = profile_overrides(nav2_params, profile, fleet_peer_mode)
    block = CONTROLLER_BLOCK[profile]
    controller_config = _deep_update(params[block], profile_over.get(block, {}))

    global_over = dict(profile_over.get('global_costmap', {}))
    # 필터는 프로필 plugins 목록(식당: 길 비용 층 포함) 뒤에 붙인다 - 덮어쓰면 프로필 층이 빠진다
    global_over.update(congestion_filter_overrides(
        filter_choice, speed_limit_topic, global_over.get('plugins'), keepout_info_topic))
    local_over = dict(profile_over.get('local_costmap', {}))

    controller_over = {
        'controller_plugins': ['FollowPath'],
        'FollowPath': controller_config,
        'odom_topic': odom_topic,
    }
    if 'progress_checker' in profile_over:
        controller_over['progress_checker'] = profile_over['progress_checker']
    overrides = {
        'controller_server': {'ros__parameters': controller_over},
        'planner_server': {'ros__parameters': planner_profile_overrides(nav2_params, profile, planner)},
        'global_costmap': {'global_costmap': {'ros__parameters': global_over}},
        'local_costmap': {'local_costmap': {'ros__parameters': local_over}},
    }
    if uses_velocity_smoother(profile):
        # 닫힌 고리(CLOSED_LOOP)가 읽는 실제 속도 - 컨트롤러와 같은 odom
        overrides['velocity_smoother'] = {'ros__parameters': {
            **profile_over['velocity_smoother'], 'odom_topic': odom_topic}}
    return overrides
