"""동적 장애물 이동 패턴. rclpy를 import하지 않는다 (단위 테스트용).

config/dynamic_obstacles.yaml의 장애물 1개를 받아, 현재 위치에서 낼 월드 기준 속도를 정한다.

- straight: waypoints 첫 점과 끝 점 사이 직선 왕복
- curve: waypoints를 지나는 Catmull-Rom 곡선을 따라 왕복
- random: waypoints가 이루는 사각 영역 안에서 무작위 목표점으로 직선 이동 (random waypoint 모델)
- stand: 제자리에서 조금씩 흔들리며 서 있다가 로봇이 오면 비켜 선다 (아래 stand 상수)
- routine: steps를 차례로 한다. 단계마다 path(경유점)를 따라 걸어 마지막 점에서 wait_s 동안 머문다 (키오스크 결제 → 자리에
  앉기 → 정수대 → 자리처럼). 마지막 단계 뒤에는 loop_from 단계부터 되풀이한다. 경로는 지도에서 미리 뽑아 둔다
  (scripts/gen_guest_routines.py). 걷는 동안은 straight와 같은 규칙(keep_away·yield·peers)으로 서고, 오래 막히면 직전
  경유점(첫 경유점이면 떠나온 자리)으로 물러났다 다시 간다. keep_away_m 로봇 때문에 돌아설 때는 물러나기가 먼저다
  (_retreat): 경로를 거슬러 지금 자리가 아니고 로봇 쪽이 아닌 경유점 쪽으로, 로봇에서 keep_away_m + KEEP_AWAY_CLEAR_M
  밖이 되는 곳까지(멀어도 그 경유점까지) 물러난다. 닿았을 때 그 로봇이 아직 그 거리 안이면 더 물러나고, 로봇이 다시 갈
  길의 앞 RESUME_AHEAD_M(물러난 곳에서 길을 따라)에서 keep_away_m 밖으로 나가야(로봇이 지나가야) 다시 간다.
  같은 경유점으로 가다 다른 손님에 두 번째 막히면 그 손님이 비킬 때까지 기다리지 않고 지나간다 (좁은 통로에서 마주친 두 손님이 번갈아 물러서기만 하지 않게. 몸 충돌체는 마찰 0 구라 미끄러져 지나간다).
  머무는 동안 로봇이 오면 stand처럼 그 단계의 evade_dirs 쪽으로 비켰다가 돌아온다.

속도는 구간(왕복 한 번, 무작위 목표점 하나)마다 speed_range_mps 안에서 무작위로 정한다.

yield_to_robots(선택, 로봇 네임스페이스 목록)를 주면 그 로봇이 멈춘 채 앞길을 막을 때 그 앞에서 선다.
사람은 멈춘 로봇에 걸어 들어가지 않는다. 움직이는 로봇에는 비키지 않는다 (로봇이 피하는지 보는 시험이므로).
한번 서면 로봇이 다시 움직여도 이번 구간(다음 경유점까지) 길에서 비킬 때까지 기다린다
(막 출발한 로봇에 걸어 들어가지 않게). 로봇이 YIELD_PATIENCE_S 동안 계속 멈춰 있으면 온 쪽으로 돌아선다.
straight·random 패턴만 쓸 수 있다 (curve는 구간이 표본 간격 0.5 m로 짧아 앞을 충분히 못 본다).

keep_away_m(생성자 인자, 0이면 끔)을 주면 패턴·로봇 이름과 상관없이, 로봇 중심이 keep_away_m 안에 있고 그쪽으로
걷는 중이면(로봇 쪽 성분이 양수) 그 자리에 선다. 움직이는 로봇에도 선다 (식당 시연: 손님이 로봇에 부딪히지 않게).
로봇이 멀어지거나 걷는 방향이 로봇에서 멀어지면 다시 걷는다. KEEP_AWAY_PATIENCE_S 넘게 서 있으면 돌아선다.
straight류는 온 쪽으로, random은 로봇 반대쪽이고 로봇에서 keep_away_m + KEEP_AWAY_CLEAR_M 밖인 목표를 고른다.
그런 목표가 없으면(통로 끝 구석) 차체에 안 닿는 목표로 로봇 옆을 지나가고, 그동안은 그때 가까웠던 로봇만 keep_away_m에서
뺀다(다른 로봇은 그대로 본다). 지나가다 다시 돌아서면(다른 손님·멈춘 로봇에 막힘) 지나가기를 끝낸다.
차체에 안 닿게 지나갈 목표도 없으면 그 자리에 서서 KEEP_AWAY_PATIENCE_S 뒤 다시 찾는다.
로봇 쪽으로 걷는 게 아니어도, 움직이는 로봇이 keep_away_m 안이고 손님이 그 로봇 앞쪽이나 옆이면(나란히 걷기, 로봇 앞에서
같은 쪽으로 걷기) 로봇 진행선에서 옆으로 비킨다 (EVADE_SPEED). 비키기 시작한 자리에서 MAKE_WAY_M까지만 가고 거기 서서
로봇을 보낸다. side_clear(생성자 인자, 지도에서 두 점 사이가 비었는지 답하는 함수)를 주면 비킬 쪽 MAKE_WAY_LOOK_M 앞이
막혔을 때(좁은 통로 옆 테이블·벽) 비키지 않고 그 자리에 선다. 안 주면 지도를 안 보고 거리만 묶는다.
로봇이 멀어지면 원래 가던 길로 간다. 구석에서 로봇 옆을 지나가는 동안은 그 로봇에 비키지도 않는다.
yield_robot_size(선택, [길이, 폭] m)는 비킬 때 보는 로봇 차체 크기다. 없으면 물류 AMR(ROBOT_LENGTH × ROBOT_WIDTH).
식당 서빙 로봇(body:=serving)은 0.565 × 0.537 m를 준다.
yield_patience_s·yield_progress_m(선택)은 언제 돌아설지 정한다. 기본(없음)은 막은 로봇의 속력이 STOPPED_SPEED 아래로
YIELD_PATIENCE_S 동안 이어질 때다. yield_progress_m을 주면 속력 대신 위치를 본다: 막은 로봇이 그만큼도 못 움직인 채
yield_patience_s가 지나면 돌아선다. 제자리에서 돌거나 조금씩 들썩이는 로봇(속력이 기준을 넘나든다) 앞에서 손님이 한없이
서 있지 않게 한다 (식당 리허설: 손님과 로봇이 서로 기다림). random 패턴은 돌아설 때 로봇이 막지 않는 목표점을 고른다.
yield_on(선택)은 로봇에 길을 내줄지 정한다: patience(기본, 위처럼 기다리다 비킴)·announce(로봇 알림을 들은 뒤
ANNOUNCE_HEED_S 동안만 비킴, hear())·never(안 비킴). 셋 다 로봇 앞에서 걸음은 멈춘다. stubborn_s(선택)를 주면
announce·never라도 로봇 앞에 그만큼 서 있은 뒤 비킨다 (직원 안내). 운용 판에서 v3 직원 호출 수를 재려고 섞는다 (12/3).

peers(step 인자, 다른 손님 위치 목록)를 주면 손님끼리도 본다 (식당 시연: 손님이 서로 겹쳐 한 점에 뭉치지 않게).
걷는 손님은 진행 방향 PEER_AHEAD_M 앞, 진행선 옆 PEER_GAP_M 안에 다른 손님이 있으면 서고, PEER_PATIENCE_S
(0.5 ~ 1.5배 무작위: 마주 선 두 손님이 같이 돌아서지 않게) 넘게 막히면 돌아선다. stand 손님은 다른 손님(또는 그 손님이
비켜 가는 자리) PEER_GAP_M 안인 자리로는 비키지 않고, 제자리로 돌아갈 때 앞에 손님이 있으면 기다린다.
peers를 안 주면 예전과 같다.
peer_steer(생성자 인자, 기본 False)를 켜면 routine 손님이 걷는 동안 다른 손님을 서서 기다리거나 돌아서지 않고 사람처럼
비켜 지나간다 (12/5 시연 판 엉킴: GCP 두 판의 왔다갔다 26건 중 22건이 '막혀 1~3 s 서 있다가 2~4 m 되돌아감'이었다).
걸을 방향·속도 후보마다 2 s 앞까지 다른 손님(지금 속도로 간다고 봄)과의 거리를 내다봐, 몸이 닿는 후보는 버리고
목표 쪽 진행·간격·우측 통행·방향 유지로 고른다 (_peer_steer_step). 마주 오면 오른쪽으로 미리 틀고, 교차로에서는 늦게
닿는 쪽이 속도를 줄이고, 같은 쪽으로 걷는 손님 뒤에서는 따라가고, 머물 자리에 먼저 온 손님이 있으면 뒤에 줄을 선다.
로봇에 대한 규칙(keep_away·yield_to_robots·비키기)은 그대로다. 시연 판(realism handoff)에서만 켠다.

start_trigger(선택, {robot, x, y, within_m})를 주면 그 로봇 중심이 점 (x, y)에서 within_m 안에 처음 들어올 때까지
처음 자리에 서 있다가 걷기 시작한다. 장면 녹화에서 사람과 로봇이 만나는 순간을 실행 속도(RTF)와 상관없이 맞춘다
(돌발 손님 회피 장면: 로봇이 다가오면 테이블 사이에서 손님이 나온다). 한번 걷기 시작하면 다시 서지 않는다.
패턴과 상관없이 본다 (stand·routine도 신호 전에는 비키지도 일과를 시작하지도 않고 그 자리에 선다).
once(선택, 기본 false)를 주면 straight·curve 패턴이 왕복하지 않고 경로 끝(돌아섰으면 처음 점)에 닿으면 그 자리에 선다.
"""

from __future__ import annotations

import math
import random
from typing import Callable, List, Mapping, Optional, Sequence, Tuple

Point = Tuple[float, float]
# 로봇 상태: world x, y [m], yaw [rad], 속력 [m/s]
RobotState = Tuple[float, float, float, float]

PATTERNS = ('straight', 'curve', 'random', 'stand', 'routine')

# stand 패턴 (식당 시연: 서 있는 손님). 제자리(spawn)에서 waypoints 두 점 사이를 조금씩 왕복하다가, 로봇이 오면
# evade_dirs 중 로봇 진행선에서 가장 먼 쪽으로 비켜 서고, 로봇이 멀어지면 제자리로 돌아온다.
# 로봇 중심이 이 거리 [m] 안이고 손님이 로봇 진행선 옆 EVADE_LANE_M 안(로봇 뒤쪽 제외)이면 비킨다
EVADE_TRIGGER_M = 1.5
# 로봇이 멈춰 있거나 진행선 밖이어도 이만큼 [m] 안이면 비킨다
EVADE_CLOSE_M = 0.7
EVADE_LANE_M = 0.9
# 비킬 때 가는 거리 [m]와 속력 [m/s]
EVADE_M = 0.8
EVADE_SPEED = 0.6
# 비킨 자리가 로봇 진행선에서 이만큼 [m] 떨어지면 길을 튼 것으로 본다 (로봇 반폭 0.27 + 손님 0.25 + 여유)
EVADE_CLEAR_M = 0.6
# 모든 로봇이 이만큼 [m] 밖이면 제자리로 돌아간다
EVADE_RELEASE_M = 2.0
# 옆으로 틀 데가 없는 좁은 통로: 로봇(0.8 m/s)보다 빨리 이만큼 [m] 앞으로 가서 가로 통로(행 사이 1.8 m)로 빠진다
EVADE_FLEE_M = 2.0
EVADE_FLEE_SPEED = 1.0
# peers: 손님 둘 중심 사이를 이만큼 [m] 띄운다 (몸 반지름 0.25 × 2 + 여유 0.1)
PEER_GAP_M = 0.6
# 진행 방향 이만큼 [m] 앞까지 다른 손님이 있는지 본다
PEER_AHEAD_M = 0.7
# 다른 손님에 막혀 이만큼 [s] (0.5 ~ 1.5배 무작위) 서 있으면 돌아선다 (stand가 제자리로 갈 때는 그냥 간다)
PEER_PATIENCE_S = 2.0
# peer_steer: 이 거리 [m] 안의 손님만 본다
PEER_CONSIDER_M = 2.5
# peer_steer: 머물 자리 앞 줄 서기를 보는 거리 [m] (자리까지 이만큼 + PEER_GAP_M 안)
PEER_STEER_LOOK_M = 1.0
# peer_steer: 앞을 내다보는 시간 [s]와 나눔 수
PEER_PREDICT_S = 2.0
PEER_PREDICT_N = 10
# peer_steer: 몸이 닿는 중심 거리 [m] (몸 반지름 0.25 × 2). 이 안으로 새로 들어가는 후보는 버린다
PEER_BODY_M = 0.5
# peer_steer: 편한 간격 [m]과 모자랄 때 비용 무게 (0.75 m = 사람이 지나칠 때 두는 개인 공간 어림, 제가 아는 한)
PEER_COMFORT_M = 0.75
PEER_COMFORT_W = 2.0
# peer_steer: 마주 오는 손님이 있을 때 왼쪽으로 트는 벌점 (우측 통행), 지난 방향에서 바뀐 만큼의 벌점 [1/rad]
PEER_RIGHT_W = 0.15
PEER_YIELD_W = 1.5          # 교차로에서 오른쪽에서 오는 손님에게 양보할 때 걸음 벌점 (1이면 서기·걷기 같음)
PEER_TURN_W = 0.15
PEER_START_W = 0.2
# 손님 때문에 섰으면 적어도 이만큼 [s] 서 있고, 다시 걸은 뒤 이만큼 안에는 서기를 덜 고른다 (0.1 s마다 섰다 걸었다 하지 않게)
PEER_HOLD_S = 0.6
# peer_steer: 서로 막혀 PEER_PATIENCE_S(무작위 0.5~1.5배, 먼저 참을성이 다한 쪽이 비킨다) 넘게 서 있으면 진행 방향
# 옆(±75~105°)으로 PEER_ROOM_S 동안 천천히 비켜 길을 내준다 (좁은 통로에서 마주 섬, 같은 자리로 양쪽에서 옴).
PEER_ROOM_S = 1.5
PEER_ROOM_HEADINGS = tuple(math.radians(a) for a in (-90, 90, -75, 75, -105, 105))
# 옆으로도 못 비키기를 두 번(한 사람 통로에서 마주 섬): 뒤로 물러나 길을 내준다 (그때만 되걸음, PEER_BACK_S 동안)
PEER_BACK_HEADINGS = tuple(math.radians(a) for a in (180, -150, 150))
PEER_BACK_S = 3.0
# 머물 자리에 다른 손님이 이 거리 [m] 안이면 그 자리를 쓰는 중 (이웃 의자 0.6 m 간격보다 작게)
PEER_SPOT_M = 0.4
# peer_steer: 진행 방향 후보 (+ = 왼쪽)
PEER_HEADINGS = tuple(math.radians(a) for a in (0, -15, 15, -30, 30, -45, 45, -60, 60))
# 목표점에 이만큼 가까워지면 다음 점으로 넘어간다 [m]
REACH_TOLERANCE = 0.15
# 곡선 표본 간격 [m]
CURVE_SPACING = 0.5

# yield_to_robots: 로봇 GT 속력이 이 값 [m/s] 미만이면 멈춘 것으로 본다
STOPPED_SPEED = 0.05
# 몸이 진행 방향으로 이만큼 [m] 더 가면 멈춘 로봇 차체에 닿을 때 선다. 사람이 두는 간격이고, 멀리서 다가와
# 서면 안전 노드 긴급정지 띠(차체 앞 0.3 m) 밖이라 선 작업자 때문에 로봇이 긴급정지에 묶이지 않는다
YIELD_DISTANCE = 0.5
# 몸 둘레에서 이만큼 [m] 안으로 스쳐도 막힌 것으로 본다 (avoidance_eval 충돌 기준 0.01 m + 몸을 돌리며 걸어
# 0.5 m 앞 예측 직선에서 옆으로 벗어나는 정도: I17 시험 녹화 30개에서 중앙값 0.022 m, p99 0.029 m)
YIELD_SIDE_MARGIN = 0.05
# 서 있는 동안 막은 로봇이 이만큼 [s] 계속 멈춰 있으면 돌아선다. 로봇이 작업자가 이미 가까이 있을 때 서면
# 작업자는 긴급정지 띠 안이고 로봇은 후진하지 않아(min_vel_x 0) 둘 다 기다리기만 한다 (로컬 시험에서 50 s)
YIELD_PATIENCE_S = 5.0
# keep_away_m: 로봇 때문에 이만큼 [s] 넘게 서 있으면 온 쪽으로 돌아선다 (로봇이 손님 앞에 멈춰 둘 다 기다리지 않게)
KEEP_AWAY_PATIENCE_S = 5.0
# yield_on announce: 로봇 알림을 들은 뒤 이만큼 [s] 동안만 비킨다 (그 뒤로는 다시 안 비키는 손님)
ANNOUNCE_HEED_S = 10.0
# 버티는 중 다가온 로봇이 이보다 오래 [s] 안 보여야 버티기가 끝난다 (알림 gap_s와 같은 뜻)
HOLD_GAP_S = 3.0
YIELD_ON = ('patience', 'announce', 'never')
# keep_away_m으로 돌아설 때 random 패턴이 가까운 로봇 쪽이 아닌 목표점을 찾아 뽑아 보는 횟수
KEEP_AWAY_GOAL_TRIES = 50
# 그 목표점은 가까운 로봇에서 keep_away_m보다 이만큼 [m] 더 멀다. 손님은 반경 경계에서 서므로, 여유가 없으면 바로 옆
# 점이 뽑혀 금방 닿고 다음 무작위 목표가 다시 로봇 쪽이라 또 선다
KEEP_AWAY_CLEAR_M = 0.5
# keep_away_hold: 선 뒤 다시 걷는 거리 여유 [m], 다시 걸은 뒤 경계(반경 - 이 여유 밖)에서 다시 서지 않는 시간 [s]
KEEP_AWAY_RELEASE_M = 0.25
KEEP_AWAY_REARM_S = 1.0
# keep_away_m: 움직이는 로봇의 앞쪽·옆(로봇 진행 방향 성분이 거리의 -이 비율보다 큼)에 있으면 진행선에서 옆으로 비킨다
# (손님이 로봇과 나란히 걷거나 로봇 앞에서 같은 쪽으로 걸으면 로봇 안전 노드가 계속 감속한다: 11/17 1-2 켬, 약 8 s)
MAKE_WAY_BEHIND = 0.2
# 그렇게 비킬 때 비키기 시작한 자리에서 이만큼 [m]까지만 간다. 머무는 자리 비키기(EVADE_M, guest_routes.EVADE_STEP_M)와 같은 값.
# 다 가면 서서 로봇을 보낸다
MAKE_WAY_M = 0.8
# side_clear가 있으면 비킬 쪽으로 이만큼 [m] 앞까지 비었는지 보고, 막혔으면 비키지 않고 선다 (한 주기에 0.03 m 간다)
MAKE_WAY_LOOK_M = 0.1
# routine이 로봇에게서 물러날 때 물러나는 길을 이 간격 [m]으로 보며 로봇에서 충분히 먼 첫 점에서 멈춘다
RETREAT_SAMPLE_M = 0.1
# robot_detour: 멈춘 로봇(속력 < ROBOT_STOPPED_V)이 이만큼 [s] 넘게 길을 막으면 돌아간다. 돌아가는 길은 모든 로봇 중심에서
# ROBOT_CLEAR_M 밖, 경유점은 막은 로봇 중심에서 진행 방향 옆으로 ROBOT_PASS_M들
ROBOT_DETOUR_S = 3.0
ROBOT_STOPPED_V = 0.05
ROBOT_CLEAR_M = 0.8
ROBOT_PASS_M = (0.9, 1.2)
# peer_steer 걸음·비켜 주기가 로봇 쪽으로 새로 들어가지 않을 손님 중심-로봇 중심 거리 [m]: 로봇 반 길이 0.39 + 손님 몸 0.25
# + 여유 0.15 (12/5 총괄 안전 검토). keep_away는 목표 쪽 로봇만 보므로 옆·뒤로 비킬 때 멈춘 로봇(주고받기 중)에 닿을 수 있었다
PEER_ROBOT_M = 0.39 + 0.25 + 0.15
# routine이 물러난 뒤 다시 갈 길에서 로봇을 보는 길이 [m] (지금 자리에서 길을 따라). 이 안에 로봇이 keep_away_m 안이면 기다린다.
# 전에는 막혔던 경유점까지 다시 갈 길 전체를 봤다. 그 길에 긴 통로(8 m)가 들면 통로를 왕복하는 로봇이 늘 1.2 m 안이라
# 손님이 실행 끝까지 못 움직였다 (12/11 정원 실험 무작위 장면 rndw01·02: 걷는 손님이 통로 북쪽 끝에서 107·164 s부터 멈춤).
# keep_away_m 1.2 + KEEP_AWAY_CLEAR_M 0.5보다 길어, 로봇이 바로 앞길에 서 있으면 지금처럼 기다린다
RESUME_AHEAD_M = 3.0
# 로봇 차체 [m] (amr_description, avoidance_eval robot_length·width). yield_robot_size가 없을 때 쓴다
ROBOT_LENGTH = 0.6
ROBOT_WIDTH = 0.4
# 장애물 몸을 덮는 원 반지름 [m] (models/dynamic_*/model.sdf 충돌체: 원기둥 r 0.25, 1.2×0.9·0.6×0.4 상자의 외접원)
# customer: 식당 손님(models/dynamic_customer 충돌체 원기둥 r 0.25)
BODY_RADIUS = {'worker': 0.25, 'forklift': 0.75, 'robot': 0.36, 'customer': 0.25}


def catmull_rom(points: Sequence[Point], spacing: float = CURVE_SPACING) -> List[Point]:
    """points를 모두 지나는 Catmull-Rom 곡선을 spacing 간격 정도로 표본화한다 (양 끝점 포함)."""
    if len(points) < 3:
        return [tuple(p) for p in points]
    # 양 끝은 끝점을 한 번 더 써서 곡선이 끝점에서 시작·종료하게 한다
    ext = [points[0], *points, points[-1]]
    out: List[Point] = [tuple(points[0])]
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        n = max(1, math.ceil(math.dist(p1, p2) / spacing))
        for k in range(1, n + 1):
            t = k / n
            t2, t3 = t * t, t * t * t
            out.append(tuple(
                0.5 * (2 * p1[j] + (-p0[j] + p2[j]) * t
                       + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t2
                       + (-p0[j] + 3 * p1[j] - 3 * p2[j] + p3[j]) * t3)
                for j in range(2)))
    return out


class ObstacleMotion:
    """장애물 1개의 이동 상태. step()에 현재 위치를 주면 낼 속도 (vx, vy) [m/s, 월드 기준]를 돌려준다."""

    def __init__(self, spec: dict, rng: random.Random, keep_away_m: float = 0.0,
                 side_clear: Optional[Callable[[Point, Point], bool]] = None, peer_steer: bool = False,
                 keep_away_hold: bool = False, robot_detour: bool = False):
        self.id = spec['id']
        self.peer_steer = bool(peer_steer)
        # keep_away 여유 간격: 로봇 때문에 섰으면 KEEP_AWAY_RELEASE_M 더 멀어지거나 앞에서 비켜야 다시 걷고, 다시 걸은 뒤
        # KEEP_AWAY_REARM_S 안에는 반경 경계에서 다시 서지 않는다 (경계에서 0.1~0.2 s마다 섰다 걸었다 떨던 것: 12/5 GCP 10~14번)
        self.keep_away_hold = bool(keep_away_hold)
        self._keep_released: Optional[float] = None
        # robot_detour (기본 끔): 물러난 뒤 멈춰 선 로봇이 길을 ROBOT_DETOUR_S 넘게 막으면 로봇 옆을 ROBOT_CLEAR_M 띄워 돌아간다.
        # 끄면 예전처럼 로봇이 떠날 때까지 기다린다 (12/5 GCP: 하역 중인 로봇 앞에 31 s·23 s 서 있음). 로봇 주변 사람 배치가
        # 바뀌므로(① 영향) 켬/끔 비교 뒤 켠다
        self.robot_detour = bool(robot_detour)
        self._inway_since: Optional[float] = None
        self._around: Tuple[str, ...] = ()       # 돌아가는 중인 멈춘 로봇들 (지나서 뒤에 둘 때까지 keep_away에서 뺀다)
        self.robot_detours = 0
        self.peer_steering = False                # peer_steer: 다른 손님을 비켜 트는 중
        self._steer_h: Optional[float] = None      # peer_steer: 지난 주기에 고른 진행 방향 (좌우로 떨지 않게)
        self._peer_seen: Optional[Tuple[float, List[Point]]] = None   # 지난 주기 손님 위치 (속도 어림)
        self._room_until: Optional[float] = None     # peer_steer: 오래 막혀 옆으로 비켜 주는 중이면 끝 시각
        self._room_v: Tuple[float, float] = (0.0, 0.0)
        self._room_fails = 0
        self._near_robots = []                       # peer_steer가 지난 주기 본 가까운 로봇 (비켜 주기 검사용)
        self._peer_go = None
        self.pattern = spec['pattern']
        if self.pattern not in PATTERNS:
            raise ValueError(f'{self.id}: pattern은 {PATTERNS} 중 하나여야 한다: {self.pattern}')
        lo, hi = spec['speed_range_mps']
        if not 0 < lo <= hi:
            raise ValueError(f'{self.id}: speed_range_mps가 잘못됐다: {spec["speed_range_mps"]}')
        self.speed_range = (float(lo), float(hi))
        yield_to = spec.get('yield_to_robots') or []
        if not isinstance(yield_to, list):
            raise ValueError(f'{self.id}: yield_to_robots는 로봇 이름 목록이어야 한다: {yield_to!r}')
        self.yield_to = tuple(yield_to)
        if self.yield_to and spec.get('type') not in BODY_RADIUS:
            raise ValueError(f'{self.id}: yield_to_robots는 type이 {sorted(BODY_RADIUS)} 중 하나여야 한다')
        if self.yield_to and self.pattern == 'curve':
            raise ValueError(f'{self.id}: yield_to_robots는 straight·random 패턴만 쓸 수 있다')
        self.radius = BODY_RADIUS.get(spec.get('type'), 0.0)
        size = spec.get('yield_robot_size') or [ROBOT_LENGTH, ROBOT_WIDTH]
        if len(size) != 2 or not all(float(v) > 0 for v in size):
            raise ValueError(f'{self.id}: yield_robot_size는 [길이, 폭] (m, 양수): {size!r}')
        self.robot_half = (0.5 * float(size[0]), 0.5 * float(size[1]))
        self.patience_s = float(spec.get('yield_patience_s', YIELD_PATIENCE_S))
        progress = spec.get('yield_progress_m')
        self.progress_m = None if progress is None else float(progress)
        if self.patience_s <= 0 or (self.progress_m is not None and self.progress_m <= 0):
            raise ValueError(f'{self.id}: yield_patience_s·yield_progress_m은 양수여야 한다')
        # 로봇에 길을 내주는지 (12/3 v3 운용 손님 섞기). patience: 지금처럼 기다리다 비킨다(기본).
        # announce: 로봇 알림을 들어야(hear) 비킨다. never: 비키지 않는다 (걸음은 멈춘다: 로봇에 걸어 들어가지 않음).
        # stubborn_s(선택): announce·never라도 로봇 앞에 이만큼 [s] 서 있으면 비킨다 (직원이 와서 안내한 셈)
        self.yield_on = spec.get('yield_on', 'patience')
        if self.yield_on not in YIELD_ON:
            raise ValueError(f'{self.id}: yield_on은 {YIELD_ON} 중 하나여야 한다: {self.yield_on!r}')
        stubborn = spec.get('stubborn_s')
        self.stubborn_s = None if stubborn is None else float(stubborn)
        if self.stubborn_s is not None and self.stubborn_s <= 0:
            raise ValueError(f'{self.id}: stubborn_s는 양수여야 한다: {stubborn!r}')
        self._heard_t: Optional[float] = None       # 마지막으로 로봇 알림을 들은 시각 [s]
        self._hold_since: Optional[float] = None    # 머무는 중 다가온 로봇에 안 비키고 버티기 시작한 시각 [s]
        self._hold_last: Optional[float] = None     # 그렇게 로봇을 마지막으로 본 시각 [s]
        self.heard = 0                              # 들은 알림 수
        self._anchor: Optional[List[Point]] = None   # yield_progress_m: 기다리기 시작한 때 막은 로봇들 위치
        self.waiting = False     # 멈춘 로봇 앞에서 서 있는 중
        self.turn_backs = 0      # 오래 멈춘 로봇 앞에서 돌아선 횟수
        if not keep_away_m >= 0:
            raise ValueError(f'{spec["id"]}: keep_away_m은 0 이상이어야 한다: {keep_away_m}')
        self.keep_away_m = float(keep_away_m)
        self.keeping_away = False                     # 가까운 로봇 때문에 서 있는 중
        self._keep_since: Optional[float] = None      # 그렇게 서기 시작한 시각 [s]
        # 구석에 몰려 로봇 옆으로 지나가는 중이면 그 로봇들 이름 (그 로봇만 keep_away_m에서 잠시 뺀다, _turn_away)
        self._passing: Tuple[str, ...] = ()
        self._way_from: Optional[Point] = None        # 움직이는 로봇에 길을 비키기 시작한 자리 (MAKE_WAY_M 기준점)
        self._side_clear = side_clear                 # (a, b) → a에서 b까지 몸이 지날 수 있나 (지도). None이면 안 본다
        self._stuck_since: Optional[float] = None   # 막은 로봇이 계속 멈춰 있기 시작한 시각 [s]
        self._steps: List[dict] = []
        if self.pattern == 'routine':
            self._steps = _parse_steps(spec)
            self._loop_from = int(spec.get('loop_from', 0))
            if not 0 <= self._loop_from < len(self._steps):
                raise ValueError(f'{self.id}: loop_from은 0 ~ {len(self._steps) - 1}: {self._loop_from}')
            waypoints = [p for st in self._steps for p in st['path']]
            if len(waypoints) < 2:
                waypoints = waypoints * 2
        else:
            waypoints = [(float(w['x']), float(w['y'])) for w in spec['waypoints']]
        if len(waypoints) < 2:
            raise ValueError(f'{self.id}: waypoints가 2개 이상 필요하다')
        self._rng = rng
        self.start_trigger = _parse_trigger(self.id, spec.get('start_trigger'))
        self.started = self.start_trigger is None    # start_trigger가 있으면 로봇이 들어올 때까지 선다
        self.once = spec.get('once', False)
        if not isinstance(self.once, bool):
            raise ValueError(f'{self.id}: once는 true 또는 false여야 한다: {self.once!r}')
        if self.once and self.pattern not in ('straight', 'curve'):
            raise ValueError(f'{self.id}: once는 straight·curve 패턴만 쓸 수 있다')
        self.finished = False    # once: 경로 끝에 닿아 선 뒤

        self._home: Point = (float(spec['spawn']['x']), float(spec['spawn']['y'])) if 'spawn' in spec \
            else waypoints[0]
        self.evade_dirs: List[Point] = []
        for d in spec.get('evade_dirs') or []:
            n = math.hypot(float(d[0]), float(d[1]))
            if n <= 0:
                raise ValueError(f'{self.id}: evade_dirs에 0 벡터가 있다')
            self.evade_dirs.append((float(d[0]) / n, float(d[1]) / n))
        self.evade_m = float(spec.get('evade_m', EVADE_M))
        self.evading = False                      # stand: 로봇을 피해 비켜 서는 중 (또는 비킨 자리에 서 있는 중)
        self.giving_way = False                   # 움직이는 로봇 진행선에서 옆으로 비키는 중 (_make_way, 이번 주기)
        self.returning = False                    # stand: 제자리로 돌아가는 중
        self._evade_goal: Optional[Point] = None
        self._evade_speed = EVADE_SPEED
        self.evades = 0                           # 비킨 횟수
        self.peer_waiting = False                 # 다른 손님에 막혀 서 있는 중
        self.peer_turn_backs = 0                  # 다른 손님에 막혀 돌아선 횟수
        self.peer_room_gives = 0                  # peer_steer: 오래 막혀 옆으로 비켜 준 횟수
        self._peer_since: Optional[float] = None
        self._peer_patience = PEER_PATIENCE_S
        self._peer_pass = False                   # stand: 오래 막혀 그냥 지나가는 중

        # routine: 지금 단계·경유점, 머무는 중이면 끝나는 시각
        self.step_index = 0
        self._pi = 0
        self.dwelling = False
        self._seated = False
        self._dwell_until: Optional[float] = None
        self._leg_start: Optional[Point] = None    # 이번 단계를 떠나온 자리
        self._detour: Optional[Point] = None       # 물러서는 점 (닿으면 원래 경유점으로)
        # keep_away_m 로봇 때문에 물러나는 중이면 그 로봇들 이름과 물러나는 경유점 번호 (-1: 떠나온 자리, _retreat)
        self._retreat_from: Tuple[str, ...] = ()
        self._retreat_j = 0
        self._retreat_pi = 0                       # 물러나기 시작할 때 가던 경유점 번호 (다시 갈 길의 끝)
        self._retreat_partial = False              # 물러나는 점이 경유점 _retreat_j까지 가는 길 중간이다
        self._peer_blocks = 0                      # 이번 경유점으로 가다 다른 손님에 막혀 물러선 횟수
        if self.pattern == 'random':
            xs, ys = zip(*waypoints)
            self.area = (min(xs), max(xs), min(ys), max(ys))
            self.path: List[Point] = []
            self._goal = self._random_goal()
        elif self.pattern == 'routine':
            self.path = []
            self._goal = self._steps[0]['path'][0]
        else:
            self.path = waypoints[:1] + waypoints[-1:] if self.pattern in ('straight', 'stand') \
                else catmull_rom(waypoints)
            self._index = 1      # 지금 향하는 path 점
            self._dir = 1        # 1: 정방향, -1: 되돌아오는 중
            self._goal = self.path[1]
        self.speed = self._new_speed()

    @property
    def goal(self) -> Point:
        return self._goal

    @property
    def claimed(self) -> Optional[Point]:
        """stand: 비켜 가는 자리 (다른 손님이 같은 자리로 비키지 않게 알린다). 비키는 중이 아니면 None."""
        return self._evade_goal if self.evading else None

    def step(self, xy: Point, robots: Optional[Mapping[str, RobotState]] = None,
             t: Optional[float] = None, peers: Optional[Sequence[Point]] = None) -> Tuple[float, float]:
        """현재 위치 xy에서 낼 월드 기준 속도. 목표점에 닿으면 다음 목표점으로 넘긴다.

        robots: 로봇 네임스페이스 → RobotState (world 기준). yield_to_robots의 로봇이 앞길을 막으면 (0, 0).
        t: 지금 시각 [s]. 없으면 돌아서지 않고 로봇이 비킬 때까지 기다린다.
        peers: 다른 손님 위치 (자기는 빼고). 앞길에 있으면 선다. 없으면 손님끼리 보지 않는다.
        start_trigger가 있으면 그 로봇이 들어오기 전까지, once면 경로 끝에 닿은 뒤로 (0, 0).
        """
        peers = peers or ()
        # 출발 신호는 stand·routine 분기보다 먼저 본다 (뒤에 두면 그 패턴은 신호를 무시하고 바로 움직인다)
        if not self.started:
            if not self._triggered(robots or {}):
                return 0.0, 0.0
            self.started = True
        if self.pattern == 'stand':
            return self._stand_step(xy, robots or {}, peers, t)
        if self.pattern == 'routine':
            return self._routine_step(xy, robots or {}, peers, t)
        while not self.finished and math.dist(xy, self._goal) < REACH_TOLERANCE:
            self._advance()
        if self.finished:
            return 0.0, 0.0
        if self.keep_away_m > 0 and self._keep_away(xy, robots or {}, t):
            return 0.0, 0.0
        way = self._make_way(xy, robots or {}, t) if self.keep_away_m > 0 else None
        self.giving_way = way is not None
        if way is not None:
            return way
        if self.yield_to and self._must_wait(xy, robots or {}, t):
            return 0.0, 0.0
        if self._peer_wait(xy, self._goal, peers, t):
            return 0.0, 0.0
        dx, dy = self._goal[0] - xy[0], self._goal[1] - xy[1]
        d = math.hypot(dx, dy)
        return self.speed * dx / d, self.speed * dy / d

    def hear(self, t: float) -> None:
        """가까운 로봇의 알림(\"잠시 길을 비켜 주시겠어요?\")을 들었다. yield_on announce면 ANNOUNCE_HEED_S 동안 비킨다."""
        self._heard_t = t
        self.heard += 1

    def _heeds(self, t: Optional[float], since: Optional[float]) -> bool:
        """지금 로봇에 길을 내주나. since: 로봇 앞에 서 있기 시작한 시각 (stubborn_s를 잰다)."""
        if self.yield_on == 'patience':
            return True
        if t is None:
            return False
        if self.stubborn_s is not None and since is not None and t - since >= self.stubborn_s:
            return True
        return self.yield_on == 'announce' and self._heard_t is not None and t - self._heard_t <= ANNOUNCE_HEED_S

    def _keep_away(self, xy: Point, robots: Mapping[str, RobotState], t: Optional[float]) -> bool:
        """keep_away_m 안의 로봇 쪽으로 걷는 중이면 True (self.keeping_away도 같은 값). 오래 서 있으면 돌아서고 False."""
        seen = robots
        if self._passing:
            # 옆으로 지나가는 중: 지나가는 로봇들이 모두 반경 밖이면 끝낸다 (목표에 닿거나 돌아서도 끝난다).
            # 그동안 그 로봇들만 빼고 다른 로봇은 그대로 본다 (앞에서 오는 두 번째 로봇에는 선다)
            if all(math.hypot(robots[n][0] - xy[0], robots[n][1] - xy[1]) >= self.keep_away_m
                   for n in self._passing if n in robots):
                self._passing = ()
            else:
                seen = {n: r for n, r in robots.items() if n not in self._passing}
        ux, uy = self._goal[0] - xy[0], self._goal[1] - xy[1]
        if self._around:
            # 멈춘 로봇을 돌아가는 중: 돌아가기 경유점을 지나 그 로봇들이 뒤에 있거나 멀어지면 끝, 움직이기 시작하면 끝
            if self._detour is None and all(
                    n not in robots or (robots[n][0] - xy[0]) * ux + (robots[n][1] - xy[1]) * uy < 0.0
                    or math.hypot(robots[n][0] - xy[0], robots[n][1] - xy[1]) > self.keep_away_m + KEEP_AWAY_CLEAR_M
                    for n in self._around) \
                    or any(n in robots and robots[n][3] > ROBOT_STOPPED_V for n in self._around):
                self._around = ()
            else:
                seen = {n: r for n, r in seen.items() if n not in self._around}
        radius = self.keep_away_m
        if self.keep_away_hold:
            if self.keeping_away:
                radius += KEEP_AWAY_RELEASE_M
            elif t is not None and self._keep_released is not None and t - self._keep_released < KEEP_AWAY_REARM_S:
                radius -= KEEP_AWAY_RELEASE_M
        blocked = any(math.hypot(rx - xy[0], ry - xy[1]) < radius
                      and (rx - xy[0]) * ux + (ry - xy[1]) * uy > 0.0
                      for rx, ry, *_ in seen.values())
        if not blocked:
            if self.keeping_away:
                self._keep_released = t
            self.keeping_away = False
            self._keep_since = None
            return False
        if not self.keeping_away:
            self.keeping_away = True
            self._keep_since = t
        elif t is not None and self._keep_since is not None and t - self._keep_since >= KEEP_AWAY_PATIENCE_S \
                and self._heeds(t, self._keep_since):
            # 로봇에서 멀어지는 쪽으로 돌아서 다음 걸음부터 걷는다. random은 새 목표를 무작위로 뽑으므로 가까운 로봇
            # 쪽이 아닌 점만 고른다. 안 그러면 좁은 통로에서 새 목표가 다시 로봇 너머라 바로 또 선다
            # (zone_pass 11/28: 돌아섬 2,046번 중 60%가 0.5 s 안에 다시 서 손님과 로봇이 120 s 넘게 마주 봄)
            if self._turn_away(xy, robots):
                self.keeping_away = False
                self._keep_since = None
                return False
            self._keep_since = t     # 갈 데가 없다: 그 자리에 서서 다시 기다린다
        return True

    def _turn_away(self, xy: Point, robots: Mapping[str, RobotState]) -> bool:
        """keep_away_m 안의 로봇 쪽으로 걷지 않는 목표로 돌아선다 (straight는 온 쪽으로, random은 그런 점을 뽑는다).
        random이 갈 목표를 못 찾으면 목표를 그대로 두고 False (그 자리에 서 있는다)."""
        if self.pattern == 'routine':
            return self._retreat(xy, robots, self.keep_away_m)
        if self.pattern != 'random':
            self._turn_back()
            return True
        self._passing = ()
        near_named = {n: r for n, r in robots.items() if math.hypot(r[0] - xy[0], r[1] - xy[1]) < self.keep_away_m}
        near_states = list(near_named.values())
        near = [(r[0], r[1]) for r in near_states]
        far_enough = self.keep_away_m + KEEP_AWAY_CLEAR_M

        def ok(goal: Point) -> bool:
            # 로봇 쪽으로 걷지 않고, 도착하면 keep_away_m + KEEP_AWAY_CLEAR_M 밖이다
            ux, uy = goal[0] - xy[0], goal[1] - xy[1]
            return all((rx - xy[0]) * ux + (ry - xy[1]) * uy <= 0.0
                       and math.dist(goal, (rx, ry)) >= far_enough for rx, ry in near)

        # turn_backs는 실제로 돌아설 때만 센다. 갈 데가 없어 서 있기만 할 때 올리면 노드가 "돌아선다" 로그를
        # KEEP_AWAY_PATIENCE_S마다 찍어, 로그로 센 돌아선 횟수가 부풀었다 (#371 지수·예연 리뷰)
        candidates = [self._random_goal() for _ in range(KEEP_AWAY_GOAL_TRIES)]
        for goal in candidates:
            if math.dist(goal, xy) >= REACH_TOLERANCE and ok(goal):
                self._goal = goal
                self.turn_backs += 1
                self._stuck_since = None
                return True
        # 구석에 몰려 로봇 반대쪽에 갈 데가 없다 (통로 끝에서 로봇이 그 끝으로 올 때). 사람처럼 로봇 옆으로 지나간다:
        # 차체에 안 닿고(blocks_path) 도착하면 반경 밖인 목표 중 로봇 중심에서 가장 멀리 지나가는 것.
        # 지나가는 동안은 그 로봇들을 keep_away_m에서 뺀다 (_passing). 안 그러면 로봇 쪽 성분 때문에 바로 또 선다
        best, best_gap = None, -1.0
        for goal in candidates:
            d = math.dist(goal, xy)
            if d < REACH_TOLERANCE or any(math.dist(goal, r) < far_enough for r in near):
                continue
            u = ((goal[0] - xy[0]) / d, (goal[1] - xy[1]) / d)
            if any(blocks_path(xy, u, d, r, self.radius + YIELD_SIDE_MARGIN, self.robot_half) for r in near_states):
                continue
            gap = min(_segment_point_distance(xy, goal, r) for r in near)
            if gap > best_gap:
                best, best_gap = goal, gap
        if best is not None:
            self._goal, self._passing = best, tuple(near_named)
            self.turn_backs += 1
            self._stuck_since = None
            return True
        # 그것도 없다: 그 자리에 서 있다가 다시 찾는다. 전에는 로봇 반대쪽 영역 끝을 목표로 했는데, 구석에서는 그 점이
        # 제자리 REACH_TOLERANCE 안이라 다음 걸음에 무작위 목표로 바뀌어 바로 다시 섰다 (aisle_3 배치 500번 중 399번)
        return False

    def _retreat(self, xy: Point, robots: Mapping[str, RobotState], radius: float) -> bool:
        """routine: radius 안의 로봇들에게서 경로를 거슬러 물러난다. 물러날 경유점이 없으면 False (그 자리에 선다).

        전에는 _turn_back처럼 직전 경유점으로만 물러났다. 손님은 경유점을 막 지나 서는 일이 많아 그 점이 REACH_TOLERANCE
        안이라 물러나기가 바로 끝나고, 다시 로봇 쪽 경유점을 향해 KEEP_AWAY_PATIENCE_S마다 섰다
        (11/30 1-2 켬 seed 101: routine_10이 우회 통로 입구에서 로봇과 0.75 m로 마주 서 18번 돌아서고 17번 0.5 s 안에
        다시 섬, 로봇 70 s 정지). 그래서 지금 자리와 로봇 쪽 점은 건너뛰고, 물러나는 동안은 원래 길로 돌아가지 않는다."""
        near = {n: r for n, r in robots.items() if math.hypot(r[0] - xy[0], r[1] - xy[1]) < radius}
        if not near:
            return False
        path = self._steps[self.step_index]['path']
        if self._retreat_from:
            start = self._retreat_j if self._retreat_partial else self._retreat_j - 1
        else:
            start = self._pi - 1
        clear = self.keep_away_m + KEEP_AWAY_CLEAR_M
        for j in range(start, -2, -1):
            p = path[j] if j >= 0 else self._leg_start
            if p is None or math.dist(p, xy) < REACH_TOLERANCE:
                continue
            ux, uy = p[0] - xy[0], p[1] - xy[1]
            if any((r[0] - xy[0]) * ux + (r[1] - xy[1]) * uy > 0.0 for r in near.values()):
                continue
            # 경유점까지 멀면(긴 구간) 로봇에서 clear 밖이 되는 곳에서 멈춘다 (식당 경로는 한 구간이 8 m도 된다)
            d = math.hypot(ux, uy)
            q, partial = p, False
            k = 1
            while k * RETREAT_SAMPLE_M < d - REACH_TOLERANCE:
                c = (xy[0] + ux * k * RETREAT_SAMPLE_M / d, xy[1] + uy * k * RETREAT_SAMPLE_M / d)
                if k * RETREAT_SAMPLE_M >= REACH_TOLERANCE and all(math.dist(c, r[:2]) >= clear for r in near.values()):
                    q, partial = c, True
                    break
                k += 1
            if not self._retreat_from:
                # 돌아선 횟수는 처음 물러날 때만 센다 (더 물러나는 것은 같은 돌아서기다. 노드 "돌아선다" 로그가 부풀지 않게)
                self._retreat_pi = self._pi
                self.turn_backs += 1
            self._detour = self._goal = q
            self._retreat_j, self._retreat_partial = j, partial
            self._retreat_from = tuple(sorted(set(self._retreat_from) | set(near)))
            self._passing = ()
            self._stuck_since = None
            return True
        return False

    def _try_detour(self, xy: Point, robots: Mapping[str, RobotState], target: Point,
                    blockers: Mapping[str, RobotState], t: Optional[float]) -> bool:
        """robot_detour: 막은 로봇이 다 멈춰 있고 ROBOT_DETOUR_S 넘게 기다렸으면 로봇 옆 경유점으로 돌아간다 (True)."""
        if t is None or any(r[3] > ROBOT_STOPPED_V for r in blockers.values()):
            self._inway_since = None
            return False
        if self._inway_since is None:
            self._inway_since = t
        if t - self._inway_since < ROBOT_DETOUR_S:
            return False
        dx, dy = target[0] - xy[0], target[1] - xy[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return False
        nx, ny = -dy / d, dx / d
        best = None
        for r in blockers.values():
            for side in (-1.0, 1.0):          # 오른쪽 먼저 (같으면 오른쪽)
                for off in ROBOT_PASS_M:
                    w = (r[0] + side * nx * off, r[1] + side * ny * off)
                    if any(min(_segment_point_distance(xy, w, q[:2]), _segment_point_distance(w, target, q[:2]))
                           < ROBOT_CLEAR_M for q in robots.values()):
                        continue
                    if self._side_clear is not None and not (self._side_clear(xy, w) and self._side_clear(w, target)):
                        continue
                    length = math.dist(xy, w) + math.dist(w, target)
                    if best is None or length < best[0] - 1e-6:
                        best = (length, w)
        if best is None:
            self._inway_since = t          # 돌아갈 길이 없다: 다시 기다렸다 본다
            return False
        self._pi = self._retreat_pi
        self._detour = self._goal = best[1]
        self._retreat_from = ()
        self._around = tuple(sorted(blockers))
        self._inway_since = None
        self.robot_detours += 1
        return True

    def _make_way(self, xy: Point, robots: Mapping[str, RobotState],
                  t: Optional[float] = None) -> Optional[Tuple[float, float]]:
        """keep_away_m 안에서 움직이는 로봇의 앞쪽·옆이면 그 로봇 진행선에서 옆으로 비키는 속도 (아니면 None).
        여럿이면 가장 가까운 로봇을 피한다. 로봇 뒤쪽(로봇이 멀어지는 중)은 비키지 않는다.
        비키기 시작한 자리에서 MAKE_WAY_M까지만 간다: 다 갔으면 (0, 0)으로 서서 로봇을 보낸다. 기준점은 모든 로봇이
        keep_away_m 밖으로 나가야 지운다 (로봇이 잠깐 멈췄다 가도 다시 MAKE_WAY_M을 더 가지 않게).
        side_clear가 있고 비킬 쪽이 막혔으면(테이블·벽) 비키지 않고 (0, 0)으로 선다."""
        near = None
        close = False
        for name, (rx, ry, yaw, speed) in robots.items():
            ox, oy = xy[0] - rx, xy[1] - ry
            d = math.hypot(ox, oy)
            close = close or d < self.keep_away_m
            # 구석에서 옆으로 지나가는 로봇(_passing)에는 비키지 않는다: 비키면 지나가던 길에서 밀려 차체 쪽으로 간다
            if d >= self.keep_away_m or speed < STOPPED_SPEED or name in self._passing:
                continue
            hx, hy = math.cos(yaw), math.sin(yaw)
            if ox * hx + oy * hy <= -MAKE_WAY_BEHIND * d:
                continue
            if near is None or d < near[0]:
                near = (d, ox, oy, hx, hy)
        if not close:
            self._way_from = None
        if near is None or not self._heeds(t, None):
            return None
        if self._way_from is None:
            self._way_from = xy
        elif math.dist(xy, self._way_from) >= MAKE_WAY_M:
            return 0.0, 0.0
        _, ox, oy, hx, hy = near
        nx, ny = -hy, hx                     # 진행 방향의 왼쪽
        if ox * nx + oy * ny < 0:            # 손님이 오른쪽이면 오른쪽으로
            nx, ny = -nx, -ny
        if self._side_clear is not None and not self._side_clear(
                xy, (xy[0] + MAKE_WAY_LOOK_M * nx, xy[1] + MAKE_WAY_LOOK_M * ny)):
            return 0.0, 0.0
        return EVADE_SPEED * nx, EVADE_SPEED * ny

    def _must_wait(self, xy: Point, robots: Mapping[str, RobotState], t: Optional[float]) -> bool:
        """길을 막은 로봇 때문에 서야 하면 True (self.waiting도 같은 값).

        새로 설지는 YIELD_DISTANCE 앞까지, 그 로봇이 멈춰 있을 때만 정한다. 서 있을 때는 이번 구간 끝까지 보고
        로봇이 움직여도 길에서 비킬 때까지 기다린다. 0.5 m만 보면 옆으로 조금 비킨 로봇을 비켰다고 보고 걷기
        시작해, 아직 길 위에서 움직이는 로봇에 걸어 들어간다. 막은 로봇이 YIELD_PATIENCE_S 동안 계속 멈춰
        있으면 돌아서고 False.
        """
        dx, dy = self._goal[0] - xy[0], self._goal[1] - xy[1]
        d = math.hypot(dx, dy)
        reach = d if self.waiting else min(YIELD_DISTANCE, d)
        blocking = [state for name, state in robots.items()
                    if name in self.yield_to
                    and blocks_path(xy, (dx / d, dy / d), reach, state, self.radius + YIELD_SIDE_MARGIN,
                                    self.robot_half)]
        if self.progress_m is not None:
            return self._must_wait_progress(xy, blocking, robots, t)
        all_stopped = all(speed < STOPPED_SPEED for *_, speed in blocking)
        if not self.waiting:
            self.waiting = bool(blocking) and any(speed < STOPPED_SPEED for *_, speed in blocking)
            self._stuck_since = t if self.waiting and all_stopped else None
        elif not blocking:
            self.waiting = False
        elif not all_stopped:
            self._stuck_since = None
        elif self._stuck_since is None:
            self._stuck_since = t
        elif t is not None and t - self._stuck_since >= self.patience_s and self._heeds(t, self._stuck_since):
            self._turn_back(xy, robots)
            self.waiting = False
        return self.waiting

    def _must_wait_progress(self, xy: Point, blocking, robots: Mapping[str, RobotState], t: Optional[float]) -> bool:
        """yield_progress_m을 줬을 때: 막은 로봇이 progress_m도 못 움직인 채 patience_s가 지나면 돌아선다."""
        here = [(x, y) for x, y, *_ in blocking]
        if not self.waiting:
            self.waiting = bool(blocking) and any(speed < STOPPED_SPEED for *_, speed in blocking)
            self._stuck_since, self._anchor = (t, here) if self.waiting else (None, None)
            return self.waiting
        if not blocking:
            self.waiting, self._stuck_since, self._anchor = False, None, None
            return False
        moved = self._anchor is None or len(here) != len(self._anchor) or any(
            math.dist(a, b) >= self.progress_m for a, b in zip(sorted(here), sorted(self._anchor)))
        if moved or self._stuck_since is None:
            self._stuck_since, self._anchor = t, here
        elif t is not None and t - self._stuck_since >= self.patience_s and self._heeds(t, self._stuck_since):
            self._turn_back(xy, robots)
            self.waiting, self._anchor = False, None
        return self.waiting

    def _peer_wait(self, xy: Point, goal: Point, peers: Sequence[Point], t: Optional[float]) -> bool:
        """goal 쪽 앞길에 다른 손님이 있으면 True (self.peer_waiting도 같은 값).
        _peer_patience 넘게 막히면 돌아서고 False (stand는 돌아서지 않고 막힌 동안 그냥 지나간다)."""
        if not peer_ahead(xy, goal, peers):
            self.peer_waiting, self._peer_since, self._peer_pass = False, None, False
            return False
        if self._peer_pass:
            return False
        if not self.peer_waiting:
            self.peer_waiting, self._peer_since = True, t
            self._peer_patience = PEER_PATIENCE_S * self._rng.uniform(0.5, 1.5)
            return True
        if t is None or self._peer_since is None or t - self._peer_since < self._peer_patience:
            return True
        self.peer_waiting, self._peer_since = False, None
        if self.pattern == 'stand':
            self._peer_pass = True
        elif self.pattern == 'routine' and (self._peer_blocks >= 1 or self.dwelling):
            # 두 번째로 막혔다 (또는 머물던 자리로 돌아가는 중): 물러서지 않고 지나간다
            self._peer_pass = True
        elif self.pattern == 'routine':
            self._peer_blocks += 1
            self.peer_turn_backs += 1
            self._turn_back()
        else:
            self.peer_turn_backs += 1
            self._turn_back()
        return False

    # ---------------------------------------------------------------- routine: 정해진 일과
    @property
    def seated(self) -> bool:
        """routine: 의자에 앉아 머무는 중 (겉모습용, guest_facing)."""
        return self.dwelling and self._seated

    @property
    def seat(self) -> Optional[Point]:
        """routine: 앉아 머무는 중이면 그 의자 자리(그 단계 마지막 경유점), 아니면 None (seat_hold)."""
        return self._home if self.seated else None

    @property
    def step_name(self) -> str:
        return self._steps[self.step_index]['name'] if self._steps else ''

    def _routine_step(self, xy: Point, robots: Mapping[str, RobotState], peers: Sequence[Point],
                      t: Optional[float]) -> Tuple[float, float]:
        if self.dwelling:
            v = self._dwell(xy, robots, peers, t)
            if v is not None:
                return v
        st = self._steps[self.step_index]
        path = st['path']
        if self._leg_start is None:
            self._leg_start = xy
        if self._detour is not None and math.dist(xy, self._detour) < REACH_TOLERANCE:
            if self._retreat_from:
                # 물러나기가 먼저다: 물러난 로봇이 아직 가까우면 한 칸 더 물러나고, 더 갈 데가 없으면 서서 기다린다
                gone = {n: r for n, r in robots.items() if n in self._retreat_from}
                # 다시 갈 길: 지금 자리 → 물러난 경유점 다음 ~ 막혔던 경유점의 앞 RESUME_AHEAD_M. 로봇이 그 길에서
                # keep_away_m 안이면 (서 있는 로봇 앞으로 다시 걸어가 또 서지 않게) 기다린다. 로봇이 지나가면 다시 간다
                ahead = _path_head([xy] + path[self._retreat_j + 1:self._retreat_pi + 1], RESUME_AHEAD_M)
                in_way = any(min(_segment_point_distance(a, b, r[:2]) for a, b in zip(ahead, ahead[1:]))
                             < self.keep_away_m for r in gone.values())
                if self._retreat(xy, gone, self.keep_away_m + KEEP_AWAY_CLEAR_M):
                    self._inway_since = None
                elif in_way:
                    if self.robot_detour and self._try_detour(xy, robots, path[self._retreat_pi], gone, t):
                        return _toward(xy, self._goal, self.speed)
                    return 0.0, 0.0
                else:
                    self._pi = self._retreat_j + 1
                    self._detour, self._retreat_from = None, ()
            else:
                self._detour = None
        while self._detour is None and math.dist(xy, path[self._pi]) < REACH_TOLERANCE:
            self._peer_blocks = 0
            if self._pi + 1 < len(path):
                self._pi += 1
                continue
            # 이번 단계 자리에 왔다: 머문다
            self.dwelling = True
            self._home = path[-1]
            self.evade_dirs = st['evade_dirs']
            self._seated = bool(st.get('seated', False))
            self._dwell_until = None if t is None else t + self._rng.uniform(*st['wait_s'])
            self.speed = self._new_speed()
            return 0.0, 0.0
        self._goal = self._detour if self._detour is not None else path[self._pi]
        if self.keep_away_m > 0 and self._keep_away(xy, robots, t):
            return 0.0, 0.0
        way = self._make_way(xy, robots, t) if self.keep_away_m > 0 else None
        self.giving_way = way is not None
        if way is not None:
            return way
        if self.yield_to and self._must_wait(xy, robots, t):
            return 0.0, 0.0
        if self.peer_steer:
            if self._detour is None and self._pi + 1 < len(path) and math.dist(xy, path[self._pi]) < 1.0 \
                    and any(math.dist(p, path[self._pi]) < PEER_SPOT_M for p in peers) \
                    and (self._side_clear is None or self._side_clear(xy, path[self._pi + 1])):
                # 다른 손님이 서 있는 중간 경유점: 그 점을 밟으러 들어가지 않고 다음 경유점으로 간다
                self._pi += 1
                self._goal = path[self._pi]
            final = path[-1] if self._detour is None and self._pi == len(path) - 1 else None
            return self._peer_steer_step(xy, self._goal, peers, t, final, robots=robots)
        if self._peer_wait(xy, self._goal, peers, t):
            return 0.0, 0.0
        return _toward(xy, self._goal, self.speed)

    def _peer_velocities(self, peers: Sequence[Point], t: Optional[float]) -> List[Tuple[float, float]]:
        """손님마다 지난 주기 가장 가까운 자리에서 어림한 속도 (처음이거나 못 찾으면 0)."""
        prev, self._peer_seen = self._peer_seen, (t, list(peers))
        if prev is None or t is None or prev[0] is None or not 0.0 < t - prev[0] < 0.5:
            return [(0.0, 0.0)] * len(peers)
        dt = t - prev[0]
        out = []
        for p in peers:
            q = min(prev[1], key=lambda q: math.dist(p, q), default=None)
            if q is None or math.dist(p, q) > 1.5 * dt + 0.02:     # 사람 걸음(최대 1.5 m/s)보다 멀면 다른 손님
                out.append((0.0, 0.0))
            else:
                out.append(((p[0] - q[0]) / dt, (p[1] - q[1]) / dt))
        return out

    def _peer_steer_step(self, xy: Point, goal: Point, peers: Sequence[Point],
                         t: Optional[float], final: Optional[Point] = None,
                         speed: Optional[float] = None,
                         robots: Optional[Mapping[str, RobotState]] = None) -> Tuple[float, float]:
        """peer_steer: goal로 걷되 다른 손님과 몸이 닿지 않게 방향·속도를 고른다 (사람 걷기 모델: 속도 후보 고르기).
        후보(진행 방향 ±60°, 속도 1·0.7·0.4배)마다 PEER_PREDICT_S 앞까지 손님들(지금 속도로 간다고 보고)과 가장 가까워지는
        거리를 재어, PEER_BODY_M 안으로 새로 들어가는 후보는 버리고 나머지를 비용(목표 쪽 진행 + 간격 PEER_COMFORT_M 모자람
        + 마주 오는 손님이 있을 때 왼쪽으로 틀기 + 지난 방향에서 바뀐 정도)으로 고른다. 지도 막힌 쪽으로는 안 튼다.
        다 막히거나 서서 보내는 것이 낫거나 줄을 서면 서서 기다리고, 참을성이 다하면 옆으로 비켜 준다 (_peer_stuck, 돌아서지 않는다).
        final: 이번 단계 머물 자리로 가는 마지막 구간이면 그 자리. 다른 손님이 그 자리에 있으면 뒤에서 기다린다 (줄 서기)."""
        vels = self._peer_velocities(peers, t)
        dx, dy = goal[0] - xy[0], goal[1] - xy[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return 0.0, 0.0
        ux, uy = dx / d, dy / d
        close = [(p, v) for p, v in zip(peers, vels) if math.dist(p, xy) < PEER_CONSIDER_M]
        near_r = [r for r in (robots or {}).values() if math.hypot(r[0] - xy[0], r[1] - xy[1]) < PEER_CONSIDER_M + 1.0]
        self._near_robots = near_r
        if self._room_until is not None:
            if t is not None and t < self._room_until and self._room_ok(xy, self._room_v, close) \
                    and _robot_ok(xy, self._room_v, self._room_until - t, near_r):
                return self._room_v
            self._room_until = None
        if final is not None and math.dist(xy, final) < PEER_STEER_LOOK_M + PEER_GAP_M \
                and any(math.dist(p, final) < min(PEER_SPOT_M, math.dist(xy, final) - 0.05) for p, _ in close) \
                and min(math.dist(xy, p) for p, _ in close) < PEER_GAP_M + 0.15:
            # 머물 자리(반납대·정수대·키오스크 앞)에 먼저 온(나보다 자리에 가까운) 손님이 있다: 그 뒤에 서서 차례를 기다린다
            # 줄은 비켜 주지 않는다 (앞 손님이 떠날 때까지 서서 기다림: 실제 줄 서기)
            self.peer_steering, self._steer_h, self.peer_waiting = False, None, True
            return 0.0, 0.0
        if not close:
            self.peer_steering = False
            self.peer_waiting, self._peer_since, self._peer_pass = False, None, False
            self._steer_h = None
            return _toward(xy, goal, speed or self.speed)
        if self.peer_waiting and self._peer_since is not None and t is not None and t - self._peer_since < PEER_HOLD_S:
            return 0.0, 0.0
        recent_go = self._peer_go is not None and t is not None and t - self._peer_go < PEER_HOLD_S
        base = math.atan2(uy, ux)
        oncoming = any((v[0] * ux + v[1] * uy) < -0.1 and ((p[0] - xy[0]) * ux + (p[1] - xy[1]) * uy) > 0.0
                       for p, v in close)
        # 교차: 내 오른쪽에서 내 길을 가로질러 오는 손님이 있으면 내가 양보한다 (둘이 똑같이 피해 나란히 붙는 것을 깬다)
        yield_right = any(math.dist(p, xy) < 2.0 and ((p[0] - xy[0]) * ux + (p[1] - xy[1]) * uy) > -0.2
                          and (ux * (p[1] - xy[1]) - uy * (p[0] - xy[0])) < -0.1
                          and (ux * v[1] - uy * v[0]) > 0.1 for p, v in close)
        speed = min(speed or self.speed, d / 0.1)
        now_d = {i: math.dist(p, xy) for i, (p, _) in enumerate(close)}
        best = None
        for dh in PEER_HEADINGS:
            h = base + dh
            hx, hy = math.cos(h), math.sin(h)
            if dh and self._side_clear is not None and not self._side_clear(xy, (xy[0] + 0.6 * hx, xy[1] + 0.6 * hy)):
                continue
            for f in ((1.0, 0.7, 0.4, 0.0) if dh == 0 else (1.0, 0.7, 0.4)):
                vx, vy = speed * f * hx, speed * f * hy
                dmin, bad = PEER_CONSIDER_M, False
                for i, (p, v) in enumerate(close):
                    rx, ry, wx, wy = p[0] - xy[0], p[1] - xy[1], v[0] - vx, v[1] - vy
                    for k in range(1, PEER_PREDICT_N + 1):
                        tau = k * PEER_PREDICT_S / PEER_PREDICT_N
                        dd = math.hypot(rx + wx * tau, ry + wy * tau)
                        dmin = min(dmin, dd)
                        if dd < PEER_BODY_M and dd < now_d[i] - 0.01:
                            bad = True          # 몸이 닿을 만큼 새로 가까워진다
                            break
                    if bad:
                        break
                if bad or (f > 0.0 and not _robot_ok(xy, (vx, vy), PEER_PREDICT_S, near_r)):
                    continue
                cost = 1.0 - f * math.cos(dh)
                if self.peer_waiting and f > 0.0:
                    cost += PEER_START_W          # 서 있다 다시 걷기: 조금 더 나아야 걷는다 (서기·걷기 떨림 막기)
                if recent_go and f == 0.0:
                    cost += 2 * PEER_START_W      # 막 다시 걸었다: 곧바로 또 서지 않는다
                cost += PEER_COMFORT_W * max(0.0, PEER_COMFORT_M - dmin)
                if oncoming and dh > 0:
                    cost += PEER_RIGHT_W          # 마주 오면 오른쪽으로 (왼쪽 틀기에 벌점)
                if yield_right:
                    cost += PEER_YIELD_W * f      # 오른쪽에서 가로질러 오는 손님: 서거나 늦춰 먼저 보낸다
                if self._steer_h is not None:
                    cost += PEER_TURN_W * abs(_wrap(h - self._steer_h))
                if best is None or cost < best[0]:
                    best = (cost, vx, vy, h, dh)
        if best is not None and best[1] == best[2] == 0.0:
            # 서서 보내는 것이 가장 낫다 (교차로에서 먼저 오는 손님, 좁은 곳에서 마주 오는 손님)
            return self._peer_stuck(xy, (ux, uy), close, t, 1.0)
        if best is not None:
            self._steer_h = best[3]
            self.peer_steering = abs(best[4]) > 1e-6 or best[1] ** 2 + best[2] ** 2 < (0.99 * speed) ** 2
            if self.peer_waiting:
                self._peer_go = t
            self.peer_waiting, self._peer_since, self._peer_pass = False, None, False
            return best[1], best[2]
        # 어느 쪽으로도 닿지 않고는 못 간다
        return self._peer_stuck(xy, (ux, uy), close, t, 1.0)

    def _peer_stuck(self, xy: Point, u: Tuple[float, float], close, t: Optional[float],
                    scale: float) -> Tuple[float, float]:
        """다른 손님 때문에 선다. 참을성(PEER_PATIENCE_S × 무작위 0.5~1.5 × scale)이 다하면 옆으로 비켜 준다
        (_room_v, PEER_ROOM_S 동안). 비킬 곳이 없으면 시계를 다시 시작해 다시 기다린다 (상대가 먼저 비킨다)."""
        self.peer_steering, self._steer_h = False, None
        if not self.peer_waiting or self._peer_since is None:
            self.peer_waiting, self._peer_since = True, t
            self._peer_patience = PEER_PATIENCE_S * self._rng.uniform(0.5, 1.5) * scale
            return 0.0, 0.0
        if t is None or t - self._peer_since < self._peer_patience:
            return 0.0, 0.0
        self._peer_since = t
        base = math.atan2(u[1], u[0])
        best = None
        back = self._room_fails >= 2
        dur = PEER_BACK_S if back else PEER_ROOM_S
        for dh in (PEER_BACK_HEADINGS if back else PEER_ROOM_HEADINGS):
            h = base + dh
            v = (0.4 * self.speed * math.cos(h), 0.4 * self.speed * math.sin(h))
            if self._side_clear is not None and not self._side_clear(xy, (xy[0] + 0.6 * math.cos(h),
                                                                          xy[1] + 0.6 * math.sin(h))):
                continue
            if not self._room_ok(xy, v, close) or not _robot_ok(xy, v, dur, self._near_robots):
                continue
            gain = min(math.dist((xy[0] + v[0] * dur, xy[1] + v[1] * dur),
                                 (p[0] + pv[0] * dur, p[1] + pv[1] * dur)) for p, pv in close)
            if best is None or gain > best[0] + 1e-6:
                best = (gain, v)
        if best is None:
            self._room_fails += 1
            return 0.0, 0.0
        self._room_fails = 0
        self.peer_waiting, self._peer_since = False, None
        self.peer_room_gives += 1
        if back:
            self.peer_turn_backs += 1
        self._room_until, self._room_v = t + dur, best[1]
        return best[1]

    @staticmethod
    def _room_ok(xy: Point, v: Tuple[float, float], close) -> bool:
        """v로 PEER_ROOM_S 걷는 동안 어느 손님과도 몸(PEER_BODY_M) 안으로 새로 들어가지 않는다."""
        for p, pv in close:
            now = math.dist(p, xy)
            for k in range(1, 6):
                tau = k * PEER_ROOM_S / 5
                dd = math.hypot(p[0] + pv[0] * tau - xy[0] - v[0] * tau, p[1] + pv[1] * tau - xy[1] - v[1] * tau)
                if dd < PEER_BODY_M and dd < now - 0.01:
                    return False
        return True

    def _dwell(self, xy: Point, robots: Mapping[str, RobotState], peers: Sequence[Point],
               t: Optional[float]) -> Optional[Tuple[float, float]]:
        """머무는 중의 속도. 다 머물렀으면 다음 단계로 넘기고 None (그 단계 첫 경유점으로 걷기 시작)."""
        # 의자에 앉은 손님은 로봇이 와도 일어나 비키지 않는다 (12/3 v3, 앉은 손님 = 가구)
        seen = None if self._seated else self._threat(xy, robots)
        threat = self._held(seen, t)
        if seen is not None and threat is None and self.returning:
            return 0.0, 0.0      # 안 비키는 손님: 제자리로 돌아가던 길에 로봇이 오면 그 자리에 선다 (걸어 들어가지 않음)
        if threat is not None:
            if self._evade_goal is None or (math.dist(xy, threat[:2]) < EVADE_CLOSE_M + 0.2
                                            and _lateral(threat, xy) < EVADE_CLEAR_M):
                self._evade_goal = self._pick_evade(xy, threat, peers)
                self.evading, self.returning = True, False
                self.evades += 1
        elif self.evading and all(math.dist(xy, r[:2]) > EVADE_RELEASE_M for r in robots.values()):
            self.evading, self.returning, self._evade_goal = False, True, None
        if self.evading:
            return _toward(xy, self._evade_goal, self._evade_speed)
        if self.returning:
            if math.dist(xy, self._home) > REACH_TOLERANCE:
                if self.peer_steer:
                    # 비켰다 돌아오는 길: 그 사이 다른 손님이 이 자리에 들어왔으면 뒤에서 기다린다 (걸어 들어가지 않는다)
                    return self._peer_steer_step(xy, self._home, peers, t, self._home, EVADE_SPEED, robots=robots)
                if self._peer_wait(xy, self._home, peers, t):
                    return 0.0, 0.0
                return _toward(xy, self._home, EVADE_SPEED)
            self.returning = False
        if t is not None and self._dwell_until is not None and t < self._dwell_until:
            return 0.0, 0.0
        # 다음 단계
        self.dwelling, self._dwell_until = False, None
        self.peer_waiting, self._peer_since, self._peer_pass = False, None, False
        nxt = self.step_index + 1
        self.step_index = nxt if nxt < len(self._steps) else self._loop_from
        self._pi, self._leg_start, self._detour, self._peer_blocks = 0, None, None, 0
        self._retreat_from = ()
        return None

    # ---------------------------------------------------------------- stand: 서 있다가 로봇이 오면 비킨다
    def _stand_step(self, xy: Point, robots: Mapping[str, RobotState], peers: Sequence[Point],
                    t: Optional[float]) -> Tuple[float, float]:
        seen = self._threat(xy, robots)
        threat = self._held(seen, t)
        if seen is not None and threat is None:
            return 0.0, 0.0      # 안 비키는 손님: 왕복을 멈추고 그 자리에 선다 (로봇 쪽으로 걷지 않음)
        if threat is not None:
            # 아직 안 비켰거나, 비킨 자리가 로봇 진행선 안이라 로봇이 다시 가까이 오면 지금 자리에서 한 번 더 비킨다
            if self._evade_goal is None or (math.dist(xy, threat[:2]) < EVADE_CLOSE_M + 0.2
                                            and _lateral(threat, xy) < EVADE_CLEAR_M):
                self._evade_goal = self._pick_evade(xy, threat, peers)
                self.evading, self.returning = True, False
                self.evades += 1
        elif self.evading and all(math.dist(xy, r[:2]) > EVADE_RELEASE_M for r in robots.values()):
            self.evading, self.returning, self._evade_goal = False, True, None
        if self.evading:
            return _toward(xy, self._evade_goal, self._evade_speed)
        if self.returning:
            if math.dist(xy, self._home) > 0.03:
                # 로봇을 피하는 중이 아니니 앞에 손님이 있으면 기다린다
                if self._peer_wait(xy, self._home, peers, t):
                    return 0.0, 0.0
                return _toward(xy, self._home, EVADE_SPEED)
            self.returning = False
            self.peer_waiting, self._peer_since, self._peer_pass = False, None, False
        # 제자리 왕복 (straight와 같은 두 점)
        while math.dist(xy, self._goal) < REACH_TOLERANCE:
            self._advance()
        return _toward(xy, self._goal, self.speed)

    def _held(self, threat: Optional[RobotState], t: Optional[float]) -> Optional[RobotState]:
        """yield_on: 다가온 로봇에 아직 안 비키면 None (그 자리에 버틴다). 이미 비키는 중이면 그대로 둔다."""
        if threat is None:
            # 로봇 방향이 띠 경계에서 흔들려 잠깐 안 보여도 버티기 시계는 이어 간다 (HOLD_GAP_S 넘게 없어야 끝)
            if self._hold_since is not None and (t is None or self._hold_last is None
                                                 or t - self._hold_last > HOLD_GAP_S):
                self._hold_since = None
            return None
        self._hold_last = t
        if self.evading:
            self._hold_since = None      # 비키는 중: 다음 버티기는 새로 센다
            return threat
        if self._hold_since is None:
            self._hold_since = t
        return threat if self._heeds(t, self._hold_since) else None

    def _threat(self, xy: Point, robots: Mapping[str, RobotState]) -> Optional[RobotState]:
        """비켜야 할 가장 가까운 로봇 (없으면 None)."""
        best = None
        for state in robots.values():
            d = math.dist(xy, state[:2])
            c, s = math.cos(state[2]), math.sin(state[2])
            ahead = c * (xy[0] - state[0]) + s * (xy[1] - state[1])
            on_lane = d < EVADE_TRIGGER_M and ahead > -0.3 and _lateral(state, xy) < EVADE_LANE_M
            if (on_lane or d < EVADE_CLOSE_M) and (best is None or d < math.dist(xy, best[:2])):
                best = state
        return best

    def _pick_evade(self, xy: Point, robot: RobotState, peers: Sequence[Point] = ()) -> Point:
        """evade_dirs(없으면 로봇 진행 방향의 양옆) 중 비킨 자리가 로봇 진행선에서 가장 먼 쪽.
        어느 쪽도 EVADE_CLEAR_M을 못 넘으면(좁은 통로) 로봇에서 멀어지는 쪽으로 간다.
        다른 손님 PEER_GAP_M 안인 자리는 빈 자리가 하나라도 있으면 고르지 않는다."""
        c, s = math.cos(robot[2]), math.sin(robot[2])
        perps = [(-s, c), (s, -c)]
        # 다시 비킬 때(좁은 통로에서 앞으로 밀려난 뒤)는 제자리 기준 evade_dirs에 더해 로봇 양옆도 본다 (통로 교차점)
        dirs = (self.evade_dirs or perps) + (perps if self.evading else [])
        base = self._home if not self.evading else xy
        self._evade_speed = EVADE_SPEED
        cands = [(base[0] + self.evade_m * dx, base[1] + self.evade_m * dy) for dx, dy in dirs]
        lateral = max(_free_of(cands, peers), key=lambda p: (_lateral(robot, p), math.dist(p, robot[:2])))
        if _lateral(robot, lateral) >= EVADE_CLEAR_M:
            return lateral
        # 옆으로 틀 데가 없다 (좁은 통로): 로봇보다 빨리 EVADE_FLEE_M 앞으로 가서 통로를 빠져나간다
        self._evade_speed = EVADE_FLEE_SPEED
        far = _free_of([(base[0] + EVADE_FLEE_M * dx, base[1] + EVADE_FLEE_M * dy) for dx, dy in dirs], peers)
        return max(far, key=lambda p: math.dist(p, robot[:2]))

    def _turn_back(self, xy: Optional[Point] = None, robots: Optional[Mapping[str, RobotState]] = None) -> None:
        """온 쪽으로 돌아선다 (random은 새 목표점, yield_progress_m이면 로봇이 막지 않는 쪽으로)."""
        self.turn_backs += 1
        self._stuck_since = None
        self._passing = ()      # 지나가다 다른 손님·멈춘 로봇에 막혀 돌아서면 지나가기를 끝낸다 (새 목표는 다시 본다)
        if self.pattern == 'routine':
            # 직전 경유점(첫 경유점이면 떠나온 자리)으로 물러난다. 거기 닿으면 다시 원래 경유점으로 간다
            back = self._steps[self.step_index]['path'][self._pi - 1] if self._pi > 0 else self._leg_start
            if back is not None:
                self._detour = back
                self._goal = back
            return
        if self.pattern == 'random':
            self._goal = self._random_goal()
            if self.progress_m is not None and xy is not None and robots:
                for _ in range(20):
                    if not self._goal_blocked(xy, self._goal, robots):
                        break
                    self._goal = self._random_goal()
            return
        self._dir = -self._dir
        self._index += self._dir
        self._goal = self.path[self._index]

    def _advance(self) -> None:
        self._passing = ()
        if self.pattern == 'random':
            self._goal = self._random_goal()
            self.speed = self._new_speed()
            return
        nxt = self._index + self._dir
        if not 0 <= nxt < len(self.path) and self.once:
            self.finished = True     # 한 번만 걷는다: 끝에 닿은 자리에 선다
            return
        if not 0 <= nxt < len(self.path):
            # 끝에 닿았다: 방향을 바꾸고 이번 왕복 구간의 속도를 새로 뽑는다
            self._dir = -self._dir
            nxt = self._index + self._dir
            self.speed = self._new_speed()
        self._index = nxt
        self._goal = self.path[nxt]

    def _triggered(self, robots: Mapping[str, RobotState]) -> bool:
        name, point, within = self.start_trigger
        state = robots.get(name)
        return state is not None and math.dist(state[:2], point) <= within

    def _goal_blocked(self, xy: Point, goal: Point, robots: Mapping[str, RobotState]) -> bool:
        dx, dy = goal[0] - xy[0], goal[1] - xy[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return False
        return any(blocks_path(xy, (dx / d, dy / d), d, state, self.radius + YIELD_SIDE_MARGIN, self.robot_half)
                   for name, state in robots.items() if name in self.yield_to)

    def _random_goal(self) -> Point:
        x0, x1, y0, y1 = self.area
        return self._rng.uniform(x0, x1), self._rng.uniform(y0, y1)

    def _new_speed(self) -> float:
        return self._rng.uniform(*self.speed_range)


def parse_yield_overrides(text: str) -> dict:
    """'routine_03=announce,routine_07=never:120' → {id: {'yield_on': …, 'stubborn_s': …}} (운용 판에서 손님 파일을
    고치지 않고 몇 명만 안 비키는 손님으로 바꾼다). 빈 문자열이면 {}."""
    out = {}
    for item in (text or '').split(','):
        item = item.strip()
        if not item:
            continue
        oid, sep, rest = item.partition('=')
        mode, _, stubborn = rest.partition(':')
        if not sep or not oid.strip() or mode.strip() not in YIELD_ON:
            raise ValueError(f'손님 비키기 설정은 id=patience|announce|never[:stubborn_s]: {item!r}')
        o = {'yield_on': mode.strip()}
        if stubborn.strip():
            o['stubborn_s'] = float(stubborn)
        out[oid.strip()] = o
    return out


def _parse_steps(spec: dict) -> List[dict]:
    steps = spec.get('steps') or []
    if not steps:
        raise ValueError(f'{spec["id"]}: routine은 steps가 1개 이상 필요하다')
    out = []
    for i, st in enumerate(steps):
        path = [(float(p[0]), float(p[1])) for p in st.get('path') or []]
        lo, hi = st.get('wait_s', [0.0, 0.0])
        if not path or not 0 <= float(lo) <= float(hi):
            raise ValueError(f'{spec["id"]}: steps[{i}]에 path가 없거나 wait_s가 잘못됐다: {st!r}')
        dirs = []
        for d in st.get('evade_dirs') or []:
            n = math.hypot(float(d[0]), float(d[1]))
            if n <= 0:
                raise ValueError(f'{spec["id"]}: steps[{i}] evade_dirs에 0 벡터가 있다')
            dirs.append((float(d[0]) / n, float(d[1]) / n))
        out.append({'name': str(st.get('name', i)), 'path': path, 'wait_s': (float(lo), float(hi)),
                    'evade_dirs': dirs, 'seated': bool(st.get('seated', False))})
    return out


def _parse_trigger(oid: str, spec) -> Optional[Tuple[str, Point, float]]:
    """start_trigger {robot, x, y, within_m} → (로봇 이름, (x, y), within_m). 없으면 None."""
    if spec is None:
        return None
    keys = {'robot', 'x', 'y', 'within_m'}
    if not isinstance(spec, dict) or set(spec) != keys:
        raise ValueError(f'{oid}: start_trigger는 {sorted(keys)} 네 키를 가진 사전이어야 한다: {spec!r}')
    if not isinstance(spec['robot'], str) or not spec['robot']:
        raise ValueError(f'{oid}: start_trigger.robot은 로봇 네임스페이스여야 한다: {spec["robot"]!r}')
    within = float(spec['within_m'])
    if not within > 0:
        raise ValueError(f'{oid}: start_trigger.within_m은 양수여야 한다: {within}')
    return spec['robot'], (float(spec['x']), float(spec['y'])), within


def _robot_ok(xy: Point, v: Tuple[float, float], dur: float, robots: Sequence[RobotState]) -> bool:
    """v로 dur 동안 걸을 때 어느 로봇(지금 방향·속력으로 간다고 봄)과도 중심 거리 PEER_ROBOT_M 안으로 새로 들어가지 않는다.
    이미 그 안에 있으면 더 가까워지지만 않으면 된다 (멀어지는 걸음은 허락)."""
    for r in robots:
        rvx, rvy = r[3] * math.cos(r[2]), r[3] * math.sin(r[2])
        now = math.hypot(r[0] - xy[0], r[1] - xy[1])
        for k in range(1, 6):
            tau = k * max(dur, 0.0) / 5
            dd = math.hypot(r[0] + rvx * tau - xy[0] - v[0] * tau, r[1] + rvy * tau - xy[1] - v[1] * tau)
            if dd < PEER_ROBOT_M and dd < now - 0.01:
                return False
    return True


def peer_ahead(xy: Point, goal: Point, peers: Sequence[Point]) -> bool:
    """xy에서 goal 쪽으로 걸을 때 PEER_AHEAD_M 앞, 진행선 옆 PEER_GAP_M 안에 다른 손님이 있는지.
    그 손님이 goal보다 PEER_GAP_M 넘게 뒤면(그 앞에서 멈출 거면) 막히지 않은 것으로 본다."""
    dx, dy = goal[0] - xy[0], goal[1] - xy[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return False
    ux, uy = dx / d, dy / d
    for px, py in peers:
        rx, ry = px - xy[0], py - xy[1]
        ahead = rx * ux + ry * uy
        if 0.0 < ahead < min(PEER_AHEAD_M, d + PEER_GAP_M) and abs(rx * uy - ry * ux) < PEER_GAP_M:
            return True
    return False


def _free_of(cands: List[Point], peers: Sequence[Point]) -> List[Point]:
    """다른 손님 PEER_GAP_M 안인 후보를 뺀다. 다 빠지면 그대로 돌려준다."""
    free = [p for p in cands if all(math.dist(p, q) >= PEER_GAP_M for q in peers)]
    return free or cands


def _lateral(robot: RobotState, p: Point) -> float:
    """점 p가 로봇 진행선(로봇 중심을 지나 yaw 방향 직선)에서 떨어진 거리 [m]."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    return abs(-s * (p[0] - robot[0]) + c * (p[1] - robot[1]))


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def ux_uy(goal: Point, xy: Point) -> Tuple[float, float]:
    d = math.dist(goal, xy)
    return ((goal[0] - xy[0]) / d, (goal[1] - xy[1]) / d) if d > 1e-9 else (1.0, 0.0)


def _toward(xy: Point, goal: Point, speed: float) -> Tuple[float, float]:
    dx, dy = goal[0] - xy[0], goal[1] - xy[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return 0.0, 0.0
    v = min(speed, d / 0.1)        # 마지막 한 걸음에서 넘치지 않게 (노드 주기 0.1 s 기준)
    return v * dx / d, v * dy / d


def _path_head(points: Sequence[Point], length: float) -> List[Point]:
    """꺾은선 points의 앞 length [m]만 (끝은 그 길이에서 자른 점). 점이 하나뿐이면 그대로."""
    out = [tuple(points[0])]
    left = length
    for a, b in zip(points, points[1:]):
        d = math.dist(a, b)
        if d >= left:
            k = left / d if d > 0 else 0.0
            out.append((a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1])))
            return out
        out.append(tuple(b))
        left -= d
    return out


def _segment_point_distance(a: Point, b: Point, p: Point) -> float:
    """선분 ab와 점 p 사이 거리."""
    ax, ay = b[0] - a[0], b[1] - a[1]
    n = ax * ax + ay * ay
    k = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / n))
    return math.dist(p, (a[0] + k * ax, a[1] + k * ay))


def blocks_path(xy: Point, u: Point, reach: float, robot: RobotState, clearance: float,
                half: Tuple[float, float] = (0.5 * ROBOT_LENGTH, 0.5 * ROBOT_WIDTH)) -> bool:
    """xy에서 단위 방향 u로 reach [m] 가는 동안 로봇 차체(반길이·반폭 half)에 clearance [m]보다 가까워지는지.

    지금 차체에서 가장 가까운 점 쪽으로 가지 않으면 막히지 않은 것으로 본다. 점과 볼록 도형 사이 거리는
    직선을 따라 볼록 함수라, 처음에 줄지 않으면 그 방향으로는 계속 줄지 않는다 (이미 붙어 있어도 떨어지는 쪽은 간다).
    """
    x, y, yaw, _ = robot
    c, s = math.cos(yaw), math.sin(yaw)
    rx, ry = xy[0] - x, xy[1] - y
    px, py = c * rx + s * ry, -s * rx + c * ry          # 차체 기준 좌표 (x 앞, y 왼쪽)
    ux, uy = c * u[0] + s * u[1], -s * u[0] + c * u[1]
    hl, hw = half
    qx, qy = min(max(px, -hl), hl), min(max(py, -hw), hw)
    if (qx - px) * ux + (qy - py) * uy <= 0.0:
        return False
    return segment_box_distance(px, py, px + reach * ux, py + reach * uy, hl, hw) < clearance


def segment_box_distance(ax: float, ay: float, bx: float, by: float, hl: float, hw: float) -> float:
    """선분 a–b와 축 정렬 사각형 [-hl, hl]×[-hw, hw] 사이 최소 거리. 만나면 0."""
    if _segment_meets_box(ax, ay, bx, by, hl, hw):
        return 0.0
    # 만나지 않으면 최소 거리는 선분 끝점과 사각형, 또는 사각형 꼭짓점과 선분 사이에서 나온다
    best = min(math.hypot(max(abs(px) - hl, 0.0), max(abs(py) - hw, 0.0)) for px, py in ((ax, ay), (bx, by)))
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    for cx, cy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)):
        t = 0.0 if den <= 0.0 else min(max(((cx - ax) * dx + (cy - ay) * dy) / den, 0.0), 1.0)
        best = min(best, math.hypot(cx - (ax + t * dx), cy - (ay + t * dy)))
    return best


def _segment_meets_box(ax: float, ay: float, bx: float, by: float, hl: float, hw: float) -> bool:
    """Liang–Barsky: 선분 a + t(b − a), t ∈ [0, 1] 중 사각형 안(경계 포함)인 구간이 있는지."""
    dx, dy = bx - ax, by - ay
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, ax + hl), (dx, hl - ax), (-dy, ay + hw), (dy, hw - ay)):
        if p == 0.0:
            if q < 0.0:          # 이 축과 나란하고 바깥
                return False
        elif p < 0.0:
            t0 = max(t0, q / p)
        else:
            t1 = min(t1, q / p)
    return t0 <= t1


def height_hold(z: float, z_ref: float, gain: float = 2.0, max_rate: float = 0.3) -> float:
    """몸체 높이를 기준 높이(바닥 0)로 되돌리는 위아래 속도 (m/s, 몸체 기준 = 월드 기준: 기울기 관성이 커 거의 안 기운다).

    동적 장애물은 중력을 꺼 둬서, 구 충돌체끼리 높이가 조금 다르게 부딪히면 한쪽은 뜨고 한쪽은 가라앉은 채 남는다
    (12/4 섞은 손님 v3 판: routine_02가 손님끼리 부딪힐 때마다 올라 +0.40 m — 발바닥이 LiDAR 면 0.38 m 위로 떠
    정면 0.6 m에서도 스캔에 안 보이고 로봇에 150 s 붙음, routine_08은 -0.27 m 가라앉음).
    VelocityControl은 위아래 속도도 몸체 기준으로 따르므로 이 값을 linear.z로 보내면 부딪힌 뒤 바로 제자리로 온다.
    """
    return max(-max_rate, min(max_rate, gain * (z_ref - z)))


# seated_still 앉기 전 맞추기 (dynamic_obstacles_node): 의자 자리 이만큼 [m] 안, 식탁 축에서 이만큼 [rad] 안이면 앉는다.
# 이만큼 [s] 맞춰도 안 되면(0.5 m 의자는 몸 구가 식탁 위판에 닿아 자리까지 못 감) 그 자리에서 앉는다
SIT_ALIGN_M = 0.02
SIT_ALIGN_YAW = math.radians(8.0)
SIT_ALIGN_MAX_S = 3.0


def seat_hold(xy: Point, seat: Point, gain: float = 4.0, max_speed: float = 0.3,
              dead_m: float = 0.003) -> Tuple[float, float]:
    """앉기 전 의자 자리로 들어가는 월드 기준 속도 (m/s). 손님은 경유점 REACH_TOLERANCE(0.15 m) 안에서 멈추므로 그 자리에서
    앉으면 의자 앞에 비스듬히 앉았다가 앉은 채 미끄러지고 돈다 (12/5 맥 시연 판 routine_01: 의자 8 cm 앞·31° 비스듬)."""
    ex, ey = seat[0] - xy[0], seat[1] - xy[1]
    d = math.hypot(ex, ey)
    if d < dead_m:
        return 0.0, 0.0
    v = min(max_speed, gain * d)
    return v * ex / d, v * ey / d


def sit_ready(xy: Point, seat: Point, yaw: float, axis: float, waited_s: float) -> bool:
    """서서 자리·방향을 다 맞췄거나 SIT_ALIGN_MAX_S 동안 맞췄으면 앉는다. 앉은 뒤로는 몸을 붙잡지 않는다 — 앉은 몸을 식탁
    쪽으로 끌면 0.5 m 의자에서 몸이 위판을 타고 올라가 앉음 높이 띠를 벗어난다 (12/5 맥 480 s 판: z -0.03 → -0.016)."""
    da = math.atan2(math.sin(axis - yaw), math.cos(axis - yaw))
    return (math.dist(xy, seat) < SIT_ALIGN_M and abs(da) < SIT_ALIGN_YAW) or waited_s >= SIT_ALIGN_MAX_S


def body_twist(vx: float, vy: float, yaw: float, yaw_gain: float = 2.0,
               max_yaw_rate: float = 1.5) -> Tuple[float, float, float]:
    """월드 기준 속도를 몸체 기준 (vx, vy, wz)로 바꾼다. 몸체는 진행 방향을 보도록 돌린다.

    이동은 몸체 방향과 상관없이 정확히 따라가고 (전방향 이동), 방향 회전은 겉모습과
    LiDAR에 보이는 모양을 위한 것이다.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    bx, by = c * vx + s * vy, -s * vx + c * vy
    if math.hypot(vx, vy) < 1e-6:
        return bx, by, 0.0
    err = math.atan2(vy, vx) - yaw
    err = math.atan2(math.sin(err), math.cos(err))
    wz = max(-max_yaw_rate, min(max_yaw_rate, yaw_gain * err))
    return bx, by, wz
