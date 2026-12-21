# 로봇 한 대가 "지금 왜 서 있나"(움직이면 무엇을 하나) 하나. 정지 이유 판정은 로봇마다 한 곳에서만 한다:
# amr_safety escape 노드(safety 프로세스 안, amr_safety/stop_reason.py 규칙)가 유일한 작성자다.
# 사다리(대기면 시계 멈춤)·관제(막힘 처리)·장면 판정·4시간 지표(K1 갇힘)·영상 키트가 모두 이 값 하나를 본다.
# 토픽: stop_reason (로봇 네임스페이스 아래, 예: /amr_01/stop_reason). 바뀌면 바로 + 1 Hz, reliable·transient_local 깊이 1
#
# 판정 순서 (위에서 먼저 맞는 것. 같은 단계에서 여럿이면 트랙이 있는 쪽)
#   1 ESTOP·SENSOR  2 LOCALIZATION  3 WAIT_ZONE  4 WAIT_ROBOT  5 WAIT_GUEST  6 SAFETY_STOP  7 RECOVERING  8 BLOCKED
#   9 MOVING·DOCKING·CHARGING·IDLE
# 갇힘(K1) = RECOVERING + BLOCKED 시간. WAIT_*는 대기로 따로 센다

string ESTOP=ESTOP                  # 비상정지 (안전 노드 E-Stop, 관제 E-Stop 모드)
string SENSOR=SENSOR                # 센서 고장, 안전 상태 끊김
string LOCALIZATION=LOCALIZATION    # 위치 건강 나쁨 (kidnap_recovery/state가 tracking이 아님)
string WAIT_ZONE=WAIT_ZONE          # 구역 허가 대기·후진·대치 양보 (zone_client/state)
string WAIT_ROBOT=WAIT_ROBOT        # 경로 앞 다른 로봇 (peer_id)
string WAIT_GUEST=WAIT_GUEST        # 경로 앞 사람 트랙, 서 있든 움직이든 (track_id). 60 s 넘으면 detail 앞에 "직원 호출"
string SAFETY_STOP=SAFETY_STOP      # 사람·로봇 없이 안전 노드가 세움 (정적 장애물: 바깥 층 버그 신호)
string RECOVERING=RECOVERING        # 진행 감시 사다리·탈출이 푸는 중 (detail: 멈춤/풀기/지우기/탈출)
string BLOCKED=BLOCKED              # 사다리가 목표를 취소해 관제에 넘김
string MOVING=MOVING                # 목표를 향해 가는 중
string DOCKING=DOCKING              # 도킹 동작 중
string CHARGING=CHARGING            # 충전 중
string IDLE=IDLE                    # 할 일 없음

# 로봇 이름 (예: "amr_01")
string robot_id

# 위 상수 중 하나
string reason

# 이 reason이 시작된 시각 (노드 시계 = 시뮬레이션이면 시뮬 시각). 트랙·로봇만 바뀌면 그대로
builtin_interfaces/Time since

# WAIT_GUEST의 사람 트랙 (TrackedObstacle.track_id). 없으면 -1
int32 track_id

# WAIT_ROBOT의 다른 로봇 이름. 없으면 빈 문자열
string peer_id

# 사람이 읽는 설명. 예: "경로 앞 1.2 m, 옆 0.31 m", "지우기"
string detail
