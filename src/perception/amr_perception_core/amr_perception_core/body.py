"""로봇 몸 크기와 사람 트랙 반경 상한 (ROS 비의존).

식당 몸의 원본은 amr_bringup nav2_profile.py "식당 기준 원본"(RESTAURANT_HALF_LENGTH·RESTAURANT_HALF_WIDTH)이다.
인식 패키지는 bringup에 의존하지 않으므로 여기에 같은 값을 적고, test/test_body.py가 원본 파일을 읽어 같은지 본다.
추적 노드 설정(amr_tracking config/tracking_restaurant.yaml)은 그쪽 테스트가 이 값에 묶는다.
"""

# 물류센터 AMR 차체 [m] (명세 0.6 × 0.4, amr_description properties.xacro)
WAREHOUSE_ROBOT_LENGTH = 0.6
WAREHOUSE_ROBOT_WIDTH = 0.4

# 식당 서빙 로봇 바닥 [m] (Pudu BellaBot 크기, #299). 원본: nav2_profile.py 식당 블록
RESTAURANT_ROBOT_LENGTH = 0.565
RESTAURANT_ROBOT_WIDTH = 0.537

# 사람으로 볼 트랙 반경의 상한 [m]. 이보다 큰 트랙은 사람이 아니라 벽·가구 덩어리나 지게차·로봇으로 본다.
# 층마다 0.35(안전 노드 확정 전 저속)·0.4(추적 보조 연관)·0.45(costmap 사람 층)였던 것을 하나로 정했다 (12/3).
# - 식당 녹화 17회(Gazebo 손님 돌발 장면, 11/19): 손님을 잡은 동적 트랙의 발행 반경은 4,129개 중 최대 0.30 m.
#   0.40을 넘는 것은 손님 짝 전체 8,383개의 0.48 %로 모두 정적 트랙(최대 0.95 m, 손님이 옆 구조물과 한 군집)이다.
#   0.40~0.45 사이는 0.03 %뿐이라 0.45에서 낮춰도 사람 층에서 빠지는 손님이 사실상 없다
# - 창고 작업자 트랙의 가장 큰 군집 반경은 0.24 m 이하, 지게차 트랙은 93 %가 0.4 m 초과 (perception.md 1-3-3).
#   추적 보조 연관은 이 값(0.4)으로 이미 측정했으므로 그대로 둘 수 있다
# - 벽·랙 조각은 0.28~0.78 m라(perception.md 2-4) 어느 값으로도 다 거르지 못한다
PERSON_TRACK_MAX_RADIUS = 0.4
