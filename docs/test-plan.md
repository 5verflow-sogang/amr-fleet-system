# 통합 테스트·커버리지 계획

원 명세서 품질 요구 "통합 테스트 시나리오 최소 10개 작성·자동화", "주요 모듈 커버리지 70% 이상, 모듈별 분리 보고"([명세서 1-2·1-4절](project-spec.md))를 어떤 테스트로 채울지 정한다. 일정은 통합 테스트 10개 P3(11/23~), 커버리지 70% P4(12월)다(9절). 담당: 민지(계획·하네스) + 전원(각자 패키지 테스트).

> 상태: 10/6에 쓴 계획을 12/30 기준으로 정리했다. 테스트별 측정값과 판정은 [성능 리포트](reports/performance_report.md) 5·6절에 있다.

## 1. 무엇을 통합 테스트로 세나

**통합 테스트**: 노드 둘 이상이 ROS 토픽·서비스·액션으로 실제로 주고받는 것을 띄워서 자동 판정(합격·불합격)하는 테스트. 로직만 부르는 단위 테스트(pytest)와 구분한다.

| 층 | 어디서 | 시간 | 도구 | 예 |
| --- | --- | --- | --- | --- |
| A. CI 층 | GitHub CI (`ci.yml`, Gazebo 없음) | 1개 2분 이내 | `launch_testing`, 가짜 입력·rosbag | 가짜 로봇 Fleet 왕복, 위치추정 스택 기동 |
| B. 시뮬레이션 층 | GCP 러너 (`fleet-test.yml`, #63) | 1개 수 분~수십 분 | 하네스 시나리오 + KPI 판정 | `loc_basic` 위치 오차 KPI, 응답 시간 KPI |

- B층은 하네스(#77)가 N회 반복하고 KPI를 CI 상한으로 판정한다(PASS / MARGINAL / FAIL). 한 번 돌려 우연히 통과하는 것을 막는다.
- **B층은 원 명세 KPI 하나를 판정하는 단위로 만든다.** 그러면 KPI가 빠짐없이 자동 판정되고, B층 개수는 KPI 수로 정해진다(#86 하연 리뷰).
- 명세 "10개 이상"은 A·B를 합쳐 센다.

## 2. 목록

**처음부터 있던 것 (A층, `launch_testing`, 10/6)**

| # | 테스트 | 패키지 | 확인하는 것 | 담당 |
| --- | --- | --- | --- | --- |
| I1 | `test_relay_launch` | amr_fault_injector | 장애주입기가 지연·손실을 걸고 바이트를 그대로 넘김 | 하연 |
| I2 | `test_fake_fleet_launch` | amr_fleet_manager | 서버 + 가짜 로봇: 작업 할당 → Ack → 완료 보고 | 하연 |
| I3 | `test_server_kill_launch` | amr_fleet_manager | 서버 강제종료 → heartbeat 끊김 → epoch 2로 재시작 | 하연 |
| I4 | `test_task_generator_launch` | amr_fleet_manager | 작업 생성기가 서버 구독 확인 뒤 일정대로 발행 | 하연 |
| I5 | `test_zone_client_launch` | amr_zone_client | 로봇 구역 요청 ↔ 서버 허가 | 이진 |

**추가한 것: A층**

| # | 테스트 | 확인하는 것 (판정) | 담당 | 상태 (12/30) |
| --- | --- | --- | --- | --- |
| I6 | 위치추정 스택 기동 (`test_localization_launch`, amr_localization, 11/3) | 가짜 `odom`·`imu/data`·`scan` 입력으로 map_server·AMCL lifecycle active, TF `map→odom→base_footprint` 연결, `odometry/filtered` 50 Hz 이상(설정값 + EKF 자체 진단 OK), AMCL·EKF 위치가 실제 위치 0.1 m 안. 지도(10 m 방 + 기둥)와 스캔은 테스트가 만든다 | 민지 | 완료 |
| I7 | 센서 전처리 파이프라인 | `scan_raw → scan`, `imu/data_raw → imu/data` 주기·공분산 채움·바이어스 보정 (인계 계약 항목, #81) | 지수 | 남음 (launch 테스트 없음) |
| I13 | 장애물 추적 (`test_tracking_launch`, amr_tracking) | 녹화 rosbag 대신 테스트가 합성 LiDAR 스캔(10 Hz)을 그려 넣는다(결정적, Gazebo 없음): 정지 로봇 앞 2 m를 1.0 m/s로 가로지르는 다리 두 개 + 벽 + 기둥 → `TrackedObstacleArray`에 동적 트랙이 사람 하나뿐이고 위치 0.3 m·속력 0.3 m/s 안, 기둥은 정적, 벽·벽 조각은 동적이 아니다. `collision_risks`에 같은 트랙 | 연우 | 완료 |
| I14 | 안전 감속 (`test_safety_launch`, amr_safety) | 가짜 스캔·odom·추적·TTC·명령 입력 → `SafetyStatus`·최종 `cmd_vel`: 빈 장면 NORMAL(명령 그대로), 진행 경로 0.2 m 앞 점 CRITICAL(0), TTC 1.5 s 움직이는 트랙 WARNING(0.6, 곡률 유지), 스캔 끊김 CRITICAL(0) | 연우 | 완료 |

10/6 뒤 계획 밖에서 더한 launch 테스트(로봇 장애 작업 회수, 작업 점유, 분산 경매, BT 액션, 시스템 launch 등)는 성능 리포트 6절 A층 표에 있다.

**B층 (원 명세 KPI 하나당 하나)**. 지금 상태는 성능 리포트 6절 B층 표에 있다.

| # | 원 명세 KPI | 시나리오 · 판정 | 담당 | 계획 시기 (10/6) |
| --- | --- | --- | --- | --- |
| I8 | 위치 오차 정지 3 cm·직선 5 cm·회전 8 cm (100개 시점) | `loc_basic`, 구간별 RMSE CI 상한 | 민지 | 지도 v1 뒤 |
| I9 | Kidnapped Robot 복구 | 순간 이동 뒤 5초 안 감지, 60초 안 복구(판정 기준 #79), N회 성공률 | 민지 | 작업 8 뒤 |
| I10 | 경로 추종 CTE | Nav2 + 제어기, CTE KPI | 이진 | P1 |
| I16 | 경로 계획 성공률 98% (출발지-목적지 50쌍) | 무작위 50쌍, 성공 수 / 50 | 이진 | P1 |
| I17 | 동적 장애물 회피 30회 충돌 0건, 경로 이탈 1 m 이내, 원래 경로 복귀 5초 이내 | 동적 장애물 월드(#58) 30회(1.0 m/s 장애물 포함), DWA + 추적 + 안전 노드. 충돌 수, 계획 경로 대비 최대 이탈, 경로 복귀 시간(원 명세 "회피 후": 장애물이 차체 뒤로 지나간 뒤부터, 11/4. 회피 시작부터 값은 참고). 1.0 m/s 재계획 회피·복귀는 작업자가 마주 오는 `nav_avoidance_headon`으로 잰다(가로지르기에서는 로봇이 서서 기다려 회피 구간이 안 생긴다). 측정은 `amr_safety` `avoidance_eval`(GT 기준, 첫 전역 경로를 기준 경로로 고정, 정의·기준값은 [amr_safety README](../src/perception/amr_safety/README.md#회피-평가-i17)), 시나리오는 `nav_avoidance`. 30회 모두를 보는 KPI라 CI가 아니라 최악값으로 `avoidance_report`가 판정한다 | 연우·이진 | P1 |
| I18 | 도킹 위치 2 cm·각도 1도 (3회 실패 시 에러 보고) | 스테이션 도킹 N회, 정답 대비 위치·각도 오차 | 지수 | P1 |
| I11 | 단일 작업 성공률 97%, 평균 응답 200 ms(50회 이상, **평균·최대**), 5대 CPU 80% 이하 | 실제 로봇 스택 5대, Fleet 할당 → BT → 이동 → 완료. 성공 비율, `response_time.csv` 평균·최대, CPU 최대 | 지수·하연 | P1 |
| I19 | 5대 동시 운용 교착 없음 | 실제 로봇 스택 5대 Fleet 시나리오, 교착 탐지 0건(또는 탐지 시 해소) | 하연 | P1 |
| I12 | (연구 1) Fleet 장애 조건 | `fleet_i12`(`fleet_fake` + 지연 100 ms·손실 5%). 측정 손실률이 주입값과 1 %p 안, 지연 중앙값이 5 ms 안(CI 상한), 할당 명령 Ack 비율 1. 3회 반복: 실행마다 전체 메시지로 비율·중앙값을 내 CI가 이미 좁다(11/1 3회 CI 상한 손실 0.12 %p, 지연 1.2 ms). 못 잰 실행이 있으면 보류 | 하연 | 4주차 |
| I15 | 연속 4시간 운용 | 메모리·지연 추이, 중단 없음 | 전원 | P4 |

- 명세 "10개 이상"은 넘었다: A층 16개 + B층 8개 (성능 리포트 1·6절). 계획에서 남은 것은 I7 센서 전처리 launch 테스트와 I18 도킹 시나리오다.
- B층 테스트는 하네스 시나리오(`tools/harness/scenarios/*.yaml`)로 만든다. 판정은 요약의 KPI 열을 쓴다.
- A층은 기동 실패(lifecycle 응답 유실, 하네스 실측 약 10%)로 흔들릴 수 있다. 준비 확인(lifecycle active)을 먼저 하고 판정한다(#77의 `ready_cmds`와 같은 방식).
- **I15(4시간)는 Spot이 아닌 일반 VM에서 돌린다.** GCP Spot은 중간에 회수될 수 있고 러너 최대 실행 시간도 5시간이라 빠듯하다(#86 하연).

## 3. 커버리지

**지금 상태 (11/3, 전체 패키지, CI `coverage` 작업과 같은 명령을 로컬 컨테이너에서)**

Python은 `colcon test --pytest-with-coverage`, C++는 `--coverage` 빌드 + gcovr. 표는 `tools/dev/coverage_table.py`가 만든다.
노드 파일 = rclpy·rclcpp를 쓰거나 Nav2·pluginlib 플러그인으로 ROS에 붙는 파일, 로직 모듈 = 그 밖. 테스트 코드·setup.py·launch는 뺀다.

| 패키지 | 전체 | 로직 모듈 | 노드 파일 | 판정 (로직 ≥ 70%) |
| --- | --- | --- | --- | --- |
| `amr_bringup` | 99.1% | 99.1% | — | ✅ |
| `amr_bt` | 87.3% | 94.6% | 79.6% | ✅ |
| `amr_control` | 57.2% | 94.0% | 0.0% | ✅ |
| `amr_detection` | 25.1% | 88.1% | 0.0% | ✅ |
| `amr_docking` | 54.1% | 96.6% | 0.0% | ✅ |
| `amr_fault_injector` | 56.3% | 98.9% | 0.0% | ✅ |
| `amr_fleet_core` | 99.2% | 99.2% | — | ✅ |
| `amr_fleet_decentralized` | 92.5% | 98.7% | 90.3% | ✅ |
| `amr_fleet_manager` | 68.9% | 98.1% | 9.0% | ✅ |
| `amr_gazebo` | 16.7% | 100.0% | 0.0% | ✅ |
| `amr_localization` | 53.7% | 98.6% | 0.0% | ✅ |
| `amr_mapping` | 61.3% | 81.8% | 0.0% | ✅ |
| `amr_nav2_plugins` | 26.3% | 97.1% | 2.0% | ✅ |
| `amr_odometry` | 52.1% | 100.0% | 0.0% | ✅ |
| `amr_perception_core` | 98.1% | 98.1% | — | ✅ |
| `amr_planning_core` | 97.7% | 97.7% | — | ✅ |
| `amr_safety` | 63.3% | 90.3% | 13.4% | ✅ |
| `amr_tracking` | 20.7% | 100.0% | 14.6% | ✅ |
| `amr_zone_client` | 89.5% | 98.4% | 73.8% | ✅ |

**70% 미만 로직 파일** (패키지는 70% 이상이지만 파일 단위로 낮은 것)

| 파일 | 커버리지 |
| --- | --- |
| `navigation/amr_control/include/amr_control/core/path_tracker.hpp` | 33.3% (1/3) |
| `perception/amr_safety/amr_safety/avoidance_eval/cli.py` | 56.5% (48/85) |
| `perception/amr_safety/amr_safety/avoidance_eval/obstacles.py` | 65.6% (21/32) |
| `perception/amr_detection/amr_detection/detector.py` | 67.4% (29/43) |

**로직 모듈 전체 96.3%** (7253/7532줄). 모든 패키지가 로직 모듈 70% 이상이다. 노드 파일은 launch 테스트가
하위 프로세스로 띄워 단위 커버리지에 잡히지 않는다(아래). 10/6에는 `amr_localization` 패키지 전체 62%만 쟀다.

**보고와 판정을 나눈다** (#86 하연 리뷰)

- **보고**: 원 명세 "주요 모듈별 분리 보고"대로 패키지 전체와 노드 파일까지 모두 표로 보인다. 노드 파일 0%를 빼고 보고하면 숨긴 것처럼 보이기 때문이다.
- **70% 판정**: ROS 없는 로직 모듈(예: `amr_localization.eval`·`kidnap`, `amr_fleet_core`, `amr_planning_core`, `amr_perception_core`) 기준으로 한다. 근거는 원 명세 체크리스트 "핵심 알고리즘(DWA, A*, EKF 등)이 독립 모듈로 구현되어 테스트 가능한가?"다. 노드 연결은 통합 테스트(2절)가 확인한다.
- 노드 파일까지 커버리지에 넣으려면 launch 테스트가 띄우는 하위 프로세스의 커버리지를 모아야 한다(`COVERAGE_PROCESS_START`). 여유가 생기면 추가한다.

측정: CI `coverage` 작업(dev push마다, `ci.yml`)이 위 표를 실행 요약과 아티팩트(`coverage.md`, 패키지별 XML)로 남긴다. 70% 미만을 CI 실패로 치는 것(`coverage_table.py --fail-under 70`)은 아직 켜지 않았다. 표로 보고만 한다.

## 4. 10/12 회의 안건과 실제

| 항목 | 10/6 제안 | 실제 (12/30) |
| --- | --- | --- |
| 통합 테스트 정의 | 1절 (노드 둘 이상, 자동 판정, A·B층 합산) | 그대로 (성능 리포트 6절) |
| B층 = 원 명세 KPI 단위 | I8~I11, I15~I19 담당·시기 | 그대로. 원 명세 6장 YOLO 추론 속도(`yolo_fps`)를 더했다 |
| P3까지 10개 | A층 I1~I7 + B층 I8·I11·I12 | A층 16개 + B층 8개. I7은 남음 |
| 커버리지 | 보고는 패키지 전체·노드 파일 포함, 70% 판정은 로직 모듈 기준 | 그대로. CI 실패 판정은 켜지 않음 (3절) |
| 4시간 운용 | 일반(비 Spot) VM | 일반 VM(n2-standard-32)에서 돌렸다 (성능 리포트 4절, #429) |
| CI 연결 | A층은 `ci.yml`, B층은 `fleet-test.yml` 야간·라벨 실행 | A층은 `ci.yml`(PR마다). B층은 `fleet-test.yml` 수동 실행(`workflow_dispatch`)만 있고 야간·라벨 실행은 만들지 않았다 |
