# amr_bringup

- 담당: 공동 (`system.launch.py` 조립: 하연)
- 빌드 타입: ament_python
- 책임: 전체 시스템 launch 조립과 다중 로봇 네임스페이스 스폰

다른 패키지의 launch를 include할 수 있는 유일한 패키지다(CONTRIBUTING 4-4절). 각 기능의 동작은 그 패키지 README에 있고, 여기서는 묶는 방법만 정한다.

## 실행

```bash
ros2 launch amr_bringup system.launch.py                             # 로봇 5대, 화면 없이, 카메라 끔
ros2 launch amr_bringup system.launch.py num_robots:=3 gui:=true
ros2 launch amr_bringup system.launch.py delay_ms:=200.0 loss_pct:=5.0 seed:=3 dynamic_obstacles:=true

# 2단계: Nav2 + 구역 클라이언트
ros2 launch amr_bringup system.launch.py nav2:=true zone_client:=true
# 3단계: 추적 + 안전 노드까지 (동적 장애물 앞 감속·정지 확인)
ros2 launch amr_bringup system.launch.py nav2:=true zone_client:=true tracking:=true safety:=true dynamic_obstacles:=true

# 식당 5대 (식당 시연). congestion:=restaurant가 혼잡도 노드를 손님 스폰과 같은 손님 파일·지도 원점으로 띄운다.
# 식당 기본 손님은 일과 손님 10명(dynamic_obstacles_restaurant_routine.yaml: 결제 → 착석 → 물·자판기·반납 → 착석)이다.
# 혼잡도 시연 1-1·1-2는 아래처럼 몰림 손님 10명을 더한 _routine_peak.yaml(20명 모두 일과가 있고 모두 혼잡도에 센다)을 쓴다.
# 장면별 시작 위치: robots_restaurant_s11.yaml(1-1), robots_restaurant_s12.yaml(1-2). 기본 robots_restaurant.yaml은 대기 위치
# 기능 끔: 1-1 cost_fn:=euclidean(기본), 1-2 congestion_filter:=none(기본).
# body:=serving이면 Nav2(footprint, 순항 0.8 m/s)·안전 노드(amr_safety safety_restaurant.yaml)·인식(amr_detection detection_restaurant.yaml, COCO 사람만)이 식당 값을 쓴다
# enable_camera:=amr_01이면 1호만 카메라를 켠다(로봇 시점). 구역 클라이언트는 켜지 않는다(물류센터 구역이 홀과 겹친다)
# 식당 로봇 4대 이상은 nav2_composition:=true가 필요하다 (없으면 기동을 거절한다: DDS 참가자 한도)
# 작업 생성기에는 stations_file:=.../stations_restaurant.yaml map_origin_in_world:='[0.0, 0.0, 0.0]' (실수로 쓴다. [0, 0, 0]이면 작업 생성기가 시작하자마자 죽는다)
ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving nav2:=true nav2_composition:=true tracking:=true safety:=true \
  robots_file:=$(ros2 pkg prefix amr_bringup)/share/amr_bringup/config/robots_restaurant_s11.yaml \
  map:=$(ros2 pkg prefix amr_mapping)/share/amr_mapping/maps/restaurant_gt.yaml map_origin_in_world:='[0.0, 0.0, 0.0]' \
  dynamic_obstacles:=true dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine_peak.yaml guest_keep_away_m:=1.2 guest_avoid_peers:=true \
  congestion:=restaurant cost_fn:=congestion congestion_filter:=keepout enable_camera:=amr_01

# 로봇 하나에 목표 보내기 (map 기준)
ros2 action send_goal /amr_01/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.0, y: 1.5, z: 0.0}, orientation: {w: 1.0}}}}"
```

## 단계

| 단계 | 포함 | 상태 |
| --- | --- | --- |
| **1단계** | 월드, 로봇 N대 스폰, 오도메트리·센서 필터, 위치추정(AMCL+EKF), BT(작업 수신·Ack·상태 보고), Fleet 서버, 장애 주입기, 동적 장애물(선택) | 이 launch |
| **2단계** | Nav2(경로 계획·주행), 구역 클라이언트 | `nav2:=true zone_client:=true` (`nav2.launch.py`). 목표는 `navigate_to_pose`로 보낸다 |
| **3단계** | 추적, 안전 노드(최종 `cmd_vel`), 인식(카메라) | `tracking:=true safety:=true` (`detection:=true`는 카메라도 필요: `enable_camera:=true` 또는 로봇 이름 목록) |
| BT → Nav2 | `amr_bt`의 이동이 Nav2를 부르는 것 | `nav2:=true`가 `amr_bt use_nav2`도 켠다(#141). Fleet 작업이 실제로 로봇을 움직인다 |
| 도킹 | ArUco 도킹 서버 + 마커판, BT 도킹 | `docking:=true`(`nav2:=true`와 `enable_camera:=true` 필요)가 도킹 서버, 마커판 스폰, `use_docking`을 켠다 |

세 인자 모두 기본 꺼짐이라 기본 실행은 1단계와 같다. **도킹·인식은 `enable_camera:=true`가 로봇 전부에 켜져 RTF가 크게 떨어지므로 로봇 대수를 줄여서(`num_robots:=1`) 돌린다.** `nav2:=true`가 아니면 BT의 이동이 가짜라 로봇이 작업으로 움직이지 않는다. **응답 시간 KPI(명령 → 첫 움직임)는 `nav2:=true`로 잰다.** 1단계로 볼 수 있는 것: 5대 동시 위치추정, Fleet 할당 → BT → 완료 보고 흐름, 5대 CPU 사용률(KPI 80%), RTF.

## 로봇마다 뜨는 것 (`<ns>` = `config/robots.yaml`의 이름)

| 패키지 launch | 역할 | bringup이 넘기는 값 |
| --- | --- | --- |
| `amr_gazebo spawn_robot` | 스폰, ROS ↔ Gazebo 브리지 | 스폰 자세, `publish_odom_tf:=false`(EKF가 odom TF를 냄), `enable_camera` |
| `amr_odometry odometry` | 휠 오도메트리 `/<ns>/odom` | `encoder_seed` (아래 seed) |
| `amr_odometry sensor_filters` | `/<ns>/scan`, `/<ns>/imu/data` | — |
| `amr_localization localization`(`localization:=amcl`, 기본) 또는 `ground_truth_localization`(`localization:=ground_truth`) | AMCL + EKF 두 개, 또는 시뮬레이터 정답 위치(식당 시연 전용) | 초기 위치(스폰 자세를 map 좌표로, amcl만)·지도 서버는 첫 로봇에서 한 번(amcl만), `map_origin_in_world`(둘 다) |
| `amr_bt amr_bt` | Fleet 작업 수신 | `fleet:=true`면 `relayed:=true`(장애 주입기 중계본) |
| `amr_bringup nav2` | planner·controller·behavior·bt_navigator | `nav2:=true`. 프레임 접두어, 스캔 절대 이름, 속도 출력 `cmd_vel_nav` |
| `amr_zone_client` | 좁은 통로 진입 허가·속도 제한 | `zone_client:=true`. 서버와 같은 `zones.yaml`, `use_sim_time` |
| `amr_tracking` | LiDAR 장애물 추적, TTC | `tracking:=true` |
| `amr_detection` | YOLO 인식 | `detection:=true` (카메라 필요) |
| `amr_docking` | ArUco 도킹 서버 (마커판은 월드에 한 번) | `docking:=true` (Nav2·카메라 필요). 속도는 Nav2와 같은 `cmd_vel_nav` 자리 |
| `amr_safety` | 최종 `cmd_vel` | `safety:=true` |

### 속도 명령 체인

켜진 단계만 이어서 마지막이 항상 `/<ns>/cmd_vel`(Gazebo 브리지)이 된다 (`robots.cmd_vel_chain`).

| 켠 것 | 체인 |
| --- | --- |
| nav2만 | Nav2 → `cmd_vel` |
| nav2 + zone_client | Nav2 → `cmd_vel_nav` → 구역 클라이언트 → `cmd_vel` (2단계) |
| nav2 + zone_client + safety | Nav2 → `cmd_vel_nav` → 구역 클라이언트 → `cmd_vel_zone_limited` → 안전 노드 → `cmd_vel` (3단계) |

최종 `cmd_vel`을 내는 것은 안전 노드 하나라는 원칙(9/28 회의)은 3단계에서 지켜진다. 안전 노드가 없는 2단계에서는 구역 클라이언트가 임시로 `cmd_vel`을 낸다.

Nav2는 `nav2_params.yaml`의 DWA를 `FollowPath` 이름으로 등록해 쓴다(bt_navigator 기본 트리가 그 이름을 부른다). 컨트롤러가 속도를 읽는 odom은 `odometry/local`(EKF, 50 Hz)이다.

전역: `world → map` 정적 TF(지도 원점 `map_origin_in_world`를 한 곳에서 발행, 위치추정을 켤 때. world 좌표 설정을 쓰는 노드는 이 TF로 바꾼다), `amr_gazebo world`(`/clock`), `dynamic_obstacles`(선택), Fleet 서버(`use_sim_time:=true`, 구역 lease를 로봇과 같은 시계로), 장애 주입기(로봇 목록을 `robots.yaml`에서 넘김).

로봇은 `spawn_interval_s`(3초) 간격으로 차례로 띄운다. 한꺼번에 스폰하면 Gazebo RTF가 수십 초 동안 크게 떨어진다(명세서 11-3절).

## 인자

| 인자 | 기본값 | 설명 |
| --- | --- | --- |
| `num_robots` | `5` | `robots_file` 앞에서부터 |
| `robots_file` | `config/robots.yaml` | 로봇 이름과 스폰 자세(world). 대기 구역 남쪽 끝(y −19)에 2 m 간격, 동적 장애물 경로·범위와 1 m 이상 |
| `gui` | `false` | Gazebo 화면 |
| `enable_camera` | `false` | RGBD 카메라. CPU로 5대를 그리면 RTF 0.37 |
| `dynamic_obstacles` | `false` | 동적 장애물 5개 |
| `spawn_interval_s` | `3.0` | 로봇 스폰 시차 |
| `payload_mass` | `0.0` | 모든 로봇의 적재물 질량 [kg] (연구 2 Gazebo 평가) |
| `seed` | `0` | 실행 seed. 엔코더 노이즈(로봇마다 `seed × 100 + 번호`), 동적 장애물, 손실 난수. 하네스는 1부터 준다. 0이면 엔코더 노이즈는 매번 무작위 |
| `localization` | `amcl` | `amcl`(AMCL+EKF, 물류센터 KPI) / `ground_truth`(시뮬레이터 정답 위치, **식당 시연 녹화 전용 - 아래 참고**) / `off`(DiffDrive odom TF). 예전 값 `true`는 `amcl`, `false`는 `off`로 받는다 |
| `map` | `amr_mapping maps/warehouse_v2_0025.yaml` | 지도 v2 0.025 m (#242 재매핑, 물체별 밀림 최대 4.0 cm). 0.025 m는 정렬 원점과 함께 쓰면 0.05 m보다 정지 오차가 작다 (v1 GCP 10회 2.09 vs 2.84 cm). Nav2 전역 costmap도 이 해상도를 따라가 칸이 4배다. 경로 계획이 느리면 Nav2만 0.05 m 지도(`warehouse_v2`, 원점 `[0.0173, 1.4556, 0.00026]`)로 나눈다 |
| `map_origin_in_world` | `[-0.0439, 1.4712, -0.00088]` | world에서 본 map 원점. 지도 v2 0.025 m의 지도↔월드 정렬값(B안, amr_mapping README "지도 v2"). 지도를 바꾸면 그 지도의 정렬값 (v1 0.025 m: `[-0.0562, 1.5317, 0.00009]`) |
| `use_imu` | `true` | EKF에 IMU |
| `bt` | `true` | `amr_bt` |
| `nav2` | `false` | Nav2. `localization:=amcl` 또는 `ground_truth`가 필요하다 (map → odom TF) |
| `zone_client` | `false` | 구역 클라이언트 |
| `tracking` | `false` | 장애물 추적·TTC |
| `safety` | `false` | 안전 노드 |
| `detection` | `false` | YOLO 인식. `enable_camera:=true` 필요 |
| `docking` | `false` | 도킹 서버 + 마커판. `nav2:=true`, `enable_camera:=true` 필요 |
| `fleet` | `true` | Fleet 서버 + 장애 주입기 |
| `algorithm`, `delay_ms`, `loss_pct`, `relay_auction` | `nearest`, `100.0`, `0.0`, `false` | Fleet·장애 조건 ([amr_fleet_manager](../../fleet/amr_fleet_manager/README.md), [amr_fault_injector](../../fleet/amr_fault_injector/README.md)) |
| `assignments_csv`, `epoch_file`, `kill_at_s`, `restart_after_s`, `fault_events_file` | | 하네스용 Fleet 서버 인자 |
| `zones_file`, `deadlock_strategy` | `amr_fleet_manager/config/zones.yaml`, `revoke` | 구역 목록(서버와 구역 클라이언트가 같이 쓴다)과 교착 해소 전략. 교착 유도 실험([experiments/fleet_deadlock](../../../experiments/fleet_deadlock/README.md))이 바꾼다 |

### `localization:=ground_truth` — 식당 시연 녹화 전용

> **물류센터 KPI에는 쓰지 않는다.** 위치추정(AMCL+EKF) 성능을 전혀 반영하지 않고 시뮬레이터
> 정답 위치를 그대로 내므로, 이 설정으로 잰 위치 오차·수렴 같은 KPI는 의미가 없다.
> **이 옵션으로 찍은 시연 영상은 정답 위치를 썼다는 것을 영상에 밝힌다.**

식당 리허설에서 AMCL 오차 0.9~2.3 m 때문에 로봇이 테이블 안에 있다고 믿고 멈추거나 거짓 도착이
났다(원인: 손님·가구에 걸린 채 바퀴가 헛돌면 AMCL 파티클이 오도메트리를 따라 통째로 밀리고, recovery_alpha가 0이라 다시 퍼지지 않는다). `body:=serving`(식당) 실행에서 시연 영상을 찍을
때만 쓰는 옵션이다 - `amr_localization localization.launch.py`와 같은 토픽·TF를 내므로 Nav2·구역
클라이언트 등 나머지 노드는 바뀐 걸 모른다. 자세한 내용은
[amr_localization README "정답 위치로 대신하기"](../../localization/amr_localization/README.md#정답-위치로-대신하기-ground_truth_localizationlaunchpy--식당-시연-녹화-전용).

## 테스트

```bash
colcon test --packages-select amr_bringup
```

- `test/test_robots.py`: 로봇 목록, world → map 변환, 로봇별 seed, 스폰 위치가 동적 장애물 경로·범위(`amr_gazebo config/dynamic_obstacles.yaml`)와 1 m 이상 떨어졌는지, 속도 체인 규칙 (ROS 없이)
- `test/test_stack.py`: 로봇 한 대의 launch 목록(`amr_bringup/stack.py`)이 단계·인자에 맞는지 — 순서, 네임스페이스, 속도 토픽, BT `use_nav2`·`use_docking`, 입력 검사 (ROS 없이)
- `test/test_system_launch.py`: launch를 불러 include하는 파일이 설치돼 있는지, 로봇 수에 맞게 액션이 만들어지는지, 입력 검사 (ROS 환경에서만). 실제로 Gazebo를 띄우지는 않는다

로봇마다 무엇을 띄울지는 `stack.py`에 모아 ROS 없이 테스트한다. launch 객체(`GroupAction`, `TimerAction`, `IncludeLaunchDescription`)의 내부 구조를 테스트에서 뜯어보지 않는다 — Humble에서는 Push/Pop이 끼고, 경로가 펼쳐지기 전엔 `location`이 Substitution의 repr이며, include의 하위 항목을 보면 그 launch 파일을 실제로 불러온다.

## 미결

| 쟁점 | 내용 |
| --- | --- |
| compose `robots` 서비스 | #73(compose `fleet`)과 같은 파일이라 그 뒤에 이 launch로 연결한다 |
| 7·10대 | `robots.yaml`에 자세를 더하면 된다. RTF가 1을 유지하는지 먼저 재야 한다(연구 1 대수 조건) |
| 실주행 확인 | 2·3단계 launch는 구조 테스트만 했다. Gazebo에서 5대가 목표에 도착하는지, RTF·CPU는 GCP에서 확인한다 (하연 4주차) |
| Nav2 컨트롤러 | DWA 하나만 쓴다. TEB 선택 인자는 DWA·TEB 비교(#145) 뒤 |
