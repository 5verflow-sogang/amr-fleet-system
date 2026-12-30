# amr_mapping

- 담당: 지수
- 빌드 타입: ament_python
- 책임: slam_toolbox 설정, 지도 저장(map.pgm/map.yaml), 맵 품질 평가. 저장한 지도는 `amr_localization`(민지)이 사용하며, 인계 조건은 [명세서 8-2절](../../../docs/project-spec.md#8-2-매핑위치추정-분업-지수--민지)을 따른다

## 제공 인터페이스

`mapping.launch.py` (slam_toolbox `async_slam_toolbox_node`) 기준. `<ns>` = 지도를 만드는 로봇 (기본 `amr_01`).

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/map` | `nav_msgs/msg/OccupancyGrid` | 만들고 있는 지도, 2 s마다 갱신 |
| Publish | `/tf` | `tf2_msgs/msg/TFMessage` | `map` → `<ns>/odom` (매핑 중에만. 위치 추정 단계에서는 D4에 따라 `ekf_global`) |
| Subscribe | `/<ns>/scan` | `sensor_msgs/msg/LaserScan` | 필터 적용 스캔 (`amr_odometry`). `scan_topic:=scan_raw`로 원본도 가능 |
| Subscribe | `/tf` | `tf2_msgs/msg/TFMessage` | `<ns>/odom` → `<ns>/base_footprint`. 온라인 매핑에서는 Gazebo DiffDrive가 낸다. 기본 지도 v2는 매핑용 EKF(`config/ekf_mapping.yaml`)가 낸 TF로 만들었다 (지도 v2 절) |
| Service | `/slam_toolbox/save_map` 등 | `slam_toolbox/srv/*` | slam_toolbox 기본 서비스 |

전체 API 명세는 [docs/api.md](../../../docs/api.md)에 반영한다.

## 파라미터

`config/slam_toolbox_mapping.yaml`. slam_toolbox 기본 설정(`mapper_params_online_async.yaml`)을 먼저 읽고 아래 값을 덮어쓴다. 표에 없는 스캔 버퍼 설정 3개(지도 v2 절)와 TF 발행 설정(`transform_publish_period` 0.02, `transform_timeout` 0.2, `tf_buffer_duration` 30.0)도 이 파일에 있다.
프레임 접두어와 scan 토픽은 launch가 `namespace`로 채운다.

| 이름 | 값 | 기본값 | 이유 |
| --- | --- | --- | --- |
| `resolution` | 0.05 m | 0.05 | 인계 계약: 0.05 m 이하 |
| `max_laser_range` | 20 m | 20 | LiDAR 최대 25 m 중 먼 곳은 비스듬히 맞아 노이즈가 커서 20 m까지만 |
| `min_laser_range` | 0.12 m | 0 | LiDAR 사양과 맞춤 (0이면 경고) |
| `minimum_travel_distance`, `minimum_travel_heading` | 0.3 m, 0.3 rad | 0.5, 0.5 | 통로 회전에서 스캔이 드물지 않게 |
| `map_update_interval` | 2 s | 5 | 진행 상황을 자주 보되 CPU 부담이 크지 않게 |
| `do_loop_closing` | true | true | 명세 3-1: Loop Closure |

launch 인자 (`mapping.launch.py`): `namespace`(기본 `amr_01`), `scan_topic`(기본 `scan`), `use_sim_time`(기본 `true`)

## 실행

```bash
# 1. sim + 센서 필터 (scan_raw → scan)
ros2 launch amr_gazebo sim.launch.py
ros2 launch amr_odometry sensor_filters.launch.py

# 2. 매핑 시작
ros2 launch amr_mapping mapping.launch.py

# 3. 로봇을 몰아 창고를 돈다. 지도 v1과 같은 경로로 자동 주행하려면 (GT로 길만 따라감, 0.6 m/s):
ros2 run amr_mapping map_route_driver
#    RViz에 Map(/map) 표시를 추가하면 그려지는 게 보인다

# 4. 지도 저장 (map.pgm + map.yaml)
ros2 run nav2_map_server map_saver_cli -f ~/maps/warehouse --ros-args -p use_sim_time:=true

# 5. 품질 평가 (월드 SDF 실제 위치와 비교, #81 기준 판정. 기준 미달이면 종료 코드 1)
ros2 run amr_mapping map_quality ~/maps/warehouse.yaml \
  $(ros2 pkg prefix amr_gazebo)/share/amr_gazebo/worlds/warehouse.sdf --start 0 1.5 0 --png ~/maps/warehouse.png
```

같은 주행으로 설정만 바꿔 비교하려면 2~3을 rosbag 녹화로 바꾸고, 녹화를 재생하며 slam_toolbox만 돌린다 (지도 v1 방법).

- **지도를 인계할 때 매핑 시작 자세(world 기준 x, y, yaw)를 같이 기록한다** (amr_gazebo README "GT 사용 시 주의"). slam_toolbox는 시작 자세를 `map` 원점으로 잡는다.
- `slam_toolbox`·`nav2_map_server`를 새 의존성으로 넣었다. 이미지를 다시 빌드해야 한다: `docker compose build`

## 식당 정답 지도 (`maps/restaurant_gt.*`, 프로토타입)

식당 월드(`amr_gazebo/worlds/restaurant.sdf`)용. 서빙 로봇(`body:=serving`, 키 1.29 m)보다 **낮은 물체를 전부 점유로 칠한다 - 테이블 상판 포함**. LiDAR(0.38 m)에는 테이블 다리만 보여 스캔 높이로 자른 지도나 SLAM 지도로는 테이블 밑이 빈 곳이 되고, 경로가 테이블 밑으로 잡혀 상판에 부딪힌다. 실제 서빙로봇이 지도에 가상 벽(금지 구역)을 그리는 것과 같은 효과를 Nav2 static layer로 낸다. **AMCL은 이 지도를 쓰지 않는다** (아래 위치추정 지도, 12/2: 다리 점이 덩어리 어디에 떨어져도 맞다고 봐 10~20 cm 미끄러졌다).

```bash
cd src/localization/amr_mapping
python3 tools/restaurant_map.py ../../simulation/amr_gazebo/worlds/restaurant.sdf maps/restaurant_gt.yaml     --stations ../../fleet/amr_fleet_manager/config/stations_restaurant.yaml --png maps/restaurant_gt.png
```

- 좌표: map = world (`map_origin_in_world` [0, 0, 0]). 0.05 m 칸, 원점 [−12.5, −8.5], 500×340칸
- 칠하는 것: 충돌체 높이 구간이 [3 cm, 1.29 m)와 겹치는 것 전부 (테이블·의자·부스·기둥·화분·앉은·서 있는 손님·조리대·칸막이·충전기 본체·외벽). 뺀 것: 바닥 표시, 충전 패드(2 mm)
- `--stations`: 점유 칸을 로봇 반폭(0.269 m, Nav2 통과 불가 거리)만큼 부풀린 뒤 `wait_1`에서 모든 정차 자세까지 이어지는지 잰다. 지금 39/39곳 (외접원 0.39 m로 부풀려도 39/39). 못 가는 곳이 있으면 종료 코드 1
- 식당에서 띄우기: `system.launch.py world:=restaurant.sdf body:=serving robots_file:=<amr_bringup config/robots_restaurant.yaml> map:=<이 지도 yaml> map_origin_in_world:=[0, 0, 0]` (footprint 0.565 x 0.537 m는 body가 맞춘다. 전체 예시는 `system.launch.py` 머리말)

![restaurant_gt](maps/restaurant_gt.png)

### 식당 위치추정 지도 (`maps/restaurant_loc.*`, AMCL 전용)

보이는 메시(Gazebo LiDAR가 보는 모양)를 LiDAR 높이 0.37·0.38·0.39 m에서 잘라 그린다. 테이블·의자는 다리만 남는다. 저장소에 없는 Fuel 메시(주방 카운터·키오스크·자판기·쓰레기통, 속이 찬 물체)는 충돌 상자로 대신한다. 0.025 m 칸, 원점·범위는 `restaurant_gt`와 같다.

```bash
cd src/localization/amr_mapping
python3 tools/restaurant_loc_map.py ../../simulation/amr_gazebo/worlds/restaurant.sdf maps/restaurant_loc.yaml --png maps/restaurant_loc.png
```

`system.launch.py loc_map:=auto`(기본)면 `map:=…/restaurant_gt.yaml` 옆의 이 지도를 두 번째 map_server가 `/map_loc`으로 내고 AMCL만 그것을 본다. 경로·costmap은 `/map`(restaurant_gt) 그대로. 식당 AMCL 설정 덧씌움(빔 건너뛰기)과 실측은 `docs/algorithms/driving-budget.md` 2-1절.

## 정답 지도 (`maps/warehouse_gt.*`, 5주차, #183 후속)

월드 SDF의 물체를 LiDAR 스캔 높이에서 잘라 그린 지도다 (SLAM 아님). SLAM 지도의 휨(v1 서쪽·북쪽 끝 14–22 cm, #183)과 벽 띠 두께(좁은 통로가 22칸으로 좁아짐) 없이 내비·Fleet 실험을 하려고 만들었다. **위치추정 KPI(맵 품질·위치 오차)는 SLAM 지도(기본 v2)로 잰다.**

```bash
ros2 run amr_mapping gt_map $(ros2 pkg prefix amr_gazebo)/share/amr_gazebo/worlds/warehouse.sdf maps/warehouse_gt.yaml --png maps/warehouse_gt.png
# 쓰기: 지도만 바꿔 끼운다 (map_origin_in_world는 기본값 그대로)
ros2 launch amr_bringup system.launch.py map:=$(ros2 pkg prefix amr_mapping)/share/amr_mapping/maps/warehouse_gt.yaml
```

- **좌표**: map 기준이다. 물체를 launch 기본 `map_origin_in_world` [−0.0439, 1.4712, −0.00088](world → map TF, 지도 v2 정렬값)로 옮겨 그렸다. 기본 지도를 v2로 바꾸면서, v1 원점·칸으로 그렸던 것을 v2 원점·칸으로 다시 그렸다. 그래서 구역 파일(TF로 바꿔 씀)과 측정 구역(map x −10–15, y −15–5)이 그대로 맞는다. 이 지도에서는 map 좌표 = world 좌표 − 정렬 원점이 창고 전체에서 정확히 성립한다 (SLAM 지도는 먼 끝에서 v1 최대 16 cm, v2 최대 4 cm 어긋난다)
- **형식**: v2 0.025 m와 같다. trinary pgm + yaml, 해상도 0.025 m, 원점 [−30.1, −21.6], 2411×1609칸
- **그리는 방법**
  - 칸 중심이 물체 안이면 점유다. 그래서 경계가 칸 중간에 걸려도 폭이 칸 수로 그대로 남는다
  - 외벽 안 바닥은 빈 칸, 외벽 밖은 미관측이다. 물체 속도 점유로 채운다 (SLAM 지도는 속이 미관측)
  - 그리는 것: 랙 22·기둥 6·도크 플랫폼 4·충전기 본체 3·외벽 4. 뺀 것: 표지판(아랫면 0.7 m 이상, 충돌 없음), 바닥 표시, ArUco 마커판(면에서 5 mm, 칸보다 얇다)
  - v2와 같은 칸 범위라 외벽 바깥쪽이 6–7 cm 잘린다 (벽 두께 20 cm 중). 그래서 외벽 밖 미관측 칸은 없다. 안쪽 면은 들어 있다
- **좁은 통로 폭** (navigation.md 1-1-1, 설계 0.6 m). 통로를 0.1 m 간격으로 가로질러 빈 칸이 몇 개 이어지는지 셌다 (`gt_map`이 실행할 때마다 출력)

| 통로 | 정답 지도 | 지도 v1 0.025 m (참고) |
| --- | --- | --- |
| ① `rack_b3`–`rack_b4` (11곳) | **24칸 = 0.600 m, 모든 곳** | 18–23칸 (0.45–0.58 m), 대부분 22칸 |
| ② `rack_lane_divider`–`rack_b4` (49곳) | **24칸 = 0.600 m, 모든 곳** | 20–23칸 (0.50–0.58 m), 대부분 22칸 |

- v1이 좁은 이유: SLAM 지도의 벽은 두께 2–5칸짜리 띠로 찍힌다. 같은 랙 면을 여러 자세에서 보면 자세 오차 몇 cm만큼 점유 칸이 면 양쪽으로 퍼지는데, 그 띠가 통로 쪽으로 1–2칸 나온다. 양쪽 벽에서 합쳐 2칸(5 cm)이 줄고, 통로 ① 북쪽 출구(랙 모서리)에서는 6칸(15 cm)이 준다. 휨(위치 어긋남)은 이 근처에서 2–4 cm라 주된 원인이 아니다
- v1 통로 ② 가운데 줄에는 미관측 칸이 점선처럼 한 줄 있다 (0.025 m 칸이 작아 빔이 안 지나간 칸). 위 v1 값은 미관측을 지나갈 수 있는 칸으로 셌다 (Nav2 planner `allow_unknown: true`)
- slam_toolbox `occupancy_threshold`를 바꿔도 띠 두께는 그대로였다 (아래 지도 v1 품질). 재매핑으로도 다 없어지지 않으므로 좁은 통로 실험은 정답 지도로 한다

- **검증**: 정답 지도의 테두리 칸을 `map_quality` 방식으로 SDF와 비교했다. 정렬 dx +0.3, dy −0.9 cm, 물체별 밀림 중앙값 0.9 / 최대 2.0 cm, 유령 칸 0, 빠진 물체 0이다 (v1 격자로 그렸을 때 잰 값이다. v2 격자로 다시 그린 뒤에는 이 검증을 다시 하지 않았다). 모두 칸 하나(2.5 cm) 안이고, 테두리 칸 중심이 물체 안쪽 반 칸에 있어 생기는 양자화 값이다. `map_quality`를 이 지도에 바로 돌리면 속을 채운 칸을 유령 벽으로 세어 불합격이 나온다. 그 도구는 테두리만 있는 SLAM 지도용이다

**v1이 어디가 얼마나 휘었나** (`tools/draw_map_bend.py`, 파랑 정답·빨강 v1, 화살표 = v1 물체가 밀린 방향 20배, 숫자 cm). 지도 전체를 다시 정렬하지 않고 launch 정렬 원점 그대로 쟀다. 내비·Fleet 실험에서 로봇이 실제로 겪는 어긋남이다.

![지도 v1 휨](maps/warehouse_v1_bend.png)

| 물체 | 밀림 | 방향 |
| --- | --- | --- |
| `dock_1` / `dock_2` (서쪽 입고 도크) | 16.0 / 14.1 cm | 서쪽 |
| `rack_c7` (남동쪽 끝) | 12.9 cm | 남쪽 |
| `charger_c1`–`c3`·`rack_c1` (남서쪽) | 9.4–12.2 cm | 북쪽 |
| 측정 구역 안 물체 | 0.4–5.4 cm (`rack_c6` 8.8 cm는 구역 경계) | — |

서쪽 도크 확대 (`--crop -30.2 -14 4 18.6 --scale 2`):

![지도 v1 휨 서쪽](maps/warehouse_v1_bend_west.png)

## 지도 v2 (`maps/warehouse_v2.*`, 5주차 재매핑, #183 후속)

지도 v1의 휨(서쪽 도크 16 cm 등)을 고친 SLAM 지도다. **기본 지도다** (위치추정·bringup·하네스 기본값, v1에서 바꿈). **새로 주행하지 않고 지도 v1 rosbag을 설정 두 가지만 바꿔 다시 돌렸다** (같은 주행이라 설정 효과만 비교된다). 기본 지도와 `map_origin_in_world`는 v2 0.025 m와 그 보정값 [−0.0439, 1.4712, −0.00088]이다. 위치 오차·CTE KPI는 v2로 다시 잰다.

```bash
EKF=1 RATE=1.0 bash tools/run_slam_offline.sh 0.025 warehouse_v2_0025
EKF=1 RATE=1.0 bash tools/run_slam_offline.sh 0.05 warehouse_v2
```

| 바꾼 것 | v1 | v2 | 이유 |
| --- | --- | --- | --- |
| 스캔 매칭 버퍼 (`slam_toolbox_mapping.yaml`) | 기본: 최근 스캔 10개, 10 m, 링크 1.5 m | **30개, 20 m, 링크 3 m** | 54 m 통로에서 통로 방향(x) 위치가 잘 안 잡혀 서쪽 끝이 바깥으로 늘어났다 |
| odom → base_footprint | Gazebo DiffDrive (bag 그대로) | **매핑용 EKF** (`ekf_mapping.yaml`): 직진 속도는 DiffDrive, 회전 속도는 IMU만 | 285 m 동안 정답 대비 방향 오차가 DiffDrive 최대 8.7°, IMU 각속도 적분 0.6° 안이다 |

설정 7가지를 같은 bag으로 비교한 측정 결과는 노션에 정리했다. 두 가지를 같이 바꿨을 때만 최대가 실행마다 일정하게 5 cm 근처였다 (6번, 3.6–5.8 cm). slam_toolbox는 비동기라 같은 bag·설정이어도 실행마다 조금 다르다. 아래 지도는 그 6번 중 하나다.

| 항목 | v1 0.025 m | **v2 0.025 m** | v2 0.05 m | 기준 (#81) |
| --- | --- | --- | --- | --- |
| 지도 정렬 (dx, dy, dθ) | −5.6, +3.2 cm, +0.005° | −4.4, −2.9 cm, −0.051° | +1.7, −4.4 cm, +0.015° | — |
| `map_origin_in_world` 보정값 | [−0.0562, 1.5317, 0.00009] | **[−0.0439, 1.4712, −0.00088]** | [0.0173, 1.4556, 0.00026] | — |
| 물체별 밀림 중앙값 / 최대 | 3.9 / 16.0 cm (`dock_1`) | **1.4 / 4.0 cm** (`charger_c1`) | 1.9 / 6.9 cm (`dock_1`) | ≤ 5 / ≤ 15 cm |
| 유령·이중 벽 | 0칸 | 0칸 | 0칸 | 0칸 |
| 좁은 통로 ① / ② 안 미관측 | 0% / 1% | 0% / 1% | 0% / 0% | — |
| 크기 | 2417 × 1616 칸 | 2411 × 1609 칸, 원점 [−30.1, −21.6] | 1206 × 804 칸 | — |

- 0.05 m는 반복 2번에서 최대 6.4–7.0 cm로 0.025 m보다 조금 크다 (칸이 커서)
- 칸 범위가 v1과 조금 다르다 (slam_toolbox가 관측한 범위로 정한다). launch에서 지도를 바꾸면 `map_origin_in_world`도 위 보정값으로 같이 바꿔야 한다

**정답 지도와 겹쳐 보기** (`draw_map_bend.py --label 'map v2' --map-origin-in-world -0.0439 1.4712 -0.00088`, 정답 지도는 v2 칸에 맞춰 다시 그린다). 모든 물체가 4.0 cm 이하다. v1 그림(위 "정답 지도"절)에서 10 cm 넘던 서쪽 도크·남쪽 충전기·`rack_c7`이 3.6·4.0·0.8 cm다.

![지도 v2 휨](maps/warehouse_v2_bend.png)

**좁은 통로 폭은 거의 그대로다** (미관측을 지나갈 수 있는 칸으로 셈, 정답 지도절과 같은 방법)

| 통로 | v1 0.025 m | v2 0.025 m | 정답 지도 |
| --- | --- | --- | --- |
| ① (11곳) | 18–23칸, 대부분 22칸 | 19–23칸, 대부분 22칸 | 24칸 |
| ② (49곳) | 20–23칸, 대부분 22칸 | 21–24칸, 대부분 22칸 | 24칸 |

통로가 좁게 나오는 원인은 휨이 아니라 SLAM 벽 띠 두께(양쪽 1칸씩)라 재매핑으로 없어지지 않는다. 좁은 통로·구역 정지 실험은 정답 지도로 한다.

![지도 v2](maps/warehouse_v2_0025.png)

## 지도 v1 (`maps/warehouse_v1.*`, 3주차 작업 2 인계)

지금 기본 지도는 v2다. v1과 아래 결과는 비교·기록용으로 남긴다. v1로 돌리려면 `map:=…/warehouse_v1_0025.yaml map_origin_in_world:="[-0.0562, 1.5317, 0.00009]"`를 같이 준다.

**0.05 m(`warehouse_v1`)와 0.025 m(`warehouse_v1_0025`) 두 장을 같은 주행으로 만들어 넘긴다.** 위치 오차 KPI는 아래 정렬 보정값을 원점으로 쓰고(B안, 10/12 회의), 위치추정 기본 지도는 0.025 m로 정했다 (10/13, #157).

- 처음 하네스 10회(시작 자세를 그대로 원점으로)에서는 두 해상도 정지 오차가 6.0 cm로 같았다. 지도 밀림(약 6 cm, 아래 "지도 정렬")에 가려진 결과였다
- 정렬 보정값을 원점으로 쓰면 정지 오차 0.05 m 3.3 cm, **0.025 m 2.9 cm** (#98 민지 리뷰). AMCL 칸 양자화 편향(최대 반 칸)이 0.025 m에서 작아서다

| 항목 | 값 |
| --- | --- |
| 월드 | 월드 v0 + #65 (좁은 통로 ② 분리 랙 x −1.9), 동적 장애물 없음 |
| **매핑 시작 자세 (world)** | **x 0.0, y 1.5, yaw 0.0 → world = map + (0.0, 1.5)** (두 지도 같음, v0과도 같음) |
| 주행 | `map_route_driver`: 북쪽 루프(A–B 통로 → 동쪽 끝 → 메인 통로 → 서쪽 끝 → 출발 구간) → **좁은 통로 ②·① 직접 통과** → 남쪽 루프(B–C 통로 → 동쪽 끝 → C열 남쪽 → 서쪽 끝 → 출발 구간) → 출발점. **285.0 m, sim 552 s, 최대 0.6 m/s (좁은 통로 0.25 m/s)** |
| 좁은 통로 통과 | 선에서 벗어난 최대 거리 0.8 cm (통로 ②·①), 입구 정렬 구간 6.3 cm. 여유 10 cm (통로 0.6 m − 로봇 폭 0.4 m) |
| 입력 | `/amr_01/scan` (필터 적용), odom TF = Gazebo DiffDrive |
| 방법 | 주행을 rosbag으로 녹화한 뒤, 재생하며 slam_toolbox를 해상도만 바꿔 두 번 돌렸다 (같은 주행이라 해상도 효과만 비교된다) |
| 크기 | 0.05 m: 1208 × 808 칸 (약 1 MB) / 0.025 m: 2417 × 1616 칸 (약 4 MB) |

![지도 v1](maps/warehouse_v1.png)

**위치 KPI 측정 구역** (10/16 팀 합의, #183): map x −10–15 m, y −15–5 m. 구역 안 위치 오차 중앙값 3.5 cm, 밖 13.3 cm. 서쪽·북쪽 끝은 지도 휨으로 14–22 cm였고, 재매핑(지도 v2)으로 고쳤다. 칸별 표와 근거는 [localization.md 3-1절](../../../docs/algorithms/localization.md)

![위치 KPI 측정 구역](maps/warehouse_v1_kpi_zone.png)

**지도 정렬** (`map_quality`: 점유 칸 전체를 월드 물체 테두리에 강체 정합, 출발점 기준 회전)

| 지도 | dx | dy | dθ | `map_origin_in_world` 보정값 |
| --- | --- | --- | --- | --- |
| **v1 0.05 m** | **−5.7 cm** | **+1.7 cm** | +0.008° | **[−0.0571, 1.5167, 0.00013]** |
| **v1 0.025 m** | **−5.6 cm** | **+3.2 cm** | +0.005° | **[−0.0562, 1.5317, 0.00009]** |
| v0 (참고) | −1.6 cm | +2.5 cm | +0.094° | [−0.0157, 1.5254, 0.00164] |

- SLAM 지도가 월드보다 약 6 cm 밀려 그려졌다. 시작 자세 (0, 1.5, 0)를 그대로 쓰면 이만큼이 위치추정 오차에 섞인다 (민지 하네스: 측정 구역 평균 밀림 x +3.6, y −3.0 cm)
- 원인은 SLAM이다. 녹화한 원본 스캔을 정답 자세로 월드에 찍으면 랙·벽과 0.0 cm 차이라 LiDAR·TF는 정상이다
- 출발점 근처(x −6\~6, y −2\~5)만 쓴 정렬: 0.05 m dx −5.7, dy +0.8 cm, dθ −0.164° / 0.025 m dx −4.6, dy +2.5 cm, dθ −0.136° (`--region`). 전체 정렬과 x 0~1 cm 차이다
- 보정값은 지도와 월드 SDF만으로 구한다 (위치추정 결과를 보지 않는다). 이 값으로 KPI를 잴지는 회의에서 정한다 (민지 제안 B안: 한 번 정한 고정값)

**품질** (`map_quality`, 정렬한 뒤 월드 SDF 실제 위치와 비교)

| 항목 | v0 | **v1 0.05 m** | **v1 0.025 m** | 기준 (#81, #96에서 변경) |
| --- | --- | --- | --- | --- |
| 랙·기둥 28개 · 도크·충전기 7개 · 외벽 4면 | 모두 있음 | 모두 있음 | 모두 있음 | |
| 좁은 통로 ① / ② 안 미관측 | 0% / 26% | **0% / 0%** | 0% / 1% | |
| 유령·이중 벽 (물체에서 0.3 m 넘게 떨어진 점유 칸) | 256칸 (#65 전 랙 자리) | **0칸** | 0칸 | 0칸 |
| 구조 정확도: 물체별 밀림 중앙값 / 최대 | 3.6 / 14.1 cm | **4.1 / 15.1 cm** (`dock_1`) | 3.9 / 16.0 cm (`dock_1`) | ≤ 5 / ≤ 15 cm |
| (참고) 테두리 \|거리\| 중앙값 / 최대 | 4.2 / 8.5 cm | 5.7 / 13.4 cm | 4.4 / 14.5 cm | — |
| (참고) 부호 있는 거리 중앙값 / 최대 | 1.5 / 6.5 cm | 1.6 / 13.4 cm | 1.9 / 14.5 cm | — |
| 창고 안 빈 바닥 중 미관측 칸 | 0.10% | 0.00% | 0.01% | — |

- **구조 정확도**: 정렬한 뒤 물체마다 평행이동을 맞춰 몇 cm 밀렸는지 잰다. 양쪽 면을 같이 보므로 벽 띠 두께와 무관하고, 지도 일부가 접히거나 휜 것을 잡는다
  - 처음 합의한 "부호 있는 거리 중앙값"은 물체를 통째로 옮기면 양쪽 면이 +·−로 상쇄돼 밀림을 못 잡아서 바꿨다 (`test_signed_median_misses_translation_but_shift_catches_it`)
  - 테두리 \|거리\|는 같은 벽을 여러 번 지날수록 띠가 두꺼워져 커진다 (0.05 m에서 2.5 ↔ 7.5 cm로 뛴다). 참고값으로만 둔다
- **최대가 기준을 넘는다 (0.05 m 15.1 cm, 0.025 m 16.0 cm, 둘 다 `dock_1`).** 지도 양 끝에 SLAM 누적 오차가 남아 있다. 민지와 "조건부 합격"으로 기록하기로 했다 (#98 리뷰)
  - 서쪽 입고 도크 `dock_1`·`dock_2`: 창고 쪽 면이 둘 다 13.3~13.4 cm 서쪽으로 그려졌다 (매핑 경로에서 비스듬히만 보이는 곳)
  - 남동쪽 끝 `rack_c7`: 긴 두 면이 함께 남쪽으로 약 13 cm (v0도 이 랙이 최대)
  - 출발점에서 약 25~33 m 떨어진 곳이다 (물체 중심 기준 rack_c7 24.8 m, dock_2 31.5 m, dock_1 33.3 m). 하네스 측정 구역(출발점 근처) 물체는 모두 기준 안이다
- slam_toolbox `occupancy_threshold`를 0.1 → 0.3으로 바꿔도 띠 두께·밀림이 그대로라 기본값 0.1을 쓴다. 1배속·2배속 재생으로 만든 지도는 칸 단위까지 같다
- 0.025 m는 지도 자체의 밀림·구조 정확도가 0.05 m와 거의 같다 (같은 주행이라 SLAM 누적 오차가 같다). 차이는 위치추정의 칸 양자화 편향에서 난다 (위 해상도 결정)

**루프 클로저 확인** (재생 중 slam_toolbox `map → amr_01/odom` 보정을 0.1 s마다 기록, 0.05 m 실행)

| 보정이 크게 바뀐 곳 | 크기 | 해석 |
| --- | --- | --- |
| 통로 끝 모서리의 제자리 회전 (예: (26.9, 3.3), (26.8, 11.9), (−26.9, 11.8), (−26.9, 3.1)) | 회전 1.4\~1.6°, 이동 60\~73 cm | 회전 중 odom 회전량 오차를 스캔 매칭이 바로잡음. 이동이 큰 건 map 원점에서 약 27 m 떨어진 곳의 회전 보정이라서다 |
| **출발 구간 재방문**: 북쪽 루프 복귀 (−5.4\~2.6, 3.0), 남쪽 루프 복귀 (−4.4, −4.0)·(2.8, 0.0) | 북쪽 2\~4.5 cm, **남쪽 18.2·8.8 cm**, 회전 0.1° 미만 | 지나간 곳에 돌아와 이전 스캔과 맞추며 누적 위치 오차만 바로잡음 → **루프 클로저로 본다** |

- slam_toolbox는 루프 클로저를 로그로 따로 남기지 않아 위 보정과 이중 벽 0칸(같은 곳을 두 번 지나도 한 겹)을 근거로 삼는다.
- 끝날 때 누적 보정 map → odom ≈ (−1.57 m, −0.21 m, −5.4°): 285 m 동안 DiffDrive odom이 틀어진 양이다.

**rosbag** (`warehouse_v1_mapping`, 320 MB, 레포에 넣지 않음. 민지 루프 클로저 디버깅·연우 #49용으로 따로 공유)

| 토픽 | 용도 |
| --- | --- |
| `/amr_01/scan`, `/amr_01/scan_raw` | 필터 적용·원본 스캔 (각 5586개, 10 Hz) |
| `/tf`, `/tf_static`, `/clock` | odom → base_footprint (DiffDrive), 로봇 TF, sim 시간 |
| `/amr_01/imu/data`, `/amr_01/imu/data_raw`, `/amr_01/joint_states`, `/amr_01/diff_drive/odom` | EKF·오도메트리 재현 |
| `/amr_01/ground_truth/odom` | 정답 (평가 전용) |

재생해서 지도 만들기: `RATE=1.0 bash tools/run_slam_offline.sh 0.05 warehouse_v1` (bag 재생 + slam_toolbox, `use_sim_time:=true`, 녹화된 `/clock` 사용). **지금 이 명령을 그대로 돌리면 v1이 재현되지 않는다**: 스크립트가 현재 `slam_toolbox_mapping.yaml`(v2의 스캔 버퍼 설정)을 읽고 `maps/warehouse_v1.*`을 덮어쓴다. v1을 다시 만들려면 스캔 버퍼 3개를 기본값으로 되돌리고 다른 이름으로 저장한다.
`--clock`은 붙이지 않는다 (bag에 `/clock`이 있어 시계가 두 개가 된다).

## 지도 v0 (`maps/warehouse_v0.*`, 작업 7 매핑 시도, #65 전 월드라 지금 월드와 다름)

| 항목 | 값 |
| --- | --- |
| 월드 | 월드 v0 (`warehouse.sdf`), 동적 장애물 없음 |
| 매핑 시작 자세 (world) | x 0.0, y 1.5, yaw 0.0 → **world = map + (0.0, 1.5)** |
| 주행 | 통로를 한 바퀴 (A–B 통로 → 메인 통로 → 서쪽 끝 → C열 남쪽 → B–C 통로 → 출발점), 261 m, 최대 1 m/s |
| 입력 | `/amr_01/scan` (필터 적용), odom = Gazebo DiffDrive (바퀴 접촉 수정 #36 반영) |
| 크기 · 해상도 | 1207 × 808 셀 (60.4 × 40.4 m), 0.05 m |

![지도 v0](maps/warehouse_v0.png)

(`warehouse_v0.png`는 README 표시용으로 `.pgm`을 그대로 바꾼 것)

**품질 (월드 SDF 실제 위치와 비교)**

| 항목 | 결과 |
| --- | --- |
| 랙·기둥 28개 | 28개 모두 지도에 있음 |
| 랙·기둥 테두리 위치 오차 | 물체별 중앙값 2.5 cm (최대 12.5 cm, `rack_c7`·`rack_c6`) |
| 바깥 벽 안쪽 면 | 동 −7.5 cm, 서 +12.5 cm, 북 −2.5 cm, 남 +7.5 cm (도크·충전기 구간 제외) |
| 벽 겹침·접힘 | 없음 (육안) |

- 방법: 점유 셀을 world 좌표로 옮긴 뒤(+ (0, 1.5)), 각 물체 근처 점유 셀과 실제 사각형 테두리 사이 거리를 잰다.
- 0.05 m 셀 하나가 5 cm라 중앙값 2.5 cm는 반 칸 수준이다. 오차가 가장 큰 곳은 출발점에서 가장 먼 남동쪽(C열 동쪽 끝)이다.
- 이 지도는 `min_laser_range` 0(기본값)으로 만들었다. 0.12로 바꾼 설정은 근거리(0.12 m 미만) 점만 빼는 차이라 결과에 영향이 거의 없다.
- 아직 안 한 것: 동적 장애물이 있는 상태, 루프 클로저가 실제로 동작했는지 확인(이번 로그에서는 루프 클로저 메시지를 찾지 못함), 맵 품질 지표 정의(명세 3-1). (뒤의 둘은 지도 v1에서 했다: 위 "지도 v1" 절과 `map_quality`)

## 테스트

```bash
colcon test --packages-select amr_mapping
```

`test_map_quality.py`: 테두리 거리(회전 사각형 포함), 완벽한 지도 합격, 시작 자세 변환·유령 칸, 20 cm 어긋난 지도 불합격, 띠 두께와 위치 어긋남 분리, 빈 바닥 미관측 비율, SDF 읽기, pgm·png.

`test_gt_map.py`: 경계가 칸 중간에 걸려도 0.6 m 통로 24칸(정렬 원점 3가지), 랙이 한 칸 오면 23칸, 외벽 안·밖·물체 속, map 원점 방향, v1과 같은 yaml 형식, 실제 월드에서 v2와 같은 칸 수·좁은 통로 둘 다 0.6 m.
