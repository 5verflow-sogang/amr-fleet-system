# amr_odometry

- 담당: 지수
- 빌드 타입: ament_python
- 책임: 차동 구동 순기구학, 휠 오도메트리, LiDAR/Depth/IMU 전처리 필터

## 제공 인터페이스

`<ns>` = 로봇 네임스페이스 (기본 `amr_01`). 토픽은 상대 이름이고 네임스페이스는 launch가 붙인다.

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/<ns>/odom` | `nav_msgs/msg/Odometry` | 휠 오도메트리, 50 Hz. 위치·속도 공분산 채움. frame `<ns>/odom` → `<ns>/base_footprint` |
| Publish | `/tf` | `tf2_msgs/msg/TFMessage` | `<ns>/odom` → `<ns>/base_footprint`. **`publish_tf:=true`일 때만** (기본 꺼짐, D4) |
| Publish | `/<ns>/scan` | `sensor_msgs/msg/LaserScan` | 필터 적용 스캔 (거리·각도·아웃라이어), 10 Hz, frame `<ns>/lidar_link` |
| Publish | `/<ns>/imu/data` | `sensor_msgs/msg/Imu` | 바이어스 보정·저역통과, 100 Hz, 각속도·가속도 공분산 채움, orientation 없음 |
| Publish | `/<ns>/camera/depth/points` | `sensor_msgs/msg/PointCloud2` | Depth 포인트클라우드 (역투영·복셀 5 cm 다운샘플), 최대 10 Hz, xyz float32, frame `<ns>/camera_optical_frame`. **`depth_cloud:=true`일 때만** |
| Subscribe | `/<ns>/joint_states` | `sensor_msgs/msg/JointState` | 좌우 바퀴 각도 (Gazebo에서 브리지, `amr_gazebo` joint_state_throttle이 1 kHz → 50 Hz로 줄임) |
| Subscribe | `/<ns>/scan_raw` | `sensor_msgs/msg/LaserScan` | LiDAR 원본 (amr_gazebo 브리지) |
| Subscribe | `/<ns>/imu/data_raw` | `sensor_msgs/msg/Imu` | IMU 원본 (amr_gazebo 브리지) |
| Subscribe | `/<ns>/camera/depth/image_raw`, `/<ns>/camera/camera_info` | `sensor_msgs/msg/Image` (32FC1·16UC1), `CameraInfo` | Depth 원본과 내부 파라미터 K (amr_gazebo 브리지, `enable_camera:=true`) |

- 인계 계약(명세서 8-2절): `/odom`은 공분산을 채워 민지(EKF)에게 넘긴다. EKF는 `vx`, `vy`, `vyaw`를 쓴다 ([localization.md](../../../docs/algorithms/localization.md)).
- TF: D4(A안)에 따라 `odom → base_footprint`는 `ekf_local`이 발행한다. 이 노드는 EKF 없이 단독으로 시험할 때만 TF를 낸다.
- Gazebo DiffDrive의 이상적 odom은 `/<ns>/diff_drive/odom`으로 따로 나온다 (센서 PR). `/<ns>/odom`은 이 노드만 낸다.

전체 API 명세는 [docs/api.md](../../../docs/api.md)에 반영한다.

## 구성

| 파일 | 내용 |
| --- | --- |
| `kinematics.py` | 순기구학, 중점법 적분, Siegwart 공분산 전파 (ROS 비의존) |
| `encoder_model.py` | 엔코더 측정 모델: 4096틱 양자화, 계통 오차, 거리 비례 무작위 오차 (ROS 비의존) |
| `wheel_odometry_node.py` | `joint_states` 구독 → `odom` 발행 |
| `scan_filter.py` | LiDAR 거리·각도·아웃라이어 필터 (ROS 비의존) |
| `imu_filter.py` | IMU 바이어스 보정·저역통과 (ROS 비의존) |
| `depth_cloud.py` | Depth 영상 → 포인트클라우드 역투영, 복셀 다운샘플 (ROS 비의존) |
| `scan_filter_node.py`, `imu_filter_node.py`, `depth_cloud_node.py` | `scan_raw` → `scan`, `imu/data_raw` → `imu/data`, `camera/depth/image_raw` → `camera/depth/points` |

### LiDAR 필터 (`config/sensor_filters.yaml`)

빔 개수·각도 배열은 그대로 두고 걸러낸 빔 값만 REP 117 규칙으로 바꾼다 (−inf 너무 가까움, +inf 반사 없음, NaN 제거).

| 필터 | 내용 | 기본값 |
| --- | --- | --- |
| 거리 | 센서 한계와 설정 중 좁은 쪽 밖이면 ±inf | 0.12 ~ 25 m |
| 각도 | 범위 밖 빔은 NaN | 360° 전체 (몸체 가림 없음) |
| 아웃라이어 | 앞뒤 2빔 안에 (0.2 m + 거리 × 5%) 이내 이웃이 없으면 NaN | `outlier_distance` 0.2, `outlier_ratio` 0.05 |

허용 차이를 거리에 비례하게 한 이유: 멀리서 벽을 비스듬히 비추면 이웃 빔끼리도 0.3~0.6 m씩 벌어진다.
고정 0.2 m로는 sim(월드 v0)에서 정상 점 643개 중 53개(8%)가 지워졌고, 거리 비례로 바꾸니 3개(0.5%)로 줄었다.

### IMU 필터 (`config/sensor_filters.yaml`)

1. **바이어스 보정**: 시작 후 2초 정지 평균. 자이로 바이어스 = 평균 각속도, 가속도 바이어스 = 평균 − (0, 0, g).
   아래 중 하나라도 걸리면 움직인 것으로 보고 다시 잰다 (스폰 직후 로봇이 내려앉는 흔들림도 여기서 걸러진다).
   - 축별 표준편차: 자이로 0.01 rad/s, 가속도 0.1 m/s² 초과 (흔들림)
   - 평균 각속도: 축별 0.05 rad/s 초과 (**일정 속도 회전**. 흔들림이 작아 표준편차만으로는 정지로 오판해 회전 속도를 바이어스로 저장했다)
   - 평균 가속도가 (0, 0, g)에서 축별 0.3 m/s² 넘게 벗어남 (가속 중·기울어짐. 수평 가속은 크기를 거의 안 바꿔 축별로 본다)

   일정 속도 직진은 IMU로 정지와 구분할 수 없지만, 그때는 실제 각속도·가속도도 0이라 바이어스가 틀리지 않는다.
   **보정이 끝나기 전에는 `/imu/data`를 내지 않는다** (아래 폴백 제외).
2. **보정 폴백**: 계속 움직여 보정이 `max_calibration_attempts`번(기본 5번, 약 10초) 연속 실패하면 바이어스 0으로 발행을 시작하고 WARN을 한 번 남긴다.
   미보정으로 내는 동안에도 보정을 계속 시도해, 정지 구간이 생기면 그때 보정값으로 바꾼다 (INFO). `0`이면 보정될 때까지 발행하지 않는다.
   하네스 자동 실행에서 IMU가 오류 없이 영영 안 나오는 것을 막는다.
3. **저역통과**: 1차 필터, 가속도 5 Hz. **자이로는 끈다** (`gyro_cutoff_hz: 0`, 아래 실측).
4. **공분산**: 센서 노이즈 σ²(자이로 2e-4, 가속도 1.7e-2, `sensors.yaml`과 같은 값)
   - 보정 후: σ² × (1 + 1/N) (+ 자이로만 하한 `gyro_variance_floor` 1e-7). 1/N은 2초 보정 평균의 남은 불확실성이다.
   - 미보정(폴백): σ² + σ_bias² (자이로 0.01 rad/s, 가속도 0.2 m/s²). 바이어스를 모르니 EKF가 덜 믿게 한다.

**자이로 저역통과를 끈 이유 (#76·#81 IMU 분산비)**: 자이로 노이즈가 σ 2e-4 rad/s로 작아 거를 게 거의 없는데,
20 Hz(τ≈8 ms) 지연은 회전 가속(최대 3.2 rad/s²) 때 순간 0.025 rad/s까지 틀린다.
같은 주행에서 두 설정을 동시에 돌려 GT 위치 미분 각속도와 비교했다 (GT twist는 한 샘플 늦어 쓰지 않음, amr_gazebo README).

| 완만한 주행 (직진 → 제자리 회전 → 복귀) | 실제 σ [rad/s] | 정속 구간 σ | 가감속 구간 σ | 보고 σ | 분산비 |
| --- | --- | --- | --- | --- | --- |
| 저역통과 20 Hz (이전) | 0.00331 | 0.00028 | 0.0229 | 0.00020 | 273 |
| 저역통과 끔 | 0.00035 | 0.00020 | 0.0020 | 0.00020 | 3.0 |
| 저역통과 끔 + 하한 1e-7 (현재) | 0.00035 | | | 0.00037 | 약 0.9 |

정속 구간 오차는 센서 노이즈와 같고, 남는 오차는 가감속 순간뿐이라 하한으로 맞췄다 (인계 기준 분산비 0.5~2, #81).
같은 측정에서 휠 오도메트리 ω는 분산비 0.93(완만)·1.15(급함)로 이미 맞아 바꾸지 않았다.
5. 자기장 센서가 없어 방향은 추정하지 않는다 (`orientation_covariance[0] = -1`, REP 145).

Gazebo 자이로 바이어스(7.5e-6 rad/s)는 2초 보정 정밀도(σ/√200 ≈ 1.4e-5)보다 작아 사실상 구분되지 않는다. 가속도 바이어스(0.1 m/s²)는 제거된다.

### Depth 포인트클라우드 (`config/sensor_filters.yaml`, 명세 2영역 "Depth 포인트클라우드 변환 + 다운샘플링")

1. **솎기**: 가로·세로 `stride` 2픽셀마다 하나 (640×480 → 320×240). 10 m에서 픽셀 간격이 약 6 cm라 복셀 5 cm와 비슷해 잃는 정보가 적다
2. **거리 필터**: 깊이 z가 0.3~10 m 밖이거나 NaN·inf인 픽셀을 뺀다 (`sensors.yaml` `rgbd_camera` 클립 거리)
3. **역투영 (Pinhole)**: x = (u − cx)·z/fx, y = (v − cy)·z/fy. K는 `camera_info`에서 받는다 (fx = fy = 337.2, cx 320, cy 240). 점은 광학 프레임(z 전방·x 오른쪽·y 아래) 기준이고 받는 쪽이 TF로 바꾼다
4. **복셀 다운샘플**: 5 cm 복셀마다 점들의 평균 하나 (`voxel_size`, costmap 해상도와 같게). `min_points_per_voxel`을 올리면 튄 픽셀이 지워지지만 먼 면도 같이 지워져 기본 1
5. **주기**: Depth는 30 Hz로 오지만 `max_rate_hz` 10 Hz까지만 처리한다 (Nav2 costmap 갱신 5~10 Hz)

- Gazebo의 `camera/points`는 점 좌표축이 frame_id(광학 프레임)와 달라 쓰지 않는다 (amr_description README "센서 검증")
- **launch 기본은 끈다** (`depth_cloud:=true`로 켠다). 받는 노드가 아직 없고(Nav2 costmap은 LiDAR만, 인지는 Depth 영상을 바로 씀), 5대 스택은 카메라를 끄고 CPU를 잰다. 낮은 장애물(팔레트·포크)용 costmap 레이어로 붙일지는 이진과 정한다

| 측정 (노트북, 640×480 합성 영상: 바닥 0.3~10 m + 정면 3 m 면, 노이즈 σ 2 cm) | 점 | 처리 시간 |
| --- | --- | --- |
| 원본 | 307,200 | — |
| 솎기만 (stride 2) | 65,702 | 4.1 ms |
| **기본 (stride 2 + 복셀 5 cm)** | **12,756 (원본의 4.2%)** | **14.4 ms** |
| stride 1 + 복셀 5 cm | 17,752 | 62.1 ms |

- 노드 확인 (Docker, sim 없이 합성 Depth 320×240 + `camera_info`를 27 Hz로 발행): `camera/depth/points` 8.7 Hz(상한 10 Hz), 12 ms/장, frame `amr_01/camera_optical_frame`, 2 m 벽의 평균 z 2.000 m
- 640×480(1.2 MB)는 이 시험의 Python 발행기에서 DDS 전달이 대부분 빠져 노드 주기를 재지 못했다. Gazebo 브리지(C++) 입력으로 sim에서 주기·점 수를 확인하는 것이 남았다

### 엔코더 측정 모델

Gazebo에는 엔코더 센서가 없어 실제 바퀴 각도에 오차를 넣는다 (PR #26 민지 리뷰).

1. **양자화**: 각도를 2π/4096 rad 단위로 내림 (바퀴 둘레 기준 0.15 mm)
2. **계통 오차**: 좌우 바퀴 반지름 배율 (1 + N(0, 0.001))을 실행마다 한 번 뽑아 고정
3. **무작위 오차**: 바퀴마다 이동 거리 Δs에 N(0, k²·|Δs|) → 누적 σ = k·√D, 갱신 주기와 무관

공분산은 같은 가정(바퀴 이동 거리 분산 k²·|Δs|)으로 Siegwart 모델로 전파한다. 계통 오차는 평균이 0이 아니라 공분산에 넣지 않는다.

`seed`를 같게 주면 계통 오차(반지름 배율)는 똑같이 재현된다. 무작위 오차는 sim 타이밍에 따라 틱이 넘어가는 시점이 달라 실행마다 조금씩 다르다.

## 파라미터

`config/odometry.yaml`. 파라미터 변경에 재빌드가 필요 없다.

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `wheel_radius`, `wheel_separation` | 0.1, 0.34 m | `amr_description/urdf/properties.xacro`와 같은 값 |
| `left_wheel_joint`, `right_wheel_joint` | `left_wheel_joint`, `right_wheel_joint` | 네임스페이스 접두어 없이. 끝부분으로 찾는다 |
| `odom_topic` | `odom` | 출력 토픽 |
| `odom_frame`, `base_frame` | `odom`, `base_footprint` | 메시지의 프레임 이름. 앞에 `frame_prefix`(launch가 `<ns>/`로 채운다)가 붙는다 |
| `publish_tf` | `false` | D4: EKF가 TF를 발행 |
| `publish_rate` | 50 Hz | `joint_states`는 받을 때마다 적분하고 발행만 묶는다 (지금 입력도 50 Hz라 한 번씩 낸다) |
| `twist_variance_floor` | 1e-4 | 정지 중 속도 공분산 하한 |
| `encoder.ticks_per_rev` | 4096 | 명세 |
| `encoder.wheel_radius_scale_stddev` | 0.001 | 계통 오차 σ (D9 B안, 이전 0.005) |
| `encoder.distance_noise_k` | 0.005 m^½ | 무작위 오차. 바퀴당 10 m에서 1σ ≈ 1.6 cm (D9 B안, 이전 0.01) |
| `encoder.seed` | 0 | 0이면 실행마다 무작위 |
| `encoder.noise_enabled` | `true` | `false`면 양자화만 |

#### k 값 (0.032 → 0.01 → 0.005로 낮춘 이유)

`distance_noise_k`는 **바퀴마다** 적용된다. #26 초안의 "k = 0.032면 10 m에 1σ ≈ 1%"는 바퀴 하나의 이동 거리
기준이라 맞지만, 로봇 위치는 좌우 바퀴 오차의 **차이**가 방향 오차가 되고 그게 옆 방향 오차로 쌓인다.
바퀴 간격이 0.34 m로 좁아 이 증폭이 크다.

10 m 직진 기준 계산값 (b = 0.34 m):

| k [m^½] | 바퀴 하나 거리 σ | 로봇 전진 σ | 로봇 방향 σ | 로봇 옆 방향 σ |
| --- | --- | --- | --- | --- |
| 0.032 (#26 초안) | 10.1 cm (1.0%) | 7.2 cm | 24.1° | 2.43 m (24%) |
| 0.01 (D9 전) | 3.2 cm | 2.2 cm | 7.5° | 0.76 m (7.6%) |
| **0.005 (현재, D9 B안)** | 1.6 cm | 1.1 cm | 3.7° | 0.38 m (3.8%) |
| 0.003 | 0.95 cm | 0.67 cm | 2.3° | 0.23 m (2.3%) |

- 바퀴 하나 거리 k·√D, 로봇 전진 k·√(D/2), 방향 √2·k·√D / b, 옆 방향 (k/b)·√(2D³/3)
- 옆 방향 오차는 방향 오차가 누적된 결과라 거리의 1.5제곱으로 커진다.
- 0.01은 출발점이었고, 아래 드리프트 실험(D9) 결과로 0.005로 낮췄다.

아래는 sim과 같은 6 m 경로를 Gazebo 없이 seed 300개로 돌린 결과다 (중앙값 / 95% 값).

| k | 계통 σ | 위치 오차 [cm] | 방향 오차 [°] | 공분산 방향 σ [°] |
| --- | --- | --- | --- | --- |
| 0.032 | 0.5% | 46.7 / 96.4 | 13.3 / 41.4 | 21.7 |
| 0.01 (D9 전) | 0.5% | 16.5 / 35.6 | 6.5 / 17.5 | 6.0 |
| 0 | 0.5% | 8.7 / 23.9 | 5.0 / 13.2 | 0 |
| 0.01 | 0 | 14.0 / 30.0 | 3.8 / 12.4 | 6.0 |
| 0.005 | 0.2% | 8.0 / 16.4 | 2.9 / 7.9 | 3.0 |

- 계통 오차를 빼면(계통 σ 0) 방향 오차 중앙값 3.8°가 공분산 σ 6°의 정규분포 중앙값(|N(0, 6°)| ≈ 4.0°)과 맞는다.
- k를 낮춘 뒤에는 계통 오차(0.5%)의 몫이 크다. 계통 오차는 공분산에 들어가지 않으므로 EKF가 방향을 과신할 수 있다.

#### 드리프트 실험 (D9) → B안: "공장 보정한 로봇" 가정

인계 계약(#81) "오도메트리 드리프트" 기준을 정하려고 UMBmark 방식으로 쟀다. 메인 통로에서 10 m × 10 m 사각형(40 m)을
GT를 보며 정확히 돌고 출발점에 돌아왔을 때 odom 위치·방향 오차를 본다. 반시계·시계 × seed 10개 = 20회, 노이즈 끈 기준선 2회.

| D9 전 설정 (σ 0.5%, k 0.01), Gazebo | 위치 오차 | 이동 거리 대비 | 방향 오차 |
| --- | --- | --- | --- |
| 노이즈 끔 (시뮬레이터 자체 오차) | 19 cm | 0.48% | 1.6° |
| 노이즈 켬, 중앙값 | 2.5 m | 6.3% | 20° |
| 노이즈 켬, 상위 10% | 6.2 m | 15% | 57° |
| 최악 (seed 3, 좌우 반지름 차이 2.3%) | 17.5 m | 44% | 156° |

- 대부분 좌우 바퀴 반지름 차이(계통 오차) 때문이다. 바퀴 간격 0.34 m라 좌우가 0.24%만 달라도 40 m에 방향이 약 17° 틀어진다
- 보정한 실제 AMR은 보통 이동 거리의 1~2%다. D9 전 설정은 "바퀴 보정 안 한 로봇" 수준이고, 계통 오차가 공분산에 안 들어가
  나쁜 seed에서는 실제 오차가 보고 공분산의 3~10배였다 (EKF가 odom을 과신)
- B안으로 바꾼다 (민지 동의, 10/8 위치 오차 정리): 계통 σ 0.5% → **0.1%**, k 0.01 → **0.005**

같은 사각형을 Gazebo 없이 엔코더 모델만으로 seed 300개 × 두 방향 돌린 값 (중앙값 / 상위 10%):

| 설정 | 위치 오차 (이동 거리 대비) | 방향 오차 |
| --- | --- | --- |
| D9 전 (σ 0.5%, k 0.01) | 10.7% / 24.1% | 32.4° / 81.0° |
| **B안 (σ 0.1%, k 0.005)** | **3.0% / 6.9%** | **8.2° / 19.8°** |
| σ 0.1%, k 0.003 (참고) | 2.3% / 5.6% | 6.9° / 17.3° |

- 모델만 돌린 값은 Gazebo 실측(6.3%, 20°)보다 약 1.6배 크게 나오지만(seed 수와 실제 주행 차이), 설정끼리의 비율은 쓸 수 있다.
  B안은 위치 약 3.6배, 방향 약 4배 줄어 Gazebo에서는 약 2%, 5~8°로 예상한다
B안으로 Gazebo 실험을 다시 돌린 결과 (10/9, `experiments/odom_drift`):

| B안 (σ 0.1%, k 0.005), Gazebo | 위치 오차 | 이동 거리 대비 | 방향 오차 |
| --- | --- | --- | --- |
| 노이즈 켬, 중앙값 | 1.14 m | 2.8% | 7.7° |
| 노이즈 켬, 상위 10% | 2.3 m | 5.8% | 16.7° |
| 최악 (seed 3, 좌우 반지름 차이 0.46%) | 5.7 m | 14.3% | 40° |

- 예상(약 2%, 5\~8°)보다 위치가 조금 크다. 보고 공분산과는 맞는다: NEES 중앙값 위치 2.01(기대 2), 방향 1.01(기대 1)
- **D9 기준값** (명세서 8-2절): 40 m 복귀 위치 중앙값 ≤ 3%, 상위 10% ≤ 6%, 방향 중앙값 ≤ 8°. 자세한 결과는 `experiments/odom_drift/README.md`

## 검증 (sim, 월드 v0, 6 m 주행: 직진 4 m → 제자리 90° → 곡선 2 m)

기준: Gazebo DiffDrive odom (같은 바퀴 각도로 계산한 이상적 오도메트리, 지금 이름 `/<ns>/diff_drive/odom`)

| 조건 | 위치 차이 | 방향 차이 | 공분산 방향 σ |
| --- | --- | --- | --- |
| `encoder_noise:=false` (양자화만) | 0.01 cm | 0.00° | 0.6° (하한) |
| k 0.01, `encoder_seed:=42` | 25.5 cm | −15.7° | 5.9° |
| k 0.01, `encoder_seed:=7` | 21.7 cm | −11.2° | 6.0° |

노이즈 포함 결과는 위 seed 300개 분포의 95% 범위 안이다.

- 발행 50.0 Hz (sim 시간), frame `amr_01/odom` → `amr_01/base_footprint`
- `publish_tf:=false`면 `/tf` 발행 노드에 `wheel_odometry`가 없고, `true`면 있다

### 필터 검증 (sim, 월드 v0, 스폰 위치 정지 3초)

| 항목 | 원본 (`*_raw`) | 필터 후 |
| --- | --- | --- |
| 가속도 평균 [m/s²] | (0.099, 0.099, 9.899) | (−0.002, 0.000, 9.806) — 기대 (0, 0, 9.807) |
| 가속도 σ [m/s²] | 0.016~0.018 | 0.006~0.007 |
| 자이로 σ [rad/s] | 1.9e-4~2.0e-4 | 1.2e-4~1.3e-4 |
| `/imu/data` 주기 | 100 Hz | 100 Hz |
| 스캔 유효 빔 | 640 / 720 | 637 / 720 (아웃라이어 제거 3) |
| `/scan` 주기 | 10 Hz | 10 Hz |

제자리 회전 시 `/imu/data` 적분 yaw는 Gazebo 실제 yaw와 같다 (+2.638 rad vs +2.638 rad).

## 실행

```bash
# sim이 떠 있는 상태에서
ros2 launch amr_odometry odometry.launch.py

ros2 launch amr_odometry odometry.launch.py publish_tf:=true        # EKF 없이 단독 시험
ros2 launch amr_odometry odometry.launch.py encoder_seed:=42        # 계통 오차 재현
ros2 launch amr_odometry odometry.launch.py encoder_noise:=false    # 이상적 엔코더
```

```bash
# LiDAR·IMU 필터 (센서 브리지가 떠 있어야 한다). 시작 후 2초 동안 로봇을 움직이지 않는다
ros2 launch amr_odometry sensor_filters.launch.py
# Depth 포인트클라우드도 (sim을 enable_camera:=true로). RViz PointCloud2 표시에 camera/depth/points
ros2 launch amr_odometry sensor_filters.launch.py depth_cloud:=true
ros2 topic hz /amr_01/camera/depth/points
```

## 테스트

```bash
colcon test --packages-select amr_odometry
```

`test_kinematics.py`(직진·제자리 회전·원호 닫힌 해, 공분산 대칭·증가·주기 무관), `test_encoder_model.py`(양자화, ±π 넘김, 계통 오차 재현·분포, 누적 σ = k·√D가 주기와 무관).
`test_depth_cloud.py`(벽 역투영이 Pinhole 좌표·FOV와 맞음, 범위 밖·NaN·inf 제거, 솎기, 복셀 평균·끔·고립 복셀 제거, 벽이 복셀 칸 수로 줄어듦, 32FC1 행 패딩·16UC1 mm·0 = 측정 없음, 설정 검사),
`test_scan_filter.py`(REP 117 표시, 각도 마스크, 외톨이 점·먼 비스듬한 벽·노이즈 벽), `test_imu_filter.py`(저역통과 시정수, 자이로 저역통과 기본 꺼짐(지연 없음), 보정 후 분산·하한, 바이어스 복원, 움직이면 재보정, 보정 전 출력 없음).
