# 노드 API 명세

> 원 명세서 요구사항: 각 노드의 토픽·서비스·액션 인터페이스를 명세한다. 인터페이스가 바뀌는 PR은 이 문서를 같은 PR에서 갱신한다.

## 1. 이름 규칙

| 대상 | 규칙 | 예 |
| --- | --- | --- |
| 로봇 네임스페이스 | `amr_<2자리 번호>` | `amr_01` |
| 로봇 토픽 | 노드는 상대 이름을 쓰고, 네임스페이스는 bringup이 부여 | `/amr_01/scan`, `/amr_01/odom` |
| 도메인 토픽 | `<도메인>/<이름>` | `/amr_01/perception/objects` |
| Fleet 전역 토픽 | `/fleet/<이름>` | `/fleet/task_assignments` |
| TF 프레임 | `<네임스페이스>/<프레임>` | `amr_01/base_link` |
| 메시지 타입 | PascalCase, `amr_msgs` | `amr_msgs/msg/DetectedObject3DArray` |

표준 토픽(`scan`, `odom`, `cmd_vel`, `tf`, `map`)은 ROS 관례 이름을 그대로 쓴다.

## 2. TF 트리 (로봇별)

```
map
└── amr_0N/odom            (map→odom: ekf_global, 민지)
    └── amr_0N/base_footprint   (odom→base_footprint: ekf_local, 품질은 지수 책임)
        └── amr_0N/base_link              (0, 0, 0.18)  몸체 중심
            ├── amr_0N/lidar_link         (0.15, 0, 0.2)
            ├── amr_0N/camera_link        (0.18, 0, 0.25)
            │   └── amr_0N/camera_optical_frame  rpy (-π/2, 0, -π/2)
            ├── amr_0N/imu_link           (0, 0, 0.1)
            ├── amr_0N/left_wheel_link    (0,  0.17, -0.08)
            ├── amr_0N/right_wheel_link   (0, -0.17, -0.08)
            ├── amr_0N/front_caster_link  ( 0.22, 0, -0.15)
            └── amr_0N/rear_caster_link   (-0.22, 0, -0.15)
```

좌표는 부모 프레임 기준 (x, y, z) [m]. 센서 위치는 원 명세서 TF 예시값이며, 1주차 URDF 골격에서 `view_frames`로 위 구조를 확인했다. 위치추정까지 띄운 전체 트리 확인은 [2-2절](#2-2-전체-tf-트리-확인-view_frames-107).
센서 위치(extrinsic)는 2주차 센서 플러그인에서 위 값 그대로 확정했고, 값은 `amr_description` `config/extrinsics.yaml` 한 곳에 있다 (확인 절차: [amr_description README "센서 캘리브레이션"](../src/simulation/amr_description/README.md#센서-캘리브레이션)). 센서 메시지의 `frame_id`는 위 링크 이름과 같다 (`lidar_link`, `imu_link`, `camera_optical_frame`, sim에서 확인).

### 2-1. TF 발행 주체 (D4, A안: EKF 두 개)

`map→odom`과 `odom→base_footprint`는 각각 한 노드만 발행한다. 근거와 비교안은 [localization.md 1절](algorithms/localization.md#tf-발행-구성-d4-a안-확정)을 따른다.

| TF | 발행 노드 | 입력 | 끄는 설정 |
| --- | --- | --- | --- |
| `world → map` | `amr_bringup system.launch.py` (`static_transform_publisher`, 10/13) | `map_origin_in_world` | `localization:=off`면 안 띄움. `ground_truth`(식당 시연 녹화 전용, 물류센터 KPI에는 안 씀 - amr_localization README)도 이 TF를 쓴다 |
| `map → odom` | `ekf_global` (민지) | `odom`, `imu/data`, `amcl_pose` | AMCL `tf_broadcast: false` |
| `odom → base_footprint` | `ekf_local` (민지) | `odom`, `imu/data` (전역 입력 없음) | `amr_odometry` `publish_tf: false`, Gazebo DiffDrive `publish_odom_tf:=false` |

- EKF의 `base_link_frame`은 `base_footprint`로 둔다 (위 TF 트리 기준).
- `world → map`은 지도 원점(Gazebo world에서 본 `map` 원점)을 TF 하나로 내는 것이다. world 좌표로 적은 설정(`zones.yaml`
  등)을 쓰는 노드는 원점 값을 복사하지 말고 이 TF를 조회한다 (구역 클라이언트 `zones_frame:=world`). `world`는 TF 트리의 새
  뿌리가 되고, Gazebo 정답 토픽(`ground_truth/odom`)의 `frame_id`와 같은 이름이다.
- `amr_odometry`의 `publish_tf`는 기본 `false`다. EKF 없이 오도메트리만 단독으로 시험할 때만 `true`로 켠다.
- EKF 없이 sim만 띄우면 Gazebo DiffDrive가 `odom → base_footprint`를 발행한다 (`publish_odom_tf` 기본 `true`). EKF를 띄울 때는 `sim.launch.py publish_odom_tf:=false`로 끈다.

### 2-2. 전체 TF 트리 확인 (`view_frames`, 10/7)

위치추정 스택 전체를 띄우고 `ros2 run tf2_tools view_frames`로 뽑았다 (`amr_01`, 지도 v0, sim 시간 기준).

![TF 트리 view_frames](reports/tf_tree.png)

원본: [reports/tf_tree.gv](reports/tf_tree.gv) (graphviz). ROS 2 Humble tf2는 발행 노드 이름을 기록하지 않아 그림의 Broadcaster는 전부 `default_authority`로 나온다. 발행 주체는 아래 표처럼 노드 목록과 설정으로 확인했다.

| TF | 발행 | 토픽 | 주기 (측정) |
| --- | --- | --- | --- |
| `map → amr_01/odom` | `ekf_global` | `/tf` | 50.4 Hz (`frequency: 50`) |
| `amr_01/odom → amr_01/base_footprint` | `ekf_local` | `/tf` | 50.4 Hz (`frequency: 50`) |
| `base_link → left/right_wheel_link` | `robot_state_publisher` (`joint_states`) | `/tf` | 20.4 Hz |
| `base_footprint → base_link`, `base_link → 센서·캐스터`, `camera_link → camera_optical_frame` | `robot_state_publisher` | `/tf_static` | 한 번 (transient local) |

확인한 것:

- **프레임마다 부모가 하나다.** `map → odom → base_footprint`가 끊김 없이 이어지고 로봇 링크 9개(몸체·바퀴 2·캐스터 2·센서 4)가 모두 `base_footprint` 아래에 있다.
- **`map→odom`·`odom→base_footprint`를 EKF만 낸다 (2-1절).** AMCL은 `/tf` 발행자로 잡히지만(브로드캐스터를 만들어 둠) `tf_broadcast: false`라 내지 않는다. 두 TF 주기가 EKF `frequency`(50 Hz)와 같다. DiffDrive TF는 `publish_odom_tf:=false`면 브리지를 만들지 않는다 (`spawn_robot.launch.py`).
- **`/tf_static` 값이 위 2절 트리와 같다.** `base_link` (0, 0, 0.18), `lidar_link` (0.15, 0, 0.2), `camera_link` (0.18, 0, 0.25), `imu_link` (0, 0, 0.1), 캐스터 (±0.22, 0, −0.15), `camera_optical_frame` 회전 쿼터니언 (0.5, −0.5, 0.5, −0.5) = rpy (−π/2, 0, −π/2).
- **센서 `frame_id`가 링크 이름과 같다.** `/amr_01/scan` → `amr_01/lidar_link`, `/amr_01/imu/data` → `amr_01/imu_link`.
- **`map`에서 센서까지 변환이 된다.** 로봇을 조금 돌린 뒤 `tf2_echo map amr_01/base_footprint` = (0.504, 0.147, 0), yaw 29.9°일 때 `tf2_echo map amr_01/lidar_link` = (0.634, 0.222, 0.380). (0.15, 0)을 29.9° 돌려 더한 값, 높이 0.18 + 0.2와 같다.

다시 뽑는 법 (컨테이너 안, 각각 다른 터미널):

```bash
ros2 launch amr_gazebo sim.launch.py gui:=false rviz:=false publish_odom_tf:=false
ros2 launch amr_odometry odometry.launch.py
ros2 launch amr_odometry sensor_filters.launch.py
ros2 launch amr_localization localization.launch.py
ros2 run tf2_tools view_frames            # frames_<시각>.pdf / .gv
dot -Tpng frames_*.gv -o tf_tree.png
```

카메라는 꺼도(`enable_camera:=false`) `camera_link`·`camera_optical_frame` TF는 URDF에서 그대로 나온다.

## 3. 합의가 필요한 경계 (P0 확정 대상)

| 경계 | 담당 | 결정할 것 |
| --- | --- | --- |
| 인식 결과 메시지 | 연우 ↔ 이진·지수 | 3D 객체 메시지(class, confidence, PoseWithCovariance) — Costmap·BT가 소비. 초안: [4절](#4-amr_msgs-인터페이스-초안) |
| 중앙 ↔ 분산 Fleet | 하연 ↔ 이진 | 작업 할당·확인, 구역 허가, 경매 메시지, 서버 heartbeat. 초안: [4절](#4-amr_msgs-인터페이스-초안) |
| 하네스 지표 | 민지 ↔ 하연 | 수집 지표와 로그 포맷 (명세서 1-4절 측정 절차 표 기준, 합의: [tools/harness/README.md](../tools/harness/README.md#로그-포맷)) |
| 매핑 → 위치추정 인계 | 지수 → 민지 | 지도 파일, `/odom`·`/scan`·`/imu/data` 합격 조건, 센서 노이즈 파라미터 변경 통보 ([명세서 8-2절](project-spec.md#8-2-매핑위치추정-분업-지수--민지)) |

## 4. amr_msgs 인터페이스 (초안)

> 상태: 9/28 회의 결과 반영. 대주제별 검토자 승인 후 "초안" 표시를 뗀다. 필드 정의와 주석은 [src/interfaces/amr_msgs/](../src/interfaces/amr_msgs/)의 `.msg`·`.action` 파일이 기준이다.

### 4-1. 대주제와 검토자

변경 절차는 [CONTRIBUTING 5절](../.github/CONTRIBUTING.md#5-인터페이스-변경-절차-amr_msgs)을 따른다. 발행·구독 담당자 전원의 승인이 필요하다.

| 대주제 | 인터페이스 | 한 줄 설명 | 필수 검토 | 참고 검토 |
| --- | --- | --- | --- | --- |
| 공통 | `ErrorInfo` | 오류 코드 + 설명. 할당 거부, 작업 실패에 쓴다 | 전원 | — |
| 인식 | `DetectedObject3D`, `DetectedObject3DArray` | 카메라로 본 것 (한 장면, ID 없음) | 연우, 이진, 지수 | — |
| 추적 | `TrackedObstacle`, `TrackedObstacleArray` | 시간에 걸쳐 따라가는 장애물 (ID, 속도, 크기) | 연우, 이진 | — |
| 추적 | `CollisionRisk`, `CollisionRiskArray` | 장애물과 이 로봇의 충돌 위험 (TTC) | 연우 | 이진 |
| 안전 | `SafetyStatus` | 감속·정지 여부와 원인 | 연우, 이진, 지수 | — |
| 안전 | `StopReason` | 로봇이 지금 서 있는 이유 하나 (`reason` 13종: 대기·복구·막힘·이동 등). 작성자는 `amr_safety` escape 노드뿐 | 연우, 하연, 지수, 민지 | 이진 |
| Fleet 서버 → 로봇 | `Task`, `TaskAssignment`, `FleetHeartbeat`, `ZoneGrant`, `FleetTaskTable`, `TaskRecord` | 작업 할당, 서버 생존 신호, 구역 허가, 전체 작업 현황 | 지수, 이진 | 민지 |
| Fleet 로봇 → 서버 | `TaskAssignmentAck`, `TaskStatus`, `RobotState`, `ZoneRequest` | 할당 확인, 작업 진행 보고, 로봇 상태, 구역 진입 요청 | 지수 | 민지 |
| Fleet 분산 | `TaskAuction`, `TaskBid`, `RobotFleetMode` | 서버 장애 시 로봇끼리 경매, 하이브리드 로봇별 모드 | 이진 | 민지 |
| Fleet 혼잡도 | `ZoneCongestion`, `ZoneCongestionArray` | 구역별 사람 수와 혼잡도 0~1 (식당 시연, 4-5절) | 이진, 연우 | — |
| 로봇 내부 | `Dock` (action) | 도킹 | 지수 | — |

9/28 회의에서 `TrafficCommand`는 `ZoneRequest`·`ZoneGrant`로 대체했다. 서버가 WAIT를 밀어 보내는 방식은 WAIT가 유실되면 로봇이 그대로 교차로에 들어가기 때문에, "허가 없으면 진입 금지"로 기본값을 뒤집었다 (VDA 5050 v3 zone, RMF MutexGroup).

### 4-2. 토픽·액션 목록

로봇 토픽은 상대 이름으로 쓰고 네임스페이스는 bringup이 붙인다(예: `perception/objects` → `/amr_01/perception/objects`). Fleet 토픽은 `/fleet/`로 시작하는 절대 이름이라 로봇 네임스페이스 안의 노드도 같은 토픽을 쓴다.

| 대주제 | 이름 | 종류 | 타입 | 발행 (서버) | 구독 (클라이언트) | 발행 시점 |
| --- | --- | --- | --- | --- | --- | --- |
| 인식 | `perception/objects` | 토픽 | `amr_msgs/msg/DetectedObject3DArray` | `amr_detection` | `amr_tracking`, Costmap, `amr_bt` | 카메라 프레임마다 |
| 추적 | `perception/obstacles` | 토픽 | `amr_msgs/msg/TrackedObstacleArray` | `amr_tracking` | `amr_safety`, DWA | 추적 주기마다 |
| 추적 | `perception/collision_risks` | 토픽 | `amr_msgs/msg/CollisionRiskArray` | `amr_tracking` | `amr_safety`, DWA(`amr_nav2_plugins`, 회피 모드 트리거) | 추적 주기마다 |
| 주행 | `dwa/avoid_mode` | 토픽 (transient local) | `std_msgs/msg/Bool` | DWA(`amr_nav2_plugins`) | 기록(I17), 대시보드 | 회피 모드가 바뀔 때, 활성화 때 한 번 ([navigation.md 4-10절](algorithms/navigation.md)) |
| 안전 | `safety/status` | 토픽 | `amr_msgs/msg/SafetyStatus` | `amr_safety` | `amr_control`, `amr_bt`, `amr_fleet_manager`, 대시보드 | 바뀌면 즉시, 그 외 10 Hz |
| 안전 | `safety/estop` | 서비스 | `std_srvs/srv/SetBool` | `amr_safety` | 대시보드, 운영자, RViz2 E-Stop 버튼(`amr_safety` `estop_button`) | 요청 시 |
| Fleet | `/fleet/task_requests` | 토픽 | `amr_msgs/msg/Task` | 작업 생성기(`amr_fleet_manager` `task_generator`), 대시보드(회수 호출, [4-6절](#4-6-회수-호출-빈-그릇-회수-tasktype_collect)) | `amr_fleet_manager` | 요청 시 |
| Fleet | `/fleet/task_assignments` | 토픽 | `amr_msgs/msg/TaskAssignment` | `amr_fleet_manager` | `amr_bt` | 할당·취소 시, Ack 없으면 재전송 |
| Fleet | `/fleet/heartbeat` | 토픽 | `amr_msgs/msg/FleetHeartbeat` | `amr_fleet_manager` | 각 로봇, `amr_fleet_decentralized` | 고정 주기 |
| Fleet | `/fleet/zone_grants` | 토픽 | `amr_msgs/msg/ZoneGrant` | `amr_fleet_manager` | `amr_zone_client`. 네임스페이스 안 `fleet/zone_grants`(장애 주입기 중계본) | 요청에 대한 응답, 차례가 오면 |
| Fleet | `/fleet/task_table` | 토픽 | `amr_msgs/msg/FleetTaskTable` | `amr_fleet_manager` | `amr_fleet_decentralized`, 대시보드 | 고정 주기 |
| 로봇 | `/fleet/task_assignment_acks` | 토픽 | `amr_msgs/msg/TaskAssignmentAck` | `amr_bt` | `amr_fleet_manager`, 하네스 | 할당·취소를 받을 때마다 |
| 로봇 | `/fleet/robot_states` | 토픽 | `amr_msgs/msg/RobotState` | 각 로봇 (`amr_bt`, 안) | `amr_fleet_manager`, `amr_fleet_decentralized`, 대시보드 | 1~5Hz |
| 로봇 | `/fleet/task_status` | 토픽 | `amr_msgs/msg/TaskStatus` | `amr_bt` | `amr_fleet_manager`, 대시보드, 하네스 | 상태·단계가 바뀔 때 |
| 로봇 | `/fleet/zone_requests` | 토픽 | `amr_msgs/msg/ZoneRequest` | `amr_zone_client` (이진, D6) | `amr_fleet_manager` | 경로 기준 구역 경계 3 m 앞, 대기·통과 중 1초마다 (연장), 나올 때 |
| 분산 | `/fleet/task_auctions` | 토픽 | `amr_msgs/msg/TaskAuction` | `amr_fleet_decentralized` (경매인 로봇) | `amr_fleet_decentralized` (장애 주입 실험에서는 네임스페이스 안 `fleet/task_auctions` 중계본) | 서버 장애 중 미할당 작업이 있을 때 |
| 분산 | `/fleet/task_bids` | 토픽 | `amr_msgs/msg/TaskBid` | `amr_fleet_decentralized` | `amr_fleet_decentralized` (장애 주입 실험에서는 네임스페이스 안 `fleet/task_bids` 중계본) | 경매 진행 중 |
| 하이브리드 | `/fleet/robot_modes` | 토픽 | `amr_msgs/msg/RobotFleetMode` | `amr_fleet_decentralized` (`fleet_mode:=hybrid`) | `amr_fleet_manager`, `amr_fleet_decentralized`, 하네스 | 1 Hz와 바뀔 때. 로봇 → 모두라 장애를 주입하지 않는다 ([architecture.md 5-2절](architecture.md#5-2-하이브리드-폴백-연구-1-비교군-1016-하연-설계)) |
| 혼잡도 | `/fleet/congestion` | 토픽 | `amr_msgs/msg/ZoneCongestionArray` | `amr_fleet_manager` `congestion_node` | `amr_fleet_manager`(할당), 대시보드 | 2 Hz ([4-5절](#4-5-혼잡도-d1-115-민지-제안)) |
| 혼잡도 | `/fleet/congestion_mask` | 토픽 (transient local) | `nav_msgs/msg/OccupancyGrid` | `amr_fleet_manager` `congestion_node` | Nav2 costmap 필터 (keepout·speed) | 2 Hz |
| 혼잡도 | `/fleet/congestion_keepout_info`, `/fleet/congestion_speed_info` | 토픽 (transient local) | `nav2_msgs/msg/CostmapFilterInfo` | `amr_fleet_manager` `congestion_node` | Nav2 costmap 필터 | 시작할 때 한 번 |
| 혼잡도 | `/fleet/congestion_health` | 토픽 | `diagnostic_msgs/msg/DiagnosticArray` | `amr_fleet_manager` `congestion_node` (`source:=cctv`) | 운영자·로그 | 2 Hz, 구역·카메라 상태 ([4-7절](#4-7-푸드코트-수시-충전과-cctv-혼잡도-1129)) |
| CCTV | `/fleet/cctv_people` | 토픽 | `amr_msgs/msg/CctvPeople` | `amr_cctv_perception` `cctv_node` | `congestion_node` (`source:=cctv`) | 카메라마다 인식 주기 (식당 1 Hz) |
| CCTV | `/fleet/cctv_status` | 토픽 | `diagnostic_msgs/msg/DiagnosticArray` | `amr_cctv_perception` `cctv_node` | 운영자·로그 | 1 Hz |
| 로봇 | `docking/dock` | 액션 | `amr_msgs/action/Dock` | `amr_docking` | `amr_bt` | BT가 요청할 때 |
| 로봇 | `aruco_pose` | 토픽 | `geometry_msgs/msg/PoseWithCovarianceStamped` | `amr_docking` `aruco_localizer` | `kidnap_recovery` (연결 예정, 민지) | 위치를 잃었을 때(복구 상태 ≠ tracking) 마커판이 보이면 최대 5 Hz |

서버 → 로봇 토픽(`/fleet/task_assignments`, `/fleet/heartbeat`, `/fleet/zone_grants`, `/fleet/task_table`)은 장애 주입기(`amr_fault_injector`)가 중계하며 지연·손실을 건다.

### 4-3. 공통 규칙

| 항목 | 규칙 |
| --- | --- |
| `robot_id` | 로봇 네임스페이스 이름과 같다 (예: `"amr_01"`) |
| `task_id` | 시스템 전체에서 유일. UUID 권장 (서버 장애 뒤 로봇이 만든 ID가 겹치지 않도록) |
| 좌표계 | 위치는 `header.frame_id` 기준이며 기본 `"map"`. 예외: `perception/obstacles`는 `odom` (DWA 입력, 위치 보정 점프 회피) |
| 방향을 모를 때 | `PoseWithCovariance`의 orientation은 (0, 0, 0, 1), 공분산의 회전 성분 대각은 `1e6`. 소비 측은 위치 3×3 블록만 쓴다 |
| 특수 값 | `inf`: 해당 없음 (예: 충돌 경로가 아님, 장애물 없음) / `NaN`: 계산하지 않음 / `-1`: 관련 트랙 없음 (`related_track_id`) |
| 빈 결과 | 검출·장애물이 없어도 빈 배열로 발행한다. 발행이 끊기면 노드 이상으로 본다 |
| 시각 | 인식 결과의 `header.stamp`는 처리 완료 시각이 아니라 **센서 촬영 시각**이다. 시각 필드는 모두 `builtin_interfaces/Time` |
| 장애 주입기 | 중계할 때 `header.stamp`와 번호 필드(`assignment_id`, `request_id`, `epoch`, `seq`)를 바꾸지 않는다 |
| 명령 번호와 확인 | 서버 명령(`assignment_id`)과 로봇 요청(`request_id`)은 보낸 쪽이 1씩 늘리고, 재전송할 때는 같은 번호를 쓴다. 받는 쪽은 번호를 그대로 되돌려 보낸다(echo). 이미 처리한 번호는 다시 처리하지 않고 확인만 다시 보낸다 |
| 명령 번호 출처 | 번호는 출처마다 따로 늘어나므로 로봇은 **같은 출처끼리만** 크기를 비교한다(작은 번호 무시·중복 확인). 출처는 번호대로 가린다: 1,000,000 미만 = Fleet 서버, `1,000,000 + k × 100,000 + 순번` = 분산 경매로 작업을 수락한 로봇 k가 자기에게 보낸 명령(`amr_fleet_decentralized`, #211). 하이브리드에서 서버·경매 명령이 섞여도 서로를 "작은 번호"로 버리지 않는다. 서버 번호는 1,000,000 미만, 경매 순번은 100,000 미만이어야 한다(넘으면 다른 출처로 읽혀 새 명령으로 다시 처리된다). 서버가 큰 번호대를 쓰는 방식은 중앙 → 분산 → 중앙을 되풀이하면 어느 쪽이든 다시 작아져서 쓰지 않는다(10/16 결정). 참고 구현: `amr_fleet_manager` `robot_sim.AssignmentFilter`, `amr_bt` `assignment_filter.hpp` |
| 서버 재시작 | `FleetHeartbeat.epoch`가 바뀌면 로봇은 **서버 출처의** 명령 번호 기준을 초기화한다. 경매 번호는 서버 재시작과 무관하게 이어진다 |
| 응답 시간 KPI | 판정은 시뮬레이션 시간으로 한다(#274). 실제 시간 값과 연구 1의 지연은, 노드의 `header.stamp`를 쓰지 않고 하네스 기록기가 메시지를 받은 시각을 쓴다. `cmd_time`은 `TaskAssignment` 수신 시각, 확인 왕복 시간은 `TaskAssignment` → `TaskAssignmentAck` 수신 시각 차이. 둘 다 같은 `assignment_id`의 첫 수신 기준이라 재전송 시간이 들어간다 ([하네스 로그 포맷](../tools/harness/README.md#지표-csv)) |
| 작업 로그 | `TaskStatus`의 마지막 이벤트(COMPLETED·FAILED)가 로그 한 줄이 된다. 소요 시간은 `end_time - start_time` |
| 오류 코드 | `ErrorInfo.code` 대역: 100 할당 / 200 주행 / 300 교통 / 400 통신 / 500 작업 수행 / 900 도킹 (`Dock` 결과의 `error_code`, Nav2 DockRobot과 같은 값). 오류가 없으면 `NONE`(0) |

**`class_name` 허용 값**

| 값 | 뜻 | 구분 |
| --- | --- | --- |
| `cargo` | 화물 | 필수 |
| `person` | 사람 (작업자 포함) | 필수 |
| `sign` | 표지판 | 필수 |
| `forklift` | 지게차 | 선택 (연우 확정) |
| `robot` | 다른 AMR | 선택 (연우 확정) |
| `unknown` | 짝지어진 카메라 검출 근거가 모자람 (`TrackedObstacle` 전용) | 고정 |

### 4-4. 쟁점 정리

**9/28 회의에서 정한 것**

| 대주제 | 쟁점 | 결정 |
| --- | --- | --- |
| 추적 | TTC를 `TrackedObstacle`에 둘지 | 분리. `CollisionRisk`로 뺀다 (장애물의 성질이 아니라 이 로봇과의 관계). DWA는 TTC를 쓰지 않는다 → **10/11 변경**: DWA는 TTC를 계산하지 않고 `collision_risks`의 TTC를 회피 모드 트리거(3 s 미만)로만 쓴다 ([명세서 8장](project-spec.md) 역할 분담) |
| 추적 | 장애물 크기를 원으로 할지 사각형으로 할지 | 원(`radius`)으로 시작, 필요하면 확장 |
| 안전 | 감속·정지를 누가 실행하나 | 안전 노드가 `cmd_vel`을 직접 막는다. 제어는 `speed_limit`을 참고해 부드럽게 감속한다 |
| 안전 | `speed_limit`의 "제한 없음" 값과 제어 쪽 적용 | 제한 없음은 `inf`, WARNING은 `0.6`, 정지는 `0.0`, 음수 없음. WARNING 0.6 m/s는 반응 지연 0.2 s + 감속 1.0 m/s²로 긴급정지 거리 0.3 m 안에 서는 최대 속도다 (0.6×0.2 + 0.6²/2 = 0.30 m). 움직이는 장애물이 차체 0.5 m 안이면 WARNING이어도 `0.15`다 (11/2, I17 근접 저속, perception.md 2절). 제어(`amr_control`)는 마지막 단계에서 명령 선속도를 `min(v, speed_limit)`으로 자른다 (DWA·Pure Pursuit 공통, 10/6 이진·연우) |
| 안전 | E-Stop 걸기·해제 | 표준 서비스 `std_srvs/SetBool` (`safety/estop`). `amr_msgs`에 추가 없음 |
| Fleet | 작업 전달을 토픽으로 할지 액션으로 할지 | 토픽. 확인은 `TaskAssignmentAck`로 받는다 (RMF DispatchAck, VDA orderUpdateId) |
| Fleet | 할당 토픽을 하나로 모을지 로봇별로 나눌지 | 하나로 모으고 `robot_id`로 구분 |
| Fleet | heartbeat 주기·타임아웃 | 메시지에 넣지 않고 파라미터. 연구 1 실험 변수 |
| Fleet | 교통 제어 방식 | `TrafficCommand`(서비스 안)를 `ZoneRequest`·`ZoneGrant` 토픽 쌍으로 대체 |
| Fleet | 분산 경매 확정 절차 | BID → AWARD → ACCEPT. 비용은 한계비용 (10/7 변경: 시작점까지 거리, 아래 "분산 할당 규칙") |

**남은 것**

| 대주제 | 쟁점 | 결정 | 초안 |
| --- | --- | --- | --- |
| 추적 | `ttc_p5`, `collision_probability`를 `CollisionRisk`에 둘지 (회의 문서에서 빠졌지만 `SafetyStatus` 원인과 연구 2에서 씀) | 연우 | **결정: 뺀다** (10/6). 연구 2 주제 변경(D7)으로 `safety_margin`과 함께 삭제. 원 명세의 "충돌 가능성"은 `ttc`가 유한한지로 표현 |
| 로봇 | `RobotState` 발행 주체와 가상 배터리 모델 담당 | 지수 | `amr_bt` |
| 로봇 | 도킹 3회 재시도를 `Dock` 액션 안에서 할지 BT에서 할지 | 지수 | BT (에러 자동 복구 요구와 맞음) |
| 공통 | `ErrorInfo` 코드 목록 확정 (지금은 대역별 예시만) | 전원 | 구현하면서 대역 안에 추가 |
| Fleet | 로봇 → 서버 토픽(`zone_requests`, `task_assignment_acks`)에도 장애 주입을 걸지 | 하연, 민지 | **결정: 서버 → 로봇만** (D8). 양방향은 연구 1 After 실험 때 검토. 보완(10/7): 분산·하이브리드 비교군 실험에서는 경매 토픽(로봇 → 로봇)에도 같은 지연·손실을 건다(장애 주입기 `relay_auction`). 기록은 [하네스 로그 포맷](../tools/harness/README.md#합의-기록) |
| Fleet | 분산 모드 배터리 하한 | 하연, 이진 | **결정: 중앙집중과 같은 20%** (10/7). 비교군 조건을 같게 둔다 |
| Fleet | 낙찰 포기(`TYPE_WITHDRAW`) 범위 | 하연, 이진 | **결정: ACCEPT 전까지만** (10/7). 수락 뒤 못 하게 되면 `TaskStatus` FAILED로 보고하고 다시 경매한다 |
| Fleet | 실패(`TaskStatus` FAILED) 작업 재시도 | 하연, 이진 | **결정: 중앙·분산 모두 최대 1회** (10/8). FAILED는 수행 로봇의 BT가 보낸다. 중앙은 서버가 큐로 되돌려 다시 할당(`assignment.failed_retries`), 분산은 경매인이 새 `auction_id`로 다시 경매. 두 비교군의 재시도 규칙이 같아야 비교가 공정하다. 서버 취소(`ACTION_CANCEL`)로 멈춘 작업은 FAILED + `ErrorInfo.ASSIGN_CANCELED`로 보고하고 재시도하지 않는다(#107 리뷰) |
| Fleet | 낙찰 통보(`TYPE_AWARD`) 재전송 | 하연, 이진 | **결정: 중앙 Ack 재전송과 같게 1초 간격 × 5회** (10/7), 그래도 ACCEPT가 없으면 다시 경매한다. 재전송 정책이 같아야 지연 내성 비교가 공정하다 |
| Fleet | 분산 할당 규칙 (연구 1 공정성) | 하연, 이진 | **결정** (#91 리뷰 반영, #106): 명세 3장 "가장 가까운 로봇 선점"에 맞춰 IDLE 로봇만 입찰, 비용은 시작점까지 거리(중앙 `nearest`와 같은 규칙). 입찰 마감은 경매인이 받은 시각으로 판정. `TaskBid.cost` 주석도 이 정의로 바꿨다 |
| 공통 | 응답 시간을 시뮬레이션 시간으로 잴지 실제 시간으로 잴지 | 민지, 하연 | **결정: 시뮬레이션 시간** (#274. 처음에는 실제 시간(#5)이었으나 RTF에 따라 값이 부풀어 바꿨다). 측정 방법은 [하네스 로그 포맷](../tools/harness/README.md#합의-기록) |

### 4-5. 혼잡도 (D1, 11/5, 민지 제안)

> 상태: 제안. 이진·연우 합의 후 "제안"을 뗀다. 식당 시연 시나리오 1-1(할당)·1-2(경로)에 쓴다.

**계산**

| 항목 | 정의 |
| --- | --- |
| 입력 | 손님(동적 장애물) 정답 위치 `/dynamic_obstacles/<id>/ground_truth/odom`. 인식 결과는 쓰지 않는다(시연이 인식 불안정에 흔들리지 않게) |
| 좌표 | 정답 위치는 frame `"world"`라 `map_origin_in_world`(world에서 본 map 원점 [x, y, yaw], 작업 생성기와 같은 파라미터)로 map 좌표로 옮긴다. 식당 맵의 값은 지수가 매핑 시작 자세로 알려 준다 |
| 구역 안 판정 | 손님 중심점이 구역 사각형 안(경계 포함)이면 그 구역 사람으로 센다. 구역이 겹치면 양쪽에 다 센다 |
| 원시 값 | `raw = min(1, people_count / capacity)` |
| 혼잡도 | `value = α × raw + (1 − α) × 직전 value`, `α = 0.5`. 첫 갱신은 평활 없이 raw다. 사람이 모두 빠지면 약 2초(4주기) 뒤 0.1 아래로 내려간다 |
| 갱신 주기 | 2 Hz (시뮬레이션 시간) |

**구역 파일** (`congestion.zones_file`, 식당 구역 이름은 지수 11/5. 그 전에는 물류센터 맵에 가짜 구역)

```yaml
zones:
  - id: buffet_line        # 구역 이름 (ZoneCongestion.zone_id)
    area: [2.0, 6.0, 1.0, 2.5]   # [x_min, x_max, y_min, y_max] (m, map)
    capacity: 4            # 이 인원이면 혼잡도 1.0
```

**costmap 마스크** (`/fleet/congestion_mask`)

| 항목 | 정의 |
| --- | --- |
| 범위 | 모든 구역을 덮는 사각형 + 둘레 `mask.padding`(기본 1 m). frame `"map"`, 해상도 `mask.resolution`(기본 0.1 m). 둘레는 값 0 칸이다: Nav2 Humble 속도 필터는 로봇이 마스크 밖이면 마지막 제한을 그대로 두므로, 구역을 벗어날 때 꼭 0 칸을 지나게 한다 |
| 셀 값 | 구역 밖 0, 구역 안 `round(value × mask.max_value)`. 기본 `max_value = 90`. 겹치면 큰 값 |
| QoS | reliable, transient local, depth 1 (Nav2 필터 구독과 같음) |

마스크 하나를 두 필터에 같이 쓸 수 있게 필터 정보 토픽을 둘 다 발행한다. 1-2 장면을 어느 쪽으로 찍을지는 이진이 고른다.

| 필터 정보 토픽 | `type` | `base` | `multiplier` | 결과 (Nav2 Humble) |
| --- | --- | --- | --- | --- |
| `/fleet/congestion_keepout_info` | 0 (keepout) | 0 | 1 | 마스크 0~100이 비용 0~254로 바뀐다. 90 → 229라 치명(253 이상)은 아니어서 **돌아갈 길이 있으면 돌아가고, 없으면 지나간다**. 100을 쓰면 막혀 버려서 상한을 90으로 둔다 |
| `/fleet/congestion_speed_info` | 1 (속도 %) | 100 | -0.5 | 제한 % = `100 − 0.5 × 마스크`. 혼잡도 1.0(마스크 90) → 55%. 마스크 0은 제한 없음(Nav2가 `speed_limit` 0.0 = `NO_SPEED_LIMIT`을 보낸다. 컨트롤러가 0.0을 "제한 없음"으로 받아야 한다) |

**로봇별 keepout** (`robots` 파라미터, `amr_fleet_core.release_zones`)

로봇마다 `/<로봇>/congestion_mask`와 `/<로봇>/congestion_keepout_info`를 따로 낸다. 공용 마스크와 같은데, 그 로봇이 지금
들어가 있는 구역(`/fleet/robot_states` 위치, 계획 경로 첫 점)과 목적지 구역(계획 경로 끝 점)은 0이다. 위치·계획이
`release_stale_s`(5 s) 넘게 안 오면 풀지 않는다. 금지 구역 안에서 출발하면 keepout이 가장 가까운 경계를 따라 빠져나가려 해
테이블에 붙어 갇혔다(11/30 1-2 켬: 가득 찬 `south_west` 안 출발, 216 s 정지). system.launch는 `congestion_filter:=keepout`이면
로봇마다 이 토픽을 쓴다. 속도 필터는 공용 그대로다.

**할당 반영** (`amr_fleet_core.make_congestion_cost`)

`congestion_cost = 직선거리 + λ × Σ_z (value_z × 로봇 → 작업 시작점 선분이 구역 z 안을 지나는 길이)` (m). `fleet_manager`의 `assignment.cost_fn: congestion`(launch 인자 `cost_fn:=congestion`)으로 켜고 `euclidean`(기본)으로 끈다. λ는 `assignment.congestion_weight`(기본 3.0). 시간으로 보면 λ = 평소 속도 / 혼잡 구역 속도 − 1이라(속도 필터 55%만이면 0.8), 켬/끔 측정에서 혼잡 구역 실제 속도로 다시 정한다. 켠 쪽만 `/fleet/congestion`을 구독하고, `assignment.congestion_timeout_s`(3 s) 넘게 못 받으면 직선 거리로 돌아간다(`assignments.csv`에 실제로 쓴 쪽이 남는다).

- `load_balance`는 할당 수를 먼저 보고 비용은 동률일 때만 봐서 혼잡도가 거의 안 먹힌다. 1-1 시연은 `nearest`(기본)나 `hungarian`으로 한다
- 혼잡 구역은 겹치지 않게 정한다. 겹치면 사람을 양쪽에서 세고 벌점도 두 번 붙는다

**가짜 값으로 개발하기** (노드가 나오기 전, 11/5 ~ 11/6)

```bash
# 혼잡도 (대시보드)
ros2 topic pub -r 2 /fleet/congestion amr_msgs/msg/ZoneCongestionArray \
  "{header: {frame_id: map}, zones: [
     {zone_id: buffet_line, area: [2.0, 6.0, 1.0, 2.5], people_count: 4, value: 1.0},
     {zone_id: hall_east,   area: [6.0, 9.0, 1.0, 5.0], people_count: 0, value: 0.0}]}"

# 마스크: 원점 (2, 1), 1 m 셀 4×2. 아래 줄(y 1~2) 전부 90, 위 줄 0
ros2 topic pub -r 2 --qos-durability transient_local --qos-reliability reliable \
  /fleet/congestion_mask nav_msgs/msg/OccupancyGrid \
  "{header: {frame_id: map}, info: {resolution: 1.0, width: 4, height: 2,
    origin: {position: {x: 2.0, y: 1.0}}}, data: [90, 90, 90, 90, 0, 0, 0, 0]}"

# 필터 정보 (keepout 예. 속도 필터는 type 1, base 100, multiplier -0.5)
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /fleet/congestion_keepout_info nav2_msgs/msg/CostmapFilterInfo \
  "{header: {frame_id: map}, type: 0, filter_mask_topic: /fleet/congestion_mask, base: 0.0, multiplier: 1.0}"
```

### 4-6. 회수 호출 (빈 그릇 회수, `Task.TYPE_COLLECT`)

> 식당 시연용. 대시보드(연우)가 테이블의 "치워 주세요" 버튼을 누르면 보낸다.

토픽 `/fleet/task_requests`(`amr_msgs/msg/Task`, reliable, depth 10 - fleet_manager 구독과 같게)에 한 건씩 보낸다.

| 필드 | 값 |
| --- | --- |
| `task_id` | UUID 문자열 (예: `collect_` + `uuid4().hex`). 같은 `task_id`를 다시 보내면 서버가 무시한다 |
| `task_type` | `Task.TYPE_COLLECT` (3) |
| `item_type` | `Task.ITEM_NONE` (0) |
| `pickup_station_id` | 테이블 정차 이름 (예: `table_3`) |
| `pickup_pose` | **필수.** 그 테이블 정차 자세 (map 기준) |
| `dropoff_station_id` | 반납 카트 정차 이름 (예: `return_cart`) |
| `dropoff_pose` | **필수.** 반납 카트 정차 자세 (map 기준) |
| `priority` | 200 (일반 작업은 100. 클수록 먼저 할당) |
| `deadline` | 0 (마감 없음) |
| `created_time` | 보낸 시각. 서버와 같은 시계 - 시뮬레이션에서는 대시보드 노드도 `use_sim_time: true`로 `/clock` 시각을 넣는다 (Fleet 시간 지표는 시뮬레이션 시간, #285) |

- **pose는 비우면 안 된다.** fleet_manager는 `pickup_station_id`·`dropoff_station_id`로 자세를 찾지 않고 `pickup_pose`·
  `dropoff_pose`를 그대로 할당 거리 계산과 로봇 이동 목표에 쓴다(`fleet_manager_node.task_info`, amr_bt `MoveTo`).
  스테이션 이름 → 자세는 대시보드가 채운다. 작업 생성기처럼 스테이션 파일(world 좌표)을 `map_origin_in_world`로 map
  좌표로 바꿔 넣는다(`amr_fleet_manager` `task_gen.world_to_map`)
- 처리 흐름은 배송과 같다: 로봇이 테이블로 가서(`move_to_pickup` → `docking` → `loading`) 반납 카트로 간다
  (`move_to_dropoff` → `docking` → `unloading` → COMPLETED). 스테이션 이름이 있으면 도킹 단계를 거친다(BT `HasStation`)
- 진행 상황은 다른 작업과 같이 `/fleet/task_status`·`/fleet/task_table`로 본다

```bash
# 손으로 한 건 보내기 (자세는 예시 값)
ros2 topic pub --once /fleet/task_requests amr_msgs/msg/Task   "{task_id: collect_3f2a9c, task_type: 3, item_type: 0,
    pickup_station_id: table_3, pickup_pose: {position: {x: 4.0, y: 2.5}, orientation: {w: 1.0}},
    dropoff_station_id: return_cart, dropoff_pose: {position: {x: 9.0, y: 1.0}, orientation: {w: 1.0}},
    priority: 200}"
```


### 4-7. 푸드코트 수시 충전과 CCTV 혼잡도 (11/29)

> 상태: 구현·테스트 (기능 개선 명세 A·B·C). 기본값은 모두 예전 동작이고 푸드코트 프로필에서만 켠다.

**켜는 법**

| 기능 | 켜기 | 끄기(기본) |
| --- | --- | --- |
| 수시 충전 (A) | `fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml` (system.launch) 또는 `extra_params_file:=...` (fleet_manager.launch) | `charging.policy: legacy` (예전 자동 충전) |
| CCTV 혼잡도 (B) | system.launch `congestion:=restaurant congestion_source:=cctv` (천장 CCTV 스폰 + `amr_cctv_perception` + 혼잡도 `source:=cctv`) | `congestion_source:=ground_truth` |
| 통행 영역 혼잡도 (C.1) | system.launch `congestion:=restaurant congestion_metric:=walkable` 또는 congestion.launch `metric:=walkable` | `congestion_metric:=count` (`metric:=count`) |
| 경로 시간 비용 (C.2) | `cost_fn:=route_time` + `fleet_params_file:=fleet_manager_restaurant.yaml,fleet_manager_route.yaml` (수시 충전까지: `...,fleet_manager_foodcourt.yaml,fleet_manager_route.yaml`). 경로 프로필은 충전·에너지 설정을 바꾸지 않는다 | `cost_fn:=euclidean` |

`fleet_manager.launch.py`의 충전·에너지 인자(`charging`, `charging_policy`, `charge_low_percent`, `min_in_service`, `stations_file`,
`map_origin_in_world`, `peaks` 등)는 이제 **비우면 넘기지 않는다**. 예전에는 launch 기본값이 `extra_params_file` 뒤에 덮어써
프로필의 충전 설정이 꺼졌다. 비운 인자는 `fleet_manager.yaml` → `extra_params_file` 순서의 값을 쓰고, 그 기본값은 예전 launch
기본값과 같다. `stations_file`은 상대 이름이면 `amr_fleet_manager/config/` 아래다.

**수시 충전 (`charging.policy: opportunity`)** — 순서와 규칙은 `amr_fleet_manager/dispatcher.py` 수시 충전 절

- 필수 충전: `low_percent`(30 %) 미만 유휴 로봇을 빈 충전기로 보낸다. 최소 운영 대수로 묶지 않는다(부족은 로그). 충전기까지 갈 배터리가 없다고 추정되면 보내지 않고 알린다. 빈 충전기가 없으면 기회 충전 로봇 하나를 비켜 세운다
- 일반 업무를 먼저 맡긴 뒤: 필요 대수 = `max(min_in_service, 진행 + 대기 작업, ceil(λ × T̄ / target_utilization) + reserve_robots)` (λ: 최근 `demand_window_s` 새 일반 작업률, T̄: 배정 → 완료 이동평균, 대기 작업은 일하지 않는 로봇이 맡을 수 있는 것만). 대기 작업이 있는데 기회 충전 로봇으로 모자라면 `charging.busy_target_percent`(0이면 끔) 이상 충전한 필수 충전도 업무로 돌린다. 운영 가능 대수가 모자라면 기회 충전만 회수한다 (대기 작업을 맡을 수 있는 로봇 → 업무 복귀가 빠른 단계 → 배터리 높은 순)
- 남는 유휴 로봇: `min_idle_s` 뒤 `opportunity_start_percent`(85 %) 밑이고 cooldown이 아니며 순이득 ≥ `min_net_gain_percent`이면 충전기 3개 안에서 100 %까지 충전
- 취소: 기존 `TaskAssignment.ACTION_CANCEL`을 같은 `assignment_id`로 최종 보고(`TaskStatus`)까지 재전송. 로봇이 다시 IDLE을 보고해야 새 업무를 준다. 재전송 한도를 넘으면 그 로봇을 격리(업무 안 줌)하고, 로봇이 그 작업 없이 IDLE을 보고하면 취소된 것으로 정리한다. `FAILED + ASSIGN_CANCELED`라 일반 업무 실패로 세지 않는다
- 출차: 로봇 BT에는 출차 단계가 없다(다음 이동이 곧 출차). 충전을 끝낸 로봇이 보고한 위치가 충전기 반경(0.5 m)을 벗어나야 그 충전기를 놓는다
- 작업 ID: 필수 `charge_<로봇>_<n>`(예전과 같다), 기회 `charge_opp_<로봇>_<n>`. 하네스 지표 `fleet.charges_opportunity`, `fleet.charge_cancels`, `fleet.charger_overlap`
- 로그: 충전 예약·취소·끝·출차 확인·격리·운영 부족 한 줄씩, 수요 요약은 바뀔 때만

**CCTV 사람 관측** (`amr_msgs/CctvPeople`, `CctvPerson`)

| 필드 | 뜻 |
| --- | --- |
| `header.stamp` | 원본 영상 프레임 시각 (`valid=false` heartbeat는 판정 시각) |
| `camera_id` | 카메라마다 한 묶음 |
| `valid` | `true`, `people=[]`: 정상 0명 / `false`: 영상 끊김·추론 실패·보정 문제 → 0명이 아니라 unknown |
| `people[].position` | map 바닥 좌표 (z = 0) |
| `people[].track_id` | 카메라·실행 안에서만 이어지는 임시 번호 |
| `people[].age_s` | 마지막 실제 관측 뒤 시간. 0이면 이번 프레임에 보임, > 0이면 잠깐 놓친 사람을 마지막 관측 위치로 유지 |

**혼잡도 `source:=cctv`** (식당 값 `congestion_cctv_restaurant.yaml`)

| 항목 | 정의 |
| --- | --- |
| 쓰는 묶음 | 카메라별 마지막 묶음이 `valid`이고 받은 지 `cctv.stale_timeout_s`(식당 8 s: 한 주기 묶음을 다 처리한 뒤 같이 내서 최대 약 두 바퀴 묵는다) 안. 잠깐 놓친 사람 유지는 인식 노드 `tracker.hold_frames`(1프레임)가 정하고, 여기서는 `age_s ≤ cctv.max_person_age_s`(8 s) 상한만 본다. 여러 카메라가 같은 사람을 보면 일대일로 합친다 (`cctv.fusion_distance_m` 1.2 m, 서로의 시야를 이만큼 넓혀 본다. `fusion_time_window_s` 0.6 s, 같은 카메라끼리는 안 합친다). 인식 노드가 한 주기 영상을 한꺼번에 꺼내 같이 내므로 같은 주기 묶음의 시각 차이는 0.2 s 안팎이다. 인식 노드는 카메라에서 12 m 넘는 사람을 버린다 |
| 셀 수 있는 구역 | 그 카메라들의 시야(`cctv_coverage_restaurant.yaml`: 화면 ∩ 12 m)가 구역을 `cctv.min_coverage`(0.9) 이상 덮을 때 |
| 관측 불가 구역 | `value = max(마지막 정상 값, cctv.unknown_congestion)`(0.7)을 평활 없이 바로. 다시 보이면 첫 새 값(raw)으로 시작. 마스크 63이라 치명 아님. `people_count`도 그 값에 맞춘 추정 인원 `max(본 사람 수, round(value × capacity))`이다 (0.7·정원 4 → 3명. 대시보드가 "혼잡 0명"을 띄우지 않게) |
| 상태 | `/fleet/congestion_health`. 구역별 `people_count`·`seen_count`(실제로 본 사람 수)·`value`·`coverage`. `ZoneCongestion` 형식은 그대로다 |
| 끊김 | 카메라만 끊기면 구역이 unknown(보수 값)으로 계속 발행된다. 혼잡도 노드 자체가 죽으면 Fleet은 예전처럼 `congestion_timeout_s` 뒤 직선 거리로 돌아가고, 마스크는 latched라 마지막 것이 남는다 (정답 위치 모드와 같다). 로봇 LiDAR·안전 노드는 늘 따로 돈다 |

CCTV 프로필은 `congestion_filter:=speed`를 권한다 (unknown 0.7 → 약 68 % 속도). keepout은 예전 시연용으로 그대로 둔다.

**통행 영역 혼잡도 (`metric:=walkable`)**: 정적 지도에서 로봇 중심이 설 수 있는 칸(막힌 칸에서 0.32 m 넘게)만 구역과 겹친다. 사람은
반경 0.3 m 원. `raw = 0.7 × (통로에 닿는 사람 수 / capacity) + 0.3 × (사람 원이 덮는 통로 비율)`. 통로 칸이 없는 구역은 설정 오류다.

**경로 시간 비용 (`cost_fn:=route_time`)**: 비용 [s] = 정적 지도 경로 시간(로봇 → 시작점) + 경로 시간(픽업 → 배달지) + `route.service_s`
(+ 출차 중이면 `charge.exit_s`). 칸 속도 = `speed_mps × (1 − slowdown × 혼잡도)`(0.45 = 속도 필터와 같은 비율). 경로가 없는 짝은
후보에서 빼고, 계산 한도(`route.budget_s`)를 넘은 짝은 직선 시간으로 대신한다(`assignments.csv`의 `cost_fn` 열은 `route_time`).
지도·값은 `config/fleet_manager_route.yaml` (`assignment.route.*`, 정차 자리 점검용 식당 스테이션).

- 경로가 닿는 후보 로봇이 없는 대기 작업은 "경로 없음 → 배정 보류" 경고(작업마다 30 s에 한 번), 직선 시간 대체는 "경로 계산 한도 초과" 경고(30 s에 한 번, 구간 수)
- 시작할 때: 통행 칸이 0개면 멈춘다. 스테이션이 경로 그래프의 본 덩어리(가장 큰 연결 성분)에 `snap_m`(1 m) 안으로 안 붙으면 경고한다 (식당 정답 지도: 통행 칸 5129개, 덩어리 8개, 본 덩어리 4695칸, 스테이션 40곳 모두 0.13 m 안)
- `assignment.battery_weight > 0`과 같이 켜지 않는다: 배터리 항은 m 단위라 초 단위 비용과 섞인다 (켜면 시작 경고, 경로 프로필은 0)
- 에너지 예측 배정(`energy.enabled`)은 아직 직선 거리 × `path_factor`(1.3)로 본다 (경로 시간과 다른 길이)

## 5. 패키지별 인터페이스

각 패키지 README의 표를 여기에 모은다.

### amr_detection

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `camera/color/image_raw` | `sensor_msgs/msg/Image` | RGB (rgb8). Depth와 촬영 시각이 같은 짝만 쓴다 |
| Subscribe | `camera/depth/image_raw` | `sensor_msgs/msg/Image` | Depth (32FC1, m) |
| Subscribe | `camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 내부 파라미터 K (처음 받은 값) |
| Publish | `perception/objects` | `amr_msgs/msg/DetectedObject3DArray` | 카메라 프레임별 인식 결과와 3D 위치·공분산 ([perception.md 4절](algorithms/perception.md#4-yolo-인식과-3d-변환)) |
| Publish | `perception/markers` | `visualization_msgs/msg/MarkerArray` | 인식 결과 RViz 마커 (상자·글자) |

### amr_gazebo (로봇별, `<ns>` = `amr_01` …)

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/<ns>/scan_raw` | `sensor_msgs/msg/LaserScan` | LiDAR 원본 (σ 0.03 m), 10 Hz, frame `<ns>/lidar_link` |
| Publish | `/<ns>/imu/data_raw` | `sensor_msgs/msg/Imu` | IMU 원본 (노이즈·바이어스, 공분산 비어 있음), 100 Hz, frame `<ns>/imu_link` |
| Publish | `/<ns>/camera/color/image_raw` | `sensor_msgs/msg/Image` | RGB `rgb8` 640×480, 30 Hz, frame `<ns>/camera_optical_frame` |
| Publish | `/<ns>/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Depth `32FC1` (m, 0.3~10 m), 30 Hz, RGB와 픽셀 1:1 |
| Publish | `/<ns>/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB·Depth 공통 내부 파라미터. `camera/*` 3개는 `enable_camera:=false`면 나오지 않는다 |
| Publish | `/<ns>/diff_drive/odom` | `nav_msgs/msg/Odometry` | DiffDrive 이상적 odom (노이즈·공분산 없음). 로봇 판단에는 `/<ns>/odom`을 쓴다 |
| Publish | `/<ns>/ground_truth/odom` | `nav_msgs/msg/Odometry` | GT, frame `world`. 평가 전용 |
| Subscribe | `/<ns>/cmd_vel` | `geometry_msgs/msg/Twist` | 속도 명령 |

동적 장애물 (`sim.launch.py dynamic_obstacles:=true`, `<id>` = `config/dynamic_obstacles.yaml`의 id: `worker_1` 등 5개):

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/dynamic_obstacles/<id>/ground_truth/odom` | `nav_msgs/msg/Odometry` | 장애물 GT, 50 Hz, frame `world`. 평가 전용 (추적 정확도 등) |
| Subscribe | `/dynamic_obstacles/<id>/cmd_vel` | `geometry_msgs/msg/Twist` | 장애물 속도 명령 (sim 내부용) |

### amr_odometry (로봇별)

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/<ns>/odom` | `nav_msgs/msg/Odometry` | 휠 오도메트리 (엔코더 모델), 50 Hz, 위치·속도 공분산 |
| Publish | `/<ns>/scan` | `sensor_msgs/msg/LaserScan` | 필터 스캔 (거리·각도·아웃라이어), 10 Hz |
| Publish | `/<ns>/imu/data` | `sensor_msgs/msg/Imu` | 바이어스 보정·저역통과, 100 Hz, 공분산 채움. 시작 2초 정지 보정 뒤 발행 |

### amr_tracking

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `scan` | `sensor_msgs/msg/LaserScan` | 필터된 LiDAR 스캔 (`amr_odometry`). 노드 안에서 군집화한다 (`measurement_source: scan`, 기본) |
| Subscribe | `perception/obstacle_measurements` | `geometry_msgs/msg/PoseArray` | 시험용 장애물 위치 측정, `odom` 좌표계 (`measurement_source: poses`) |
| Subscribe | `perception/objects` | `amr_msgs/msg/DetectedObject3DArray` | YOLO 3D 검출 (`amr_detection`). 트랙에 짝지어 `class_name`·`confidence`·`source`를 채운다 ([perception.md 1-6절](algorithms/perception.md#1-6-카메라-연관-lidar-트랙--yolo-검출-1010)) |
| Subscribe | `odom` | `nav_msgs/msg/Odometry` | 로봇 선속도 (TTC 계산) |
| Subscribe | `/map` | `nav_msgs/msg/OccupancyGrid` | R2 정적 지도 대조 (`use_static_map`). 지도·`map` TF가 없으면 대조 없이 추적한다 |
| Publish | `perception/obstacles` | `amr_msgs/msg/TrackedObstacleArray` | 확정 트랙의 위치·속도·공분산·반경, `odom` 좌표계 (DWA 입력). `header.stamp`는 스캔 촬영 시각. `is_dynamic`은 추적 속력 + 빈 공간 침입 증거로 정한다 ([perception.md 1-2절](algorithms/perception.md#1-2-정적동적-구분-규칙)) |
| Publish | `perception/collision_risks` | `amr_msgs/msg/CollisionRiskArray` | 트랙마다 이 로봇 차체(0.6 × 0.4 m 사각형)에 닿기까지 TTC. 로봇 위치는 스캔 촬영 시각 TF, 속도는 `odom`. 5 s 안에 닿지 않거나 멀어지면 `inf`. 로봇 위치를 모르면 내지 않는다 |
| Publish | `perception/obstacle_markers` | `visualization_msgs/msg/MarkerArray` | 트랙 원기둥(동적 빨강·정적 회색)·속도 화살표·ID (RViz 확인용) |

### amr_safety (로봇별)

로봇의 **최종 `cmd_vel`** 을 낸다(4-4절). 판정 규칙은 [perception.md 2절](algorithms/perception.md#2-안전-노드), 파라미터는 [amr_safety README](../src/perception/amr_safety/README.md).

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `scan` | `sensor_msgs/msg/LaserScan` | 진행 경로 긴급정지 판정 (원본 점) |
| Subscribe | `perception/obstacles` | `amr_msgs/msg/TrackedObstacleArray` | 움직이는 장애물 근접 |
| Subscribe | `perception/collision_risks` | `amr_msgs/msg/CollisionRiskArray` | TTC (움직이는 트랙만 쓴다) |
| Subscribe | `odom` | `nav_msgs/msg/Odometry` | 끊김 감시 |
| Subscribe | `cmd_vel_zone_limited` | `geometry_msgs/msg/Twist` | 게이트 입력 (`amr_zone_client`). 파라미터 `cmd_vel_in_topic` |
| Publish | `cmd_vel` | `geometry_msgs/msg/Twist` | 최종 속도 명령. 정지 중에는 입력이 없어도 10 Hz로 0 |
| Publish | `safety/status` | `amr_msgs/msg/SafetyStatus` | 바뀌면 즉시, 그 외 10 Hz |
| Publish | `safety/markers` | `visualization_msgs/msg/MarkerArray` | 차체·0.3 m 경계(단계 색)·1.5 m 경계·상태 글자 (RViz 확인용) |
| Service | `safety/estop` | `std_srvs/srv/SetBool` | `true` 걸기, `false` 해제 요청 (해제 뒤 0.5 s 지나 단계 재판정) |
| Publish | `stop_reason` | `amr_msgs/msg/StopReason` | escape 노드(`escape:=true`, 식당 기본). 바뀌면 즉시 + 1 Hz, reliable·transient_local 깊이 1. 구독: `amr_fleet_manager`, `amr_gazebo` 상태 표시, 하네스 기록 |

같은 패키지의 `estop_button` 노드는 RViz2 E-Stop 버튼이다. interactive marker 서버 `estop_button`(`estop_button/update` 등)을 열고, 클릭하면 `safety/status`의 ESTOP 여부에 따라 `safety/estop`에 `true`/`false`를 보낸다.

### amr_fleet_manager

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/fleet/task_requests` | `amr_msgs/msg/Task` | 새 작업 |
| Subscribe | `/fleet/robot_states` | `amr_msgs/msg/RobotState` | 할당 후보 판단, Ack 유실 확인 (`current_task_id`) |
| Subscribe | `/<로봇>/stop_reason` | `amr_msgs/msg/StopReason` | 대기(`WAIT_*`) 동안은 `stall_s`에서 빼고, 예외 관리의 막힘 판단에 쓴다 |
| Subscribe | `/fleet/task_assignment_acks` | `amr_msgs/msg/TaskAssignmentAck` | 재전송 중지, 거부 시 재할당 |
| Subscribe | `/fleet/task_status` | `amr_msgs/msg/TaskStatus` | 작업 상태, 완료·실패 시 다음 할당 |
| Subscribe | `/fleet/zone_requests` | `amr_msgs/msg/ZoneRequest` | 구역 진입 요청·연장·반납 |
| Publish | `/fleet/task_assignments` | `amr_msgs/msg/TaskAssignment` | 할당. Ack 없으면 같은 번호로 재전송 |
| Publish | `/fleet/heartbeat` | `amr_msgs/msg/FleetHeartbeat` | 고정 주기 |
| Publish | `/fleet/task_table` | `amr_msgs/msg/FleetTaskTable` | 고정 주기 |
| Publish | `/fleet/zone_grants` | `amr_msgs/msg/ZoneGrant` | 요청에 대한 답, 대기 로봇 차례가 오면. `lease_expiry`는 노드 시계 기준 |

**`congestion_node`** (식당 시연, [4-5절](#4-5-혼잡도-d1-115-민지-제안))

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/dynamic_obstacles/<id>/ground_truth/odom` | `nav_msgs/msg/Odometry` | `source:=ground_truth`(기본): 손님 정답 위치. `<id>`는 동적 장애물 설정 파일에서 읽는다 |
| Subscribe | `/fleet/cctv_people` | `amr_msgs/msg/CctvPeople` | `source:=cctv`: 고정 카메라 사람 관측. 이때는 정답 위치를 구독하지 않는다 |
| Publish | `/fleet/congestion_health` | `diagnostic_msgs/msg/DiagnosticArray` | `source:=cctv`: 구역별 valid·unknown(관측 불가)과 카메라별 ok·stale·invalid·no_data |
| Publish | `/fleet/congestion` | `amr_msgs/msg/ZoneCongestionArray` | 2 Hz |
| Publish | `/fleet/congestion_mask` | `nav_msgs/msg/OccupancyGrid` | 2 Hz, transient local |
| Publish | `/fleet/congestion_keepout_info`, `/fleet/congestion_speed_info` | `nav2_msgs/msg/CostmapFilterInfo` | 시작할 때 한 번, transient local |
| Subscribe | `/fleet/robot_states`, `/<로봇>/plan` | `amr_msgs/msg/RobotState`, `nav_msgs/msg/Path` | `robots`를 줄 때만. 로봇 위치·계획 경로 첫 점(지금 있는 구역)과 끝 점(목적지 구역) |
| Publish | `/<로봇>/congestion_mask`, `/<로봇>/congestion_keepout_info` | `nav_msgs/msg/OccupancyGrid`, `nav2_msgs/msg/CostmapFilterInfo` | `robots`를 줄 때만. 그 로봇이 있는 구역·목적지 구역을 0으로 푼 keepout 마스크와 그 필터 정보 (transient local) |

가짜 로봇(`fake_robot`)과 동작 규칙은 [amr_fleet_manager README](../src/fleet/amr_fleet_manager/README.md)에 있다.

### amr_zone_client (로봇별)

구역 허가의 로봇 쪽 절반. 서버(`amr_fleet_manager`, 위 절)와 짝이다.

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `fleet/zone_grants` | `amr_msgs/msg/ZoneGrant` | 네임스페이스 안 상대 이름 → `amr_fault_injector`가 중계한 `/<ns>/fleet/zone_grants`. `robot_id`·`request_id`가 안 맞으면 버린다 |
| Subscribe | `plan` | `nav_msgs/msg/Path` | Nav2 전역 경로. 구역 경계까지 남은 거리를 이 경로를 따라 계산한다 |
| Subscribe | `cmd_vel_nav` | `geometry_msgs/msg/Twist` | 게이팅 전 속도 명령 (Nav2 controller_server, 향후 velocity_smoother의 출력) |
| Publish | `/fleet/zone_requests` | `amr_msgs/msg/ZoneRequest` | 경계 3 m 앞 요청, 대기·통과 중 1초마다 연장, 벗어나면 반납 |
| Publish | `cmd_vel_zone_limited` | `geometry_msgs/msg/Twist` | 게이팅 후 속도 명령. 허가 전엔 선속도 상한만 건다(각속도는 그대로). **로봇의 최종 `cmd_vel`이 아니다** — 아래 참고 |

상태 흐름(구역마다 독립): `IDLE`(트리거 거리 밖) → `APPROACHING`(요청 보냄, 유효한 `GRANTED`(lease
안 지남) 전엔 경계 0.5 m 앞에 감속 정지, 허가 없이 넘어가도 상한 0 유지) → `INSIDE`(위치가 구역 안
**and** 유효한 허가일 때만 전환, 안에서는 lease가 지나도 안 멈춘다) → `IDLE`(벗어나며 반납). `REJECTED`면
`BLOCKED`로 가 경고를 남기고, 경로에 구역이 남아 있으면 `retry_period_s` 뒤 새 번호로 재시도한다. 경로가
바뀌어 아직 안 들어간 구역이 빠져도 로봇이 그 구역 trigger 거리 안이면 `drop_grace_s`(3 s) 동안은 같은 번호로
요청·정지 상한을 유지하고, 그 뒤에도 빠져 있거나 멀어지면 반납하고 `IDLE`로 돌아간다(10/15, #66 규칙 변경). 자세한
흐름·파라미터는 [amr_zone_client README](../src/navigation/amr_zone_client/README.md).

cmd_vel 체인: 최종 `cmd_vel`을 가로채는 건 안전 노드(`amr_safety`)의 몫으로 합의했으므로(4-4절
"감속·정지를 누가 실행하나"), `amr_zone_client`는 `cmd_vel_zone_limited`까지만 내고 그 뒤
`amr_safety`(아직 미구현)가 최종 `cmd_vel`을 낸다. `amr_bringup`의 실제 조립(`velocity_smoother`
포함 여부)도 아직 없어 이 체인은 설계만 돼 있고 끝까지 연결해 보지는 않았다.
### amr_control (로봇별)

`path_tracker_node`. Pure Pursuit 또는 Stanley(`controller` 파라미터). 자세한 식·파라미터는 [docs/algorithms/navigation.md](algorithms/navigation.md) 5절.

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `plan` | `nav_msgs/msg/Path` | 따라갈 경로. 새로 받으면 진행 상태를 초기화한다 |
| Subscribe | `odom` | `nav_msgs/msg/Odometry` | 선속도, 경로 프레임이 odom 프레임과 같으면 자세도. 다르면 자세는 TF(경로 프레임 ← `base_frame`) |
| Publish | `cmd_vel_nav` | `geometry_msgs/msg/Twist` | 게이팅 전 속도 명령 (→ `amr_zone_client`). Nav2 `controller_server`와 같은 토픽이라 둘을 같이 띄우지 않는다. 경로 끝·경로 없음·odom 끊김이면 0을 한 번 내고 멈춘다 |

### amr_docking (로봇별)

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Action | `docking/dock` | `amr_msgs/action/Dock` | 스테이션(`config/dock_stations.yaml`)의 ArUco 마커판을 보고 도킹. 한 번 호출에 한 번 시도 |
| Subscribe | `camera/color/image_raw`, `camera/camera_info` | `sensor_msgs/msg/Image`, `CameraInfo` | 도킹 중에만 처리 |
| Publish | `cmd_vel_nav` | `geometry_msgs/msg/Twist` | Nav2 컨트롤러와 같은 자리 (도킹 중에는 Nav2 목표가 없다) |
| Publish | `aruco_pose` (`aruco_localizer`) | `geometry_msgs/msg/PoseWithCovarianceStamped` | 마커판으로 구한 로봇 자세 (map 기준, 영상 시각). 공분산은 판까지 거리·판 크기에 따라 커진다. Kidnapped 복구용 |
| Subscribe | `kidnap_recovery/state` (`aruco_localizer`) | `std_msgs/msg/String` | 기본은 `tracking`이 아닐 때만 인식 |

### amr_bt (로봇별)

`<prefix>` = `server_topic_prefix`: `/fleet`(서버 원본, 기본), 장애 주입기 중계본이면 `fleet`(→ `/<ns>/fleet/...`).

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `<prefix>/task_assignments` | `amr_msgs/msg/TaskAssignment` | 자기 `robot_id`만. 수신 규칙은 `TaskAssignment.msg` 주석. `loaded`가 참이면(서버 장부에 이 로봇이 이미 실음, BT 재시작 뒤 같은 로봇에게 다시 냄) 픽업을 건너뛰고 내려놓기부터 |
| Subscribe | `<prefix>/heartbeat` | `amr_msgs/msg/FleetHeartbeat` | `epoch`가 바뀌면 서버 출처의 명령 번호 기준 초기화 (4-3절 "명령 번호 출처") |
| Publish | `/fleet/task_assignment_acks` | `amr_msgs/msg/TaskAssignmentAck` | 할당·취소마다. 재전송이면 같은 Ack |
| Publish | `/fleet/task_status` | `amr_msgs/msg/TaskStatus` | PENDING → IN_PROGRESS(단계마다) → COMPLETED / FAILED |
| Publish | `/fleet/robot_states` | `amr_msgs/msg/RobotState` | 2 Hz. 수락 즉시 `current_task_id`를 채운다. 가상 배터리, 충전 중 `MODE_CHARGING`, zone_client `failed`면 `MODE_ERROR` |
| Subscribe | `zone_client/state` | `std_msgs/msg/String` | `waiting`·`blocked`·`backing`이면 Nav2 목표를 멈추고, `failed`면 작업 FAILED(`TRAFFIC_REVOKED`) |
| Subscribe | `kidnap_recovery/state` | `std_msgs/msg/String` | `tracking`이 아니면 Nav2 목표를 멈춘다 |
| Action client | `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `use_nav2:=true`일 때. 실패하면 2번 다시 보낸다 |
| Action client | `docking/dock` | `amr_msgs/action/Dock` | `use_docking:=true`일 때. BT가 3번까지 시도 |

### amr_localization (로봇별)

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `<odom_topic>` (기본 `odom`) | `nav_msgs/msg/Odometry` | 휠 오도메트리 (`amr_odometry`). EKF가 `vx`·`vy`·`vyaw`를 씀 |
| Subscribe | `imu/data` | `sensor_msgs/msg/Imu` | IMU 필터 출력. EKF가 `vyaw`를 씀 (`use_imu:=true`일 때) |
| Subscribe | `scan` | `sensor_msgs/msg/LaserScan` | 스캔 필터 출력 (AMCL) |
| Subscribe | `/map` | `nav_msgs/msg/OccupancyGrid` | 지도. 로봇들이 같이 씀 |
| Publish | `amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL 추정 (`ekf_global` 입력) |
| Publish | `odometry/local` | `nav_msgs/msg/Odometry` | `ekf_local` 출력, odom 기준 (제어용, 점프 없음) |
| Publish | `odometry/filtered` | `nav_msgs/msg/Odometry` | `ekf_global` 출력, map 기준 (**위치 오차 KPI 측정 대상**) |
| Publish | `/tf` | | `map → <ns>/odom` (`ekf_global`), `<ns>/odom → <ns>/base_footprint` (`ekf_local`) |

위치 상실 감지·복구 노드 `kidnap_recovery`:

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/map` (파라미터 `map_topic`) | `nav_msgs/msg/OccupancyGrid` | 스캔-지도 일치율을 잴 지도 |
| Subscribe | `scan`, `odometry/filtered`, `amcl_pose` | | 일치율과 수렴 판정 |
| Subscribe | `aruco_pose` (파라미터 `marker_topic`) | `geometry_msgs/msg/PoseWithCovarianceStamped` | 마커판으로 구한 자세 (`amr_docking`) |
| Publish | `kidnap_recovery/state` | `std_msgs/msg/String` | `tracking`·`settling`·`rotating`·`failed` |
| Publish | `kidnap_recovery/match_ratio` | `std_msgs/msg/Float32` | 스캔-지도 일치율 |
| Publish | `initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL 재초기화 |
| Publish | `cmd_vel_recovery` (파라미터 `cmd_vel_topic`) | `geometry_msgs/msg/Twist` | 탐색 회전·전진. 지금 시스템 스택에는 받는 노드가 없다 |

### amr_mapping (지도를 만들 때만)

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/map` | `nav_msgs/msg/OccupancyGrid` | 만들고 있는 지도, 2 s마다 갱신 |
| Publish | `/tf` | `tf2_msgs/msg/TFMessage` | `map` → `<ns>/odom` (매핑 중에만. 위치 추정 단계에서는 D4에 따라 `ekf_global`) |
| Subscribe | `/<ns>/scan` | `sensor_msgs/msg/LaserScan` | 필터 적용 스캔 (`amr_odometry`). `scan_topic:=scan_raw`로 원본도 가능 |
| Subscribe | `/tf` | `tf2_msgs/msg/TFMessage` | `<ns>/odom` → `<ns>/base_footprint` (지금은 Gazebo DiffDrive) |
| Service | `/slam_toolbox/save_map` 등 | `slam_toolbox/srv/*` | slam_toolbox 기본 서비스 |

### amr_cctv_perception

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/demo_cam/<카메라>/image` | `sensor_msgs/msg/Image` | rgb8·bgr8(·rgba8·bgra8). sensor QoS, 카메라마다 최신 프레임 하나만 들고 있다 (`image_topic_pattern`) |
| Publish | `/fleet/cctv_people` | `amr_msgs/msg/CctvPeople` | 카메라마다 한 묶음, 한 주기 묶음은 이어서 같이 낸다. `header.stamp` = 원본 프레임 시각, `frame_id` map. `valid=true, people=[]`는 정상 0명, `valid=false`는 영상·추론·보정 문제(0명이 아니다) |
| Publish | `/fleet/cctv_status` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz. 카메라별 `frame_age_s`, `inference_latency_s`, `people_count`, `detections`, `valid`, `tracker_resets` |

### amr_fault_injector

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/fleet/task_assignments` | `amr_msgs/msg/TaskAssignment` | 서버 원본 |
| Subscribe | `/fleet/heartbeat` | `amr_msgs/msg/FleetHeartbeat` | 서버 원본 |
| Subscribe | `/fleet/zone_grants` | `amr_msgs/msg/ZoneGrant` | 서버 원본 |
| Subscribe | `/fleet/task_table` | `amr_msgs/msg/FleetTaskTable` | 서버 원본 |
| Subscribe | `/fleet/task_auctions` | `amr_msgs/msg/TaskAuction` | `relay_auction`일 때만. 경매인 로봇 원본 |
| Subscribe | `/fleet/task_bids` | `amr_msgs/msg/TaskBid` | `relay_auction`일 때만. 입찰·낙찰·수락·포기 원본 |
| Publish | `/<robot_id>/fleet/<위 토픽>` | 위와 같음 | 로봇별 중계본. 지연·손실이 걸린 뒤. 경매 토픽은 보낸 로봇에게도 가므로 받는 쪽이 자기 메시지를 거른다 |

### amr_fleet_decentralized (로봇별)

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/fleet/task_auctions` | `amr_msgs/msg/TaskAuction` | 경매 공고. 재경매 때도 여기로 보낸다 |
| Publish | `/fleet/task_bids` | `amr_msgs/msg/TaskBid` | 입찰(BID)·낙찰 통보(AWARD)·수락(ACCEPT)·포기(WITHDRAW) |
| Publish | `/<robot_id>/fleet/task_assignments` (파라미터 `relayed_assignments`) | `amr_msgs/msg/TaskAssignment` | ACCEPT한 작업을 자기 로봇(`amr_bt`·가짜 로봇)에게 실행시킨다. 기본은 `relayed:=true` 로봇이 구독하는 중계본 이름 |
| Publish | `/fleet/task_status` | `amr_msgs/msg/TaskStatus` | 내 TaskAssignment가 거부(REJECTED)되면 FAILED를 보고해 경매인이 재경매하게 한다 |
| Subscribe | `/fleet/task_requests` (파라미터 `task_requests_topic`) | `amr_msgs/msg/Task` | 작업 방송. 내가 열 차례인 작업이면 경매를 연다([README](../src/fleet/amr_fleet_decentralized/README.md) "분산 모드 경매 트리거") |
| Subscribe | `/fleet/task_assignment_acks` | `amr_msgs/msg/TaskAssignmentAck` | 내가 보낸 TaskAssignment의 Ack. 못 받으면 다시 보낸다 |
| Subscribe | `/fleet/task_auctions` (파라미터 `auction_topic_prefix`, 기본 `/fleet`) | `amr_msgs/msg/TaskAuction` | 기본은 절대 경로 원본. `relayed:=true`(launch) 또는 `auction_topic_prefix:=fleet`면 상대 이름 → 장애 주입기 `relay_auction` 중계본을 구독 (`amr_bt`·가짜 로봇의 `relayed` 인자와 같은 방식) |
| Subscribe | `/fleet/task_bids` (파라미터 `auction_topic_prefix`) | `amr_msgs/msg/TaskBid` | 위와 동일 |
| Subscribe | `/fleet/task_status` | `amr_msgs/msg/TaskStatus` | ACCEPT 뒤 낙찰 로봇이 보낸 FAILED를 보고 재경매 여부 판단 (relay 목록에 없어 항상 절대 경로) |
| Subscribe | `/fleet/robot_states` (파라미터 `robot_states_topic`) | `amr_msgs/msg/RobotState` | 내 로봇 것만 걸러서 입찰 판단(위치·배터리·IDLE 여부)에 쓴다. 모든 로봇 것으로 생존과 작업 주인을 본다 |
| Publish·Subscribe | `/fleet/robot_modes` (`fleet_mode:=hybrid`만) | `amr_msgs/msg/RobotFleetMode` | 내 모드(중앙·분산)를 1초마다·바뀔 때 알리고, 다른 로봇 모드로 경매 참여 로봇을 고른다 |
| Subscribe | `/fleet/heartbeat`, `/fleet/task_table` (파라미터 `server_topic_prefix`, `fleet_mode:=hybrid`만) | `FleetHeartbeat`, `FleetTaskTable` | heartbeat로 모드 전환, 마지막 작업표로 분산 전환 때 미할당 작업 이어받기. `relayed:=true`면 중계본 |

### 그 밖의 패키지

- `amr_nav2_plugins`: 노드가 아니라 Nav2 플러그인이다. 목록은 [README](../src/navigation/amr_nav2_plugins/README.md)에 있다.
- `amr_fleet_core`, `amr_perception_core`, `amr_planning_core`: ROS에 의존하지 않는 라이브러리라 토픽이 없다.
- 관측용 `amr_metrics_exporter`는 골격만 있던 패키지라 지웠다. 실시간 상태는 관제 대시보드(`dashboard/`), 지표 기록은 하네스(`tools/harness`)가 맡는다.

## 6. QoS 기본값

코드에서 쓰는 값이다. 새 토픽도 성격이 같으면 이 값을 따른다.

| 대상 | Reliability | Durability | Depth | 예 |
| --- | --- | --- | --- | --- |
| 센서 구독 | best effort | volatile | 5 (`qos_profile_sensor_data`) | `scan`, `imu/data_raw`, `camera/*`, CCTV 영상 |
| 명령·작업·구역·상태 | reliable | volatile | 10 | `/fleet/task_assignments`, `/fleet/task_status`, `/fleet/robot_states`, `/fleet/congestion` |
| 늦게 붙어도 마지막 값이 필요한 토픽 | reliable | transient local | 1 | `/map`, `<ns>/stop_reason` |
| 정답·평가 기록 | best effort | volatile | 100 | `ground_truth/odom` (평가 노드) |

센서 구독은 best effort라 발행 쪽이 reliable이어도 연결된다. 반대로 reliable로 구독하면 best effort 발행자와 연결되지 않는다.
