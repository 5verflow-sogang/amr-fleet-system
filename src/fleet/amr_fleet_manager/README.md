# amr_fleet_manager

- 담당: 하연
- 빌드 타입: ament_python
- 책임: 중앙집중 Fleet 서버: 작업 할당, Traffic Management, 교착 해소

> 상태: 최소판(3주차). 작업 접수 → 할당 → Ack·재전송, heartbeat·작업표 방송, `assignments.csv` 기록, 구역 허가(정원·lease·작업 우선순위 대기열, 교착 시 허가 회수)까지 구현했다. 작업 취소, 실패 작업 재할당은 아직 없다.

노드 네 개와 지표 변환 도구를 제공한다.

| 실행 파일 | 역할 |
| --- | --- |
| `fleet_manager` | Fleet 서버 |
| `fake_robot` | 가짜 로봇. Nav2·BT 없이 Fleet 메시지만 주고받는다. `amr_bt`가 완성되기 전에 서버·장애 주입기·하네스를 끝까지 돌려볼 때 쓴다 |
| `fleet_metrics` | rosbag → `fleet_latency.csv`, `response_time.csv` (하네스가 실행마다 부른다) |
| `task_generator` | 작업 생성기. 시나리오(seed로 재현) 또는 JSON Task 파일의 일정대로 작업을 요청한다 |
| `congestion` | 혼잡도 노드 (식당 시연). 손님 정답 위치로 구역별 혼잡도와 Nav2 costmap 마스크를 낸다 |
| `table_kiosk` | 테이블 키오스크 (식당 전체에 하나). 손님 테이블 화면([dashboard/kiosk.html](../../../dashboard/kiosk.html))의 주문·회수·직원 호출을 작업으로 내고 테이블별 진행을 방송한다 |

## 제공 인터페이스

### `fleet_manager`

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/fleet/task_requests` | `amr_msgs/msg/Task` | 새 작업. `task_id`가 비면 서버가 만든다. 이미 받은 `task_id`는 무시 |
| Subscribe | `/fleet/robot_states` | `amr_msgs/msg/RobotState` | 할당 후보 판단 (`mode`, `battery_percent`, `pose`). `current_task_id`로 Ack 유실도 확인 |
| Subscribe | `/fleet/task_assignment_acks` | `amr_msgs/msg/TaskAssignmentAck` | 재전송 중지. 거부면 작업을 큐로 되돌린다 |
| Subscribe | `/fleet/task_status` | `amr_msgs/msg/TaskStatus` | 작업 상태 갱신. COMPLETED·FAILED면 로봇을 비우고 다음 할당 |
| Subscribe | `/fleet/zone_requests` | `amr_msgs/msg/ZoneRequest` | 구역 진입 요청·연장·반납 |
| Publish | `/fleet/task_assignments` | `amr_msgs/msg/TaskAssignment` | 할당 명령. Ack가 없으면 같은 `assignment_id`·`header.stamp`로 재전송 |
| Publish | `/fleet/heartbeat` | `amr_msgs/msg/FleetHeartbeat` | `heartbeat_period_s`마다. `mode`는 항상 CENTRALIZED |
| Publish | `/fleet/task_table` | `amr_msgs/msg/FleetTaskTable` | `task_table_period_s`마다. 받은 작업 전부 (끝난 작업 포함) |
| Publish | `/fleet/zone_grants` | `amr_msgs/msg/ZoneGrant` | 요청에 대한 답, 대기 로봇 차례가 오면 |
| Publish | `/fleet/events` | `std_msgs/msg/String` | `exception_manager.enabled`일 때만. 예외 관리 판단 하나마다 JSON 한 줄 (아래 '예외 관리') |

### `fake_robot`

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `<prefix>/task_assignments` | `amr_msgs/msg/TaskAssignment` | 자기 `robot_id`만 처리 |
| Subscribe | `<prefix>/heartbeat` | `amr_msgs/msg/FleetHeartbeat` | `epoch`가 바뀌면 서버 출처의 명령 번호 기준 초기화 |
| Publish | `/fleet/task_assignment_acks` | `amr_msgs/msg/TaskAssignmentAck` | 명령마다 |
| Publish | `/fleet/task_status` | `amr_msgs/msg/TaskStatus` | PENDING → IN_PROGRESS(`move_to_pickup` → `loading` → `move_to_dropoff` → `unloading`) → COMPLETED |
| Publish | `/fleet/robot_states` | `amr_msgs/msg/RobotState` | `state_rate_hz`마다 |

`<prefix>`는 `server_topic_prefix` 파라미터다. 기본 `/fleet`(서버 원본), 장애 주입기를 거치면 `fleet`(네임스페이스 안 상대 이름 → `/amr_0N/fleet/...`).

작업은 픽업·목적지까지 직선으로 `speed_mps`로 가고 싣기·내리기에 `dwell_s`를 쓴다. 이미 작업 중이면 `ASSIGN_ALREADY_BUSY`로 거부한다.

### `task_generator`

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Publish | `/fleet/task_requests` | `amr_msgs/msg/Task` | 일정의 `at_s`마다 1건. 자세는 map 좌표, `created_time`은 발행 시각 |

### `table_kiosk`

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/kiosk/requests` | `std_msgs/msg/String` | 손님 요청 JSON `{"request_id", "table": "t05", "kind": "order"\|"collect"\|"staff"\|"handoff", "stalls": ["stall_1"], "task_id"}` (`task_id`는 handoff만) |
| Subscribe | `/kiosk/staff_ack` | `std_msgs/msg/String` | `{"table": "t05"}` 직원이 호출을 끈다 |
| Subscribe | `/fleet/task_table`, `/fleet/task_status` | | 키오스크 작업의 담당 로봇·단계 |
| Publish | `/fleet/task_requests` | `amr_msgs/msg/Task` | 주문은 매장마다 배달 1건(매장 → 테이블, priority 100), 회수는 테이블 → 가까운 퇴식구(TYPE_COLLECT, 200). `task_id` = `kiosk_<테이블>_<주문>_<매장\|collect>` |
| Publish | `/fleet/handoff_done` | `std_msgs/msg/String` | 손님이 '받았어요'(배달, 테이블 `unloading`)·'보내기'(회수, 테이블 `loading`)를 누름 `{"robot_id", "task_id", "phase", "by": "guest", "station": 테이블}`. 로봇 amr_bt `handoff_confirm`이 이 신호를 받고 떠난다 |
| Publish | `/kiosk/status` | `std_msgs/msg/String` | 1 s마다·요청마다, TRANSIENT_LOCAL. 테이블별 주문·품목 단계(`cooking`·`received`·`assigned`·`loading`·`coming`·`arrived`·`done`·`failed`)·담당 로봇·손님 차례(`handoff`: `waiting`·`sent`)·조리 끝 시각(`ready_at`), 직원 호출, 최근 요청 결과(`accepted`·`duplicate`·`invalid`·`server_unavailable`) |

요청·상태가 JSON 문자열인 까닭: 화면이 rosbridge로 바로 주고받고, 요청 꼴이 바뀌어도 `amr_msgs`를 다시 빌드하지 않게 한다.
같은 `request_id`(두 번 눌림)는 작업을 다시 내지 않는다. 진행 중인 회수가 있는 테이블의 회수는 새로 내지 않는다.
관제 서버가 `/fleet/task_requests`를 구독하기 전 주문은 `server_unavailable`로 돌려준다(작업 생성기와 같은 확인).
조리: 주문 뒤 `cook_s`(설정 0 = 시뮬레이션에는 조리 없음(12/5 K6), launch 인자 `cook_s`로 덮음) 동안 '조리 중'이고 그 뒤에 배달 작업을 낸다 - 로봇이 매장 앞에서
조리를 기다리며 통로를 막지 않게. 회수는 조리가 없다. 조리 중인 품목은 노드 기억에만 있어 노드가 다시 뜨면 잃는다.
손님 주고받기(handoff)는 로봇이 그 테이블에서 손님 차례일 때만 받는다(아니면 `invalid`). 담당 로봇이 바뀌면 다시 눌러야 한다.
노드가 다시 떠도 작업표의 `kiosk_` 작업으로 테이블별 주문을 되살린다. 설정은 [config/kiosk_restaurant.yaml](config/kiosk_restaurant.yaml)(테이블·매장 이름·우선순위).

```bash
ros2 launch amr_fleet_manager table_kiosk.launch.py use_sim_time:=true   # 식당 기본값 (map = world)
tools/harness/docker_run.sh kiosk_smoke -n 3                              # Gazebo 장면: 손님 요청 → 배달 완료 (scene.json verdict)
tools/harness/docker_run.sh kiosk_handoff -n 3                            # 같은 요청 + 로봇 handoff_confirm 켬 + 가짜 직원·손님 신호
```

### `congestion`

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/dynamic_obstacles/<id>/ground_truth/odom` | `nav_msgs/msg/Odometry` | `source:=ground_truth`(기본): 손님 정답 위치 (frame `world`). `<id>`는 `obstacles_file`에서 읽는다 |
| Subscribe | `/fleet/cctv_people` | `amr_msgs/msg/CctvPeople` | `source:=cctv`: 고정 카메라 사람 관측 (`amr_cctv_perception`). 정답 위치는 구독하지 않는다 |
| Publish | `/fleet/congestion_health` | `diagnostic_msgs/msg/DiagnosticArray` | `source:=cctv`: 구역 valid·unknown, 카메라 ok·stale·invalid·no_data |
| Publish | `/fleet/congestion` | `amr_msgs/msg/ZoneCongestionArray` | `rate_hz`(2 Hz)마다 모든 구역 |
| Publish | `/fleet/congestion_mask` | `nav_msgs/msg/OccupancyGrid` | 같은 주기, transient local |
| Publish | `/fleet/congestion_keepout_info`, `/fleet/congestion_speed_info` | `nav2_msgs/msg/CostmapFilterInfo` | 시작할 때 한 번, transient local |
| Subscribe | `/fleet/robot_states`, `/<로봇>/plan` | `amr_msgs/msg/RobotState`, `nav_msgs/msg/Path` | `robots`를 줄 때만. 로봇 위치·계획 경로 첫 점(지금 있는 구역)과 끝 점(목적지 구역) |
| Publish | `/<로봇>/congestion_mask`, `/<로봇>/congestion_keepout_info` | `nav_msgs/msg/OccupancyGrid`, `nav2_msgs/msg/CostmapFilterInfo` | `robots`를 줄 때만. 그 로봇이 있는 구역·목적지 구역을 0으로 푼 keepout 마스크와 그 필터 정보 (transient local) |

계산식·마스크 값·필터 정보 값은 [api.md 4-5절](../../../docs/api.md#4-5-혼잡도-d1-115-민지-제안)이 기준이다. 계산은 `amr_fleet_core.congestion`(ROS 비의존)에 있다.

- 인식 결과가 아니라 시뮬레이터 정답 위치를 센다. `obstacles_file`의 장애물은 종류와 상관없이 모두 "사람"으로 센다(물류센터 기본 설정이면 지게차·로봇도 들어간다). 식당에서는 손님만 담은 파일을 준다
- `stale_s`(2 s) 넘게 위치가 안 온 손님은 세지 않는다
- 마스크는 구역 둘레를 `mask.padding`(1 m)만큼 값 0 칸으로 감싼다. Nav2 Humble 속도 필터는 로봇이 마스크 밖이면 마지막 제한을 유지해서, 혼잡 구역에서 바로 마스크 밖으로 나가면 감속이 안 풀린다
- `site`가 구역 파일·손님 파일·map 원점 기본값을 고른다. `warehouse`(기본)는 물류센터 통로에 붙인 가짜 구역(`config/congestion_zones.yaml`), `restaurant`는 `config/congestion_zones_restaurant.yaml` + amr_gazebo `dynamic_obstacles_restaurant_routine.yaml`(기본, 일과 손님) 또는 `_routine_peak.yaml`(`guests:=peak`, 몰림 손님 10명을 더한 20명) + 원점 [0, 0, 0]이다. 식당에 물류센터 원점이 들어가면 손님이 1.47 m 밀려 다른 구역에 세어진다
- 식당 직원(`dynamic_obstacles_restaurant_staff.yaml`)은 세지 않는다. 정지한 손님 모델은 11/8에 월드에서 지웠다 (전에도 세지 않았다: 카운터 앞이 늘 0.83이라 켬/끔 비교가 섞인다, 11/5 결정)

```bash
ros2 launch amr_fleet_manager congestion.launch.py                                  # 물류센터 가짜 구역 + 동적 장애물 5개
ros2 launch amr_fleet_manager congestion.launch.py site:=restaurant guests:=peak    # 식당: 구역 13개, 일과 손님 20명(기본 10 + 몰림 10), map = world
ros2 launch amr_fleet_manager congestion.launch.py zones_file:=<구역> obstacles_file:=<손님 yaml> map_origin_in_world:='[x, y, yaw]'
ros2 launch amr_fleet_manager congestion.launch.py site:=restaurant source:=cctv    # 식당: 천장 CCTV 인식 입력
ros2 launch amr_fleet_manager congestion.launch.py site:=restaurant metric:=walkable # 식당: 통행 영역 혼잡도 (system.launch congestion_metric:=walkable)
```

**CCTV 입력 (`source:=cctv`, 푸드코트 명세 B)**: 카메라별 마지막 정상 묶음(`cctv.stale_timeout_s` 안)만 쓰고, 그 카메라들의 시야
(`config/cctv_coverage_restaurant.yaml`)가 구역을 `cctv.min_coverage` 이상 덮어야 센다. 아니면 unknown: `max(마지막 정상 값,
cctv.unknown_congestion)`을 평활 없이 바로 쓴다 (0명으로 세지 않는다). 그 구역 `people_count`도 그 값에 맞춘 추정 인원이다(실제로 본
수는 `/fleet/congestion_health`의 `seen_count`). 다시 보이면 첫 새 값으로 시작한다. 여러 카메라가 같은 사람을
보면 일대일로 합친다(`amr_fleet_core.cctv_fusion`, 같은 카메라끼리·먼 시각끼리는 안 합친다). 식당 값은
`config/congestion_cctv_restaurant.yaml`. 정의는 [api.md 4-7절](../../../docs/api.md#4-7-푸드코트-수시-충전과-cctv-혼잡도-1129).

**통행 영역 혼잡도 (`metric:=walkable`, 명세 C.1)**: 정적 지도의 통행 칸(막힌 칸에서 0.32 m 넘게)만 구역과 겹치고, 사람은 반경 0.3 m 원으로
본다. `raw = 0.7 × 통로에 닿는 사람 수 / capacity + 0.3 × 사람이 덮는 통로 비율` (`amr_fleet_core.walkable`). 좌석 안 손님보다 통로를 막은
손님이 더 높게 잡힌다. 통행 칸이 없는 구역은 시작할 때 설정 오류다.

전체 API 명세는 [docs/api.md](../../../docs/api.md)에 반영한다.

## 동작 규칙

### 할당 시점

새 작업이 들어올 때, `RobotState`를 받을 때, 작업이 끝나거나 거부·재전송 포기로 큐에 돌아올 때 할당 알고리즘을 부른다. 큐에 작업이 없거나 후보 로봇이 없으면 부르지 않는다 (`assignments.csv`에도 남지 않는다).

후보 로봇은 다음을 모두 만족해야 한다.

- `robot_timeout_s` 안에 `RobotState`가 왔다
- 서버가 맡긴 작업이 없다 (완료·실패 보고 전까지는 `RobotState.mode`가 IDLE이어도 후보가 아니다)
- `RobotState.mode == IDLE`이고 배터리가 `assignment.min_battery_percent` 이상 (`amr_fleet_core.filter_candidates`)
- 서버가 낸 충전 작업을 아직 받지 않았다 (아래 자동 충전)

### 자동 충전 (`charging.enabled`, 배터리 인지 운영 1단계)

켜면 서버가 배터리 낮은 로봇에게 충전 작업(`TYPE_CHARGE`)을 직접 낸다. 끄면(기본) 지금처럼 하한 밑 로봇을 할당에서 빼기만 한다.

- 할당을 부를 때마다 먼저 `amr_fleet_core.plan_charging`을 부른다. 놀고 있는 로봇이 `charging.low_percent` 밑이면, 빈 충전기 중 가장 가까운 곳으로 충전 작업을 만든다.
- 운영 중인 로봇은 `charging.min_in_service`(N)대 밑으로 떨어지지 않는다. 동시 충전 대수는 살아 있는 로봇 − N이다.
  - 예: 5대, N=3이면 동시에 떨어져도 2대만 간다.
  - 나머지는 배터리 낮은 순으로 기다리고, 그동안 하한 위면 배송을 받는다.
  - 작업 생성기가 낸 충전 작업도 동시 충전 대수에 센다.
- 충전 작업은 할당 알고리즘을 거치지 않고 그 로봇에게 바로 간다.
  - 작업 ID는 `charge_<robot>_<번호>`, 우선순위는 200이다.
  - 실패하면 다른 작업처럼 `failed_retries`번 같은 로봇에게 다시 낸다.
  - 보내기 전에 로봇이 죽으면 지운다.
- 충전을 마친 로봇은 빈 대기 위치(`charging.wait_pattern`)로 보낸다(`return_<robot>_<번호>`, `TYPE_RETURN`). 충전기를 비워 다음 로봇이 쓰게 하려는 것이다.
  - 같은 틱에 배송을 받으면 복귀는 보내지 않는다.
- 배달 뒤 복귀 (`assignment.idle_return_s`, 기본 10 s, 0이면 끔): 배송·회수를 끝낸(실패 포함) 로봇이 이 시간 동안 새 작업을 못 받으면 같은 방식으로 빈 대기 위치로 보낸다.
  - 자동 충전을 꺼도 동작한다. 대기 위치가 없으면(`wait_pattern`에 맞는 자리 없음) 쓰지 않는다.
  - 이미 대기 위치에 서 있는 로봇, 한 번도 일하지 않은 로봇은 보내지 않는다 (시연 1-1·1-2의 입구 옆·매장 앞 로봇).
  - 복귀 중 호출: 돌아가는 중에 큐의 작업이 놀고 있는 로봇보다 많으면 복귀를 취소하고(`ACTION_CANCEL`) 그 작업을 맡긴다. 불렀는데 작업을 못 받으면 같은 시간 뒤 다시 돌아간다. 충전 중인 로봇을 부르는 것은 수시 충전(`charging.policy: opportunity`)이 맡는다.
  - 갇힌 로봇: 복귀가 재시도까지 실패하면 그 로봇을 격리해(수시 충전의 취소 미확인 로봇과 같은 `quarantine`) 배정에서 뺀다 (로그 `갇힌 것으로 보고 …`). 0.5 m 넘게 움직이면 되돌린다. 테이블에 붙어 못 움직이는 로봇이 배달을 계속 받아 실패가 쌓이는 것을 막는다.
  - 같은 자리(0.5 m 안)에서 작업이 연달아 3번(`assignment.stuck_after_failures`, 0이면 끔) 실패한 로봇도 갇힌 것으로 보고 격리한다. 취소는 세지 않고, 그 사이 완료가 있으면 다시 센다. 큐가 밀려 있으면 실패한 로봇이 10 s 안에 다음 배송을 받아 복귀가 나가지 않으므로 복귀 실패 판정으로는 못 잡는다 (11/30 `restaurant_soak` 4호: 76건을 받아 모두 실패).
  - 안 움직이는 로봇 (`assignment.stall_s`, 기본 120 s, 0이면 끔): 배송·회수를 맡아 이동 단계인 로봇이 0.5 m 안에 이 시간 넘게 머물면 갇힌 것으로 본다. 막힌 로봇은 주행을 다시 시도하며 "진행 중"만 보고해 실패 횟수 판정에 안 걸린다. 픽업 전이면 작업을 취소해 큐로 되돌리고(재시도로 세지 않음) 로봇을 빈 대기 위치로 보낸다. 0.5 m 넘게 움직이면 다시 후보이고, 그 복귀가 끝내 실패하면 격리한다 (그동안 일반 작업을 주지 않는다). 짐을 실은 뒤면 취소하지 않고 오류 로그만 남긴다. 구역 허가 대기, 도킹·싣기·내리기, 충전·복귀 작업은 세지 않는다.
  - 격리 뒤 다시 시험 (`assignment.stuck_retry_s`, 기본 300 s, 0이면 끔): 갇힌 것으로 격리한 로봇에게 이 시간 뒤, 그리고 그 간격마다 대기 위치 복귀를 보낸다. 격리된 로봇은 작업을 안 받아 스스로 움직이지 않으므로 잠깐 막혔던 로봇도 풀릴 길이 없었다. 0.5 m 넘게 움직이면 다시 후보이고, 복귀가 끝내 실패하면 다시 격리한다. 주문은 주지 않는다.
  - 쉰 시간은 수시 충전과 같은 시계(마지막 일반 업무가 끝난 시각)로 잰다. 수시 충전이 켜져 있으면 5 s 쉰 남는 로봇(85 % 미만)은 충전기로 먼저 가고, 충전 대상이 아닌 로봇만 10 s 뒤 대기 위치로 간다.
- 서 있는 로봇의 정차 자리 (`assignment.standing_radius_m`, 기본 0.5 m, 0이면 끔): 작업 없이 서 있는 다른 로봇이 픽업·하역 위치에서 이 거리 안에 있으면 그 작업은 그 로봇만 맡을 수 있다.
  - 스테이션 예약(`station_clearance_m`)은 맡겨진 작업의 자리만 잡는다. 배달을 끝내고 서 있는 로봇의 자리는 비어 있다고 봐서 다음 로봇을 보냈고, 뒤에서 온 로봇이 앞 로봇을 테이블로 밀었다 (11/30 `restaurant_soak`).
  - 복귀가 켜져 있으면 그 자리를 쓰는 작업이 큐에 있을 때 서 있는 로봇을 기다리지 않고 바로 대기 위치로 보낸다. 비키라고 한 로봇의 자리는 막힌 것으로 보지 않는다. 픽업 자리에 선 로봇은 그 작업을 직접 맡을 수 있고, 못 맡으면 그 로봇도 비킨다.
  - 갇힌 로봇이 선 자리를 쓰는 작업은 그 로봇이 움직일 때까지 큐에서 기다린다.
  - 가짜 로봇 실험(`fleet_fake`·`fleet_collect_aging`·`fleet_battery`)은 둘 다 0으로 끈다 (서로 막히지 않고 지난 조건과 맞춘다).
- 충전기·대기 위치는 작업 생성기와 같은 스테이션 파일에서 이름 패턴으로 고른다.
  - launch 인자는 `stations_file`, `map_origin_in_world`이고, 식당은 `stations_restaurant.yaml`, `[0, 0, 0]`이다.
  - 패턴 기본값은 `charger_*`, `wait_*`이다.
- 로그에 충전·복귀를 낼 때와 충전 차례를 기다리는 로봇이 바뀔 때를 남긴다.

### 수시 충전 (`charging.policy: opportunity`, 푸드코트 명세 A)

푸드코트 프로필(`config/fleet_manager_foodcourt.yaml`)에서만 켠다. 기본 `legacy`는 위 자동 충전·아래 피크 대비 그대로이고 코드 경로도 따로다.
opportunity에서는 고정 피크(`charging.peaks`)를 쓰지 않는다 (설정돼 있으면 경고하고 뺀다).

한 번 배정할 때의 순서 (`dispatcher.py` 수시 충전 절, 한 스레드에서 같은 장부를 본다):

1. 정리: 죽은 로봇의 보내지 않은 작업을 지우고, 충전기 반경을 벗어난 로봇의 충전기를 놓는다(출차 확인)
2. 필수 충전: 배터리 부족 인터럽트(3단계)로 작업을 놓은 로봇(먼저), `low_percent`(30 %) 미만 유휴 로봇을 빈 충전기로. 최소 운영 대수로 묶지 않고 부족은 로그로 알린다. 충전기까지 갈 배터리가 없다고 추정되면 보내지 않는다. 빈 충전기가 없으면 기회 충전 하나를 비켜 세운다(취소 뒤 대기 위치로)
3. 일반 업무: 기존 배정 그대로 (우선순위·aging·claim·에너지 검사)
4. 수요: 필요 대수 = `max(min_in_service, 진행 + 대기 작업, ceil(λ × T̄ / target_utilization) + reserve_robots)`. 대기 작업은 일하지 않는 로봇(유휴·기회 충전)이 맡을 수 있는 것만 센다 (그런 로봇이 아무도 못 하는 작업은 일하는 로봇이 끝내고 맡는다). 모자라면 기회 충전만 회수한다. 실제 대기 작업이 있으면 `min_charge_s`를 무시하고 그 작업을 맡을 수 있는 로봇부터, 예측만으로는 `recall_min_percent` 이상·`min_charge_s` 지난 로봇만. 대기 작업이 있는데 기회 충전 로봇으로 모자라면 `busy_target_percent`(푸드코트 60 %) 이상 충전한 필수 충전도 업무로 돌린다 (한가할 때는 100 %까지)
5. 기회 충전: `min_idle_s` 이상 놀고 `opportunity_start_percent`(85 %) 밑, cooldown 아님, 맡을 작업 없음, 순이득(`amr_fleet_core.energy.opportunity_gain`) ≥ `min_net_gain_percent`이면 가장 가까운 빈 충전기로 (100 %까지)
6. 충전기 위에 서서 충전하지 않는 유휴 로봇은 대기 위치로 비켜 준다 (85 % 이상, 필수 충전 대기, cooldown 끝)

- 기본값 근거 (`config/fleet_manager_foodcourt.yaml`)
  - `reserve_robots` 1: 명세 기본값. 몰림 첫 주문을 기회 충전 회수(취소 → 출차) 없이 바로 맡을 로봇 한 대를 남긴다
  - `recall_min_percent` 35: 예측만으로 회수할 때 필수 기준(30 %) + 여유 5 %p. 회수한 로봇이 업무 하나만 하고 바로 필수 충전으로 돌아가지 않게 한다
  - `busy_target_percent` 60: 몰림이 길면 기회 충전을 못 한 다섯 대가 같이 내려가, 필수 충전 세 대가 충전기를 100 %까지(약 140 s) 잡는 동안 남은 로봇이 충전을 기다리다 일할 로봇이 0대가 됐다(rush seed 1). 30 → 60 %는 약 60 s라 충전기가 일찍 빈다. 0이면 끈다
  - 둘 다 실측으로 맞춘 값이 아니라 출발값이다. 가짜 로봇 rush(seed 1)에서 배터리 최저가 17.5 %로 할당 하한(`min_battery_percent` 20 %) 밑이었다. 하한은 새 작업을 줄 때만 보므로 일하는 중에는 그 밑으로 내려갈 수 있다(방전 0). 몰림이 더 길거나 잦으면 `reserve_robots` 2를 먼저 재 본다
- 충전 장부(`Dispatcher.sessions`): 로봇·작업·충전기·이유(필수/기회)·만든 시각·충전 시작·취소 번호·취소 이유. 단계(reserved → go_charge → docking → charging, cancel_pending)는 작업 장부와 로봇 보고에서 읽는다
- 배터리 부족 인터럽트(3단계)로 작업을 놓은 로봇의 충전도 장부에 필수로 연다. 그래서 출차 확인을 같이 타고 자동 취소에서 빠진다
- 필수 충전에 충전기를 비켜 준 로봇이 아직 충전기 위에 있으면, 그 충전기를 기다리고 다른 기회 충전은 더 끊지 않는다
- 취소는 `ACTION_CANCEL`을 같은 번호로 최종 보고까지 재전송한다. 재전송 한도(`resend.max_resends`, 할당 명령이 포기하는 때와 같다)를 넘으면 그 로봇을 격리해 업무를 주지 않고, 취소는 계속 보낸다. 로봇이 그 작업 없이 IDLE을 보고하면 취소된 것으로 정리한다
- 취소·완료 뒤 로봇이 IDLE을 보고해야 새 명령(업무·충전·복귀)을 준다. 회수한 로봇이 업무를 받으면 그 이동이 곧 출차이고 RETURN은 보내지 않는다
- 기회 충전 작업 ID는 `charge_opp_<로봇>_<번호>` (필수는 예전과 같은 `charge_<로봇>_<번호>`)
- 시작 로그에 스테이션 파일·map 원점·충전기 좌표를 찍는다. 충전 결정은 한 줄씩(같은 경고는 30 s에 한 번), 수요 요약은 바뀔 때만

```bash
# 식당 + 푸드코트 수시 충전 (Fleet만)
ros2 launch amr_fleet_manager fleet_manager.launch.py use_sim_time:=true \
    extra_params_file:=fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml
# 가짜 로봇 비교 (legacy L / 수시 O, 주문 burst 또는 rush)
tools/harness/docker_run.sh fleet_foodcourt_battery -n 1 --set policy=O --set load=rush --label o_rush
```

### 피크 대비 충전 (`charging.peaks`, 4단계)

자동 충전을 켜고 피크 시간대를 주면 시간대마다 충전 규칙을 바꾼다. 시각은 서버 시작부터 잰 노드 시계(s)이고, 작업 생성기 `profile`의 바쁜 구간과 같은 시각으로 맞춘다. 생성기는 서버가 뜬 뒤 수 초 늦게 시작한다.

| 구간 | 동작 |
| --- | --- |
| 피크 `pre_peak_s` 전부터 시작까지 | `pre_peak_percent`(80) 밑인 놀고 있는 로봇도 미리 충전하러 보낸다. 최소 운영 대수 규칙은 그대로 |
| 피크 중 | 동시 충전을 `peak_max_charging`대로 더 묶는다(0이면 최소 운영 대수 규칙만). 충전은 `peak_target_percent`까지만 한다 |
| 그 밖 | 1단계와 같다 |

- 피크 중 목표에 닿은 서버 충전 작업은 서버가 `ACTION_CANCEL`을 보내 끝낸다. 같은 명령 번호로 `resend.interval_s`마다 다시 보낸다.
- 로봇이 취소 완료(FAILED + `ASSIGN_CANCELED`)를 보고하면 다시 할당하지 않고 대기 위치로 보낸다. `Task`에 충전 목표 필드가 없어서 메시지를 바꾸지 않으려고 이렇게 했다.
- launch 인자는 `peaks:='[430, 730]'`, `pre_peak_s`, `peak_max_charging`, `peak_target_percent`이다.

### 에너지 예측 배정 (`energy.enabled`, 2단계)

켜면 할당 알고리즘에 `amr_fleet_core.make_energy_feasible`을 넘긴다. 작업을 끝내고 가장 가까운 충전기까지 갈 배터리가 없는 로봇은 그 작업에서만 빠진다. `min_battery_percent` 하한은 그대로 둔다.

- 충전기는 `charging.stations_file`에서 고른다 (자동 충전을 꺼도 쓴다).
- `energy.*` 소모율은 로봇 쪽과 같게 둔다.
  - amr_bt 기본이면 그대로 둔다.
  - 가짜 로봇 `fake_robots_battery.yaml`이면 `energy_move_per_m:=0.1 energy_idle_per_s:=0.01 energy_speed_mps:=1.0 energy_path_factor:=1.0`이다.
- 할당하지 못한 작업은 `assignments.csv`에 `robot_id` 빈칸으로 남는다.
- 자동 충전도 켜면 충전 차례 대기 시간을 넣는다.
  - 작업을 마친 뒤 배터리가 `charging.low_percent` 밑이면, 그 로봇은 충전 차례를 기다려야 한다.
  - 그 예상 대기 시간 × `energy.idle_per_s`를 필요 배터리에 더한다.
  - 대기 시간은 충전 중인 로봇의 남은 시간(충전기까지 이동 + `energy.charge_target_percent`까지 충전)과 앞에서 기다리는 로봇 수로 추정한다. 이 작업에 걸리는 시간만큼은 뺀다.
  - 최소 운영 대수 때문에 동시 충전이 묶이면, 작업을 끝낸 로봇이 서서 닳는다. 넣기 전 비교 실행에서는 21 %로 끝낸 로봇이 90초 기다려 3.6 %로 충전기에 닿았다.
- `assignment.battery_weight` > 0이면 비용에 배터리 벌점을 더해, 배터리가 많은 로봇이 먼 작업을 맡게 한다.

```bash
# 가짜 로봇 5대, N=3, 로봇마다 다른 시작 배터리와 압축한 소모율
ros2 launch amr_fleet_manager fleet_manager.launch.py charging:=true min_in_service:=3
ros2 launch amr_fleet_manager fake_robots.launch.py count:=5 \
    battery_config:=$(ros2 pkg prefix amr_fleet_manager)/share/amr_fleet_manager/config/fake_robots_battery.yaml
ros2 launch amr_fleet_manager task_generator.launch.py
```

### 작업 중 배터리 부족 인터럽트 (`interrupt.enabled`, 3단계)

배송을 맡은 로봇이 아직 픽업 전(단계 `''`·`move_to_pickup`)인데 "지금 위치 → 픽업 → 배달지 → 가장 가까운 충전기"를 갈 배터리가 없으면, 서버가 그 작업을 취소(`ACTION_CANCEL`)한다.

- 필요 배터리는 에너지 예측 배정과 같은 모델(`energy.*`)로 계산하고, 여유만 `interrupt.reserve_percent`(2 %)를 쓴다. 배정 여유(5 %)보다 작게 둬 배정 직후 바로 끊기지 않게 한다.
- 로봇이 취소 완료(FAILED + `ASSIGN_CANCELED`)를 보고하면 작업은 큐로 되돌리고(재시도로 세지 않는다), 로봇은 최소 운영 대수와 상관없이 가장 가까운 빈 충전기로 보낸다. 자동 충전을 꺼도 보낸다.
  - 다른 로봇이 충전 중이거나 예약 없이 서 있는 충전기는 뺀다. 빈 충전기가 없으면 기다리고, 그동안 배송은 주지 않는다.
  - 수시 충전(`charging.policy: opportunity`)에서는 필수 충전으로 충전 장부에 연다. 출차 확인을 같이 타고, 빈 충전기가 없으면 기회 충전 하나를 비켜 세운다.
- 취소를 보낸 뒤 로봇이 픽업 도킹·짐 싣기로 넘어가면 재전송만 멈춘다. 이미 떠난 취소는 거둘 수 없다:
  - 로봇이 짐을 싣기 전에 그 취소를 받으면 멈추고, 서버는 그것도 인터럽트 취소 완료로 받아 큐로 되돌린다.
  - 로봇이 짐을 실은 뒤(`loading`부터)에 받으면 거절하고(Ack `REJECTED`, `ASSIGN_ALREADY_BUSY`) 끝까지 배달한다. amr_bt와 가짜 로봇 모두 같다.
- 서버가 낸 충전·복귀 작업은 끊지 않는다. 취소가 아닌 다른 실패는 원래 재시도 규칙을 따른다.
- 작업을 회수(`reclaim_timeout_s`)하거나 다른 로봇에게 넘기면 보내던 인터럽트 취소는 버린다.
- 횟수는 로그 "인터럽트 취소 완료 (이 작업 N번째, 전체 M건)"에 남는다.
- launch 인자는 `interrupt:=true`, `interrupt_reserve_percent`다. 충전기(`charging.stations_file`)가 있어야 한다.

### 경로 시간 비용 (`assignment.cost_fn: route_time`, 푸드코트 명세 C.2)

비용 [s] = 정적 지도 경로 시간(로봇 → 시작점) + 경로 시간(픽업 → 배달지) + `assignment.route.service_s` (+ 출차 중이면 `charging.exit_s`). 칸 속도는 `speed_mps × (1 − slowdown × 혼잡도)`라 `/fleet/congestion`을 반영한다. Nav2를 부르지 않고 `amr_fleet_core.assignment.route`가 scipy 최단 경로로 목표점 시간 지도를 구해 캐시한다(구역 혼잡도를 0.1 단위로 반올림한 값이 바뀌면 다시 구한다). 경로가 없는 짝은 후보에서 빼고, 계산 한도(`route.budget_s`)를 넘으면 직선 시간으로 대신한다.

설정은 `config/fleet_manager_route.yaml` 하나에 모았다 (지도 `assignment.route.map_file` = `package://amr_mapping/maps/restaurant_gt.yaml`, 정차 자리 점검용 식당 스테이션). 충전·에너지 설정은 바꾸지 않아 수시 충전(`fleet_manager_foodcourt.yaml`)과 따로 켜고 끈다. `cost_fn`은 launch 인자(기본 euclidean)라 프로필에 적지 않는다.

```bash
# 식당 + 경로 시간 비용 (충전은 예전대로)
ros2 launch amr_fleet_manager fleet_manager.launch.py use_sim_time:=true cost_fn:=route_time \
    extra_params_file:=fleet_manager_restaurant.yaml,fleet_manager_route.yaml
# 푸드코트 전체 (수시 충전 + 경로 시간)
ros2 launch amr_fleet_manager fleet_manager.launch.py use_sim_time:=true cost_fn:=route_time \
    extra_params_file:=fleet_manager_restaurant.yaml,fleet_manager_foodcourt.yaml,fleet_manager_route.yaml
```

- 경로가 닿는 후보 로봇이 없는 대기 작업은 "경로 없음 → 배정 보류: <작업> - <까닭>"으로 경고한다 (작업마다 30 s에 한 번. 까닭: 시작점·배달지가 통행 칸 밖, 픽업 → 배달지 끊김, 후보 로봇 모두 다른 덩어리·통행 칸 밖). 로봇이 모자라 남은 작업은 경고하지 않는다
- 계산 한도를 넘어 직선 시간으로 대신한 구간 수는 30 s에 한 번 경고한다
- 시작할 때 통행 칸이 0개면 멈추고, 스테이션 파일(`charging.stations_file`)의 정차 자리가 경로 그래프 본 덩어리에 `snap_m` 안으로 안 붙으면 경고한다
- `assignment.battery_weight > 0`과 같이 켜지 않는다. route_time 비용은 초 [s]인데 배터리 항(`make_battery_cost`)은 m 단위로 더한다 (켜면 시작 경고)
### 예외 관리 (`exception_manager.enabled`, v3 4단계, 기본 끔)

"막힌 뒤 무엇을 하나"를 관제 한 곳이 에피소드 시계 하나로 정한다 ([exception_manager.py](amr_fleet_manager/exception_manager.py), 설계: 주행설계_1202/시스템구조_v3_설계.md '관제 — 예외 관리 하나'). 끄면 예전 그대로다 (`stall_s`, `failed_retries`, `retry_loaded_on_same_robot`).

| 상태 | 들어감 | 하는 일 | 나감 |
| --- | --- | --- | --- |
| 주행 | — | — | 작업을 든 로봇이 이동 단계에서 0.5 m 안 3 s → 에피소드 시작 (시각은 멈춘 때) |
| 에피소드 | 위, 또는 작업 실패 보고 | 로봇이 기다림·알림·그 자리 풀기 | 시작점에서 1 m 넘게 나아감, 또는 도킹·싣기·내리기에 들어감·다른 일반 작업을 받음. 정지 이유가 바뀌어도(WAIT_GUEST ↔ RECOVERING), 넘기기 뒤 복귀로 바뀌어도 시계는 그대로 |
| 판단 (20 s, 한 번) | | `WAIT_ROBOT`·`WAIT_ZONE` → 대치 양보·구역 교통에 맡김 / 서버가 낸 충전·복귀 → 기다림 / 짐을 안 실음 → 작업 취소·큐로, 로봇은 대기 자리로 (안 움직이는 로봇 취소와 같은 길) / 짐을 실음 → 다른 길이 아직 없어(`Task`에 경유점 없음) 그 자리에서 기다림 (`no_alt_route`) | |
| 직원 호출 | 에피소드 시작부터 60 s (판단으로 되돌리지 않음), 또는 막힘 + 배터리 30 % 이하면 바로 | 에피소드마다 1회, 로그 오류 + `/fleet/events` | |

- 구역 허가 줄서기(정지 이유 `WAIT_ZONE`, 구역 대기열)는 에피소드를 열지 않는다. 대기 시간은 정지 이유 `WAIT_ZONE` 시간으로 따로 센다.
- 모든 실패(`TaskStatus` FAILED, 취소 아님)가 여기로 온다. 같은 로봇에게 같은 목표를 그대로 다시 내지 않는다.
  - 짐을 안 실음: `failed_retries` 안이면 큐로 되돌리고, 그 로봇은 움직일 때까지(0.5 m) 일반 작업을 받지 않고 대기 자리로 간다 (대기 자리가 없으면 격리).
  - 짐을 실음: 그 로봇에게 붙잡아 두고(`held`) 아무 일도 주지 않는다 (복귀를 주면 로봇이 실은 짐을 잊는다). 막은 원인이 풀렸을 때만 같은 로봇에게 새 명령 번호로 한 번 다시 낸다 (12/3 결정): 실패 직전 막던 로봇(WAIT_ROBOT)이 그 자리에서 1 m 넘게 떠남, 직원 확인(`/fleet/staff_ack`, `std_msgs/String` data = 로봇 이름), 또는 로봇이 1 m 넘게 나아가 에피소드가 끝남. 목표가 없는 로봇의 정지 이유는 IDLE이라 손님·알 수 없는 원인은 직원 확인만 기다린다. 로봇이 끊기거나 격리되면 큐로.
  - 서버가 낸 충전·복귀: 다시 내지 않는다 (복귀 실패는 예전처럼 갇힘 격리).
- `stall_s`는 켜져 있어도 세지 않는다 (주인 하나). `stuck_after_failures`(같은 자리 연속 실패 격리)·`stuck_retry_s`는 그대로 둔다.
- `/fleet/events` 한 줄: `{"robot", "event"(episode_start·decide·failure·staff_call·staff_ack·hold_cleared·episode_end), "action"(none·leave_to_traffic·requeue·wait·hold·call·resend), "episode_start", "t", "reason"(정지 이유), "task_id", "detail", "numbers": {"elapsed_s", "moved_m", "battery_percent", "loaded", "staff_calls"}}`. 시각은 노드 시계(`use_sim_time`이면 시뮬레이션 시간). 직원 호출 KPI는 `event == staff_call` 줄 수다.
- 열린 문제: 손님 때문에 붙잡힌 로봇은 직원 확인 전까지 그 자리에 있고 그동안 충전도 안 간다 (시간으로 풀면 원인 그대로 "같은 목표 재전송"). 대기 자리가 없고 `stuck_retry_s`가 0이면 짐 없는 실패 한 번으로 격리된 로봇도 움직일 때까지 일을 받지 않는다.
- 아직 없는 것: 다른 길(`Task.via_poses` + NavigateThroughPoses, 메시지 변경 = 팀 합의), 손님 움직임(CCTV)으로 기다림 1회 연장, 직원 "해결" 신호.
- TODO(끊김 정지): 관제가 끊기면 로봇이 대기 자리에서 멈추는 기본값이 아직 없다 (`amr_bt`·가짜 로봇 `pause_on_link_loss_s` 기본 0 = 계속 감, 구역 클라이언트의 heartbeat 감시 없음). 이 단계에서는 heartbeat를 바꾸지 않았다. `pause_on_link_loss_s` 기본값과 로봇 쪽 허가 만료를 정해 켤 것.

### 확인과 재전송

| 상황 | 서버 동작 |
| --- | --- |
| Ack(수락) | 재전송 중지 |
| Ack(거부) | 작업을 큐로 되돌리고 다시 할당 |
| Ack 유실, 그러나 그 로봇의 `RobotState.current_task_id` 또는 `TaskStatus`가 그 작업 | 받은 것으로 보고 재전송 중지 |
| `resend.interval_s` 동안 아무 확인 없음 | 같은 메시지를 재전송 |
| 재전송 `resend.max_resends`번 후에도 확인 없음 | 작업을 큐로 되돌리고 다시 할당 (새 `assignment_id`) |
| 작업을 맡은 로봇의 `RobotState`가 `assignment.reclaim_timeout_s`(5초) 동안 없음 (로봇 장애) | 작업을 회수해 다른 로봇에 다시 할당 (새 `assignment_id`). 죽은 로봇의 늦은 보고는 무시. FAILED 재시도 횟수와 따로 센다 |

- Ack 유실 확인에 `RobotState.last_assignment_id`를 쓰지 않는 이유: 서버가 재시작하면 번호가 1부터 다시 시작해, 로봇이 새 epoch를 보기 전에 보낸 큰 번호를 확인으로 잘못 볼 수 있다.
- 재전송·로봇 생존 판정·작업 회수·혼잡도 만료·자동 충전은 노드 시계(`use_sim_time`이면 시뮬레이션 시간)로 잰다. 시뮬레이터가 느릴 때(카메라를 켠 녹화, RTF 0.08) 실제 시간으로 재면 시뮬레이션 시간 2 Hz RobotState가 실제 6 s마다 와 살아 있는 로봇의 작업을 회수했다(11/6). 이 판정을 몇 번 할지(타이머)와 heartbeat·작업표 방송 주기는 실제 시간(단조 시계)이다. 그래서 시뮬레이터가 멈추면(`/clock`이 안 오면) 회수·재전송도 멈춘다. 메시지의 `header.stamp`는 노드 시계다.
- 하네스 관측 마감의 Ack 여유 시간은 기본값으로 `interval_s × max_resends` = 5초다 ([하네스 README](../../../tools/harness/README.md) "관측 마감").

### 로봇 측 수신 규칙 (`amr_bt` 참고)

`fake_robot`의 [robot_sim.py](amr_fleet_manager/robot_sim.py) `AssignmentFilter`가 [TaskAssignment.msg](../../interfaces/amr_msgs/msg/TaskAssignment.msg) 주석의 규칙을 그대로 구현한 참고본이다. 번호는 출처(Fleet 서버, 분산 경매로 수락한 로봇 k)마다 따로 비교한다. 하이브리드에서 경매 번호(1,000,000+) 뒤에 온 서버 명령을 "작은 번호"로 버리지 않기 위해서다(api.md 4-3절 "명령 번호 출처", #211). `RobotState.last_assignment_id`는 서버 출처의 마지막 번호다.

| 받은 `assignment_id` | 처리 |
| --- | --- |
| 마지막으로 처리한 번호보다 큼 | 처리하고 Ack |
| 마지막으로 처리한 번호와 같음 (재전송) | 다시 처리하지 않고 같은 내용의 Ack만 다시 보낸다 |
| 마지막으로 처리한 번호보다 작음 (지연으로 뒤바뀜) | 무시 |
| `FleetHeartbeat.epoch`가 바뀜 | 기준을 0으로 초기화 |

### 구역 허가

판단 규칙은 [amr_fleet_core README](../amr_fleet_core/README.md) "구역 허가" 절에 있다. 서버는 구역 목록 파일([config/zones.yaml](config/zones.yaml))의 `id`·`capacity`만 쓴다.

- `lease_expiry`는 노드 시계 기준이다. 로봇은 구역 안에 있는 동안 `traffic.lease_s`(5초)보다 짧은 주기로 같은 `request_id`를 다시 보내 연장한다.
- 대기 중인 로봇도 같은 주기로 다시 요청한다. `lease_s` 동안 요청이 없으면 대기열에서 빠진다.
- lease가 지나도 반납이 올 때까지 구역을 다른 로봇에 주지 않는다. 통로 안에서 만료되면 로봇은 멈추지 않고 빠져나간 뒤 반납한다(이진, 10/5). 요청도 반납도 `traffic.release_timeout_s`(30초) 동안 없으면 로봇이 죽은 것으로 보고 푼다.
- 로봇 측(이진): `/fleet/zone_requests`로 요청, 네임스페이스 안 `fleet/zone_grants`로 답을 받는다. 경계 3 m 앞에서 요청, 허가가 없으면 경계 0.5 m 앞에서 정지, 1초마다 연장, 벗어나면 반납.
- 구역은 좁은 통로 두 곳(`narrow_01`, `narrow_02`)으로 확정했다. 교차로는 1차 연동 뒤 이진이 월드 좌표로 골라 추가한다.

### epoch

서버가 뜰 때 `epoch_file`의 값에 1을 더해 쓴다. 서버를 강제종료하고 다시 띄우면 epoch가 바뀌어 로봇이 명령 번호 기준을 초기화한다. 경로를 비우면 항상 1이다.

### 서버 강제종료 (연구 1 장애)

`fleet_manager.launch.py`가 정해진 시각에 서버를 SIGKILL로 죽이고, 원하면 다시 띄운다. launch는 자기가 띄운 프로세스에만 신호를 보낼 수 있어 장애 주입기 노드가 아니라 서버 launch에 두었다.

| launch 인자 | 기본값 | 설명 |
| --- | --- | --- |
| `kill_at_s` | `-1` | launch 시작 후 이 시각(실제 시간, s)에 SIGKILL. 음수면 끄기 |
| `restart_after_s` | `-1` | 죽인 뒤 이 시간(s)이 지나면 다시 띄운다. 음수면 죽은 채로 둔다 |
| `fault_events_file` | `''` | 강제종료·재시작 시각 기록 (`fault_events.csv`). 비우면 기록 안 함 |

- 정리 과정 없이 죽이므로 마지막 heartbeat 이후 아무 메시지도 나가지 않는다. 로봇은 heartbeat 타임아웃으로 알아챈다.
- 다시 띄운 서버는 epoch가 1 오르고, 작업·구역 장부가 비어 있다. 서버가 죽기 전에 맡긴 작업을 이어받는 일(작업표 복구)은 아직 없다.
- `fault_events.csv` 컬럼: `time, event`. `time`은 실제 시간(UNIX 초)이라 rosbag2의 수신 시각과 맞춰 볼 수 있다. `event`는 `kill`·`restart`(서버), `robot_kill:<로봇>`·`robot_restart:<로봇>`(로봇).

### 로봇 강제종료 (연구 1 장애)

`fake_robots.launch.py`가 정해진 시각에 가짜 로봇 하나를 SIGKILL로 죽이고, 원하면 다시 띄운다. 서버는 그 로봇의 `RobotState`가 `assignment.reclaim_timeout_s` 동안 끊기면 작업을 회수해 살아 있는 로봇에 다시 할당한다.

| launch 인자 | 기본값 | 설명 |
| --- | --- | --- |
| `kill_robot` | `''` | 죽일 로봇 (예: `amr_03`). 비우거나 `none`이면 끄기 |
| `kill_robot_at_s` | `-1` | launch 시작 후 이 시각(실제 시간, s)에 SIGKILL |
| `restart_robot_after_s` | `-1` | 죽인 뒤 이 시간(s)이 지나면 다시 띄운다. 다시 띄운 로봇은 작업 없이 새로 시작 |
| `fault_events_file` | `''` | 시각 기록 (`fault_events.csv`, 서버 강제종료와 같은 파일을 써도 된다) |

하네스: `run.py fleet_fake --set kill_robot=amr_03 --set kill_robot_at_s=120`. GCP: `fleet-test` 입력 `kill_robot`, `kill_robot_at_s`.

### 작업 생성기

명세의 "JSON 형식 Task Description"을 받는 곳이자, 하네스가 같은 작업 일정을 반복해 넣는 도구다.

- **일정 만들기**: 시나리오([config/scenarios/basic.yaml](config/scenarios/basic.yaml))의 작업 수·간격(`fixed`·`poisson`)·흐름(픽업 → 목적지 스테이션, `*` 패턴)·물품 비율·우선순위·마감으로 일정을 만든다. 같은 시나리오·`seed`면 같은 일정이다. `task_id`는 `task_s<seed>_<번호>`.
- **시간대별 주문량**: 시나리오에 `profile: [{until_s, interval_s}, ...]`을 주면, 작업 시각이 `until_s` 전인 첫 구간의 간격으로 마지막 `until_s`까지 만든다. 이때 `count`는 상한이고, 없으면 제한이 없다. 배터리 실험의 한가함 → 피크 → 한가함 부하에 쓴다([battery_peak.yaml](config/scenarios/battery_peak.yaml), [battery_flat.yaml](config/scenarios/battery_flat.yaml)).
- **JSON Task 파일**: `tasks_file`을 주면 시나리오 대신 그 일정을 그대로 발행한다. `schedule_out`으로 만든 일정을 같은 형식으로 남길 수 있어, 실행 폴더의 `tasks.json`을 다시 넣으면 그 실행을 재현한다.

```json
{"tasks": [
  {"at_s": 5.0, "task_id": "task_s3_0001", "type": "delivery", "item": "small",
   "pickup": "dock_1", "dropoff": "rack_a4", "priority": 0, "deadline_s": 0.0},
  {"at_s": 15.0, "task_id": "task_s3_0002", "type": "charge", "item": "none",
   "pickup": "", "dropoff": "charger_c1", "priority": 0, "deadline_s": 0.0}
]}
```

| 필드 | 값 |
| --- | --- |
| `at_s` | 일정 시작 후 발행 시각 (노드 시계, s) |
| `type` | `delivery` / `charge` / `return`. `delivery`만 `pickup`이 있다 |
| `item` | `none` / `small` / `medium` / `large` (원 명세서 물품 유형) |
| `pickup`, `dropoff` | [config/stations.yaml](config/stations.yaml)의 스테이션 이름 |
| `priority` | 0~255 |
| `deadline_s` | 요청 후 마감까지 (s). 0이면 마감 없음 |

- 스테이션 자세는 world 좌표로 적고 발행할 때 `map_origin_in_world`(기본 `[-0.0439, 1.4712, -0.00088]`, 지도 v2 0.025 m 정렬값, 위치추정과 같은 값)로 map 좌표로 바꾼다. 스테이션 목록은 **제안**이다. 도킹 자세는 지수가 ArUco 마커에 맞춰 확정한다.
- 시각은 노드 시계(`use_sim_time`이면 시뮬레이션 시간)다. 시뮬레이터가 느려져도 로봇 속도에 비해 작업이 몰리지 않는다.
- Fleet 서버(`server_node`, 기본 `fleet_manager`)가 `/fleet/task_requests`를 구독해야 일정을 시작한다. rosbag 녹화 같은 다른 구독자가 먼저 떠도 시작하지 않는다. 분산 모드는 서버가 없어서 경매 노드 수로 기다린다(`server_count`).
- **seed 0도 고정 seed다.** 0을 넣으면 매번 같은 일정이 나온다(무작위가 아님). 장애 주입기의 `seed`도 같다. 지수 쪽 `encoder_seed`·`obstacle_seed`는 0이 "매번 무작위"라 의미가 다르므로, 하네스는 반복 번호를 그대로 넘기면 된다.
- 서버가 꺼져 있는 동안(강제종료 실험) 발행한 작업은 받을 노드가 없어 사라진다. 생성기는 다시 보내지 않는다. 하네스가 `tasks.json`의 `at_s`와 `fault_events.csv`로 다운 중 투입 건수를 따로 센다.

## 파라미터

`fleet_manager` ([config/fleet_manager.yaml](config/fleet_manager.yaml))

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `server_id` | `fleet_manager` | heartbeat·작업표의 서버 이름 |
| `assignment.algorithm` | `nearest` | `nearest` / `load_balance` / `hungarian`. launch 인자 `algorithm` |
| `assignment.min_battery_percent` | `20.0` | 할당 후보 배터리 하한 (%) |
| `assignment.failed_retries` | `1` | FAILED 보고된 작업을 큐로 되돌려 다시 할당하는 횟수. 넘으면 실패로 남긴다. 분산 재경매(최대 1회)와 같게 둔다 |
| `assignment.reclaim_timeout_s` | `5.0` | 작업을 맡은 로봇의 `RobotState`가 이 시간 동안 끊기면 로봇이 죽은 것으로 보고 작업을 회수해 다시 할당한다 (실제 시간, s). 0이면 끄기. `robot_timeout_s` 이상 |
| `exception_manager.enabled` | `false` | 예외 관리 (위 '예외 관리'). 켜면 `stall_s`·실패 재시도(`failed_retries`의 같은 로봇 재전송, `retry_loaded_on_same_robot`)는 예외 관리 밑으로 들어간다 |
| `exception_manager.still_m` / `still_s` | `0.5` / `3.0` | 이 거리 [m] 안에 이 시간 [s] 넘게 머물면 에피소드 시작 |
| `exception_manager.release_m` | `1.0` | 에피소드 시작점에서 이만큼 [m] 나아가야 끝 |
| `exception_manager.decide_s` | `20.0` | 에피소드 시작부터 판단 한 번 [s] |
| `exception_manager.call_s` | `60.0` | 에피소드 시작부터 직원 호출 [s]. 판단으로 되돌리지 않는다 |
| `exception_manager.low_battery_percent` | `15.0` | 막힌 로봇 배터리가 이 값 이하면 바로 직원 호출 (%). 0이면 끔. 자동 충전을 켜면 `charging.low_percent`보다 작아야 한다 (그 사이는 스스로 충전하러 가는 정상 구간) |
| `assignment.cost_fn` | `euclidean` | 할당 비용. `euclidean` / `congestion`(직선 거리 + 혼잡 구역 통과 벌점, `amr_fleet_core.make_congestion_cost`). `congestion`이면 `/fleet/congestion`을 구독하고, 아직 못 받았거나 `congestion_timeout_s` 넘게 끊기면 `euclidean`으로 할당한다. `assignments.csv`의 `cost_fn` 열에 호출마다 실제로 쓴 쪽이 남는다. launch 인자 `cost_fn`. `load_balance`는 할당 수를 먼저 보고 비용은 동률일 때만 봐서 혼잡도가 거의 안 먹힌다(시연은 `nearest`·`hungarian`) |
| `assignment.congestion_weight` | `3.0` | 혼잡도 1.0인 구역 1 m를 (1 + 이 값) m로 본다. 시간으로 보면 (평소 속도 / 혼잡 구역 속도 − 1)이고, 속도 필터 55%만이면 0.8이다. 3.0은 멈춤·우회까지 감안한 시연용 값으로, 켬/끔 측정으로 다시 정한다. launch 인자 `congestion_weight` |
| `assignment.congestion_timeout_s` | `3.0` | 혼잡도를 이 시간 동안 못 받으면 `euclidean`으로 돌아간다 (실제 시간, s). 혼잡도 노드가 죽었을 때 마지막 값으로 계속 벌점을 주지 않게 |
| `charging.enabled` | `false` | 자동 충전 배정 (위 '자동 충전'). launch 인자 `charging` |
| `charging.low_percent` | `30.0` | 놀고 있는 로봇이 이보다 낮으면 충전하러 보낸다 (%). `min_battery_percent`보다 높게. launch 인자 `charge_low_percent` |
| `charging.min_in_service` | `0` | 운영 중 로봇 최소 대수 N. 동시 충전 ≤ 살아 있는 로봇 − N. 0이면 충전기 수로만 묶는다. launch 인자 `min_in_service` |
| `charging.stations_file` | `''` | 충전기·대기 위치 스테이션 파일 (world 좌표). launch 인자 `stations_file` (기본 `config/stations.yaml`) |
| `charging.map_origin_in_world` | `[-0.0439, 1.4712, -0.00088]` | world에서 본 map 원점. 작업 생성기와 같게. launch 인자 같은 이름 (식당 `[0, 0, 0]`) |
| `charging.charger_pattern` | `charger_*` | 충전기 스테이션 이름 패턴 |
| `energy.enabled` | `false` | 에너지 예측 배정 (위 '에너지 예측 배정'). launch 인자 `energy_check` |
| `energy.move_per_m` | `0.05` | 이동 1 m당 소모 (%). 로봇과 같게. launch 인자 `energy_move_per_m` |
| `energy.idle_per_s` | `0.002` | 정지 소모 (%/s). launch 인자 `energy_idle_per_s` |
| `energy.speed_mps` | `0.5` | 평균 주행 속도. 가는 동안의 정지 소모를 거리로 바꾼다. launch 인자 `energy_speed_mps` |
| `energy.path_factor` | `1.3` | 직선 거리 → 경로 길이 비율 (가짜 로봇은 직선이라 1.0). launch 인자 `energy_path_factor` |
| `energy.reserve_percent` | `5.0` | 충전기에 닿았을 때 남길 여유 (%) |
| `interrupt.enabled` | `false` | 작업 중 배터리 부족 인터럽트 (위 '작업 중 배터리 부족 인터럽트'). launch 인자 `interrupt` |
| `interrupt.reserve_percent` | `2.0` | 인터럽트 판단에 쓰는 여유 (%). `energy.reserve_percent`보다 작게. launch 인자 `interrupt_reserve_percent` |
| `energy.charge_per_s`, `energy.charge_target_percent` | `0.5`, `100.0` | 충전 중인 로봇이 언제 끝날지(충전 차례 대기 시간) 추정에 쓴다. 로봇과 같게 |
| `assignment.battery_weight` | `0.0` | 비용 + 이 값 × (필요 배터리 / 남은 배터리) [m]. 0이면 끔. launch 인자 `battery_weight` |
| `charging.peaks` | `[0.0]` | 피크 시간대 `[시작, 끝, ...]` (서버 시작부터 노드 시계 s). `[0.0]`이면 끔. launch 인자 `peaks` |
| `charging.pre_peak_s`, `charging.pre_peak_percent` | `0.0`, `80.0` | 피크 이만큼 전부터 이보다 낮은 놀고 있는 로봇도 미리 충전 |
| `charging.peak_max_charging` | `0` | 피크 중 동시 충전 상한 (0이면 최소 운영 대수 규칙만) |
| `charging.peak_target_percent` | `100.0` | 피크 중 충전 목표. 닿으면 서버가 충전을 끝낸다 (100이면 끝까지) |
| `charging.wait_pattern` | `wait_*` | 충전을 마친 로봇을 보낼 대기 위치 패턴. 비우면 충전기 위에 그대로 둔다 |
| `assignment.station_clearance_m` | `1.0` | 스테이션 예약 (m). 맡겨진 작업의 픽업·하역 위치에서 이 거리 안을 쓰는 작업은 그 작업이 끝날 때까지 큐에서 기다린다. 픽업 자리는 로봇이 짐을 싣고(`TaskEntry.loaded`, #396과 같은 표시) 이 거리보다 멀어지면 먼저 풀린다. 큐 안에서 겹치면 우선순위가 높은 하나만 맡긴다. 같은 도크로 가는 두 작업을 동시에 내보내 두 로봇이 한 자리에서 막혔다 (11/2). 0이면 끄기 (`fleet_fake`는 연구 1 조건대로 0) |
| `assignment.aging_rate` | `0.0` | 우선순위 aging: 큐에서 기다린 1초마다 우선순위에 더하는 값. 유효 우선순위 = priority + aging_rate × (노드 시계 − `Task.created_time`). 0이면 끄기(지금 순서와 같음). 식당 시연은 `config/fleet_manager_restaurant.yaml`(100/60 ≈ 1.667: 일반 작업 100이 60 s 기다리면 새 회수 호출 200과 같아짐)을 launch 인자 `extra_params_file`로 얹는다. 근거는 amr_fleet_core README '우선순위 aging' |
| `robot_timeout_s` | `3.0` | 이 시간 동안 `RobotState`가 없으면 후보에서 뺀다 (s) |
| `resend.interval_s` | `1.0` | Ack 없을 때 재전송 간격 (s) launch 인자 `resend_interval_s`(연구 1 재시도 간격 비교) |
| `resend.max_resends` | `5` | 재전송 한도. 첫 발송은 세지 않는다. launch 인자 `max_resends`(연구 1 재전송 비교) |
| `heartbeat_period_s` | `0.2` | heartbeat 주기 (s). 연구 1 실험 변수 |
| `task_table_period_s` | `1.0` | 작업표 방송 주기 (s) |
| `traffic.lease_s` | `5.0` | 구역 허가 유효 시간 (노드 시계, s) |
| `traffic.release_timeout_s` | `30.0` | 점유 로봇이 이 시간 동안 요청·반납이 없으면 구역을 푼다 (노드 시계, s) |
| `traffic.deadlock_strategy` | `revoke` | 교착 해소 전략. `revoke`(순환이 생기면 우선순위 낮은 로봇 허가 회수) / `avoid`(순환을 닫는 대기 요청 거부). [amr_fleet_core README](../amr_fleet_core/README.md) '교착 탐지'. launch 인자 `deadlock_strategy` |
| `traffic.zones_file` | `''` | 구역 목록 파일. 비우면 모든 구역 요청을 거부. launch 인자 `zones_file` (기본 `config/zones.yaml`) |
| `tick_s` | `0.05` | 재전송·구역 만료 확인 주기 (s) |
| `epoch_file` | `''` | 서버 재시작 번호 파일. launch 인자 `epoch_file` (기본 `/tmp/amr_fleet_manager/epoch`) |
| `assignments_csv` | `''` | 할당 호출 기록 경로. 비우면 기록 안 함. launch 인자 `assignments_csv` |

`assignments.csv`의 컬럼은 [하네스 README](../../../tools/harness/README.md#지표-csv)를 따른다. `timestamp`는 노드 시계(`use_sim_time`이면 시뮬레이션 시간), `cost_fn`은 지금 `euclidean`뿐이다.

`fake_robot` ([config/fake_robots.yaml](config/fake_robots.yaml))

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `robot_id` | `amr_01` | launch가 네임스페이스와 같게 넣는다 |
| `start_xy` | `[0.0, 0.0]` | 시작 위치 (map, m). yaml에 로봇별로 둔다 |
| `speed_mps` | `1.0` | 직선 이동 속도 |
| `dwell_s` | `1.0` | 싣기·내리기 시간 |
| `battery.initial_percent` | `100.0` | 시작 배터리 (%). [config/fake_robots_battery.yaml](config/fake_robots_battery.yaml)은 로봇마다 95·80·65·50·40 |
| `battery.move_per_m` | `0.0` | 이동 1 m당 소모 (%). 기본은 닳지 않는다(지금까지의 실험 조건). amr_bt 기본 0.05, `fake_robots_battery.yaml` 0.1 |
| `battery.idle_per_s` | `0.0` | 시간당 소모 (%/s). amr_bt 기본 0.002, `fake_robots_battery.yaml` 0.01 |
| `battery.charge_per_s` | `0.5` | 충전 (%/s). 충전 작업은 충전기에 도착한 뒤 `battery.charge_target_percent`(100)까지 채우고 COMPLETED (그동안 `MODE_CHARGING`, phase `charging`) |
| `battery.reject_below_percent` | `10.0` | 이보다 낮으면 충전이 아닌 작업을 `ASSIGN_BATTERY_LOW`로 거부 (amr_bt와 같다). 0 %가 되면 작업을 쥔 채 그 자리에 선다 (방전 정지) |
| `battery_config` (launch 인자) | `''` | 배터리 파라미터 파일을 `fake_robots.yaml` 위에 덧씌운다 (`config/fake_robots_battery.yaml`: 15–20분에 충전 2–3번이 돌도록 소모율 2–5배) |
| `state_rate_hz` | `2.0` | `RobotState` 주기 |
| `step_hz` | `10.0` | 이동 계산 주기 |
| `server_topic_prefix` | `/fleet` | 서버 → 로봇 토픽 앞부분. launch 인자 `relayed:=true`면 `fleet` |
| `claim_timeout_s` | `5.0` | 다른 로봇의 작업 주장을 세는 시간. 그 로봇의 RobotState가 이만큼 끊기면 뺀다 (서버 `reclaim_timeout_s`와 같게, 실제 시간) |
| `pause_mode` | `stop` | `pause_on_link_loss_s` > 0일 때 끊긴 동안: `stop` 그 자리에서 멈춤 / `leg` 지금 구간(선반까지·목적지까지·싣기·내리기)은 마저 하고 다음 구간 앞에서 대기 (허가 지점 대기, VDA 5050 확정 구간처럼) |
| `speed_mps` (launch 인자) | `1.0` | `fake_robots.launch.py`가 모든 로봇의 `speed_mps`를 이 값으로 덮어쓴다 (연구 1 짧은 작업) |
| `pause_on_link_loss_s` | `0.0` | 서버 heartbeat가 이 시간(실제 시간, s) 동안 안 오면 하던 작업을 멈추고 기다린다(끊기면 멈춤 정책, 상용 AMR 기본 동작을 흉내). 0이면 끊겨도 계속 수행. launch 인자 같은 이름 |

`task_generator` ([launch/task_generator.launch.py](launch/task_generator.launch.py) 인자)

| 이름 | 기본값 | 설명 |
| --- | --- | --- |
| `scenario_file` | `config/scenarios/basic.yaml` | 작업 시나리오. `tasks_file`을 주면 무시 |
| `tasks_file` | `''` | JSON Task 파일 |
| `seed` | `0` | 일정 난수 seed. 하네스 반복 번호. 0도 고정 seed |
| `stations_file` | `config/stations.yaml` | 스테이션 자세 (world) |
| `schedule_out` | `''` | 만든 일정을 JSON Task 파일로 남길 경로 |
| `map_origin_in_world` | `[-0.0439, 1.4712, -0.00088]` | world에서 본 map 원점 `[x, y, yaw]`. 실수로 적는다. 위치추정(`amr_localization`)과 같은 값이어야 한다 |
| `server_node` | `fleet_manager` | 이 노드가 구독해야 일정을 시작한다. 비우면 아무 구독자나 |
| `server_count` | `1` | `server_node` 이름의 구독 노드가 이만큼 있어야 시작한다. 분산 모드(서버 없음)는 `server_node:=task_auction server_count:=<로봇 수>`: 로봇마다 경매 노드가 다 붙기 전에 보낸 작업은 그 작업을 열 로봇이 놓친다 |

## 실행

```bash
# 터미널 1: 서버
ros2 launch amr_fleet_manager fleet_manager.launch.py algorithm:=hungarian
# 터미널 2: 가짜 로봇 3대 (amr_01~03)
ros2 launch amr_fleet_manager fake_robots.launch.py count:=3
# 터미널 3: 작업 요청 (기본 시나리오: 10초마다 60건)
ros2 launch amr_fleet_manager task_generator.launch.py seed:=3 schedule_out:=/tmp/run1/tasks.json
ros2 topic echo /fleet/task_status

# 작업 하나만 손으로 넣을 때
ros2 topic pub --once /fleet/task_requests amr_msgs/msg/Task \
  "{task_id: task_0001, task_type: 0, item_type: 1, pickup_pose: {position: {x: 5.0, y: 5.0}}, dropoff_pose: {position: {x: 20.0, y: 5.0}}}"
```

### 장애 주입기를 거쳐 돌리기

```bash
ros2 launch amr_fleet_manager fleet_manager.launch.py assignments_csv:=/tmp/run1/assignments.csv
ros2 launch amr_fault_injector fault_injector.launch.py delay_ms:=200.0 loss_pct:=5.0 seed:=1
ros2 launch amr_fleet_manager fake_robots.launch.py count:=5 relayed:=true
```

가짜 로봇은 10대까지 띄울 수 있다(`config/fake_robots.yaml`에 시작 위치가 있는 수). 6대 이상이면 장애 주입기도 같은 수로 띄워야 6번 이후 로봇에 중계본이 간다.

```bash
ros2 launch amr_fault_injector fault_injector.launch.py num_robots:=10
ros2 launch amr_fleet_manager fake_robots.launch.py count:=10 relayed:=true
```

하네스는 이 상태에서 `/fleet/*`, `/<robot>/fleet/*`를 rosbag2로 녹화하면 `response_time.csv`(Ack 컬럼)·`fleet_latency.csv`의 원자료가 된다. 가짜 로봇은 `/<robot>/odom`을 내지 않으므로 응답 시간(`response_time`) 자체는 실제 로봇 스택에서만 잰다.

### Fleet 지표 변환 (`fleet_metrics`)

```bash
# 녹화: 서버 원본, 로봇별 중계본, 로봇 → 서버, odom (응답 시간용)
ros2 bag record -o /tmp/run1/rosbag -e '/fleet/.*|/amr_0[1-5]/fleet/.*|/amr_0[1-5]/odom'
# 변환: --delay-ms는 그 실행의 주입 지연 (관측 마감 계산)
ros2 run amr_fleet_manager fleet_metrics /tmp/run1/rosbag --out /tmp/run1 --delay-ms 200
```

| 결과 | 내용 |
| --- | --- |
| `fleet_latency.csv` | 원본 메시지 1건 × 로봇 1대마다 1행 (`topic, robot, key, send_time, recv_time, latency_ms, delivered`) |
| `response_time.csv` | 할당 명령 1건마다 1행 (명세서 컬럼 + `robot, task_id, latency_sim_ms, assignment_id, ack_time, ack_rtt_ms, resends`) |
| `task_outcomes.csv` | 작업 1건마다 1행 (`task_id, request_time, first_assign_time, robots, final_state, end_time, task_time_s, distance_m, error_code, runners`). `robots`는 서버가 맡긴 로봇 순서(공백 구분), `final_state`는 어느 로봇이든 `COMPLETED`를 보고했으면 `COMPLETED`(하이브리드에서는 경매로 맡은 로봇이 끝낼 수 있다), 아니면 마지막 할당 뒤 그 로봇의 `FAILED`, 없으면 빈칸. 먼저 맡은 로봇에게 밀려난 `FAILED`(`ASSIGN_TASK_TAKEN`)는 끝으로 보지 않는다. `error_code`는 `FAILED`일 때 그 보고의 `ErrorInfo.code`(예: 203 위치, 501 작업 시간 초과). `runners`는 `IN_PROGRESS`를 보고한 로봇(둘 이상이면 중복 실행) |
| `fleet_modes.csv` | 하이브리드 실행만. 로봇별 모드 구간 1개마다 1행 (`robot, mode, start_time, end_time, duration_s`), `mode`는 `central`·`decentral`. `/fleet/robot_modes`(`RobotFleetMode`)에서 만든다 |
| `recovery.csv` | `fault_events.csv`에 `robot_kill:<로봇>`이 있을 때만. 강제종료 1건 × 그 로봇이 하던 작업 1건마다 1행 (`robot, kill_time, task_id, reassign_time, reassigned_robot, recovery_s, completed`). `recovery_s` = 다른 로봇에 다시 할당된 시각 − 죽은 시각. 놀던 로봇이면 `task_id`가 빈 행 1개 |
| `robot_states.csv` | `/fleet/robot_states` 1건마다 1행 (`time, robot, x, y, mode, task_id`). 아래 `fleet_plot`의 원자료 |
| `meta.json` | `observation_cutoff` (`end, delay_ms, grace_s, resend_grace_s, cutoff, ack_cutoff, start`). 다른 키는 그대로 둔다 |

형식과 정의는 [하네스 README](../../../tools/harness/README.md#지표-csv)를 따르고, 아래는 구현에서 정한 것이다.

- 원본과 중계본은 **직렬화 바이트**로 짝짓는다. 장애 주입기가 바이트를 그대로 넘기므로 정확하고, `zone_grants`의 `request_id`처럼 로봇마다 겹치는 번호에 헷갈리지 않는다. `key` 컬럼은 읽기용이다.
- 할당 명령은 (`robot_id`, `assignment_id`, `header.stamp`)로 구분한다. 서버가 재시작하면 번호가 1부터 다시 시작하지만 stamp가 달라 섞이지 않는다. Ack는 `assignment_stamp`로 짝짓는다. 취소(`ACTION_CANCEL`)는 응답 시간 대상이 아니다.
- 관측 시작: `start` = 주기 토픽(heartbeat, task_table)의 모든 로봇 중계본이 한 번씩 녹화된 시각 − `delay_ms`. 그 전에 보낸 메시지는 `delivered`를 비운다. rosbag이 원본을 중계본보다 먼저 구독해 녹화 초반 약 1초가 손실로 잡히던 문제 (10/10 GCP 첫 하네스 실행: 손실 0% 주입에 0.8%).
- 관측 마감: `cutoff` = 끝 − `delay_ms` − `grace_s`(1초) 뒤에 보낸 메시지는 `delivered`를 비운다. `ack_cutoff` = `cutoff` − `resend_grace_s`(5초 = 서버 재전송 1초 × 5회) 뒤에 보낸 명령은 `response_time.csv`에 행을 만들지 않는다.
- `response_time`은 `/<robot>/odom`이 bag에 있을 때만 채운다. 임계값: 선속도 0.01 m/s 또는 각속도 0.05 rad/s.
- 로봇 → 서버 방향은 장애를 걸지 않는다(D8 제안). 걸게 되면 Ack 원본·중계본 짝짓기를 추가한다.

### 작업 타임라인 그림 (`fleet_plot`)

GUI(rviz·Gazebo) 없이 실행 하나를 눈으로 보는 그림. 하네스 `fleet_fake`가 `fleet_metrics` 다음에 부른다. 보기용이라 판정에는 쓰지 않는다.

```bash
ros2 run amr_fleet_manager fleet_plot /tmp/run1            # → /tmp/run1/plots/timeline.png
# ROS 없이 (matplotlib만). GCP 결과 폴더를 받아 맥에서 다시 그릴 때
PYTHONPATH=src/fleet/amr_fleet_manager python3 -m amr_fleet_manager.fleet_plot <실행 폴더>
```

`timeline.png`는 로봇마다 한 줄이다.

- 작업 구간: `current_task_id`가 같은 동안. 작업마다 색이 다르고, 막대가 넓으면 작업 이름을 쓴다
- ERROR·E-Stop: 막대 아래 빨간 띠
- RobotState가 3초 넘게 끊긴 구간: 빗금 (죽고 다시 뜨지 않은 로봇은 실행 끝까지)
- 로봇 강제종료: 그 로봇 줄의 빨간 세로선. 서버 강제종료·재시작: 전체 점선
- 회수된 작업의 재할당: 죽은 로봇 → 넘겨받은 로봇 화살표 (`recovery.csv`, 작업 이름 + 회수 시간)

- 읽는 파일이 없으면 그 부분만 빼고 그린다. `robot_states.csv`가 없거나 비면 그림을 쓰지 않는다.
- 그림이 실패해도(matplotlib 없음, 읽기 오류 등) traceback만 찍고 늘 0으로 끝난다. 그림 때문에 하네스 실행이 실패(`outcome: error`)가 되어 측정 결과까지 버려지지 않게 하기 위해서다 (하네스 `plot_run.py`와 같은 정책). 잘린 줄(쓰는 도중 강제종료 등)은 건너뛰고 나머지로 그린다.
- 그림 글자는 한글 글꼴 문제를 피하려고 영어로 쓴다.

## 테스트

```bash
colcon test --packages-select amr_fleet_manager
```

- `test/test_dispatcher.py`, `test/test_robot_sim.py`, `test/test_fleet_metrics.py`, `test/test_task_gen.py`: rclpy 없이 할당·재전송·수신 규칙·이동 모델·지표 변환·작업 일정을 확인한다.
- `test/test_exception_manager.py`: 예외 관리 에피소드 시계(시작·끝, 이유 바뀜, 20 s 판단, 60 s·배터리 호출, 구역 줄서기)와 켰을 때 dispatcher 실패 길(짐 실은 작업 붙잡기, 같은 목표 재전송 없음, `stall_s` 안 셈)을 rclpy 없이 확인한다.
- `test/test_fleet_metrics_bag.py`: 실제 rosbag2(sqlite3)을 써서 `fleet_metrics`가 읽고 변환하는지 확인한다 (ROS 환경에서만).
- `test/test_fake_fleet_launch.py`: 서버와 가짜 로봇 1대를 띄워 요청 → 할당 → Ack → 완료, 구역 허가 → 대기 → 반납 후 넘김을 확인한다.
- `test/test_server_kill_launch.py`: 서버를 죽였다 다시 띄워 heartbeat가 끊겼다가 epoch 2로 돌아오는지, `fault_events.csv`가 남는지 확인한다.
- `test/test_task_generator_launch.py`: JSON Task 일정대로, map 좌표로 바꿔 발행하는지 확인한다.

## 중복 실행 정리 (하이브리드)

같은 작업을 두 로봇이 맡으면 `TaskStatus.start_time`(수락 시각)이 가장 이른 로봇이 계속한다. COMPLETED를 보고한 로봇이 있으면 그 로봇이 주인이다 ([architecture.md 5-2절](../../../docs/architecture.md#5-2-하이브리드-폴백-연구-1-비교군-1016-하연-설계), `amr_fleet_core.claims`).

- 서버(`dispatcher`): 맡기지 않은 로봇의 보고라도 그 로봇이 주인이면 장부의 맡은 로봇을 바꾸고, 원래 로봇에게 보내던 재전송을 그만둔다. `ErrorInfo.ASSIGN_TASK_TAKEN`(104)으로 온 FAILED·거부 Ack는 주인에게 넘기고 재시도로 세지 않는다.
- 가짜 로봇(`fake_robot`): `/fleet/task_status`·`/fleet/robot_states`를 듣고, 다른 로봇이 먼저 맡은 작업은 거부 Ack(`ASSIGN_TASK_TAKEN`)로 돌려보낸다. 하던 작업에 더 이른 주인이 보이면 멈추고 FAILED + `ASSIGN_TASK_TAKEN`을 보낸다. 같은 작업을 다른 출처(서버·경매)에서 또 받으면 다시 시작하지 않고 수락만 한다.
- 주장은 그 로봇이 살아서 그 작업을 하는 동안만 센다. RobotState가 `reclaim_timeout_s`(가짜 로봇은 `claim_timeout_s`, 둘 다 5초) 넘게 끊기거나, 그 뒤 RobotState의 `current_task_id`가 다른 작업이면 뺀다.

## 미결

| 쟁점 | 초안 |
| --- | --- |
| 구역 목록 | 좁은 통로 2곳 확정. 교차로는 이진이 월드 좌표로 추가, 지도 v1(10/9) 뒤 map 좌표로 확정 |
| 서버 재시작 직후 구역 | 새 서버는 구역 장부가 비어 있어, 통로 안에서 빠져나오는 로봇이 있어도 다른 로봇을 허가할 수 있다. 재시작 뒤 한동안 허가를 보류하거나 `ZoneRequest`에 "구역 안" 표시가 필요 |
| 경로 충돌 예측 | 이진: Nav2 전역 경로 `/<ns>/plan` (`nav_msgs/Path`, map 프레임)을 그대로 구독 |
| 교착 해소 | 2종(`traffic.deadlock_strategy`). 로봇 쪽 처리(REVOKED 후진, REJECTED 재계획)는 `amr_zone_client` 몫. `avoid`에서도 REVOKED가 올 수 있다(amr_fleet_core README). 구역 안에서 REVOKED를 받을 때 BT와 맞추는 방법, 회수 대상을 구역 밖 로봇으로 고를 수 있게 `ZoneRequest`에 "접근 중/구역 안" 상태를 넣을지는 10/12 회의에서 정한다 |
| 가짜 로봇의 구역 요청 | `fake_robot`은 구역을 요청하지 않는다 |
| 작업 취소 | `ACTION_CANCEL` 발행 경로 없음 (가짜 로봇은 받으면 처리한다). 취소로 멈춘 작업은 FAILED + `ErrorInfo.ASSIGN_CANCELED`로 보고받고 다시 할당하지 않는다 |
| FAILED 작업 | `assignment.failed_retries`(1)번까지 다시 할당한다(10/8, 분산 재경매와 같게). 취소(`ASSIGN_CANCELED`)는 빼고 센다. 다시 맡을 로봇은 고르지 않는다(같은 로봇이 다시 받을 수 있음). "다른 로봇 우선"은 분산과 같이 정한다(10/12 회의) |
| 로봇 끊김 | `reclaim_timeout_s` 뒤 작업을 회수해 다시 할당한다. 로봇이 살아 돌아와 옛 작업을 계속하면 "먼저 수락한 쪽이 주인" 규칙으로 정리한다(아래 "중복 실행 정리"). 분산 경매에는 같은 회수가 없다(비교 실험 전에 이진과 맞춤) |
| 작업표 크기 | 끝난 작업도 계속 싣는다. 장시간 운용(4시간) 전에 정리 규칙을 정한다 |
| 로봇 → 서버 토픽 장애 주입 | [api.md 4-4절](../../../docs/api.md#4-4-쟁점-정리) 미결 |
