# harness

회귀 테스트 하네스 (담당: 민지). 명세서 5-2절.

- 같은 시나리오를 N회 반복해 KPI의 평균·신뢰구간을 산출한다.
- 장애 조건(지연·손실)별 결과와 ros2_tracing 데이터를 수집한다.
- `.github/workflows/fleet-test.yml`이 GCP 러너에서 `docker_run.sh`로 이 하네스를 돌린다 (입력: 시나리오, 반복 횟수, 지연·손실, 로봇 강제종료, 라벨, 시나리오 값 `params`, 새 컨테이너 모드). 로컬 명령의 `docker_run.sh`를 `gcp_run.sh`로 바꾸면 같은 인자로 GCP에서 돈다 ([GCP README](../infra/gcp/README.md) "3. 실행").
- 로그 포맷은 명세서 1-4절 "성능 지표 측정 절차" 표를 따른다.

## 실행 (하네스 v1)

시나리오를 N회 반복하고, 실행마다 `results/<run_id>/`에 결과와 `meta.json`을 남긴 뒤 실행 단위 부트스트랩으로 요약한다. 반복마다 시뮬레이터부터 전부 새로 띄운다.

```bash
# ROS 환경(워크스페이스 source) 안에서
python3 tools/harness/run.py loc_basic -n 10
python3 tools/harness/run.py fleet_fake -n 10 --set delay_ms=200 --set loss_pct=5 --label d200_l5

# 호스트에서 컨테이너로 (필요한 패키지만 빌드하고 run.py를 부른다)
tools/harness/docker_run.sh loc_basic -n 10
HARNESS_FRESH=1 tools/harness/docker_run.sh loc_basic -n 10   # 반복마다 새 컨테이너

# GCP 러너로 (같은 인자, 지금 브랜치의 PR 코드. RTF 1.0, 결과는 버킷)
tools/harness/gcp_run.sh loc_basic -n 10
tools/harness/gcp_run.sh fleet_fake -n 10 --set delay_ms=200 --ref dev --slot b1   # 슬롯 b1 (c2d-standard-8)

# 여러 조건을 슬롯에 줄 세워 (GitHub는 같은 슬롯에 대기 실행을 1개만 남긴다. GCP README "슬롯")
# 다른 사람 실행이 쓰거나 기다리는 슬롯은 비었어도 넣지 않는다 (넣으면 그 사람의 대기 실행이 취소된다)
caffeinate -i python3 tools/harness/gcp_batch.py conditions.txt --slots b1,b2,b3,b4 --ref dev

# 켬·끔 짝 측정: 같은 seed 묶음으로 조건 목록을 만들어 16코어 c1·c2에 (같은 seed의 켬·끔이 같은 때 돈다)
python3 tools/harness/pair_conditions.py demo_s11 --seeds 101-120 --batch 3 \
  --mode on cost_fn=congestion --mode off cost_fn=euclidean \
  --set duration_s=360 --set stop_at_order_phase=loading --set record_video=false --fresh > s11.txt
caffeinate -i python3 tools/harness/gcp_batch.py s11.txt --slots c1,c2 --ref $(git rev-parse upstream/dev)
# 끝나면 그 기록(s11.txt.log.csv)의 실행만 받는다 (같은 라벨의 다른 날 결과가 섞이지 않는다, 영상 빼고)
python3 tools/harness/gcp_fetch.py s11.txt.log.csv --out runs_s11

# 실행 목록(index.csv)에 한 줄 더하기 (fleet-test.yml이 버킷에 올리며 쓴다, ROS 불필요)
python3 tools/harness/index_run.py tools/harness/results/<out 폴더> --index index.csv --path <결과 위치>

# 이미 있는 결과 폴더를 다시 요약 (ROS 불필요)
python3 tools/harness/summarize.py tools/harness/results/loc_basic_*
```

| 옵션 | 설명 |
| --- | --- |
| `-n` | 반복 횟수. 반복 i의 `seed` = `seed_base` + i (시나리오 기본 1. 0은 여러 노드에서 "매번 무작위"라 쓰지 않는다) |
| `--label` | 조건 이름. 요약에서 같은 시나리오·라벨끼리 묶는다 |
| `--set 이름=값` | 시나리오 `params` 덮어쓰기 (지연·손실, 지도 경로 등) |
| `--config <패키지>/<share 경로>=<파일>` | 설치된 설정 파일을 실행 동안만 바꿔 끼운다 (튜닝 후보 비교). 파일 해시를 `meta.json`의 `config_overrides`에 남기고 끝나면 되돌린다 |
| `--max-attempts` | 기동 단계 실패(lifecycle 응답 유실 등) 때 같은 반복을 다시 시도하는 최대 횟수 (기본 3). 실패한 시도는 `_failN` 폴더로 남는다 |
| `HARNESS_PACKAGES` (환경 변수) | `docker_run.sh`가 빌드할 패키지(`--packages-up-to`). 기본은 `loc_basic`·`fleet_fake`에 필요한 것 |
| `--no-dds-isolation` | 아래 DDS 격리를 끈다. 지금 셸의 `ROS_DOMAIN_ID`를 그대로 쓴다 |
| `--repeat-offset`, `--stamp` | 반복을 나눠 부를 때 반복 번호·seed 시작과 결과 폴더 시각을 맞춘다. 같은 `--stamp`면 요약이 그동안의 반복을 모두 묶는다 (`HARNESS_FRESH`가 쓴다) |

**반복 사이 격리**: 한 컨테이너에서 반복하면 앞 실행의 DDS 흔적(ros2 daemon의 노드·토픽 캐시, 공유 메모리 파일, 늦게 도착한 발견 메시지)이 다음 실행에 섞일 수 있다. 그래서 하네스는 기본으로

1. 시도(재시도 포함)마다 `ROS_DOMAIN_ID`를 1~100 사이에서 바꾼다. 시뮬레이터·노드·`ros2` CLI·주행 프로세스가 모두 같은 값을 물려받고, Gazebo 통신도 `IGN_PARTITION`으로 나눈다. 0은 손으로 띄운 노드의 기본값이라 쓰지 않고, 101보다 크면 Fast DDS 포트가 리눅스 임시 포트와 겹친다.
2. 시도가 끝나면 `ros2 daemon stop`과 `fastdds shm clean`(죽은 프로세스의 공유 메모리 파일만 지움)을 한다.
3. 쓴 값은 `meta.json`의 `dds`(`ros_domain_id`, `reset`)에 남는다.

격리가 되는지 보는 기록도 `meta.json`에 남긴다. 같은 조건을 5~10번 연달아 돌려 뒤 반복으로 갈수록 나빠지는지 본다.

- `ready_s`: 실행 시작부터 프로세스마다 준비(`ready_topic`·`ready_cmds` 통과)될 때까지 걸린 시간(초). 뒤 반복에서 늘거나 기동 실패(`_failN`)가 늘면 격리 문제다.
- `leftover_processes`: 정리(프로세스 그룹 종료·`cleanup`) 뒤에도 살아 있는 ROS·Gazebo 프로세스. 비어 있어야 한다. 남은 시뮬레이터가 `/clock`을 계속 내면 다음 실행의 시계가 튀고, 같은 이름의 발행자가 겹친다.

**동시 실행 격리**: `docker_run.sh`는 실행마다 전용 docker 네트워크(`amr-harness-<시각>-<PID>`, 라벨 `amr-harness`)를 만들고 끝나면 지운다. 컨테이너마다 첫 시도가 같은 도메인 1·`IGN_PARTITION harness_1`로 시작하므로, 기본 bridge에 둘을 같이 띄우면 멀티캐스트 발견이 서로 넘어가 상대 시뮬레이터의 `/clock`·스캔·Nav2 액션 서버가 섞였다 (11/28 zone_pass 병렬 16실행 무효. `drive.log`에 `more than one action server`, `system.log`에 `Moved backwards in time`). 강제 종료로 남은 네트워크는 72시간 뒤 다음 실행이 치운다. 같은 머신에서 여러 개를 돌릴 때는 빌드가 메모리를 많이 써서(docker 메모리 8 GB에서 둘이 같이 빌드하면 `cc1plus` Killed) 앞 실행의 빌드가 끝난 뒤 다음 것을 띄운다. 시뮬레이션이 CPU를 나눠 쓰므로 `real_time_factor`도 내려간다(1개 약 0.85 → 2개 약 0.6~0.7). 시간은 시뮬레이션 시각으로 재지만 제어 주기를 놓쳐 주행이 달라질 수 있다 (11/28 확인: 손님 없는 통로 통과가 혼자면 10/10, 둘이면 9/10). 통과 시간·성공률처럼 주행을 재는 실험은 한 번에 하나씩 돌리고, 같이 돌렸다면 `real_time_factor`를 함께 적는다.

그래도 뒤 반복으로 갈수록 결과가 달라지는지 의심되면 `HARNESS_FRESH=1`로 반복마다 컨테이너를 새로 띄워 비교한다. 빌드 결과는 이번 실행 동안만 쓰는 docker 볼륨에 두어 두 번째 컨테이너부터는 빌드가 거의 없고, 끝나면 볼륨을 지운다. Discord 요약은 마지막 반복에서 한 번만 보낸다.

**시나리오** (`scenarios/*.yaml`)

| 이름 | 내용 | 주요 결과 |
| --- | --- | --- |
| `loc_basic` | 로봇 1대, 지도 v0. 정지 → 직진 3 m → 한 바퀴 → 반 바퀴 → 복귀 직진 → 정지. 약 1분 | `eval_ekf/`·`eval_amcl/`의 `localization.csv`·궤적 |
| `kidnap` | 로봇 1대, 지도 v1. 직진 3 m 후 정지하면 Gazebo `set_pose`로 순간 이동, 복구 노드(`kidnap_recovery`)가 감지·복구. `--set mode=far`면 다른 통로로 옮긴다. 약 2분 | `kidnap/kidnap.json`(판정), `kidnap_samples.csv`(진행·옆·방향 오차), `kidnap_states.csv`, `events.csv`. 요약 `kidnap.success` 평균 = 성공률 |
| `fleet_fake` | 서버 + 장애주입기 + 가짜 로봇 5대 + 작업 생성기(60건) + rosbag. 약 11분. `kill_robot`으로 로봇 장애 | `fleet_latency.csv`, `response_time.csv`(Ack), `task_outcomes.csv`, `recovery.csv`(로봇 장애 시), `tasks.json`, `assignments.csv`, `fault_events.csv`, `robot_states.csv`, `plots/` |
| `fleet_battery` | 서버 + 가짜 로봇 5대(압축 배터리, `fake_robots_battery.yaml`) + 작업 생성기(`battery_{load}.yaml`, 1020 s) + rosbag. 약 18분. 장애 주입 없음. `policy`(B0 지금 코드 / B1 20 % 충전 / P1 자동 충전 + 최소 N대 + 에너지 예측 / P2 P1 + 피크 대비), `load`(flat / peak) | `fleet_fake`와 같음(`robot_states.csv`에 `battery` 열). 요약: `fleet.battery_min`·`battery_depleted`(방전 정지 로봇)·`charging_max`·`serviceable_min`·`charges`, 배송 지표는 서버가 만든 충전·복귀 작업을 뺀 값, `fleet.assign_wait_s.*`·`task_time_s.p95` |
| `fleet_foodcourt_battery` | 서버(식당 설정) + 가짜 로봇 5대(식당 시작 위치, 압축 배터리) + 작업 생성기(`foodcourt_{load}.yaml`: 한가함 → 몰림 → 한가함 두 번, 1020 s) + rosbag. 약 18분. `policy`(L legacy 자동 충전 30 % + 최소 2대 / O 수시 충전 `fleet_manager_foodcourt.yaml`), `load`(burst 몰림 6 s 간격 / rush 2 s 간격, 회수 확인) | `fleet_battery`와 같음. 추가 요약: `fleet.charges_opportunity`(기회 충전 수)·`charge_cancels`(서버가 중단한 충전, 배송 실패에 안 넣음)·`charger_overlap`(충전 중 두 로봇이 0.5 m 안) |
| `fleet_i12` | `fleet_fake` + 지연 100 ms·손실 5%. test-plan I12 자동 판정 | `fleet_fake`와 같음. 요약 `i12.*` |
| `nav_compare` | 로봇 1대, 지도 v1, Nav2 데모 + 목표 1곳. `--set controller=dwa\|teb --set scenario=clear\|obstacle`. 약 1분. `HARNESS_PACKAGES="amr_bringup amr_nav2_plugins"` 필요 | `nav_result.json`(성공·도착 시간·최소 장애물 거리·경로 길이·CTE, GT), `nav_series.csv` ([experiments/teb_compare](../../experiments/teb_compare/README.md)) |
| `nav_avoidance` (**초안, 미실행**) | 로봇 1대 DWA 데모 + 1.0 m/s로 경로를 가로지르는 작업자 1명 + 추적 노드. 약 1분. test-plan I17 | `avoidance/`의 `avoidance.csv`·`avoidance_summary.json`·GT 원자료 ([amr_safety README](../../src/perception/amr_safety/README.md#회피-평가-i17)) |
| `nav_avoidance_restaurant` | 식당 돌발 손님 회피 장면 (2안 영상 녹화). 서빙 로봇 1대(식당 안전 설정·추적, 1호 카메라 + YOLO)가 가로 통로를 따라 t07로 가는 동안, 손님 1명이 1호가 다가오면(`start_trigger`) 테이블 사이에서 나와 앞을 한 번 가로지른다. 위치추정 정답, 장애물은 고정 파일(`dynamic_obstacles_restaurant_avoid.yaml`). `--set scene=headon_stall`이면 매장 앞 통로에서 마주 오는 손님을 비켜 가고, `scene=two_stall`이면 그 뒤 손님 하나가 더 앞을 가로지른다 (시연 영상 소스) | `avoidance/`(충돌·이격), `rosbag/`(정답 위치·스캔·추적·안전 상태·경로·인식 결과), `video/`(1호 카메라 mp4), `logs/obstacles.log`의 손님 '출발 신호' 시각 |
| `tracking_kpi_a·b·c05·c10·c15·d·e` | 추적 정확도 KPI. 로봇 1대(화면·카메라 끔) + LiDAR 필터 + 추적 + `tracking_eval`, 장애물은 맨 마지막에 띄운다. A·B·D 로봇 정지 300 s, C 정면 접근 0.5·1.0·1.5 m/s 40 s, E 로봇 주행. 장애물 시드 = seed + `seed_offset`(기본 0, 추적기 개발용 녹화는 `--set seed_offset=1000`). 개발용 장면 `tracking_kpi_cdev`(정면 1.25 m/s, 12 m 출발, 판정에 안 씀). 공통 틀 `tracking_kpi`는 직접 돌리지 않는다 ([perception.md](../../docs/algorithms/perception.md) 1-7) | `tracking/`의 `frames.csv`·`episodes.csv`·`summary.json`, `rosbag/`(world → `amr_01/odom` 고정 TF = 출발 자세가 있어 Foxglove에서 world 기준으로 GT·트랙이 겹친다. E는 휠 오도메트리가 어긋난 만큼 틀어진다). 요약 `track.*`(아래 "추적 지표") |
| `yolo_fps` | YOLO 인식 추론 속도 KPI. 로봇 1대(위치 추정 + 카메라 + `detection:=true`, 서 있음) + 동적 장애물 5개 + 화물 상자. 표지판 2개·화물·작업자가 보이는 자리([fps_robots.yaml](../../experiments/yolo/fps_robots.yaml))에서 데움 10 s 뒤 실제 시간 120 s를 잰다. 약 4분 | `detection/fps.json`(`detection_fps.py`가 `logs/system.log`의 5 s 통계 줄 중 측정 구간 안 것만 모은다), `cpu.csv`. 요약 `detect.*`(아래 "인식 지표") |
| `restaurant_soak_mppi` | 식당 로컬 플래너(Nav2 MPPI) 측정. 서빙 로봇 5대·amcl·전체 스택(추적·안전·충전)에 일과 손님·작업 일정을 300 s 돌린다(`timeout_s` 3600). `restaurant_soak`과 달리 평활 전·후 명령과 정답 위치(`ground_truth/odom`)도 기록한다. 끝나면 `postprocess`가 `mppi_metrics.py`를 자동으로 돌린다 | `rosbag/`, `mppi_metrics.json`·`mppi_metrics.md`, `assignments.csv`, `tasks.json`, `cpu.csv` (아래 "MPPI 측정 지표") |

`fleet_fake`는 Fleet 계층(지연·손실·Ack)만 잰다. 가짜 로봇은 `odom`을 내지 않아 응답 시간 KPI(200 ms)는 비어 있으므로, 그 Before 데이터는 실제 로봇 스택 시나리오가 따로 필요하다. 서버 강제종료 `kill_at_s`는 서버 launch 시작 기준이라 작업 시작보다 약 10초 빠르다.

시나리오 파일은 `processes`(띄울 명령, `ready_topic`으로 준비 확인, `stop_first`·`wait_files`로 기록 노드를 먼저 끝냄), `driver`(`segments`: `cmd_vel` 구간 / `wait`: 시간만 기다림 / `command`: 셸 명령이 끝날 때까지, 0이 아닌 종료 코드면 주행 실패), `postprocess`(예: `fleet_metrics`), `cleanup`으로 이루어진다. 명령 안의 `{run_dir}`, `{seed}`, `params` 이름은 실행마다 채워진다.

- 프로세스에 `enabled: "{이름}"`을 두면 채운 값이 `false`·`0`·`no`·`off`·빈칸일 때 그 프로세스를 띄우지 않는다.
- `param_sets`는 param 하나의 값에 딸린 다른 params를 채운다. `--set`으로 직접 준 이름은 덮어쓰지 않고, 표에 없는 값이면 실행 전에 멈춘다. 값 안의 `{이름}`은 다른 params로 채운다. 표에 `_blocked: 이유`가 있으면 그 값은 실행 전에 멈춘다(선행 PR 머지 전. 로컬 스모크만 `--allow-blocked`).
  - `fleet_fake`의 `fleet_mode`(연구 1 비교군): `central`(기본, 서버만) / `decentral`(서버 없음, 로봇마다 경매 노드, 작업 생성기는 경매 노드 N개가 붙을 때까지 기다림) / `hybrid`(서버 + 경매 노드, 경매 노드에 `fleet_mode:=hybrid`). 분산·하이브리드면 장애 주입기가 경매 토픽도 중계한다(`relay_auction`). `meta.json` `fault`에 `fleet_mode`·`relay_auction`이 남는다. 분산·하이브리드는 #213·#215 머지 전까지 `_blocked`다.
  - 예: `python3 tools/harness/run.py fleet_fake -n 10 --set fleet_mode=decentral --set delay_ms=200 --label dec_d200`

**그림과 녹화** (`loc_basic`, `nav_kpi`, `fleet_fake`)

- 실행이 끝나면 `postprocess`가 `plot_run.py`로 `plots/*.png`를 남긴다. 위치추정: `loc_traj.png`(지도 위 GT·EKF·AMCL 궤적), `loc_error.png`(시간에 따른 오차, 구간 색, KPI 점선). Nav KPI: `nav_map.png`(지도 위 계획 경로·GT 궤적·성공/실패 목표), `nav_time.png`(예측·실제 주행시간). 그림이 실패해도 실행 결과는 그대로다(늘 0으로 끝남). 지난 결과도 `python3 tools/harness/plot_run.py <실행 폴더> --map <지도 yaml>`로 다시 그린다 (ROS 불필요)
- `fleet_fake`는 `fleet_metrics` 다음에 `fleet_plot`(`amr_fleet_manager`)이 `plots/timeline.png`(로봇별 작업 구간·상태 끊김·강제종료·회수된 작업의 재할당)를 남긴다. 실패 정책은 같다(늘 0으로 끝남). 지난 결과는 `PYTHONPATH=src/fleet/amr_fleet_manager python3 -m amr_fleet_manager.fleet_plot <실행 폴더>` (ROS 불필요). 가짜 로봇은 스테이션 사이를 직선으로 움직여 지도 위 궤적은 그리지 않는다
- `rosbag/`에 가벼운 토픽만 녹화한다: `/map`, `/tf`, `/tf_static`, `amcl_pose`, GT (`nav_kpi`는 `plan`·`cmd_vel` 추가). 스캔·카메라는 뺀다. Foxglove·Lichtblick에 `rosbag_0.db3`를 끌어다 놓으면 열린다. 이미지에 mcap 저장 플러그인이 없어 sqlite3로 남긴다
- 크기: `loc_basic` 1회 약 9 MB(0.025 m 지도 4 MB + GT). `nav_kpi`는 50쌍이면 수백 MB라 기본으로 끄고, 실패한 쌍을 볼 때 `--set record=true`. `--set record=false`로 끈다
- 추천 흐름: N회 돌린 뒤 `plots/`로 이상한 실행을 고르고, 그 실행의 bag을 열어 자세히 본다

**seed 규칙** (하연 제안, 10/6)

1. 하네스는 seed를 항상 직접 넘기고 1부터 시작한다. N회 반복이면 1, 2, …, N. 0은 넘기지 않는다(`--seed-base`가 1 미만이면 거부).
2. 실행 하나에 seed 하나. 그 실행의 모든 무작위 요소(작업 일정, 통신 손실, 엔코더 노이즈, 동적 장애물)에 같은 값을 넘긴다. 패키지마다 내부 난수열을 따로 만들어 서로 얽히지 않는다.
3. 0은 손으로 돌릴 때의 기본값으로 남긴다. 패키지마다 0의 뜻이 다르다(`amr_odometry`·`amr_gazebo`는 매번 무작위, Fleet 쪽은 고정값). 하네스 결과에는 0이 나오지 않는다.
4. 튜닝·예비 실험은 `--seed-base 1001`, 본 실험(보고·KPI 판정)은 1~N. 튜닝에 쓴 seed로 성능을 보고하면 결과가 좋게 치우친다(명세서 4장 연구 2와 같은 원칙).
5. `meta.json`의 `seed`에 실제로 넘긴 값을 남긴다. GCP에서도 `gcp_run.sh --seed-base 1001`(워크플로 params `seed_base=1001`, 라벨 필수)로 첫 seed를 바꿀 수 있으니 새 개발·튜닝 실행은 이쪽을 쓴다 (`meta.json` `seed` = 실제 값). 예전 방식으로 시나리오가 params `seed_offset`으로 시드를 옮기면(`--set seed_offset=1000`: `tracking_kpi`, `nav_avoidance`) `seed`는 반복 번호에서 온 1~N 그대로이고, 실제로 넘긴 값 `seed + seed_offset`은 `scene_seed`에 남는다. 본 측정인지는 `scene_seed`로 가른다(`experiments/tracking_kpi/check_main.py`는 `scene_seed` 1~10과 `seed_offset` 0을 본다). `seed_offset`이 정수가 아니거나 합이 1 미만이면 돌리기 전에 멈춘다.

seed로 묶이지 않는 무작위성도 있다. 같은 seed로 다시 돌려도 위치 오차 RMSE가 최대 2 cm 달랐다(10/6, AMCL 파티클 필터·Gazebo 센서 노이즈·메시지 도착 순서 등). 그래서 같은 seed가 "같은 조건"은 보장하지만 "같은 결과"는 보장하지 않고, 판정은 N회 반복의 신뢰구간으로 한다.

**회피 지표** (`nav_avoidance`, test-plan I17): `avoid.<로봇>.collisions`·`min_clearance`·`max_deviation`·`max_return_s`·`pass`(`avoidance_summary.json`). 원 명세 KPI는 "30회 모두 충돌 0건·이탈 1 m·복귀 5초"라 평균·CI가 아니라 최악값으로 판정해야 하므로 요약의 KPI 열은 비워 두고, 판정은 `ros2 run amr_safety avoidance_report <실행 폴더들>`로 한다.

**추적 지표** (`tracking_kpi_*`, 판정 기준은 [perception.md](../../docs/algorithms/perception.md) 1-7): `track.*`(`tracking/summary.json`, `amr_tracking` `tracking_eval`). 판정하는 지표는 셋이다.

- `track.pred_gain_1s` = 정지 가정 RMSE − 등속 예측 RMSE(+1 s, 움직이는 GT). P1: CI 하한이 0보다 크면 PASS. 0과 같아도 FAIL이다(추정 속도가 0이면 두 값이 같다)
- `track.vel_in_range.rmse` = 센서 범위(12 m) 안 짝의 속도 벡터 RMSE. P2: CI 상한 ≤ 0.2 m/s. 3막 재측정부터다(1차 결과 후·재측정 전 등록, perception.md 1-7 "P2 보완"). 그 밖은 LiDAR 점이 적고 DWA·안전 노드가 쓰지 않는 거리다. 전체 거리 `track.vel.rmse`는 참고 지표로 남긴다(1차 본측정 판정은 이 값)
  - 1차 본 측정 결과는 그때의 요약(#258) 기준이다. 그때 평가 결과에는 `vel_in_range`가 없어, 1차 폴더를 지금 코드로 다시 요약하면 P2 판정이 나오지 않는다
  - 12 m 안 짝이 하나도 없는 실행은 P2 평균에서 빠진다(값 없음). 1차 본 측정 녹화로 세면 실행마다 12 m 안 짝이 A·B·D 1,466개 이상, E 313개 이상이라 지금 장면에서는 생기기 어렵다
- P1·P2는 장면 A·B·D·E(`tracking_kpi_a·b·d·e`)에서만 판정한다. 장면 C는 정면 접근 하나라 판정 열을 비운다
- `track.d1_ttc_s` = 접근 판정 TTC(GT 물체가 하나인 기록의 첫 판정, 판정 없이 최근접까지 오면 0). D1은 안전 기준이라 평균·CI가 아니라 **최악값**으로 `tracking_kpi_c10·c15`에서 판정한다. 가장 나쁜 실행이 3 s 미만이면 FAIL, 아니면 하네스 실패 실행이나 값이 없는 실행이 있거나 10회 미만이면 보류(이유를 KPI 열에), 그 외 PASS. Discord 알림에는 평균 대신 최솟값이 나간다
- 나머지(`match_rate`, `pos.rmse`, `radial.mean` 센서 방향 편향, `speed.mean`, `heading.mean`, +1·+2 s 예측·정지 가정 RMSE, NEES, `id_switches`, 판정 지연, 가짜·중복 동적, `d1_dist_m`·`d1_latency_s`)는 참고 지표다. P1·P2 표본 수는 `track.pred_1s.n`·`track.vel_in_range.n`(전체 거리는 `track.vel.n`). `match_rate`는 센서 범위 안 GT 프레임 중 짝지어진 비율이다(전에는 분자에 범위 밖 짝이 섞여 1을 넘을 수 있었다)
- 가짜 동적 트랙 때문에 늘어난 감속·정지(참고): 안전 노드 판정 규칙을 가짜를 넣고 한 번, 빼고 한 번 돌려 다른 시간을 잰다. `track.false_limited_frac`(감속 또는 정지인 시간 비율)·`false_stop_frac`(정지)·`false_stop_events`(정지 횟수)·`false_min_clearance`(가장 가까운 가짜의 차체 거리 [m])

**인식 지표** (`yolo_fps`, 원 명세 6장 "추론 속도는 CPU 기준 10 FPS 이상 유지"): `detect.infer_fps.min` = 측정 구간 중 가장 느린 5 s 구간의 추론 속도(1000 ÷ 그 구간 추론 ms, `detection_node` 통계 줄. 발행 0인 구간은 0). **최악값**으로 판정한다: 3회 이상, 모든 실행이 10 이상(= 모든 구간이 10 이상)이면 PASS, 하나라도 밑이면 FAIL (11/17 #357 등록). GPU 30 FPS는 러너에 GPU가 없어 판정하지 않는다. 참고: `infer_fps.mean`(1000 ÷ 추론 평균), `infer_ms.mean`, `empty_windows`, `fps.mean`·`fps.min`(처리 FPS = 발행 프레임 수 ÷ 실제 시간, 첫 측정의 판정 지표), `latency_ms.mean`(촬영→발행, 시뮬레이션 시계), `frames`·`windows`, `objects_per_frame`, `no_depth`, `tf_fail`, `deferred`·`tf_drop`(TF 미뤄 발행·버림). 카메라를 CPU로 렌더링해 FPS가 기계에 따라 달라지므로 RTF와 `sys.cpu_cores.sim`·`perception`을 같이 본다(이 시나리오는 CPU 80 % KPI를 판정하지 않는다).

**MPPI 측정 지표** (`restaurant_soak_mppi`, `mppi_metrics.py`): MPPI 다음 단계를 정하는 데 쓸 숫자를 실행 하나의 bag(`rosbag/`)과 `logs/stack.log`에서 로봇마다 뽑는다.

- (a) 평활기 잘림: `cmd_vel_controller`(MPPI 출력, 평활 전)와 바로 뒤 `cmd_vel_nav`(평활 후)의 선속도·각속도 차이, 잘린 비율, MPPI가 가속 한계(평활기 `max_accel` 1.0 m/s², 회전 3.2 rad/s²)를 넘게 요청한 비율
- (b) 단계별 속도: `ground_truth/odom` 속력의 최고·p95·움직일 때 평균, 명령 단계별(평활 전·후·최종) 최고 선속도. 느린 원인이 MPPI 요청인지, 평활기인지, 안전 노드(`cmd_vel`)인지 가른다
- (c) 다른 로봇 상자 어긋남: `fleet_peer_layer`와 같은 방식(`/fleet/robot_states` 2 Hz를 마지막 두 상태 속도로 최대 1 s 외삽)으로 그린 상자 중심이 실제 위치(`ground_truth/odom`)에서 얼마나 떨어졌나(p50·p95·최대). 상태 자체의 위치 오차(= 위치추정 오차)도 따로 낸다
- (d) 최소 간격·제어 주기 놓침: 로봇끼리(몸 사각형 사이, 정답 위치)·정적 장애물(정답 지도 점유 칸과 몸 사각형 사이)의 최소 간격, `stack.log`의 `Control loop missed its desired rate` 경고 횟수(로봇별)
- (f) 갇힘 K1: 로봇마다 `stop_reason`(amr_safety 탈출 노드의 정지 이유)이 갇힘 단계(`RECOVERING`·`BLOCKED`)에 있던 시간 합·최장·넘기기 횟수. 손님·구역·로봇 대기(`WAIT_*`)는 갇힘이 아니라 따로 적는다 (`stop_reasons.py`, 장면 판정과 같은 함수). `stop_reason`이 없는 옛 bag이면 이 절이 빠진다

```bash
tools/harness/docker_run.sh restaurant_soak_mppi -n 1 --label mppi

# 이미 있는 결과 폴더를 다시 분석 (컨테이너 안. bag 읽기에 rosbag2_py가 필요하다)
python3 /repo/tools/harness/mppi_metrics.py <run_dir> --map /repo/src/localization/amr_mapping/maps/restaurant_gt.yaml
```

결과는 `<run_dir>/mppi_metrics.json`·`mppi_metrics.md`다(`--out`으로 json 위치를 바꾼다). 계산 함수는 `tools/harness/tests/test_mppi_metrics.py`가 가짜 데이터로 본다.

- 명령(Twist)에는 header가 없어, bag 수신 시각을 bag 안 `/clock`으로 시뮬레이션 시각에 맞춘다. 정답 위치·상태는 `header.stamp`를 쓴다.
- 지도 좌표 = 월드 좌표로 본다(식당 `map_origin_in_world [0, 0, 0]`). 다르면 `--map-origin x,y`를 준다.
- 분석이 실패하면 `postprocess` 실패로 취급되어 실행 outcome이 `error`가 된다.

**문제 장면 재현** (`restaurant_scene`, `scene.py`·`scenes.py`·`scene_draft.py`, 12/3): 전체 측정(`restaurant_soak_mppi`, 맥 약 28분)에서 나온 사건 하나를 로봇 1~3대·손님 몇 명으로 짧게(시뮬 60~90 s) 다시 만들어, 고칠 때마다 "그 장면이 이제 풀리나"를 자동 판정한다. 확인 3층(단위 테스트 / 장면 재현 / 전체 측정 하루 1~2번)의 가운데 층이다.

```bash
tools/harness/scenes.py                                # 모든 장면 (tools/harness/scenes/*.yaml), 끝에 장면별 통과/실패 표
tools/harness/scenes.py wait1_goal_angle               # 하나만
tools/harness/scenes.py --skip-build stall4_pickup_align   # 코드를 안 바꿨으면 빌드를 건너뛴다

# 측정 결과 폴더에서 장면 초안 뽑기 (컨테이너 안, 사건 시각 = mppi_metrics.md와 같은 시뮬 초)
python3 tools/harness/scene_draft.py <run_dir> --robot amr_05 --t 133 --lead 14 --name <이름> --out tools/harness/scenes/<이름>.yaml
```

- 장면 파일 형식은 `scene.py` 머리말: 로봇 시작 자세·목표(Nav2 `NavigateToPose` 또는 관제 작업 하나), 손님(fixed·stand·path), 시간 상한, 판정(`judge`: 도착 시간, 갇힘 = 정지 이유 `RECOVERING`·`BLOCKED` 시간 합 `max_blocked_s`·넘기기 `max_handoffs` — 대기는 빼고 따로 적는다, 정지 이유 기록이 없는 옛 실행만 못 움직인 최장 구간 `max_stuck_s`, 정적·손님·로봇 최소 간격, 정적 안전 정지 시간, 진행 실패 수). `expect: fail`은 아직 못 고친 재현 장면이다 — 고쳐서 통과하면 `pass`로 바꾼다. 표의 `(!)`는 기대와 다른 장면이다.
- 관제 작업이 없는 장면은 관제·BT를 띄우지 않는다(`fleet:=false bt:=false`). 작업이 없어도 `fleet: true`면 관제·BT를 띄운다(전체 측정처럼 `fleet_peer_layer`·대치 해소, 구역 허가 없음 `zones_none`), `zones: zones_restaurant.yaml`이면 그 구역 허가로 띄우고 로봇마다 구역 허가를 기다린 시간(`zone_client/state` waiting·blocked 합)을 판정에 남긴다(`judge.max_zone_wait_s`로 상한). 스폰 간격 3 s. 판정의 안전 정지 원인·간격은 `mppi_metrics.py`를 그대로 쓴다.
- 손님을 오래 세웠다 비키게 하려면 고정 손님에 `leave: {after_s, to, speed, trigger_within_m}`: 로봇이 손님 `trigger_within_m` 안에 처음 온 뒤 `after_s`가 지나면 장면 드라이버가 Gazebo `set_pose`로 `to`(점 하나 또는 꺾은선)를 따라 옮긴다(이동 노드는 그대로 고정). 결과 `scene_result.md`에 손님 움직임 시각이 남는다.
- 눈으로 보기: `python3 tools/harness/scene_clip.py <run_dir> [--speed 4]` → 위에서 본 짧은 영상 `scene_clip.mp4`(ffmpeg 없으면 `.gif`)와 마지막 장면 `scene_clip.png`. 지도 + 로봇 몸(정답 위치)·자국 + 손님. `scene_drive.json`만 읽어 ROS가 필요 없다 (맥: `uv run --with numpy --with matplotlib --with pyyaml python …`).
- 설계 확인 장면(12/3 길 지도 설계 6절): `aisle1_headon`(1.0 m 남북 통로 마주침, 관제 켬·구역 없음), `aisle2_zone_queue`(같은 통로, 구역 허가 줄서기 북행 2 + 남행 1), `guest1_block40`(1.8 m 통로 가운데 손님 40 s). 측정 사건이 아니라 `source.run: design_1203_lane_map`.
- 빌드: `scenes.py`는 `docker_run.sh`에 `HARNESS_WS_VOLUME`(빌드 결과를 남기는 docker 볼륨, worktree마다 하나)을 주어 다음 실행은 바뀐 패키지만 빌드한다. `--skip-build`(`HARNESS_SKIP_BUILD=1`)는 빌드를 아예 건너뛴다.
- 다른 하네스 컨테이너가 돌고 있으면 멈춘다(맥에서 Gazebo는 한 번에 하나, `--force`로 무시).
- 결과: 장면마다 `results/restaurant_scene-<장면>_<시각>_00/scene_result.md`(검사별 값·기준), `scene_drive.json`(정답 위치·손님·안전 상태·목표 기록), `mppi_metrics.md`, `rosbag/`. 전체 표 `results/scenes_<시각>.md`.
- 한계: 측정 bag에는 손님 정답 위치가 없어 `scene_draft.py`는 scan에서 지도(`restaurant_loc`)에 없는 점 덩어리를 손님으로 추정한다. 그 자리에 오래 서 있던 덩어리만 fixed 손님으로 넣고 움직인 덩어리는 주석으로 남긴다(사람이 path로 옮긴다). 다른 로봇은 사건 시각의 자리에 서 있는 로봇으로 넣는다. 관제를 끈 장면은 다른 로봇을 LiDAR로만 본다(`fleet_peer_layer` 없음).

**작업·로봇 장애 지표** (`fleet_fake`): `fleet.tasks_requested`·`tasks_completed`·`task_completion_rate`(`task_outcomes.csv`), 완료한 작업의 `fleet.task_time_s.mean`(요청~완료)·`distance_m.total`·`distance_m.mean`, `fleet.throughput_per_min`(완료 작업 수 / 첫 요청~마지막 완료 분), `fleet.duplicate_tasks`(같은 작업을 둘 이상의 로봇이 움직이며 한 수, `runners` 열. 하이브리드 중복 실행), 하이브리드 실행이면 `fleet.fallbacks`(분산 전환 횟수)·`fleet.decentral_s`(분산 모드 시간 합, `fleet_modes.csv`), 로봇 장애 실행이면 `fleet.reclaimed_tasks`·`recovery_s.mean`·`recovery_s.max`·`reclaimed_completed_rate`(`recovery.csv`). 실행 끝 무렵에 요청된 작업은 실행 안에 못 끝나므로 완료율은 같은 seed(같은 작업 일정)의 장애 있음·없음끼리 비교한다. `task_outcomes.csv`에 `error_code` 열이 있으면 실패한 작업을 원인별로 센다: `fleet.tasks_failed_<묶음>` (assign 101·102, canceled 103·104, localization 203, nav 201·202, traffic 3xx, comm 4xx, task_timeout 501, charge 502, docking 9xx, 그 밖의 코드는 other. 합 = 실패 수, `summary.py` `FAILURE_CAUSES`).

**요약** (`summary_<시나리오>-<라벨>_<시각>.md`): 지표마다 실행별 값의 평균·표준편차·범위와 95% 신뢰구간. KPI가 있는 지표는 CI 상한까지 기준 안이면 PASS, 평균만 기준 안이면 MARGINAL, 아니면 FAIL이다. 완료한 실행 중 그 지표 값이 없는 실행이 있으면 PASS·MARGINAL 대신 "보류 (값 없는 실행 k회)"로 적는다 (잰 실행만 골라 통과시키지 않게. 잰 실행만으로 FAIL이면 FAIL). 추적 P1·P2는 장면마다 10회 미만이면 "보류 (n=…<10)"

`nav_kpi`는 `navkpi.*`로 요약한다: 경로 계획 성공률(≥ 98 %, 클수록 좋아 CI **하한**으로 판정), 재계획 P95(≤ 500 ms), 주행시간 예측 오차 평균(≤ 15 %), CTE 직선·곡선(≤ 5·10 cm). CTE는 `controller=pp`(path_tracker) 실행만 KPI로 판정하고 DWA로 잰 값은 `navkpi.ref_cte_*`(참고)로 남는다. 실행 1회면 CI가 없어 기준 안이어도 MARGINAL로 나온다.

주의:

- 위치 오차는 로봇이 **처음 움직인 뒤부터** 센다(`eval_node`의 `skip_initial_stationary`, 기본 켬). 초기 위치를 정답으로 주므로 그 전 구간은 오차가 0이라 정지 RMSE를 낮춘다(10/6 실측: 대기 60초가 5.5 → 2.4 cm로 낮춤).
- 같은 설정·seed에서도 AMCL 파티클 무작위성 때문에 실행마다 RMSE가 최대 2 cm 다르다(10/6). 튜닝값 비교와 KPI 판정은 단일 실행이 아니라 이 요약의 CI로 한다.

**Discord 알림**: 환경 변수 `HARNESS_DISCORD_WEBHOOK`(Discord 채널 웹후크 URL)이 있으면 `run.py`가 끝날 때 요약을 그 채널로 보낸다. 없으면 보내지 않는다.

```bash
export HARNESS_DISCORD_WEBHOOK='https://discord.com/api/webhooks/...'   # 셸 설정에만 두고 커밋하지 않는다
tools/harness/docker_run.sh fleet_fake -n 10 --label d100      # 컨테이너에도 그대로 넘어간다
python3 tools/harness/summarize.py tools/harness/results/fleet_fake-d100_* --notify   # 지난 결과 다시 보내기
```

- 조건 묶음마다 embed 하나: ✅ KPI 모두 PASS, ⚠️ MARGINAL 또는 실패한 반복 있음, ❌ KPI FAIL 또는 완료 0회, ℹ️ KPI 없음 또는 보류한 KPI 있음(나머지가 PASS여도). KPI 지표와 Fleet 주요 지표(지연·손실률·Ack)의 평균·95% CI를 싣고 `summary.md`를 첨부한다.
- 첫 줄에 git SHA, 호스트, 장애 조건, seed 범위를 적는다.
- 실행 폴더에 `plots/timeline.png`(Fleet 시나리오, `fleet_plot`)가 있으면 **작업 완료율이 가장 낮은 실행의 그림 한 장**을 그 조건의 embed 안에 붙이고, 어느 실행인지 적는다. 반복마다 다 보내면 채널이 그림으로 덮이므로 "어디를 열어 볼지"만 알린다. 나머지 그림은 각 실행 폴더에 있다. 그림을 붙인 전송이 실패하면(413 크기 초과 등) 그림 없이 한 번 더 보낸다.
- 보내기가 실패해도 실험 결과에는 영향이 없다 (경고만 출력).
- CI 실패 알림(`DISCORD_WEBHOOK_URL`, [workflows/README](../../.github/workflows/README.md))과 다른 채널을 쓰려고 이름을 따로 둔다.

## 로그 포맷

> 상태: 형식은 합의됐다([합의 기록](#합의-기록)). 실측 후 확정할 숫자 기준값만 "초안"으로 표시한다. 컬럼 이름과 순서는 명세서 1-4절 표를 그대로 따르고, 이 문서는 단위·파일 배치·부가 컬럼·원자료 보관만 정한다.

### 기본 원칙: 원자료를 남기고 지표는 나중에 계산한다

위치추정·내비게이션 벤치마크들은 계산된 지표보다 **가공하지 않은 원자료**(궤적, 토픽 기록)를 표준 형식으로 남기고, 지표는 오프라인 도구로 계산한다(TUM RGB-D 벤치마크와 evo, Arena-Rosnav). 이렇게 하면 다음이 가능하다.

- 구간 분류 기준이나 지표 정의가 바뀌어도 다시 실행하지 않고 재계산한다.
- 표준 도구(evo)로 ATE·RPE를 뽑아 논문에 쓰고, 직접 만든 계산기의 결과를 교차 검증한다.

그래서 실행마다 **원자료**와 명세서 형식의 **지표 CSV**를 함께 저장한다. 동료 평가용 KPI는 지표 CSV로 제출한다.

### 공통 규칙

- 형식: UTF-8 CSV, 첫 줄은 헤더. 지표 하나당 파일 하나.
- 시각: 초 단위 실수 (예: `123.456789`).
- 시간 기준: 기본은 **시뮬레이션 시간**이다(GT와 추정값을 같은 시계로 맞춰야 하므로). 단, **응답 시간과 연구 1의 지연은 실제 시간**으로 잰다(하연 합의, #5). Fleet 작업 시간·처리량·구역 대기·정체·회수 시간도 시뮬레이션 시간이다(11/3 하연 결정): `fleet_metrics`가 bag의 odom(수신 시각, `header.stamp`) 짝으로 지속 시간을 시뮬레이션 시간으로 바꾼다. 시각 열(`*_time`)은 그림·`fault_events.csv`와 맞추려고 실제 시간 그대로다. odom이 없는 가짜 로봇 시나리오는 /clock이 없어 실제 시간이다.
- 단위: 거리는 m, 각도는 rad, 지연은 ms. 컬럼 이름에 단위가 없으면 이 규칙을 따른다.
- 명세서 컬럼은 이름·순서를 바꾸지 않는다. 부가 컬럼은 **명세서 컬럼 뒤에만** 추가한다. 앞쪽 열만 잘라내면 명세서 형식이 되도록 하기 위해서다.
- 다중 로봇 시나리오는 부가 컬럼 `robot`(예: `amr_01`)을 붙인다.

### 원자료

| 파일 | 형식 | 내용 | 담당 |
| --- | --- | --- | --- |
| `trajectories/<robot>_gt.tum` | TUM 궤적 형식 | 시뮬레이터 Ground Truth 궤적 | 민지 (GT 토픽은 지수가 `amr_gazebo`에서 제공) |
| `trajectories/<robot>_est.tum` | TUM 궤적 형식 | EKF 추정 궤적 (`odometry/filtered`) | 민지 |
| `rosbag/` | rosbag2 (mcap) | 시나리오에서 정한 토픽 기록 (선택). 단 Fleet 시나리오는 `/fleet/*`, `/<robot>/fleet/*` 녹화가 필수 (`fleet_latency.csv`·Ack 컬럼의 원자료) | 시나리오 작성자, Fleet 토픽은 하연 |
| `trace/` | LTTng CTF | ros2_tracing 원본 (UST `ros2:*` 이벤트). `hop_latency.csv`의 원자료 | 하연 (수집 절차는 [runbook](../../docs/runbook.md) "트레이싱") |
| `fault_events.csv` | CSV `time, event` | 서버 강제종료·재시작 시각 (실제 시간, UNIX 초). 서버 장애 시나리오에서만 | 하연 (`fleet_manager.launch.py`의 `fault_events_file`) |
| `robot_states.csv` | CSV `time, robot, x, y, mode, task_id` | `/fleet/robot_states` 1건마다 1행 (map 좌표, bag 수신 시각). 그림의 원자료 | 하연 (`fleet_metrics`) |
| `plots/` | PNG | 보기용 그림. 판정에 쓰지 않는다. 위치추정·Nav KPI는 `plot_run.py`, Fleet은 `timeline.png` (위 "그림과 녹화") | 민지 (`plot_run.py`), 하연 (`fleet_plot`, [amr_fleet_manager README](../../src/fleet/amr_fleet_manager/README.md) "작업 타임라인 그림") |

- TUM 궤적 형식: 한 줄에 `timestamp x y z qx qy qz qw` (공백 구분, 초·m·쿼터니언). evo가 그대로 읽는다.
- **좌표계 정렬**: GT(Gazebo world)와 추정값(`map`)은 서로 다른 좌표계다. 두 좌표계 사이 변환을 시나리오 설정에 고정값으로 두고, 정렬 방식을 `meta.json`에 기록한다. 평가 도구가 임의로 최적 정렬(Umeyama 등)을 하면 오차가 실제보다 작게 나올 수 있으므로 KPI 산출에는 고정 변환만 쓴다.
- rosbag은 용량이 커서 기본으로 켜지 않는다. 켜는 경우에도 커밋하지 않는다(CONTRIBUTING 6절). Fleet 시나리오의 `/fleet/*` 녹화는 예외로 항상 켠다. 센서·지도 같은 큰 토픽이 아니라 용량이 작다.

### 지표 CSV

| 파일 | 명세서 컬럼 | 부가 컬럼 | 샘플 수 | 담당 |
| --- | --- | --- | --- | --- |
| `localization.csv` | `timestamp, gt_x, gt_y, est_x, est_y, error` | `segment` (`stationary`·`straight`·`rotation`), `yaw_error`, `robot` | 시나리오당 100개 시점 이상 | 민지 |
| `cte.csv` | `timestamp, planned_x, planned_y, actual_x, actual_y, cte` | `segment` (`straight`·`curve`), `robot` | 구간별 분리 | 이진 |
| `response_time.csv` | `cmd_time, response_time, latency_ms` | `robot`, `task_id`, `latency_sim_ms`, `assignment_id`, `ack_time`, `ack_rtt_ms`, `resends`, `recv_time`, `latency_recv_ms`, `moving_at_cmd`, `at_goal_at_cmd` | 50회 이상 | 하연 |
| `zone_waits.csv` | `robot, zone, request_id, request_time, grant_time, wait_s, outcome, release_time` | — | 구역 진입 요청마다 1행 (구역 기록이 있을 때만). `wait_s`는 시뮬레이션 시간(`meta.json` `fleet_clock`) | 하연 (`fleet_metrics`) |
| `stalls.csv` | `robot, task_id, phase, start_time, end_time, duration_s, with` | — | 이동 단계에서 60 s(시뮬레이션 시간) 동안 2 m 안에서만 움직인 구간마다 1행 (로봇·구간마다, odom 기록이 있을 때만). `duration_s`는 시뮬레이션 시간, `start_time`·`end_time`은 수신 시각. `with`: 같은 때 1.5 m 안에서 같이 정체한 로봇 (`fleet.stalls_paired`) | 하연 (`fleet_metrics`) |
| `cpu.csv` | `time, cores, allowed_cores, cpu_pct, host_cpu_pct` | `cores_<묶음>` (sim·nav2·localization·fleet·perception·other) | 1초마다 1행 | 하연 (`cpu_monitor.py`) |
| `fleet_latency.csv` | — (연구 1, 아래) | — | 메시지 1건 × 로봇 1대마다 1행 | 하연 정의, 하네스 기록기 (민지) |
| `hop_latency.csv` | — (연구 1, 아래) | — | 구독 수신 1건마다 1행 | 하연 (트레이스 변환) |
| `tasks.csv` | 명세서 작업 로그 필드 (아래) | — | 작업마다 1행 | 하네스 기록기 (민지) |
| `assignments.csv` | — (팀 정의, 아래) | — | 할당 호출마다 | 하연 (`amr_fleet_manager`) |
| `task_outcomes.csv` | — (팀 정의) | `task_id, request_time, first_assign_time, robots, final_state, end_time, task_time_s, distance_m, error_code, runners, request_sim, end_sim` | 작업마다 1행. `task_time_s`·`request_sim`·`end_sim`은 시뮬레이션 시간(처리량도 이 열로) | 하연 (`fleet_metrics`, bag에서 만든 Fleet 쪽 결과. 로봇 BT 작업 로그 `tasks.csv`와 별개) |
| `recovery.csv` | — (연구 1 로봇 장애) | `robot, kill_time, task_id, reassign_time, reassigned_robot, recovery_s, completed` | 로봇 강제종료 × 하던 작업마다 1행 | 하연 (`fleet_metrics`) |
| `coverage/` | `colcon test --coverage` 텍스트·HTML | 모듈별 하위 폴더 | — | 전원 |

- `localization.csv`
  - `error`는 `sqrt((gt_x-est_x)^2 + (gt_y-est_y)^2)`이다. 명세서 KPI(정지 3cm·직선 5cm·회전 8cm)는 `segment`별로 산출한다.
  - `yaw_error`는 방향 오차(rad, -π~π로 정규화)다. 명세서 KPI는 위치만 보지만 회전 구간 분석과 RPE 대조에 쓴다.
  - `segment` 분류 기준(초안, `amr_localization.eval`): 정답 궤적의 각속도가 0.05 rad/s 이상이면 `rotation`, 아니고 선속도가 0.01 m/s 이상이면 `straight`, 둘 다 아니면 `stationary`. 곡선 주행은 `rotation`으로 센다.
  - KPI 판정은 구간별 **RMSE**가 기준 이하이고 샘플이 100개 이상일 때 통과로 본다. Max는 함께 보고한다.
  - 같은 실행의 원자료로 evo ATE를 계산해 `error`의 RMSE와 일치하는지 확인한다.
- `response_time.csv` (#18 리뷰에서 도출)
  - `cmd_time`: 서버가 `/fleet/task_assignments`에 발행한 명령을 하네스 기록기가 받은 시각. 장애 주입기를 거치기 **전** 토픽을 기록하므로 주입된 지연이 응답 시간에 포함된다.
  - `response_time`: 해당 로봇의 `/<robot>/odom` 속도가 임계값(선속도 0.01 m/s 또는 각속도 0.05 rad/s, 초안)을 처음 넘은 메시지를 받은 시각.
  - `RobotState.velocity`(1~5Hz)는 쓰지 않는다. 최대 1초 오차가 생겨 200ms KPI를 잴 수 없다. `odom`은 50Hz라 오차가 20ms 이내다.
  - 두 시각 모두 **실제 시간**이다. 메시지의 `header.stamp`는 시뮬레이션 시간이라 쓰지 않고, 기록기의 수신 시각을 쓴다(rosbag2는 기본으로 실제 시간을 기록한다).
  - `latency_sim_ms`는 같은 구간을 시뮬레이션 시간으로 잰 참고값이다. `real_time_factor`와 함께 보면 시뮬레이터 속도 영향을 가를 수 있다.
  - Ack 왕복시간 (하연 제안, #33). 응답 시간과 같은 기록기가 같은 실제 시간으로 잰다.
    - `cmd_time`은 그 `assignment_id`의 **첫 발송**을 기록기가 받은 시각이다. 재전송은 `cmd_time`을 바꾸지 않는다.
    - `ack_time`: 같은 `robot`·`assignment_id`의 `TaskAssignmentAck`를 `/fleet/task_assignment_acks`에서 처음 받은 시각. `result`(수락·거부)와 상관없이 첫 Ack.
    - `ack_rtt_ms` = (`ack_time` − `cmd_time`) × 1000. 첫 발송 기준이라 재전송에 걸린 시간이 들어간다.
    - `resends`: 기록기가 같은 `assignment_id`를 받은 횟수 − 1.
    - Ack를 못 받으면 `ack_time`, `ack_rtt_ms`를 비운다. 단 실행 끝 무렵에 보낸 명령은 Ack가 오는 중에 실행이 끝날 수 있으므로, 아래 "관측 마감" 규칙으로 빼고 센다.
    - 로봇 → 서버 방향은 장애 주입을 하지 않으므로(D8, [api.md 4-4절](../../docs/api.md#4-4-쟁점-정리)) `ack_rtt_ms`에는 주입 지연이 한 번만 들어간다. 왕복 지연이 아니라 "서버 → 로봇 지연 + 되돌아오는 1홉"으로 해석한다. 역방향 주입을 추가하면 `meta.json`의 `fault.direction`으로 구분한다.
- `tasks.csv`: `/fleet/task_status`의 마지막 이벤트(COMPLETED·FAILED)를 작업 1건당 1행으로 옮긴다. 명세서가 요구하는 작업 로그 필드와 Fleet 지표(평균 작업 시간·처리량·총 이동 거리)를 여기서 계산한다.
  - 컬럼: `task_id, robot, state, start_time, end_time, duration, distance_traveled, error_code`
  - 로봇 가동률은 `/fleet/robot_states`의 `mode`가 BUSY인 시간 비율로 따로 계산한다.
- `assignments.csv`: 할당 알고리즘을 호출할 때마다 결과를 남긴다. `AssignmentResult`는 토픽으로 나가지 않으므로 `amr_fleet_manager`가 직접 기록한다(launch 인자 `assignments_csv`에 실행별 경로를 준다).
  - 컬럼: `timestamp, call_id, algorithm, cost_fn, task_id, robot_id, cost`
  - 할당 못 한 작업은 `robot_id`를 비운다. 호출별 `total_cost`는 같은 `call_id`의 `cost` 합이다.
  - 알고리즘 3종 비교(연구 1)의 할당 최적성 지표로 쓴다.

### 연구 1 지연

명세서 3-2절의 "두 레이어 P95/P99"를 두 파일로 잰다. 레이어 1은 로봇 내부 노드 간, 레이어 2는 Fleet 서버 ↔ 로봇이다.

| 파일 | 무엇을 재나 | 원자료 | 레이어 |
| --- | --- | --- | --- |
| `fleet_latency.csv` | 서버 발행 → 로봇 쪽 도착 (장애 주입 포함, 끝에서 끝) | 하네스 기록기 수신 시각 | 2 |
| `hop_latency.csv` | 토픽 한 구간씩의 DDS 전달·콜백 시간 (병목 위치) | `trace/` | 1, 2 |

- `fleet_latency.csv`: 메시지 1건 × 로봇 1대마다 1행. 장애주입기 중계 대상 4개 토픽(`task_assignments`, `heartbeat`, `zone_grants`, `task_table`)
  - 컬럼: `topic, robot, key, send_time, recv_time, latency_ms, delivered`
  - `key`: 원본과 중계본을 짝짓는 번호. `task_assignments`는 `assignment_id`, `zone_grants`는 `request_id`, `heartbeat`·`task_table`은 `epoch:seq`. 장애주입기는 이 필드를 바꾸지 않는다([amr_fault_injector](../../src/fleet/amr_fault_injector/README.md))
  - `send_time`: 기록기가 원본 `/fleet/<topic>`을 받은 시각. `recv_time`: 기록기가 중계본 `/<robot>/fleet/<topic>`을 받은 시각. 둘 다 실제 시간
  - **기록 방법**: rclpy 기록 노드를 쓰지 않고 rosbag2로 `/fleet/*`, `/<robot>/fleet/*`, `/fleet/task_assignment_acks`를 녹화한 뒤 CSV를 오프라인으로 만든다. 변환은 `ros2 run amr_fleet_manager fleet_metrics <bag> --out <실행 폴더> --delay-ms <지연>`이 한다([amr_fleet_manager README](../../src/fleet/amr_fleet_manager/README.md) "Fleet 지표 변환"). 수신 시각은 bag에 저장된 수신 시각을 쓴다. Python 노드는 부하가 걸리면 수신 시각을 수 ms 늦게 적는데, 재려는 값이 바로 그 ms 단위 지연이라 측정이 틀어진다(민지, #33). `response_time.csv`의 Ack 컬럼도 같은 bag에서 만든다
  - `latency_ms` = (`recv_time` − `send_time`) × 1000. 주입 지연 + 중계 1홉 + DDS. 주입 0ms 조건이 중계 오버헤드 기준선이다
  - `delivered`: 중계본이 오면 `1`, 안 오면 `0`(`recv_time`, `latency_ms`는 비움). 관측 시작 전·관측 마감 뒤에 보낸 메시지는 비운다(판정 안 함). 손실률은 `0`/`1`인 행만으로 센다
  - **관측 시작**: rosbag은 토픽을 찾는 대로 구독해서 녹화 초반에는 원본만 녹화되고 로봇별 중계본은 아직 구독 전일 수 있다. 주기 토픽(heartbeat, task_table)의 모든 로봇 중계본이 한 번씩 녹화된 시각 − `delay_ms`보다 먼저 보낸 메시지는 판정하지 않는다. 실행 하나에 한 시각을 쓴다(링크마다 자르면 링크마다 초반 손실이 빠져 손실률이 낮게 나온다). 10/10 GCP 첫 실행에서 손실 0% 주입에 0.8%로 나오던 것이 0%가 됐다(녹화 시작 후 1.2초, 45행 제외)
  - 같은 `key`가 여러 번 오면(재전송) 첫 도착만 쓴다
  - **관측 마감**: 실행 종료 시각에서 `delay_ms` + 여유 시간(`grace_s`, 기본 1초)을 뺀 시각 이후에 보낸 메시지는 지연·손실 계산에서 뺀다. 예를 들어 지연 0.5초 조건에서 실행이 10초에 끝나면, 9.8초에 보낸 메시지는 10.3초에 도착할 예정이라 아직 오는 중이다. 이걸 손실로 세면 지연이 클수록 손실이 많은 것처럼 나와 연구 1의 결론이 왜곡된다(민지, #33). Ack도 같은 규칙을 쓰되, 여유 시간에 서버 재전송 간격 × 최대 재전송 횟수를 더한다(`amr_fleet_manager`의 `resend.interval_s` × `resend.max_resends`, 기본 1초 × 5 = 5초). 쓴 마감 시각은 `meta.json`의 `observation_cutoff`에 남긴다
- `hop_latency.csv`: 구독 노드가 메시지를 꺼낸 1건(`ros2:rmw_take`, `taken=1`)마다 1행. `trace/`에서 오프라인으로 변환한다
  - 컬럼: `layer, node, topic, source_time, take_time, dds_ms, callback_ms`
  - `layer`: 토픽 이름이 `/fleet/*` 또는 `/<robot>/fleet/*`면 `2`, 나머지는 `1`
  - `node`, `topic`: 구독 핸들을 `rcl_node_init`·`rcl_subscription_init` 이벤트로 노드 이름·토픽에 대응시킨다
  - `source_time`: `rmw_take`의 `source_timestamp` (보낸 쪽이 DDS에 쓴 시각). `take_time`: `rmw_take` 이벤트 시각을 트레이스 시계 오프셋으로 실제 시간으로 바꾼 값
  - `dds_ms` = (`take_time` − `source_time`) × 1000. DDS 전달 + 실행기가 꺼내기까지 대기
  - `callback_ms`: 이어지는 `callback_start` ~ `callback_end`. rclpy 노드처럼 콜백 이벤트가 없으면 비운다
  - Humble의 `rmw_publish` 이벤트에는 시각 필드가 없어 발행 이벤트와 수신 이벤트를 1:1로 짝짓지 않는다. 대신 수신 쪽의 `source_timestamp`를 쓴다 (2주차 트레이스에서 필드 확인, #32)
  - 보낸 쪽과 받은 쪽이 같은 컴퓨터일 때만 맞다. 실물 네트워크 고도화처럼 컴퓨터가 나뉘면 시계 동기화(chrony 등)를 먼저 한다
- 요약 통계
  - 실행마다 그룹별로 P50·P95·P99·최대·N을 낸다. 그룹은 `fleet_latency`는 (`topic`, `robot`), `hop_latency`는 (`layer`, `topic`, `node`)
  - 반복 간에는 위 "요약 통계"와 같이 평균과 부트스트랩 95% 신뢰구간을 낸다
  - P99는 표본이 100개 미만이면 사실상 최대값이다. 실행 1회의 그룹 표본이 100개 미만이면 반복 실행을 합쳐(pool) 계산하고 그렇게 했다고 표시한다
  - 신뢰구간은 **실행 단위로** 다시 뽑는다. 부트스트랩 한 번에 실행 N개를 복원 추출하고, 뽑힌 실행의 메시지를 합쳐 분위수를 구한다. 메시지 단위로 섞어 뽑지 않는다. 같은 실행 안의 메시지는 같은 조건·같은 순간의 부하를 공유해 서로 닮아 있으므로, 메시지 1,000개를 독립 표본으로 보면 신뢰구간이 실제보다 좁게 나온다. 독립인 정보량은 실행 수에 가깝다(민지, #33)
  - 손실된 메시지(`delivered=0`)는 지연 분위수에서 빼고 손실률로 따로 보고한다

### 실행 결과 배치

```
tools/harness/results/<run_id>/
├── meta.json
├── trajectories/
│   ├── amr_01_gt.tum
│   └── amr_01_est.tum
├── localization.csv
├── cte.csv
├── response_time.csv
├── tasks.csv
├── tasks.json
├── assignments.csv
├── fleet_latency.csv
├── fault_events.csv
├── hop_latency.csv
├── trace/
└── coverage/
```

- `run_id`는 `<시나리오>_<YYYYMMDD-HHMMSS>_<반복 번호>` 형식을 쓴다.
- `tools/harness/results/`는 `.gitignore`에 등록돼 있어 커밋되지 않는다. 원자료는 공유 드라이브에 두고 경로만 기록한다(CONTRIBUTING 6절).

`meta.json`에는 결과를 나중에 추적·재현하는 데 필요한 정보를 적는다.

| 필드 | 예 | 이유 |
| --- | --- | --- |
| `git_sha` | `9ef33ea` | 어느 코드로 나온 결과인지 |
| `scenario`, `repeat`, `seed` | `loc_square_10m`, `3`, `42` | 반복·재현. Fleet 시나리오의 `seed`는 작업 생성기 seed이고, 넣은 작업 일정은 `tasks.json`(JSON Task 파일, `task_generator`의 `schedule_out`)에 남는다 |
| `fault` | `{"delay_ms": 100, "loss_pct": 0, "direction": "server_to_robot", "relay_auction": false, "kill_at_s": 60, "restart_after_s": 10, "kill_robot": "amr_03", "kill_robot_at_s": 120}` | 연구 1 조건별 비교. 서버 강제종료가 없으면 `kill_at_s`는 -1. 로봇 장애가 없으면 `kill_robot`은 `none`, `kill_robot_at_s`는 -1 (`fault_events.csv`에 `robot_kill:<로봇>`). `direction`은 지연·손실을 건 방향(`server_to_robot`, 역방향 추가 시 `both`). `relay_auction`은 분산 경매 토픽(로봇 → 로봇)에도 걸었는지 (분산·하이브리드 비교군은 `true`) |
| `scene_seed` | `1003` | 시나리오가 실제로 넘긴 seed = `seed` + params `seed_offset`(없으면 0, "seed 규칙" 5). 개발용 녹화와 본 측정을 가른다 |
| `num_robots` | `5` | 다중 로봇 조건 |
| `assignment_algorithm`, `cost_fn` | `hungarian`, `euclidean` | 할당 알고리즘 비교. 비용 함수가 다르면 `total_cost`끼리 비교할 수 없다 |
| `controller` | `pure_pursuit` · `stanley` | 경로 추종 제어기 비교 (이진 요청, #5) |
| `outcome` | `completed` · `timeout` · `collision` · `error` | 실패한 실행을 통계에서 구분 |
| `frame_alignment` | `fixed` | 좌표계 정렬 방식 |
| `host` | CPU 모델·코어 수, 메모리, GPU 유무 | CPU 80%·응답 시간 KPI는 실행 컴퓨터에 따라 달라짐 |
| `versions` | ROS 배포판, 시뮬레이터, Docker 이미지 태그 | 환경 차이 추적 |
| `use_sim_time`, `real_time_factor` | `true`, `0.87` | 시뮬레이터가 실제보다 느리게 돌았는지. 주행 구간의 `/clock` 진행 ÷ 실제 시간 (11/2부터. 그 전 실제 시간으로 기다리는 시나리오 `fleet_stack`·`task_cycle`은 늘 1.0으로 잘못 찍혔다). `/clock`이 없으면 `null` |
| `rmw_implementation` | `rmw_cyclonedds_cpp` | 연구 1 After 측정의 DDS 벤더 비교 (하연, #33) |
| `qos_profile` | `default` | 연구 1 After 측정의 QoS 튜닝 전후 구분. 값은 [api.md 6절](../../docs/api.md#6-qos-기본값) 프로파일 이름 (하연, #33) |
| `observation_cutoff` | `{"end": 612.3, "grace_s": 1.0, "cutoff": 610.8, "start": 12.4}` | 연구 1 지연·손실·Ack에서 뺀 실행 끝 구간(하연·민지, #33)과 녹화 초반 구간(`start`) |
| `fleet_clock` | `{"durations": "sim", "rtf": 0.42}` | `fleet_metrics`가 지속 시간을 잰 시계(`sim`: bag odom으로 바꿈, `wall`: odom 없음)와 bag 전체의 RTF |

### 요약 통계

- 지표마다 평균·최대·N과 반복 간 **95% 신뢰구간**을 낸다. 명세서가 응답 시간에 평균과 최대를 함께 요구한다.
- 신뢰구간은 분포 가정이 필요 없는 **부트스트랩** 방식을 기본으로 한다. 반복 수가 적은 로봇 실험에서 쓰는 방식이다.
- 반복 횟수 N은 감으로 정하지 않고, 구분하고 싶은 차이 크기에서 **검정력 분석**으로 정한다(하네스 설계 과제, 명세서 8-1절).
- `outcome`이 `completed`가 아닌 실행은 지표 통계에서 빼고 실패율로 따로 보고한다.

### 합의 기록

| 항목 | 결정 | 출처 |
| --- | --- | --- |
| 응답 시간·연구 1 지연의 시간 기준 | 실제 시간 | 하연, #5 |
| Fleet 작업·대기·정체 시간의 시간 기준 (11/3) | 시뮬레이션 시간. 작업 생성기·하네스 대기도 시뮬레이션 시간 (`fleet_stack`·`task_cycle`). Gazebo가 느리면(RTF 0.42) 실제 시간 값이 2.4배 부풀었다 | 하연 결정, 민지 |
| 실제 시간 측정 방식 | 하네스 기록기 수신 시각 (노드 `header.stamp`는 시뮬레이션 시간 유지) | 하연, #27 |
| `response_time.csv` 부가 컬럼, `meta.json` 필드 | 설계와 맞으니 우선 진행, 바뀌면 수정 | 하연, #5 |
| `cte.csv` 부가 컬럼 | `segment`, `robot` 확정. `meta.json`에 `controller` 추가 | 이진, #5 |
| 위치 오차 KPI 판정 | 구간별 **RMSE**로 판정, Max는 함께 보고 | 하연, #28 |
| `response_time.csv` Ack 컬럼 | `assignment_id`, `ack_time`, `ack_rtt_ms`, `resends`. 첫 발송 기준이라 재전송 시간 포함 | 하연·민지, #33 |
| 응답 시간 두 기준 (10/13) | `latency_ms`는 서버 발행 → 첫 움직임(원 명세 측정 표 "작업 명령 발행", 통신 지연 포함), `latency_recv_ms`는 로봇이 받은 중계본 도착 → 첫 움직임(성능 요구사항 "명령 수신 ~ 로봇 반응"). 둘 다 보고하고 판정 기준은 측정 뒤 회의에서 | 하연 |
| 응답 시간 보조 지표 (10/15, #171 리뷰) | 판정 기준은 10/19 회의에서 정하고, 그 전에 볼 값만 더한다. `fleet.response_sim_ms`(시뮬레이션 시간, RTF < 1이면 실제 시간 값이 부푼다), `fleet.response_coverage`(움직임을 찾은 명령 ÷ 명령. 못 찾은 명령은 평균에서 빠진다), `fleet.response_moving_at_cmd`(명령 순간 이미 움직이던 경우 수. 지연이 0에 가깝고 `latency_recv_ms`는 음수도 나온다. 빼지 않고 표시만). 실행을 모두 합쳐 움직임을 찾은 명령이 50건 미만이면 응답 시간 판정을 비우고 "보류 (n=…<50)"로 적는다 | 하연·민지 |
| 첫 목표에 서 있던 명령 (11/7) | 명령 순간 로봇이 첫 목표(픽업, 없으면 배달지)에서 0.25 m(Nav2 `xy_goal_tolerance`) 안이면 `at_goal_at_cmd` = 1. Nav2가 움직이지 않고 도착 처리해 첫 움직임이 싣기 대기 뒤에 와 수 초로 잡힌다(11/2 `station_resv` 7 s 2건이 평균을 약 430 → 1270 ms로 올림). 응답 시간 지표(`fleet.response_*`)에서 빼고 `fleet.response_at_goal`로 센다 | 하연 |
| 값 없는 실행 보류 (11/3) | 평균·CI로 판정하는 KPI도 최악값 KPI(D1)처럼, 완료했는데 값이 없는 실행이 있으면 PASS·MARGINAL을 보류로 바꾼다(FAIL은 유지). 예: AMCL 정지 구간은 로봇이 서 있으면 갱신이 없어 10회 중 3회 값으로 PASS가 났다. P1·P2는 미리 정한 실행 수(장면마다 10회) 미만이면 보류 | 민지 |
| 교착 판정 (10/13) | 구역 허가를 30 s(서버 `release_timeout_s`) 넘게 못 받은 요청 0건(`fleet.zone_long_waits`)과 이동 단계 정체 0건(`fleet.stalls`). 정체는 구역 밖 교착도 잡는다. 11/2부터 정체는 속도(0.01 m/s)가 아니라 "60 s 동안 위치(RobotState, map)가 2 m 안"으로 잰다: 마주친 두 로봇이 0.02 m/s로 같이 밀려가거나 제자리에서 도는 것을 속도 기준은 놓쳤다(release_build amr_02·05). 같이 막힌 로봇은 `with`·`fleet.stalls_paired`로 따로 센다. 11/2 전 결과와 정체 수를 직접 비교하지 않는다 | 하연 |
| CPU 판정 (10/13) | `sys.cpu_pct.mean` ≤ 80. 컨테이너가 쓸 수 있는 코어 기준이라 기준 기기는 `docker --cpus`로 맞춘다. 기기와 덜 상관있는 `sys.cpu_cores`(사용 코어 수)와 시뮬레이터를 뺀 `sys.cpu_cores_no_sim`을 같이 보고. 작업이 끝난 뒤 쉬는 구간도 평균에 들어가므로 `sys.cpu_pct.p95`도 본다. 작업 구간만 자를지와 기준 기기는 10/19 회의. 10/28: 역할별 코어 수 `sys.cpu_cores.server`(Fleet 서버), `.robot_max`(구간마다 가장 많이 쓴 로봇 1대), `.robot_mean`, `.tool`(장애 주입기·작업 생성기·녹화 등 실험 도구)을 추가. 시뮬레이터·실험 도구를 빼고 서버와 로봇 1대를 따로 판정하려는 것. 비율은 두 가지: `sys.cpu_pct.<묶음·역할>.mean`(실행한 컴퓨터 대비), `sys.cpu_ref_pct.{server,robot_max}`(각각 4코어 컴퓨터로 본 사용률, `summary.REF_CORES`, 팀 합의 전 가정) | 하연 |
| I12 판정 (11/1) | `fleet_i12`만. `i12.loss_err_pp`(측정 손실률과 `loss_pct`의 차이, %p) ≤ 1, `i12.latency_err_ms`(지연 중앙값과 `delay_ms`의 차이) ≤ 5, `i12.ack_rate` = 1. 명령이 0건이면 Ack 비율 0(FAIL), 손실·지연을 못 잰 실행이 있으면 보류(빼고 PASS를 주지 않는다). 지연은 재전송으로 늦게 닿은 메시지가 평균을 끌어올려 중앙값(`fleet.latency_ms.p50`)으로 본다. 기준은 10/16 손실 30% 10회(29.1~30.5%)와 지연 100 ms 10회(평균 101 ms) | 하연 |
| 판정하지 않는 지표 | `fleet_deadlock`은 교착을 일부러 만드는 시나리오라 `fleet.zone_long_waits`·`fleet.stalls`를 판정하지 않는다(값만 보고). 이 시나리오의 기준("유도된 교착이 풀린 시간" 등)은 회의에서 | 하연·민지 |
| 연구 1 지연 파일 | `fleet_latency.csv`(끝에서 끝, 손실 포함), `hop_latency.csv`(구간별, `trace/`에서 변환) | 하연·민지, #33 |
| Fleet 지연 기록 방법 | rclpy 기록 노드 대신 rosbag2로 녹화 후 오프라인 변환 (Python 수신 시각 지연 방지) | 하연·민지, #33 |
| 손실 판정 | 관측 마감(종료 − 주입 지연 − 여유) 이후 보낸 메시지는 지연·손실에서 제외 | 하연·민지, #33 |
| 지연 신뢰구간 | 실행 단위 부트스트랩 (메시지 단위로 섞지 않음) | 하연·민지, #33 |
| `meta.json` 추가 필드 | `rmw_implementation`, `qos_profile`, `observation_cutoff` | 하연·민지, #33 |
| 장애 주입 방향 (D8) | 서버 → 로봇만. 로봇 → 서버(`zone_requests`, `task_assignment_acks`)는 그대로 둔다. 양방향이 필요하면 연구 1 After 실험 때 역방향 링크를 추가하고 `fault.direction`으로 구분한다. 보완(10/7): 분산·하이브리드 비교군은 경매 토픽(로봇 → 로봇)에도 같은 지연·손실을 건다(장애 주입기 `relay_auction:=true`, `fault.relay_auction`) | 하연·민지, D8 |
| 회피 복귀 시간 기준 (I17·정면 접근, 11/4) | 원 명세 7장 "회피 후 원래 경로로 복귀하는 시간이 5초 이내"대로, 장애물이 차체 뒤로 지나간 뒤부터 잰다(`return_from: pass`). 회피 시작부터 잰 값(test-plan I17 처음 정의)도 늘 함께 보고하고, 성능 리포트·PPT에도 두 값을 같이 쓴다. 11/4 로컬 연습 시드 결과를 본 뒤, 본 측정 전에 정했다 | 연우·이진·하연, #293 |

남은 것 (실측 후 확정)

- 응답 시간 판정 임계값(0.01 m/s·0.05 rad/s): 하네스 구현 때 정지 상태 `odom` 노이즈를 보고 확정한다.
- 위치 오차 `segment` 분류 기준(0.05 rad/s·0.01 m/s, 곡선은 `rotation`): 우리 로봇 EKF 측정 때 정답 속도 분포를 보고 확정한다.

### 참고

- Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems", IROS 2012 — TUM 궤적 형식, ATE·RPE
- Kümmerle et al., "On Measuring the Accuracy of SLAM Algorithms", Autonomous Robots 2009 — 상대 변위 기반 평가
- Zhang & Scaramuzza, "A Tutorial on Quantitative Trajectory Evaluation for Visual(-Inertial) Odometry", IROS 2018 — 궤적 정렬 방식과 지표의 장단점
- M. Grupp, evo — https://github.com/MichaelGrupp/evo
- Arena-Rosnav / arena-evaluation — 토픽별 CSV 기록 후 오프라인 지표 계산, 에피소드 결과 분류
- NVIDIA ros2_benchmark — 결과와 함께 실행 환경·버전·입력 해시 기록
- Colas et al., "How Many Random Seeds? Statistical Power Analysis in Deep RL Experiments", 2018 — 반복 횟수 결정, 부트스트랩 신뢰구간
