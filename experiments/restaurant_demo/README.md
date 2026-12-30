# restaurant_demo: 식당 시연 녹화 지표

클라우드에서 녹화한 시연 rosbag으로 영상 자막·발표에 넣을 숫자를 낸다. Gazebo 없이 bag만 읽는다.

## 입력

하네스·버킷 경로 그대로: `runs/demo_<장면>-<on|off>/<실행 id>/` (#319 `demo_s11.yaml` 머리말, 실행 id는 하네스 `<시나리오>-<라벨>_<YYYYMMDD-HHMMSS>_<nn>`).

- 장면 이름: `demo_s11` → 1-1, `demo_s12` → 1-2, `demo_s2…` → 2 (장면 2의 1막·2막은 따로 녹화하고 이름은 아직 미정이라 `s2`로 시작하면 모두 2). 숫자 이름(`demo_1-2-on`)도 받는다
- 실행 id마다 한 줄씩 낸다. 표(`results.md`)에는 장면 폴더마다 가장 최근 실행만 쓰고(`--all`이면 전부), `results.json`에는 전부 남긴다
- bag: 실행 폴더의 측정용 `rosbag/`을 먼저 쓴다. mp4로 바꾸지 못해 `camera_bag/`이 남아 있어도 고르지 않는다

| 장면 | 쓰는 토픽 | 지표 |
| --- | --- | --- |
| `s12` → 1-2 (붐비는 통로 돌아가기) | `/fleet/task_table`, `/fleet/task_status`, `/fleet/robot_states` | 요청 → 매장 5(`stall_5`, v3에서 배식대 2번 자리를 대신한 픽업 자리) 도착 시간, 그 사이 멈춘 횟수 |
| `s2…` → 2 (회수 호출 + aging) | `/fleet/task_table` | 1막 회수 대기 시간(평균·최대·미할당), 2막 기아 시간 |
| `s11`·`s12` 2차 측정 | 위 세 토픽 + 실행 폴더 `meta.json` | 배식대 앞 1.5 m 도착 시간, 도킹 시작까지 멈춘 횟수, 무효 판정 (아래 "2차 측정") |

녹화할 때 이 토픽이 bag에 들어가야 한다. 시각은 메시지 안 시각(use_sim_time이면 시뮬레이션 s)이다.

## 정의

- 요청 시각: `Task.created_time`. 0이면 작업표에 처음 나온 시각
- 도착: 그 자리를 pickup으로 가진 작업은 `loading`, dropoff면 `unloading` 단계를 처음 보고한 `TaskStatus` 시각. 단계 보고가 없고 dropoff면 COMPLETED 시각
- 도착 시간은 docking → loading 단계 기준이라 자리 맞추는 시간도 들어간다 (끔/켬 같은 기준)
- 멈춘 횟수: 그 로봇 `RobotState` 자세 차분 속도가 0.05 m/s 밑으로 1 s 이상 머문 구간 수(`--stop-speed`, `--stop-min-s`). 출발 전 대기와 도착 직전 정차는 빼고 따로 낸다. 정지 비율 = 멈춘 시간 합 / (출발 ~ 도착) `RobotState.velocity`는 amr_bt가 채우지 않아 자세로 잰다(2 Hz)
- 도착하지 못한 실행: 도착 시간은 `-`, 멈춘 횟수·시간·정지 비율은 녹화 끝까지로 낸다 (끝까지 멈춰 있던 구간도 멈춤 하나)
- 회수 대기: 회수 호출(`TYPE_COLLECT`)마다 첫 할당(작업표 `assignee_id`가 처음 찬 시각) − 요청
- 기아 시간: 일반 작업이 기다리는데 일반 작업 할당이 하나도 없던 가장 긴 구간. #306 `experiments/fleet_collect_aging/collect_aging.py`의 `starvation`과 같은 식이다(그쪽은 하네스 csv, 여기는 `/fleet/task_table`). `--act2 START END`(첫 요청 기준 s)를 주면 그 구간과 겹치는 것만 본다

## 2차 측정 1-1·1-2 (11/16 재측정 계획 3장)

`analyze.py`가 1-1·1-2 실행마다 `order`(아래 지표)와 `invalid`(무효 이유)를 더 내고, `aggregate.py`가 같은 seed의 켬·끔을 짝지어 표를 만든다.

| 항목 | 정의 |
| --- | --- |
| 주문 | 목표 자리(1-1 `stall_6`, 1-2 `stall_5`, `--target 1-1=stall_6`)를 pickup 또는 dropoff로 가진 첫 작업 |
| 주 지표 | 요청 → 맡은 로봇 중심이 목표 자리(`stations_restaurant.yaml`) **1.5 m 안**에 처음 든 시각. 못 들면 "녹화 끝 이상"(하한 = 녹화 끝 − 요청) |
| 멈춘 횟수·시간 | "주문 → 도킹 시작"(`docking` 단계)까지만. 도킹을 못 했으면 주문 뒤 300 s까지. 정의는 1차와 같다(0.05 m/s 밑 1 s 이상) |
| 무효 | 기동 실패(`meta.json` `startup_failure` 또는 bag 없음), 로봇 전체 이동 0 m(0.1 m 미만), 주문이 안 들어감. 무효만 다시 돌린다 |
| 끊긴 실행 | 제한 시간에 끊겨도(`outcome: timeout`) 무효가 아니다. 1.5 m에 들었으면 그 값을 쓰고, 못 들었으면 "녹화 끝 이상" |
| 오류로 끝난 실행 | 기동 뒤 오류(`outcome: error`, 시뮬레이터 멈춤·후처리 실패 등)도 무효가 아니다. seed 표 비고에 "오류로 끝남"으로 표시한다 |
| 같은 seed가 여럿 | 먼저 끝난 유효 실행(`started_at + duration_wall_s`)을 쓴다. 나머지는 흔들림 표에만 |
| 짝 비교 | 이긴 쪽 = 도착이 빠른 쪽. 둘 다 못 들었거나 하한과 비교가 안 되면 비김 |
| 검정 | 윌콕슨 부호순위(정확 분포, 양측, 차이 0 제외, 못 든 실행은 하한값)와 부호검정(양측, 비김 제외). scipy 없이 계산한다 |
| KPI | 켬 중앙값이 끔보다 30% 이상 짧고(`--gain`), 켬에서 못 든 실행 0건 |
| 커밋 | 쓴 실행의 `git_sha`가 둘 이상이거나 `-dirty`면 표 위에 경고 |
| 장면 전제 (12/4) | 실행마다 주문을 맡은 로봇이 요청 → 도착까지 지난 구역별 거리(`route.route_m`)와 주문 시점 혼잡도(`route.congestion_at_request`, `/fleet/congestion`)를 남기고 `demo_metrics.PREMISE`(1-1 끔 1호·서쪽 통로, 켬 3호·서쪽 통로 피함, 1-2 끔 1호·서쪽 통로, 켬 우회 통로·서쪽 통로 피함)와 다르면 `route.premise_issues`에 적는다. 집계 "장면 전제 확인" 표. 측정값은 그대로 두고 표시만 한다. 지도 위 같은 전제는 `tools/harness/tests/test_scene_premise.py`가 CI에서 본다 |

seed는 `meta.json`의 `scene_seed`(없으면 `seed`)다. 하네스 로컬 폴더(`results/demo_s11-on_<시각>_<nn>[_failN]/`)를 그대로 줘도 된다.
장면 3 배터리 최저값(계획 A)은 #343이 dev에 들어온 뒤 더한다.

결과: [results/remeasure2_1130](results/remeasure2_1130/README.md) (11/30, seed 101~120 켬·끔 20쌍, 커밋 `db6e899`).
1-1 도착 중앙값 62.7 → 22.8 s(KPI 달성), 1-2 43.9 → 66.2 s(미달, 원인과 실행 번호는 그 README).
1-2 3차: [results/remeasure3_1206](results/remeasure3_1206/README.md) (12/6, 가운데 통로 장면 #413, 커밋 `8224389`, dev에 없음).
도착 중앙값 52.4 → 37.0 s(−29%, 미달), 멈춘 횟수 중앙값 3.5 → 1.0회.

## 손님만 돌려 구역 인원 보기 (`guest_occupancy.py`)

손님 장면을 고칠 때 Gazebo 스모크 전에, 손님 파일만 로봇 없이 돌려 혼잡 구역 인원·혼잡도와 1-1 켬 배정(1호·3호 비용)을 본다.
`dynamic_obstacles_node`와 같은 seed 규칙·20 Hz·peers·지도 비키기로 돌리고, 혼잡도는 `congestion_node`처럼 2 Hz·alpha 0.5로 센다.
물리·로봇은 없다. 시각 0은 손님 노드 시작이고 장면의 0초(`/demo/t0`)는 그보다 늦다.

```bash
python3 experiments/restaurant_demo/guest_occupancy.py --seeds 101-120 --window 60 220 --who aisle_1   # pyyaml만
```

## 실행

```bash
source /ros2_ws/install/setup.bash          # rosbag2_py, amr_msgs
python3 experiments/restaurant_demo/analyze.py runs/ --out experiments/restaurant_demo/results.md
python3 experiments/restaurant_demo/aggregate.py experiments/restaurant_demo/results.json --out summary.md   # 2차 짝 비교
python3 -m pytest experiments/restaurant_demo -q   # 가짜 데이터 시험 (가짜 rosbag 끝까지 3개 포함)
```

`results.md`(표)와 `results.json`(실행별 원값, 멈춘 구간·할당 순서 포함)을 쓴다. `aggregate.py`는 표준 라이브러리만 써서 컨테이너 밖에서도 돈다.
원자료(`runs/`)는 커밋하지 않는다.
