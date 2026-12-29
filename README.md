# 다중 AMR과 상황 인지형 중앙 관제 시스템

**천장 CCTV로 매장의 혼잡도를 파악하고, 서빙로봇 5대 중 누가, 무엇부터, 어느 길로 갈지 정하는 관제 시스템**

![서빙로봇 5대가 음식을 나르는 푸드코트 시뮬레이션](docs/images/foodcourt.jpg)

> 서강대학교 컴퓨터공학과 캡스톤디자인 / 팀 5verflow / 2026.09 ~ 2026.12
>
> - 서강 캡스톤디자인 경진대회 **은상**
> - KSC 2026 학부생 논문 **2편**

## 1. 프로젝트 소개

서빙로봇은 가장 필요한 피크 시간에 오히려 제 역할을 하기 어렵다. 자기 센서에 보이는 범위만 알기 때문에, 혼잡한 통로에 들어간 뒤에야 사람 앞에서 서거나 돌아간다.

이 프로젝트는 로봇을 바꾸는 대신 **매장 전체를 보는 관제의 역할**을 고도화한다. 관제가 구역별 혼잡도를 계산해 덜 혼잡한 구역에 있는 로봇에게 일을 맡기고, 혼잡한 통로는 출발 전에 돌아가게 한다. 급한 작업과 밀린 작업의 순서, 충전 순번도 관제가 결정하여 매장을 효율적으로 운영한다. ROS 2와 Gazebo로 만든 24 × 16 m 푸드코트에서 로봇 5대의 주행부터 관제, 대시보드까지 구현하고 검증했다.

### 핵심 결과

![핵심 실험 결과: 도착 시간 64% 감소, 멈춘 횟수 71% 감소, 4시간 운용 작업 319/320건 완료, 접촉과 방전 0회](docs/images/results.svg)

→ 자세한 수치 [4. 실험 결과 및 성과](#4-실험-결과-및-성과)

## 목차

- [1. 프로젝트 소개](#1-프로젝트-소개)
- [2. 시연 영상](#2-시연-영상)
- [3. 필요성과 특장점](#3-필요성과-특장점)
- [4. 실험 결과 및 성과](#4-실험-결과-및-성과)
- [5. 화면](#5-화면)
- [6. 시스템 구조와 구현](#6-시스템-구조와-구현)
- [7. 프로젝트 실행](#7-프로젝트-실행)
- [8. 팀 소개](#8-팀-소개)
- [9. 문서](#9-문서)
- [10. 외부 자료 출처](#10-외부-자료-출처)
- [11. 라이선스](#11-라이선스)

## 2. 시연 영상

### 경진대회 발표 영상 (2분 20초)

[![발표용 편집 영상](https://img.youtube.com/vi/KpCJFeljFI0/maxresdefault.jpg)](https://youtu.be/KpCJFeljFI0)

> - 혼잡도를 고려한 작업 배정: 혼잡한 구역에 있는 가까운 로봇 대신, 먼저 도착할 로봇이 작업을 받는다
> - 혼잡도를 고려한 경로 선택: 혼잡한 통로에 들어가 멈추는 대신 돌아간다

### 로봇 5대 연속 운용 영상 (20분)

[![로봇 5대 20분 운용 영상](https://img.youtube.com/vi/29Dk3tSEd7Q/maxresdefault.jpg)](https://youtu.be/29Dk3tSEd7Q)

> - 로봇 5대가 푸드코트에서 주문을 받아 음식을 배달하고, 틈틈이 충전하며 연속으로 운용된다

## 3. 필요성과 특장점

### 3-1. 왜 필요한가

- **써 본 사람은 많지만 만족은 절반이다.** 외식 매장 이용자 1,000명 조사에서 로봇 매장 이용 경험은 80.4%였지만 만족도는 50.6%에 그쳤다. [[1]](https://www.wikitree.co.kr/articles/1171423)
- **로봇 한 대의 성능만으로는 풀기 어렵다.** 로봇은 모퉁이 너머의 상황을 볼 수 없지만 천장 CCTV는 볼 수 있다. KAIST 연구진의 혼잡 상황 시뮬레이션에서 주행 성공률은 로봇 센서만 쓴 방식이 68~73%, CCTV로 혼잡을 피하도록 학습한 방식이 79%였다. [[2]](https://doi.org/10.1109/LRA.2024.3396057)
- **로봇은 이미 널리 보급됐다.** 국내 서빙로봇은 1만 대 이상으로 추산된다. 이미 있는 로봇을 더 잘 쓰게 하는 관제가 필요하다. [[3]](https://view.asiae.co.kr/article/2024012323291077019)

### 3-2. 차별점

| 상황           | 기존 서빙로봇                       | 본 프로젝트                                           |
| -------------- | ----------------------------------- | ----------------------------------------------------- |
| 혼잡 파악      | 로봇 센서에 보이는 범위만           | 관제가 매장 전체의 구역별 혼잡도 계산                 |
| 로봇 배정      | 직원이 지정하거나 가까운 로봇       | 거리와 가는 길의 혼잡도를 함께 고려                   |
| 경로           | 최단 경로로 가다가 사람 앞에서 멈춤 | 붐비는 통로를 출발 전에 우회                          |
| 작업이 몰릴 때 | 급한 작업만 먼저                    | 급한 작업을 먼저 하되, 오래 기다린 주문의 순위를 올림 |
| 충전           | 배터리가 낮아지면 각자 충전         | 한가할 때 미리 충전하고 홀에 필요한 대수를 남김       |

기존 서빙로봇은 푸두·키논·베어·LG의 공개 자료를 기준으로 비교했다.

- **관제만 더하는 구조**: 로봇과 관제는 ROS 2 메시지로만 통신하고, 매장 배치와 운영 기준은 설정 파일로 분리했다
- **주행 알고리즘 직접 구현**: A\* 전역 경로 계획과 DWA 지역 주행을 직접 구현해 물류센터 환경에서 사용했다

## 4. 실험 결과 및 성과

모두 물리 시뮬레이션을 통해 측정하였고, 관제 시스템 성능 실험은 같은 seed로 같은 상황을 재현하고 기능 하나만 켜고 꺼서 비교했다.

### 4-1. 관제 기능 효과

| 실험                    | 지표                      | 끔     | 켬         | 변화                 |
| ----------------------- | ------------------------- | ------ | ---------- | -------------------- |
| 혼잡도 반영 배정 (20쌍) | 배식대 도착 시간 (중앙값) | 62.7초 | **22.8초** | **−64%**             |
| 혼잡 구간 우회 (20쌍)   | 배식대 도착 시간 (중앙값) | 52.4초 | **37초**   | **−29%** (목표 −30%) |
|                         | 멈춘 횟수                 | –      | –          | **−71%**             |

혼잡도는 시뮬레이터의 손님 위치로 계산했다.

### 4-2. 우선순위와 aging

조건마다 seed 30개로 잰 평균 대기 시간의 중앙값이다.

| 조건                  | 회수 대기 | 배달 대기 | 공평도 (Jain) |
| --------------------- | --------- | --------- | ------------- |
| 둘 다 끔              | 65초      | 51초      | 0.63          |
| 우선순위만            | 36초      | 100초     | 0.51          |
| 우선순위 + aging 60초 | 47초      | 88초      | 0.56          |
| 우선순위 + aging 30초 | 53초      | 73초      | 0.61          |

### 4-3. 5대 4시간 연속 운용

| 지표                       | 결과                      |
| -------------------------- | ------------------------- |
| 작업 완료                  | **319/320건 (99.7%)**     |
| 로봇끼리, 로봇과 손님 접촉 | **0회**                   |
| 배터리 방전                | **0회** (최저 39.7%)      |
| 주문 처리 시간             | 중앙값 43.1초, p90 67.8초 |
| 총 주행 거리               | 7,011 m                   |

### 4-4. 기본 성능과 품질

위치 오차와 경로 계획 성공률은 물류센터 환경에서 측정했다.

| 지표                           | 목표              | 달성                   |
| ------------------------------ | ----------------- | ---------------------- |
| 위치 오차 (정지 / 직진 / 회전) | 3 / 5 / 8 cm 이내 | **2.4 / 1.8 / 2.3 cm** |
| 경로 계획 성공률               | 98% 이상          | **100%** (50쌍)        |
| 평균 응답 시간                 | 200 ms 이내       | **182 ms**             |
| 로봇 1대 CPU (4코어 기준)      | 80% 이하          | **41~43%**             |
| 사람 인식 속도 (CPU)           | 10 FPS 이상       | **18.5 FPS**           |
| 자동화 통합 테스트             | 10개 이상         | **24개**               |
| 테스트 커버리지 (로직 모듈)    | 70% 이상          | **96.3%**              |

### 4-5. 논문과 경진대회

- **연구 1. 통신 불안정 환경에서 AMR 중앙 관제의 재시도 및 작업 회수 정책 분석** (KSC 2026): 지연·손실·단절 등 44개 조건을 10회씩 실험했다. 메시지 손실 70%에서도 완료 시간 증가는 6.4%에 그쳤고, 작업 회수 기준은 예상 단절 시간보다 길어야 중복 실행이 생기지 않았다. → [experiments/research1](experiments/research1/central/README.md)
- **연구 2. 적재 질량 관측 기반 물류 AMR 강화학습 로컬 플래너: 질량 의존 사전 감속 행동 분석** (KSC 2026): 질량을 관측한 정책은 무거울수록 미리 감속하는 행동을 학습했다. 25 kg에서 돌발 장애물 충돌률은 DWA 13.7%, 제안 정책 4.7%였다. 다만 질량을 모르는 강화학습 정책도 5.4%로, 둘 사이에 유의한 차이는 없었다. → [experiments/research2](experiments/research2/README.md)

**경진대회 포스터** (서강 캡스톤디자인 경진대회 은상)

[![경진대회 포스터](docs/images/poster_competition.jpg)](docs/competition_poster.pdf)

## 5. 화면

| 화면              | 설명                                                                                            | 스크린샷                                             |
| ----------------- | ----------------------------------------------------------------------------------------------- | ---------------------------------------------------- |
| **관제 대시보드** | 로봇 위치와 상태, 배정 근거, 작업 순서, 서빙·회수 호출. 혼잡 구간을 덜 지나는 3호를 배정한 화면 | ![관제 대시보드](docs/images/dashboard.png)          |
| **작업 우선순위** | 오래 기다린 서빙을 새로 들어온 회수보다 앞으로 올린다                                           | ![작업 우선순위](docs/images/dashboard_priority.png) |
| **충전 스케줄링** | 2대를 충전하러 보내고 홀에 3대를 남긴다                                                         | ![충전 스케줄링](docs/images/dashboard_charging.png) |
| **안전 정지**     | 로봇이 멈춘 이유와 직원이 할 일을 알려 준다                                                     | ![안전 정지](docs/images/dashboard_safety_stop.png)  |
| **혼잡도 인식**   | 천장 CCTV 5대로 사람을 인식해 구역별 혼잡도 계산                                                | ![혼잡도 인식](docs/images/congestion_cctv.jpg)      |
| **로봇 인지**     | 카메라 사람 인식과 LiDAR 추적으로 감속·정지                                                     | ![로봇 인지](docs/images/perception.jpg)             |
| **서빙로봇**      | 대기·충전 구역에 있는 로봇 5대                                                                  | ![서빙로봇](docs/images/robots.jpg)                  |

## 6. 시스템 구조와 구현

```mermaid
flowchart LR
  UI["매장 화면<br/>관제 대시보드 · 테이블 키오스크"]
  subgraph FLEET["중앙 관제"]
    CONG["혼잡도<br/>구역별 인원 ÷ 정원"]
    FM["Fleet 서버<br/>배정 · 우선순위 · 충전 · 교통"]
  end
  subgraph ROBOT["서빙로봇 × 5"]
    BT["작업 수행<br/>BehaviorTree"]
    NAV["주행<br/>AMCL · EKF · Nav2"]
    SAFE["인지 · 안전<br/>YOLOv8 · 추적 · 정지"]
  end
  WORLD["푸드코트<br/>Gazebo · 손님 · CCTV 5대"]

  UI -->|주문 · 회수 호출| FM
  FM -->|상태 · 배정 근거| UI
  WORLD -->|사람 위치| CONG
  CONG -->|배정 비용| FM
  CONG -->|혼잡 구역 비용| NAV
  FM <-->|작업 지시 · 상태 보고| BT
  BT --> NAV --> SAFE -->|최종 속도| WORLD
  WORLD -->|LiDAR · 카메라 · IMU| ROBOT
```

**관제는 지시하고, 로봇은 스스로 움직인다.** 관제는 어느 로봇이 무엇을 할지 정하고, 길을 찾고 사람을 피하는 일은 로봇이 맡는다. 그래서 통신이 잠시 끊겨도 로봇은 하던 주행을 이어 간다.

### 6-1. 기술 스택

| 구분              | 기술                                                            |
| ----------------- | --------------------------------------------------------------- |
| 로봇 · 시뮬레이션 | ROS 2 Humble, Gazebo Fortress, Ubuntu 22.04                     |
| 위치 추정 · 지도  | AMCL, robot_localization(EKF), slam_toolbox                     |
| 주행              | Nav2, NavFn + MPPI (푸드코트), 직접 구현한 A\* + DWA (물류센터) |
| 인지              | YOLOv8, OpenCV(ArUco), LiDAR 추적(칼만 필터)                    |
| 작업 수행         | BehaviorTree.CPP                                                |
| 관제              | Python 3.10, rosbridge, HTML/JavaScript                         |
| 강화학습 (연구 2) | PyTorch, Stable-Baselines3(PPO), Gymnasium                      |
| 인프라            | Docker Compose, GitHub Actions, Google Cloud                    |

### 6-2. 관제 시스템의 역할

로봇 한 대의 센서로는 알 수 없고, 매장 전체를 봐야 판단할 수 있는 문제들이다.

#### 6-2-1. 어디가 혼잡한가: 혼잡도 기반 배정과 우회

**[`src/fleet/amr_fleet_core`](src/fleet/amr_fleet_core/README.md), [`src/perception/amr_cctv_perception`](src/perception/amr_cctv_perception/README.md)**

- **혼잡도**: 구역마다 `min(1, 인원 ÷ 정원)`으로 계산한다
- **배정**: 가까운 로봇이 아니라 비용이 가장 낮은 로봇에 맡긴다. `비용 = 직선거리 + 3.0 × Σ(구역 혼잡도 × 구역 안을 지나는 길이)`
- **우회**: 혼잡 구역을 로봇 지도에 비싼 길로 표시해 출발 전부터 돌아가게 한다. 막힌 길로 두지는 않으므로, 돌아갈 길이 없으면 그대로 지나간다

#### 6-2-2. 어떤 작업이 먼저인가: 우선순위와 aging

- 빈 그릇 회수(200)를 배달(100)보다 먼저 처리한다
- 기다린 시간만큼 우선순위를 올려(aging), 급한 요청 때문에 배달이 계속 밀리지 않게 한다

#### 6-2-3. 어떤 로봇이 남아 있는가: 충전 스케줄링

- 충전 시점을 로봇이 아니라 관제가 정한다. 홀에 필요한 대수를 남기고 나머지를 충전하러 보낸다
- 한가할 때 미리 충전하고, 주문이 밀리면 충전 중인 로봇을 다시 부른다

### 6-3. 로봇이 못 움직일 때

![로봇이 멈췄을 때 로봇과 관제의 처리 흐름](docs/images/stuck_handling.png)

- 손님이 막으면 비켜 달라고 안내하며 기다리고, 그 밖에는 천천히 물러나 스스로 빠져나온다
- 그래도 풀리지 않으면 관제가 로봇끼리 양보시키거나, 작업을 다른 로봇에 넘기거나, 직원을 부른다
- 로봇이 작업 지시에 응답하지 않으면 1초마다 다시 보내고, 재전송 5번 뒤에도 응답이 없으면 다시 배정한다

### 6-4. 레포 구조

```
src/            ROS 2 패키지 (interfaces, simulation, localization, navigation,
                perception, task, fleet, observability, bringup)
dashboard/      관제 대시보드, 테이블 키오스크
experiments/    연구 1·2와 성능 실험
tools/          회귀 테스트 하네스, 시연 도구, 클라우드 실험
docker/         Dockerfile
docs/           설계, 알고리즘, API, 리포트
```

## 7. 프로젝트 실행

준비물: Docker (macOS·Windows는 Docker Desktop)

```bash
git clone https://github.com/5verflow-sogang/amr-fleet-system.git
cd amr-fleet-system
docker compose build
```

### 7-1. 관제 시스템만 실행 (Gazebo 없이)

모의 로봇 5대로 관제 서버와 대시보드를 확인한다.

```bash
docker compose up -d fleet
FAKE_ROBOTS_CONFIG=fake_robots_restaurant.yaml docker compose --profile fake up -d fake-robots
docker compose --profile dashboard up -d

# 종료
docker compose --profile fake --profile dashboard down
```

| 포트     | 서비스               | 비고                                        |
| -------- | -------------------- | ------------------------------------------- |
| **8080** | 관제 대시보드        | http://localhost:8080                       |
| **9090** | rosbridge            | 대시보드가 쓰는 WebSocket                   |
| **6080** | 브라우저 GUI (RViz2) | `docker compose --profile gui up -d`로 켠다 |

### 7-2. 푸드코트 시뮬레이션 실행 (로봇 5대)

Gazebo와 로봇 5대의 주행 스택까지 띄운다. 로봇마다 주행 스택이 따로 돌아 CPU 소모량이 크며, 실험은 16코어 VM에서 진행하였다. 화면 없이 실행되므로 로봇의 움직임은 위의 브라우저 GUI(RViz2)로 본다.

```bash
docker compose run --rm dev

# 컨테이너 안에서
colcon build && source install/setup.bash
ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving \
  nav2:=true nav2_composition:=true tracking:=true safety:=true \
  robots_file:=$(ros2 pkg prefix amr_bringup)/share/amr_bringup/config/robots_restaurant_s11.yaml \
  map:=$(ros2 pkg prefix amr_mapping)/share/amr_mapping/maps/restaurant_gt.yaml map_origin_in_world:='[0.0, 0.0, 0.0]' \
  dynamic_obstacles:=true dynamic_obstacles_file:=dynamic_obstacles_restaurant_routine_peak.yaml \
  guest_keep_away_m:=1.2 guest_avoid_peers:=true \
  congestion:=restaurant cost_fn:=congestion congestion_filter:=keepout enable_camera:=amr_01
```

→ 실행 인자는 [amr_bringup README](src/bringup/amr_bringup/README.md), 문제 해결은 [docs/runbook.md](docs/runbook.md) 참고

## 8. 팀 소개

팀명: 5verflow (서강대학교 컴퓨터공학과)

| **팀원**          | **학번** | **GitHub**                               | **담당 역할**                                                                                                                                             |
| ----------------- | -------- | ---------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **정이진 (팀장)** | 20231605 | [@wjddlwls](https://github.com/wjddlwls) | 일정·방향 조율, 문서 관리 / 경로 계획(A\*)과 DWA 주행, 경로 추종·속도 제어 / 구역 진입과 혼잡도 우회 / 작업 스케줄링과 aging / 좁은 통로 주행과 갇힘 탈출 |
| **심하연 (PM)**   | 20221573 | [@noeyish](https://github.com/noeyish)   | Fleet Management / 개발 인프라 구축, 실험·측정 자동화 / `amr_msgs` 패키지 관리 / 교통 관리와 교착 해소 / KSC 논문 1저자 (연구 1)                          |
| **김민지**        | 20221535 | [@alswl722](https://github.com/alswl722) | 위치 추정(AMCL·EKF)과 로봇 납치 복구 / 혼잡도 관제 / 회귀 테스트 하네스, 통합 테스트 / 시험 설계와 통계 분석                                              |
| **권지수**        | 20221523 | [@xltuu](https://github.com/xltuu)       | 시뮬레이션 환경, 로봇 모델·센서 구성 / SLAM 지도 제작 / 작업 수행(BT)과 정밀 도킹 / 가상 배터리, 장시간 운용 안정화                                       |
| **김연우**        | 20231533 | [@ye0n-w0](https://github.com/ye0n-w0)   | 경로 계획과 지역 주행(MPPI) / 동적 장애물 회피, 안전 노드 / 충전 스케줄링 / KSC 논문 1저자 (연구 2)                                                       |

## 9. 문서

| 문서                                                                     | 내용                                     |
| ------------------------------------------------------------------------ | ---------------------------------------- |
| [docs/project-spec.md](docs/project-spec.md)                             | 프로젝트 명세와 연구 계획                |
| [docs/architecture.md](docs/architecture.md)                             | 아키텍처, 패키지 구성, 시퀀스 다이어그램 |
| [docs/api.md](docs/api.md)                                               | 토픽, 서비스, 액션, TF 트리              |
| [docs/algorithms/](docs/algorithms)                                      | 위치 추정, 주행, 인지 알고리즘           |
| [docs/reports/performance_report.md](docs/reports/performance_report.md) | 성능 리포트 (12/4까지의 중간 측정)       |
| [docs/runbook.md](docs/runbook.md)                                       | 빌드, 실행, 문제 해결                    |
| [tools/harness/README.md](tools/harness/README.md)                       | 회귀 테스트 하네스                       |
| [.github/CONTRIBUTING.md](.github/CONTRIBUTING.md)                       | 브랜치, 커밋, PR 규칙                    |

## 10. 외부 자료 출처

### 인용 자료

1. 엠브레인 트렌드모니터, 외식 로봇 관련 조사 (2026.9.28~30, 1,000명), [위키트리 보도](https://www.wikitree.co.kr/articles/1171423)
2. M. Kim et al., [CCTV-Informed Human-Aware Robot Navigation in Crowded Indoor Environments](https://doi.org/10.1109/LRA.2024.3396057), IEEE RA-L, 2024
3. 아시아경제, [서빙로봇 1만대 시대 개막](https://view.asiae.co.kr/article/2024012323291077019), 2024.1.23

### 3D 모델

| 자료                                                                                               | 출처                                                                                                                                                                                                               | 라이선스  |
| -------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | --------- |
| Buffet                                                                                             | [nicolas saude (Sketchfab)](https://sketchfab.com/3d-models/55a5f4ddffc04e609e44bd8bb4bdd450)                                                                                                                      | CC BY 4.0 |
| Buffets (food warmer), Foods, and Plates                                                           | [sakigakefuruzawa (Sketchfab)](https://sketchfab.com/3d-models/aa3a0d1b9baf4006a7ecf9e9f905ee9d)                                                                                                                   | CC BY 4.0 |
| IKEA KUNGSFORS kitchen trolley                                                                     | [W1NT3R (Sketchfab)](https://sketchfab.com/3d-models/5272c4bafd3044bcad2cea031a57a141)                                                                                                                             | CC BY 4.0 |
| Dish Rack with Dishes                                                                              | [HippoStance (Sketchfab)](https://sketchfab.com/3d-models/ce69014964624fbb808a028e5c55d88b)                                                                                                                        | CC BY 4.0 |
| Acorn low poly armchair                                                                            | [L_Krajewski (Sketchfab)](https://sketchfab.com/3d-models/acorn-low-poly-armchair-078c4e8f591d4b8c95214bd282fd279a), Gazebo Fuel [Dining Chair](https://app.gazebosim.org/OpenRobotics/fuel/models/Dining%20Chair) | CC BY 4.0 |
| 손님: FemaleVisitor, FemaleVisitorWalk, VisitorKidWalk, PatientWalkingCane                         | Wan Yi Seow, Open Robotics (Gazebo Fuel)                                                                                                                                                                           | CC BY 4.0 |
| 손님: Male visitor                                                                                 | [Open Robotics (Gazebo Fuel)](https://app.gazebosim.org/OpenRobotics/fuel/models/Male%20visitor)                                                                                                                   | CC0 1.0   |
| 조리대, 자판기, 쓰레기통: KitchenCountertop, VendingMachine, TrashBin                              | Open Robotics (Gazebo Fuel)                                                                                                                                                                                        | CC BY 4.0 |
| 테이블, 의자, 키오스크: FoodCourtTable1, FoodCourtBenchLong, WoodenChair, Cafe table, DigitalKiosk | Open Robotics (Gazebo Fuel)                                                                                                                                                                                        | CC0 1.0   |

손님 모델별 출처는 [ATTRIBUTION.md](src/simulation/amr_gazebo/models/guest_actor/source/ATTRIBUTION.md), 식당 모델 목록은 [docs/restaurant_assets.md](docs/restaurant_assets.md)

일부 모델은 크기·색·텍스처와 파일 형식을 바꿔 사용했다.

### 소프트웨어와 모델

| 자료                                                                       | 사용한 곳                                                                                                            | 라이선스   |
| -------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------- | ---------- |
| [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics)           | 사람 인식 (라이브러리, yolov8n 가중치)                                                                               | AGPL-3.0   |
| [yolov8n-fine-tuning](https://github.com/ye0n-w0/yolov8n-fine-tuning)      | 사람·화물·표지판 인식 (직접 파인튜닝한 가중치)                                                                       | AGPL-3.0   |
| [Nav2 MPPI ObstaclesCritic](https://github.com/ros-navigation/navigation2) | [`footprint_obstacles_critic.cpp`](src/navigation/amr_nav2_plugins/src/footprint_obstacles_critic.cpp)로 고쳐서 사용 | Apache-2.0 |

## 11. 라이선스

직접 작성한 코드는 [GNU AGPL-3.0](LICENSE)을 따른다. Nav2에서 가져와 고친 코드는 [Apache-2.0](LICENSES/Apache-2.0.txt), 3D 모델은 [10절](#10-외부-자료-출처)에 적은 각 원본의 라이선스를 따른다.
