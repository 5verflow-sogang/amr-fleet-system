# amr_cctv_perception

- 담당: 연우
- 빌드 타입: ament_python
- 책임: 고정 카메라(CCTV) 영상에서 사람을 찾아 map 바닥 좌표로 바꾼다 (식당 혼잡도 입력, 푸드코트 기능 개선 명세 B)

정답 위치(Gazebo)를 쓰지 않고 실제 `sensor_msgs/Image`로 검출한다. 얼굴·신원은 다루지 않고 영상도 저장하지 않는다.
혼잡도 계산과 `/fleet/congestion`·마스크는 그대로 `amr_fleet_manager` 혼잡도 노드가 한다 (`source:=cctv`).

## 제공 인터페이스

| 종류 | 이름 | 타입 | 설명 |
| --- | --- | --- | --- |
| Subscribe | `/demo_cam/<카메라>/image` | `sensor_msgs/msg/Image` | rgb8·bgr8(·rgba8·bgra8). sensor QoS, 카메라마다 최신 프레임 하나만 들고 있다 (`image_topic_pattern`) |
| Publish | `/fleet/cctv_people` | `amr_msgs/msg/CctvPeople` | 카메라마다 한 묶음, 한 주기 묶음은 이어서 같이 낸다. `header.stamp` = 원본 프레임 시각, `frame_id` map. `valid=true, people=[]`는 정상 0명, `valid=false`는 영상·추론·보정 문제(0명이 아니다) |
| Publish | `/fleet/cctv_status` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz. 카메라별 `frame_age_s`, `inference_latency_s`, `people_count`, `detections`, `valid`, `tracker_resets` |

- 프레임이 `stale_timeout_s` 넘게 안 오거나 오래된 프레임이면 `valid=false`를 1 Hz로 보낸다 (heartbeat). 끊긴 카메라는 추적도 비운다 (돌아오면 `confirm_hits`부터).
- 모델 파일이 없으면 내려받지 않는다. 모든 카메라가 `valid=false`(`model_missing`)이고 진단이 ERROR다. 모델은 `docker/Dockerfile`이 `/opt/models`에 받는다.
- 시계가 거꾸로 가면(시뮬레이션 리셋) 카메라별 추적·캐시를 비운다. 같은 프레임은 다시 처리하지 않는다.

## 처리

`cctv_node` (`pipeline.py`):

0. 한 주기(`inference_rate_hz` 타이머 한 번): 모든 카메라의 최신 프레임을 **먼저 한꺼번에** 꺼내 차례로 처리하고, 다 끝난 뒤 묶음을 이어서 발행한다 (`run_cycle`). 그래서 한 주기 묶음의 영상 시각 차이는 카메라 영상 한 장 간격(5 Hz, 0.2 s) 안이고, 혼잡도 노드는 같은 주기 묶음끼리 합친다. 예전처럼 카메라마다 꺼내자마자 추론·발행하면 k번째 카메라 시각이 k × 추론 시간만큼 벌어져, 가장 많이 겹치는 sw–nw·se–ne(약 91·88 m²)의 같은 사람을 합치지 못하고 두 번 셌다 (#378 리뷰. 11/29 맥 bag에서도 혼잡도 틱의 16~20 %, RTF 1이나 느린 CPU면 거의 늘. GPU처럼 빠르면 다 합쳐져 기계마다 숫자가 달랐다).
1. 프레임 검사 (형식, 보정 해상도와 같은지, 같은 시각 아님) → BGR로 바꾼다.
2. 검출: `amr_detection`의 `YoloDetector`를 그대로 쓴다 (COCO `yolov8n.pt`, `person`만, `model.image_size` 1280).
3. 대표점 → map 바닥: 기울어진 카메라는 상자 아래 가운데(발)를 높이 0 평면에, 수직 탑뷰는 상자 중심을 `plane_height_m`(0.8 m) 평면에 투영한다 (`projection.py`).
4. 화면 밖·평면과 안 만나는 점(지평선 위 포함)·지도 밖(`map_bounds`) 점·카메라 바로 아래에서 `max_range_m`보다 먼 점은 버린다.
5. 추적: `amr_perception_core` `MultiTargetTracker`(map 좌표 칼만)를 카메라마다 하나씩 둔다. `confirm_hits`번 이어 본 사람만 낸다. 이번 프레임에 안 보인 확정 트랙은 `tracker.hold_frames`프레임까지 **마지막 실제 관측 위치**로 내고 `age_s`(마지막 실제 관측 뒤 시간 [s])를 붙인다. 추적기 예측 위치는 쓰지 않는다. `tracker.coast_frames`프레임 넘게 이어서 놓치면 트랙을 지운다.
   - 유지·삭제를 초가 아니라 **이 카메라 프레임 수**로 센다. 한 카메라 처리 간격(한 바퀴)이 카메라 수·추론 속도·RTF마다 달라서다 (11/29 맥 bag: 시뮬레이션 시간 중앙값 1.0 s, p90 1.6~2.2 s, 가장 길 때 3.4 s, 실제 시간 4~8 s). 초(유지 1 s·삭제 3 s)로 잡았을 때는 맞음·맞음·놓침·맞음이 주기 2.5 s면 `[0, 1, 0, 1]`, 3.2 s면 `[0, 1, 0, 0]`이었다 (#378 리뷰). 지금은 주기와 상관없이 `[0, 1, 1, 1]`이다 (`hold_frames` 1, `coast_frames` 3. bag 주기 1 s에서 예전 값과 같다).
   - 처리 못 한 프레임(invalid)은 놓친 프레임으로 세지 않는다.

### 카메라 보정 (`calibration.py`)

`amr_gazebo` 카메라 설정 형식(`defaults` + `cameras`)을 그대로 읽는다. 기본은 Gazebo가 스폰하는 바로 그 파일(`amr_gazebo config/cctv_cameras_restaurant.yaml`)이라 보정과 스폰이 어긋나지 않는다.

- **자세·화각** (`pose`, `fov_deg`): Gazebo 카메라는 링크 +x를 보고, 영상 위가 +z, 오른쪽이 −y다. R = Rz(yaw)·Ry(pitch)·Rx(roll)·L(optical → 링크), fx = fy = (W/2)/tan(hfov/2), (cx, cy) = (W/2, H/2). 픽셀은 모서리 기준(ultralytics xyxy와 같다). 픽셀 ray를 map으로 돌려 바닥 평면과 만나는 점을 쓴다. 평면과 나란하거나 평면이 카메라 뒤면 버린다.
- **바닥 대응점 Homography** (`homography: {pixels, ground}`): 실제 CCTV용. 비공선 4점 이상으로 맞추고, `check:` 점으로 오차를 시작 로그에 남긴다. 렌즈 왜곡은 먼저 펴야 하고, 해상도·잘라내기를 바꾸면 다시 맞춘다.
  - 지평선 위 픽셀은 식으로는 카메라 **뒤** 바닥으로 넘어간다 (w 부호가 바뀜, `cctv_s` 화면 위 모서리가 y −29). 대응점에서 w > 0이 되게 부호를 맞추고 w ≤ 0 픽셀은 버린다. 대응점이 지평선 양쪽이면 맞추지 않는다.
  - H만으로는 카메라 위치를 모른다. 유효 거리(`max_range_m`)·시야 파일을 쓰려면 `camera_xy: [x, y]`(카메라 바로 아래 바닥 점, map)를 준다. 없는데 거리 제한이 걸려 있으면 노드가 시작하지 않는다 (조용히 빼지 않는다). 그 카메라만 제한을 끄려면 `max_range_m: 0`.
- 검증: `test/test_projection.py`가 탑뷰 화면 가운데·네 모서리, 축 방향, 배율, 비스듬한 카메라 왕복, 평면과 안 만나는 ray, homography 4점 미만·공선·지평선 위 픽셀·시야(자세·화각 보정과 같은지)를 본다. 탑뷰 식은 녹화 도구(`tools/demo/overlay.py`)에서 실제 녹화로 확인된 식과 같다.

### 혼잡도 시야 파일 만들기

혼잡도 노드는 카메라 시야 다각형을 보고 그 구역을 셀 수 있는지 정한다. 보정 파일에서 만든다 (화면 시야 ∩ 유효 거리):

```bash
ros2 run amr_cctv_perception cctv_coverage \
    $(ros2 pkg prefix amr_gazebo)/share/amr_gazebo/config/cctv_cameras_restaurant.yaml \
    --cameras cctv_sw,cctv_s,cctv_se,cctv_nw,cctv_ne --range 12 --out cctv_coverage_restaurant.yaml
```

가림(기둥·칸막이)은 넣지 않는다. 실제 CCTV는 가려지는 곳을 손으로 뺀다.

## 실행

```bash
ros2 launch amr_cctv_perception cctv.launch.py                 # 식당 천장 CCTV 다섯 대 (카메라 스폰은 따로)
ros2 launch amr_bringup system.launch.py world:=restaurant.sdf body:=serving nav2:=true ... \
    congestion:=restaurant congestion_source:=cctv congestion_filter:=speed   # 카메라 스폰 + 인식 + 혼잡도 cctv
```

파라미터는 `config/cctv.yaml`. 실카메라(IP·RTSP)는 범위 밖이다. ROS `Image`로 들어오면 `image_topic_pattern`과 보정 파일만 바꾼다.

## 탑뷰가 아니라 천장 CCTV인 까닭 (11/29 Gazebo 측정)

식당 월드 + 피크 손님 10명, 로봇 없음. 프레임을 3 s 간격(시뮬레이션 시간)으로 저장해 정답 위치와 비교했다.
정답과 1 m 안이면 맞힘. 정답 위치는 측정에만 쓰고 노드는 쓰지 않는다.

| 카메라 | 모델·입력 | 재현율 | 정밀도 | 발 위치 오차 평균 / p90 |
| --- | --- | --- | --- | --- |
| `top` 15 m 수직 탑뷰 (120명·프레임) | COCO, 640 / 1280 / 1920 | 0.00~0.01 / 0.01 / 0.01~0.05 | — | 0.02~0.17 m (잡힌 몇 개) |
| `top` | v1 파인튜닝 (`yolov8n_amr_v1.pt`) | 0.00 | 0.00 (오검출 72~85) | — |
| 천장 3 m 남서 `cctv_sw` (12 m 안) | COCO 1280, ≥ 0.35 | 0.54 | 0.93 | 0.20 / 0.28 m |
| 천장 3 m 남쪽 `cctv_s` (12 m 안) | COCO 1280, ≥ 0.35 | 0.49 | 0.92 | 0.27 / 0.58 m |
| 천장 3 m (12 m 안) | v1 파인튜닝 | 0.13~0.30 | 0.09~0.18 | — |

- 탑뷰에서는 손님이 잘 보이지만(1280 영상에서 약 20 px) 위에서 비스듬히 본 사람이 COCO 학습 영상과 달라 거의 못 잡는다. 해상도를 올려도 시점 문제는 풀리지 않는다. 투영 자체는 맞다 (잡힌 경우 0.8 m 평면 오차 0.02~0.17 m).
- 천장 카메라는 12 m를 넘으면 재현율이 크게 떨어진다 (`cctv_s` 9~12 m 2/18). 그래서 혼잡도 시야와 인식 노드(`max_range_m`)를 12 m로 자르고, 다섯 대로 12개 구역을 모두 덮었다.
- 한 프레임 재현율이 약 0.5라 사람 수를 낮게 셀 수 있다. 잠깐 놓친 사람은 `tracker.hold_frames`(1프레임)로 마지막 관측 위치를 유지하지만 계속 안 잡히는 사람은 못 센다. 실제 운영 전에는 현장 영상으로 모델(사람 검출)을 다시 골라야 한다. 이 수치는 Gazebo 손님 메시 기준이다.
- CPU: 맥 Docker에서 1280 추론 한 장이 Gazebo 없이 약 0.1~0.15 s, Gazebo(카메라 다섯 대 렌더링)와 같이 돌면 0.34~0.5 s였다. 그래서 다섯 대를 1 Hz 목표로 차례로 돌고(한 바퀴 약 2~3 s), 혼잡도 노드의 끊김 판정을 5 s로 둔다. GPU면 `device:=cuda:0`.

## 통합 실행 결과 (11/29, Gazebo 식당 + 로봇 2대 + 천장 CCTV 다섯 대)

손님 피크 10명, 혼잡도 노드 `source:=cctv`. 손님 정답 위치는 bag에 같이 녹화해 비교에만 썼다 (노드는 쓰지 않는다).
1차에서 문제를 찾아 고치고 2차로 다시 쟀다.

> 이 표는 #378 리뷰 수정(한 주기 영상 한꺼번에 꺼내기, 유지·삭제 프레임 수, 시야 넓혀 합치기) **전** 값이다. 겹치는 카메라의
> 두 번 세기가 놓친 사람(재현율 0.5~0.6)을 일부 상쇄했을 수 있어, 수정 뒤 인원 비는 1보다 낮게 나올 수 있다. 다시 잰다.

| 지표 | 1차 | 2차 (고친 뒤) |
| --- | --- | --- |
| 구역 인원 합 (CCTV / 정답, 정상 틱 약 160개 × 12구역) | 1.90 | 0.96 |
| 구역별 평균 차이 (CCTV − 정답) | −0.35 ~ +3.04명 | −0.79 ~ +0.52명 |
| 관측 위치 → 가장 가까운 정답 평균 / p50 / p90 | 0.95 / 0.31 / 2.68 m | 0.46 / 0.23 / 1.23 m |
| 정상 구간 unknown 구역 비율 | 0.01 | 0.01 |
| 카메라 브리지를 끊은 동안 / 복구 5 s 뒤 unknown | 1.00 / 0.00 | 1.00 / 0.01 |

1차에서 고친 것:

- 유효 거리 밖(12 m 넘음) 검출을 그대로 써 겹치는 카메라끼리 같은 사람을 두 번 셌다 → 노드에 `max_range_m` 12 m, 합치기 거리 1.2 m, 놓친 사람 유지 1 s. 1차 bag으로 (거리 8·10·12·무제한) × (합치기 0.8·1.2·1.6 m) × (유지 0·1·2 s)를 다시 계산해 인원 비가 1에 가장 가까운 조합(1.01)을 골랐다
- 한 스레드에서 다섯 대를 추론하는 동안 영상 콜백이 밀려 heartbeat가 영상 끊김(`valid=false`)으로 잘못 알렸다 → 영상 구독을 다른 콜백 그룹·스레드로 (2차에서 끊김 구간 밖 invalid는 실제로 프레임이 2 s 넘게 안 온 2번뿐)

## 정답 위치와 비교할 때 (GT와 CCTV가 세는 사람이 다르다)

혼잡도 정답 경로(`source:=ground_truth`, 기본)는 **손님 파일**(`congestion.launch.py guests:=…`, 예 `dynamic_obstacles_restaurant_peak.yaml`)의 id만 센다. 직원(`dynamic_obstacles_restaurant_staff.yaml`)·서 있는 손님(`_standing.yaml`)은 system.launch `staff_file:=`로 따로 띄워 세지 않는다. CCTV는 화면에 보이는 사람을 다 센다 (사람인지만 본다). 그래서 `staff_file`을 띄운 1-1·1-2를 CCTV로 재면 같은 장면에서도 정답 경로보다 구역 인원·혼잡도가 높게 나와 숫자를 바로 비교할 수 없다. 비교하려면 `staff_file` 없이 돌리거나, 정답 쪽 비교에 그 사람들도 넣는다 (서 있는 손님은 통로 구역 안에 있다. 직원은 칸막이 안쪽 주방이지만 카메라에 보이므로 위치가 구역 안으로 찍히는지 따로 본다). 위 통합 실행은 손님 파일(peak 10명)만 띄웠고 정답 비교도 그 10명이다.
