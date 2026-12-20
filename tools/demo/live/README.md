# 실시간 5대 시연 (경진대회 부스, 12/06)

부스에서 **정해진 시간에 몇 분만** Gazebo 판을 실시간으로 돌려 보여 준다. 나머지 시간은 루프 영상·직접 주문 라이브(관제 실물 + 모의 로봇)가 맡는다
(부스 구성: 시연 계획 v2 7절). 대여 GPU 노트북 한 대(i9-14900HX · 32 GB · RTX 4070, 3일)로 돌린다.

## 화면

| 화면 | 무엇 | 어디서 |
| --- | --- | --- |
| 1 (노트북) | Gazebo 창 — 식당·손님·직원·로봇 5대 | `gui:=true` |
| 2 (외부 모니터) | RViz 관제 화면 — 지도 + 지나갈 길 + 로봇 5대(한 색, `amr_0N`) + 오른쪽 `ros2 topic echo /fleet/*` 창 | `tools/demo/rviz/live_right.rviz` + `tools/demo/live_panel.py` |

RViz 화면은 **관제가 실제로 받는 것만** 그린다.
- 로봇 위치: `/fleet/robot_states`(로봇이 보고한 지도 위치, 2 Hz)를 0.6 s 늦게 이어 그린다. Gazebo 정답 위치는 쓰지 않는다.
- 손님: 그리지 않는다. 이 판의 혼잡도는 Gazebo 정답 위치로 세는데, 현장이라면 천장 CCTV 인식(`/fleet/cctv_people`)이 할 일이다. 실시간 판은 카메라를 꺼서 CCTV 인식이 없다. 손님은 화면 1에서 보인다.
- 오른쪽 창: 배정·취소(`task_assignments`), 싣기·내리기·충전·완료·실패(`task_status`), 충전 모드 바뀜(`robot_states`), 예외 관리(`events`). 이동 단계와 복귀 작업은 화면이 시끄러워서 뺀다.

## 판 설정 (`demo_s3_live` = `demo_s3_story` + 실시간 스위치만)

| 스위치 | 값 | 왜 |
| --- | --- | --- |
| `gui` | `true` | Gazebo 창 |
| `physics_step` | `0.002` | 손님 몸통 26개 × 1 ms 스텝이 RTF 0.49에서 막힘. 2 ms면 0.88 (맥 실측). **주행이 같은지 GCP 1 ms/2 ms 각 3판으로 확인 중** |
| `record_video` | `false` | 녹화 카메라 끔 (CPU·GPU 아낌, 화면은 Gazebo 창이 대신) |
| `rviz_config` | `/repo/tools/demo/rviz/live_right.rviz` | RViz + 화면 노드. 빈 값이면 둘 다 꺼짐 |

다른 판은 바뀌지 않는다: 새 스위치는 모두 기본 끔 (`physics_step` 빈 값 = 월드 그대로 1 ms, `rviz_config` 빈 값, `HARNESS_DOCKER_ARGS` 빈 값).

## 노트북 준비 (외장 SSD의 Ubuntu 22.04 + 우리 Docker 이미지)

내장 디스크는 건드리지 않는다. WSL2는 Gazebo Fortress GPU 그리기 미지원이라 뺐다.

1. 맥에서 미리: x86 gui 이미지 `amr-fleet-system:gui-x86-live`를 만들어 `docker save | gzip` → 외장 SSD (`amr_gui_x86_live.tar.gz`).
2. 노트북 BIOS: USB 부팅 순서, 필요하면 보안 부팅 끔 (반납 전 되돌림). 외장 그래픽 전용(MUX)이 있으면 켬.
3. 외장 SSD에 Ubuntu 22.04.5 설치 → 이 PR 갈래를 `~/amr`에 받음.
4. `sudo bash tools/demo/live/host_setup.sh` 두 번 (1차 드라이버 → 재부팅 → 2차 Docker·NVIDIA Container Toolkit·이미지 불러오기). 마지막 줄 `glxinfo -B`에 **NVIDIA**가 보여야 통과 (llvmpipe면 소프트웨어 그리기 = 실패).
5. `tools/demo/live/live.sh` — 첫 판은 워크스페이스 빌드 포함. 다음부터 `SKIP=1 tools/demo/live/live.sh`.
6. 첫날 점검: 15분 판에서 RTF(목표 ≥ 0.9)·CPU·온도, 리허설 ×3.

막히면: 컨테이너 GPU 설정이 1시간 안에 안 되면 직접 설치(Docker 없이), 그것도 안 되면 녹화 재생.

## 부스 운영 (안)

- 시간 정해 한 판(약 8분)씩. 종일 돌리지 않는다 (열·멈춤 위험).
- 판 사이에는 루프 영상(A)·직접 주문 라이브(B)를 그대로.
- 대비: 판이 이상하면 바로 녹화 재생으로 바꿈 (같은 화면 구성).

## 남은 것

| 할 일 | 담당 | 상태 |
| --- | --- | --- |
| 물리 2 ms 주행 같음 확인 (GCP 1 ms/2 ms × 3판) | 연우 넣기 | 이 PR로 넣을 수 있음 |
| x86 이미지 다시 빌드 (RViz 토픽 창 플러그인 포함) | 총괄 | 이 PR 커밋으로 |
| 노트북 대여 (문의 메일·결제) | 연우 | 진행 중 |
| 외장 SSD 500 GB↑, Ubuntu 설치 USB 8 GB↑ | 연우 | 준비 |
| 노트북 첫날 점검·리허설 ×3 | 팀 | 노트북 받은 날 |
