# 2차 측정 1-1·1-2 결과 (11/29~11/30)

식당 시연 1-1(혼잡도 반영 배정)·1-2(혼잡 구간 우회)를 켬·끔 20쌍씩 잰 결과다. 포스터 수치는 이 표에서 나왔다.

| 항목 | 값 |
| --- | --- |
| 커밋 | `db6e899` (#389 머지 전 브랜치 head. dev에 들어간 #389와 코드가 같다) |
| seed | 101~120, 장면·켬끔마다 1회 = 80회 (기동 실패 7번은 하네스가 다시 돌려 메웠다, `summary.md` 무효 실행 표) |
| 조건 | 1-1 켬 `cost_fn=congestion` / 끔 `euclidean`, 1-2 켬 `congestion_filter=keepout` / 끔 `none`. 모두 `duration_s=360 stop_at_order_phase=loading` |
| 기계 | 팀 워크플로 c1·c2 슬롯 (n2-standard-16 Spot). 같은 seed의 켬·끔은 같은 묶음 시각에 두 슬롯에서 돌았다 |
| 실행 기록 | `runs.csv`: 묶음(시나리오·켬끔·첫 seed × 수)마다 Actions 실행 번호. 원본은 `gs://amr-fleet-results/runs/demo_s1{1,2}-{on,off}/<날짜>_<실행 번호>/` |
| 분석 | `analyze.py`(그때 기본 목표 1-1 `stall_6`, 1-2 `stall_5`) → `results.json`, `aggregate.py` → `summary.md` |

## 결과

| 장면 | 끔 중앙값 | 켬 중앙값 | 짝 20개 | 검정 | KPI |
| --- | --- | --- | --- | --- | --- |
| 1-1 배식대 도착 | 62.7 s | 22.8 s (−64%) | 켬 빠름 20 | 윌콕슨 p < 0.0001 | 달성 |
| 1-2 배식대 도착 | 43.9 s | 66.2 s (+51%) | 켬 빠름 3 · 끔 빠름 17 | 윌콕슨 p < 0.0001 | 미달 |

1-2 멈춤 위치(`stop_zones_1-2.txt`, 1호 기준): 켬은 20회 중 16회 출발하자마자 서쪽 끝 t11 옆으로 올라가 테이블 사이 틈에서 섰다
(실행당 t11 옆 14.8 s, t11·t06 사이 6.0 s. 끔은 0). 끔은 20회 모두 우회 통로 aisle_1(x −7.3)로 갔다.

원인 (11/30 분석, #390·#392 논의):
- v3 지도에서 1-2 목표가 매장 5(x −7.5)가 되면서 우회 통로(약 12.3 m)가 서쪽 통로(약 12.5 m)보다 짧아져, 끔도 이미 우회했다
- 켬은 출발 구역 `south_west`(주문 시점 혼잡도 1.0) 안에서 출발해 keepout 비용(혼잡도 × 90)을 빨리 벗어나려 테이블 옆 틈을 골랐다.
  그 비용이 테이블 바로 옆 팽창 비용보다 커 계획기가 가구에 붙는 길을 냈다
- 이어서 고친 것: 일과 손님 물러나기(#391, 머지), 로봇별 keepout 마스크·전역 팽창 0.85 m(#392, 리뷰 중). 1-2는 이것들이 들어간 뒤 다시 잰다

## 다시 만들기

```bash
# 실행 번호(runs.csv)로 원본을 받아 장면-켬끔 폴더에 모은다 (영상·카메라 bag은 빼도 된다)
gsutil -m rsync -r -x '(video|camera_bag)/.*' gs://amr-fleet-results/runs/demo_s11-on/<날짜>_<실행 번호>/ data/demo_s11-on/
# 컨테이너에서 (amr_msgs 필요)
python3 experiments/restaurant_demo/analyze.py data --out results.md --target 1-2=stall_5
python3 experiments/restaurant_demo/aggregate.py results.json --out summary.md
```
