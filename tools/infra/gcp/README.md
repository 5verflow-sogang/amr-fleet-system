# GCP 일회용 러너 (tools/infra/gcp)

- 담당: 하연
- 책임: 연구 1·CI용 GCP 자원(Terraform)과 `fleet-test.yml`의 일회용 Spot 러너

명세서 11장의 역할 분담대로 연구 1·CI·5대 통합(카메라 끔)은 GCP `n2d-standard-16` Spot에서 돌린다. 10/5 실측에서 카메라를 끈 로봇 5대가 RTF 1.00으로 돌았다(명세서 11-3절).

## 구성

```
GitHub Actions (fleet-test.yml, 수동 실행)
  start-runner (ubuntu-latest)
    ├─ Workload Identity Federation으로 GCP 로그인 (키 파일 없음, fleet-gha 계정)
    ├─ GitHub API로 일회용(JIT) 러너 설정 발급 (RUNNER_ADMIN_TOKEN)
    └─ 템플릿 fleet-runner로 Spot VM 생성, 메타데이터 jit-config 전달
  fleet-test (그 VM)
    ├─ startup.sh: Docker·러너 설치 → 작업 하나만 받는 러너로 등록
    ├─ Docker 이미지 빌드 (Artifact Registry 빌드 캐시)
    ├─ 하네스 실행: tools/harness/docker_run.sh <시나리오> -n <반복> (기본 fleet_fake)
    ├─ 반복이 전부 실패하면 job 실패
    ├─ 결과·요약을 gs://amr-fleet-results/runs/<시나리오>-<라벨>/<날짜>_<실행 번호>/ 에 업로드 (fleet-runner-vm 계정),
    │  요약은 실행 화면 Summary에도
    └─ 실행 목록 gs://amr-fleet-results/index.csv 에 한 줄 (tools/harness/index_run.py)
  stop-runner (ubuntu-latest, 항상 실행)
    └─ VM 삭제, 남은 러너 등록 삭제
```

| 파일 | 내용 |
| --- | --- |
| `main.tf` | API, 결과 버킷 `amr-fleet-results`, Artifact Registry `amr` |
| `iam.tf` | 서비스 계정 `fleet-gha`(VM 생성·삭제), `fleet-runner-vm`(버킷·이미지 캐시), GitHub OIDC 연동, 팀원 결과 버킷 권한(`results_viewers`·`results_writers`) |
| `runner.tf` | 인스턴스 템플릿 `fleet-runner` (Spot, 최대 실행 시간 후 자동 삭제) |
| `budget.tf` | 월 예산 알림 50/90/100% (`billing_account_id`를 줄 때만) |
| `startup.sh` | VM 시작 스크립트 |

### 비용 안전장치

| 상황 | 장치 |
| --- | --- |
| 정상 종료·실패·취소 | `stop-runner`가 항상 VM을 지운다 |
| 워크플로 자체가 죽음 | 템플릿 `max_run_duration`(5시간)이 지나면 GCP가 VM을 지운다 |
| Spot 회수 | 종료 동작이 DELETE라 VM이 지워진다. 결과는 끝난 단계까지만 남는다 |
| 작업이 끝났는데 VM이 남음 | `startup.sh`가 러너 종료 뒤 VM을 끈다 (컴퓨팅 요금 멈춤) |
| 월 사용량 | 예산 알림 (무료 크레딧 차감 전 금액 기준) |

- 러너는 슬롯마다 동시에 1대다(아래 "슬롯"). 워크플로 `concurrency`를 슬롯마다 따로 둔다.
- `n2d-standard-16` Spot 약 0.13달러/시간. 첫 실행은 이미지 빌드(tracetools 소스 빌드 포함)로 오래 걸리고, 이후에는 캐시를 쓴다.

## 처음 설정 (하연, 한 번)

### 1. Terraform 적용

```bash
gcloud auth application-default login     # Terraform이 쓰는 로그인
cd tools/infra/gcp
cp terraform.tfvars.example terraform.tfvars
# 예산 알림을 걸려면 billing_account_id를 채운다: gcloud billing accounts list
terraform init
terraform plan
terraform apply
terraform output                          # 2번에 넣을 값
```

- 상태 파일(`terraform.tfstate`)은 지금 로컬에만 있다. 잃어버리면 자원을 Terraform으로 관리할 수 없게 되므로 백업하거나, 나중에 GCS 백엔드로 옮긴다. 커밋하지 않는다(`.gitignore`).
- 예산 알림은 결제 계정에 대한 권한(결제 계정 관리자 또는 예산 관리자)이 있어야 만들어진다.

### 2. GitHub 저장소 설정 (`5verflow-sogang/amr-fleet-system`, 관리자 권한 필요)

| 종류 | 이름 | 값 |
| --- | --- | --- |
| 변수 (Settings → Secrets and variables → Actions → Variables) | `GCP_WIF_PROVIDER` | `terraform output GCP_WIF_PROVIDER` |
| 변수 | `GCP_GHA_SA` | `terraform output GCP_GHA_SA` |
| 시크릿 | `RUNNER_ADMIN_TOKEN` | 아래 토큰 |

`RUNNER_ADMIN_TOKEN`: 러너 등록에는 저장소 **Administration 쓰기** 권한이 필요하다. 기본 `GITHUB_TOKEN`으로는 안 된다.

- fine-grained 개인 토큰: Resource owner `5verflow-sogang`, 저장소 `amr-fleet-system`만, Repository permissions → Administration: Read and write. 조직이 fine-grained 토큰을 막아 두었으면 조직 설정에서 허용하거나 승인한다.
- 만료일을 MOST 마감 뒤(12월)로 둔다.

조직 설정 → Actions → Runners에서 저장소 단위 self-hosted 러너가 허용돼 있는지 확인한다.

### 3. 실행

**가장 쉬운 방법: 로컬 하네스 명령에서 `docker_run.sh`를 `gcp_run.sh`로 바꾼다.** 인자가 같다. `gh`(`gh auth login`)만 있으면 된다.

```bash
# 로컬
tools/harness/docker_run.sh loc_basic -n 10
# GCP (지금 브랜치의 PR 코드로 돈다. push한 데까지)
tools/harness/gcp_run.sh loc_basic -n 10

# 시나리오 값·라벨·새 컨테이너·빌드 패키지도 로컬과 같다
HARNESS_FRESH=1 HARNESS_PACKAGES="amr_bringup amr_nav2_plugins" \
  tools/harness/gcp_run.sh nav_compare -n 10 --set controller=teb --set scenario=obstacle --label teb_obstacle

# Fleet 장애도 --set으로
tools/harness/gcp_run.sh fleet_fake -n 10 --set delay_ms=200 --ref dev
```

| 옵션 | 뜻 |
| --- | --- |
| (없음) | 지금 브랜치의 열린 PR 코드로 돈다. PR이 없으면 멈추고 안내한다 |
| `--pr 145` / `--ref dev` | 다른 PR이나 브랜치 코드로 |
| `--watch` | 끝날 때까지 진행을 보여 준다. 없으면 실행 링크만 찍고 끝난다 |
| `--fresh`, `--packages a,b` | `HARNESS_FRESH=1`, `HARNESS_PACKAGES`와 같다 |
| `--slot b1` | 러너 슬롯 (기본 `a`). 아래 "슬롯" |

`gcp_run.sh`는 아래 워크플로 입력으로 바꿔 `gh workflow run`을 부를 뿐이다. 브라우저에서는 Actions → Fleet Regression Test → Run workflow에 같은 값을 넣는다. 저장소 관리자면 누구나 돌릴 수 있다.

| 입력 | 기본값 | 설명 |
| --- | --- | --- |
| `ref` | `dev` | 돌릴 코드. **포크 브랜치는 PR을 열고 `refs/pull/<번호>/head`** (머지 전 시나리오도 이렇게 돌린다) |
| `scenario` | `fleet_fake` | `tools/harness/scenarios/<이름>.yaml` |
| `repeats` | `3` | 1~15. 제한 시간 240분 안에 들게 정한다 |
| `delay_ms`, `loss_pct` | `0` | 통신 장애. 시나리오 `params`에 `delay_ms`가 있을 때만 넘기고, 없는 시나리오에 0이 아닌 값을 넣으면 시작하지 않는다 |
| `kill_robot`, `kill_robot_at_s` | `none`, `-1` | 로봇 장애. 시나리오에 `kill_robot`이 있을 때만 |
| `label` | (비움) | 요약·`index.csv`·결과 경로에서 조건을 구분하는 이름. 비우면 `d<지연>_l<손실>[_kill_<로봇>]`, 장애 없는 시나리오는 `default`. `params`로 조건을 바꾸면 직접 정해야 한다 |
| `params` | (비움) | 시나리오 값을 `이름=값`으로, 여러 개면 공백으로 나눈다. 시나리오 `params`에 없는 이름(오타)은 거부한다. 값에는 공백·따옴표·`$`를 못 쓴다 |
| `fresh` | 끔 | 반복마다 새 컨테이너 (`HARNESS_FRESH=1`). Nav2 시나리오를 여러 번 돌리면 켠다 (#138) |

`params`의 특별한 이름은 둘이다. 시나리오 값으로 넘기지 않는다.

- `packages=a,b`: 컨테이너에서 빌드할 패키지(`docker_run.sh`의 `HARNESS_PACKAGES`)
- `slot=b1`: 러너 슬롯. 워크플로 입력이 10개로 꽉 차서 `params`로 받는다 (`gcp_run.sh --slot`)

예시

| 하려는 것 | 입력 |
| --- | --- |
| 러너만 빨리 확인 (약 8분) | `repeats=1`, `params=duration_s=120`, `label=smoke` |
| Fleet 지연 200 ms × 10회 | `repeats=10`, `delay_ms=200` (라벨 `d200_l0`) |
| 위치추정 KPI (RTF 1.0) | `scenario=loc_basic`, `repeats=10` |
| DWA·TEB 비교 (PR #145) | `ref=refs/pull/145/head`, `scenario=nav_compare`, `params=controller=teb scenario=obstacle packages=amr_bringup,amr_nav2_plugins`, `label=teb_obstacle`, `fresh` 켬 |

진행 상황은 `gh run list -R 5verflow-sogang/amr-fleet-system --workflow fleet-test.yml`로 본다.

- 같은 슬롯에는 러너가 동시에 1대다. **GitHub는 같은 슬롯에 대기 실행을 1개만 남기고 앞의 대기 실행을 취소한다.** 여러 조건은 아래 `gcp_batch.py`로 넣는다. 10회면 시나리오에 따라 1~2시간 걸리므로 긴 실행은 팀 채널에 미리 알린다.
- 카메라가 필요한 측정(도킹 ArUco, YOLO FPS)은 GCP에 맞지 않는다. CPU 렌더링이라 카메라를 켜면 RTF가 0.37로 떨어진다(명세서 11-3절).
- 끝나면 요약이 실행 화면 Summary와 Discord 실험 결과 채널로 온다.
- 포크 PR의 `pull_request` 이벤트는 GCP 로그인 토큰을 받지 못해 PR 라벨로 자동 실행하지 않는다.
- 결과는 `gs://amr-fleet-results/runs/<시나리오>-<라벨>/<날짜>_<실행 번호>/`: `rosbag/`, `fleet_latency.csv`, `response_time.csv`, `assignments.csv`, `tasks.json`, `meta.json`(`fault.direction`, `observation_cutoff` 포함), 각 노드 로그.

`index.csv`(날짜, 시나리오, 라벨, 지연, 손실, 강제종료 로봇·시각, 경매 중계 여부, 반복 수, 완료 수, git SHA, 경로, Actions 링크)에서 원하는 실행을 찾고 경로로 내려받는다.

```bash
gcloud storage cat gs://amr-fleet-results/index.csv
gcloud storage ls gs://amr-fleet-results/runs/
gcloud storage cp -r gs://amr-fleet-results/runs/<시나리오>-<라벨>/<날짜>_<실행 번호> .
```

`index.csv` 끝 열 `machine_type`·`triggered_by`, 결과 폴더의 `machine_type.txt`, `meta.json` `host`의 `runner_machine`·`runner_slot`·`triggered_by`에 러너 VM 종류·슬롯·실행한 계정이 남는다 (10/16부터, 그 전 줄은 빈칸). Actions 실행 이름과 Discord 요약 첫 줄에도 보인다.

### 슬롯

전체 리전 vCPU 한도가 32라 동시에 띄울 수 있는 러너가 정해져 있다 (10/16 서울: N2D 16, C2D 100, 전체 32).

| 슬롯 | VM | 쓰는 곳 |
| --- | --- | --- |
| `a` (기본) | `n2d-standard-16` (템플릿) | Gazebo 시나리오 (`fleet_stack`, `loc_*`, `nav_*`) |
| `b1`~`b4` | `c2d-standard-8` | 가짜 로봇 시나리오 `fleet_fake` (연구 1). 4개를 같이 띄우면 32 vCPU |
| `c1`·`c2` | `n2-standard-16` | 식당 시연 녹화 `demo_*` 켬/끔 한 쌍 (11/6). 서울 Spot 시간당 약 375원(`b` 약 269원), 코어 두 배 |
| `s1` | `n2-standard-32` 일반 VM, 최대 20시간 | 연속 4시간 운용 `restaurant_soak` (test-plan I15). 다른 슬롯과 합쳐 80을 넘으면 만들어지지 않는다 |

- 11/6 한도: 전체 80, 서울 N2D 16(64·48 증설 요청 모두 자동 거절), N2 200. `a`+`c` 둘+`b` 넷 = 80
- `a`와 `b` 네 개를 한꺼번에 띄우면 48 vCPU라 마지막 VM이 한도에 걸려 만들어지지 않는다(그 실행은 시작 단계에서 실패). `a`를 쓰는 동안은 `b` 두 개만 쓴다.
- **식당 시연 측정은 8코어(`b`)에서 돌리지 않는다.** 11/29 `c2d-standard-8`에서 load 49로 기동 확인이 600 s 안에 안 끝나 실행마다 기동 실패였다. 16코어(`c`)를 쓴다.
- **지연을 재는 실험은 기계가 다르면 값이 달라진다.** 한 실험의 조건은 같은 종류 슬롯(`b`끼리)에서 돌리고, `index.csv`의 `machine_type`으로 확인한다. 예전 결과(`n2d-standard-16`)와 섞어 비교하지 않는다.
- 템플릿은 그대로 두고 VM을 만들 때 종류만 바꾼다(`--machine-type`). Spot·최대 실행 시간·디스크는 같다.

### 여러 조건 줄 세우기 (`gcp_batch.py`)

조건 목록 파일을 주면 슬롯이 빌 때마다 하나씩 넣고 끝나기를 기다린다. 기록(`<목록>.log.csv`)을 줄마다 남겨서, 꺼졌다 다시 켜면 돌던 실행부터 다시 지켜보고 이어 간다. 실패한 조건은 `--retries`번(기본 1) 목록 끝에서 다시 넣는다.

```bash
cat > central_delay.txt <<'EOF'
# 한 줄 = gcp_run.sh 인자 (시나리오부터, --label 필수)
fleet_fake -n 10 --set delay_ms=0   --label central_d0
fleet_fake -n 10 --set delay_ms=200 --label central_d200
EOF
python3 tools/harness/gcp_batch.py central_delay.txt --slots b1,b2,b3,b4 --ref dev --dry-run   # 순서만 확인
caffeinate -i python3 tools/harness/gcp_batch.py central_delay.txt --slots b1,b2,b3,b4 --ref dev
```

- `--slot`·`--watch`는 줄에 쓰지 않는다. 슬롯은 `--slots`로, 종류가 다른 슬롯(`a`·`b`·`c`·`s`)은 섞지 않는다.
- 다른 사람 실행이 돌거나 기다리는 슬롯은 비었어도 넣지 않고 기다린다 (Actions 실행 이름의 "슬롯 c1"을 본다).
- 켬·끔 짝 측정은 `pair_conditions.py`로 목록을 만든다 (같은 seed 묶음, 묶음마다 먼저 도는 조건을 바꾼다). 끝나면
  `gcp_fetch.py <목록>.log.csv --out <폴더>`가 그 기록의 실행만 `<폴더>/<시나리오>-<라벨>/<실행 폴더>/`로 받는다 (영상 빼고,
  `--with-video`면 같이). 예시는 [하네스 README](../../harness/README.md) 맨 위
- 줄에 `--ref`·`--pr`이 없으면 `--ref`·`--pr` 공통 값을 붙인다.
- `gcp_run.sh`는 방금 넣은 실행을 "가장 최근 실행"으로 찾는다. 디스패처가 도는 동안 다른 사람이 같은 워크플로를 손으로 넣으면 실행 번호를 잘못 잡을 수 있으니 팀 채널에 알린다.
- 워크플로를 고친 PR을 머지 전에 시험할 때는 원 저장소에 그 브랜치를 올리고 `HARNESS_WORKFLOW_REF=<브랜치>`를 준다 (기본 `dev`의 워크플로 파일로 돈다).

## 결과 보기 (팀원)

권한은 하연이 `terraform.tfvars`의 `results_viewers`(읽기)·`results_writers`(새 파일 올리기)에 Google 계정을 넣고 `terraform apply`로 준다.

- 브라우저: <https://console.cloud.google.com/storage/browser/amr-fleet-results> (권한 받은 Google 계정으로 로그인)
- 터미널 (`gcloud auth login` 후):

```bash
gcloud storage ls gs://amr-fleet-results/runs/
gcloud storage cp -r gs://amr-fleet-results/runs/<폴더> .
# 쓰기 권한이 있으면 로컬 하네스 결과 올리기 (같은 이름의 파일은 덮어쓸 수 없다)
gcloud storage cp -r tools/harness/results/<실행 폴더> gs://amr-fleet-results/runs/<폴더>/
```

## 모니터링 (BigQuery)

`monitoring.tf`가 BigQuery 데이터셋 `fleet_ops`를 만든다. 실행 목록 `gs://amr-fleet-results/index.csv`를 외부 테이블로 읽어서, 실험이 끝나 한 줄이 더해지면 바로 보인다(적재 작업 없음).

| 이름 | 내용 |
| --- | --- |
| `fleet_ops.runs_index` | `index.csv` 그대로 (모든 열 문자열) |
| `fleet_ops.runs` | 실행 한 번 = 한 줄. 완료 시각·완료율·`run_id`(Actions 실행 번호 = 러너 VM 라벨 `run`) |
| `fleet_ops.runs_daily` | 날짜(KST)·시나리오별 실행 수·반복 수·완료율 |
| `billing_export` | 결제 내보내기 자리 (아래 1번에서 켠다) |

```sql
-- 최근 실행 20개
SELECT finished_at, scenario, label, completed, repeats, machine_type, triggered_by
FROM `amr-fleet.fleet_ops.runs` ORDER BY finished_at DESC LIMIT 20
```

하연이 한 번 할 일:

1. 결제 내보내기 켜기 (콘솔에서만 된다): 결제 → 결제 내보내기 → BigQuery 내보내기 → **표준 사용량 비용** → 프로젝트 `amr-fleet`, 데이터셋 `billing_export`. 테이블이 생기면 실행별 비용 뷰(라벨 `run` ↔ `runs.run_id`)를 더한다
2. 대시보드: [Looker Studio](https://lookerstudio.google.com) → 만들기 → 보고서 → BigQuery → `amr-fleet` · `fleet_ops` · `runs_daily`(일별 추이)·`runs`(실행 목록). 보고서를 팀원에게 보기 권한으로 공유한다

### 비용 알림 (디스코드)

`.github/workflows/cost-report.yml`이 매일 09:00 KST에 어제 비용·이번 달 누적·서비스별·실험별(VM 라벨 `run`) 비용을 디스코드로 보낸다. 누적이 예산의 50·90·100 %를 넘은 날은 맨 위에 🚨 줄이 붙는다. GCP 예산 알림은 메일만 되므로 결제 내보내기를 읽어 보낸다.

- 설정: 저장소 secret `COST_DISCORD_WEBHOOK`(받을 채널 웹훅), variable `GCP_BUDGET_KRW`(없으면 100000)
- 바로 보기: Actions → GCP Cost Report → Run workflow. 로컬: `python3 tools/infra/gcp/cost_report.py --dry-run`
- 결제 데이터는 몇 시간 늦게 들어와 어제 비용이 덜 잡힐 수 있다 (다음 날 누적에는 들어간다)
- 금액은 크레딧 차감 전이다 (GCP 예산 알림과 같은 기준). 크레딧 뒤 실제 청구액은 둘째 줄에 적는다. 무료 체험 크레딧
  계정은 크레딧 뒤 금액이 늘 0이라 그 기준이면 얼마나 쓰는지 안 보인다
- 결제 계정을 바꾸면 계정마다 내보내기 테이블(`gcp_billing_export_v1_<계정>`)이 생긴다. 와일드카드로 모두 합쳐 읽는다.
  새 계정에도 BigQuery 내보내기(같은 `billing_export` 데이터셋)를 켜야 하고, 예산은 `terraform.tfvars`의 `billing_account_id`를
  바꿔 다시 적용한다

### AI 점검 (디스코드)

`fleet-test.yml`의 `ai-summary`가 실험이 끝난 뒤 녹화 영상(`video/*.mp4`)과 실패한 반복을 Claude(`claude-sonnet-5-5`)로 점검해 실험 결과 채널에 한 메시지를 더 보낸다(`tools/harness/ai_summary.py`). 영상마다 빈 화면·로봇 안 보임·가림·끼임·안 움직임을, 실패한 반복마다 원인 한 줄을 적는다. 볼 게 없으면(영상 없음, 실패 없음) API를 부르지 않는다. 판정은 AI 추정이다.

- 비용: 영상 하나 약 0.01달러(프레임 4장, 11/12 실측 3개 0.03달러). 시연 녹화 1회 약 0.03달러. 실행당 호출 20개 상한(`MAX_CALLS`, 최대 약 0.2달러), 넘는 건 개수만 적는다. 크레딧은 Claude Console 5verflow 조직
- 인증: API 키 없이 GitHub OIDC 토큰으로 한다. Claude Console → Workload identity → Connect workload → **GitHub Actions**에서
  - 규칙: `subject_prefix` `repo:5verflow-sogang/amr-fleet-system:ref:refs/heads/dev`, `audience` `https://api.anthropic.com`, claims `repository_owner: 5verflow-sogang` (수동 실행은 dev의 워크플로 파일로 돈다)
  - 만든 값을 저장소 variable로: `ANTHROPIC_FEDERATION_RULE_ID`(`fdrl_…`), `ANTHROPIC_ORGANIZATION_ID`, `ANTHROPIC_SERVICE_ACCOUNT_ID`(`svac_…`), `ANTHROPIC_WORKSPACE_ID`(`wrkspc_…`). 비밀값이 아니라 secret이 아니어도 된다
  - `ANTHROPIC_FEDERATION_RULE_ID`가 없으면 이 단계를 건너뛴다
- 로컬: `ANTHROPIC_API_KEY`를 셸에만 두고 `python3 tools/harness/ai_summary.py <받은 결과 폴더>` (`--dry-run`이면 API 없이 무엇을 볼지만 출력)

## 상태 파일 (GCS)

상태(`terraform.tfstate`)는 `state.tf`의 버킷 `amr-fleet-tfstate`(버전 보관)에 둔다. 처음 한 번 로컬 상태를 옮긴다:

```bash
terraform init -migrate-state        # "yes" → 로컬 상태를 버킷으로 복사 (backend는 versions.tf)
terraform plan                       # 바뀌는 것 없음이면 끝. 로컬 terraform.tfstate*는 지워도 된다
```

새로 받은 사람은 `gcloud auth application-default login` 후 `terraform init`만 하면 버킷의 상태를 쓴다 (버킷 읽기·쓰기 권한 필요).

## 문제 해결

| 증상 | 확인 |
| --- | --- |
| `fleet-test`가 러너를 계속 기다림 | VM 시리얼 로그: `gcloud compute instances get-serial-port-output <VM 이름> --zone asia-northeast3-a`. 시작 스크립트 로그는 VM에서 `sudo journalctl -u google-startup-scripts` |
| VM 생성 실패 `ZONE_RESOURCE_POOL_EXHAUSTED` | Spot 재고 부족. 다시 실행하거나 `ZONE`을 `asia-northeast3-b`·`c`로 바꾼다 |
| VM 생성 실패 `QUOTA_EXCEEDED` | 이전 VM이 남아 있다: `gcloud compute instances list` 후 지운다 |
| `generate-jitconfig` 403 | `RUNNER_ADMIN_TOKEN` 권한(Administration 쓰기)·만료 확인 |

## 정리

```bash
terraform destroy   # 버킷은 force_destroy=false라 비어 있어야 지워진다 (논문 원자료 보호)
```
