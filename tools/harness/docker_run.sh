#!/bin/bash
# 호스트에서 하네스를 컨테이너로 돌린다. 레포를 /repo에 올리고, 필요한 패키지만 빌드한 뒤 run.py를 부른다.
# 결과는 호스트의 tools/harness/results/에 남는다.
#
#   tools/harness/docker_run.sh loc_basic -n 10
#   HARNESS_IMAGE=amr-fleet-system:latest tools/harness/docker_run.sh fleet_fake -n 5 --set delay_ms=200
#   HARNESS_FRESH=1 tools/harness/docker_run.sh loc_basic -n 10     # 반복마다 새 컨테이너
#
# HARNESS_IMAGE: 이미지 (기본 amr-fleet-system:latest)
# HARNESS_PREP:  빌드 전에 컨테이너에서 실행할 명령 (예: 이미지에 없는 apt 패키지 설치)
# HARNESS_PACKAGES: 빌드할 패키지 목록 (기본: loc_basic·fleet_fake에 필요한 것)
# HARNESS_DISCORD_WEBHOOK: 있으면 끝나고 요약을 Discord로 보낸다. 값은 명령줄에 안 남게 이름만 넘긴다
# HARNESS_RUNNER_MACHINE, HARNESS_RUNNER_SLOT, HARNESS_TRIGGERED_BY: GCP 러너 VM 종류·슬롯, 실행한 GitHub 계정
#   (fleet-test.yml이 준다). meta.json host와 Discord 요약에 남는다
# HARNESS_WS_VOLUME: 빌드 결과(/tmp/harness_ws)를 둘 docker 볼륨 이름. 주면 실행이 끝나도 남아 다음 실행은 바뀐 패키지만
#                   다시 빌드한다 (문제 장면 재현 scenes.py가 쓴다. 지우기: docker volume rm <이름>)
# HARNESS_SKIP_BUILD: 1이면 HARNESS_WS_VOLUME에 지난 빌드가 있을 때 colcon build를 건너뛴다 (코드를 안 바꿨을 때)
# HARNESS_ENTRY: 컨테이너에서 부를 tools/harness/ 아래 스크립트 (기본 run.py. scenes.py가 장면 여러 개를 한 컨테이너에서)
# HARNESS_FRESH: 1이면 반복 하나마다 컨테이너를 새로 띄운다. 기본(한 컨테이너)도 시도마다 DDS 도메인을 바꾸고
#                흔적을 지우지만, 그래도 뒤 반복으로 갈수록 결과가 달라지는지 확인할 때 쓴다.
#                빌드 결과는 이번 실행 동안만 쓰는 볼륨에 두어 두 번째 컨테이너부터는 빌드가 거의 없다
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"

# 실행마다 전용 docker 네트워크. 기본 bridge에 컨테이너 둘을 같이 띄우면 둘 다 첫 시도 도메인 1(ROS_DOMAIN_ID)과
# IGN_PARTITION harness_1로 시작해 멀티캐스트 발견이 서로 넘어가, 상대 시뮬레이터의 /clock·스캔·Nav2 액션 서버가 섞인다
# (11/28 zone_pass 병렬 16실행 전부 무효: "more than one action server", "Moved backwards in time").
# 네트워크를 나누면 발견 메시지가 안 넘어간다. 컨테이너 안 DDS·Gazebo는 기본 bridge와 똑같이 동작하고 인터넷도 된다
NET_LABEL=amr-harness
NETWORK="amr-harness-$(date +%Y%m%d-%H%M%S)-$$"
VOLUME=""
cleanup() {
  docker network rm "$NETWORK" > /dev/null 2>&1 || true
  if [ -n "$VOLUME" ]; then docker volume rm "$VOLUME" > /dev/null 2>&1 || true; fi
}
# kill -9 등으로 못 지운 지난 네트워크를 치운다. 쓰는 중인 네트워크는 docker가 안 지우지만, HARNESS_FRESH는 반복 사이에
# 잠깐 비므로 같이 도는 다른 실행 것을 지우지 않게 72시간 넘은 것만
docker network prune -f --filter "label=$NET_LABEL" --filter "until=72h" > /dev/null 2>&1 || true
docker network create --label "$NET_LABEL" "$NETWORK" > /dev/null
trap cleanup EXIT
IMAGE="${HARNESS_IMAGE:-amr-fleet-system:latest}"
# HARNESS_PACKAGES: 빌드할 패키지(--packages-up-to). 없으면 시나리오 파일의 packages: 줄, 그것도 없으면 아래 기본값
# (loc_basic·fleet_fake용). 실제 로봇 스택 시나리오(fleet_stack 등)는 packages: amr_bringup을 적어 둔다
SCENARIO_PACKAGES=""
if [ $# -ge 1 ] && [ -f "$REPO/tools/harness/scenarios/$1.yaml" ]; then
  SCENARIO_PACKAGES="$(sed -n 's/^packages:[[:space:]]*//p' "$REPO/tools/harness/scenarios/$1.yaml" | head -1)"
fi
PACKAGES="${HARNESS_PACKAGES:-${SCENARIO_PACKAGES:-amr_gazebo amr_odometry amr_localization amr_fleet_manager amr_fault_injector}}"

# 코드 버전은 호스트에서 읽어 넘긴다: git worktree(.claude/worktrees/...)는 .git이 호스트 경로를 가리키는 파일이라
# 컨테이너 안 git이 못 읽어 meta.json git_sha가 unknown이 됐다 (12/4 b-v3·v3-fix1 판 전부)
HARNESS_GIT_SHA="$(git -C "$REPO" rev-parse --short HEAD 2>/dev/null || true)"
if [ -n "$HARNESS_GIT_SHA" ] && [ -n "$(git -C "$REPO" status --porcelain --untracked-files=no 2>/dev/null)" ]; then
  HARNESS_GIT_SHA="$HARNESS_GIT_SHA-dirty"
fi
export HARNESS_GIT_SHA

# $1: 추가 docker 인자(공백 구분), 나머지: run.py 인자
# HARNESS_DOCKER_ARGS: 모든 판에 더할 docker 인자 (기본 없음). 실시간 시연 노트북: GPU·화면 (실시간5대/노트북/live.sh)
run_container() {
  local extra="$1"; shift
  # --init: 부모가 먼저 끝난 프로세스(Gazebo 실행기 등)를 거둬 좀비가 쌓이지 않게 한다
  # --shm-size: 기본 64 MB면 로봇 5대 스택이 1회차에 거의 다 써, 반복할수록 Fast DDS가 공유 메모리를 못 잡고 UDP로 돌아가 CPU가 포화된다 (11/1 fleet_stack-kpi)
  # shellcheck disable=SC2086
  docker run --rm --init --shm-size=1g --network "$NETWORK" -e HARNESS_IMAGE="$IMAGE" -e HARNESS_PREP="${HARNESS_PREP:-}" -e HARNESS_DISCORD_WEBHOOK \
    -e HARNESS_RUNNER_MACHINE -e HARNESS_RUNNER_SLOT -e HARNESS_TRIGGERED_BY -e HARNESS_SKIP_BUILD -e HARNESS_GIT_SHA $extra ${HARNESS_DOCKER_ARGS:-} \
    -v "$REPO:/repo" -w /repo "$IMAGE" bash -c "
      set -e
      # 이미지의 가장 위 underlay를 source한다 (/opt/teb_ws → /opt/tracing_ws → /opt/ros, Dockerfile 체인).
      # /opt/ros만 source하면 TEB(teb_local_planner)와 LTTng tracetools가 안 보인다
      for s in /opt/teb_ws/install/setup.bash /opt/tracing_ws/install/setup.bash /opt/ros/\${ROS_DISTRO:-humble}/setup.bash; do
        if [ -f \$s ]; then source \$s; break; fi
      done
      # 레포 주인(호스트 사용자)과 컨테이너 사용자(root)가 달라 git이 거부하면 meta.json git_sha가 unknown이 된다
      git config --global --add safe.directory /repo 2>/dev/null || true
      if [ -n \"\$HARNESS_PREP\" ]; then bash -c \"\$HARNESS_PREP\"; fi
      # 빌드 타입을 안 주면 최적화 없이(-O0) 빌드돼 5대 Nav2 스택에서 DWA가 20 Hz 제어 주기를 놓친다(#265).
      # CI(ci.yml)와 같은 RelWithDebInfo로 맞춘다
      if [ \"\${HARNESS_SKIP_BUILD:-0}\" = 1 ] && [ -f /tmp/harness_ws/install/setup.bash ]; then
        echo '빌드 건너뜀 (HARNESS_SKIP_BUILD=1)'
      else
        colcon build --base-paths src --build-base /tmp/harness_ws/build --install-base /tmp/harness_ws/install \
          --packages-up-to $PACKAGES --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
          > /tmp/harness_build.log 2>&1 || { tail -30 /tmp/harness_build.log; exit 1; }
      fi
      source /tmp/harness_ws/install/setup.bash
      python3 tools/harness/${HARNESS_ENTRY:-run.py} $(printf '%q ' "$@")"
}

if [ "${HARNESS_FRESH:-0}" != 1 ]; then
  run_container "${HARNESS_WS_VOLUME:+-v $HARNESS_WS_VOLUME:/tmp/harness_ws}" "$@"
  exit
fi

# 새 컨테이너 모드: -n을 빼서 반복마다 -n 1 --repeat-offset i로 부른다. 같은 --stamp라 마지막 요약이 전체를 묶는다
REPEATS=10
ARGS=()
while [ $# -gt 0 ]; do
  case "$1" in
    -n|--repeats) REPEATS="$2"; shift 2 ;;
    -n*) REPEATS="${1#-n}"; shift ;;
    --repeats=*) REPEATS="${1#--repeats=}"; shift ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
STAMP="$(date +%Y%m%d-%H%M%S)"
VOLUME="amr-harness-ws-$STAMP"
docker volume create "$VOLUME" > /dev/null   # cleanup()이 지운다
WEBHOOK="${HARNESS_DISCORD_WEBHOOK:-}"
for ((i = 0; i < REPEATS; i++)); do
  # Discord 요약은 마지막 반복에서만 보낸다
  if [ $((i + 1)) -lt "$REPEATS" ]; then export HARNESS_DISCORD_WEBHOOK=; else export HARNESS_DISCORD_WEBHOOK="$WEBHOOK"; fi
  run_container "-v $VOLUME:/tmp/harness_ws" "${ARGS[@]}" -n 1 --repeat-offset "$i" --stamp "$STAMP"
done
