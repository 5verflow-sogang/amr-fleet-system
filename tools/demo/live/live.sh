#!/usr/bin/env bash
# 노트북 실시간 시연 한 판: Gazebo 창(화면 1) + RViz(화면 2), 로봇 5대, 약 8분 (12/06, 맥 확인 판 뒤 고침, 노트북에서 첫 확인 전)
# 준비: host_setup.sh 끝, 저장소는 이 PR 갈래를 ~/amr에 받아 둔다 (README.md)
# 쓰는 법: ./live.sh            RViz 1안(지도 + 오른쪽 토픽 창)은 시나리오 기본으로 켜짐
#          ./live.sh none       RViz 없이 Gazebo만
# RViz 창은 화면 1에 뜬다 → 두 번째 모니터로 끌어 놓고 최대화 (설정은 1920×1080 기준)
set -euo pipefail
REPO="${REPO:-$HOME/amr}"
RVIZ="${1:-}"   # none이면 끔
xhost +local:root >/dev/null
EGL=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
# GPU 그리기: --gpus all + 그래픽 기능, 화면: X11 소켓. LIBGL_ALWAYS_SOFTWARE는 gui 이미지 기본값(1)을 끈다.
# 외장 그래픽 전용(MUX)이 아니면 PRIME 두 줄이 Gazebo·RViz를 RTX로 보낸다 (glxinfo -B로 확인한 쪽만 남긴다)
export HARNESS_DOCKER_ARGS="--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e DISPLAY=${DISPLAY:-:0} -e LIBGL_ALWAYS_SOFTWARE=0 \
  -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -v /tmp/.X11-unix:/tmp/.X11-unix $( [ -f $EGL ] && echo -v $EGL:$EGL:ro )"
export HARNESS_IMAGE="${IMG:-amr-fleet-system:gui-x86-live}"   # RViz 토픽 창 플러그인이 든 x86 이미지
# 빌드는 첫 판 한 번만 (볼륨 live_ws에 남김). 시연 당일은 SKIP=1 ./live.sh 로 바로 시작
export HARNESS_WS_VOLUME=live_ws HARNESS_SKIP_BUILD="${SKIP:-0}"
cd "$REPO"
SET=(--set seed=1)
[ "$RVIZ" = none ] && SET+=(--set "rviz_config=")
exec tools/harness/docker_run.sh demo_s3_live -n 1 --label live "${SET[@]}"
