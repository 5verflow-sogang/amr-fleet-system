#!/usr/bin/env bash
# 노트북(외장 SSD Ubuntu 22.04.5) 첫날 준비: NVIDIA 드라이버 → Docker → NVIDIA Container Toolkit → 시연 이미지 불러오기 (12/06 초안, 아직 안 돌려 봄)
# 쓰는 법: sudo bash host_setup.sh [이미지 tar 경로]      두 번 돌림: 1차 = 드라이버 설치 후 재부팅, 2차 = 나머지
#   미리 만들기(팀원 x86 PC로 외장 SSD 준비, NVIDIA 없음): sudo NO_DRIVER=1 bash host_setup.sh <tar>
#     → Docker·Toolkit·이미지만 넣고 끝. 드라이버와 GPU 점검은 빌린 노트북에서 NO_DRIVER 없이 한 번 더 (인터넷 필요)
set -euo pipefail
IMG_TAR="${1:-/media/$SUDO_USER/*/amr_gui_x86_live.tar.gz}"

if [ "${NO_DRIVER:-0}" = 1 ]; then
  echo "[1/4] NVIDIA 드라이버 건너뜀 (NO_DRIVER=1, 미리 만들기)"
elif ! command -v nvidia-smi >/dev/null || ! nvidia-smi >/dev/null 2>&1; then
  echo "[1/4] NVIDIA 드라이버 (Ubuntu 서명판 — 보안 부팅 켠 채로 되는지 확인)"
  apt-get update && apt-get install -y ubuntu-drivers-common
  ubuntu-drivers install            # 권장 드라이버(서명된 미리 빌드 모듈)
  echo "재부팅한 뒤 이 스크립트를 다시 돌리세요"; exit 0
fi
[ "${NO_DRIVER:-0}" = 1 ] || nvidia-smi --query-gpu=name,driver_version --format=csv

echo "[2/4] Docker"
if ! command -v docker >/dev/null; then
  apt-get install -y ca-certificates curl
  install -m 0755 -d /etc/apt/keyrings
  curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
  echo "deb [arch=amd64 signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu jammy stable" > /etc/apt/sources.list.d/docker.list
  apt-get update && apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin
  usermod -aG docker "$SUDO_USER"
fi

echo "[3/4] NVIDIA Container Toolkit"
if ! command -v nvidia-ctk >/dev/null; then
  curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#' \
    > /etc/apt/sources.list.d/nvidia-container-toolkit.list
  apt-get update && apt-get install -y nvidia-container-toolkit
  nvidia-ctk runtime configure --runtime=docker && systemctl restart docker
fi

echo "[4/4] 시연 이미지 불러오기"
if docker image inspect amr-fleet-system:gui-x86-live >/dev/null 2>&1; then
  echo "이미 있음 (미리 만들기에서 불러옴) — 건너뜀"
else
  # shellcheck disable=SC2086
  docker load -i $IMG_TAR
fi
docker images | grep amr-fleet-system

[ "${NO_DRIVER:-0}" = 1 ] && { echo "미리 만들기 끝: 빌린 노트북에서 NO_DRIVER 없이 다시 돌려 드라이버·GPU 점검"; exit 0; }
echo "점검: 컨테이너 안에서 GPU·OpenGL (EGL 설정 파일은 ros:humble에 없어 실행 때 -v /usr/share/glvnd/egl_vendor.d/10_nvidia.json:ro 로 넣는다)"
xhost +local:root >/dev/null 2>&1 || true
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e DISPLAY="${DISPLAY:-:0}" -e LIBGL_ALWAYS_SOFTWARE=0 \
  -v /tmp/.X11-unix:/tmp/.X11-unix amr-fleet-system:gui-x86-live \
  bash -c 'nvidia-smi -L; apt-get -qq update >/dev/null && apt-get -qq install -y mesa-utils >/dev/null; glxinfo -B | grep -E "OpenGL (renderer|version)"'
echo "renderer에 NVIDIA가 보이면 통과. llvmpipe면 PRIME 변수(__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia) 추가 또는 BIOS 외장 그래픽 전용"
