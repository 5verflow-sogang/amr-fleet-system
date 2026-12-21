#!/bin/bash
# 판 기록을 Gazebo에 다시 틀어 지정한 카메라로 mp4를 만든다 (맥, Docker). 판을 다시 돌리지 않는다.
#
#   tools/replay/replay_video.sh <판 폴더> <출력 이름> --start 120 --end 150 --cam 1 2 2.2 --look 3 2 0.8 [--fov 60] [--fps 30]
#     → <판 폴더>/replay/<출력 이름>/<출력 이름>.mp4 (+ frames/, stamps.tsv, gz.log, drive.log)
#
# 판 폴더: gt_poses.jsonl(로봇·손님 10 Hz) + rosbag/(관제 토픽, 8c8ccd18부터 stop_reason·배정·주고받기 포함) + meta.json
#   (realism·look·robot_status를 읽는다. 없으면 MAKE_WORLD_ARGS="--realism handoff,staff,kiosk --look realistic --robot-status true")
# 시각은 판의 시뮬레이션 시각 [s] (gt_poses의 t). 촬영 앞은 카메라 없이 빨리 돌려 그릇·상태를 판 처음부터 쌓는다 (--from으로 줄임).
# 작업공간: Docker 볼륨 ${REPLAY_WS:-replay_ws}에 amr_msgs·amr_description·amr_gazebo를 이 저장소로 빌드해 둔다:
#   tools/replay/replay_video.sh --build
# Gazebo를 쓰므로 맥 Gazebo 줄(~/Downloads/주행설계_1202/gazebo.lock)을 잡고 돌린다.
set -eo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
WS=${REPLAY_WS:-replay_ws}
IMAGE=${REPLAY_IMAGE:-amr-fleet-system:latest}
ENC_IMAGE=${REPLAY_ENC_IMAGE:-scenario-edit:v2}

if [ "$1" = "--build" ]; then
  exec docker run --rm --cpus=${CPUS:-4} -v "$REPO":/repo:ro -v "$WS":/ws "$IMAGE" bash -c '
    source /opt/ros/humble/setup.bash && cd /ws && rm -rf src && mkdir -p src &&
    for p in interfaces/amr_msgs simulation/amr_description simulation/amr_gazebo; do cp -r /repo/src/$p src/; done &&
    colcon build --packages-up-to amr_gazebo amr_description --cmake-args -DBUILD_TESTING=OFF 2>&1 | tail -5'
fi

RUN=$(cd "$1" && pwd); NAME=$2; shift 2
OUT_HOST="$RUN/replay/$NAME"
mkdir -p "$OUT_HOST"
docker run --rm --cpus=${CPUS:-4} -e MAKE_WORLD_ARGS="${MAKE_WORLD_ARGS}" \
  -v "$REPO":/repo:ro -v "$WS":/ws -v "$RUN":/run_in:ro -v "$OUT_HOST":/out "$IMAGE" \
  bash /repo/tools/replay/inside.sh /run_in /out "$@"
FPS=30
args=("$@"); for i in "${!args[@]}"; do [ "${args[$i]}" = "--fps" ] && FPS=${args[$((i+1))]}; done
docker run --rm -v "$OUT_HOST":/out "$ENC_IMAGE" \
  ffmpeg -y -loglevel error -framerate "$FPS" -i /out/frames/f%05d.jpg -c:v libx264 -crf 17 -preset medium -pix_fmt yuv420p \
  "/out/$NAME.mp4"
echo "영상: $OUT_HOST/$NAME.mp4"
