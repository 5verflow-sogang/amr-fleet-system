#!/bin/bash
# 컨테이너 안 (replay_video.sh가 부른다): bag 풀기 → 재생 월드 → Gazebo(멈춤, 화면 없이) + 다리 → drive.py
# 인자: <판 폴더> <출력 폴더> <drive.py 인자...>
set -eo pipefail
RUN=$1; OUT=$2; shift 2
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
SHARE=$(ros2 pkg prefix amr_gazebo)/share/amr_gazebo
export IGN_GAZEBO_RESOURCE_PATH=$SHARE/models:${IGN_GAZEBO_RESOURCE_PATH}
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$(ros2 pkg prefix amr_gazebo)/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH}
export IGN_IP=127.0.0.1                    # 컨테이너 안 ign service 응답이 사라지지 않게 (11/20 키트)
export IGN_PARTITION=replay_$$             # 다른 컨테이너 Gazebo와 안 섞이게
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((40 + RANDOM % 50))}
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"

EV=""
if [ -d "$RUN/rosbag" ]; then
  python3 "$HERE/bag_dump.py" "$RUN/rosbag" "$OUT/events.jsonl" | tee "$OUT/events_info.json"
  EV="--events $OUT/events.jsonl"
else
  echo "경고: $RUN/rosbag 없음 — 상태 표시·주고받기 없이 자세만 재생" >&2
fi
python3 "$HERE/make_world.py" "$RUN" "$OUT/replay_world.sdf" ${MAKE_WORLD_ARGS} | tee "$OUT/world_info.json"

ign gazebo -s -v 3 --headless-rendering "$OUT/replay_world.sdf" > "$OUT/gz.log" 2>&1 &
GZ=$!
ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock \
  /replay/cam@sensor_msgs/msg/Image[ignition.msgs.Image --ros-args -r /clock:=/replay/clock > "$OUT/bridge.log" 2>&1 &
BR=$!
trap 'kill $BR $GZ 2>/dev/null; wait $GZ 2>/dev/null || true' EXIT
python3 "$HERE/drive.py" --gt "$RUN/gt_poses.jsonl" $EV --out "$OUT/frames" --world-info "$OUT/world_info.json" "$@" 2>&1 | tee "$OUT/drive.log"
# 판정 관문: 플러그인이 실제로 떴나 (없으면 그 영상은 판과 다르다)
grep -a -c "표시 붙임" "$OUT/gz.log" | sed 's/^/상태 표시 로봇 수: /' || true
grep -a -c "\[FleetHandoff\] amr_" "$OUT/gz.log" | sed 's/^/주고받기 시작 줄: /' || true
