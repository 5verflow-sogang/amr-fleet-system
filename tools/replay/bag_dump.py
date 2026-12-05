#!/usr/bin/env python3
"""판 rosbag → 다시 낼 관제 메시지 목록 (시뮬레이션 시각 순). ROS 컨테이너 안에서 replay_video.sh가 부른다.

    python3 bag_dump.py <판 폴더>/rosbag <출력 events.jsonl>

줄마다 {"t": 판 시뮬레이션 시각, "topic", "type", "cdr": 직렬화한 메시지 hex}. bag은 받은 벽시계 시각으로 남으므로
bag 안 /clock 표본으로 시뮬레이션 시각에 맞춘다 (replay_lib.ClockMap). 다시 낼 토픽 = replay_lib.REPLAY_TOPICS.
"""
import json
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from replay_lib import REPLAY_TOPICS, ClockMap  # noqa: E402


def main():
    bag, out = sys.argv[1], sys.argv[2]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    clock, keep = [], []
    while reader.has_next():
        topic, data, wall = reader.read_next()
        if topic == '/clock':
            c = deserialize_message(data, Clock).clock
            clock.append((wall, c.sec + c.nanosec * 1e-9))
        elif REPLAY_TOPICS.match(topic):
            keep.append((wall, topic, data))
    cm = ClockMap(clock)
    counts = {}
    with open(out, 'w') as f:
        for wall, topic, data in keep:
            f.write(json.dumps({'t': round(cm.sim(wall), 4), 'topic': topic, 'type': types[topic], 'cdr': data.hex()}) + '\n')
            counts[topic] = counts.get(topic, 0) + 1
    span = (clock[0][1], clock[-1][1]) if clock else (None, None)
    print(json.dumps({'events': len(keep), 'clock': len(clock), 'sim_span': span, 'topics': counts}, ensure_ascii=False))
    missing = [t for t in ('/fleet/task_status', '/fleet/robot_states') if t not in counts]
    if missing:
        print(f'경고: bag에 {missing} 없음 — 상태 표시·주고받기가 판과 같이 움직이지 않는다', file=sys.stderr)


if __name__ == '__main__':
    main()
