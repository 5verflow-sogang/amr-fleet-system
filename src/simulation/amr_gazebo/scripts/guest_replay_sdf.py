#!/usr/bin/env python3
"""재생 월드에 붙일 손님 SDF 조각: 손님마다 보이지 않는 몸 모델 + 걷기·서기·앉기 actor.

    python3 guest_replay_sdf.py <gt_poses.jsonl> > guests_actor.sdf.part     # 손님(crowd_·routine_·party_) 전부
    python3 guest_replay_sdf.py --ids routine_01 crowd_03 > part
    python3 guest_replay_sdf.py <gt_poses.jsonl> --guests <판 손님 파일.yaml>   # 섞은 손님: 파일의 look으로 같은 몸

재생 월드 복사본의 </world> 바로 앞에 넣고, 원래 손님 모델(dynamic_customer, 보이는 메시)은 빼거나 이름을 바꾼다
(몸 모델 이름 = 손님 id라서 같은 이름이 둘이면 안 된다). 필요한 것:
- 모델 경로에 models/guest_actor (IGN_GAZEBO_RESOURCE_PATH, colcon 설치하면 share/amr_gazebo/models)
- 시스템 플러그인 경로에 libamr_guest_actor.so (IGN_GAZEBO_SYSTEM_PLUGIN_PATH, 설치하면 install/amr_gazebo/lib)
- 재생 도구는 손님 몸을 set_pose_vector로 x, y, z(앉음 -0.03), yaw로 옮긴다 (scripts/guest_replay_track.py 출력)
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from amr_gazebo.guest_actor_sdf import replay_guest_elements  # noqa: E402

CUSTOMER = ('crowd_', 'routine_', 'party_')     # party_ = 시연 3 앉은 일행 (12/5 빠지던 것)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('gt_poses', nargs='?')
    ap.add_argument('--ids', nargs='*')
    ap.add_argument('--guests', help='판에 쓴 손님 파일 (dynamic_obstacles yaml). look이 있는 손님은 그 몸으로')
    a = ap.parse_args()
    looks = {}
    if a.guests:
        import yaml
        with open(a.guests, encoding='utf-8') as f:
            looks = {o['id']: o['look'] for o in yaml.safe_load(f)['obstacles'] if o.get('look')}
    if a.ids:
        ids = a.ids
    elif a.gt_poses:
        with open(a.gt_poses) as f:
            ids = sorted(g for g in json.loads(f.readline())['guests'] if g.startswith(CUSTOMER))
    else:
        ap.error('gt_poses 또는 --ids')
    print('<!-- 손님 actor (amr_gazebo scripts/guest_replay_sdf.py) -->')
    for g in ids:
        print(replay_guest_elements(g, look=looks.get(g)))


if __name__ == '__main__':
    main()
