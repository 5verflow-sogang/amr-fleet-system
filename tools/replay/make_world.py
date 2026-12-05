#!/usr/bin/env python3
"""판 기록 재생 월드: 판과 같은 월드 생성(amr_gazebo realism_world) + 기록대로 옮길 로봇(static, 센서 없음)·손님(몸 + actor)
+ 로봇 위 상태 표시. Gazebo 컨테이너 안에서 replay_video.sh가 부른다 (xacro·ign sdf 필요).

    python3 make_world.py <판 폴더> <출력 sdf> [--realism handoff,staff,kiosk] [--look realistic] [--robot-status true]

설정은 판 폴더 meta.json params(realism·look·robot_status·world)를 먼저 읽고, 인자로 덮어쓴다.
- 직원 몸·그릇은 주고받기 플러그인(amr_fleet_handoff_system)이 재생한 /fleet/task_status로 판과 같이 움직인다 (같은 해시 시각표).
- 손님 몸은 재생 도구가 gt대로 옮긴다 (손 뻗기·앉기 = 몸 z, 판 기록 그대로).
"""
import argparse
import glob
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from replay_lib import load_gt, static_robot  # noqa: E402

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from amr_gazebo import handoff_story, realism_world  # noqa: E402
from amr_gazebo.guest_actor_sdf import replay_guest_elements  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))


def run_params(run_dir):
    p = os.path.join(run_dir, 'meta.json')
    if not os.path.exists(p):
        return {}
    with open(p, encoding='utf-8') as f:
        return json.load(f).get('params', {})


def robot_model(name, look, x, y, yaw, z):
    desc = get_package_share_directory('amr_description')
    urdf = subprocess.run(['xacro', f'{desc}/urdf/amr.urdf.xacro', f'namespace:={name}', 'body:=serving', f'look:={look}',
                           'enable_camera:=false'], capture_output=True, text=True, check=True).stdout
    path = f'/tmp/replay_{name}.urdf'
    with open(path, 'w') as f:
        f.write(urdf)
    sdf = subprocess.run(['ign', 'sdf', '-p', path], capture_output=True, text=True, check=True).stdout
    return static_robot(sdf, name, (x, y, z, 0.0, 0.0, yaw))


def status_model():
    share = get_package_share_directory('amr_gazebo')
    return ('<model name="robot_status_display"><static>true</static><link name="link"/>'
            '<plugin filename="amr_robot_status" name="amr_gazebo::RobotStatusDisplay">'
            f'<config>{share}/config/robot_status_display.yaml</config>'
            f'<textures>{share}/models/robot_status/materials/textures</textures></plugin></model>')


def stations_file():
    hits = glob.glob(os.path.join(REPO, 'src', '**', 'amr_fleet_manager', 'config', 'stations_restaurant.yaml'), recursive=True)
    if not hits:
        raise SystemExit('stations_restaurant.yaml을 저장소에서 못 찾았다')
    return hits[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('out')
    ap.add_argument('--realism')
    ap.add_argument('--look')
    ap.add_argument('--robot-status')
    a = ap.parse_args()
    p = run_params(a.run_dir)
    realism = a.realism if a.realism is not None else p.get('realism', 'off')
    look = a.look or p.get('look', 'classic')
    status = (a.robot_status or str(p.get('robot_status', 'false'))).lower() == 'true'
    world = p.get('world', 'restaurant.sdf')
    # 손님 겉모습은 actor만 되살린다 (gt 손님 = 장애물 노드가 옮긴 모든 몸). mesh 손님·따로 띄운 직원 파일이 있던 판은 다르게 보인다
    if p.get('guest_look', 'actor') != 'actor':
        raise SystemExit(f"판 guest_look={p.get('guest_look')} — 재생은 actor 손님만 (판과 다르게 보인다)")
    if p.get('staff', 'none') not in ('none', ''):
        raise SystemExit(f"판 staff={p.get('staff')} — 장애물 직원 파일이 있던 판은 재생이 직원을 손님 actor로 그린다")

    with open(os.path.join(a.run_dir, 'gt_poses.jsonl')) as f:
        robots, guests, t0, _ = load_gt(f)
    names = sorted(robots)
    src = open(os.path.join(get_package_share_directory('amr_gazebo'), 'worlds', world), encoding='utf-8').read()
    opts = realism_world.parse(realism)
    opts.pop('follow', None)          # 판의 따라가기 카메라는 재생에 필요 없다 (그리는 값만 든다)
    stations = handoff_story.load_stations(stations_file()) if {'handoff', 'kiosk'} & set(opts) else None
    src = realism_world.build(src, opts, names, stations)
    # 재생은 걸음을 직접 세며 돌린다: 실시간 비율 제한을 풀어 multi_step이 벽시계만큼 자지 않게
    src = re.sub(r'<real_time_factor>[^<]*</real_time_factor>', '<real_time_factor>0</real_time_factor>', src)
    world_name = re.search(r'<world\s+name="([^"]+)"', src).group(1)

    add = ['<!-- 판 기록 재생 (tools/replay/make_world.py) -->']
    for r in names:
        x, y, yaw, z = robots[r].at(t0)
        add.append(robot_model(r, look, x, y, yaw, z))
    for g in sorted(guests):
        add.append(replay_guest_elements(g))
    if status:
        add.append(status_model())
    src = src.replace('</world>', '\n'.join(add) + '\n  </world>', 1)
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write(src)
    print(json.dumps({'world': a.out, 'world_name': world_name, 'realism': realism, 'look': look, 'robot_status': status, 'robots': names,
                      'guests': len(guests), 't0': t0}, ensure_ascii=False))


if __name__ == '__main__':
    main()
