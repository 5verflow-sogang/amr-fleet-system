#!/usr/bin/env python3
"""문제 장면 재현 실행기: 장면(scenes/<이름>.yaml) 하나 또는 전부를 한 컨테이너에서 연달아 돌리고 통과/실패 표를 낸다.

    tools/harness/scenes.py                          # 모든 장면
    tools/harness/scenes.py wait1_goal_angle s1_corridor_stuck
    tools/harness/scenes.py --skip-build wait1_goal_angle   # 코드를 안 바꿨으면 빌드를 건너뛴다 (지난 빌드 볼륨)

호스트(맥)에서 부르면 docker_run.sh로 컨테이너를 띄워 그 안에서 자기를 다시 부른다(--in-container). 빌드 결과는 이름 있는
docker 볼륨(amr-scene-ws-<worktree>)에 남겨 다음 실행은 바뀐 패키지만 빌드한다. Gazebo는 맥에서 한 번에 하나라 다른
하네스 컨테이너가 돌고 있으면 멈춘다 (--force로 무시).
장면마다 run.py restaurant_scene -n 1 --label <장면> --set scene=<장면>을 부른다. 결과: tools/harness/results/
restaurant_scene-<장면>_<시각>_00/scene_result.md, 전체 표는 results/scenes_<시각>.md.
호스트 쪽은 표준 라이브러리만 쓴다 (맥 python에 yaml이 없다).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SCENES = HERE / 'scenes'
RESULTS = HERE / 'results'
IMAGE_HINT = 'amr-fleet-system'


def all_scenes():
    return sorted(p.stem for p in SCENES.glob('*.yaml'))


def run_dir(stamp, scene):
    return RESULTS / f'restaurant_scene-{scene}_{stamp}_00'


def row(scene, d: Path, wall_s):
    """장면 하나의 표 줄 사전 (결과 폴더에서)."""
    res, meta = {}, {}
    if (d / 'scene_result.json').exists():
        res = json.loads((d / 'scene_result.json').read_text(encoding='utf-8'))
    if (d / 'meta.json').exists():
        meta = json.loads((d / 'meta.json').read_text(encoding='utf-8'))
    heroes = {rid: r for rid, r in res.get('robots', {}).items() if r.get('has_goal')}
    failed = [c['name'] for c in res.get('checks', []) if not c['ok']]
    return {
        'scene': scene, 'verdict': ('통과' if res['passed'] else '실패') if res else f"오류({meta.get('outcome', '?')})",
        'expect': res.get('expect', '?'), 'as_expected': res.get('as_expected'),
        'arrive_s': {k: v.get('arrive_s') for k, v in heroes.items()},
        'stuck_s': {k: v.get('stuck_s') for k, v in heroes.items()},
        'critical_s': {k: v.get('critical_s') for k, v in heroes.items()},
        'progress_fail': {k: v.get('progress_fail') for k, v in heroes.items()},
        'zone_wait_s': {k: v.get('zone_wait_s') for k, v in heroes.items() if v.get('zone_wait_s') is not None},
        'robot_gap': (res.get('robot_gap') or {}).get('min'),
        'failed': failed, 'sim_s': res.get('sim_s'), 'rtf': meta.get('real_time_factor'),
        'ready_s': max((meta.get('ready_s') or {}).values(), default=None), 'wall_s': wall_s, 'dir': d.name,
    }


def table(rows):
    def f(v):
        if v is None:
            return '-'
        if isinstance(v, dict):
            return ' '.join(f'{f(x)}' for x in v.values()) or '-'
        return f'{v:.1f}' if isinstance(v, float) else str(v)
    lines = ['장면 | 판정 | 기대 | 도착 s | 못 움직인 최장 s | 안전 정지 s | 진행 실패 | 로봇 간격 m | 구역 기다림 s '
             '| 실패한 검사 | 시뮬 s | RTF | 기동 s | 벽시계 s',
             '--|--|--|--|--|--|--|--|--|--|--|--|--|--']
    for r in rows:
        mark = '' if r['as_expected'] in (True, None) else ' (!)'
        lines.append(f"{r['scene']} | {r['verdict']}{mark} | {r['expect']} | {f(r['arrive_s'])} | {f(r['stuck_s'])} | "
                     f"{f(r['critical_s'])} | {f(r['progress_fail'])} | {f(r.get('robot_gap'))} | "
                     f"{f(r.get('zone_wait_s'))} | "
                     f"{', '.join(r['failed']) or '-'} | "
                     f"{f(r['sim_s'])} | {f(r['rtf'])} | {f(r['ready_s'])} | {f(r['wall_s'])}")
    lines.append('')
    lines.append('(!) = 기대(장면 파일 expect)와 다름. expect: fail은 아직 못 고친 재현 장면 - 고쳐서 통과하면 pass로 바꾼다')
    return '\n'.join(lines)


def in_container(a):
    stamp = a.stamp or time.strftime('%Y%m%d-%H%M%S')
    rows = []
    for scene in a.scenes:
        t0 = time.monotonic()
        cmd = [sys.executable, str(HERE / 'run.py'), 'restaurant_scene', '-n', '1', '--label', scene,
               '--set', f'scene={scene}', '--stamp', stamp, '--max-attempts', '2']
        print(f'=== 장면 {scene} ===', flush=True)
        subprocess.run(cmd, check=False)
        d = run_dir(stamp, scene)
        rows.append(row(scene, d, round(time.monotonic() - t0, 1)))
        if (d / 'scene_result.md').exists():
            print((d / 'scene_result.md').read_text(encoding='utf-8'), flush=True)
    text = table(rows)
    out = RESULTS / f'scenes_{stamp}.md'
    out.write_text(f'# 문제 장면 재현 {stamp}\n\n{text}\n', encoding='utf-8')
    print(text)
    print(f'표: {out.relative_to(REPO)}')
    return 0 if all(r['as_expected'] for r in rows) else 1


def other_harness_containers():
    """Gazebo(ign gazebo)가 도는 프로젝트 이미지 컨테이너. 빈 채로 떠 있는 컨테이너(sleep 등)는 세지 않는다.
    안을 못 들여다보면 도는 것으로 본다."""
    out = subprocess.run(['docker', 'ps', '--format', '{{.Names}} {{.Image}}'], capture_output=True, text=True).stdout
    busy = []
    for line in out.splitlines():
        if IMAGE_HINT not in line:
            continue
        name = line.split()[0]
        ps = subprocess.run(['docker', 'exec', name, 'ps', '-eo', 'args'], capture_output=True, text=True)
        if ps.returncode != 0 or 'ign gazebo' in ps.stdout or 'gz sim' in ps.stdout:
            busy.append(line)
    return busy


def on_host(a):
    busy = other_harness_containers()
    if busy and not a.force:
        print('다른 하네스 컨테이너가 돌고 있다 (Gazebo는 맥에서 한 번에 하나). 끝난 뒤 다시, 또는 --force:', file=sys.stderr)
        for line in busy:
            print(f'  {line}', file=sys.stderr)
        return 2
    env = dict(os.environ)
    env['HARNESS_ENTRY'] = 'scenes.py'
    env.setdefault('HARNESS_PACKAGES', 'amr_bringup')
    env.setdefault('HARNESS_WS_VOLUME', 'amr-scene-ws-' + hashlib.sha1(str(REPO).encode()).hexdigest()[:8])
    if a.skip_build:
        env['HARNESS_SKIP_BUILD'] = '1'
    stamp = time.strftime('%Y%m%d-%H%M%S')
    t0 = time.monotonic()
    code = subprocess.run([str(HERE / 'docker_run.sh'), '--in-container', '--stamp', stamp, *a.scenes],
                          env=env).returncode
    print(f'전체 벽시계 {time.monotonic() - t0:.0f} s (빌드·컨테이너 포함), 빌드 볼륨 {env["HARNESS_WS_VOLUME"]}')
    return code


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('scenes', nargs='*', help='장면 이름 (scenes/<이름>.yaml). 없으면 전부')
    ap.add_argument('--skip-build', action='store_true', help='지난 빌드를 그대로 쓴다 (코드를 안 바꿨을 때)')
    ap.add_argument('--force', action='store_true', help='다른 하네스 컨테이너가 돌아도 띄운다')
    ap.add_argument('--in-container', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--stamp', default=None, help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    unknown = [s for s in a.scenes if s not in all_scenes()]
    if unknown:
        ap.error(f'없는 장면: {unknown} (있는 것: {all_scenes()})')
    a.scenes = a.scenes or all_scenes()
    return in_container(a) if a.in_container else on_host(a)


if __name__ == '__main__':
    sys.exit(main())
