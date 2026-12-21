#!/usr/bin/env python3
"""문제 장면 재현: 장면 파일(scenes/<이름>.yaml) 하나를 짧은 Gazebo 실행으로 돌려 "그 장면이 이제 풀리나"를 판정한다.

전체 측정(restaurant_soak_mppi, 맥 28분)을 기다리지 않고 고칠 때마다 장면 하나를 3~5분에 본다. 하네스 시나리오
restaurant_scene.yaml이 아래 세 단계를 부른다 (실행은 scenes.py, README "문제 장면 재현"):

    prepare <scenes/x.yaml> --out <run_dir>/scene   로봇·손님 파일과 launch 인자 (stack 프로세스 맨 앞)
    drive <run_dir>/scene/scene.yaml --out <run_dir>  목표(Nav2 NavigateToPose 또는 관제 작업)를 보내고 지켜본다 (driver)
    judge <run_dir>                                 판정 → scene_result.json·.md (postprocess, mppi_metrics.json과 합친다)

장면 파일 (로봇은 적은 순서대로 amr_01, amr_02, …; 좌표는 식당 world = map):

    note: 무슨 사건인가 (원래 실행·로봇·시각)
    expect: pass            # 지금 코드에서 기대하는 판정. fail = 아직 못 고친 재현 장면 (고치면 pass로 바꾼다)
    time_limit_s: 60        # 시뮬레이션 상한 (목표를 다 끝내면 일찍 끝낸다)
    localization: amcl      # amcl(전체 측정과 같음) / ground_truth
    fleet: true             # 작업이 없어도 관제·BT를 띄운다 (fleet_peer_layer·대치 해소·구역 서버가 전체 측정과 같게). 기본 작업 있을 때만
    zones: zones_restaurant.yaml   # 구역 허가 파일 (fleet을 켠다). 이름만이면 amr_fleet_manager config/, '/'가 있으면 저장소 기준.
                                   # 없으면 전체 측정과 같은 zones_none (허가 없음)
    robots:
      - pose: [6.95, 4.3, 1.5708]
        goal: [6.9, 5.2, -1.5708]   # Nav2 목표. 없으면 그 자리에 서 있는 로봇(막는 역할)
        goal_at_s: 0                # 시작 뒤 이 시뮬 초에 보낸다
      # 관제 작업 하나: task: {pickup: stall_1, dropoff: L01} (관제·BT를 같이 띄운다. 가까운 로봇이 맡는다)
      # 스테이션 대신 자리 [x, y, yaw]도 된다 (도킹 없음): task: {pickup: [7.95, -1.8, 1.57], dropoff: [7.95, 4.3, 1.57]}
    guests:
      - pose: [7.2, 0.0]
        mode: fixed             # fixed(움직이지 않음) / stand(서 있다 로봇이 오면 비킴) / path(경로를 한 번 걷는다)
        path: [[7.2, 0.0], [7.2, -2.0]]   # path만
        speed: 0.6                         # path만 [m/s]
        trigger_within_m: 3.0              # path만: amr_01이 처음 자리에서 이 안에 오면 출발 (없으면 바로)
        leave: {after_s: 40, to: [[7.2, -1.0], [6.0, -1.0]], speed: 0.6, trigger_within_m: 2.5}
        # 알림에만 비키는 손님 (v3 3단계): on_announce: N이면 로봇 접근이 아니라 hear_m(기본 3 m) 안 로봇의 손님 알림
        # (<로봇>/announce)을 N번 들은 뒤 after_s(반응 시간) 지나 비킨다. 알림이 없으면 끝까지 안 비킨다
        # leave: {on_announce: 1, hear_m: 3.0, after_s: 1.5, to: [7.2, -1.0], speed: 0.6}
                                # fixed만: amr_01이 손님 trigger_within_m 안에 처음 온 뒤(없으면 시작부터) after_s 지나
                                # to(점 하나 또는 꺾은선)를 따라 걸어 비킨다. 이동 노드는 손대지 않고 장면 드라이버가 Gazebo set_pose로 옮긴다
    judge:                      # 빠진 키는 DEFAULT_JUDGE
      arrive_s: 45              # 목표를 보낸 뒤 이 안에 도착
      max_stuck_s: 15           # stuck_move_m만큼도 못 움직인 가장 긴 구간 (제자리 회전도 못 움직인 것). 정지 이유 기록이 없을 때만
      max_blocked_s: 15         # 정지 이유가 갇힘(RECOVERING·BLOCKED)에 있던 시간 합 (K1). 대기(WAIT_*)는 빼고 따로 적는다
      max_handoffs: 0           # 사다리 넘기기(BLOCKED로 들어감) 횟수
      max_zone_wait_s: 30       # 구역 허가를 기다린 시간 상한 (zone_client/state waiting·blocked 합). 없으면 기록만

갇힘 판정 (K1, 최종설계_로직_1203 U8·U17): 로봇마다 /<로봇>/stop_reason(amr_safety escape 노드의 정지 이유)을 기록해 갇힘 단계
(RECOVERING·BLOCKED) 시간 합과 넘기기 횟수로 본다. 손님·구역·로봇 대기는 갇힘이 아니라 따로 센다 (stop_reasons.py).
정지 이유 기록이 없는 옛 실행만 예전 "못 움직인 최장"(max_stuck_s)으로 판정한다 (값은 둘 다 기록).

판정 계산(ROS 없음)은 tests/test_scene.py가 본다. drive만 rclpy가 필요하다.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from mppi_metrics import point_body_gap  # noqa: E402
import stop_reasons  # noqa: E402

SCENES_DIR = HERE / 'scenes'
# 손님 몸 반지름 [m] (amr_gazebo obstacle_motion.BODY_RADIUS['customer'])
GUEST_RADIUS = 0.25
# 장면에서 뜻이 정해진 판정 기본값. 장면 파일 judge:가 덮어쓴다
DEFAULT_JUDGE = {
    'arrive_s': 60.0,           # 목표를 보낸 뒤 도착까지 [시뮬 s]
    'must_arrive': True,        # false면 도착은 기록만 (끝까지 막히는 장면: 대신 직원 호출·넘기기·간격으로 판정)
    'max_stuck_s': 15.0,        # 못 움직인 가장 긴 구간 [시뮬 s] (정지 이유 기록이 없는 옛 실행만 판정)
    'max_blocked_s': 15.0,      # 정지 이유 갇힘(RECOVERING·BLOCKED) 시간 합 [시뮬 s] (K1, 대기는 뺀다)
    'max_handoffs': 0,          # 사다리 넘기기 횟수 (정지 이유 BLOCKED로 들어간 수)
    'stuck_move_m': 0.25,       # 이만큼 움직여야 진행으로 본다 [m]
    'min_static_gap_m': 0.03,   # 정적 장애물과 몸 사이 최소 [m] (mppi_metrics static_gap, 정답 지도)
    'min_person_gap_m': 0.10,   # 손님 몸과 로봇 몸 사이 최소 [m]
    'min_robot_gap_m': 0.05,    # 로봇끼리 몸 사이 최소 [m]
    'max_static_stop_s': 0.0,   # 정적 장애물 때문에 안전 정지(CRITICAL)한 시간 [시뮬 s]
    'max_progress_fail': None,  # Nav2 "Failed to make progress" 횟수 상한 (None이면 안 봄)
    'max_zone_wait_s': None,    # 구역 허가 기다림 합 상한 [시뮬 s] (None이면 기록만)
    'staff_calls': None,        # 관제 직원 호출 수가 정확히 이만큼 (/fleet/events staff_call). None이면 기록만
    'max_fleet_requeues': None, # 관제 넘기기(20 s 판단 requeue) 수 상한. None이면 기록만
    'min_announces': None,      # 로봇이 낸 손님 알림 수 하한 (모든 로봇 합). None이면 기록만
}
# 구역 클라이언트 상태 중 "허가를 기다리며 선" 것 (amr_zone_client zone_client/state)
ZONE_WAIT_STATES = ('waiting', 'blocked')
MODES = ('fixed', 'stand', 'path')
# stand 손님이 제자리에서 오가는 길이 [m]. obstacle_motion REACH_TOLERANCE(0.15)의 2배보다 길어야 한다 (가운데서 두 점이 다 "닿음"이면 같은 고리)
STAND_SWAY_M = 0.4
# 탈출 노드(amr_safety escape_node: 탈출·진행 감시 사다리)가 stack.log에 남기는 줄: "[시각] [amr_01.….]: 탈출 …"
ESCAPE_LOG = re.compile(r'\[(\d+\.\d+)\] \[(amr_\d\d)\.[\w.]+\]: (탈출 .*)$')
# 움직이지 않는 손님: stand 패턴에 결코 안 오는 출발 신호를 걸면 신호 전까지 비키지도 않고 그 자리에 선다 (obstacle_motion)
NEVER = {'x': 1.0e6, 'y': 1.0e6, 'within_m': 0.1}
# 관제 작업 장면에서 서버 설정 (전체 측정 restaurant_soak_mppi와 같게, 단 장면을 흐트러뜨리는 충전·대기 복귀는 끈다)
FLEET_ARGS = [
    'stations_file:=stations_restaurant.yaml', 'bt_params_file:=amr_bt_battery_soak.yaml',
    'fleet_params_file:=fleet_manager_restaurant_traffic.yaml', 'charging:=false', 'idle_return_s:=0.0',
    'standing_radius_m:=0.0', 'zone_client:=true', 'zone_stop_margin_m:=1.0',
]
# 구역 허가 없음 (전체 측정 restaurant_soak_mppi와 같다)
ZONES_NONE = '/repo/experiments/restaurant_headon/zones_none.yaml'


def robot_name(i: int) -> str:
    return f'amr_{i + 1:02d}'


def _pose(value, n, what):
    if not isinstance(value, (list, tuple)) or len(value) not in (2, 3) or len(value) < n:
        raise ValueError(f'{what}는 [x, y] 또는 [x, y, yaw]여야 한다: {value!r}')
    return [float(v) for v in value] + [0.0] * (3 - len(value))


def load_scene(scene: dict, name: str = '') -> dict:
    """장면 사전 검사·기본값 채우기 → 정규화한 사전 (drive·judge가 같은 것을 읽게 scene.yaml로 남긴다)."""
    out = {'name': scene.get('name') or name, 'note': scene.get('note', ''), 'source': scene.get('source', {}),
           'expect': scene.get('expect', 'pass'), 'time_limit_s': float(scene.get('time_limit_s', 60.0)),
           'localization': scene.get('localization', 'amcl'),
           'tracking': bool(scene.get('tracking', True)), 'safety': bool(scene.get('safety', True)),
           'retry_on_abort': bool(scene.get('retry_on_abort', True))}
    if out['expect'] not in ('pass', 'fail'):
        raise ValueError(f"expect는 pass 또는 fail: {out['expect']!r}")
    if out['localization'] not in ('amcl', 'ground_truth'):
        raise ValueError(f"localization은 amcl 또는 ground_truth: {out['localization']!r}")
    robots = scene.get('robots') or []
    if not robots:
        raise ValueError('robots가 1대 이상 필요하다')
    out['robots'] = []
    for i, r in enumerate(robots):
        rr = {'name': robot_name(i), 'pose': _pose(r.get('pose'), 3, f'robots[{i}].pose'), 'note': r.get('note', '')}
        if 'goal' in r and 'task' in r:
            raise ValueError(f'robots[{i}]: goal과 task 중 하나만')
        if 'goal' in r:
            rr['goal'] = _pose(r['goal'], 2, f'robots[{i}].goal')
            rr['goal_at_s'] = float(r.get('goal_at_s', 0.0))
        if 'task' in r:
            t = r['task']
            if not isinstance(t, dict) or 'dropoff' not in t:
                raise ValueError(f'robots[{i}].task는 {{pickup, dropoff}} 사전: {t!r}')
            rr['task'] = {'type': t.get('type', 'delivery')}
            for key in ('pickup', 'dropoff'):
                v = t.get(key, '')
                if isinstance(v, (list, tuple)):
                    # 자리만 준 작업: 스테이션 이름이 없어 BT가 도킹을 건너뛴다 (DockWithRetry). 픽업을 그 로봇 출발 자리로
                    # 두면 가장 가까운 로봇 = 그 로봇이라 장면이 정한 로봇이 맡는다
                    rr['task'][key] = ''
                    rr['task'][f'{key}_pose'] = _pose(v, 3, f'robots[{i}].task.{key}')
                else:
                    rr['task'][key] = v
            rr['goal_at_s'] = float(r.get('goal_at_s', 0.0))
        out['robots'].append(rr)
    if not any('goal' in r or 'task' in r for r in out['robots']):
        raise ValueError('목표(goal 또는 task)를 가진 로봇이 하나는 있어야 한다')
    out['zones'] = scene.get('zones') or None
    has_task = any('task' in r for r in out['robots'])
    out['fleet'] = bool(scene.get('fleet', False)) or out['zones'] is not None or has_task
    if scene.get('fleet') is False and out['fleet']:
        raise ValueError('fleet: false인데 작업(task)이나 구역(zones)이 있다 (둘 다 관제가 필요하다)')
    out['guests'] = []
    for i, g in enumerate(scene.get('guests') or []):
        mode = g.get('mode', 'fixed')
        if mode not in MODES:
            raise ValueError(f'guests[{i}].mode는 {MODES} 중 하나: {mode!r}')
        gg = {'id': g.get('id') or f'scene_guest_{i + 1:02d}', 'pose': _pose(g.get('pose'), 2, f'guests[{i}].pose'),
              'mode': mode}
        if mode == 'path':
            path = g.get('path') or []
            if len(path) < 2:
                raise ValueError(f'guests[{i}]: path는 점 2개 이상')
            gg['path'] = [_pose(p, 2, f'guests[{i}].path')[:2] for p in path]
            gg['speed'] = float(g.get('speed', 0.6))
            if 'trigger_within_m' in g:
                gg['trigger_within_m'] = float(g['trigger_within_m'])
                gg['trigger_robot'] = g.get('trigger_robot', 'amr_01')
            # 로봇 앞에서 비키는 법 (obstacle_motion yield_on): patience(기본)·announce·never, stubborn_s면 그만큼 버틴 뒤 비킴
            if 'yield_on' in g:
                if g['yield_on'] not in ('patience', 'announce', 'never'):
                    raise ValueError(f"guests[{i}].yield_on은 patience·announce·never 중 하나: {g['yield_on']!r}")
                gg['yield_on'] = g['yield_on']
                if 'stubborn_s' in g:
                    gg['stubborn_s'] = float(g['stubborn_s'])
        if 'leave' in g:
            lv = g['leave']
            if mode != 'fixed':
                raise ValueError(f'guests[{i}]: leave는 fixed 손님만 (stand·path는 이동 노드가 움직인다)')
            if not isinstance(lv, dict) or 'after_s' not in lv or 'to' not in lv:
                raise ValueError(f'guests[{i}].leave는 {{after_s, to}} 사전: {lv!r}')
            to = lv['to'] if lv['to'] and isinstance(lv['to'][0], (list, tuple)) else [lv['to']]
            gg['leave'] = {'after_s': float(lv['after_s']),
                           'on_announce': int(lv.get('on_announce', 0)), 'hear_m': float(lv.get('hear_m', 3.0)),
                           'to': [_pose(q, 2, f'guests[{i}].leave.to')[:2] for q in to],
                           'speed': float(lv.get('speed', 0.6)), 'robot': lv.get('robot', 'amr_01')}
            if gg['leave']['on_announce'] < 0:
                raise ValueError(f'guests[{i}].leave.on_announce는 0 이상 (들어야 하는 알림 수, 0 = 안 씀)')
            if 'trigger_within_m' in lv:
                if gg['leave']['on_announce']:
                    raise ValueError(f'guests[{i}].leave: on_announce와 trigger_within_m 중 하나만')
                gg['leave']['trigger_within_m'] = float(lv['trigger_within_m'])
        out['guests'].append(gg)
    judge = dict(DEFAULT_JUDGE)
    unknown = set(scene.get('judge') or {}) - set(DEFAULT_JUDGE)
    if unknown:
        raise ValueError(f'judge에 모르는 키: {sorted(unknown)} (쓸 수 있는 키: {sorted(DEFAULT_JUDGE)})')
    judge.update(scene.get('judge') or {})
    out['judge'] = judge
    return out


def robots_yaml(scene: dict) -> dict:
    """system.launch.py robots_file 형식."""
    return {'robots': {r['name']: r['pose'] for r in scene['robots']}}


def guests_yaml(scene: dict) -> dict:
    """amr_gazebo 동적 장애물 파일 형식 (obstacle_motion)."""
    names = [r['name'] for r in scene['robots']]
    obstacles = []
    for g in scene['guests']:
        x, y, yaw = g['pose']
        spec = {'id': g['id'], 'type': 'customer', 'spawn': {'x': x, 'y': y, 'yaw': yaw},
                'yield_to_robots': names, 'yield_robot_size': [0.565, 0.537],
                'yield_patience_s': 3.0, 'yield_progress_m': 0.1}
        if g['mode'] == 'fixed':
            spec.update({'pattern': 'stand', 'speed_range_mps': [0.5, 0.5], 'waypoints': [{'x': x, 'y': y}] * 2,
                         'start_trigger': {'robot': names[0], **NEVER}})
        elif g['mode'] == 'stand':
            # 제자리에서 STAND_SWAY_M 오가며 선다. 두 점이 같으면 로봇이 안 보일 때 obstacle_motion 제자리 왕복이
            # 다음 목표를 끝없이 찾는다 (12/4 확인: 5 s 안에 안 끝남. fixed는 출발 신호 전이라 그 줄에 안 간다)
            spec.update({'pattern': 'stand', 'speed_range_mps': [0.15, 0.15],
                         'waypoints': [{'x': x, 'y': y}, {'x': x, 'y': y + STAND_SWAY_M}]})
        else:
            spec.update({'pattern': 'straight', 'once': True, 'speed_range_mps': [g['speed'], g['speed']],
                         'waypoints': [{'x': p[0], 'y': p[1]} for p in g['path']]})
            for key in ('yield_on', 'stubborn_s'):
                if key in g:
                    spec[key] = g[key]
            if 'trigger_within_m' in g:
                p0 = g['path'][0]
                spec['start_trigger'] = {'robot': g['trigger_robot'], 'x': p0[0], 'y': p0[1],
                                         'within_m': g['trigger_within_m']}
        obstacles.append(spec)
    return {'obstacles': obstacles}


def launch_args(scene: dict, out_dir: str, seed: int, map_yaml: str, spawn_interval_s: float = 3.0,
                extra: str = '') -> list:
    """system.launch.py 인자 (한 줄에 하나, 셸 따옴표 없이). extra: 공백으로 나눈 이름:=값을 맨 뒤에 더한다
    (같은 장면을 겉모습만 바꿔 돌릴 때: --set launch_extra='robot_status:=true look:=realistic')"""
    args = [
        f"num_robots:={len(scene['robots'])}", 'nav2:=true', f"localization:={scene['localization']}",
        f"tracking:={str(scene['tracking']).lower()}", f"safety:={str(scene['safety']).lower()}",
        'world:=restaurant.sdf', 'body:=serving', f'seed:={seed}', 'gui:=false', 'enable_camera:=false',
        f'robots_file:={out_dir}/robots.yaml', f'map:={map_yaml}', 'map_origin_in_world:=[0.0, 0.0, 0.0]',
        'nav2_composition:=true', f'spawn_interval_s:={spawn_interval_s:g}',
    ]
    if scene['fleet']:
        args += ['fleet:=true', 'bt:=true', f'assignments_csv:={out_dir}/assignments.csv',
                 f'epoch_file:={out_dir}/epoch'] + FLEET_ARGS + [f"zones_file:={scene.get('zones_file') or ZONES_NONE}"]
    else:
        # 관제·BT 없이 Nav2 목표만: 서버·장애 주입기·BT 노드가 빠져 CPU가 준다
        args += ['fleet:=false', 'bt:=false']
    if scene['guests']:
        args += ['dynamic_obstacles:=true', f'dynamic_obstacles_file:={out_dir}/guests.yaml',
                 'guest_keep_away_m:=1.2', 'guest_avoid_peers:=true', f'guest_map:={map_yaml}']
    else:
        args += ['dynamic_obstacles:=false']
    for item in extra.split():
        if ':=' not in item:
            raise ValueError(f'launch_extra는 이름:=값: {item!r}')
        args.append(item)
    return args


def resolve_zones(scene: dict, repo: Path, config_dir: str) -> None:
    """zones 이름 → 컨테이너 안 절대 경로 (scene['zones_file']). 이름만이면 config_dir, '/'가 있으면 repo 기준."""
    z = scene.get('zones')
    if not z:
        return
    path = Path(z) if os.path.isabs(z) else (repo / z if '/' in z else Path(config_dir) / z)
    if not path.exists():
        raise ValueError(f'구역 파일이 없다: {path}')
    scene['zones_file'] = str(path)


def along(points, s):
    """꺾은선 points를 따라 처음부터 s [m] 간 자리 → (x, y, 진행 방향, 끝에 닿았나)."""
    yaw = 0.0
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1e-9:
            continue
        yaw = math.atan2(y1 - y0, x1 - x0)
        if s <= seg:
            return x0 + (x1 - x0) * s / seg, y0 + (y1 - y0) * s / seg, yaw, False
        s -= seg
    return points[-1][0], points[-1][1], yaw, True


def zone_wait(events, end_t):
    """zone_client/state 기록 [(t, state)] → 허가를 기다린 시간 합 [s]과 처음 기다리기 시작한 시각."""
    total, first = 0.0, None
    for k, (t, state) in enumerate(events):
        if state not in ZONE_WAIT_STATES:
            continue
        nxt = events[k + 1][0] if k + 1 < len(events) else end_t
        if nxt is None:
            continue
        total += max(0.0, nxt - t)
        first = t if first is None else first
    return round(total, 1), first


def resolve_tasks(scene: dict, stations: dict) -> None:
    """관제 작업의 스테이션 이름 → 자세 (drive가 Task 메시지에 담는다). 모르는 이름이면 ValueError."""
    for r in scene['robots']:
        t = r.get('task')
        if not t:
            continue
        for key in ('pickup', 'dropoff'):
            if t.get(f'{key}_pose') is not None and not t[key]:
                continue   # 자리로 준 작업 (load_scene)
            if t[key] and t[key] not in stations:
                raise ValueError(f'{r["name"]}: 스테이션 파일에 없는 {key} {t[key]!r}')
            t[f'{key}_pose'] = [float(v) for v in stations[t[key]]] if t[key] else None


# ---------------- 판정 (ROS 없음) ----------------

def stuck_spans(series, move_m):
    """[(t, x, y)] → 위치가 기준점에서 move_m 안에 머문 구간 [(시작, 끝)]. 기준점은 move_m을 넘으면 그 자리로 옮긴다.
    제자리 회전은 못 움직인 것이다 (12/3 integ1: 대기 자리 앞에서 방향만 맞추다 섬)."""
    spans = []
    if not series:
        return spans
    t0, ax, ay = series[0]
    last = t0
    for t, x, y in series[1:]:
        if math.hypot(x - ax, y - ay) > move_m:
            spans.append((t0, last))
            t0, ax, ay = t, x, y
        last = t
    spans.append((t0, last))
    return spans


def person_gap(robot_series, guest_series):
    """로봇 몸 사각형과 손님 몸(원) 사이 최소 [m] (같은 시각 표본끼리, 0.25 s 안). {'min', 't', 'guest'} 또는 None."""
    best = None
    for gid, gs in guest_series.items():
        j = 0
        for t, x, y, yaw in robot_series:
            while j + 1 < len(gs) and gs[j + 1][0] <= t:
                j += 1
            if not gs or abs(gs[j][0] - t) > 0.25:
                continue
            g = max(0.0, point_body_gap(gs[j][1], gs[j][2], x, y, yaw) - GUEST_RADIUS)
            if best is None or g < best['min']:
                best = {'min': g, 't': t, 'guest': gid}
    return best


def escape_events(lines, limit=30):
    """stack.log 줄들 → [{'robot', 't_wall', 'text'}] (탈출 노드 줄, 앞에서 limit개). 사다리 어느 단계에서 풀렸는지 본다."""
    out = []
    for line in lines:
        m = ESCAPE_LOG.search(line.rstrip())
        if m:
            out.append({'robot': m.group(2), 't_wall': float(m.group(1)), 'text': m.group(3)})
            if len(out) >= limit:
                break
    return out


def judge(scene: dict, drive: dict, metrics: dict | None, escapes=None) -> dict:
    """drive 기록(scene_drive.json) + mppi_metrics.json → 로봇별 숫자·검사·통과 여부."""
    j = scene['judge']
    checks, robots = [], {}

    def check(name, value, limit, ok):
        checks.append({'name': name, 'value': value, 'limit': limit, 'ok': bool(ok)})

    m_robots = (metrics or {}).get('robots', {})
    m_stops = ((metrics or {}).get('stops') or {}).get('robots', {})
    guests = {gid: s for gid, s in drive.get('guests', {}).items()}
    for r in scene['robots']:
        rid = r['name']
        gt = drive.get('gt', {}).get(rid, [])
        goal = drive.get('goals', {}).get(rid)
        info = {'has_goal': goal is not None}
        if goal is not None:
            sent, done = goal.get('sent_t'), goal.get('arrived_t')
            info['arrive_s'] = None if (sent is None or done is None) else round(done - sent, 1)
            info['aborts'] = goal.get('aborts', 0)
            end = done if done is not None else drive.get('end_t')
            moving = [(t, x, y) for t, x, y, _ in gt if sent is not None and sent <= t <= (end or t)]
            spans = stuck_spans(moving, j['stuck_move_m'])
            longest = max(spans, key=lambda s: s[1] - s[0]) if spans else None
            info['stuck_s'] = round(longest[1] - longest[0], 1) if longest else None
            info['stuck_at'] = None
            if longest:
                at = next(((x, y) for t, x, y in moving if t >= longest[0]), None)
                info['stuck_at'] = [round(at[0], 2), round(at[1], 2)] if at else None
                info['stuck_from_t'] = round(longest[0], 1)
            if j['must_arrive']:
                check(f'{rid} 도착', info['arrive_s'], j['arrive_s'],
                      info['arrive_s'] is not None and info['arrive_s'] <= j['arrive_s'])
            k = stop_reasons.k1(drive.get('stop_reason', {}).get(rid), end, sent)
            info['k1'] = k
            if k is not None:
                check(f'{rid} 갇힘(정지 이유 복구·넘김 합)', k['stuck_s'], j['max_blocked_s'],
                      k['stuck_s'] <= j['max_blocked_s'])
                check(f'{rid} 넘기기', k['handoffs'], j['max_handoffs'], k['handoffs'] <= j['max_handoffs'])
            else:     # 정지 이유 기록이 없는 옛 실행
                check(f'{rid} 갇힘(못 움직인 최장)', info['stuck_s'], j['max_stuck_s'],
                      info['stuck_s'] is not None and info['stuck_s'] <= j['max_stuck_s'])
        pg = person_gap(gt, guests) if guests else None
        info['person_gap'] = pg
        if pg is not None:
            check(f'{rid} 손님 간격', round(pg['min'], 3), j['min_person_gap_m'], pg['min'] >= j['min_person_gap_m'])
        sg = (m_robots.get(rid) or {}).get('static_gap')
        info['static_gap'] = sg
        if sg is not None:
            check(f'{rid} 정적 간격', round(sg['min'], 3), j['min_static_gap_m'], sg['min'] >= j['min_static_gap_m'])
        st = m_stops.get(rid) or {}
        by = st.get('by_cause', {})
        info['critical_s'] = round(st.get('critical_time', 0.0), 1)
        info['critical_by_cause'] = {k: round(v['time'], 1) for k, v in by.items()}
        info['progress_fail'] = st.get('progress_fail', 0)
        info['recovery'] = st.get('recovery', {})
        static_stop = by.get('static', {}).get('time', 0.0)
        if goal is not None:
            check(f'{rid} 정적 정지', round(static_stop, 1), j['max_static_stop_s'], static_stop <= j['max_static_stop_s'])
            if j['max_progress_fail'] is not None:
                check(f'{rid} 진행 실패', info['progress_fail'], j['max_progress_fail'],
                      info['progress_fail'] <= j['max_progress_fail'])
        zev = drive.get('zone', {}).get(rid)
        if zev is not None:
            info['zone_wait_s'], info['zone_wait_from_t'] = zone_wait(zev, drive.get('end_t'))
            info['zone_states'] = sorted({s for _, s in zev})
            if j['max_zone_wait_s'] is not None and goal is not None:
                check(f'{rid} 구역 기다림', info['zone_wait_s'], j['max_zone_wait_s'],
                      info['zone_wait_s'] <= j['max_zone_wait_s'])
        robots[rid] = info
    # 관제 예외 관리 (/fleet/events)와 손님 알림 (<로봇>/announce)
    fev = drive.get('fleet_events') or []
    fleet = {'staff_calls': sum(1 for e in fev if e.get('event') == 'staff_call' and e.get('action') == 'call'),
             'requeues': sum(1 for e in fev if e.get('event') == 'decide' and e.get('action') == 'requeue'),
             'events': [f"{e.get('t', 0):g} {e.get('robot')} {e.get('event')}/{e.get('action')} {e.get('detail', '')}"
                        for e in fev]} if 'fleet_events' in drive else None
    announces = {rid: len(v) for rid, v in (drive.get('announce') or {}).items()}
    if fleet is not None:
        if j['staff_calls'] is not None:
            check('관제 직원 호출', fleet['staff_calls'], j['staff_calls'], fleet['staff_calls'] == j['staff_calls'])
        if j['max_fleet_requeues'] is not None:
            check('관제 넘기기', fleet['requeues'], j['max_fleet_requeues'],
                  fleet['requeues'] <= j['max_fleet_requeues'])
    elif j['staff_calls'] is not None or j['max_fleet_requeues'] is not None:
        check('관제 사건 기록 있음', None, None, False)
    if j['min_announces'] is not None:
        total = sum(announces.values())
        check('손님 알림', total, j['min_announces'], total >= j['min_announces'])
    gaps = (metrics or {}).get('robot_gaps') or {}
    robot_gap = None
    if gaps:
        pair, g = min(gaps.items(), key=lambda kv: kv[1]['min'])
        robot_gap = {'pair': pair, 'min': round(g['min'], 3)}
        check(f'로봇끼리 간격 {pair}', round(g['min'], 3), j['min_robot_gap_m'], g['min'] >= j['min_robot_gap_m'])
    if metrics is None:
        check('mppi_metrics 있음', None, None, False)
    passed = all(c['ok'] for c in checks)
    return {'scene': scene['name'], 'passed': passed, 'expect': scene['expect'],
            'as_expected': passed == (scene['expect'] == 'pass'), 'checks': checks, 'robots': robots,
            'sim_s': drive.get('sim_s'), 'ended_by': drive.get('ended_by'), 'escape': list(escapes or []),
            'robot_gap': robot_gap, 'guest_events': drive.get('guest_events', []), 'fleet': fleet,
            'announces': announces}


def result_md(res: dict) -> str:
    def f(v):
        return '-' if v is None else (f'{v:g}' if isinstance(v, (int, float)) else str(v))
    lines = [f"# 장면 {res['scene']}: {'통과' if res['passed'] else '실패'} (기대 {res['expect']}, "
             f"{'기대대로' if res['as_expected'] else '기대와 다름'})", '',
             f"시뮬 {f(res.get('sim_s'))} s, 끝난 까닭: {res.get('ended_by')}", '', '검사 | 값 | 기준 | 결과', '--|--|--|--']
    for c in res['checks']:
        lines.append(f"{c['name']} | {f(c['value'])} | {f(c['limit'])} | {'O' if c['ok'] else 'X'}")
    lines += ['', '로봇 | 도착 s | 갇힘 s (복구·넘김 합, 최장) | 대기 s (이유별) | 넘기기 | 못 움직인 최장 s (자리) | '
              '안전 정지 s (원인) | 진행 실패 | 복구 | 손님 간격 | 구역 기다림 s']
    for rid, r in res['robots'].items():
        cause = ', '.join(f'{k} {v:g}' for k, v in r['critical_by_cause'].items()) or '-'
        rec = ', '.join(f'{k} {v}' for k, v in r['recovery'].items()) or '-'
        pg = r['person_gap']
        k = r.get('k1')
        if k is None:
            stuck, wait, handoffs = '-', '-', '-'
        else:
            stuck = f"{f(k['stuck_s'])} ({f(k['stuck_longest_s'])})"
            by = ', '.join(f'{n[5:].lower()} {v:g}' for n, v in k['wait_by_reason'].items())
            wait = f"{f(k['wait_s'])}" + (f' ({by})' if by else '')
            handoffs = k['handoffs']
        lines.append(f"{rid} | {f(r.get('arrive_s'))} | {stuck} | {wait} | {handoffs} | "
                     f"{f(r.get('stuck_s'))} ({f(r.get('stuck_at'))}) | "
                     f"{f(r['critical_s'])} ({cause}) | {r['progress_fail']} | {rec} | "
                     f"{'-' if pg is None else round(pg['min'], 2)} | {f(r.get('zone_wait_s'))}")
    if res.get('robot_gap'):
        lines += ['', f"로봇끼리 최소 간격 {res['robot_gap']['min']:g} m ({res['robot_gap']['pair']})"]
    if res.get('guest_events'):
        moves = ', '.join(f"{e['guest']} {e['event']} {e['t']:g}" for e in res['guest_events'])
        lines += ['', f'손님 움직임 (시뮬 s): {moves}']
    if res.get('announces'):
        lines += ['', '손님 알림 수: ' + ', '.join(f'{r} {n}' for r, n in res['announces'].items())]
    if res.get('fleet'):
        fl = res['fleet']
        lines += ['', f"관제 예외 관리: 직원 호출 {fl['staff_calls']}, 넘기기 {fl['requeues']}"]
        lines += [f'  {e}' for e in fl['events']]
    if res.get('escape'):
        t0 = res['escape'][0]['t_wall']
        lines += ['', '탈출 노드 (진행 감시 사다리) 줄, 첫 줄부터 벽시계 s:']
        lines += [f"  +{e['t_wall'] - t0:.1f} {e['robot']} {e['text']}" for e in res['escape']]
    return '\n'.join(lines) + '\n'


# ---------------- 명령 ----------------

def _read_yaml(path):
    import yaml
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


def _write_yaml(path, data):
    import yaml
    Path(path).write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding='utf-8')


def cmd_prepare(a):
    from ament_index_python.packages import get_package_share_directory
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    scene = load_scene(_read_yaml(a.scene), Path(a.scene).stem)
    map_yaml = a.map or os.path.join(get_package_share_directory('amr_mapping'), 'maps', 'restaurant_gt.yaml')
    if scene['fleet']:
        config_dir = os.path.join(get_package_share_directory('amr_fleet_manager'), 'config')
        stations = _read_yaml(os.path.join(config_dir, 'stations_restaurant.yaml'))['stations']
        resolve_tasks(scene, stations)
        resolve_zones(scene, HERE.parents[1], config_dir)
    _write_yaml(out / 'scene.yaml', scene)
    _write_yaml(out / 'robots.yaml', robots_yaml(scene))
    if scene['guests']:
        _write_yaml(out / 'guests.yaml', guests_yaml(scene))
    (out / 'launch_args.txt').write_text('\n'.join(launch_args(scene, str(out), a.seed, map_yaml, a.spawn_interval_s,
                                                                 a.launch_extra))
                                         + '\n', encoding='utf-8')
    (out / 'num_robots').write_text(f"{len(scene['robots'])}\n", encoding='utf-8')
    print(f"장면 {scene['name']}: 로봇 {len(scene['robots'])}대, 손님 {len(scene['guests'])}명, "
          f"{'관제' if scene['fleet'] else '관제 없음'}, 구역 {scene.get('zones') or '없음'}, "
          f"상한 {scene['time_limit_s']:g} s", flush=True)


def cmd_judge(a):
    run_dir = Path(a.run_dir)
    scene = _read_yaml(run_dir / 'scene' / 'scene.yaml')
    drive = json.loads((run_dir / 'scene_drive.json').read_text(encoding='utf-8'))
    mpath = run_dir / 'mppi_metrics.json'
    metrics = json.loads(mpath.read_text(encoding='utf-8')) if mpath.exists() else None
    log = run_dir / 'logs' / 'stack.log'
    escapes = escape_events(log.open(encoding='utf-8', errors='replace')) if log.exists() else []
    res = judge(scene, drive, metrics, escapes)
    (run_dir / 'scene_result.json').write_text(json.dumps(res, ensure_ascii=False, indent=2), encoding='utf-8')
    md = result_md(res)
    (run_dir / 'scene_result.md').write_text(md, encoding='utf-8')
    print(md)


def cmd_drive(a):
    from scene_drive import drive   # rclpy가 필요한 부분은 따로 (단위 테스트가 ROS 없이 이 파일을 읽게)
    scene = _read_yaml(a.scene)
    rec = drive(scene)
    Path(a.out, 'scene_drive.json').write_text(json.dumps(rec), encoding='utf-8')
    print(f"끝: {rec['ended_by']}, 시뮬 {rec['sim_s']:.1f} s", file=sys.stderr, flush=True)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('prepare')
    p.add_argument('scene')
    p.add_argument('--out', required=True)
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--map', default=None, help='기본 amr_mapping restaurant_gt.yaml')
    p.add_argument('--spawn-interval-s', type=float, default=3.0)
    p.add_argument('--launch-extra', default='', help='system.launch.py에 더할 이름:=값 (공백 구분)')
    p.set_defaults(fn=cmd_prepare)
    p = sub.add_parser('drive')
    p.add_argument('scene', help='prepare가 쓴 scene.yaml')
    p.add_argument('--out', required=True)
    p.set_defaults(fn=cmd_drive)
    p = sub.add_parser('judge')
    p.add_argument('run_dir')
    p.set_defaults(fn=cmd_judge)
    a = ap.parse_args(argv)
    t0 = time.monotonic()
    a.fn(a)
    if a.cmd != 'drive':
        print(f'({a.cmd} {time.monotonic() - t0:.1f} s)', file=sys.stderr)


if __name__ == '__main__':
    main()
