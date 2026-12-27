#!/usr/bin/env python3
"""테이블 키오스크 장면: 키오스크 노드(table_kiosk)를 띄우고, 손님처럼 테이블 화면 요청을 보내 화면 상태로 완료를 판정한다.

하네스 장면 스크립트 자리(params scene_script)에 그대로 들어간다 - demo_scene.py와 같은 인자를 받는다:

    python3 /repo/tools/harness/kiosk_scene.py /repo/tools/harness/tasks/kiosk_smoke.yaml \\
        --stations <stations_restaurant.yaml> --map-origin "[0.0, 0.0, 0.0]" --num-robots 5 --out <run_dir>/scene.json

손님이 보는 것과 같은 길만 쓴다: /kiosk/requests(JSON)를 보내고 /kiosk/status(JSON)를 받는다. 관제 토픽에 직접 작업을
넣지 않는다 - 주문이 키오스크 노드 → 관제 배정 → 로봇 배달 → 키오스크 화면 '완료'까지 가는지 보는 장면이다.

장면 파일:
    cook_s: 0                  # 매장 조리 시간 (키오스크 노드 cook_s로 넘긴다). 비우면 0 (시뮬레이션에는 조리 없음, K6)
    requests:
      - {at_s: 0, table: t05, kind: order, stalls: [stall_1, stall_4]}   # at_s: 키오스크가 서버를 찾은 뒤 (시뮬레이션 s)
      - {at_s: 2, table: t11, kind: collect}
      - {at_s: 4, table: t05, kind: staff}
    handoff:                   # 사람이 끝냈다는 신호 (로봇 amr_bt handoff_confirm을 켠 판). 없으면 안 낸다
      seed: 1
      guest: {unloading: [10, 10], loading: [16, 16]} # 손님: 키오스크 '받았어요'(배달)·'보내기'(회수) 버튼, 걸리는 s [최소, 최대]
      staff: {loading: [12, 12], unloading: [11, 11]} # 매장 직원 싣기·퇴식구 직원 내리기 (가짜, /fleet/handoff_done 직접)

시연 장면 파일(demo_scene.py 형식, steps)도 받는다: 배달(매장 → 테이블)은 그 테이블의 키오스크 주문, 회수(테이블 → 퇴식구)는
회수 요청이 된다. 조리 시간만큼 먼저 주문해 로봇이 작업을 받는 때가 원래 장면과 같게 한다 (가장 이른 주문이 0초보다 앞이면
모두 그만큼 늦춘다). 조건은 after.delay_s·gap_s만 받는다. t0 단계 첫 작업이 관제에 나가는 때 /demo/t0을 찍는다.
회수의 퇴식구는 키오스크가 가장 가까운 곳으로 고른다 (장면 파일 dropoff와 다를 수 있다).

가짜 직원·손님 (handoff): 월드의 직원·손님이 신호를 내기 전까지 시험용이다 (계약_주고받기.md). 직원은 /fleet/task_status에서
매장 싣기(loading, 픽업이 stall_*)·퇴식구 내리기(unloading, 하역이 return_*)를 보면 범위 안 무작위 시간 뒤 신호를 낸다.
손님은 /kiosk/status에서 내 품목이 손님 차례(handoff waiting)면 범위 안 무작위 시간 뒤 키오스크 handoff 요청을 보낸다.

scene.json: 요청 결과, 품목별 단계가 바뀐 시각(시뮬레이션 s, 키오스크가 서버를 찾은 때가 0), 사람 신호(handoffs: 누가·언제
·로봇이 그 단계를 떠난 때), 판정 (pass = 받은 주문·회수 품목이 모두 done, 손님 화면 단계가 뒤로 간 적 0, handoff를 켰으면
로봇이 신호 전에 그 단계를 떠난 적 0). 하네스가 멈출 때까지 계속 남긴다.
"""

from __future__ import annotations

import argparse
import json
import os
import random
import signal
import subprocess
import sys
import uuid
from pathlib import Path
from typing import Optional

import yaml

ROBOT_KINDS = ('order', 'collect')
STAGES = ('cooking', 'received', 'assigned', 'loading', 'coming', 'arrived', 'done')   # amr_fleet_manager/kiosk.py
DEFAULT_COOK_S = 0.0      # 시뮬레이션에는 조리 없음 (12/5 총괄 K6: 장면 작업이 나오는 순간 = 조리 끝)
STATE_IN_PROGRESS = 1     # amr_msgs/msg/TaskStatus.STATE_IN_PROGRESS


def steps_to_requests(steps: list, cook_s: float) -> tuple[list[dict], float]:
    """시연 장면 단계(demo_scene.py 형식) → 키오스크 요청 목록과 늦춘 시간 [s].

    배달은 at_s를 조리 시간만큼 당긴 주문, 회수는 그대로. after는 delay_s만 (앞 단계 마지막 작업 뒤 N s), gap_s는 단계 안 간격.
    t0 단계 첫 작업의 요청에 t0: true를 단다."""
    out, t = [], 0.0
    for step in steps:
        after = dict(step.get('after') or {})
        unknown = set(after) - {'delay_s'}
        if unknown:
            raise ValueError(f'{step.get("name")}: 키오스크 장면은 after.delay_s만 받는다 ({sorted(unknown)})')
        t += float(after.get('delay_s', 0.0))
        gap = float(step.get('gap_s', 0.0))
        for k, task in enumerate(step['tasks']):
            at = t + k * gap
            first_t0 = bool(step.get('t0')) and k == 0
            if task['type'] == 'delivery':
                req = {'at_s': at - cook_s, 'table': str(task['dropoff']), 'kind': 'order',
                       'stalls': [str(task['pickup'])], 'scene_task': str(task['id'])}
            elif task['type'] == 'collect':
                req = {'at_s': at, 'table': str(task['pickup']), 'kind': 'collect', 'scene_task': str(task['id'])}
            else:
                raise ValueError(f'{task["id"]}: 키오스크로 낼 수 없는 작업 종류 {task["type"]} (delivery·collect만)')
            if first_t0:
                req['t0'] = True
            out.append(req)
        if step['tasks']:
            t += (len(step['tasks']) - 1) * gap
    shift = max(0.0, -min((r['at_s'] for r in out), default=0.0))
    for r in out:
        r['at_s'] = round(r['at_s'] + shift, 3)
    return sorted(out, key=lambda r: r['at_s']), shift


def staff_phase(phase: str, pickup: str, dropoff: str) -> str:
    """이 단계가 직원 몫이면 그 자리 (매장 싣기·퇴식구 내리기), 아니면 빈 문자열."""
    if phase == 'loading' and pickup.startswith('stall_'):
        return pickup
    if phase == 'unloading' and dropoff.startswith('return_'):
        return dropoff
    return ''


def early_leaves(handoffs: list[dict]) -> int:
    """로봇이 사람 신호 전에 그 단계를 떠난 수 (handoff를 켠 판에서 0이어야 한다)."""
    return sum(1 for h in handoffs if h.get('left_at') is not None and h.get('signal_at') is not None
               and h['left_at'] < h['signal_at'])


def backward_steps(history: list) -> int:
    """[[t, stage, robot], ...]에서 손님 화면 단계가 뒤로 간 횟수 (failed는 따로 센다)."""
    ranks = [STAGES.index(h[1]) for h in history if h[1] in STAGES]
    return sum(1 for a, b in zip(ranks, ranks[1:]) if b < a)


def judge(requests: list[dict], results: dict, stages: dict, handoffs: Optional[list] = None) -> dict:
    """요청·결과·품목 단계 → 판정. 로봇 일(주문·회수)이 모두 accepted이고 그 품목이 모두 done이면 pass."""
    robot_reqs = [r for r in requests if r['kind'] in ROBOT_KINDS]
    accepted = [r for r in robot_reqs if results.get(r['request_id'], {}).get('code') == 'accepted']
    items = stages
    done = [t for t, s in items.items() if s['stage'] == 'done']
    failed = [t for t, s in items.items() if s['stage'] == 'failed']
    backward = sum(backward_steps(s['history']) for s in items.values())
    return {
        'requests': len(robot_reqs), 'accepted': len(accepted), 'items': len(items), 'done': len(done),
        'failed': len(failed), 'backward_steps': backward,
        'pass': (bool(robot_reqs) and len(accepted) == len(robot_reqs) and bool(items) and len(done) == len(items)
                 and backward == 0 and early_leaves(handoffs or []) == 0),
        'done_at_s': {t: s['history'][-1][0] for t, s in items.items() if s['stage'] == 'done'},
        'handoffs': len(handoffs or []), 'early_leaves': early_leaves(handoffs or []),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('scene')
    ap.add_argument('--stations', required=True)
    ap.add_argument('--map-origin', default='[0.0, 0.0, 0.0]')
    ap.add_argument('--num-robots', type=int, default=5)
    ap.add_argument('--set', action='append', default=[], help='demo_scene.py와 같은 인자 (쓰지 않는다)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--kiosk-file', default='kiosk_restaurant.yaml')
    args = ap.parse_args(argv)

    scene = yaml.safe_load(Path(args.scene).read_text(encoding='utf-8')) or {}
    cook_s = float(scene.get('cook_s', DEFAULT_COOK_S))
    shift = 0.0
    raw = scene.get('requests') or []
    if scene.get('steps'):
        raw, shift = steps_to_requests(scene['steps'], cook_s)
    requests = [dict(r, request_id=r.get('request_id') or f'scene_{i}_{uuid.uuid4().hex[:6]}')
                for i, r in enumerate(raw)]
    if not requests:
        raise SystemExit(f'{args.scene}: requests(또는 steps)가 비었다')
    handoff_cfg = scene.get('handoff') or {}
    rng = random.Random(int(handoff_cfg.get('seed', 1)))
    guest_ranges = dict(handoff_cfg.get('guest') or {})
    staff_ranges = dict(handoff_cfg.get('staff') or {})

    # 키오스크 노드는 시연 스택과 따로 띄운다 (식당 전체에 하나). 장면이 끝나면 같이 끈다
    kiosk = subprocess.Popen(
        ['ros2', 'launch', 'amr_fleet_manager', 'table_kiosk.launch.py', 'use_sim_time:=true',
         f'stations_file:={args.stations}', f'kiosk_file:={args.kiosk_file}',
         f'map_origin_in_world:={args.map_origin}', f'cook_s:={cook_s}'],
        start_new_session=True)

    def stop_kiosk(*_):
        if kiosk.poll() is None:
            # launch에만 보낸다 - 묶음 전체에 보내면 launch가 노드에 한 번 더 전달해 노드가 정리 중에 두 번 끊긴다
            kiosk.send_signal(signal.SIGINT)
            try:
                kiosk.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(kiosk.pid, signal.SIGKILL)

    import rclpy
    from amr_msgs.msg import FleetTaskTable, Task, TaskStatus
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Header, String

    rclpy.init()
    node = Node('kiosk_scene', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(String, '/kiosk/requests', reliable)
    handoff_pub = node.create_publisher(String, '/fleet/handoff_done', reliable)
    t0_pub = node.create_publisher(Header, '/demo/t0', reliable)
    state = {'t0': None, 'next': 0, 'results': {}, 'stages': {}, 'sent': [], 'dirty': True, 'demo_t0': None}
    stations: dict[str, tuple[str, str]] = {}          # task_id → (pickup, dropoff) (작업표)
    phase_of: dict[str, tuple[str, str]] = {}          # task_id → (로봇, 단계) 마지막 진행 보고
    handoffs: list[dict] = []                          # 사람 신호 기록 (scene.json)
    planned: list[tuple[float, str, dict]] = []        # (낼 시각, 'signal'|'request', 내용)
    done_keys: set = set()                             # (task_id, 로봇, 단계) 이미 계획함

    def now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def rel(t: float) -> float:
        return round(t - state['t0'], 1) if state['t0'] is not None else 0.0

    def pick(ranges: dict, phase: str) -> Optional[float]:
        lo_hi = ranges.get(phase)
        return None if not lo_hi else rng.uniform(float(lo_hi[0]), float(lo_hi[1]))

    def plan(task_id: str, robot: str, phase: str, by: str, station: str, delay: float, kind: str, body: dict):
        done_keys.add((task_id, robot, phase))
        rec = {'task_id': task_id, 'robot': robot, 'phase': phase, 'by': by, 'station': station,
               'at_phase': rel(now()), 'delay_s': round(delay, 1), 'signal_at': None, 'left_at': None}
        handoffs.append(rec)
        planned.append((now() + delay, kind, {'rec': rec, 'body': body}))
        state['dirty'] = True
        node.get_logger().info(f'{by} {station} {task_id} {phase} ({robot}): {delay:.1f} s 뒤 끝 신호')

    def on_status(msg: String):
        snap = json.loads(msg.data)
        t = now()
        if state['t0'] is None and snap.get('server'):
            if t <= 0:        # /clock 전
                return
            state['t0'] = t
            node.get_logger().info(f'키오스크가 관제 서버를 찾음 → 장면 0초 (sim {t:.1f})')
        for r in snap.get('results', []):
            if r.get('request_id') in {q['request_id'] for q in requests} and r['request_id'] not in state['results']:
                state['results'][r['request_id']] = r
                state['dirty'] = True
                node.get_logger().info(f'요청 결과 {r["request_id"]}: {r["code"]} {r.get("order_id", "")}')
        mine = {r.get('order_id') for r in state['results'].values() if r.get('order_id')}
        for table, view in snap.get('tables', {}).items():
            for order in view.get('orders', []):
                if order['order_id'] not in mine:
                    continue
                for it in order['items']:
                    s = state['stages'].setdefault(it['task_id'], {'table': table, 'kind': order['kind'],
                                                                     'name': it['name'], 'stage': None, 'history': []})
                    if it['stage'] != s['stage']:
                        s['stage'] = it['stage']
                        s['robot'] = it['robot']
                        s['history'].append([rel(t), it['stage'], it['robot']])
                        state['dirty'] = True
                        node.get_logger().info(f'{table} {it["name"]}: {it["stage"]} {it["robot"]} (t={rel(t)} s)')
                    # 손님 차례: 범위 안 시간 뒤 '받았어요'·'보내기'
                    phase = 'unloading' if order['kind'] == 'order' else 'loading'
                    if (guest_ranges and it.get('handoff') == 'waiting'
                            and (it['task_id'], it['robot'], phase) not in done_keys):
                        delay = pick(guest_ranges, phase)
                        if delay is not None:
                            plan(it['task_id'], it['robot'], phase, 'guest', table, delay, 'request',
                                 {'request_id': f'handoff_{uuid.uuid4().hex[:8]}', 'table': table, 'kind': 'handoff',
                                  'task_id': it['task_id']})

    def maybe_staff(key: str, robot: str, phase: str):
        """직원 몫 단계면 범위 안 시간 뒤 신호를 계획한다 (작업표가 늦게 와도 그때 다시 본다)."""
        if not staff_ranges or (key, robot, phase) in done_keys:
            return
        pickup, dropoff = stations.get(key, ('', ''))
        station = staff_phase(phase, pickup, dropoff)
        delay = pick(staff_ranges, phase) if station else None
        if delay is not None:
            plan(key, robot, phase, 'staff', station, delay, 'signal',
                 {'robot_id': robot, 'task_id': key, 'phase': phase, 'by': 'staff', 'station': station})

    def on_table(msg):
        for r in msg.records:
            new = r.task.task_id not in stations
            stations[r.task.task_id] = (r.task.pickup_station_id, r.task.dropoff_station_id)
            cur = phase_of.get(r.task.task_id)
            if new and cur is not None:
                maybe_staff(r.task.task_id, *cur)

    def on_task_status(msg):
        key = msg.task_id
        prev = phase_of.get(key)
        cur = (msg.robot_id, msg.phase if msg.state == STATE_IN_PROGRESS else f'end{msg.state}')
        if prev == cur:
            return
        phase_of[key] = cur
        t = rel(now())
        # 로봇이 사람 단계를 떠났다: 그 기록에 떠난 때를 적는다
        if prev is not None:
            for h in handoffs:
                if h['task_id'] == key and h['robot'] == prev[0] and h['phase'] == prev[1] and h['left_at'] is None:
                    h['left_at'] = t
                    state['dirty'] = True
        if msg.state == STATE_IN_PROGRESS:
            maybe_staff(key, msg.robot_id, msg.phase)

    def on_task_request(msg):
        # t0 단계 첫 주문의 작업이 관제에 나가는 때 (조리가 끝남) = 장면 0초 (/demo/t0)
        if state['demo_t0'] is not None:
            return
        for r in requests:
            if r.get('t0') and r['request_id'] in state['results']:
                oid = state['results'][r['request_id']].get('order_id')
                if oid and msg.task_id.startswith(f'kiosk_{r["table"]}_{oid}_'):
                    h = Header()
                    h.stamp = node.get_clock().now().to_msg()
                    h.frame_id = msg.task_id
                    t0_pub.publish(h)
                    state['demo_t0'] = rel(now())
                    state['dirty'] = True
                    node.get_logger().info(f'/demo/t0: {msg.task_id} (t={state["demo_t0"]} s)')

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/kiosk/status', on_status, latched)
    node.create_subscription(FleetTaskTable, '/fleet/task_table', on_table, reliable)
    node.create_subscription(TaskStatus, '/fleet/task_status', on_task_status, reliable)
    node.create_subscription(Task, '/fleet/task_requests', on_task_request, reliable)

    def tick():
        t = now()
        if state['t0'] is not None:
            while state['next'] < len(requests) and t - state['t0'] >= float(requests[state['next']].get('at_s', 0)):
                req = requests[state['next']]
                body = {k: req[k] for k in ('request_id', 'table', 'kind', 'stalls') if k in req}
                pub.publish(String(data=json.dumps(body)))
                state['sent'].append({'t': rel(t), **body, **({'scene_task': req['scene_task']}
                                                               if 'scene_task' in req else {})})
                state['next'] += 1
                state['dirty'] = True
                node.get_logger().info(f'손님 요청: {body}')
        for item in [p for p in planned if p[0] <= t]:
            planned.remove(item)
            _, kind, what = item
            if kind == 'signal':
                handoff_pub.publish(String(data=json.dumps(what['body'])))
            else:
                pub.publish(String(data=json.dumps(what['body'])))
            what['rec']['signal_at'] = rel(t)
            state['dirty'] = True
            node.get_logger().info(f'끝 신호: {what["rec"]["by"]} {what["rec"]["task_id"]} {what["rec"]["phase"]}')
        if state['dirty']:
            state['dirty'] = False
            verdict = judge(requests, state['results'], state['stages'], handoffs)
            out = {'scene': args.scene, 'cook_s': cook_s, 'shift_s': shift, 'demo_t0': state['demo_t0'],
                   'sent': state['sent'], 'results': list(state['results'].values()), 'items': state['stages'],
                   'handoffs': handoffs, 'verdict': verdict}
            Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding='utf-8')
            if verdict['pass'] and state['next'] == len(requests) and not state.get('passed_logged'):
                state['passed_logged'] = True
                node.get_logger().info(f'장면 통과: 품목 {verdict["done"]}/{verdict["items"]} 완료 {verdict["done_at_s"]}')

    node.create_timer(0.2, tick)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        stop_kiosk()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
