#!/usr/bin/env python3
"""테이블 키오스크 장면: 키오스크 노드(table_kiosk)를 띄우고, 손님처럼 테이블 화면 요청을 보내 화면 상태로 완료를 판정한다.

하네스 장면 스크립트 자리(params scene_script)에 그대로 들어간다 - demo_scene.py와 같은 인자를 받는다:

    python3 /repo/tools/harness/kiosk_scene.py /repo/tools/harness/tasks/kiosk_smoke.yaml \\
        --stations <stations_restaurant.yaml> --map-origin "[0.0, 0.0, 0.0]" --num-robots 5 --out <run_dir>/scene.json

손님이 보는 것과 같은 길만 쓴다: /kiosk/requests(JSON)를 보내고 /kiosk/status(JSON)를 받는다. 관제 토픽에 직접 작업을
넣지 않는다 - 주문이 키오스크 노드 → 관제 배정 → 로봇 배달 → 키오스크 화면 '완료'까지 가는지 보는 장면이다.

장면 파일:
    requests:
      - {at_s: 0, table: t05, kind: order, stalls: [stall_1, stall_4]}   # at_s: 키오스크가 서버를 찾은 뒤 (시뮬레이션 s)
      - {at_s: 2, table: t11, kind: collect}
      - {at_s: 4, table: t05, kind: staff}

scene.json: 요청 결과, 품목별 단계가 바뀐 시각(시뮬레이션 s, 키오스크가 서버를 찾은 때가 0), 판정
(pass = 받은 주문·회수 품목이 모두 done, 손님 화면 단계가 뒤로 간 적 0). 하네스가 멈출 때까지 계속 남긴다.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import uuid
from pathlib import Path

import yaml

ROBOT_KINDS = ('order', 'collect')
STAGES = ('received', 'assigned', 'loading', 'coming', 'arrived', 'done')   # amr_fleet_manager/kiosk.py


def backward_steps(history: list) -> int:
    """[[t, stage, robot], ...]에서 손님 화면 단계가 뒤로 간 횟수 (failed는 따로 센다)."""
    ranks = [STAGES.index(h[1]) for h in history if h[1] in STAGES]
    return sum(1 for a, b in zip(ranks, ranks[1:]) if b < a)


def judge(requests: list[dict], results: dict, stages: dict) -> dict:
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
                 and backward == 0),
        'done_at_s': {t: s['history'][-1][0] for t, s in items.items() if s['stage'] == 'done'},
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
    requests = [dict(r, request_id=r.get('request_id') or f'scene_{i}_{uuid.uuid4().hex[:6]}')
                for i, r in enumerate(scene.get('requests') or [])]
    if not requests:
        raise SystemExit(f'{args.scene}: requests가 비었다')

    # 키오스크 노드는 시연 스택과 따로 띄운다 (식당 전체에 하나). 장면이 끝나면 같이 끈다
    kiosk = subprocess.Popen(
        ['ros2', 'launch', 'amr_fleet_manager', 'table_kiosk.launch.py', 'use_sim_time:=true',
         f'stations_file:={args.stations}', f'kiosk_file:={args.kiosk_file}',
         f'map_origin_in_world:={args.map_origin}'],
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
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = Node('kiosk_scene', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    pub = node.create_publisher(String, '/kiosk/requests', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    state = {'t0': None, 'next': 0, 'results': {}, 'stages': {}, 'sent': [], 'server_seen': False, 'dirty': True}

    def now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def rel(t: float) -> float:
        return round(t - state['t0'], 1) if state['t0'] is not None else 0.0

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

    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/kiosk/status', on_status, latched)

    def tick():
        if state['t0'] is not None:
            while state['next'] < len(requests) and now() - state['t0'] >= float(requests[state['next']].get('at_s', 0)):
                req = requests[state['next']]
                body = {k: req[k] for k in ('request_id', 'table', 'kind', 'stalls') if k in req}
                pub.publish(String(data=json.dumps(body)))
                state['sent'].append({'t': rel(now()), **body})
                state['next'] += 1
                state['dirty'] = True
                node.get_logger().info(f'손님 요청: {body}')
        if state['dirty']:
            state['dirty'] = False
            verdict = judge(requests, state['results'], state['stages'])
            out = {'scene': args.scene, 'sent': state['sent'], 'results': list(state['results'].values()),
                   'items': state['stages'], 'verdict': verdict}
            Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding='utf-8')
            if verdict['pass'] and state['next'] == len(requests) and not state.get('passed_logged'):
                state['passed_logged'] = True
                node.get_logger().info(f'장면 통과: 품목 {verdict["done"]}/{verdict["items"]} 완료 {verdict["done_at_s"]}')

    node.create_timer(0.5, tick)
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
