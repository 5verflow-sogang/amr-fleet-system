#!/usr/bin/env python3
"""운용 판 고장 넣기 (12/5 식당 운용 설계 B단계, restaurant_ops_faults 시나리오).

4시간 판이 0번이나 1번 밟을 복구 길을 1시간 판에서 일부러 한 번씩 밟는다. 시뮬레이션 시각에 차례로:
  unreachable  못 가는 주문 하나를 넣는다 (진짜 주문을 본떠 픽업 자리만 지도 밖으로) → 간격 재시도·직원 1번
  nav2_hang    짐 실은 로봇의 nav2_container를 SIGSTOP (풀지 않는다) → 굳음 감시가 끊고 respawn이 다시 띄워야 함
  nav2_kill    짐 실은 로봇의 nav2_container를 SIGKILL → respawn
  bt_kill      짐 실은 로봇의 amr_bt를 SIGKILL → respawn, 관제가 '이미 실음'으로 같은 로봇에게 다시 냄
짐 실은 로봇 = 배송·회수 작업에서 loading을 보고한 뒤 지금 IN_PROGRESS + move_to_dropoff인 로봇 (LoadedTracker, 없으면 기다린다).
한 줄씩 {out}에 JSON으로 남긴다: 판정(같은 task_id에 싣기 두 번 = 음식 두 번, 로봇이 다시 일을 받았나)은 이 시각을 기준으로 본다.
"""

import argparse
import json
import os
import signal
import time

# 고장 이름 → (잡을 프로세스 이름, 신호). unreachable은 프로세스가 아니다
FAULTS = {
    'nav2_hang': ('nav2_container', signal.SIGSTOP),
    'nav2_kill': ('nav2_container', signal.SIGKILL),
    'bt_kill': ('amr_bt', signal.SIGKILL),
}
DEFAULT_PLAN = 'unreachable@600,nav2_hang@900,nav2_kill@1800,bt_kill@2700'


def parse_plan(text: str) -> list[tuple[str, float]]:
    """'이름@시각,…' → [(이름, 시뮬 초)] 시각 순."""
    out = []
    for item in filter(None, (s.strip() for s in text.split(','))):
        name, at = item.split('@')
        if name != 'unreachable' and name not in FAULTS:
            raise ValueError(f'모르는 고장: {name} (가능: unreachable, {", ".join(FAULTS)})')
        out.append((name, float(at)))
    return sorted(out, key=lambda x: x[1])


def cmdline_matches(argv: list[str], node: str, ns: str) -> bool:
    """ROS 프로세스 명령줄이 그 노드·네임스페이스인가 (launch가 '-r __node:=X -r __ns:=/amr_01'로 넘긴다).
    __node가 없으면 실행 파일 이름(amr_bt 등)으로 본다."""
    if f'__ns:={ns}' not in argv:           # 낱말 그대로 (/amr_01이 /amr_011에 섞이지 않게)
        return False
    if f'__node:={node}' in argv:
        return True
    return any(os.path.basename(a) == node or os.path.basename(a) == f'{node}_node' for a in argv[:2])


def find_pids(node: str, ns: str, proc: str = '/proc') -> list[int]:
    pids = []
    for entry in os.listdir(proc):
        if not entry.isdigit():
            continue
        try:
            with open(os.path.join(proc, entry, 'cmdline'), 'rb') as f:
                argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
        except OSError:
            continue
        if argv and cmdline_matches(argv, node, ns):
            pids.append(int(entry))
    return pids


IN_PROGRESS = 1
CARGO_TYPES = (0, 3)                                   # Task.TYPE_DELIVERY, TYPE_COLLECT: 싣고 나르는 작업만


class LoadedTracker:
    """지금 짐을 실은 채 나르는 로봇을 가린다 (12/5 새 눈: 충전·복귀도 move_to_dropoff를 보고해 빈 로봇이 골라졌다).
    실었다 = 배송·회수 작업이고, 같은 (작업, 로봇)이 loading을 보고한 뒤 지금 IN_PROGRESS + move_to_dropoff."""

    def __init__(self):
        self.types: dict[str, int] = {}
        self.now: dict[str, tuple[str, int, str]] = {}      # robot → (task_id, state, phase)
        self.loaded_pairs: set[tuple[str, str]] = set()

    def note_request(self, task_id: str, task_type: int) -> None:
        self.types.setdefault(task_id, task_type)

    def note_status(self, robot_id: str, task_id: str, state: int, phase: str) -> None:
        self.now[robot_id] = (task_id, state, phase)
        if state == IN_PROGRESS and phase == 'loading':
            self.loaded_pairs.add((task_id, robot_id))

    def task_of(self, robot_id: str) -> str:
        return self.now.get(robot_id, ('', 0, ''))[0]

    def loaded_robots(self) -> list[str]:
        return sorted(r for r, (t, st, ph) in self.now.items()
                      if st == IN_PROGRESS and ph == 'move_to_dropoff' and self.types.get(t) in CARGO_TYPES
                      and (t, r) in self.loaded_pairs)


def unreachable_copy(task, task_id: str):
    """진짜 주문을 본떠 픽업 자리만 지도 밖(+100 m)으로 옮긴 주문. 픽업 전에 실패를 되풀이한다."""
    task.task_id = task_id
    task.pickup_station_id = 'ops_fault_unreachable'
    task.pickup_pose.position.x += 100.0
    return task


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--out', required=True)
    ap.add_argument('--plan', default=DEFAULT_PLAN)
    args = ap.parse_args()
    plan = parse_plan(args.plan)

    import copy

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    from amr_msgs.msg import Task, TaskStatus

    rclpy.init()
    node = Node('ops_faults', parameter_overrides=[Parameter('use_sim_time', value=True)])
    qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
    tracker = LoadedTracker()
    sample: list = []

    def on_request(m):
        tracker.note_request(m.task_id, m.task_type)
        if not sample and m.task_type == Task.TYPE_DELIVERY:
            sample.append(m)

    node.create_subscription(TaskStatus, '/fleet/task_status',
                             lambda m: tracker.note_status(m.robot_id, m.task_id, m.state, m.phase), qos)
    node.create_subscription(Task, '/fleet/task_requests', on_request, qos)
    pub = node.create_publisher(Task, '/fleet/task_requests', qos)
    used: set[str] = set()

    def log(**kw):
        kw['sim_s'] = round(node.get_clock().now().nanoseconds / 1e9, 2)
        kw['wall'] = time.time()
        with open(args.out, 'a') as f:
            f.write(json.dumps(kw, ensure_ascii=False) + '\n')
        node.get_logger().warn(f'고장 넣기: {kw}')

    for name, at in plan:
        while rclpy.ok() and node.get_clock().now().nanoseconds / 1e9 < at:
            rclpy.spin_once(node, timeout_sec=0.5)
        if name == 'unreachable':
            while rclpy.ok() and not sample:
                rclpy.spin_once(node, timeout_sec=0.5)
            t = unreachable_copy(copy.deepcopy(sample[0]), 'ops_fault_unreachable_1')
            t.created_time = node.get_clock().now().to_msg()
            pub.publish(t)
            log(fault=name, task_id=t.task_id)
            continue
        target, sig = FAULTS[name]
        while rclpy.ok():
            # 짐 실은 로봇 하나 (앞 고장에 쓴 로봇은 빼서 고장이 겹치지 않게)
            loaded = [r for r in tracker.loaded_robots() if r not in used]
            if loaded:
                break
            rclpy.spin_once(node, timeout_sec=0.5)
        rid = loaded[0]
        used.add(rid)
        task_id = tracker.task_of(rid)
        pids = find_pids(target, f'/{rid}')
        for pid in pids:
            try:
                os.kill(pid, sig)
            except OSError as e:
                log(fault=name, robot=rid, pid=pid, error=str(e))
        log(fault=name, robot=rid, task_id=task_id, task_type=tracker.types.get(task_id), loaded_seen=True,
            target=target, pids=pids, signal=sig.name)
    log(fault='plan_done')
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=1.0)


if __name__ == '__main__':
    main()
