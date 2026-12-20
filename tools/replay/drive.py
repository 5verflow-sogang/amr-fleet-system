#!/usr/bin/env python3
"""판 기록 재생 촬영의 운전수: 멈춘 재생 월드를 한 걸음씩 돌리며 로봇·손님을 gt대로 놓고, 관제 메시지를 판 시각에 다시 내고,
촬영 구간에서는 카메라 사진을 한 장씩 받는다. Gazebo 컨테이너 안에서 replay_video.sh(inside.sh)가 부른다.

    python3 drive.py --gt gt_poses.jsonl --events events.jsonl --out frames/ --start 120 --end 150 \
        --cam 1 2 2.2 --look 3 2 0.8 --fov 60 --size 1920x1080 --fps 30

- 재생 월드 0초 = 판 시각 --from (기본 gt 첫 시각). 촬영 앞부분(--from ~ --start)은 카메라 없이 --ffwd 간격으로 빨리 돌린다:
  주고받기 플러그인의 그릇(쟁반 위에 있나)·상태 표시의 상태가 판 처음부터 쌓인 메시지로 정해지기 때문이다.
- 걸음마다: 자세 놓기(set_pose_vector) → 그 시각까지 메시지 내기 → 반복 n번(multi_step) → (촬영) 그 시각 사진 받기.
- 사진은 frames/f00000.jpg…, stamps.tsv에 (번호, 판 시각, 사진 시뮬레이션 시각).
"""
import argparse
import importlib
import json
import math
import os
import re
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from replay_lib import (camera_model, face_seated, load_gt, look_at, pose_vector, seat_yaws, steps_to,  # noqa: E402
                        times)

CAM_TOPIC = '/replay/cam'
CLOCK_TOPIC = '/replay/clock'


def msg_class(type_name):
    pkg, _, name = type_name.split('/')
    return getattr(importlib.import_module(f'{pkg}.msg'), name)


class Driver:
    def __init__(self, a):
        self.a = a
        info = json.load(open(a.world_info)) if a.world_info else {}
        self.world = info.get('world_name', a.world)
        self.handoff = 'handoff' in str(info.get('realism', ''))
        self.status = bool(info.get('robot_status', False))
        with open(a.gt) as f:
            self.robots, self.guests, self.gt0, self.gt1 = load_gt(f)
        if a.seat_face:
            self.face_seated(a.seat_places)
        self.events = []
        if a.events and os.path.exists(a.events):
            with open(a.events) as f:
                self.events = [json.loads(line) for line in f if line.strip()]
        self.ev_i = 0
        self.origin = a.t_from if a.t_from is not None else self.gt0
        if self.origin > self.gt0 + 1e-6:
            # 그 앞 메시지는 버린다 (한꺼번에 내면 지난 주고받기 대본이 지금 자리에서 다시 시작한다). 그릇·상태가 판과 다를 수 있다
            self.events = [e for e in self.events if e['t'] >= self.origin]
            print(f'경고: --from {self.origin:.1f} > 기록 처음 {self.gt0:.1f} — 그 앞 작업의 그릇·상태 표시는 없다', file=sys.stderr)
        self.done = 0                               # 재생 월드가 돈 반복 수
        rclpy.init()
        self.node = Node('replay_driver')
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.pubs = {}
        for ev in self.events:
            if ev['topic'] not in self.pubs:
                cls = msg_class(ev['type'])
                self.pubs[ev['topic']] = (self.node.create_publisher(cls, ev['topic'], qos), cls)
        self.sim = -1.0
        # Gazebo는 반복마다(1 kHz) 시각을 낸다 — 밀린 시각을 쌓지 않게 최신 하나만 받는다 (12/5 첫 시험: 신뢰성 깊이 10으로 받다가
        # 빨리 돌리기가 시뮬 20 s당 86 → 278 s로 점점 느려졌다)
        from rclpy.qos import HistoryPolicy
        self.node.create_subscription(Clock, CLOCK_TOPIC,
                                      lambda m: setattr(self, 'sim', m.clock.sec + m.clock.nanosec * 1e-9),
                                      QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                                 reliability=ReliabilityPolicy.BEST_EFFORT))
        self.img = None
        self.node.create_subscription(Image, CAM_TOPIC, lambda m: setattr(self, 'img', m),
                                      QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))

    # ------------------------------------------------------------ Gazebo
    def ign(self, service, reqtype, req, timeout=5000):
        r = subprocess.run(['ign', 'service', '-s', f'/world/{self.world}/{service}', '--reqtype', reqtype,
                            '--reptype', 'ignition.msgs.Boolean', '--timeout', str(timeout), '--req', req],
                           capture_output=True, text=True)
        return 'true' in r.stdout

    def face_seated(self, path):
        """앉은 손님이 테이블을 보게 (replay_lib.face_seated). 판 기록은 그대로 두고 재생만 바꾼다."""
        if not path:
            try:
                from ament_index_python.packages import get_package_share_directory
                path = os.path.join(get_package_share_directory('amr_gazebo'), 'config', 'guest_routines_restaurant_demo3.yaml')
            except Exception:              # noqa: BLE001 — 패키지가 없으면 끈다
                return
        if not os.path.exists(path):
            print(f'경고: {path} 없음 — 앉은 손님 방향 고치기 끔', file=sys.stderr)
            return
        import yaml
        fix = seat_yaws(yaml.safe_load(open(path)))
        n = {g: face_seated(self.guests[g], *fix[g]) for g in fix if g in self.guests}
        print(f'앉은 손님 방향: {sum(1 for v in n.values() if v)}/{len(fix)}명, 표본 {sum(n.values())} ({os.path.basename(path)})')

    def spin(self, sec=0.0):
        end = time.time() + sec
        while True:
            rclpy.spin_once(self.node, timeout_sec=0.005)
            if time.time() >= end:
                return

    def wait(self, cond, timeout, what):
        end = time.time() + timeout
        while not cond():
            if time.time() > end:
                raise SystemExit(f'{what}: {timeout:.0f} s 안에 안 됨')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def step(self, n):
        if n <= 0:
            return
        if not any(self.ign('control', 'ignition.msgs.WorldControl', f'pause: true, multi_step: {n}') for _ in range(3)):
            raise SystemExit('multi_step 3번 실패')
        self.done += n
        want = self.done * self.a.dt - self.a.dt / 2
        # 렌더 한 장이 CPU로 약 10 s라 시각이 늦게 올 수 있다. 오래 안 오면 월드 통계로 실제 시각을 읽고, 정말 덜 걸었을 때만
        # 남은 걸음을 다시 보낸다 (12/5: 시각 메시지만 보고 다시 보냈다가 0.1~0.2 s 앞서 나감)
        for attempt in range(4):
            try:
                self.wait(lambda: self.sim >= want, 40, f'재생 시각 {want:.3f} s')
                return
            except SystemExit:
                real = self.stats_time()
                print(f'  시각 안 옴 {attempt + 1}: 받은 {self.sim:.3f} s, 통계 {real} s, 목표 {want:.3f} s', flush=True)
                if real is None or attempt == 3:
                    raise
                if real >= want:
                    self.sim = real
                    return
                left = int(round((self.done * self.a.dt - real) / self.a.dt))
                self.ign('control', 'ignition.msgs.WorldControl', f'pause: true, multi_step: {left}')

    def stats_time(self):
        """월드 통계 토픽에서 실제 시뮬레이션 시각 [s] (멈춰 있어도 나온다). 못 읽으면 None."""
        try:
            r = subprocess.run(['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{self.world}/stats'],
                               capture_output=True, text=True, timeout=10)
        except subprocess.TimeoutExpired:
            return None
        m = re.search(r'sim_time\s*\{\s*(?:sec:\s*(\d+))?\s*(?:nsec:\s*(\d+))?', r.stdout)
        if not m:
            return None
        return int(m.group(1) or 0) + int(m.group(2) or 0) * 1e-9

    # ------------------------------------------------------------ 기록
    def place(self, t):
        poses = {}
        for name, tr in list(self.robots.items()) + list(self.guests.items()):
            p = tr.at(t)
            if p is not None:
                poses[name] = p
        req = pose_vector(poses)
        if not any(self.ign('set_pose_vector', 'ignition.msgs.Pose_V', req) for _ in range(3)):
            raise SystemExit(f'{t:.2f} s 자세 놓기 3번 실패')

    def publish_until(self, t):
        n = 0
        while self.ev_i < len(self.events) and self.events[self.ev_i]['t'] <= t:
            ev = self.events[self.ev_i]
            pub, cls = self.pubs[ev['topic']]
            pub.publish(deserialize_message(bytes.fromhex(ev['cdr']), cls))
            self.ev_i += 1
            n += 1
        if n:
            self.spin(0.02)          # 플러그인 구독 스레드가 받고 나서 걷는다 (다음 PreUpdate에 반영)
        return n

    def advance(self, t, place=True):
        """판 시각 t까지. 그 사이에 작업 단계(task_status) 메시지가 있으면 자세(t)를 놓고 t 한 반복 앞까지 돌린 뒤 내고 마지막 한
        반복 — 주고받기 플러그인이 판처럼 그 시각·그 로봇 자세로 받는다 (정차 자리 판정·대본 시작). 아니면 내고 한 번에 돌린다
        (ign service 한 번이 약 0.3 s라 걸음마다 부르는 수를 줄인다)."""
        if place:
            self.place(t)
        n = steps_to(t, self.origin, self.a.dt, self.done)
        phase_msg = False
        for e in self.events[self.ev_i:]:
            if e['t'] > t:
                break
            if e['topic'] == '/fleet/task_status':
                phase_msg = True
                break
        if n == 0 or not phase_msg:
            self.publish_until(t)
            self.step(n)
            return
        self.step(n - 1)
        self.publish_until(t)
        self.step(1)

    # ------------------------------------------------------------ 순서
    def run(self):
        a = self.a
        print(f'gt {self.gt0:.1f}~{self.gt1:.1f} s, 로봇 {len(self.robots)}, 손님 {len(self.guests)}, 메시지 {len(self.events)}, '
              f'재생 0초 = 판 {self.origin:.1f} s', flush=True)
        if not (self.origin <= a.start < a.end <= self.gt1 + 1e-6):
            raise SystemExit(f'구간 {a.start}~{a.end}가 기록({self.origin:.1f}~{self.gt1:.1f}) 밖')
        self.wait(lambda: self.ign('control', 'ignition.msgs.WorldControl', 'pause: true', 1000), 120, 'Gazebo 월드')
        self.wait(lambda: self.sim >= 0, 60, '/clock 다리')
        # 구독(플러그인)과 이어질 때까지 (volatile이라 먼저 낸 메시지는 사라진다). 상태 표시는 로봇을 찾은 뒤 stop_reason을 구독한다
        for topic in sorted(self.pubs):
            want = (int(self.status) + int(self.handoff)) if topic == '/fleet/task_status' else \
                int(self.status) if (topic in ('/fleet/robot_states', '/fleet/task_assignments', '/fleet/task_table')
                                     or topic.endswith('/stop_reason')) else 0
            if want:
                if topic.endswith('/stop_reason') and self.done == 0:
                    self.step(int(3.0 / a.dt))                 # 상태 표시가 로봇을 찾는 2 s 주기 (한 번만)
                self.wait(lambda: self.node.count_subscribers(topic) >= want, 60, f'{topic} 구독 {want}')
        self.spin(1.0)
        # 빨리 돌리기 (카메라 없음)
        # 빨리 돌리기 걸음 = 고른 간격 + 작업 단계 메시지 시각 (주고받기 대본이 판과 같은 시각·자리에서 시작하게)
        ff_end = a.start - 1.0 / a.fps
        cur = self.done * a.dt + self.origin
        phase_t = {e['t'] for e in self.events if e['topic'] == '/fleet/task_status' and cur < e['t'] <= ff_end}
        ff = sorted(set(t for t in times(cur, ff_end, a.ffwd) if t > cur) | phase_t | {ff_end})
        w0 = time.time()
        for i, t in enumerate(ff):
            # 자세는 작업 단계 시각(주고받기가 로봇 자리를 읽는다)과 마지막에만 놓는다 — 카메라가 없으니 그 사이는 안 보인다
            self.advance(t, place=(t in phase_t or t == ff_end))
            if i % 20 == 0:
                print(f'  빨리 돌리기 {t:.1f}/{a.start:.1f} s (벽 {time.time() - w0:.0f} s)', flush=True)
        # 카메라 넣기
        cam = tuple(a.cam)
        r, p, y = look_at(cam, a.look) if a.look else tuple(a.rpy)
        w, h = (int(v) for v in a.size.split('x'))
        sdf = camera_model('replay_camera', cam + (r, p, y), math.radians(a.fov), w, h, a.fps, CAM_TOPIC)
        if not self.ign('create', 'ignition.msgs.EntityFactory', f'sdf: {json.dumps(sdf)}'):
            raise SystemExit('카메라 넣기 실패')
        # 첫 렌더링 센서라 장면(메시 전부)을 처음 만든다 — 첫 사진까지 오래 기다린다
        w0 = time.time()
        while self.take(-1.0, 2.0) is None:
            if time.time() - w0 > 300:
                raise SystemExit('카메라 첫 사진이 300 s 안에 안 옴')
            self.step(1)
        print(f'  카메라 준비 {time.time() - w0:.0f} s', flush=True)
        os.makedirs(a.out, exist_ok=True)
        shots = times(a.start, a.end, 1.0 / a.fps)
        log = open(os.path.join(a.out, 'stamps.tsv'), 'w')
        log.write(f'# 재생 0초 = 판 {self.origin:.3f} s. 판 시각 = image_sim_t + 이 값\n')
        log.write('frame\trun_t\timage_run_t\tcopied\ttries\twall_s\n')
        missed = 0
        last = None
        w0 = time.time()
        for k, t in enumerate(shots):
            prev = self.done * a.dt
            self.img = None
            f0 = time.time()
            self.advance(t)
            got = self.take(prev, a.wait)
            tries = 0
            for _ in range(3):                   # 이 걸음에 카메라가 안 그렸으면 1 ms씩 더 돌려 받는다
                if got is not None:
                    break
                tries += 1
                self.step(1)
                got = self.take(prev, a.wait)
            copied = got is None
            if copied:                           # 끝내 없으면 앞 사진을 그 자리에 (영상 길이·시각이 판과 어긋나지 않게)
                missed += 1
                if last is None:
                    raise SystemExit(f'{t:.2f} s 첫 사진을 못 받음')
                arr, stamp = last
            else:
                arr, stamp = got
                last = got
            cv2.imwrite(os.path.join(a.out, f'f{k:05d}.jpg'), arr, [cv2.IMWRITE_JPEG_QUALITY, 95])
            log.write(f'{k}\t{t:.3f}\t{stamp + self.origin:.3f}\t{int(copied)}\t{tries}\t{time.time() - f0:.2f}\n')
            log.flush()
            if k % 30 == 0:
                print(f'  촬영 {k}/{len(shots)} (판 {t:.2f} s, 벽 {time.time() - w0:.0f} s)', flush=True)
        log.close()
        print(json.dumps({'frames': len(shots), 'copied': missed, 'events_sent': self.ev_i,
                          'wall_s': round(time.time() - w0, 1)}, ensure_ascii=False), flush=True)

    def take(self, after_sim, wait_s):
        end = time.time() + wait_s
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            m = self.img
            if m is not None:
                stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                if stamp > after_sim:
                    arr = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
                    return cv2.cvtColor(arr.reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR), stamp
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--gt', required=True)
    ap.add_argument('--events')
    ap.add_argument('--out', required=True)
    ap.add_argument('--world', default='restaurant', help='월드 이름 (--world-info가 있으면 그것)')
    ap.add_argument('--world-info', help='make_world.py가 쓴 world_info.json (월드 이름·realism·상태 표시)')
    ap.add_argument('--start', type=float, required=True, help='촬영 시작 (판 시뮬레이션 시각 s)')
    ap.add_argument('--end', type=float, required=True)
    ap.add_argument('--from', dest='t_from', type=float, help='재생 시작 (기본 gt 첫 시각: 그릇·상태가 판 처음부터 쌓인다)')
    ap.add_argument('--ffwd', type=float, default=2.0, help='촬영 앞 빨리 돌리기 간격 [s] (작업 단계 메시지 시각에는 따로 멈춘다)')
    ap.add_argument('--cam', type=float, nargs=3, required=True, metavar=('X', 'Y', 'Z'))
    ap.add_argument('--look', type=float, nargs=3, metavar=('X', 'Y', 'Z'), help='카메라가 볼 점')
    ap.add_argument('--rpy', type=float, nargs=3, default=(0.0, 0.5, 0.0), help='--look 대신 카메라 각도 [rad]')
    ap.add_argument('--fov', type=float, default=60.0, help='가로 화각 [도]')
    ap.add_argument('--size', default='1920x1080')
    ap.add_argument('--fps', type=float, default=30.0)
    ap.add_argument('--wait', type=float, default=5.0, help='한 장 사진을 기다리는 벽시계 [s] (CPU 렌더는 1080p 한 장이 몇 초)')
    ap.add_argument('--seat-face', action=argparse.BooleanOptionalAction, default=True,
                    help='앉은 손님 yaw를 일과 파일 places의 atan2(seat − at)로 (기본 켬, --no-seat-face로 끔)')
    ap.add_argument('--seat-places', help='손님 일과 파일 (기본 amr_gazebo config/guest_routines_restaurant_demo3.yaml)')
    ap.add_argument('--dt', type=float, default=0.001, help='월드 max_step_size [s]')
    Driver(ap.parse_args()).run()


if __name__ == '__main__':
    main()
