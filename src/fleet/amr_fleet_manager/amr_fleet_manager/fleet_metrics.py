"""rosbag 기록 → Fleet 지표 CSV (fleet_latency.csv, response_time.csv 등). rclpy를 import하지 않는다.

형식과 규칙은 tools/harness/README.md "지표 CSV"·"연구 1 지연"을 따른다.
- 시각 열(*_time)은 모두 bag에 저장된 수신 시각(실제 시간, s)이다. fault_events.csv·그림(fleet_plot)과 같은 시계다.
- 지속 시간 열(task_time_s, wait_s, duration_s, recovery_s)과 정체 판정은 시뮬레이션 시간으로 잰다 (11/3 하연 결정).
  로봇·서버는 use_sim_time이라, Gazebo가 느리면(RTF 0.42, 11/2 fleet_stack) 실제 시간으로 잰 작업 시간이 2.4배로
  부풀었다. bag의 /<robot>/odom(header.stamp = 시뮬레이션 시간)으로 수신 시각 → 시뮬레이션 시각 짝을 만든다(SimClock).
  odom이 없으면(가짜 로봇, /clock 없음) 실제 시간 그대로다. 어느 쪽이었는지는 meta.json fleet_clock에 남긴다.
- 통신 지연·손실(fleet_latency.csv)과 응답 시간(response_time.csv latency_ms)은 실제 시간 그대로다. 장애 주입기가
  실제 시간(steady)으로 지연을 넣는다. 메시지의 header.stamp는 짝짓기와 latency_sim_ms에 쓴다.
- 원본(/fleet/<topic>)과 중계본(/<robot>/fleet/<topic>)은 직렬화 바이트로 짝짓는다. 장애 주입기가 바이트를
  그대로 넘기므로 정확하고, request_id처럼 로봇마다 겹치는 번호에 헷갈리지 않는다. key 컬럼은 읽기용이다.
- 관측 마감: 실행 끝 무렵에 보낸 메시지는 아직 오는 중일 수 있어 손실로 세지 않는다.
- 로봇 장애: fault_events.csv의 robot_kill:<로봇>과 bag의 할당·상태로 회수 시간(recovery.csv)을 잰다.
  모든 시각이 실제 시간(bag 수신 시각, fault_events의 UNIX 초)이라 그대로 뺀다.
- 관측 시작: rosbag은 토픽을 찾는 대로 구독하므로 녹화 초반에는 원본만 녹화되고 중계본은 아직 구독 전일 수 있다.
  주기 토픽(heartbeat, task_table)의 모든 링크(토픽 × 로봇)에서 중계본이 한 번씩 녹화된 시각 − 주입 지연보다
  먼저 보낸 메시지는 판정하지 않는다.
"""

from __future__ import annotations

import bisect
import csv
import hashlib
import json
import math
import re
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Optional, Sequence

# 장애 주입기 중계 대상 토픽 → key (tools/harness/README.md fleet_latency.csv)
RELAYED_KEYS: dict[str, Callable[[Any], str]] = {
    'task_assignments': lambda m: str(m.assignment_id),
    'heartbeat': lambda m: f'{m.epoch}:{m.seq}',
    'zone_grants': lambda m: str(m.request_id),
    'task_table': lambda m: f'{m.epoch}:{m.seq}',
}
RELAY_TOPIC = re.compile(r'^/(?P<robot>[^/]+)/fleet/(?P<topic>' + '|'.join(RELAYED_KEYS) + r')$')
ODOM_TOPIC = re.compile(r'^/(?P<robot>[^/]+)/odom$')
# 서버가 일정한 주기로 내는 토픽. 관측 시작(녹화기가 중계본을 구독한 시각)은 이 토픽으로만 잰다.
# 할당 명령처럼 드문 토픽은 첫 메시지가 늦게 나와, 그 시각이 구독 시각이 아니라 첫 메시지 시각이 된다
PERIODIC_TOPICS = ('heartbeat', 'task_table')
TABLE_TOPIC = '/fleet/task_table'

ASSIGNMENTS_TOPIC = '/fleet/task_assignments'
ACKS_TOPIC = '/fleet/task_assignment_acks'
REQUESTS_TOPIC = '/fleet/task_requests'
STATUS_TOPIC = '/fleet/task_status'
# 분산 경매 입찰·낙찰·수락 (amr_fleet_decentralized, 원본은 늘 절대 경로). 낙찰 로봇의 수락(ACCEPT)을 할당으로 센다
BIDS_TOPIC = '/fleet/task_bids'
BID_ACCEPT = 2  # TaskBid.TYPE_ACCEPT
STATES_TOPIC = '/fleet/robot_states'
# 하이브리드 로봇별 모드 (RobotFleetMode, amr_fleet_decentralized fleet_mode:=hybrid)
MODES_TOPIC = '/fleet/robot_modes'
MODE_NAMES = {0: 'central', 1: 'decentral'}
# TaskStatus.STATE_*
STATE_COMPLETED = 2
STATE_FAILED = 3
STATE_NAMES = {STATE_COMPLETED: 'COMPLETED', STATE_FAILED: 'FAILED'}
# amr_msgs/msg/ErrorInfo.ASSIGN_TASK_TAKEN. 다른 로봇이 먼저 맡아 물러난 FAILED는 작업의 끝이 아니다
ERROR_TASK_TAKEN = 104
ACTION_ASSIGN = 0  # TaskAssignment.ACTION_ASSIGN
TYPE_DELIVERY, TYPE_COLLECT = 0, 3  # Task.TYPE_DELIVERY·TYPE_COLLECT (픽업이 있는 작업)
STATE_IN_PROGRESS = 1
ZONE_REQUESTS_TOPIC = '/fleet/zone_requests'
ZONE_GRANTS_TOPIC = '/fleet/zone_grants'
# ZoneRequest.TYPE_*, ZoneGrant.GRANT_*·REASON_*
ZONE_TYPE_ACCESS = 0
ZONE_TYPE_RELEASE = 1
GRANT_GRANTED = 0
GRANT_REJECTED = 2
GRANT_REVOKED = 3
REASON_DEADLOCK_RESOLUTION = 3

# 교착 판정 (4주차 하연, 10/13 결정. 측정 뒤 조정할 수 있는 제안값)
# 구역 허가를 이 시간 넘게 못 받으면 "장기 대기". 서버 release_timeout_s(30 s)와 같다
ZONE_LONG_WAIT_S = 30.0
# 이동 단계(phase move_*)인데 STALL_S 동안 STALL_DISP_M 안에서만 움직이면 "정체". 구역 정상 대기(5 m 통로 약 10 s)보다
# 넉넉하게. 속도로 재면 마주친 두 로봇이 0.02 m/s로 밀고 밀리거나 제자리에서 돌 때 못 잡았다 (11/2 release_build amr_02·05)
STALL_S = 60.0
STALL_DISP_M = 2.0
# 같은 때 이 거리 안에서 같이 정체한 로봇은 서로 막은 것으로 본다 (stalls.csv with 열, 로봇 0.6 m가 마주 선 거리보다 넉넉하게)
STALL_PAIR_M = 1.5

# 응답 판정 임계값 (tools/harness/README.md response_time.csv, 초안)
LINEAR_THRESHOLD = 0.01   # m/s
ANGULAR_THRESHOLD = 0.05  # rad/s
# 명령 순간 로봇이 첫 목표(픽업, 픽업이 없으면 배달지)에서 이 거리 안이면 Nav2가 움직이지 않고 바로 도착 처리한다
# (nav2_params.yaml xy_goal_tolerance). 그러면 첫 움직임이 싣기 대기 뒤라 응답이 수 초로 잡힌다 (11/2 station_resv 7 s 2건)
AT_GOAL_M = 0.25

FLEET_LATENCY_HEADER = ['topic', 'robot', 'key', 'send_time', 'recv_time', 'latency_ms', 'delivered']
# request_sim·end_sim: 같은 시각의 시뮬레이션 시간 (SimClock). 처리량(하네스 fleet.throughput_per_min)을 이 시계로 낸다
TASK_OUTCOMES_HEADER = ['task_id', 'request_time', 'first_assign_time', 'robots', 'final_state', 'end_time',
                        'task_time_s', 'distance_m', 'error_code', 'runners', 'request_sim', 'end_sim']
ZONE_WAITS_HEADER = ['robot', 'zone', 'request_id', 'request_time', 'grant_time', 'wait_s', 'outcome', 'release_time']
STALLS_HEADER = ['robot', 'task_id', 'phase', 'start_time', 'end_time', 'duration_s', 'with']
# 구역 밖 대치 양보 지시 (서버 traffic.standoff, ZoneGrant zone_id standoff:*) 1건마다 1행
STANDOFFS_HEADER = ['time', 'robot', 'direction', 'yield_to']
STANDOFF_ZONE_PREFIX = 'standoff:'
FLEET_MODES_HEADER = ['robot', 'mode', 'start_time', 'end_time', 'duration_s']
RECOVERY_HEADER = ['robot', 'kill_time', 'task_id', 'reassign_time', 'reassigned_robot', 'recovery_s', 'completed']
# latency_ms: 서버 발행 → 첫 움직임 (원 명세 측정 표 "작업 명령 발행"). 통신 지연 포함
# latency_recv_ms: 로봇 수신(중계본 도착) → 첫 움직임 (원 명세 성능 요구사항 "명령 수신 ~ 로봇 반응"). 통신 지연 제외
# battery: RobotState.battery_percent (배터리 실험 지표, 하네스 summary fleet.battery_*). 없는 기록은 빈칸
ROBOT_STATES_HEADER = ['time', 'robot', 'x', 'y', 'mode', 'task_id', 'battery']
RESPONSE_TIME_HEADER = ['cmd_time', 'response_time', 'latency_ms', 'robot', 'task_id', 'latency_sim_ms',
                        'assignment_id', 'ack_time', 'ack_rtt_ms', 'resends', 'recv_time', 'latency_recv_ms',
                        'moving_at_cmd', 'at_goal_at_cmd']


@dataclass(frozen=True)
class Record:
    """bag의 메시지 1건."""

    topic: str
    # bag 수신 시각 (실제 시간, s)
    t: float
    # 직렬화 바이트 (원본·중계본 짝짓기용)
    data: bytes
    # 역직렬화한 메시지 (필드 읽기용)
    msg: Any


@dataclass(frozen=True)
class Cutoff:
    end: float
    delay_ms: float
    grace_s: float
    resend_grace_s: float
    # 관측 시작. 이 시각 전에 보낸 메시지는 지연·손실을 판정하지 않는다 (녹화 초반 구독 지연). None이면 처음부터
    start: Optional[float] = None

    @property
    def latency(self) -> float:
        """이 시각 뒤에 보낸 메시지는 지연·손실을 판정하지 않는다."""
        return self.end - self.delay_ms / 1000.0 - self.grace_s

    @property
    def ack(self) -> float:
        """이 시각 뒤에 보낸 명령은 Ack·응답을 판정하지 않는다 (재전송 시간까지 기다려야 하므로)."""
        return self.latency - self.resend_grace_s

    def as_meta(self) -> dict:
        return {'end': round(self.end, 6), 'delay_ms': self.delay_ms, 'grace_s': self.grace_s,
                'resend_grace_s': self.resend_grace_s,
                'cutoff': round(self.latency, 6), 'ack_cutoff': round(self.ack, 6),
                'start': None if self.start is None else round(self.start, 6)}


def robot_ids(count: int) -> list[str]:
    """amr_01부터 count대의 이름 (가짜 로봇·장애 주입기·system.launch와 같은 규칙)."""
    if count < 1:
        raise ValueError(f'로봇 수는 1 이상: {count}')
    return [f'amr_{i:02d}' for i in range(1, count + 1)]


class OdomThinner:
    """bag을 읽을 때 /<robot>/odom을 로봇마다 시뮬레이션 min_dt_s 간격으로만 남긴다 (0이면 다 남김 = 예전 그대로).

    odom은 SimClock(수신 시각 → 시뮬 시각 짝)과 response_time(명령 뒤 첫 움직임)에만 쓴다. 50 Hz × 5대 × 4시간이면
    약 360만 건을 메시지 객체로 메모리에 올려 후처리가 죽을 수 있다 (12/5, #570은 작업표 17 GB로 Killed). 0.1 s면
    시각 짝은 충분히 촘촘하고 응답 시간은 최대 0.1 s(시뮬) 늦게 잡힌다 → 응답 시간 KPI를 재는 판에선 쓰지 않는다.
    """

    def __init__(self, min_dt_s: float = 0.0):
        self.min_dt_s = min_dt_s
        self._last: dict[str, float] = {}

    def keep(self, topic: str, stamp_s: float) -> bool:
        if self.min_dt_s <= 0 or not ODOM_TOPIC.match(topic):
            return True
        last = self._last.get(topic)
        if last is not None and 0.0 <= stamp_s - last < self.min_dt_s - 1e-6:   # 1 µs: 0.02×5가 0.0999…로 빠지지 않게
            return False
        self._last[topic] = stamp_s
        return True


def observation_start(records: Sequence[Record], delay_ms: float) -> Optional[float]:
    """주기 토픽의 모든 링크(토픽 × 로봇)에서 중계본이 처음 녹화된 시각 중 가장 늦은 것 − 주입 지연.

    그 뒤에 보낸 원본은 중계본이 녹화될 수 있었던 메시지다 (녹화기가 그 전에 구독을 마쳤다).
    링크마다 따로 자르지 않고 실행 하나에 한 시각을 쓴다. 링크마다 자르면 링크마다 초반 손실이 빠져 손실률이 낮게 나온다.
    """
    first: dict[tuple[str, str], float] = {}
    for r in records:
        m = RELAY_TOPIC.match(r.topic)
        if m and m['topic'] in PERIODIC_TOPICS:
            first.setdefault((m['topic'], m['robot']), r.t)
    return max(first.values()) - delay_ms / 1000.0 if first else None


class SimClock:
    """bag 수신 시각(실제 시간, s) → 시뮬레이션 시각(s). 지속 시간을 로봇·서버와 같은 시계로 재려고 쓴다.

    Gazebo 로봇의 /<robot>/odom 메시지마다 (수신 시각, header.stamp) 짝을 모으고, 둘 다 늘어나는 짝만 남겨 그 사이를
    선형 보간한다 (로봇 여럿의 odom이 섞이고 수신이 조금씩 늦어도 거꾸로 가지 않게). 범위 밖은 끝 짝에서 전체 RTF로
    늘린다. 짝이 2개 미만이면(가짜 로봇은 odom이 없다) 실제 시간 그대로 돌려준다.

    from_states: odom이 없으면 RobotState(header.stamp = 로봇 시계)로 짝을 만든다. odom을 녹화하지 않는 긴 실행용이다
    (restaurant_soak: 4시간 odom은 약 1,100만 건). 가짜 로봇의 RobotState는 실제 시간이라 기본은 끈다.
    """

    def __init__(self, records: Sequence[Record], from_states: bool = False):
        pairs = sorted((r.t, _stamp_ns(r.msg.header.stamp) / 1e9) for r in records if ODOM_TOPIC.match(r.topic))
        if not pairs and from_states:
            pairs = sorted((r.t, _stamp_ns(r.msg.header.stamp) / 1e9) for r in records if r.topic == STATES_TOPIC)
        self.wall: list[float] = []
        self.sim: list[float] = []
        for w, t in pairs:
            if not self.wall or (w > self.wall[-1] and t > self.sim[-1]):
                self.wall.append(w)
                self.sim.append(t)

    @property
    def active(self) -> bool:
        return len(self.wall) >= 2

    @property
    def rtf(self) -> Optional[float]:
        """기록 전체의 시뮬레이션 시간 ÷ 실제 시간. 짝이 모자라면 None."""
        if not self.active:
            return None
        return (self.sim[-1] - self.sim[0]) / (self.wall[-1] - self.wall[0])

    def __call__(self, t: Optional[float]) -> Optional[float]:
        if t is None or not self.active:
            return t
        i = bisect.bisect_right(self.wall, t)
        if i == 0:
            return self.sim[0] + (t - self.wall[0]) * self.rtf
        if i == len(self.wall):
            return self.sim[-1] + (t - self.wall[-1]) * self.rtf
        w0, w1, s0, s1 = self.wall[i - 1], self.wall[i], self.sim[i - 1], self.sim[i]
        return s0 + (t - w0) * (s1 - s0) / (w1 - w0)

    def span(self, start: Optional[float], end: Optional[float]) -> Optional[float]:
        """두 수신 시각 사이의 시뮬레이션 시간. 하나라도 없으면 None."""
        if start is None or end is None:
            return None
        return self(end) - self(start)

    def meta(self) -> dict:
        return {'durations': 'sim' if self.active else 'wall',
                'rtf': None if self.rtf is None else round(self.rtf, 4)}


def _wall_clock() -> SimClock:
    """실제 시간 그대로인 시계 (짝 없음). 함수를 따로 부를 때의 기본값."""
    return SimClock([])


def _digest(data: bytes) -> bytes:
    return hashlib.blake2b(data, digest_size=16).digest()


def slim_record(topic: str, t: float, data: bytes, deserialize) -> Record:
    """작업표(task_table)는 바이트 대신 그 digest만, 메시지는 records를 비워 둔다 (중계본은 메시지도 안 푼다).

    작업표는 끝난 작업까지 다 실어 실행이 길수록 커진다: 12/4 restaurant_soak 4시간은 건당 최대 124 KB × 27만 건
    (원본 + 로봇 5대 중계본) = 16.5 GB라, 모두 메모리에 올리다 125 GB 기계에서 죽었다. 지표는 작업표에서 원본·중계본
    짝(같은 바이트)과 epoch:seq만 쓴다. digest끼리 견줘도 짝은 같다 (fleet_latency가 한 번 더 digest한다).
    """
    relay = RELAY_TOPIC.match(topic)
    if topic != TABLE_TOPIC and not (relay and relay['topic'] == 'task_table'):
        return Record(topic, t, data, deserialize())
    msg = None
    if not relay:
        msg = deserialize()
        msg.records = []
    return Record(topic, t, _digest(data), msg)


def _stamp_ns(stamp) -> int:
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _fmt(value: Optional[float], digits: int = 6) -> str:
    return '' if value is None else f'{value:.{digits}f}'


def fleet_latency(records: Sequence[Record], cutoff: Cutoff, robots: Optional[Iterable[str]] = None) -> list[list]:
    """fleet_latency.csv 행. 원본 메시지 1건 × 로봇 1대마다 1행.

    로봇 목록을 주지 않으면 bag에 중계본 토픽이 있는 로봇 전부다. 같은 바이트가 여러 번 오면(재전송) 첫 도착만 쓴다.
    """
    originals: dict[str, dict[bytes, tuple[float, str]]] = defaultdict(dict)
    relayed: dict[tuple[str, str, bytes], float] = {}
    seen_robots = set()
    for r in records:
        if r.topic.startswith('/fleet/') and r.topic[len('/fleet/'):] in RELAYED_KEYS:
            topic = r.topic[len('/fleet/'):]
            originals[topic].setdefault(_digest(r.data), (r.t, RELAYED_KEYS[topic](r.msg)))
            continue
        m = RELAY_TOPIC.match(r.topic)
        if m:
            seen_robots.add(m['robot'])
            relayed.setdefault((m['topic'], m['robot'], _digest(r.data)), r.t)

    rows = []
    for topic in RELAYED_KEYS:
        for digest, (send, key) in sorted(originals[topic].items(), key=lambda kv: kv[1][0]):
            for robot in sorted(robots if robots is not None else seen_robots):
                recv = relayed.get((topic, robot, digest))
                latency = None if recv is None else (recv - send) * 1000.0
                if send > cutoff.latency:
                    delivered = ''  # 아직 오는 중일 수 있어 판정하지 않는다
                elif cutoff.start is not None and send < cutoff.start:
                    delivered = ''  # 녹화기가 중계본을 아직 구독하기 전일 수 있다
                else:
                    delivered = '0' if recv is None else '1'
                rows.append([topic, robot, key, _fmt(send), _fmt(recv), _fmt(latency, 3), delivered])
    return rows


def _moving(odom) -> bool:
    twist = odom.twist.twist
    return (math.hypot(twist.linear.x, twist.linear.y) >= LINEAR_THRESHOLD
            or abs(twist.angular.z) >= ANGULAR_THRESHOLD)


def response_time(records: Sequence[Record], cutoff: Cutoff) -> list[list]:
    """response_time.csv 행. 할당(ASSIGN) 명령 1건마다 1행. 관측 마감 뒤 명령은 행을 만들지 않는다.

    - 명령은 (robot_id, assignment_id, header.stamp)로 구분한다. 서버가 재시작하면 번호가 1부터 다시 시작하지만
      stamp가 달라 섞이지 않는다. Ack는 assignment_stamp로 같은 명령을 되돌려 준다.
    - response_time은 /<robot>/odom이 bag에 있을 때만 채운다 (가짜 로봇은 odom이 없다).
    - moving_at_cmd: 명령 직전 마지막 odom이 이미 움직이는 중이면 1. 첫 움직임 = "명령 뒤 처음 움직인 odom"이라
      감속·후진 중이던 로봇은 지연이 0에 가깝고 latency_recv_ms는 음수도 나온다. 표시만 하고 빼지는 않는다 (#171 리뷰 4)
    - at_goal_at_cmd: 명령 직전 RobotState 위치가 첫 목표에서 AT_GOAL_M 안이면 1. 움직일 필요가 없어 첫 움직임이
      싣기 대기 뒤에 온다. 하네스 요약은 응답 시간 KPI에서 이 명령을 뺀다. RobotState가 없으면 비운다
    """
    commands: dict[tuple[str, int, int], dict] = {}
    acks: dict[tuple[str, int, int], float] = {}
    # 로봇이 받은 시각: 그 로봇 앞으로 중계된 같은 명령의 첫 도착 (장애 주입기를 안 거치면 없다)
    received: dict[tuple[str, int, int], float] = {}
    odom: dict[str, list[Record]] = defaultdict(list)
    states: dict[str, list[Record]] = defaultdict(list)
    for r in records:
        relay = RELAY_TOPIC.match(r.topic)
        if relay and relay['topic'] == 'task_assignments' and r.msg.robot_id == relay['robot']:
            ident = (r.msg.robot_id, r.msg.assignment_id, _stamp_ns(r.msg.header.stamp))
            received[ident] = min(received.get(ident, math.inf), r.t)
            continue
        if r.topic == ASSIGNMENTS_TOPIC:
            if r.msg.action != ACTION_ASSIGN:
                continue
            ident = (r.msg.robot_id, r.msg.assignment_id, _stamp_ns(r.msg.header.stamp))
            cmd = commands.setdefault(ident, {'t': r.t, 'count': 0, 'msg': r.msg})
            cmd['count'] += 1
        elif r.topic == ACKS_TOPIC:
            ident = (r.msg.robot_id, r.msg.assignment_id, _stamp_ns(r.msg.assignment_stamp))
            acks.setdefault(ident, r.t)
        elif r.topic == STATES_TOPIC:
            states[r.msg.robot_id].append(r)
        else:
            m = ODOM_TOPIC.match(r.topic)
            if m:
                odom[m['robot']].append(r)
    for series in odom.values():
        series.sort(key=lambda r: r.t)
    odom_times = {robot: [r.t for r in series] for robot, series in odom.items()}
    for series in states.values():
        series.sort(key=lambda r: r.t)
    state_times = {robot: [r.t for r in series] for robot, series in states.items()}

    rows = []
    for (robot, assignment_id, stamp_ns), cmd in sorted(commands.items(), key=lambda kv: kv[1]['t']):
        cmd_time = cmd['t']
        if cmd_time > cutoff.ack:
            continue
        response = latency = latency_sim = None
        series = odom.get(robot, [])
        start = bisect.bisect_left(odom_times.get(robot, []), cmd_time)
        for r in series[start:]:
            if _moving(r.msg):
                response = r.t
                latency = (response - cmd_time) * 1000.0
                latency_sim = (_stamp_ns(r.msg.header.stamp) - stamp_ns) / 1e6
                break
        ack = acks.get((robot, assignment_id, stamp_ns))
        ack_rtt = None if ack is None else (ack - cmd_time) * 1000.0
        recv = received.get((robot, assignment_id, stamp_ns))
        latency_recv = None if recv is None or response is None else (response - recv) * 1000.0
        moving_at_cmd = '' if start == 0 else ('1' if _moving(series[start - 1].msg) else '0')
        last = bisect.bisect_left(state_times.get(robot, []), cmd_time) - 1
        at_goal = '' if last < 0 else _at_first_goal(states[robot][last].msg, cmd['msg'].task)
        rows.append([
            _fmt(cmd_time), _fmt(response), _fmt(latency, 3), robot, cmd['msg'].task.task_id,
            _fmt(latency_sim, 3), assignment_id, _fmt(ack), _fmt(ack_rtt, 3), cmd['count'] - 1,
            _fmt(recv), _fmt(latency_recv, 3), moving_at_cmd, at_goal,
        ])
    return rows


def _at_first_goal(state, task) -> str:
    """RobotState 위치가 작업의 첫 목표(픽업이 있는 배송·회수는 픽업, 아니면 배달지)에서 AT_GOAL_M 안이면 '1'."""
    has_pickup = getattr(task, 'task_type', None) in (TYPE_DELIVERY, TYPE_COLLECT)
    goal = getattr(task, 'pickup_pose' if has_pickup else 'dropoff_pose', None)
    if goal is None:
        return ''
    p = state.pose.position
    return '1' if math.hypot(p.x - goal.position.x, p.y - goal.position.y) <= AT_GOAL_M else '0'


def _task_events(records: Sequence[Record]):
    """작업별 요청 시각, 할당 [(시각, 로봇)], 끝 보고 [(시각, 로봇, 상태)]. 재전송은 첫 발송만 센다.

    할당은 서버 TaskAssignment(ASSIGN)와 분산 경매의 수락(TaskBid ACCEPT, 낙찰 로봇이 보냄) 둘 다다.
    분산(fleet_mode=decentral)은 서버가 없어 경매 수락만, 하이브리드는 둘이 섞인다.
    """
    requests: dict[str, float] = {}
    assigns: dict[str, list[tuple[float, str]]] = defaultdict(list)
    seen_cmds = set()
    finishes: dict[str, list[tuple[float, str, int]]] = defaultdict(list)
    for r in records:
        if r.topic == REQUESTS_TOPIC:
            requests.setdefault(r.msg.task_id, r.t)
        elif r.topic == ASSIGNMENTS_TOPIC and r.msg.action == ACTION_ASSIGN:
            ident = (r.msg.robot_id, r.msg.assignment_id, _stamp_ns(r.msg.header.stamp))
            if ident not in seen_cmds:
                seen_cmds.add(ident)
                assigns[r.msg.task.task_id].append((r.t, r.msg.robot_id))
        elif r.topic == BIDS_TOPIC and r.msg.type == BID_ACCEPT:
            ident = ('auction', r.msg.task_id, r.msg.auction_id, r.msg.robot_id)
            if ident not in seen_cmds:
                seen_cmds.add(ident)
                assigns[r.msg.task_id].append((r.t, r.msg.robot_id))
        elif r.topic == STATUS_TOPIC and r.msg.state in STATE_NAMES:
            finishes[r.msg.task_id].append((r.t, r.msg.robot_id, r.msg.state))
    for series in (*assigns.values(), *finishes.values()):
        series.sort()
    return requests, assigns, finishes


def task_outcomes(records: Sequence[Record], clock: Optional[SimClock] = None) -> list[list]:
    """task_outcomes.csv 행. 작업 1건마다 1행.

    final_state: 어느 로봇이든 COMPLETED를 보고했으면 COMPLETED (첫 보고). 하이브리드에서는 서버가 맡긴 로봇이
    아니라 분산 경매로 맡은 로봇이 끝낼 수 있다(architecture.md 5-2절). 아니면 마지막 할당 뒤 그 로봇의 FAILED,
    없으면 빈칸 (실행이 끝날 때 아직 하는 중이거나, FAILED 뒤 다시 할당됐거나, 맡은 로봇이 죽었다).
    다른 로봇이 먼저 맡아 물러난 FAILED(ASSIGN_TASK_TAKEN)는 끝으로 보지 않는다.
    error_code: final_state가 FAILED일 때 그 보고의 ErrorInfo.code (amr_msgs, #173 대역: 203 위치, 501 작업 시간 초과,
    502 충전 시간 초과 등). 하네스 요약이 실패 원인별로 센다(fleet.tasks_failed_*). FAILED가 아니면 빈칸.
    runners: IN_PROGRESS를 보고한 로봇 (처음 보고한 순서, 공백 구분). 둘 이상이면 같은 작업을 여러 로봇이 실제로
    움직이며 했다는 뜻이다 (하이브리드 중복 실행, 하네스 요약 fleet.duplicate_tasks).
    task_time_s는 clock(SimClock)의 시뮬레이션 시간, request_sim·end_sim은 그 시계의 시각이다.
    """
    clock = clock or _wall_clock()
    requests, assigns, finishes = _task_events(records)
    # 끝 보고의 이동 거리 (TaskStatus.distance_traveled, #141)
    distance = {(r.msg.task_id, r.msg.robot_id, r.t): r.msg.distance_traveled
                for r in records if r.topic == STATUS_TOPIC and r.msg.state in STATE_NAMES}
    error = {(r.msg.task_id, r.msg.robot_id, r.t): getattr(getattr(r.msg, 'error', None), 'code', 0)
             for r in records if r.topic == STATUS_TOPIC and r.msg.state in STATE_NAMES}
    runners: dict[str, list[str]] = defaultdict(list)
    for r in records:
        if r.topic == STATUS_TOPIC and r.msg.state == STATE_IN_PROGRESS \
                and r.msg.robot_id not in runners[r.msg.task_id]:
            runners[r.msg.task_id].append(r.msg.robot_id)
    rows = []
    for task_id in sorted(set(requests) | set(assigns), key=lambda t: (requests.get(t, math.inf), t)):
        series = assigns.get(task_id, [])
        last_assign = series[-1] if series else None
        final = end = dist = code = None
        events = finishes.get(task_id, [])
        done = [(t, robot) for t, robot, state in events if state == STATE_COMPLETED]
        if done:
            end, robot = done[0]
            final, dist = 'COMPLETED', distance.get((task_id, robot, end))
        for t, robot, state in ([] if done else events):
            if last_assign is not None and t >= last_assign[0] and robot == last_assign[1] \
                    and error.get((task_id, robot, t)) != ERROR_TASK_TAKEN:
                final, end, dist = STATE_NAMES[state], t, distance.get((task_id, robot, t))
                code = error.get((task_id, robot, t)) if final == 'FAILED' else None
                break
        request = requests.get(task_id)
        rows.append([task_id, _fmt(request), _fmt(series[0][0] if series else None),
                     ' '.join(robot for _, robot in series), final or '', _fmt(end),
                     _fmt(clock.span(request, end), 3), _fmt(None if dist is None else float(dist), 3),
                     '' if code is None else str(int(code)), ' '.join(runners.get(task_id, [])),
                     _fmt(clock(request)), _fmt(clock(end))])
    return rows


def zone_waits(records: Sequence[Record], end: float, clock: Optional[SimClock] = None) -> list[list]:
    """zone_waits.csv 행. 구역 진입 요청(robot, zone, request_id) 1건마다 1행.

    wait_s: 첫 요청 → 첫 GRANTED. 허가를 끝내 못 받았으면 실행 끝(end)까지 기다린 시간.
    outcome: granted / rejected(교착 회피) / revoked(교착 회수) / waiting(끝까지 대기) / released(받기 전 반납).
    wait_s는 시뮬레이션 시간이다 (서버 release_timeout_s와 같은 시계).
    """
    clock = clock or _wall_clock()
    episodes: dict[tuple[str, str, int], dict] = {}
    for r in sorted(records, key=lambda r: r.t):
        if r.topic == ZONE_REQUESTS_TOPIC:
            key = (r.msg.robot_id, r.msg.zone_id, r.msg.request_id)
            if r.msg.type == ZONE_TYPE_ACCESS:
                episodes.setdefault(key, {'request': r.t, 'grant': None, 'outcome': None, 'release': None})
            elif r.msg.type == ZONE_TYPE_RELEASE and key in episodes and episodes[key]['release'] is None:
                episodes[key]['release'] = r.t
        elif r.topic == ZONE_GRANTS_TOPIC:
            ep = episodes.get((r.msg.robot_id, r.msg.zone_id, r.msg.request_id))
            if ep is None:
                continue
            if r.msg.grant == GRANT_GRANTED and ep['grant'] is None:
                ep['grant'] = r.t
            elif r.msg.grant == GRANT_REJECTED and ep['outcome'] is None:
                ep['outcome'] = 'rejected'
            elif r.msg.grant == GRANT_REVOKED:
                ep['outcome'] = 'revoked'
    rows = []
    for (robot, zone, request_id), ep in sorted(episodes.items(), key=lambda kv: kv[1]['request']):
        outcome = ep['outcome'] or ('granted' if ep['grant'] is not None
                                    else 'released' if ep['release'] is not None else 'waiting')
        until = ep['grant'] if ep['grant'] is not None else (ep['release'] if ep['release'] is not None else end)
        rows.append([robot, zone, request_id, _fmt(ep['request']), _fmt(ep['grant']),
                     _fmt(clock.span(ep['request'], until), 3), outcome, _fmt(ep['release'])])
    return rows


def stalls(records: Sequence[Record], min_s: float = STALL_S, disp_m: float = STALL_DISP_M,
           pair_m: float = STALL_PAIR_M, clock: Optional[SimClock] = None) -> list[list]:
    """stalls.csv 행. 작업 이동 단계(IN_PROGRESS, phase move_*)에서 min_s 동안 위치가 그 구간 시작점에서 disp_m 안에만
    있었던 구간 1개마다 1행. 시작은 그 min_s 창의 처음이라 duration_s는 min_s 이상이다.

    위치는 RobotState(map 기준, 로봇끼리 비교 가능)로 본다. 구역 안팎 어디서 생긴 교착이든, 서 있든 꿈틀거리든 잡는다.
    with: 같은 때 pair_m 안에서 같이 정체한 로봇 (';'로 잇는다). 비어 있으면 혼자 막힌 것이다.
    창(min_s)과 duration_s는 시뮬레이션 시간이다 (Gazebo가 느리면 실제 시간으로는 같은 정지가 더 길어 보인다).
    start_time·end_time은 다른 파일처럼 수신 시각(실제 시간)이다.
    """
    clock = clock or _wall_clock()
    status: dict[str, list[tuple[float, int, str, str]]] = defaultdict(list)
    # (시뮬레이션 시각, 수신 시각, x, y)
    poses: dict[str, list[tuple[float, float, float, float]]] = defaultdict(list)
    for r in records:
        if r.topic == STATUS_TOPIC:
            status[r.msg.robot_id].append((clock(r.t), r.msg.state, r.msg.phase, r.msg.task_id))
        elif r.topic == STATES_TOPIC:
            p = r.msg.pose.position
            poses[r.msg.robot_id].append((clock(r.t), r.t, p.x, p.y))
    found = []   # (robot, task_id, phase, 시작 sim, 끝 sim, 시작 수신, 끝 수신)
    for robot, series in sorted(poses.items()):
        series.sort()
        events = sorted(status.get(robot, []))
        times = [e[0] for e in events]
        cur = None
        j = 0
        for k, (t, w, x, y) in enumerate(series):
            i = bisect.bisect_right(times, t) - 1
            moving = i >= 0 and events[i][1] == STATE_IN_PROGRESS and events[i][2].startswith('move_')
            stuck = False
            if moving:
                while series[j][0] < t - min_s:
                    j += 1
                # 창이 이 이동 단계 안에 다 들어와야 한다 (단계가 바뀐 직후의 짧은 정지는 보지 않는다)
                t0, w0, x0, y0 = series[j]
                stuck = (t0 >= times[i] and t - t0 >= min_s * 0.9
                         and all(math.hypot(wx - x0, wy - y0) < disp_m for _, _, wx, wy in series[j:k + 1]))
            if stuck and cur is None:
                cur = [robot, events[i][3], events[i][2], t0, t, w0, w]
            elif stuck:
                cur[4], cur[6] = t, w
            elif cur is not None:
                found.append(cur)
                cur = None
        if cur is not None:
            found.append(cur)

    def pose_at(robot, t):
        series = poses[robot]
        k = min(bisect.bisect_left(series, (t,)), len(series) - 1)
        return series[k][2], series[k][3]

    rows = []
    for robot, task_id, phase, start, end, w_start, w_end in found:
        with_robots = sorted({
            other for other, _, _, s2, e2, _, _ in found
            if other != robot and s2 < end and start < e2
            and math.dist(pose_at(robot, (max(start, s2) + min(end, e2)) / 2),
                          pose_at(other, (max(start, s2) + min(end, e2)) / 2)) <= pair_m})
        rows.append([robot, task_id, phase, _fmt(w_start), _fmt(w_end), _fmt(end - start, 3), ';'.join(with_robots)])
    return rows


def standoffs(records: Sequence[Record]) -> list[list]:
    """standoffs.csv 행: 서버가 보낸 대치 양보 지시. KPI '교착 없음'의 근거 - 정체(stalls, 60 s)는 양보로 풀려
    짧아지면 안 잡히므로, 대치가 몇 번 났고 누가 비켰는지는 이 표로 본다."""
    rows = []
    for r in sorted(records, key=lambda r: r.t):
        if r.topic == ZONE_GRANTS_TOPIC and r.msg.zone_id.startswith(STANDOFF_ZONE_PREFIX):
            rows.append([_fmt(r.t), r.msg.robot_id, r.msg.zone_id[len(STANDOFF_ZONE_PREFIX):], r.msg.holder_robot_id])
    return rows


def read_kill_events(path: Path) -> list[tuple[float, str]]:
    """fault_events.csv의 로봇 강제종료 [(시각, 로봇)]. 파일이 없으면 빈 목록."""
    if not path.exists():
        return []
    with path.open(newline='', encoding='utf-8') as f:
        return [(float(row['time']), row['event'].split(':', 1)[1])
                for row in csv.DictReader(f) if row['event'].startswith('robot_kill:')]


def recovery(records: Sequence[Record], kills: Sequence[tuple[float, str]],
             clock: Optional[SimClock] = None) -> list[list]:
    """recovery.csv 행. 로봇 강제종료 1건 × 그 로봇이 하던 작업 1건마다 1행.

    하던 작업: 죽기 전 마지막 할당이 그 로봇이고, 죽기 전에 그 로봇의 끝 보고가 없다.
    recovery_s = 다른 로봇에 처음 다시 할당된 시각 − 죽은 시각 (서버 회수 대기 + 할당). 다시 할당되지 않았으면 빈칸.
    completed = 죽은 뒤 누구든 COMPLETED를 보고했으면 1. 하던 작업이 없었으면(놀던 로봇) task_id가 빈 행 1개.
    recovery_s는 시뮬레이션 시간이다 (kill_time도 UNIX 초라 bag 수신 시각과 같은 시계로 바꾼다).
    """
    clock = clock or _wall_clock()
    _, assigns, finishes = _task_events(records)
    rows = []
    for kill_time, robot in kills:
        busy = []
        for task_id, series in assigns.items():
            before = [(t, r) for t, r in series if t <= kill_time]
            if not before or before[-1][1] != robot:
                continue
            assigned_at = before[-1][0]
            if any(assigned_at <= t <= kill_time and r == robot for t, r, _ in finishes.get(task_id, [])):
                continue
            busy.append(task_id)
        if not busy:
            rows.append([robot, _fmt(kill_time), '', '', '', '', ''])
        for task_id in sorted(busy):
            again = next(((t, r) for t, r in assigns[task_id] if t > kill_time and r != robot), None)
            done = any(t > kill_time and state == STATE_COMPLETED for t, _, state in finishes.get(task_id, []))
            rows.append([robot, _fmt(kill_time), task_id, _fmt(again[0] if again else None),
                         again[1] if again else '', _fmt(clock.span(kill_time, again[0]) if again else None, 3),
                         '1' if done else '0'])
    return rows


def fleet_modes(records: Sequence[Record], end: float, clock: Optional[SimClock] = None) -> list[list]:
    """fleet_modes.csv 행. 하이브리드 로봇의 모드 구간 1개마다 1행 (architecture.md 5-2절).

    RobotFleetMode는 1초마다와 바뀔 때 온다. 로봇마다 첫 메시지부터 모드가 바뀔 때까지가 한 구간이고, 마지막 구간은
    end(실행 끝)까지다. 하네스 요약이 분산 전환 횟수(fleet.fallbacks)와 분산 모드 시간(fleet.decentral_s)을 센다.
    duration_s는 시뮬레이션 시간이다.
    """
    clock = clock or _wall_clock()
    segments: dict[str, list[list]] = defaultdict(list)
    for r in sorted((r for r in records if r.topic == MODES_TOPIC), key=lambda r: r.t):
        robot = segments[r.msg.robot_id]
        if not robot or robot[-1][0] != r.msg.mode:
            robot.append([r.msg.mode, r.t])
    rows = []
    for robot_id in sorted(segments):
        robot = segments[robot_id]
        for i, (mode, start) in enumerate(robot):
            stop = robot[i + 1][1] if i + 1 < len(robot) else max(end, start)
            rows.append([robot_id, MODE_NAMES.get(mode, str(mode)), _fmt(start), _fmt(stop),
                         _fmt(clock.span(start, stop), 3)])
    return rows


def robot_states(records: Sequence[Record]) -> list[list]:
    """robot_states.csv 행. RobotState 1건마다 1행 (그림용: fleet_plot의 궤적·작업 타임라인)."""
    rows = []
    for r in sorted((r for r in records if r.topic == STATES_TOPIC), key=lambda r: r.t):
        p = r.msg.pose.position
        battery = getattr(r.msg, 'battery_percent', None)
        rows.append([_fmt(r.t), r.msg.robot_id, _fmt(p.x, 3), _fmt(p.y, 3), r.msg.mode, r.msg.current_task_id,
                     '' if battery is None else _fmt(float(battery), 2)])
    return rows


def write_csv(path: Path, header: Sequence[str], rows: Iterable[Sequence]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)


def update_meta(path: Path, cutoff: Cutoff, clock: Optional[SimClock] = None) -> None:
    """meta.json의 observation_cutoff·fleet_clock(지속 시간 시계, 기록의 RTF)을 채운다. 파일이 없으면 이 키만 있는 파일을 만든다."""
    meta = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {}
    meta['observation_cutoff'] = cutoff.as_meta()
    meta['fleet_clock'] = (clock or _wall_clock()).meta()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def convert(records: Sequence[Record], out_dir: Path, delay_ms: float, grace_s: float = 1.0,
            resend_grace_s: float = 5.0, robots: Optional[Iterable[str]] = None,
            meta_path: Optional[Path] = None, fault_events: Optional[Path] = None,
            states_clock: bool = False) -> Cutoff:
    """기록 → out_dir/fleet_latency.csv, response_time.csv, task_outcomes.csv, robot_states.csv,
    meta.json observation_cutoff.

    fault_events(기본 out_dir/fault_events.csv)에 로봇 강제종료가 있으면 recovery.csv도 쓴다.
    states_clock: odom이 없을 때 RobotState로 시뮬레이션 시계를 만든다 (SimClock from_states). 그러면 stalls.csv도 쓴다.
    """
    if not records:
        raise ValueError('기록이 비어 있다')
    cutoff = Cutoff(max(r.t for r in records), delay_ms, grace_s, resend_grace_s,
                    start=observation_start(records, delay_ms))
    clock = SimClock(records, from_states=states_clock)
    write_csv(out_dir / 'fleet_latency.csv', FLEET_LATENCY_HEADER, fleet_latency(records, cutoff, robots))
    write_csv(out_dir / 'response_time.csv', RESPONSE_TIME_HEADER, response_time(records, cutoff))
    write_csv(out_dir / 'task_outcomes.csv', TASK_OUTCOMES_HEADER, task_outcomes(records, clock))
    # 구역 기록이 있을 때만 (가짜 로봇 시나리오는 구역을 요청하지 않는다)
    if any(r.topic == ZONE_REQUESTS_TOPIC for r in records):
        write_csv(out_dir / 'zone_waits.csv', ZONE_WAITS_HEADER, zone_waits(records, cutoff.end, clock))
    if any(ODOM_TOPIC.match(r.topic) for r in records) or (states_clock and clock.active):
        write_csv(out_dir / 'stalls.csv', STALLS_HEADER, stalls(records, clock=clock))
        write_csv(out_dir / 'standoffs.csv', STANDOFFS_HEADER, standoffs(records))
    write_csv(out_dir / 'robot_states.csv', ROBOT_STATES_HEADER, robot_states(records))
    # 하이브리드 실행만 (경매 노드가 fleet_mode:=hybrid로 떠야 모드를 알린다)
    if any(r.topic == MODES_TOPIC for r in records):
        write_csv(out_dir / 'fleet_modes.csv', FLEET_MODES_HEADER, fleet_modes(records, cutoff.end, clock))
    kills = read_kill_events(fault_events or out_dir / 'fault_events.csv')
    if kills:
        write_csv(out_dir / 'recovery.csv', RECOVERY_HEADER, recovery(records, kills, clock))
    update_meta(meta_path or out_dir / 'meta.json', cutoff, clock)
    return cutoff
