#!/usr/bin/env python3
"""혼잡도 구역 인원(/fleet/congestion, rosbag) ↔ 손님 실제 위치(gt_poses.jsonl) 비교. ROS 없이 돈다 (표준 라이브러리만).

    python3 experiments/restaurant_demo/cctv_accuracy.py <실행 폴더> [<실행 폴더> ...] [--from-s 0] [--out result.md]

실행 폴더 = 하네스 반복 폴더 (rosbag/*.db3, gt_poses.jsonl). 폴더를 여럿 주면 실행별 표와 전체 합을 낸다.
congestion_source:=cctv 실행이면 CCTV 정확도, ground_truth 실행이면 셈 방식이 같으므로 차이가 0이어야 한다 (자기 점검).

- 정답 인원: 혼잡도 메시지 시각에 가장 가까운 gt_poses 줄(10 Hz)의 손님 중 중심이 구역 사각형 안(경계 포함)인 수.
  congestion_node count_people와 같은 규칙이고, 사각형은 메시지의 area를 그대로 쓴다 (구역 파일을 따로 읽지 않는다).
  gt_poses 줄과 0.2 s 넘게 떨어진 메시지는 뺀다.
- gt_poses의 guests는 손님·직원 모두다. CCTV도 보이는 사람을 다 세므로 같이 센다 (직원을 띄운 실행은 정답 쪽도 직원 포함).
- 관측 불가(unknown) 구역의 people_count는 노드가 낸 추정 인원이다. bag에 구역 상태(/fleet/congestion_health)가 없어
  가르지 못하고 그대로 비교한다. 카메라가 끊긴 실행이면 그 구간을 --from-s 등으로 빼고 본다.
- rosbag은 sqlite3(.db3) 저장만 읽는다. 메시지는 CDR을 직접 푼다 (amr_msgs/ZoneCongestionArray).
"""

from __future__ import annotations

import argparse
import bisect
import json
import sqlite3
import struct
import sys
from dataclasses import dataclass, field
from pathlib import Path

TOPIC = '/fleet/congestion'
MAX_GAP_S = 0.2


# ---------- CDR (amr_msgs/msg/ZoneCongestionArray) ----------

class _Cdr:
    """XCDR1 리틀엔디언 읽기. 정렬은 캡슐 헤더(4바이트) 뒤 본문 시작 기준."""

    def __init__(self, data: bytes):
        if len(data) < 4 or data[1] != 0x01:
            raise ValueError('리틀엔디언 CDR이 아니다')
        self.b = data
        self.p = 4

    def _align(self, n: int):
        self.p += (-(self.p - 4)) % n

    def _take(self, fmt: str, size: int):
        self._align(size)
        (v,) = struct.unpack_from('<' + fmt, self.b, self.p)
        self.p += size
        return v

    def u16(self):
        return self._take('H', 2)

    def i32(self):
        return self._take('i', 4)

    def u32(self):
        return self._take('I', 4)

    def f32(self):
        return self._take('f', 4)

    def string(self) -> str:
        n = self.u32()   # 끝 NUL 포함
        s = self.b[self.p:self.p + n].rstrip(b'\0').decode('utf-8')
        self.p += n
        return s


@dataclass
class Zone:
    zone_id: str
    area: tuple
    people_count: int
    value: float


def decode_congestion(data: bytes) -> tuple[float, list[Zone]]:
    """ZoneCongestionArray CDR → (header.stamp 초, 구역 목록)."""
    r = _Cdr(data)
    t = r.i32() + r.u32() * 1e-9
    r.string()   # frame_id
    zones = []
    for _ in range(r.u32()):
        zid = r.string()
        area = tuple(r.f32() for _ in range(4))
        zones.append(Zone(zid, area, r.u16(), r.f32()))
    return t, zones


def encode_congestion(t: float, zones: list[Zone], frame_id: str = 'map') -> bytes:
    """시험용 인코더 (decode_congestion의 역)."""
    out = bytearray(b'\x00\x01\x00\x00')

    def align(n):
        out.extend(b'\0' * ((-(len(out) - 4)) % n))

    def put(fmt, size, v):
        align(size)
        out.extend(struct.pack('<' + fmt, v))

    def string(s):
        raw = s.encode() + b'\0'
        put('I', 4, len(raw))
        out.extend(raw)

    sec = int(t)
    put('i', 4, sec)
    put('I', 4, round((t - sec) * 1e9))
    string(frame_id)
    put('I', 4, len(zones))
    for z in zones:
        string(z.zone_id)
        for v in z.area:
            put('f', 4, v)
        put('H', 2, z.people_count)
        put('f', 4, z.value)
    return bytes(out)


# ---------- 입력 ----------

def read_bag(bag_dir: Path) -> list[tuple[float, list[Zone]]]:
    """rosbag 폴더(.db3 여러 개 가능)의 /fleet/congestion을 시각 순으로."""
    files = sorted(bag_dir.glob('*.db3'))
    if not files:
        raise FileNotFoundError(f'{bag_dir}에 .db3가 없다 (sqlite3 저장만 읽는다)')
    msgs = []
    for f in files:
        con = sqlite3.connect(f'file:{f}?mode=ro', uri=True)
        try:
            rows = con.execute('SELECT m.data FROM messages m JOIN topics t ON m.topic_id = t.id '
                               'WHERE t.name = ? ORDER BY m.timestamp', (TOPIC,)).fetchall()
        finally:
            con.close()
        msgs.extend(decode_congestion(bytes(d)) for (d,) in rows)
    msgs.sort(key=lambda m: m[0])
    return msgs


def read_gt(path: Path) -> tuple[list[float], list[list[tuple[float, float]]]]:
    """gt_poses.jsonl → (시각 목록, 시각마다 손님 (x, y) 목록). 깨진 끝 줄(기록 중 종료)은 건너뛴다."""
    ts, people = [], []
    with open(path, encoding='utf-8') as f:
        for line in f:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            ts.append(float(row['t']))
            people.append([(p[0], p[1]) for p in row.get('guests', {}).values()])
    return ts, people


# ---------- 비교 ----------

def inside(area, p) -> bool:
    """congestion count_people와 같다: 중심이 사각형 [x_min, x_max, y_min, y_max] 안 (경계 포함)."""
    return area[0] <= p[0] <= area[1] and area[2] <= p[1] <= area[3]


def nearest(ts: list[float], t: float) -> int | None:
    """ts에서 t에 가장 가까운 칸. MAX_GAP_S 넘게 떨어지면 None."""
    i = bisect.bisect_left(ts, t)
    best = min((j for j in (i - 1, i) if 0 <= j < len(ts)), key=lambda j: abs(ts[j] - t), default=None)
    if best is None or abs(ts[best] - t) > MAX_GAP_S:
        return None
    return best


@dataclass
class Stats:
    ticks: int = 0
    est_sum: int = 0
    gt_sum: int = 0
    abs_err: int = 0
    exact: int = 0
    within1: int = 0
    pairs: int = 0
    per_zone: dict = field(default_factory=dict)   # zone → [est 합, 정답 합, 틱 수]

    def add_zone(self, zid: str, est: int, gt: int):
        self.pairs += 1
        self.est_sum += est
        self.gt_sum += gt
        d = abs(est - gt)
        self.abs_err += d
        self.exact += d == 0
        self.within1 += d <= 1
        z = self.per_zone.setdefault(zid, [0, 0, 0])
        z[0] += est
        z[1] += gt
        z[2] += 1

    def merge(self, o: 'Stats'):
        for k in ('ticks', 'est_sum', 'gt_sum', 'abs_err', 'exact', 'within1', 'pairs'):
            setattr(self, k, getattr(self, k) + getattr(o, k))
        for zid, v in o.per_zone.items():
            z = self.per_zone.setdefault(zid, [0, 0, 0])
            for i in range(3):
                z[i] += v[i]


def compare(msgs, gt_ts, gt_people, from_s: float = 0.0) -> Stats:
    """혼잡도 메시지마다 구역별 (노드 인원, 정답 인원)을 쌓는다. from_s: 첫 gt 시각 + from_s 전 메시지는 뺀다."""
    s = Stats()
    if not gt_ts:
        return s
    start = gt_ts[0] + from_s
    for t, zones in msgs:
        if t < start:
            continue
        i = nearest(gt_ts, t)
        if i is None:
            continue
        s.ticks += 1
        for z in zones:
            s.add_zone(z.zone_id, z.people_count, sum(inside(z.area, p) for p in gt_people[i]))
    return s


# ---------- 출력 ----------

def _ratio(a, b):
    return f'{a / b:.2f}' if b else '—'


def table(rows: list[tuple[str, Stats]]) -> str:
    out = ['| 실행 | 틱 | 인원 합 (노드 / 정답) | 비 | 구역 틱 평균 절대 오차 | 정확히 맞음 | ±1 안 |',
           '| --- | --- | --- | --- | --- | --- | --- |']
    for name, s in rows:
        n = s.pairs or 1
        out.append(f'| {name} | {s.ticks} | {s.est_sum} / {s.gt_sum} | {_ratio(s.est_sum, s.gt_sum)} | '
                   f'{s.abs_err / n:.2f}명 | {s.exact / n:.0%} | {s.within1 / n:.0%} |')
    return '\n'.join(out)


def zone_table(s: Stats) -> str:
    out = ['| 구역 | 평균 인원 (노드) | 평균 인원 (정답) | 평균 차이 |', '| --- | --- | --- | --- |']
    for zid in sorted(s.per_zone):
        est, gt, n = s.per_zone[zid]
        out.append(f'| {zid} | {est / n:.2f} | {gt / n:.2f} | {(est - gt) / n:+.2f} |')
    return '\n'.join(out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='혼잡도 구역 인원 ↔ 손님 실제 위치 비교')
    ap.add_argument('runs', nargs='+', type=Path, help='실행 폴더 (rosbag/, gt_poses.jsonl)')
    ap.add_argument('--from-s', type=float, default=0.0, help='gt 첫 시각 뒤 이 초부터 센다 (기동 직후 빼기)')
    ap.add_argument('--out', type=Path, help='결과 Markdown 저장')
    args = ap.parse_args(argv)

    rows, total = [], Stats()
    for run in args.runs:
        gt = run / 'gt_poses.jsonl'
        if not gt.exists() or not (run / 'rosbag').is_dir():
            print(f'건너뜀 (rosbag/ 또는 gt_poses.jsonl 없음): {run}', file=sys.stderr)
            continue
        s = compare(read_bag(run / 'rosbag'), *read_gt(gt), from_s=args.from_s)
        if not s.ticks:
            print(f'건너뜀 (gt와 시각이 맞는 혼잡도 메시지 없음): {run}', file=sys.stderr)
            continue
        rows.append((run.name, s))
        total.merge(s)
    if not rows:
        print('비교할 실행이 없다', file=sys.stderr)
        return 1
    if len(rows) > 1:
        rows.append(('**전체**', total))
    text = f'## 구역 인원 비교\n\n{table(rows)}\n\n## 구역별 (전체)\n\n{zone_table(total)}\n'
    print(text)
    if args.out:
        args.out.write_text(text, encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
