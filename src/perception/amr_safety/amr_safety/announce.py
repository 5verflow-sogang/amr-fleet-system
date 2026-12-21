"""손님 알림 시계 (v3 3단계, 시스템구조_v3_설계.md '손님에게 알림'): 정지 이유 WAIT_GUEST → 말풍선·소리 알림.

ROS 없이 돈다. 탈출 노드가 정지 이유를 정할 때마다 (지금 시각, 이유, 트랙)을 넣고, 낼 알림이 있으면 받는다.
- 손님 대기가 first_s(2 s) 이어지면 1번째 알림, 계속 기다리면 repeat_s(8 s) 뒤 다시, 그 뒤 간격을 두 배씩 늘려
  repeat_max_s(60 s)까지 (2·10·26·58·118 s …). 8 s마다 끝없이 되풀이하면 안 비키는 손님 앞에서 몇 분 동안
  수십 번 말한다 (12/3 guest1_stay_task 130 s에 16번).
  바로 내지 않는 까닭: WAIT_GUEST에는 길을 가로질러 지나가는 손님도 들어간다. 지나갈 때마다 "비켜 주세요"면 부자연스럽다
  (12/3 허점 점검). 2 s면 걸어 지나가는 손님(0.6~1.2 m/s, 띠 약 1.4 m)은 이미 비켰다.
- 대기가 gap_s(3 s) 넘게 끊겨야 끝으로 본다 (트랙 깜빡임에 알림을 처음부터 다시 내지 않게, 사다리 guest_gap_s와 같은 뜻).
  끝난 뒤 다시 손님 대기면 1번째부터.
알림은 비켜 달라는 부탁이다: 비키는지는 손님이 정한다 (장면 손님 leave.on_announce, 운용 손님 섞기).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Optional

WAIT_GUEST = 'WAIT_GUEST'
KIND_GUEST_WAIT = 'guest_wait'
# 말풍선·소리 문구 (대시보드·로봇 스피커가 그대로 쓴다)
TEXT = '지나가겠습니다. 잠시 길을 비켜 주시겠어요?'


@dataclass(frozen=True)
class AnnounceParams:
    first_s: float = 2.0
    repeat_s: float = 8.0
    repeat_max_s: float = 60.0
    gap_s: float = 3.0

    def __post_init__(self):
        if self.first_s < 0.0:
            raise ValueError(f'first_s는 0 이상: {self.first_s}')
        if not self.repeat_s > 0.0:
            raise ValueError(f'repeat_s는 0보다 커야 한다: {self.repeat_s}')
        if self.repeat_max_s < self.repeat_s:
            raise ValueError(f'repeat_max_s({self.repeat_max_s})는 repeat_s({self.repeat_s}) 이상')
        if self.gap_s < 0.0:
            raise ValueError(f'gap_s는 0 이상: {self.gap_s}')


@dataclass(frozen=True)
class Announcement:
    robot_id: str
    n: int                 # 이번 대기에서 몇 번째 알림 (1부터)
    t: float               # 낸 시각 [s]
    wait_start: float      # 이번 손님 대기 시작 [s]
    track_id: int = -1
    kind: str = KIND_GUEST_WAIT
    text: str = TEXT

    def to_json(self) -> str:
        return json.dumps({'robot_id': self.robot_id, 'kind': self.kind, 'n': self.n, 't': round(self.t, 2),
                           'wait_start': round(self.wait_start, 2), 'track_id': self.track_id,
                           'text': self.text}, ensure_ascii=False)


@dataclass
class GuestAnnouncer:
    robot_id: str
    params: AnnounceParams = field(default_factory=AnnounceParams)
    wait_start: Optional[float] = None
    last_seen: float = -math.inf       # 마지막으로 WAIT_GUEST를 본 시각
    last_sent: float = -math.inf
    n: int = 0
    total: int = 0                     # 모든 대기에서 낸 알림 수

    def update(self, now: float, reason: str, track_id: int = -1) -> Optional[Announcement]:
        """이번에 낼 알림 (없으면 None)."""
        p = self.params
        if reason != WAIT_GUEST:
            if self.wait_start is not None and now - self.last_seen > p.gap_s:
                self.wait_start, self.n = None, 0           # 대기 끝
            return None
        if self.wait_start is not None and now - self.last_seen > p.gap_s:
            self.wait_start, self.n = None, 0               # 오래 끊겼다 다시: 새 대기
        self.last_seen = now
        if self.wait_start is None:
            self.wait_start = now
        if self.n == 0:
            if now - self.wait_start < p.first_s - 1e-9:
                return None                                 # 지나가는 손님일 수 있다
        elif now - self.last_sent < min(p.repeat_s * 2 ** (self.n - 1), p.repeat_max_s) - 1e-9:
            return None
        self.n += 1
        self.total += 1
        self.last_sent = now
        return Announcement(self.robot_id, self.n, now, self.wait_start, int(track_id))
