"""wait 주행을 핵심 요청이 정해진 단계에 닿으면 끝내는 판정 (drive.py stop_on_t0_phase). ROS 없이 돈다.

장면 스크립트(demo_scene.py)는 핵심 요청을 낼 때 /demo/t0(std_msgs/Header, frame_id = 그 작업 id)을 낸다.
그 작업이 /fleet/task_status에서 phase 중 하나를 처음 보고하면 reached가 된다.
/demo/t0보다 상태가 먼저 와도(녹화 쪽 구독 순서) 기억해 두었다가 맞춘다.
"""

from __future__ import annotations

from typing import Iterable, Optional


class OrderPhaseStop:
    def __init__(self, phases: Iterable[str]):
        self.phases = {p.strip() for p in phases if p and p.strip()}
        if not self.phases:
            raise ValueError('stop_on_t0_phase: 단계 이름이 하나 이상 필요하다 (예: loading)')
        self.task: Optional[str] = None
        self.reached = False
        self._seen: set[str] = set()      # /demo/t0 전에 그 단계를 보고한 작업 id

    @classmethod
    def parse(cls, text) -> Optional['OrderPhaseStop']:
        """'loading' 또는 'loading,unloading' → 판정기. 비었으면 None (끔)."""
        text = str(text or '').strip()
        return cls(text.split(',')) if text else None

    def on_t0(self, task_id: str) -> None:
        if self.task is None and task_id:
            self.task = task_id
            if task_id in self._seen:
                self.reached = True

    def on_status(self, task_id: str, phase: str) -> None:
        if phase not in self.phases:
            return
        if self.task is None:
            self._seen.add(task_id)
        elif task_id == self.task:
            self.reached = True
