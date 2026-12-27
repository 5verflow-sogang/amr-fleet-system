"""관제 콜백 하나의 예외로 노드 전체가 죽지 않게 감싼다 (12/5 4시간 새 눈 검토 C-2).

rclpy는 콜백 예외를 spin 밖으로 올려 노드를 끝낸다. 관제(fleet_manager)는 하나뿐이고 launch에 다시 띄우기(respawn)도 없어,
4시간 판에서 콜백 한 번의 예외(예: 드문 상태 조합의 KeyError)가 남은 시간 내내 배정 0을 만든다.

다시 띄우기를 넣지 않은 까닭: 다시 뜬 관제는 작업·구역 장부가 비어 있다(docs/architecture.md, README '서버 강제종료').
로봇이 이미 들어가 있는 구역을 다른 로봇에게 허가할 수 있어 안전이 깨지고, 들고 있던 주문은 조용히 사라진다.
그래서 예외는 여기서 잡아 Traceback을 남기고 다음 주기에 계속 돌며, 프로세스 죽음(OOM 등)은 판정에서 판 실패로 드러낸다.

같은 콜백이 매 주기 같은 예외를 내면 로그가 넘치므로 콜백마다 처음 LOG_FIRST번과 그 뒤 LOG_EVERY번마다만 남긴다.
판정은 '관제 콜백 예외' 줄 수로 본다 (0이 정상).
"""

from __future__ import annotations

import functools
import traceback
from typing import Callable

LOG_FIRST = 3
LOG_EVERY = 100
LOG_PREFIX = '관제 콜백 예외'


def guarded(fn: Callable, log_error: Callable[[str], None], counts: dict) -> Callable:
    """fn을 감싼다: Exception이면 counts[이름]을 올리고 log_error로 Traceback을 남긴 뒤 None을 돌려준다.
    KeyboardInterrupt 같은 BaseException(종료 신호)은 그대로 올린다."""
    name = getattr(fn, '__qualname__', None) or getattr(fn, '__name__', None) or repr(fn)

    @functools.wraps(fn)
    def run(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        except Exception:                      # noqa: BLE001 - 관제는 끝까지 돌아야 한다 (모듈 설명)
            n = counts[name] = counts.get(name, 0) + 1
            if n <= LOG_FIRST or n % LOG_EVERY == 0:
                log_error(f'{LOG_PREFIX} {name} ({n}번째, 관제는 계속 돈다):\n{traceback.format_exc()}')
            return None
    return run
