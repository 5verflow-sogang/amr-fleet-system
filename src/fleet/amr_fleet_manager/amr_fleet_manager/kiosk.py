"""테이블 키오스크 (식당·푸드코트): 손님이 테이블 화면에서 낸 요청을 관제 작업으로 바꾸고, 테이블별 진행 단계를 만든다.

손님이 테이블에서 하는 일 (실제 테이블오더 + 서빙 로봇 매장: 태블릿 메뉴판 주문 → 주방 조리 → 로봇 서빙, 빈 그릇 회수, 호출벨):
- 주문(order): 매장(stall) 하나 이상을 고른다. 매장마다 배달 작업 1건(매장 픽업 → 이 테이블 하역)을 낸다.
  푸드코트는 한 주문이 여러 매장에 걸치고 로봇 한 대는 한 번에 한 매장만 들르므로(Task 픽업 1곳) 매장마다 나눈다.
- 빈 그릇 회수(collect): 이 테이블 → 가장 가까운 퇴식구 작업 1건. 이미 진행 중인 회수가 있으면 새로 내지 않는다(같은 테이블 두 번 누름).
- 조리: 주문을 받으면 매장이 cook_s 동안 조리한 뒤에 배달 작업을 낸다 (로봇이 매장 앞에서 조리를 기다리며 길을 막지 않게).
- 주고받기(handoff): 로봇이 테이블에 닿으면 손님이 음식을 꺼내고 '받았어요'(배달), 빈 그릇을 올리고 '보내기'(회수)를 누른다.
  /fleet/handoff_done 신호(by guest)가 되어 로봇(amr_bt handoff_confirm)이 떠난다. 매장·퇴식구 쪽은 직원 몫이다.
- 직원 호출(staff): 로봇 일이 아니다. 호출을 기록해 상태에 싣고 직원 화면(관제 대시보드)이 받게 한다.
- 내 주문 보기: 작업표(/fleet/task_table)와 작업 상태(/fleet/task_status)로 작업마다 손님 말 단계를 만든다.

이 모듈은 rclpy 없이 돈다 (test/test_kiosk.py). ROS 연결은 table_kiosk_node.py.
작업 id는 kiosk_<테이블>_<주문 번호>_<매장 또는 collect>라 노드가 다시 떠도 작업표만 보고 테이블별 주문을 되살린다.
"""

from __future__ import annotations

import math
import re
import uuid
from dataclasses import dataclass, field
from typing import Iterable, Optional

TYPE_DELIVERY, TYPE_COLLECT = 0, 3          # amr_msgs/msg/Task.TYPE_*
ITEM_NONE, ITEM_SMALL = 0, 1                # amr_msgs/msg/Task.ITEM_*
STATE_PENDING, STATE_IN_PROGRESS, STATE_COMPLETED, STATE_FAILED = 0, 1, 2, 3   # TaskStatus.STATE_*

PREFIX = 'kiosk_'
TASK_ID_RE = re.compile(r'^kiosk_(?P<table>[A-Za-z0-9]+)_(?P<order>[0-9a-f]{8})_(?P<what>.+)$')

# 손님에게 보이는 단계 (화면 문구는 kiosk.html). 순서가 곧 진행 정도다
STAGES = ('cooking', 'received', 'assigned', 'loading', 'coming', 'arrived', 'done')
FAILED = 'failed'


@dataclass(frozen=True)
class KioskConfig:
    stalls: dict[str, str]                  # 매장 스테이션 → 이름 (한식 등)
    tables: tuple[str, ...]                 # 키오스크가 있는 테이블 스테이션
    returns: tuple[str, ...]                # 퇴식구 스테이션 (회수 하역)
    deliver_priority: int = 100             # 대시보드 서빙 호출과 같다 (dashboard/index.html DELIVER_PRIORITY)
    collect_priority: int = 200             # 대시보드 회수 호출과 같다 (collect_priority 기본)
    max_stalls: int = 3                     # 한 주문의 매장 수 상한 (오조작으로 로봇 6대를 부르지 않게)
    keep_done_s: float = 300.0              # 끝난 주문을 화면에 남기는 시간
    staff_call_s: float = 120.0             # 직원 호출 표시 시간 (직원 화면이 끄기 전까지의 상한)
    recent_results: int = 20                # 상태에 싣는 최근 요청 결과 수
    resend_after_s: float = 10.0            # 낸 작업이 이만큼 작업표에 안 보이면 같은 작업을 다시 낸다 (서버 재시작·유실)
    max_resends: int = 3                    # 그래도 안 보이면 failed (직원이 가져다준다)
    # 주문을 받은 뒤 배달 작업을 내기까지 [s] (매장 조리 시간). 0이면 바로 낸다. 실제 값은 시연 이야기가 정한다
    cook_s: float = 0.0


@dataclass
class TaskView:
    task_id: str
    kind: str                               # order | collect
    stall: str                              # 주문이면 매장, 회수면 퇴식구
    created: float
    state: Optional[int] = None             # 작업표 state (아직 작업표에 없으면 None)
    assignee: str = ''
    phase: str = ''
    loaded: bool = False                    # 픽업(싣기)을 지났다 - 그 뒤 docking은 하역 도킹
    ended_at: Optional[float] = None
    stage_since: float = 0.0
    phase_robot: str = ''                   # phase를 보고한 로봇 (담당이 바뀌면 지난 단계를 지운다)
    spec: Optional[dict] = None             # 이 노드가 낸 작업 (다시 내기용). 되살린 작업은 None
    seen_at: Optional[float] = None         # 작업표에서 마지막으로 본 시각
    sent_at: float = 0.0
    resends: int = 0
    lost: bool = False                      # 다시 내도 작업표에 안 나타났다
    cook_until: Optional[float] = None      # 조리 중이면 끝나는 시각 (그때 작업을 낸다)
    handoff_sent: bool = False              # 손님이 '받았어요'·'보내기'를 눌렀다 (이 로봇의 이 머묾)
    _stage: str = 'received'

    def terminal(self) -> bool:
        return self.state in (STATE_COMPLETED, STATE_FAILED) or self.lost

    def stage(self) -> str:
        if self.cook_until is not None:
            return 'cooking'
        if self.state == STATE_COMPLETED:
            return 'done'
        if self.state == STATE_FAILED or self.lost:
            return FAILED
        if not self.assignee:
            return 'received'
        p = self.phase
        if self.loaded:
            # 실은 뒤: 같은 로봇이 실은 채로 다시 맡아도(retry_loaded_on_same_robot) 매장으로 돌아간 것처럼 보이지 않게
            return 'arrived' if p in ('unloading', 'docking') else 'coming'
        if p in ('loading', 'docking'):
            return 'loading'
        return 'assigned'

    def reset_progress(self):
        self.phase, self.loaded, self.phase_robot = '', False, ''
        self.handoff_sent = False

    def guest_phase(self) -> Optional[str]:
        """손님이 끝낼 차례면 그 단계 (배달 = 테이블 하역 unloading, 회수 = 테이블 적재 loading). 아니면 None.
        도킹 중에도 차례로 본다 - 로봇이 손님 앞에 섰다 (신호는 로봇이 그 단계에 들어가면 쓴다)."""
        stage = self.stage()
        if self.kind == 'order' and stage == 'arrived':
            return 'unloading'
        if self.kind == 'collect' and stage == 'loading':
            return 'loading'
        return None


@dataclass
class Order:
    order_id: str
    table: str
    kind: str
    created: float
    tasks: list[str] = field(default_factory=list)


def parse_task_id(task_id: str) -> Optional[tuple[str, str, str]]:
    """kiosk_<테이블>_<주문>_<무엇> → (테이블, 주문 번호, 무엇). 키오스크 작업이 아니면 None."""
    m = TASK_ID_RE.match(task_id or '')
    return (m['table'], m['order'], m['what']) if m else None


def nearest(stations: dict, origin: str, names: Iterable[str]) -> str:
    ox, oy = stations[origin][0], stations[origin][1]
    return min(names, key=lambda n: (math.hypot(stations[n][0] - ox, stations[n][1] - oy), n))


class Kiosk:
    """요청 → 작업, 작업표·상태 → 테이블별 화면 자료. 시각은 호출하는 쪽이 준다 (노드 시계)."""

    def __init__(self, config: KioskConfig, stations: dict):
        missing = [n for n in (*config.stalls, *config.tables, *config.returns) if n not in stations]
        if missing:
            raise ValueError(f'stations 파일에 없는 스테이션: {sorted(missing)}')
        if not config.returns:
            raise ValueError('퇴식구(returns)가 하나는 있어야 한다')
        self.config = config
        self.stations = stations
        self.orders: dict[str, Order] = {}
        self.tasks: dict[str, TaskView] = {}
        self.staff_calls: dict[str, float] = {}           # 테이블 → 호출 시각
        self.results: list[dict] = []
        self._seen_requests: dict[str, dict] = {}         # request_id → 결과 (두 번 눌림·재전송)

    # ---- 요청 ----

    def handle(self, request: dict, now: float, server_ready: bool = True) -> tuple[dict, list[dict]]:
        """키오스크 요청 1건 → (결과, 낼 작업 목록). 작업은 Task 필드 이름의 dict (pose 대신 스테이션 이름).

        결과 code: accepted · duplicate(같은 요청 또는 진행 중인 회수·호출) · invalid · server_unavailable
        """
        rid = str(request.get('request_id') or '')
        if rid and rid in self._seen_requests:
            result, tasks = {**self._seen_requests[rid], 'code': 'duplicate', 'at': now}, []
        else:
            result, tasks = self._handle(request, now, server_ready)
            result['request_id'] = rid
            result['at'] = now
            # 서버가 없어서 못 받은 요청은 같은 id로 다시 눌러도 되게 기억하지 않는다
            if rid and result['code'] != 'server_unavailable':
                self._seen_requests[rid] = result
        # 화면은 자기 request_id의 결과를 보고 알림을 띄운다 (두 번 눌림도 "이미 받은 주문")
        self.results = (self.results + [result])[-self.config.recent_results:]
        return result, tasks

    def _handle(self, request: dict, now: float, server_ready: bool) -> tuple[dict, list[dict]]:
        table = str(request.get('table') or '')
        kind = str(request.get('kind') or '')
        base = {'table': table, 'kind': kind}
        if table not in self.config.tables:
            return {**base, 'code': 'invalid', 'message': f'모르는 테이블: {table}'}, []
        if kind == 'staff':
            if table in self.staff_calls and now - self.staff_calls[table] < self.config.staff_call_s:
                return {**base, 'code': 'duplicate', 'message': '이미 직원을 불렀다'}, []
            self.staff_calls[table] = now
            return {**base, 'code': 'accepted'}, []
        if kind == 'handoff':
            return self._handoff(table, str(request.get('task_id') or ''), base), []
        if kind not in ('order', 'collect'):
            return {**base, 'code': 'invalid', 'message': f'모르는 요청: {kind}'}, []
        if not server_ready:
            return {**base, 'code': 'server_unavailable', 'message': '관제 서버 연결 없음'}, []
        order_id = uuid.uuid4().hex[:8]
        if kind == 'collect':
            active = self.active_collect(table)
            if active:
                return {**base, 'code': 'duplicate', 'order_id': active, 'message': '회수가 이미 진행 중'}, []
            ret = nearest(self.stations, table, self.config.returns)
            task = self._task(table, order_id, 'collect', TYPE_COLLECT, ITEM_NONE, table, ret,
                              self.config.collect_priority, now)
            self._add_order(order_id, table, kind, now, [(task, ret)])
            return {**base, 'code': 'accepted', 'order_id': order_id}, [task]
        stalls = request.get('stalls') or []
        if not isinstance(stalls, list) or not stalls:
            return {**base, 'code': 'invalid', 'message': '매장을 하나 이상 고른다'}, []
        stalls = list(dict.fromkeys(str(s) for s in stalls))   # 같은 매장 두 번은 한 번 (한 로봇이 한 번에 싣는다)
        unknown = [s for s in stalls if s not in self.config.stalls]
        if unknown:
            return {**base, 'code': 'invalid', 'message': f'모르는 매장: {unknown}'}, []
        if len(stalls) > self.config.max_stalls:
            return {**base, 'code': 'invalid', 'message': f'매장은 {self.config.max_stalls}곳까지'}, []
        made = [(self._task(table, order_id, s, TYPE_DELIVERY, ITEM_SMALL, s, table, self.config.deliver_priority, now), s)
                for s in stalls]
        cook = self.config.cook_s > 0
        self._add_order(order_id, table, kind, now, made, cook_until=now + self.config.cook_s if cook else None)
        return {**base, 'code': 'accepted', 'order_id': order_id, 'stalls': stalls}, [] if cook else [t for t, _ in made]

    def _handoff(self, table: str, task_id: str, base: dict) -> dict:
        """손님이 '받았어요'(배달)·'보내기'(회수)를 눌렀다 → 결과에 /fleet/handoff_done 신호(signal)를 싣는다."""
        view = self.tasks.get(task_id)
        base = {**base, 'task_id': task_id}
        if view is None or (parse_task_id(task_id) or ('',))[0] != table:
            return {**base, 'code': 'invalid', 'message': '이 테이블 주문이 아니다'}
        phase = view.guest_phase()
        if phase is None or not view.assignee:
            return {**base, 'code': 'invalid', 'message': '로봇이 아직 테이블에 없다'}
        if view.handoff_sent:
            return {**base, 'code': 'duplicate', 'message': '이미 보냈다'}
        view.handoff_sent = True
        return {**base, 'code': 'accepted', 'signal': {
            'robot_id': view.assignee, 'task_id': task_id, 'phase': phase, 'by': 'guest', 'station': table}}

    def _task(self, table, order_id, what, task_type, item, pickup, dropoff, priority, now) -> dict:
        return {'task_id': f'{PREFIX}{table}_{order_id}_{what}', 'task_type': task_type, 'item_type': item,
                'pickup_station_id': pickup, 'dropoff_station_id': dropoff, 'priority': priority, 'created': now}

    def _add_order(self, order_id, table, kind, now, made, cook_until=None):
        order = Order(order_id, table, kind, now)
        for task, stall in made:
            order.tasks.append(task['task_id'])
            view = TaskView(task['task_id'], kind, stall, now, stage_since=now, spec=task, sent_at=now,
                            cook_until=cook_until)
            view._stage = view.stage()
            self.tasks[task['task_id']] = view
        self.orders[order_id] = order

    def due_cooked(self, now: float) -> list[dict]:
        """조리가 끝난 품목의 배달 작업 (이제 낸다). 노드가 서버를 찾았을 때만 부른다 - 못 찾으면 조리는 끝나도 기다린다."""
        out = []
        for view in self.tasks.values():
            if view.cook_until is not None and now >= view.cook_until:
                view.cook_until = None
                view.sent_at = now
                view.spec = {**view.spec, 'created': now}
                self._set(view, now=now)
                out.append(view.spec)
        return out

    def active_collect(self, table: str) -> Optional[str]:
        for order in self.orders.values():
            if order.table == table and order.kind == 'collect' and any(
                    self.tasks[t].stage() not in ('done', FAILED) for t in order.tasks):
                return order.order_id
        return None

    def clear_staff_call(self, table: str) -> bool:
        return self.staff_calls.pop(table, None) is not None

    # ---- 관제 쪽 소식 ----

    def on_table(self, records: Iterable[tuple[str, str, int, str, str]], now: float):
        """작업표 행 (task_id, assignee, state, pickup, dropoff). 노드가 다시 떴으면 키오스크 작업을 되살린다."""
        for task_id, assignee, state, pickup, dropoff in records:
            parsed = parse_task_id(task_id)
            if parsed is None:
                continue
            view = self.tasks.get(task_id)
            if view is None:
                # 끝난 작업은 되살리지 않는다: 서버는 끝난 손님 작업을 작업표에서 지우지 않으므로, 되살리면 오래 끝난
                # 주문이 지운 뒤 1 s 만에(또는 노드를 다시 띄우면 4시간치가 한꺼번에) 새 주문처럼 다시 뜬다
                if state in (STATE_COMPLETED, STATE_FAILED):
                    continue
                view = self._restore(task_id, parsed, pickup, dropoff, now)
                if view is None:
                    continue
            view.seen_at = now
            if view.terminal():
                continue          # 끝은 되돌리지 않는다 (로봇 완료 보고가 작업표보다 먼저 와 done → arrived로 깜빡임)
            if not assignee:
                view.reset_progress()          # 실패 뒤 다시 큐에
                view.assignee = ''
            elif assignee != view.phase_robot and view.phase_robot and state == STATE_PENDING:
                view.reset_progress()          # 다른 로봇이 새로 맡았고 아직 시작 전 (1 s 사이 재배정)
                view.assignee = assignee
            elif not view.phase_robot:
                view.assignee = assignee
            self._set(view, state=state, now=now)

    def on_status(self, task_id: str, robot_id: str, state: int, phase: str, now: float):
        view = self.tasks.get(task_id)
        if view is None or view.terminal():
            return
        if robot_id and state in (STATE_PENDING, STATE_IN_PROGRESS):
            if robot_id != view.phase_robot:
                view.reset_progress()          # 담당이 바뀌었다: 옛 로봇의 '실음'이 새 로봇의 매장 도킹을 '도착'으로 만들지 않게
                view.phase_robot = robot_id
            view.assignee = robot_id
        if state == STATE_IN_PROGRESS:
            view.phase = phase
            if phase in ('move_to_dropoff', 'unloading'):
                view.loaded = True
        # 실패 보고 뒤 서버가 다시 큐에 넣으면 작업표가 PENDING·담당 없음으로 바로잡는다. 여기서는 끝(완료)만 바로 반영한다
        if state == STATE_COMPLETED:
            self._set(view, state=state, now=now)
        else:
            self._set(view, now=now)

    def _restore(self, task_id, parsed, pickup, dropoff, now) -> Optional[TaskView]:
        table, order_id, what = parsed
        if table not in self.config.tables:
            return None
        kind = 'collect' if what == 'collect' else 'order'
        stall = dropoff if kind == 'collect' else pickup
        # 화면에 이름이 나가므로 설정에 있는 매장·퇴식구만 받는다
        if stall not in (self.config.returns if kind == 'collect' else self.config.stalls):
            return None
        order = self.orders.setdefault(order_id, Order(order_id, table, kind, now))
        order.tasks.append(task_id)
        view = TaskView(task_id, kind, stall, now, stage_since=now)
        self.tasks[task_id] = view
        return view

    def due_resends(self, now: float) -> list[dict]:
        """낸 뒤 resend_after_s 넘게 작업표에 안 보이는 작업 (서버가 다시 떠서 장부가 비었거나 처음 Task를 잃었다).
        같은 task_id로 다시 낸다 - 서버는 이미 받은 task_id를 무시하므로 겹치지 않는다. max_resends 뒤에는 failed.
        노드가 서버를 찾았을 때만 부른다."""
        out = []
        for view in self.tasks.values():
            if view.spec is None or view.terminal() or view.cook_until is not None:
                continue
            last = max(view.seen_at or 0.0, view.sent_at)
            if now - last < self.config.resend_after_s:
                continue
            if view.resends >= self.config.max_resends:
                view.lost = True
                self._set(view, now=now)
                continue
            view.resends += 1
            view.sent_at = now
            view.reset_progress()
            view.assignee = ''
            self._set(view, now=now)
            out.append(view.spec)
        return out

    def _set(self, view: TaskView, now: float, state: Optional[int] = None):
        if state is not None:
            view.state = state
        stage = view.stage()
        if stage != view._stage:
            view._stage, view.stage_since = stage, now
        if stage in ('done', FAILED) and view.ended_at is None:
            view.ended_at = now

    # ---- 화면 자료 ----

    def snapshot(self, now: float, server_ready: bool = True) -> dict:
        """/kiosk/status 한 번 분량: 테이블별 주문(끝난 지 keep_done_s 안)·직원 호출, 최근 요청 결과."""
        tables: dict[str, dict] = {}
        for order in sorted(self.orders.values(), key=lambda o: o.created):
            views = [self.tasks[t] for t in order.tasks]
            if all(v.ended_at is not None and now - v.ended_at > self.config.keep_done_s for v in views):
                continue
            items = [{
                'task_id': v.task_id, 'stall': v.stall,
                'name': self.config.stalls.get(v.stall, '퇴식구' if v.kind == 'collect' else v.stall),
                'stage': v.stage(), 'robot': v.assignee, 'since': round(v.stage_since, 1),
                # 손님 차례: waiting(누를 차례) · sent(눌렀다) · None
                'handoff': ('sent' if v.handoff_sent else 'waiting') if v.guest_phase() and v.assignee else None,
                **({'ready_at': round(v.cook_until, 1)} if v.cook_until is not None else {}),
            } for v in views]
            tables.setdefault(order.table, {'orders': [], 'staff_call': None})['orders'].append(
                {'order_id': order.order_id, 'kind': order.kind, 'created': round(order.created, 1), 'items': items})
        for table, at in list(self.staff_calls.items()):
            if now - at > self.config.staff_call_s:
                del self.staff_calls[table]
                continue
            tables.setdefault(table, {'orders': [], 'staff_call': None})['staff_call'] = round(at, 1)
        return {'stamp': round(now, 1), 'server': server_ready, 'tables': tables, 'results': self.results}

    def forget_old(self, now: float):
        """오래 끝난 주문을 지운다 (4시간 운용에서 기억이 늘지 않게). 화면 보관 시간의 두 배 뒤."""
        limit = 2 * self.config.keep_done_s
        for order_id, order in list(self.orders.items()):
            views = [self.tasks[t] for t in order.tasks]
            if all(v.ended_at is not None and now - v.ended_at > limit for v in views):
                for t in order.tasks:
                    self.tasks.pop(t, None)
                del self.orders[order_id]
        # 요청 id 기억은 최근 결과 수의 열 배까지만
        while len(self._seen_requests) > 10 * self.config.recent_results:
            self._seen_requests.pop(next(iter(self._seen_requests)))


def load_config(data: dict, stations: dict) -> KioskConfig:
    """config/kiosk_restaurant.yaml의 kiosk: 아래 → KioskConfig. tables는 * 패턴 목록."""
    import fnmatch
    patterns = data.get('tables') or ['t*']
    tables = tuple(sorted(n for n in stations if any(fnmatch.fnmatchcase(n, p) for p in patterns)))
    returns = tuple(sorted(n for n in stations if fnmatch.fnmatchcase(n, data.get('returns', 'return_*'))))
    keys = ('deliver_priority', 'collect_priority', 'max_stalls', 'keep_done_s', 'staff_call_s', 'recent_results', 'cook_s')
    return KioskConfig(stalls={str(k): str(v) for k, v in (data.get('stalls') or {}).items()},
                       tables=tables, returns=returns, **{k: data[k] for k in keys if k in data})
