"""관제 토픽을 RViz 오른쪽 창에 `ros2 topic echo`처럼 보여 줄 줄로 바꾼다 (실시간 시연, 12/06 연우 1안).

ROS 없이 메시지 모양(필드 이름)만 쓴다 — 시험은 가짜 메시지로 한다.
  /fleet/task_assignments  배정·취소           → "amr_04 ASSIGN DELIVERY stall_6 -> t02"
  /fleet/task_status       싣기·내리기·충전, 완료·실패 → "amr_02 IN_PROGRESS unloading"
  /fleet/robot_states      충전 모드로 들고 날 때  → "amr_01 mode BUSY -> CHARGING batt 31.0%"
  /fleet/events            관제 예외 관리         → "amr_05 episode_start action=none reason=MOVING"
화면이 시끄러워지는 것은 뺀다: 복귀 작업, 이동·정렬 단계, 같은 단계 되풀이.
"""
import json

MODE = {0: 'IDLE', 1: 'BUSY', 2: 'CHARGING', 3: 'ERROR', 4: 'ESTOP'}
STATE = {0: 'PENDING', 1: 'IN_PROGRESS', 2: 'COMPLETED', 3: 'FAILED'}
TTYPE = {0: 'DELIVERY', 1: 'CHARGE', 2: 'RETURN', 3: 'COLLECT'}
SHOWN_PHASES = ('loading', 'unloading', 'charging')


class TopicLog:
    """메시지를 받아 (시뮬 시각, 토픽, 필드 요약)을 쌓는다."""

    def __init__(self, keep=50):
        self.lines = []
        self.keep = keep
        self.task_type = {}     # task_id → task_type
        self.phase = {}         # task_id → (state, phase)
        self.mode = {}          # robot_id → mode
        self.seen = set()       # (robot_id, assignment_id): 서버는 ack가 올 때까지 같은 배정을 다시 보낸다

    def add(self, t, topic, text):
        self.lines.append((t, topic, text))
        del self.lines[:-self.keep]

    def on_assignment(self, t, m):
        key = (m.robot_id, m.assignment_id)
        if key in self.seen:
            return                                   # 다시 보낸 같은 배정
        self.seen.add(key)
        tk = m.task
        if m.action == 1:                            # 취소는 task_id만 채워 온다 → 아는 종류로 적는다
            typ = self.task_type.get(tk.task_id)
            if typ == 2:
                return
            self.add(t, '/fleet/task_assignments', f'{m.robot_id} CANCEL {TTYPE.get(typ, "TASK")} {tk.task_id}')
            return
        self.task_type[tk.task_id] = tk.task_type
        if tk.task_type == 2:
            return                                   # 복귀는 생략
        route = f'{tk.pickup_station_id or "-"} -> {tk.dropoff_station_id or "-"}'
        self.add(t, '/fleet/task_assignments', f'{m.robot_id} ASSIGN {TTYPE.get(tk.task_type, tk.task_type)} {route}')

    def on_status(self, t, m):
        key = (m.state, m.phase)
        if self.phase.get(m.task_id) == key:
            return
        self.phase[m.task_id] = key
        if self.task_type.get(m.task_id) == 2 or m.state == 0:
            return
        if m.state == 1 and m.phase not in SHOWN_PHASES:
            return                                   # 이동·정렬 단계는 생략 (배정 줄이 밀려나지 않게)
        self.add(t, '/fleet/task_status', f'{m.robot_id} {STATE.get(m.state, m.state)} {m.phase or ""}'.rstrip())

    def on_state(self, t, m):
        prev = self.mode.get(m.robot_id)
        self.mode[m.robot_id] = m.mode
        if prev is not None and prev != m.mode and 2 in (prev, m.mode):
            self.add(t, '/fleet/robot_states',
                     f'{m.robot_id} mode {MODE.get(prev, prev)} -> {MODE.get(m.mode, m.mode)} batt {m.battery_percent:.1f}%')

    def on_event(self, t, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        if not isinstance(d, dict):
            return
        if d.get('event') == 'episode_start' or d.get('action') not in (None, '', 'none'):
            rid = d.get('robot') or d.get('robot_id', '')
            self.add(t, '/fleet/events',
                     f'{rid} {d.get("event", "")} action={d.get("action", "")} reason={d.get("reason", "")}')

    def recent(self, n):
        return self.lines[-n:]


def stamp(t):
    return f'[{int(t) // 60:02d}:{t % 60:04.1f}]'


def right_panel_text(lines):
    """1안: 터미널처럼 새 줄이 아래."""
    body = '\n\n'.join(f' {stamp(t)} {topic}\n    {text}' for t, topic, text in lines)
    return ' $ ros2 topic echo /fleet/*\n\n' + body
