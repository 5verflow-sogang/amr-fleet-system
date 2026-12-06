#!/usr/bin/env python3
"""실시간 시연 RViz 화면 (12/06 연우 1안: 지도 + 오른쪽 `ros2 topic echo /fleet/*` 창, 로봇은 차분한 한 색).

하네스 시나리오 demo_s3_live의 프로세스로 띄운다 (rviz_config가 비면 같이 꺼짐). 노드 하나라 DDS 참가자는 하나 늘 뿐이다.
  내는 것: /demo/markers (로봇 원통·방향·이름)  /demo/ticker (OverlayText, 오른쪽 창)
  받는 것: /fleet/task_assignments·task_status·robot_states·events
지나갈 길(/amr_NN/plan)과 지도(/map)는 RViz가 원래 토픽에서 바로 그린다.

관제 화면이라 관제가 실제로 받는 것만 그린다 (12/06 연우 "현실 관제엔 사람 표시 없지 않을까?"):
- 로봇 위치 = /fleet/robot_states (로봇이 스스로 보고한 지도 위치). Gazebo 정답 위치를 쓰지 않는다.
  보고는 로봇마다 2 Hz(amr_bt state_rate_hz)라 그대로 그리면 0.5 s마다 25 cm씩 뛴다. 보고의 속도 칸은 비어 있어
  (amr_bt publish_state가 안 채움) 앞으로 내다볼 수 없다 → DELAY_S만큼 늦게, 받은 두 보고 사이를 이어 그린다.
- 손님은 그리지 않는다. 시연 판의 관제는 손님을 Gazebo 정답 위치로 센다(혼잡도 congestion_source 기본 ground_truth) —
  현장이면 천장 CCTV 인식(/fleet/cctv_people)이 할 일이라, 정답 위치를 관제 화면에 그리면 없는 능력을 보여 주는 셈이다.
  손님은 옆 화면 Gazebo가 보여 준다.

    python3 tools/demo/live_panel.py [--rate 15] [--panel-width 560] [--panel-height 1040] [--text-size 14] [--lines 9]
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fleet_topic_log import TopicLog, right_panel_text  # noqa: E402

ROBOT_RGBA = (0.30, 0.42, 0.55, 0.95)      # 5대 모두 한 색 (연우 "휘황찬란" → 차분하게)
LABEL_RGBA = (0.15, 0.17, 0.20, 1.0)
DELAY_S = 0.6                               # 보고 간격(0.5 s)보다 조금 길게: 늘 두 보고 사이를 그린다
STALE_S = 3.0                               # 이만큼 보고가 없으면 지운다


def yaw_of(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def interp(hist, t):
    """보고 기록 [(시각, x, y, yaw), ...](시각 순)에서 t 시각 자리. 처음보다 앞이면 처음, 끝보다 뒤면 끝 자리에 둔다."""
    if t <= hist[0][0]:
        return hist[0][1:]
    for (t0, x0, y0, a0), (t1, x1, y1, a1) in zip(hist, hist[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
            d = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
            return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, a0 + d * f
    return hist[-1][1:]


def main(argv=None):
    ap = argparse.ArgumentParser(description='실시간 시연 RViz 마커·토픽 창')
    ap.add_argument('--rate', type=float, default=15.0, help='마커 주기 (Hz, 벽시계)')
    ap.add_argument('--panel-rate', type=float, default=2.0, help='창 글씨 주기 (Hz)')
    ap.add_argument('--panel-width', type=int, default=560)
    ap.add_argument('--panel-height', type=int, default=1040)
    ap.add_argument('--text-size', type=float, default=14.0)
    ap.add_argument('--lines', type=int, default=9, help='창에 보일 메시지 수')
    a = ap.parse_args(argv)

    import rclpy
    from amr_msgs.msg import RobotState, TaskAssignment, TaskStatus
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rviz_2d_overlay_msgs.msg import OverlayText
    from std_msgs.msg import String
    from visualization_msgs.msg import Marker, MarkerArray

    class LivePanel(Node):

        def __init__(self):
            super().__init__('demo_live_panel',
                             parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            self.log = TopicLog()
            self.robots = {}                         # robot_id → 최근 보고 [(보고 시각, x, y, yaw)] 3개
            rel = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
            self.mk_pub = self.create_publisher(MarkerArray, '/demo/markers', rel)
            self.ov_pub = self.create_publisher(OverlayText, '/demo/ticker', rel)
            for typ, topic, fn in ((TaskAssignment, '/fleet/task_assignments', self.log.on_assignment),
                                   (TaskStatus, '/fleet/task_status', self.log.on_status),
                                   (RobotState, '/fleet/robot_states', self.on_state),
                                   (String, '/fleet/events', self.log.on_event)):
                self.create_subscription(typ, topic, lambda m, f=fn: f(self.now_s(), m), QoSProfile(depth=50))
            # 벽시계 타이머: 시뮬 시계가 멈춰도(기동 중) 화면은 그려 둔다. 이어 그리기는 시뮬 시각으로 한다
            steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(1.0 / a.rate, self.draw, clock=steady)
            self.create_timer(1.0 / a.panel_rate, self.panel, clock=steady)

        def now_s(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_state(self, t, m):
            self.log.on_state(t, m)
            p, q = m.pose.position, m.pose.orientation
            if p.x == 0.0 and p.y == 0.0 and q.w == 1.0:
                return                                   # 위치 추정 전 보고 (amr_bt가 TF 없으면 원점을 보냄)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 or t   # 로봇이 잰 시각 (늦게 온 보고도 제자리)
            hist = self.robots.setdefault(m.robot_id, [])
            if hist and st <= hist[-1][0]:
                return
            hist.append((st, p.x, p.y, yaw_of(q.x, q.y, q.z, q.w)))
            del hist[:-3]

        def draw(self):
            now = self.now_s()
            arr = MarkerArray()

            def mk(ns, i, typ, x, y, z, yaw, sx, sy, sz, rgba, text=''):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
                m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
                m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
                m.color.r, m.color.g, m.color.b, m.color.a = rgba
                m.text = text
                m.lifetime.sec = 1                       # 이 노드가 멈추면 1 s 뒤 사라짐 (남은 유령 없음)
                arr.markers.append(m)

            for rid, hist in sorted(self.robots.items()):
                i = int(rid[-2:]) if rid[-2:].isdigit() else hash(rid) & 0xffff   # 로봇마다 고정 id (빠진 로봇이 있어도 안 섞임)
                if now - hist[-1][0] > STALE_S:
                    continue                             # 보고 끊긴 로봇은 그리지 않는다 (옛 자리에 멈춰 보이지 않게)
                x, y, yaw = interp(hist, now - DELAY_S)
                mk('robot', i, Marker.CYLINDER, x, y, 0.15, 0, 0.5, 0.5, 0.3, ROBOT_RGBA)
                mk('robot_dir', i, Marker.ARROW, x, y, 0.32, yaw, 0.38, 0.08, 0.08, (1.0, 1.0, 1.0, 0.95))
                dy = 0.6 if i % 2 else -0.6              # 홀수 번호는 위, 짝수는 아래: 대기 자리에 붙어 서도 이름이 안 겹침
                mk('robot_id', i, Marker.TEXT_VIEW_FACING, x, y + dy, 0.9, 0, 0, 0, 0.38, LABEL_RGBA, rid)
            self.mk_pub.publish(arr)

        def panel(self):
            o = OverlayText()
            o.action = OverlayText.ADD
            o.width, o.height = a.panel_width, a.panel_height
            o.horizontal_alignment, o.vertical_alignment = OverlayText.RIGHT, OverlayText.TOP
            o.horizontal_distance, o.vertical_distance = 12, 12
            o.text_size = a.text_size
            o.line_width = 2
            o.font = 'DejaVu Sans Mono'
            o.fg_color.r, o.fg_color.g, o.fg_color.b, o.fg_color.a = 0.80, 0.84, 0.88, 1.0
            o.bg_color.r, o.bg_color.g, o.bg_color.b, o.bg_color.a = 0.08, 0.09, 0.11, 0.88
            o.text = right_panel_text(self.log.recent(a.lines))
            self.ov_pub.publish(o)

    rclpy.init()
    node = LivePanel()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
