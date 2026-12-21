"""system.launch.py가 쓰는 로봇 목록·좌표 변환. rclpy와 launch를 import하지 않아 ROS 없이 테스트한다."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import yaml


@dataclass(frozen=True)
class RobotSpawn:
    name: str
    # world 좌표 스폰 자세
    x: float
    y: float
    yaw: float


def load_robots(path: str, count: int) -> list[RobotSpawn]:
    """config/robots.yaml에서 앞의 count대를 읽는다. 모자라면 ValueError."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    robots = [RobotSpawn(str(name), float(p[0]), float(p[1]), float(p[2]))
              for name, p in (data.get('robots') or {}).items()]
    if count < 1:
        raise ValueError(f'num_robots는 1 이상이어야 한다: {count}')
    if count > len(robots):
        raise ValueError(f'num_robots={count}인데 {path}에는 {len(robots)}대뿐이다')
    return robots[:count]


def world_to_map(x: float, y: float, yaw: float, map_origin_in_world: Sequence[float]) -> tuple[float, float, float]:
    """world 좌표 자세를 map 좌표로. map_origin_in_world는 world에서 본 map 원점 [x, y, yaw]."""
    ox, oy, oyaw = map_origin_in_world
    dx, dy = x - ox, y - oy
    c, s = math.cos(-oyaw), math.sin(-oyaw)
    rel_yaw = math.atan2(math.sin(yaw - oyaw), math.cos(yaw - oyaw))
    return c * dx - s * dy, s * dx + c * dy, rel_yaw


def encoder_seed(run_seed: int, index: int) -> int:
    """로봇별 엔코더 노이즈 seed. 실행 seed가 0이면 0(amr_odometry에서 "매번 무작위")을 그대로 넘긴다.

    하네스는 seed를 1부터 준다. 로봇마다 노이즈가 독립이도록 실행 seed마다 다른 구간을 쓴다.
    """
    return 0 if run_seed == 0 else run_seed * 100 + index + 1


def _segment_distance(p, a, b) -> float:
    (px, py), (ax, ay), (bx, by) = p, a, b
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def obstacle_clearance(x: float, y: float, obstacle: dict) -> float:
    """world 좌표 점에서 동적 장애물 하나의 활동 범위까지 거리 (m). 범위 안이면 0.

    amr_gazebo config/dynamic_obstacles.yaml 형식: pattern이 random이면 waypoints를 감싼 사각형이 활동 범위이고,
    straight·curve·stand면 waypoints를 잇는 경로다. routine(식당 일과 손님)은 spawn에서 steps의 path를 차례로 이은 경로다.
    """
    if obstacle.get('pattern') == 'routine':
        points = [(float(obstacle['spawn']['x']), float(obstacle['spawn']['y']))]
        points += [(float(p[0]), float(p[1])) for step in obstacle['steps'] for p in step['path']]
    else:
        points = [(float(w['x']), float(w['y'])) for w in obstacle['waypoints']]
    if obstacle.get('pattern') == 'random':
        xs, ys = [p[0] for p in points], [p[1] for p in points]
        dx = max(min(xs) - x, 0.0, x - max(xs))
        dy = max(min(ys) - y, 0.0, y - max(ys))
        return math.hypot(dx, dy)
    if len(points) == 1:
        return math.hypot(x - points[0][0], y - points[0][1])
    return min(_segment_distance((x, y), a, b) for a, b in zip(points, points[1:]))


def cmd_vel_chain(zone_client: bool, safety: bool) -> dict:
    """켜진 단계만 이어서 마지막 출력이 항상 cmd_vel(Gazebo 브리지)이 되게 하는 속도 토픽 이름.

    체인: cmd_vel_nav(Nav2) → 구역 클라이언트 → cmd_vel_zone_limited → 안전 노드 → cmd_vel.
    식당은 Nav2 안에서 controller_server → cmd_vel_controller → 속도 평활기 → cmd_vel_nav다 (smoother_topics).
    안전 노드가 최종 cmd_vel을 내는 것이 원칙이다 (9/28 회의). 둘 다 없으면 Nav2가 cmd_vel을 바로 낸다.
    식당은 safety.launch.py가 안전 노드 바로 앞에 탈출 노드를 끼운다(safety_in → escape → cmd_vel_escape → 안전 노드).
    탈출 명령도 안전 노드를 거친다 (amr_safety escape.py).
    """
    return {
        'nav_out': 'cmd_vel_nav' if (zone_client or safety) else 'cmd_vel',
        'zone_out': 'cmd_vel_zone_limited' if safety else 'cmd_vel',
        'safety_in': 'cmd_vel_zone_limited' if zone_client else 'cmd_vel_nav',
    }


# 속도 평활기(nav2_velocity_smoother, 식당 프로필)를 켜면 controller_server는 이 토픽으로 내고, 평활기가 받아 가속을 묶은 뒤
# cmd_vel_chain()의 nav_out(사슬 시작)으로 낸다. 복구 행동(behavior_server)·도킹 서버는 그대로 nav_out으로 바로 낸다
CONTROLLER_CMD_VEL = 'cmd_vel_controller'


def smoother_topics(nav_out: str) -> dict:
    """controller_server → 평활기 → nav_out. 평활기가 사슬 앞에 끼어도 nav_out 뒤(구역 클라이언트·안전 노드)는 그대로다.

    Nav2 Humble velocity_smoother는 cmd_vel을 받아 cmd_vel_smoothed로 내므로 둘 다 리맵한다.
    """
    return {'controller_out': CONTROLLER_CMD_VEL, 'smoother_in': CONTROLLER_CMD_VEL, 'smoother_out': nav_out}


def world_to_map_tf_args(map_origin_in_world: Sequence[float]) -> list[str]:
    """static_transform_publisher 인자: world → map (map 원점이 world의 어디인지).

    zones.yaml처럼 world 좌표로 적은 설정을 map 좌표로 바꿀 때, 각자 원점 값을 복사하지 않고 이 TF를 조회하게 한다.
    """
    x, y, yaw = (float(v) for v in map_origin_in_world)
    return ['--x', repr(x), '--y', repr(y), '--z', '0.0', '--yaw', repr(yaw),
            '--frame-id', 'world', '--child-frame-id', 'map']
