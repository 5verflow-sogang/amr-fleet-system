"""작업 할당. 설계는 amr_fleet_core README '작업 할당' 절."""

from .common import check_unique_ids, filter_candidates, sort_by_priority
from .cost import CongestedArea, euclidean_cost, make_congestion_cost, segment_length_in_rect
from .hungarian import assign_hungarian
from .load_balance import assign_load_balance
from .nearest import assign_nearest
from .types import PICKUP_TYPES, Aging, AssignmentResult, CostFn, FeasibleFn, RobotInfo, TaskInfo, has_pickup

# amr_fleet_manager 파라미터 assignment.algorithm 값 -> 함수
ALGORITHMS = {
    'nearest': assign_nearest,
    'load_balance': assign_load_balance,
    'hungarian': assign_hungarian,
}

# amr_fleet_manager 파라미터 assignment.cost_fn 값
# route_time: 정적 지도 경로 시간 [s] (route.RoutePlanner, 명세 C.2). Dispatcher.set_route_planner로 지도를 넣는다
COST_FNS = ('euclidean', 'congestion', 'route_time')

__all__ = [
    'ALGORITHMS',
    'PICKUP_TYPES',
    'Aging',
    'AssignmentResult',
    'COST_FNS',
    'CongestedArea',
    'CostFn',
    'FeasibleFn',
    'RobotInfo',
    'TaskInfo',
    'assign_hungarian',
    'assign_load_balance',
    'assign_nearest',
    'check_unique_ids',
    'euclidean_cost',
    'filter_candidates',
    'make_congestion_cost',
    'segment_length_in_rect',
    'sort_by_priority',
]
