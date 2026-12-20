"""Fleet 서버의 작업·로봇 장부와 할당 명령 재전송. rclpy를 import하지 않아 ROS 없이 테스트한다.

시각(now)은 호출 측이 초 단위로 넘긴다. 노드는 배정·재전송·로봇 생존·충전 판정을 노드 시계로 잰다
(use_sim_time:=true면 시뮬레이션 시간, 가짜 로봇처럼 false면 실제 시간).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Callable, Optional

from amr_fleet_core.assignment import (ALGORITHMS, COST_FNS, Aging, CongestedArea, CostFn, RobotInfo, TaskInfo,
                                       euclidean_cost, filter_candidates, make_congestion_cost, sort_by_priority)

from amr_fleet_core.assignment.route import RoutePlanner, make_route_time_cost
from amr_fleet_core.assignment.types import MODE_CHARGING, MODE_ERROR, MODE_ESTOP, MODE_IDLE
from amr_fleet_core.charging import (PHASE_CANCEL_PENDING, PHASE_CHARGING, PHASE_DOCKING, PHASE_GO_CHARGE,
                                     PHASE_RESERVED, POLICY_OPPORTUNITY, REASON_OPPORTUNITY, REASON_REQUIRED,
                                     ChargeConfig, DemandEstimator, Station, charge_target, max_charging,
                                     nearest_free, plan_charging, predicted_idle_s, recall_key, required_robots)
from amr_fleet_core.claims import TaskClaims
from amr_fleet_core.energy import (ChargeQueue, EnergyModel, arrival_percent, charge_remaining_s, make_battery_cost,
                                   make_energy_feasible, opportunity_gain, path_m,
                                   required_percent)

# amr_msgs/msg/TaskStatus.STATE_* 와 같은 값
STATE_PENDING = 0
STATE_IN_PROGRESS = 1
STATE_COMPLETED = 2
STATE_FAILED = 3
FINISHED = (STATE_COMPLETED, STATE_FAILED)
# amr_msgs/msg/ErrorInfo.ASSIGN_CANCELED 와 같은 값. 서버가 취소한 작업의 FAILED는 다시 할당하지 않는다
ERROR_CANCELED = 103
# amr_msgs/msg/ErrorInfo.ASSIGN_TASK_TAKEN 와 같은 값. 다른 로봇이 먼저 맡아 물러난 것이라 재시도로 세지 않는다
ERROR_TASK_TAKEN = 104
# amr_msgs/msg/Task.TYPE_* 와 같은 값
TYPE_CHARGE = 1
TYPE_RETURN = 2
TYPE_COLLECT = 3   # 빈 그릇 회수: 테이블(pickup) → 반납 카트(dropoff)
# 서버가 만드는 충전·복귀 작업의 우선순위 (구역 허가 순서에서 배송보다 먼저)
CHARGE_PRIORITY = 200
# 짐을 실은 뒤의 단계 (TaskStatus.phase, 픽업이 있는 작업에서). 도킹은 픽업·하역 양쪽에 있어 넣지 않는다
LOADED_PHASES = ('loading', 'move_to_dropoff', 'unloading')
# 싣기를 끝내고 떠난 단계 (TaskEntry.departed)
DEPARTED_PHASES = ('move_to_dropoff', 'unloading')
# 수시 충전 취소 이유 (ChargeSession.cancel_reason)
CANCEL_DEMAND = 'demand'                # 업무 수요 (실제 대기 작업 또는 예측 부족)
CANCEL_REQUIRED_SLOT = 'required_slot'  # 필수 충전 로봇에게 충전기를 비켜 준다
CANCEL_BUSY_TARGET = 'busy_target'      # 바쁠 때 busy_target_percent까지 충전한 필수 충전을 업무로 돌린다
# route_time 경고(RouteEvent)를 같은 작업·같은 종류마다 이 간격 [s, assign()의 now]에 한 번만 낸다
ROUTE_WARN_INTERVAL_S = 30.0
# 끊겼다 돌아온 로봇의 충전 장부를 다시 만들었더니(_adopt_charge) 그 충전기를 이미 다른 로봇에게 줬다: 한쪽을 비킨다
CANCEL_CONFLICT = 'conflict'
# 서버가 낸 충전 작업 이름 (_add_directed: charge_<robot>_NNNN, 기회 충전은 charge_opp_<robot>_NNNN)
CHARGE_TASK_PREFIX = 'charge_'
CHARGE_OPP_PREFIX = 'charge_opp_'


@dataclass(frozen=True)
class DispatcherConfig:
    algorithm: str = 'nearest'
    min_battery_percent: float = 20.0
    # 이 시간 동안 RobotState가 안 오면 할당 후보에서 뺀다
    robot_timeout_s: float = 3.0
    # Ack가 없으면 이 간격으로 같은 assignment_id를 다시 보낸다
    resend_interval_s: float = 1.0
    # 재전송 한도. 넘으면 작업을 큐로 되돌린다 (첫 발송은 세지 않는다)
    max_resends: int = 5
    # FAILED로 보고된 작업을 큐로 되돌려 다시 할당하는 횟수. 넘으면 실패로 남긴다.
    # 분산 경매의 재경매(최대 1회, api.md 4-4절)와 같게 둬야 중앙·분산 비교가 공정하다
    failed_retries: int = 1
    # 작업을 맡은 로봇의 RobotState가 이 시간 동안 안 오면 로봇이 죽은 것으로 보고 작업을 회수해 다시 할당한다.
    # 0 이하면 회수하지 않는다. robot_timeout_s(후보 제외)보다 길게 둬 잠깐 끊긴 로봇의 작업을 뺏지 않는다
    reclaim_timeout_s: float = 5.0
    # 주인 잃은 작업: 살아 있는 로봇이 이 시간 [s] 동안 "작업 없음"(current_task_id 빈 값)을 보고하는데 서버 장부에는 그
    # 로봇이 맡은(Ack까지 받은) 작업이 있으면, 로봇이 그 작업을 잊은 것으로 보고 회수한다 (reclaim_lost와 같이 큐로).
    # amr_bt가 죽었다 다시 뜨면(launch respawn) 상태는 5 s 안에 다시 와서 reclaim_timeout_s에 안 걸리고, 새 BT는 옛 작업을
    # 모른다: 서버는 그 작업이 끝나기를 영영 기다리고 로봇은 일을 못 받았다 (12/3 생존 감시 점검). 완료 보고가 늦게 오는
    # 동안 되돌리지 않게 reclaim_timeout_s보다 넉넉히 둔다. 0이면 끈다 (기본. 노드 설정은 15)
    orphan_timeout_s: float = 0.0
    # 스테이션 예약: 맡겨진 작업의 픽업·하역 위치에서 이 거리 [m] 안을 쓰는 작업은 그 작업이 끝날 때까지 맡기지 않는다.
    # 같은 도크로 가는 두 작업을 동시에 내보내 두 로봇이 한 정차 자세로 들어가 막혔다 (11/2 fleet_stack-release_build,
    # dock_a). 0이면 끈다 (기본. 노드 설정은 1.0, 연구 1 가짜 로봇 실험은 지난 조건대로 끈다)
    # 픽업 자리는 짐을 싣고 떠나면 먼저 푼다 (TaskEntry.loaded이고 로봇이 픽업에서 이 거리보다 멀다). 하역이 끝날
    # 때까지 잡으면 매장 6곳인 식당에서 같은 매장 주문이 줄줄이 기다렸다 (12/2 restaurant_soak 스모크: 주문이 대기 중인데
    # 로봇이 쉬거나 대기 자리로 돌아가던 1,301 s 중 1,266 s가 대기 주문 전부 예약에 걸린 때)
    station_clearance_m: float = 0.0
    # 짐을 실은 뒤(loading부터) 실패한 배송·회수의 재시도는 그 로봇에게만 다시 낸다. 큐로 되돌리면 픽업 자리에 가까운
    # 다른 로봇이 받아 픽업부터 다시 하고, 실은 로봇은 짐을 든 채 남는다 (11/30 restaurant_soak: 다시 배정된 177건 중
    # 27건이 다른 로봇). 로봇은 같은 작업을 다시 받으면 픽업을 건너뛴다 (amr_bt NeedsPickup, 가짜 로봇도 같다).
    # 그 로봇이 죽거나(reclaim_timeout_s) 격리되면(quarantine) 큐로 되돌린다. False면 예전처럼 큐로
    retry_loaded_on_same_robot: bool = True
    # 서 있는 로봇의 정차 자리: 작업 없이 서 있는 다른 로봇이 픽업·하역 위치에서 이 거리 [m] 안에 있으면 그 작업을
    # 그 로봇 말고는 맡기지 않는다 (서 있는 로봇 자신은 맡을 수 있다). 스테이션 예약은 맡겨진 작업의 자리만 잡아서,
    # 배달을 끝내고 테이블 앞에 선 로봇의 자리로 다음 로봇을 보냈다: 뒤에서 온 로봇이 앞 로봇을 테이블 쪽으로 0.37 m
    # 밀어, 테이블에 2 cm 붙은 로봇이 5시간 넘게 못 나왔다 (11/30 restaurant_soak, c02). 0이면 끈다 (기본).
    # 배달 뒤 복귀(idle_return_s)도 켜져 있으면 그 로봇을 바로 대기 위치로 보낸다 (기다리지 않고). 비키라고 한 로봇의
    # 자리는 막힌 것으로 보지 않는다: 새로 맡은 로봇은 픽업부터 다녀와야 해서 그 사이 비워진다. 픽업 자리에 선 로봇은
    # 그 작업을 직접 맡을 수 있어, 못 맡았을 때만 비키게 한다. 복귀를 끄면 서 있는 로봇이 떠날 때까지 작업이 기다린다
    standing_radius_m: float = 0.0
    # 배달 뒤 복귀: 배송·회수를 끝낸(실패 포함) 로봇이 이 시간 [s] 동안 새 작업을 못 받으면 빈 대기 위치(wait_stations)로
    # 보낸다 (충전 뒤 복귀와 같은 TYPE_RETURN). 전에는 충전 뒤에만 돌아가, 배달을 끝낸 로봇이 다음 작업까지 테이블 앞에
    # 서 있었다 (같은 실행에서 17분). 0이면 끈다 (기본). wait_stations가 비면 안 쓴다.
    # 돌아가는 중에 큐의 작업이 놀고 있는 로봇보다 많으면 복귀를 취소하고(recall_returns) 그 로봇도 후보로 쓴다
    # (충전 중인 로봇을 부르는 것은 수시 충전 plan_opportunity가 맡는다). 복귀가 끝내 실패한 로봇은 갇힌 것으로 보고
    # 격리(quarantine)해 움직일 때까지 배정에서 뺀다 (stuck_robots). 쉰 시간은 수시 충전과 같은 _idle_since로 잰다:
    # 수시 충전(min_idle_s 5 s)이 먼저 충전하러 보낸 로봇은 빠지고, 충전 대상이 아닌 로봇만 대기 위치로 간다
    idle_return_s: float = 0.0
    # 갇힌 로봇이 이 거리 [m] 넘게 움직이면 다시 배정 후보로 넣는다
    stuck_release_m: float = 0.5
    # 같은 자리(stuck_release_m 안)에서 작업이 이 횟수만큼 연달아 실패하면(취소 제외, 작업 종류 무관) 그 로봇도 갇힌 것으로
    # 보고 격리한다. 큐가 밀려 있으면 배송 실패 → 10 s 안에 다음 배송 → 또 실패로 돌아 복귀가 나가지 않으니, 복귀 실패만
    # 보는 판정으로는 못 잡는다 (11/30 restaurant_soak 4호: 76건을 받아 모두 실패). 그 사이 완료가 하나라도 있으면 다시 센다.
    # 0이면 끈다 (기본. 노드 설정은 3)
    stuck_after_failures: int = 0
    # 안 움직이는 로봇: 배송·회수를 맡아 이동 단계(STALL_PHASES)인 로봇이 stuck_release_m 안에 이 시간 [s] 넘게 머물면 갇힌
    # 것으로 본다. 로봇은 막혀도 주행을 다시 시도하며 "진행 중"만 보고해서, 실패를 세는 위 판정에 안 걸린다 (12/2
    # restaurant_soak 스모크: 2호가 배송 하나를 든 채 1,127 s 섰고 실패 보고는 0번).
    # 픽업 전(interruptible_phases)이면 그 작업을 취소해 큐로 되돌리고(재시도로 세지 않음) 로봇을 빈 대기 위치로 보낸다.
    # 서버는 손님 무리에 막힌 로봇과 의자에 낀 로봇을 가를 수 없어서, 복귀로 움직일 수 있는지 본다: stuck_release_m 넘게
    # 움직이면 다시 후보이고, 복귀가 끝내 실패하면 격리한다 (위 복귀 실패 판정). 그동안은 일반 작업을 주지 않고 복귀를
    # 끊지도 않는다 (proving_robots). 대기 위치가 없으면(wait_stations 빔) 바로 격리한다.
    # 짐을 실은 뒤면 취소하지 않는다 (실은 로봇은 취소를 거절하고, 짐은 그 로봇이 끝낸다): stalled_loaded()로 알리기만 한다.
    # 구역 허가를 기다리는 로봇(zone_waiting), 정지 이유가 대기인 로봇(stop_waiting), 도킹·싣기·내리기 단계, 서버가 낸
    # 충전·복귀는 세지 않는다 (세던 시계는 처음부터 다시). 0이면 끈다 (기본)
    stall_s: float = 0.0
    # 갇힌 것으로 격리한 로봇을 이 시간 [s] 뒤에 대기 위치 복귀로 다시 시험한다 (그 뒤로도 이 간격마다). 격리된 로봇은
    # 작업을 안 받아 스스로 움직이지 않으므로, 잠깐 막혔던 로봇도 풀릴 길이 없었다 (#394 리뷰: 11/30 restaurant_soak
    # 기록에 연속 실패 규칙을 돌리면 1호가 격리되는데, 실제로는 약 10분 뒤 빠져나와 9건을 더 완료했다).
    # 시험 중에는 안 움직이는 로봇의 복귀와 똑같이 다룬다 (proving_robots): stuck_release_m 넘게 움직이면 다시 후보이고,
    # 복귀가 끝내 실패하면 다시 격리한다. 주문은 주지 않는다. 0이면 끈다 (기본). 대기 위치가 없으면 쓰지 않는다
    stuck_retry_s: float = 0.0
    # 비용 함수 (COST_FNS). congestion: 직선 거리 + congestion_weight × Σ(혼잡도 × 혼잡 구역 통과 길이).
    # 혼잡도는 set_congestion으로 넣는다(노드가 /fleet/congestion을 구독). 식당 시연 1-1 켬/끔 비교
    cost_fn: str = 'euclidean'
    congestion_weight: float = 3.0
    # route_time (명세 C.2): 비용 = 경로 시간 [s] + 이 값 (업무 처리 시간. 로봇마다 같아 고르는 데는 안 바뀐다) +
    # 출차 중인 로봇은 charge.exit_s. 지도는 set_route_planner. 한 번 배정에서 경로를 새로 구하는 시간 한도 [s]
    route_service_s: float = 0.0
    route_budget_s: float = 0.2
    # 혼잡도를 이 시간 [s] 동안 못 받으면 직선 거리로 돌아간다. 혼잡도 노드가 죽었을 때 마지막 값으로 계속 벌점을 주지 않게
    congestion_timeout_s: float = 3.0
    # 자동 충전 배정 (배터리 인지 운영 1단계, amr_fleet_core charging). 끄면(기본) 지금처럼 하한 밑 로봇을 빼기만 한다
    charging_enabled: bool = False
    charge: ChargeConfig = ChargeConfig()
    # 충전기 위치 (map 좌표). 비면 충전하러 보내지 않는다
    chargers: tuple[Station, ...] = ()
    # 충전을 마친 로봇을 보낼 대기 위치. 비면 충전기 위에 그대로 둔다 (다음 작업을 받으면 비켜 준다)
    wait_stations: tuple[Station, ...] = ()
    # 에너지 예측 배정 (2단계, amr_fleet_core energy): 작업을 끝내고 가장 가까운 충전기까지 갈 배터리가 없는 로봇은
    # 그 작업에서만 뺀다. 충전기는 chargers를 쓴다 (비면 배달지까지만 본다). 끄면(기본) min_battery_percent만 본다
    energy_check: bool = False
    energy: EnergyModel = EnergyModel()
    # 비용 + battery_weight × (필요 배터리 / 남은 배터리) [m]. 배터리가 많은 로봇이 먼 작업을 맡게 한다. 0이면 끈다
    battery_weight: float = 0.0
    # 우선순위 aging (인터럽트 관제): 큐에서 기다린 1초마다 우선순위에 이만큼 더해 줄 세운다(amr_fleet_core Aging).
    # 0이면 끈다 (기본, 지금 순서와 같음). 대기 시간은 add_task가 받은 시각(TaskEntry.received_at, assign()의
    # aging_now와 같은 시계)로 잰다 - 보낸 쪽 시계(Task.created_time)가 다를 수 있어 그 값은 쓰지 않는다.
    # 서버가 직접 내는 충전·복귀(for_robot)는 할당 알고리즘을 거치지 않아 aging과 상관없다
    aging_rate: float = 0.0
    # 작업 중 배터리 부족 인터럽트 (3단계): 배송을 맡은 로봇이 아직 픽업 전(interruptible_phases)인데, 지금 위치 →
    # 픽업 → 배달지 → 가장 가까운 충전기를 갈 배터리(energy 모델 + interrupt_reserve_percent)가 없으면 작업을 취소해
    # 큐로 되돌리고(재시도로 세지 않음) 그 로봇을 바로 가장 가까운 빈 충전기로 보낸다(최소 운영 대수와 상관없이).
    # 짐을 실은 뒤에는 끊지 않는다 (amr_bt CheckBattery가 배달지 출발 전 경고). 충전기(chargers)가 없으면 쓰지 않는다
    interrupt_enabled: bool = False
    # 판단 여유 (%). 배정 때 여유(energy.reserve_percent)보다 작게 둬, 배정 직후 바로 끊기지 않게 한다
    interrupt_reserve_percent: float = 2.0
    # 끊어도 되는 작업 단계 (TaskStatus.phase). 빈 문자열은 수락 직후 단계 보고 전
    interruptible_phases: tuple[str, ...] = ('', 'move_to_pickup')
    # 관제 예외 관리 (exception_manager.py)가 막힘·실패 뒤 행동의 주인이다. 켜면 (1) stall_s 판정을 하지 않고
    # (예외 관리가 request_requeue로 넘긴다) (2) FAILED 보고를 같은 로봇에게 같은 목표로 다시 내지 않는다:
    # 짐을 안 실은 작업은 큐로(failed_retries 안에서) 되돌리고 그 로봇은 움직일 때까지 일반 작업을 주지 않으며(대기 자리로),
    # 짐을 실은 작업은 그 로봇에게 붙잡아 두고(held) 로봇이 release_hold(움직임) 될 때까지 다시 보내지 않는다.
    # 서버가 낸 충전·복귀의 실패도 다시 내지 않는다. False면 예전 그대로 (기본)
    exception_manager: bool = False
    # 예외 관리가 켜진 때 짐을 안 실은 주문의 되풀이 실패 (12/5 #409 리뷰 1번): 이만큼 실패한 뒤부터는 큐에 바로 되돌리지 않고
    # 간격(unloaded_backoff_first_s → 두 배씩 unloaded_backoff_max_s까지)을 둔다. 못 가는 테이블 주문 하나가 로봇을 번갈아
    # 보내며 실패한 로봇을 하나씩 대기 자리로 빼던 고리를 끊는다. 주문은 버리지 않는다 (손님은 기다리고, 직원은 예외 관리가 부른다).
    # aging 시계는 멈추지 않는다: 막은 것이 풀려 다시 나갈 때는 가장 오래 기다린 손님이 먼저인 것이 맞다. 0이면 끈다
    unloaded_backoff_after: int = 3
    unloaded_backoff_first_s: float = 60.0
    unloaded_backoff_max_s: float = 300.0
    # 짐을 실은 채 붙잡아 둔 작업의 로봇이 이 시간 [s] 넘게 계속 고장 모드(MODE_ERROR)면 그 짐은 잃은 것으로 본다:
    # 큐로 되돌려 다른 로봇이 새로 조리한 음식을 나르고, 노드가 직원을 부른다(음식 회수). Nav2가 다시 뜨면(respawn) 수십 초면
    # 풀리므로 이보다 길면 그 로봇은 이번 운용에서 못 돌아온다고 본다. 0이면 끈다 (기본: 예전처럼 영영 기다림)
    loaded_error_give_up_s: float = 0.0
    # 짐을 실은 채 멀쩡한(고장 모드 아님) 그 로봇에 묶여(retry_robot) 다시 낼 때를 기다린 시간 합 [s]이 이만큼이면 그 짐은 잃은 것으로 본다 (포기 이유
    # 'blocked'). 로봇이 멀쩡한데(IDLE) 같은 자리에서 길 없음(NAV_NO_PATH)을 되풀이하면 고장 모드도 끊김도 아니라 위 세 한도에
    # 안 걸려 60 s마다 같은 로봇에 다시 내기를 판 끝까지 했다 (12/5 4시간 새 눈 검토 C-1). 기다린 시간만 센다(로봇이 다시 받아
    # 달리는 동안은 안 셈): 재시도 간격이 60 s로 굳으면 600 s는 약 열 번 실패다. 0이면 끈다 (기본: 예전처럼 영영 다시 냄)
    loaded_blocked_give_up_s: float = 0.0
    # 짐 실은 로봇의 상태가 끊긴 뒤 reclaim_timeout_s에 더해 이만큼 [s] 더 그 로봇에 짐을 묶어 둔다. 그 안에 돌아오면
    # (와이파이 잠깐 끊김·BT 재시작) 같은 로봇이 이어서 나르고, 넘으면 짐을 잃은 것으로 보고 포기한다 (_give_up_cargo).
    # 12/5 새 눈 검토: 예전엔 끊기자마자 큐로 보내 잠깐 끊겼다 돌아온 로봇과 새로 실은 로봇 위에 같은 음식이 있었다
    lost_call_delay_s: float = 30.0
    # 로봇 프로그램 재시작으로 같은 로봇에게 '이미 실음'으로 다시 내는 횟수 상한. 넘으면 그 짐은 잃은 것으로 본다
    # (BT가 계속 죽는 로봇에 음식이 묶이지 않게)
    orphan_loaded_max: int = 2
    # 짐을 포기한 로봇은 직원 확인(그 로봇 이름) 전에는 이 시간 [s] 동안 새 일반 작업을 받지 않는다: 옛 음식을 든 채 다음
    # 픽업에서 또 싣거나, 직원이 치우러 온 자리를 떠나지 않게 (12/5 새 눈 검토). 0이면 끈다
    lost_cargo_clear_s: float = 300.0

    def __post_init__(self):
        if self.algorithm not in ALGORITHMS:
            raise ValueError(f'알 수 없는 할당 알고리즘: {self.algorithm} (가능: {sorted(ALGORITHMS)})')
        if self.cost_fn not in COST_FNS:
            raise ValueError(f'알 수 없는 비용 함수: {self.cost_fn} (가능: {list(COST_FNS)})')
        if not self.congestion_weight >= 0:
            raise ValueError(f'congestion_weight는 0 이상이어야 한다: {self.congestion_weight}')
        if not self.battery_weight >= 0:
            raise ValueError(f'battery_weight는 0 이상이어야 한다: {self.battery_weight}')
        if not self.aging_rate >= 0:
            raise ValueError(f'aging_rate는 0 이상이어야 한다: {self.aging_rate}')
        if not self.congestion_timeout_s > 0:
            raise ValueError(f'congestion_timeout_s는 0보다 커야 한다: {self.congestion_timeout_s}')
        if self.resend_interval_s <= 0:
            raise ValueError(f'resend_interval_s는 0보다 커야 한다: {self.resend_interval_s}')
        if self.max_resends < 0:
            raise ValueError(f'max_resends는 0 이상이어야 한다: {self.max_resends}')
        if self.failed_retries < 0:
            raise ValueError(f'failed_retries는 0 이상이어야 한다: {self.failed_retries}')
        if not self.stuck_retry_s >= 0:
            raise ValueError(f'stuck_retry_s는 0 이상이어야 한다: {self.stuck_retry_s}')
        if self.unloaded_backoff_after < 0:
            raise ValueError(f'unloaded_backoff_after는 0 이상이어야 한다: {self.unloaded_backoff_after}')
        if not 0 < self.unloaded_backoff_first_s <= self.unloaded_backoff_max_s:
            raise ValueError(f'0 < unloaded_backoff_first_s({self.unloaded_backoff_first_s}) <= '
                             f'unloaded_backoff_max_s({self.unloaded_backoff_max_s})이어야 한다')
        if not self.lost_cargo_clear_s >= 0:
            raise ValueError(f'lost_cargo_clear_s는 0 이상이어야 한다: {self.lost_cargo_clear_s}')
        if not self.lost_call_delay_s >= 0:
            raise ValueError(f'lost_call_delay_s는 0 이상이어야 한다: {self.lost_call_delay_s}')
        if self.orphan_loaded_max < 0:
            raise ValueError(f'orphan_loaded_max는 0 이상이어야 한다: {self.orphan_loaded_max}')
        if not self.loaded_error_give_up_s >= 0:
            raise ValueError(f'loaded_error_give_up_s는 0 이상이어야 한다: {self.loaded_error_give_up_s}')
        if not self.loaded_blocked_give_up_s >= 0:
            raise ValueError(f'loaded_blocked_give_up_s는 0 이상이어야 한다: {self.loaded_blocked_give_up_s}')
        if not self.orphan_timeout_s >= 0:
            raise ValueError(f'orphan_timeout_s는 0 이상이어야 한다: {self.orphan_timeout_s}')
        if not self.stall_s >= 0:
            raise ValueError(f'stall_s는 0 이상이어야 한다: {self.stall_s}')
        if self.stuck_after_failures < 0:
            raise ValueError(f'stuck_after_failures는 0 이상이어야 한다: {self.stuck_after_failures}')
        if not self.station_clearance_m >= 0:
            raise ValueError(f'station_clearance_m는 0 이상이어야 한다: {self.station_clearance_m}')
        if not self.standing_radius_m >= 0:
            raise ValueError(f'standing_radius_m는 0 이상이어야 한다: {self.standing_radius_m}')
        if not self.idle_return_s >= 0:
            raise ValueError(f'idle_return_s는 0 이상이어야 한다: {self.idle_return_s}')
        if not self.interrupt_reserve_percent >= 0:
            raise ValueError(f'interrupt_reserve_percent는 0 이상이어야 한다: {self.interrupt_reserve_percent}')
        if 0 < self.reclaim_timeout_s < self.robot_timeout_s:
            raise ValueError(f'reclaim_timeout_s({self.reclaim_timeout_s})는 robot_timeout_s'
                             f'({self.robot_timeout_s}) 이상이어야 한다 (0 이하면 끈다)')
        if self.charge.policy == POLICY_OPPORTUNITY:
            # 0 <= min_battery <= low < opportunity_start <= target <= 100 (뒤 둘은 ChargeConfig가 본다)
            if not 0.0 <= self.min_battery_percent <= self.charge.low_percent:
                raise ValueError(f'min_battery_percent({self.min_battery_percent})는 0~charging.low_percent'
                                 f'({self.charge.low_percent})')
            if not self.charge.opportunity_start_percent <= self.energy.charge_target_percent:
                raise ValueError(f'opportunity_start_percent({self.charge.opportunity_start_percent})는 '
                                 f'energy.charge_target_percent({self.energy.charge_target_percent}) 이하')


@dataclass
class TaskEntry:
    info: TaskInfo
    # 원본 Task 메시지. 이 모듈은 들여다보지 않고 노드가 TaskAssignment에 담는다
    payload: Any = None
    state: int = STATE_PENDING
    # 맡은 로봇. 큐에서 기다리는 중이면 빈 문자열
    assignee: str = ''
    assignment_id: int = 0
    # FAILED 보고로 다시 할당한 횟수
    failures: int = 0
    # 맡은 로봇이 죽어 회수한 횟수 (failures와 따로 센다. 작업이 아니라 로봇의 문제다)
    reclaims: int = 0
    # 서버가 이 로봇에게 직접 낸 작업 (자동 충전·충전 뒤 복귀). 할당 알고리즘을 거치지 않는다
    for_robot: str = ''
    # 목적지 스테이션 이름 (충전기·대기 위치 예약에 쓴다)
    station: str = ''
    # add_task가 이 작업을 받았을 때 서버 시계(aging_now와 같은 시계). aging은 info.created(Task.created_time,
    # 보낸 쪽 시계) 대신 이 값으로 잰다 - 대시보드 등 외부 클라이언트의 시계가 서버와 다를 수 있다
    received_at: float = 0.0
    # 맡은 로봇이 마지막으로 보고한 단계 (TaskStatus.phase). 인터럽트(3단계)가 픽업 전인지, 수시 충전이 도킹 중인지 본다
    phase: str = ''
    # 배터리 부족 인터럽트로 되돌린 횟수
    interrupts: int = 0
    # 맡은 로봇이 짐을 실었는지 (loading 이후 단계를 보고한 적이 있다). 일반 배정으로 새 로봇에게 가면 지운다
    loaded: bool = False
    # 싣기를 끝내고 떠났는지 (move_to_dropoff·unloading을 보고한 적이 있다). loaded는 loading 시작에 켜지지만, 사람 신호를
    # 기다리는 싣기(handoff_confirm)는 신호 전엔 아직 빈 쟁반이다. 로봇에게 '이미 실음'(TaskAssignment.loaded)을 알릴 때는
    # 이것만 믿는다: 아니면 싣기 중 BT가 다시 뜬 로봇이 빈 채 테이블로 가서 완료로 셌다 (12/5 새 눈 검토 둘 다 지적)
    departed: bool = False
    # 짐을 실은 뒤 실패해 이 로봇에게만 다시 낼 작업 (retry_loaded_on_same_robot). 큐의 일반 배정에서 뺀다
    retry_robot: str = ''
    # 예외 관리(exception_manager): 짐을 실은 채 실패해 retry_robot에게 붙잡아 둔 작업. 로봇이 움직이기 전에는 다시 보내지 않는다
    held: bool = False
    # 이 시각(now 시계) 전에는 큐에서 맡기지 않는다 (unloaded_backoff_*). 0이면 바로
    not_before: float = 0.0
    # 마지막으로 실패를 보고한 로봇 (직원이 그 로봇 이름으로 확인하면 이 주문의 간격도 푼다)
    last_failed_robot: str = ''
    # 짐을 실은 채 retry_robot에게 붙잡힌 동안 그 로봇이 고장 모드였던 시간 합 [s]과 마지막으로 본 시각 (loaded_error_give_up_s).
    # 굳음 감시의 쉬기(60→300 s) 사이사이 IDLE로 돌아와 끊김 없는 시간으로는 상한에 닿지 않아 합으로 잰다 (12/5 새 눈 검토 2번)
    error_s: float = 0.0
    error_seen: Optional[float] = None
    # 짐을 실은 채 retry_robot에 묶여 다시 낼 때를 기다린 시간 합 [s]과 마지막으로 본 시각 (loaded_blocked_give_up_s)
    bound_s: float = 0.0
    bound_seen: Optional[float] = None
    # 기다린 시간을 세기 시작한 로봇 자리: 1 m 넘게 옮겨졌으면(직원이 밀어 줌·나아감) 다른 자리의 막힘이라 처음부터 센다
    bound_xy: Optional[tuple] = None
    # 'blocked'로 포기한 횟수. 두 번째면 막힌 것은 로봇 자리가 아니라 그 주문의 목적지라 보고 다시 조리하지 않고 닫는다
    blocked_give_ups: int = 0
    # 로봇 프로그램 재시작으로 같은 로봇에게 '이미 실음'으로 다시 낸 횟수
    orphan_loaded: int = 0
    # 이 작업의 짐을 잃은 것으로 포기한 로봇들 (_give_up_cargo). 그 로봇에게는 이 작업을 다시 맡기지 않고(옛 짐을 든 채
    # 픽업을 건너뛸 수 있다), 돌아와 옛 작업을 보고해도 주인으로 되돌리지 않는다 (직원이 그 음식을 치우러 갔다)
    lost_robots: set = field(default_factory=set)
    # 마지막으로 로봇에게 맡긴 시각 (now 시계). 수시 충전의 평균 업무 시간(배정 → 완료) 추정에 쓴다
    assigned_at: Optional[float] = None


@dataclass
class RobotEntry:
    info: RobotInfo
    last_seen: float
    # 부하균형용 누적 할당 수 (amr_fleet_core README '작업 할당')
    load: int = 0
    # 서버가 맡긴 작업. 완료·실패 보고 전까지 다른 작업을 주지 않는다
    task_id: str = ''
    # 하이브리드: 서버와 끊겨 분산 모드로 도는 로봇 (RobotFleetMode). 명령이 닿지 않으므로 맡기지 않는다
    decentral: bool = False
    # 로봇이 마지막 RobotState에 보고한 작업 (서버 장부 task_id와 다를 수 있다: 포기한 뒤 돌아와 옛 작업을 계속하는 로봇)
    reported_task: str = ''


@dataclass
class Outgoing:
    """보낼 할당 명령 1건."""

    assignment_id: int
    robot_id: str
    task_id: str
    # 첫 발송이면 True, 재전송이면 False
    first: bool


@dataclass
class AssignmentRow:
    """assignments.csv 한 행 (tools/harness/README.md)."""

    call_id: int
    algorithm: str
    cost_fn: str
    task_id: str
    # 할당 못 한 작업이면 빈 문자열과 None
    robot_id: str
    cost: Optional[float]


@dataclass
class ChargeTask:
    """서버가 만든 충전·복귀 작업 1건. 노드가 payload(Task 메시지)를 붙인다."""

    task_id: str
    robot_id: str
    task_type: int
    station: str


@dataclass
class _PendingAck:
    robot_id: str
    task_id: str
    last_sent: float
    sends: int = 1


@dataclass
class ChargeSession:
    """수시 충전 장부 1건 (charging.policy=opportunity). 작업 장부(tasks)의 서버 충전 작업과 짝이다.

    단계(reserved → go_charge → docking → charging, 취소하면 cancel_pending)는 작업 장부·로봇 보고에서 그때그때 읽는다
    (Dispatcher.charge_phase). 작업이 끝나면(COMPLETED·FAILED) 장부에서 빠지고, 로봇이 충전기 반경 안에 있으면
    출차 중(Dispatcher.exiting)으로 넘어가 그 충전기를 계속 잡고 있는다.
    """

    robot_id: str
    task_id: str
    station: str
    # REASON_REQUIRED(배터리 부족) / REASON_OPPORTUNITY(수시). 필수는 자동으로 취소하지 않는다
    reason: str
    created_at: float
    # 로봇이 충전을 시작한 시각 (phase charging 또는 MODE_CHARGING을 처음 본 때). min_charge_s에 쓴다
    charging_started_at: Optional[float] = None
    # 취소 명령 번호 (0이면 취소 안 함). 같은 번호로 다시 보낸다 (TaskAssignment 멱등)
    cancel_assignment_id: int = 0
    first_cancel_at: Optional[float] = None
    last_cancel_sent_at: float = -math.inf
    cancel_sends: int = 0
    # CANCEL_DEMAND / CANCEL_REQUIRED_SLOT / CANCEL_BUSY_TARGET
    cancel_reason: str = ''


@dataclass(frozen=True)
class ChargeEvent:
    """노드가 로그로 남길 수시 충전 결정 1건."""

    # reserve / cancel / cancel_unsent / cancel_timeout / cancel_inferred / closed / exited / unreachable /
    # reclassified / shortage / clamp
    kind: str
    robot_id: str = ''
    task_id: str = ''
    station: str = ''
    reason: str = ''
    battery: float = 0.0
    detail: str = ''


@dataclass(frozen=True)
class RouteEvent:
    """노드가 경고로 남길 경로 시간 비용(route_time) 문제 1건. 같은 작업·종류는 ROUTE_WARN_INTERVAL_S에 한 번."""

    # unreachable: 대기 작업에 경로가 닿는 후보 로봇이 없다 (그 작업은 큐에 남는다)
    # fallback: 계산 한도(route_budget_s)를 넘어 직선 시간으로 대신한 구간이 있었다 (task_id 없음, detail에 수)
    kind: str
    task_id: str = ''
    detail: str = ''


@dataclass(frozen=True)
class DemandSnapshot:
    """마지막 수시 충전 계획의 수요 계산 (로그·시험용)."""

    operable: int         # 업무에 쓸 수 있는 정상 로봇 (기회 충전 로봇 포함, 필수 충전·오류·하한 밑 제외)
    busy: int             # 일반 작업을 맡은 로봇
    queued: int           # 맡기지 못한 일반 작업 (스테이션 예약으로 미룬 것 제외)
    servable: int         # 그중 일하지 않는 운영 가능 로봇(유휴·기회 충전)이 맡을 수 있는 것 (필요 대수에 센다)
    rate: float           # λ [건/s]
    mean_service_s: float
    required: int
    opportunity: int      # 기회 충전 중 (취소 대기 제외)
    required_charging: int
    recalling: int        # 업무 수요로 취소를 보낸 기회 충전


@dataclass
class Dispatcher:
    config: DispatcherConfig = field(default_factory=DispatcherConfig)

    def __post_init__(self):
        self._assign_fn = ALGORITHMS[self.config.algorithm]
        # 혼잡도 반영 비용과 그 혼잡도를 받은 시각 (cost_fn이 congestion일 때만)
        self._congestion_cost: Optional[CostFn] = None
        self._congestion_at = -math.inf
        # route_time: 정적 지도 경로 계획기 (노드가 넣는다). 없으면 euclidean으로 돌아간다
        self.route: Optional[RoutePlanner] = None
        self._congestion_areas: list[CongestedArea] = []
        # route_time 경고 (노드가 꺼내 로그로 남긴다). (종류, task_id) → 마지막으로 낸 시각, 마지막 경고까지 센 대체 수
        self.route_events: list[RouteEvent] = []
        self._route_warned: dict[tuple[str, str], float] = {}
        self._fallbacks_reported = 0
        # 넣은 순서를 유지한다 (작업표 방송 순서)
        self.tasks: dict[str, TaskEntry] = {}
        self.robots: dict[str, RobotEntry] = {}
        self._pending: dict[int, _PendingAck] = {}
        self._next_assignment_id = 1
        self._next_call_id = 1
        # 먼저 수락한 쪽이 주인 (architecture.md 5-2절). 죽은 로봇의 주장은 회수와 같은 시간 뒤에 뺀다
        timeout = self.config.reclaim_timeout_s if self.config.reclaim_timeout_s > 0 else float('inf')
        self.claims = TaskClaims(timeout)
        # 자동 충전: 만든 작업 번호, 충전을 마치고 대기 위치로 보낼 로봇, 마지막 계획에서 충전 차례를 기다리는 로봇
        self._next_charge = 1
        self._return_after: set[str] = set()
        # 피크 대비: 마지막 plan_charging의 일정 시각, 일찍 끝내려고 취소를 보낸 충전 작업 → (명령 번호, 마지막 발송)
        self.sched_t: Optional[float] = None
        self._stopping: dict[str, tuple[int, float]] = {}
        self.charge_waiting: list[str] = []
        # 3단계 인터럽트: 취소를 보낸 배송 작업 → (명령 번호, 마지막 발송), 취소가 끝나 바로 충전하러 보낼 로봇
        self._interrupting: dict[str, tuple[int, float]] = {}
        self.interrupt_count = 0      # 인터럽트로 작업을 되돌린 횟수 (전체. 작업별은 TaskEntry.interrupts)
        self._charge_now: set[str] = set()
        # 수시 충전: 충전이 필요하고 지금 보낼 수 있는데 빈 충전기가 없어 기다리는 로봇 (기회 충전을 새로 막는다)
        self.charge_slot_waiting: list[str] = []
        # 수시 충전 (charging.policy=opportunity). legacy에서는 비어 있고 쓰지 않는다
        charge = self.config.charge
        self.demand = DemandEstimator(charge.demand_window_s, charge.service_time_default_s)
        # 충전 장부: task_id → ChargeSession
        self.sessions: dict[str, ChargeSession] = {}
        # 충전 작업이 끝났지만 아직 충전기 반경 안에 있는 로봇 → 충전기 (물리 출차 확인 전까지 충전기를 잡는다)
        self.exiting: dict[str, str] = {}
        # 필수 충전에 자리를 비켜 주고(CANCEL_REQUIRED_SLOT 취소 완료) 아직 충전기 반경 안에 있는 로봇. 그 충전기는
        # 곧 빈다: _plan_required가 출차 확인까지 기다리고 다른 기회 충전을 또 끊지 않는다
        self._yielding: set[str] = set()
        # 끝난 작업을 작업표에서 처음 본 시각 (table_tasks)
        self._finished_seen: dict[str, float] = {}
        # 출차 중(exiting)에 들어간 시각 (로봇별). 떠나는 중인 충전기를 곧 빔으로 세는 한도(exit_timeout_s)에 쓴다
        self._exiting_since: dict[str, float] = {}
        # 상태가 끊겨 지운 충전 장부: task_id → (robot_id, 충전기, 이유). 그 로봇이 돌아와 같은 작업을 보고하면 같은
        # 충전기로 장부를 다시 만든다 (_adopt_charge). 서버 재시작 뒤처럼 여기 없으면 가장 가까운 충전기로 본다
        self._lost_sessions: dict[str, tuple[str, str, str]] = {}
        # 로봇이 "작업 없음"을 보고하기 시작한 시각 (서버 장부에는 그 로봇이 맡은 작업이 있을 때만). orphan_timeout_s에 쓴다
        self._orphan_since: dict[str, float] = {}
        # 끝난 작업을 작업표에서 처음 본 시각 (table_tasks)
        self._finished_seen: dict[str, float] = {}
        # 기회 충전 취소 뒤 다시 기회 충전에 들어가지 않는 시각 (로봇별)
        self._cooldown_until: dict[str, float] = {}
        # 마지막 일반 업무가 끝난 시각 (처음 본 로봇은 처음 본 시각). min_idle_s에 쓴다
        self._idle_since: dict[str, float] = {}
        # 취소 명령이 재전송 한도를 넘도록 최종 보고가 없는 로봇. 확인될 때까지 업무를 주지 않는다
        self.quarantine: set[str] = set()
        # 이번 계획에서 새로 만든 취소 명령 (charge_cancels가 꺼낸다)
        self._new_cancels: list[Outgoing] = []
        self.charge_events: list[ChargeEvent] = []
        self.last_demand: Optional[DemandSnapshot] = None
        self._clamp_warned = False
        # 배달 뒤 복귀 (idle_return_s): 일반 업무를 끝내고 아직 대기 위치로 보내지 않은 로봇 (쉰 시간은 _idle_since).
        # 한 번도 일하지 않은 로봇은 여기 없어 보내지 않는다 (시연 장면의 입구 옆·매장 앞 로봇)
        self._after_work: set[str] = set()
        # 일을 주려고 취소를 보낸 복귀 작업 → (명령 번호, 마지막 발송)
        self._recalling: dict[str, tuple[int, float]] = {}
        # 복귀가 끝내 실패해 격리(quarantine)한 로봇 → 그때 위치. stuck_release_m 넘게 움직이면 격리를 푼다
        self._stuck_at: dict[str, tuple[float, float]] = {}
        # 로봇 → (연달아 실패하기 시작한 위치, 그 자리에서 연달아 실패한 횟수). stuck_after_failures에 쓴다
        self._fail_streak: dict[str, tuple[tuple[float, float], int]] = {}
        # 갇힌 로봇 → 격리한 것을 처음 본 시각 (stuck_retry_s). _stuck_at에서 빠지면 같이 지운다
        self._stuck_since: dict[str, float] = {}
        # 격리한 로봇을 대기 위치 복귀로 다시 시험한 횟수
        self.stuck_retry_count = 0
        # 안 움직이는 로봇 (stall_s). 로봇 → (머물기 시작한 위치, 시각): 이동 단계의 일반 작업을 든 동안만 있다
        self._still: dict[str, tuple[tuple[float, float], float]] = {}
        # 안 움직여서 취소를 보낸 픽업 전 작업 → (명령 번호, 마지막 발송 시각). 끝 보고까지 남긴다 (_interrupting과 같다)
        self._stalling: dict[str, tuple[int, float]] = {}
        # 안 움직여서 작업을 되돌린 뒤 대기 위치 복귀로 움직일 수 있는지 보는 로봇 → 그때 위치 (일반 작업을 주지 않는다)
        self._proving: dict[str, tuple[float, float]] = {}
        # 짐을 실은 채 안 움직이는 로봇 → 위치 (알리기만 한다)
        self._stalled_loaded: dict[str, tuple[float, float]] = {}
        # 잃은 짐 (task_id, robot_id, 이유): 짐을 실은 로봇에 묶어 둔 작업을 포기한 것 (_give_up_cargo, 포기는 그 한 곳).
        # 노드가 꺼내(take_lost_cargo) 직원을 부른다 - 그 로봇 위 음식·그릇은 직원이 치우고, 배송은 주방이 새로 만든다
        self._lost_cargo: list[tuple[str, str, str]] = []
        # 짐을 포기한 로봇 → 일반 작업을 다시 받을 수 있는 시각 (lost_cargo_clear_s, 직원 확인이면 바로 지운다)
        self._cargo_to_clear: dict[str, float] = {}
        # 간격이 끝나 다시 맡길 수 있게 된 주문을 노드가 알아채도록 마지막으로 본 시각 (backoff_due)
        self._backoff_checked = 0.0
        # 구역 허가 대기열에 선 로봇 (노드가 넣는다). 멈춰 있는 게 정상이라 세지 않는다
        self.zone_waiting: set[str] = set()
        # 로봇 정지 이유가 대기(WAIT_GUEST·WAIT_ROBOT·WAIT_ZONE: 손님·다른 로봇·구역 허가·양보 후진)인 로봇 (노드가 넣는다).
        # 같은 이유로 세지 않는다 - 사다리가 대기 동안 시계를 멈춰(최대 30 s) 넘기기가 75 s까지 늦어질 수 있어, 서버가
        # 사다리보다 먼저 작업을 뺏지 않게 (12/3 층 대조). 대기가 너무 길면 노드가 이 묶음에서 뺀다 (stop_reason.wait_cap_s)
        self.stop_waiting: set[str] = set()
        # 안 움직여서 취소해 되돌린 작업 수
        self.stall_count = 0

    # ---- 입력 ----

    def set_congestion(self, areas: list[CongestedArea], now: float) -> None:
        """구역별 혼잡도 (/fleet/congestion 한 장). cost_fn이 congestion·route_time일 때만 할당에 쓴다."""
        if self.config.cost_fn == 'congestion':
            self._congestion_cost = make_congestion_cost(areas, self.config.congestion_weight)
            self._congestion_at = now
        elif self.config.cost_fn == 'route_time':
            self._congestion_areas = list(areas)
            self._congestion_at = now

    def set_route_planner(self, planner: RoutePlanner) -> None:
        self.route = planner

    def _current_cost_fn(self, now: float) -> tuple[str, CostFn]:
        """이번 할당에 쓸 (이름, 비용 함수). 혼잡도를 아직 못 받았거나 오래됐으면 euclidean.

        route_time은 혼잡도가 오래되면 혼잡도 없이 경로 시간만 쓴다 (지도가 없으면 euclidean).
        """
        if self.config.cost_fn == 'route_time' and self.route is not None:
            fresh = now - self._congestion_at <= self.config.congestion_timeout_s
            self.route.set_congestion(self._congestion_areas if fresh else [], now)
            self.route.begin(self.config.route_budget_s)
            cost, _ = make_route_time_cost(self.route, self.config.route_service_s, self._exit_extra, now)
            return 'route_time', cost
        if self._congestion_cost is not None and now - self._congestion_at <= self.config.congestion_timeout_s:
            return 'congestion', self._congestion_cost
        return 'euclidean', euclidean_cost

    def _exit_extra(self, robot: RobotInfo) -> float:
        """출차 중인 로봇은 충전기에서 빠져나오는 시간을 더한다 (route_time)."""
        return self.config.charge.exit_s if robot.robot_id in self.exiting else 0.0

    def _route_warnings(self, queued: list[TaskInfo], unassigned: list[str], robots: list[RobotInfo],
                        now: float) -> None:
        """route_time 배정 뒤: 경로가 닿는 후보가 없는 작업과 직선 시간 대체를 route_events에 낸다 (#379 리뷰 1).

        경로가 없는 짝은 feasible에서 빠져 그 작업이 조용히 큐에 남는다. 로봇이 모자라 남은 작업은 경고하지 않는다.
        판정은 RoutePlanner.reachable(덩어리 비교)이라 시간 지도를 새로 구하지 않는다.
        """
        self._route_warned = {k: t for k, t in self._route_warned.items() if now - t < ROUTE_WARN_INTERVAL_S}
        left = set(unassigned)
        for info in queued:
            key = ('unreachable', info.task_id)
            if info.task_id not in left or key in self._route_warned:
                continue
            detail = self._route_unreachable(info, robots)
            if detail is not None:
                self._route_warned[key] = now
                self.route_events.append(RouteEvent('unreachable', info.task_id, detail))
        added = self.route.fallbacks - self._fallbacks_reported
        if added > 0 and ('fallback', '') not in self._route_warned:
            self._route_warned[('fallback', '')] = now
            self._fallbacks_reported = self.route.fallbacks
            self.route_events.append(RouteEvent(
                'fallback', detail=f'{added}구간 (한도 {self.config.route_budget_s:g} s, 누적 {self.route.fallbacks})'))

    def _route_unreachable(self, info: TaskInfo, robots: list[RobotInfo]) -> Optional[str]:
        """이 작업에 경로가 닿는 후보 로봇이 없으면 까닭 한 줄, 있으면 None."""
        planner = self.route

        def at(xy):
            return f'({xy[0]:.2f}, {xy[1]:.2f})'

        for label, xy in (('시작점', info.start_xy), ('배달지', info.dropoff_xy)):
            if planner.node_of(xy) is None:
                return f'{label} {at(xy)}이 통행 칸에서 {planner.snap_m:g} m 넘게 떨어져 있다'
        if info.pickup_xy is not None and not planner.reachable(info.pickup_xy, info.dropoff_xy):
            return f'픽업 {at(info.pickup_xy)} → 배달지 {at(info.dropoff_xy)} 경로가 없다'
        if any(planner.reachable(r.xy, info.start_xy) for r in robots):
            return None
        off = sorted(r.robot_id for r in robots if planner.node_of(r.xy) is None)
        return (f'후보 {len(robots)}대 모두 시작점 {at(info.start_xy)}까지 경로가 없다'
                + (f' (통행 칸에서 {planner.snap_m:g} m 넘게 떨어진 로봇: {", ".join(off)})' if off else ''))

    def _route_ok(self, robot: RobotInfo, task: TaskInfo) -> bool:
        """route_time이면 robot → 시작점, 픽업 → 배달지 경로가 있는지 (덩어리 비교, 시간 지도 안 구함). 아니면 늘 True.

        assign()의 경로 판정(비용이 유한한가)과 같은 답이다. 회수(recall_returns)·수시 충전 수요(_feasible_fn)도
        이걸 봐야 못 맡을 작업 때문에 로봇을 부르지 않는다.
        """
        if self.config.cost_fn != 'route_time' or self.route is None:
            return True
        planner = self.route
        return (planner.reachable(robot.xy, task.start_xy)
                and (task.pickup_xy is None or planner.reachable(task.pickup_xy, task.dropoff_xy)))

    def add_task(self, info: TaskInfo, payload: Any = None, for_robot: str = '', station: str = '',
                 received_at: Optional[float] = None) -> bool:
        """새 작업을 큐에 넣는다. 같은 task_id가 이미 있으면 무시하고 False.

        for_robot을 주면 할당 알고리즘을 거치지 않고 그 로봇이 비는 대로 맡긴다 (서버가 낸 충전·복귀).
        received_at: aging이 대기 시간을 잴 서버 시각(assign()의 aging_now와 같은 시계). 생략하면 info.created를
        쓴다(기존 호출 호환, 단위 테스트에서 TaskInfo를 직접 만들 때).
        """
        if info.task_id in self.tasks:
            return False
        entry = TaskEntry(
            info=info, payload=payload, for_robot=for_robot, station=station,
            received_at=received_at if received_at is not None else info.created)
        self.tasks[info.task_id] = entry
        if self.opportunity and not for_robot and info.task_type not in (TYPE_CHARGE, TYPE_RETURN):
            # 수시 충전 수요 λ: 처음 받은 일반 작업만 센다 (같은 task_id 재요청은 위에서 걸러진다). legacy는 쓰지 않는다
            self.demand.arrival(entry.received_at)
        return True

    def update_robot(self, info: RobotInfo, current_task_id: str, now: float) -> None:
        """RobotState 수신. info.load는 무시하고 서버가 센 값을 쓴다."""
        entry = self.robots.get(info.robot_id)
        if entry is None:
            self.robots[info.robot_id] = entry = RobotEntry(info=info, last_seen=now)
            self._idle_since.setdefault(info.robot_id, now)
        else:
            entry.info = info
            entry.last_seen = now
        entry.reported_task = current_task_id
        stuck_at = self._stuck_at.get(info.robot_id)
        if stuck_at is not None and math.dist(info.xy, stuck_at) > self.config.stuck_release_m:
            del self._stuck_at[info.robot_id]
            self._fail_streak.pop(info.robot_id, None)
            self.quarantine.discard(info.robot_id)
        proving_at = self._proving.get(info.robot_id)
        if proving_at is not None and math.dist(info.xy, proving_at) > self.config.stuck_release_m:
            del self._proving[info.robot_id]
        self._track_still(entry, now)
        # Ack가 유실돼도 로봇이 그 작업을 하고 있으면 받은 것이다 (TaskAssignmentAck 주석).
        # last_assignment_id 대신 작업 ID로 본다: 서버가 재시작하면 번호가 1부터 다시 시작해
        # 로봇이 epoch를 바꾸기 전에 보낸 큰 번호를 확인으로 잘못 볼 수 있다
        if current_task_id:
            self._confirm(info.robot_id, current_task_id)
        self.claims.robot_state(info.robot_id, current_task_id, now)
        if (self.opportunity and current_task_id.startswith(CHARGE_TASK_PREFIX) and not entry.task_id
                and current_task_id not in self.tasks):
            self._adopt_charge(entry, current_task_id, now)
        # 주인 잃은 작업: 장부에는 맡긴 작업(Ack 받음)이 있는데 로봇은 작업 없음 (reclaim_orphans)
        if (entry.task_id and not current_task_id
                and not any(p.task_id == entry.task_id for p in self._pending.values())):
            self._orphan_since.setdefault(info.robot_id, now)
        else:
            self._orphan_since.pop(info.robot_id, None)
        if self.sessions:
            self._session_robot_state(entry, current_task_id, now)

    def on_ack(self, robot_id: str, assignment_id: int, accepted: bool, error_code: int = 0,
               now: float = 0.0) -> bool:
        """TaskAssignmentAck 수신. 처음 받은 확인이면 True. 거부면 작업을 큐로 되돌린다.

        다른 로봇이 먼저 맡았다는 거부(ERROR_TASK_TAKEN)이고 서버도 그 주인을 알면 주인에게 넘긴다.
        """
        pending = self._pending.get(assignment_id)
        if pending is None or pending.robot_id != robot_id:
            return False
        del self._pending[assignment_id]
        if not accepted:
            owner = self.claims.owner(pending.task_id, now) if error_code == ERROR_TASK_TAKEN else None
            task = self.tasks.get(pending.task_id)
            if owner is not None and task is not None and task.assignee == robot_id:
                self._hand_over(task, owner, STATE_COMPLETED if self.claims.completed(pending.task_id, owner)
                                else STATE_IN_PROGRESS)
            else:
                self._release(pending.task_id, robot_id)
        return True

    def on_status(self, task_id: str, robot_id: str, state: int, error_code: int = 0,
                  start: float = 0.0, now: float = 0.0, phase: Optional[str] = None) -> bool:
        """TaskStatus 수신. 장부가 바뀌지 않았으면(모르는 작업, 이미 끝난 작업, 주인이 아닌 로봇) False.

        start는 그 로봇의 수락 시각(TaskStatus.start_time), now는 update_robot과 같은 시계다.
        맡기지 않은 로봇의 보고라도 그 로봇이 주인(먼저 수락한 쪽)이면 맡은 로봇을 그 로봇으로 바꾼다.
        분산 경매로 맡았거나, 서버가 다른 로봇에게 다시 맡긴 뒤 옛 명령이 늦게 도착한 경우다 (architecture.md 5-2절).

        FAILED는 failed_retries번까지 큐로 되돌려(state PENDING) 다시 할당받게 한다. 그 뒤에는 실패로 남긴다.
        취소(error_code ERROR_CANCELED)로 온 FAILED는 서버가 스스로 멈춘 것이므로 다시 할당하지 않는다.
        다른 로봇이 먼저 맡아 물러난 FAILED(ERROR_TASK_TAKEN)는 주인에게 넘기고 재시도로 세지 않는다.
        배터리 부족 인터럽트(interrupt_low_battery)로 취소한 작업의 취소 완료는 큐로 되돌리고(재시도로 세지 않음)
        그 로봇을 바로 충전하러 보낸다.
        phase: TaskStatus.phase (None이면 장부의 단계를 그대로 둔다). 인터럽트(픽업 전인지)와 수시 충전 단계
        (도킹·충전 중)가 같이 쓴다.
        """
        # 작업 요청보다 먼저 온 보고도 남긴다 (분산 경매가 서버보다 먼저 맡을 수 있다). assign()이 본다
        self.claims.observe(task_id, robot_id, state, start, now)
        task = self.tasks.get(task_id)
        if task is None or task.state in FINISHED:
            return False
        if task.assignee != robot_id:
            if self.claims.owner(task_id, now) != robot_id:
                return False
            if robot_id in task.lost_robots and task.assignee and state != STATE_COMPLETED:
                # 포기한 로봇이 돌아와 옛 작업을 보고: 새 로봇이 이미 맡았으면 그대로 둔다 (주인 둘 막기). 완료 보고면 완료한
                # 쪽이 주인 (claims 원칙): 음식은 손님께 갔다. 아직 아무도 안 맡았으면 포기를 되돌려 그 로봇이 잇는다
                return False
            self._hand_over(task, robot_id, state)
            return True
        # 상태 보고가 왔으면 명령을 받은 것이다
        self._confirm(robot_id, task_id)
        if phase is not None:
            task.phase = phase
            if task.info.pickup_xy is not None and phase in LOADED_PHASES:
                task.loaded = True
            if task.info.pickup_xy is not None and phase in DEPARTED_PHASES:
                task.departed = True
            session = self.sessions.get(task_id)
            if (state == STATE_IN_PROGRESS and phase == PHASE_CHARGING and session is not None
                    and session.charging_started_at is None):
                session.charging_started_at = now
        if task_id in self._interrupting and state in FINISHED:
            del self._interrupting[task_id]
            if state == STATE_FAILED and error_code == ERROR_CANCELED:
                task.interrupts += 1
                self.interrupt_count += 1
                self._release(task_id, robot_id)
                task.phase = ''
                self._charge_now.add(robot_id)
                return True
        if task_id in self._stalling and state in FINISHED:
            del self._stalling[task_id]
            if state == STATE_FAILED and error_code == ERROR_CANCELED:
                # 안 움직여서 취소한 픽업 전 작업: 재시도로 세지 않고 큐로. 로봇은 대기 위치로 보내 움직일 수 있는지 본다
                # (대기 위치가 없으면 바로 격리)
                self._release(task_id, robot_id)
                task.phase = ''
                self.stall_count += 1
                robot = self.robots.get(robot_id)
                if robot is not None:
                    self._still.pop(robot_id, None)
                    if self.config.wait_stations:
                        self._proving[robot_id] = robot.info.xy
                        self._return_after.add(robot_id)
                    else:
                        self._stuck_at[robot_id] = robot.info.xy
                        self.quarantine.add(robot_id)
                return True
        if state == STATE_FAILED and error_code == ERROR_TASK_TAKEN:
            owner = self.claims.owner(task_id, now)
            if owner is not None:
                self._hand_over(task, owner, STATE_COMPLETED if self.claims.completed(task_id, owner)
                                else STATE_IN_PROGRESS)
            else:
                # 주인이 안 보이면(그 사이 놓았거나 죽음) 큐로 되돌려 다시 맡긴다
                self._release(task_id, robot_id)
            return True
        if not (self.config.exception_manager and task.loaded and not task.for_robot):
            # 예외 관리가 붙잡을 실은 작업은 세지 않는다: 격리되면 붙잡기가 풀려 다른 로봇이 픽업부터 다시 한다
            self._count_failure(robot_id, state, error_code)
        if state == STATE_FAILED and error_code != ERROR_CANCELED and self.config.exception_manager:
            self._fail_to_manager(task, robot_id, now)
        elif state == STATE_FAILED and error_code != ERROR_CANCELED and task.failures < self.config.failed_retries:
            task.failures += 1
            task.state = STATE_PENDING
            task.assignee = ''
            task.assignment_id = 0
            # 짐을 실은 뒤 실패: 그 로봇에게만 다시 낸다 (로봇은 픽업을 건너뛴다)
            if task.loaded and self.config.retry_loaded_on_same_robot and not task.for_robot:
                task.retry_robot = robot_id
        else:
            task.state = state
        if state in FINISHED:
            robot = self.robots.get(robot_id)
            if robot is not None and robot.task_id == task_id:
                robot.task_id = ''
            # 충전을 마쳤거나 피크 목표에 닿아 서버가 끝낸 충전 → 대기 위치로
            ended = state == STATE_COMPLETED or (error_code == ERROR_CANCELED and task_id in self._stopping)
            if ended and task.for_robot and task.info.task_type == TYPE_CHARGE and self.config.wait_stations:
                self._return_after.add(robot_id)
            self._stopping.pop(task_id, None)
            if not task.for_robot and task.info.task_type not in (TYPE_CHARGE, TYPE_RETURN):
                # 평균 업무 시간(배정 → 완료)과 유휴 시작 시각 (수시 충전)
                if state == STATE_COMPLETED and task.assigned_at is not None:
                    self.demand.completed(now - task.assigned_at)
                self._idle_since[robot_id] = now
                self._after_work.add(robot_id)
            if task.for_robot and task.info.task_type == TYPE_RETURN:
                self._recalling.pop(task_id, None)
                if error_code == ERROR_CANCELED:
                    # 일을 주려고 끊은 복귀: 그 일을 못 받으면 idle_return_s 뒤에 다시 돌아간다
                    self._idle_since[robot_id] = now
                    self._after_work.add(robot_id)
                elif robot is not None and task.state == STATE_FAILED:
                    # 빈 손으로 대기 위치도 못 간다 (재시도까지 실패): 갇힌 로봇. 움직일 때까지 격리한다
                    self._stuck_at[robot_id] = robot.info.xy
                    self.quarantine.add(robot_id)
                if task.state in FINISHED:
                    self._proving.pop(robot_id, None)
            # 실패를 다시 맡기는 경우(task.state PENDING)는 장부를 그대로 둔다 (같은 로봇에게 다시 간다)
            if task_id in self.sessions and task.state in FINISHED:
                self._close_session(task_id, state, error_code, now)
        return True

    def _fail_to_manager(self, task: TaskEntry, robot_id: str, now: float = 0.0) -> None:
        """예외 관리가 켜진 FAILED (취소 아님): 같은 로봇에게 같은 목표를 그대로 다시 내지 않는다.

        - 서버가 낸 충전·복귀: 다시 내지 않고 실패로 남긴다 (복귀 실패는 아래 갇힘 격리로 이어진다)
        - 짐을 실은 작업: 그 로봇에게 붙잡아 둔다(retry_robot + held). 로봇은 다른 일을 받지 않고 그 자리에서 기다린다.
          예외 관리가 다시 내기 간격(10→60 s)·직원 확인·로봇 옮겨짐에 release_hold로 풀면 같은 로봇에게 새 번호로 다시 간다
        - 짐을 안 실은 작업: 큐로 되돌리고(손님 주문은 버리지 않는다, failed_retries는 예외 관리를 끈 때만), 그 로봇은
          움직일 때까지 일반 작업을 주지 않는다 (안 움직이는 로봇 취소와 같은 _proving·대기 자리 복귀, 대기 자리가 없으면
          격리). 같은 주문이 되풀이 실패하면 예외 관리가 직원을 부른다 (12/4: 두 번째 실패에 FAILED로 주문이 사라졌다).
          unloaded_backoff_after번째 실패부터는 간격(not_before)을 두고 다시 맡긴다 (12/5: 끝없이 돌며 로봇을 하나씩 뺐다)
        """
        if task.for_robot:
            task.state = STATE_FAILED
            return
        task.failures += 1
        task.last_failed_robot = robot_id
        if task.loaded:
            task.state = STATE_PENDING
            task.assignee = ''
            task.assignment_id = 0
            task.retry_robot = robot_id
            task.held = True
            return
        task.state = STATE_PENDING
        task.assignee = ''
        task.assignment_id = 0
        n = self.config.unloaded_backoff_after
        if n > 0 and task.failures >= n:
            delay = min(self.config.unloaded_backoff_first_s * 2 ** (task.failures - n),
                        self.config.unloaded_backoff_max_s)
            task.not_before = now + delay
        robot = self.robots.get(robot_id)
        if robot is not None:
            self._still.pop(robot_id, None)
            if self.config.wait_stations:
                self._proving[robot_id] = robot.info.xy
                self._return_after.add(robot_id)
            else:
                self._stuck_at[robot_id] = robot.info.xy
                self.quarantine.add(robot_id)

    def held_task(self, robot_id: str, waiting: bool = False) -> Optional[TaskEntry]:
        """예외 관리가 그 로봇에게 붙잡아 둔 짐 실은 작업 (없으면 None).

        waiting이면 붙잡기를 풀었지만 아직 못 보낸 작업도 (로봇이 MODE_ERROR·비상정지·충전 예약이라 기다리는 중).
        로봇은 짐을 든 채 그 자리에 서 있으니 예외 관리에는 붙잡힌 로봇으로 보여야 에피소드가 이어지고 60 s 직원 호출이 난다
        (안 그러면 일 없는 로봇으로 보여 5 s 뒤 에피소드가 닫히고, 로봇이 안 돌아오면 아무도 모른 채 멈춘다, 12/4 검토)
        """
        for t in self.tasks.values():
            if ((t.held or waiting) and t.retry_robot == robot_id and not t.assignee
                    and t.state == STATE_PENDING):
                return t
        return None

    def release_hold(self, robot_id: str) -> bool:
        """로봇이 붙잡힌 자리에서 나아갔다: 붙잡아 둔 작업을 같은 로봇에게 새 명령 번호로 다시 낼 수 있게 한다."""
        task = self.held_task(robot_id)
        if task is None:
            return False
        task.held = False
        return True

    def request_requeue(self, robot_id: str, now: float) -> Optional[Outgoing]:
        """예외 관리의 넘기기: 그 로봇의 픽업 전 일반 작업 취소 명령 (안 움직이는 로봇 stall_s와 같은 길).

        취소 완료가 오면 on_status가 작업을 큐로 되돌리고(재시도로 세지 않음) 로봇을 대기 자리로 보낸다.
        넘길 수 없으면(작업 없음·서버 작업·짐 실음·이미 취소 중) None.
        """
        robot = self.robots.get(robot_id)
        task_id = robot.task_id if robot is not None else ''
        entry = self.tasks.get(task_id)
        if (entry is None or entry.assignee != robot_id or entry.for_robot or entry.loaded
                or entry.phase not in self.config.interruptible_phases
                or task_id in self._stalling or task_id in self._interrupting):
            return None
        return self._start_stall_cancel(robot_id, task_id, now)

    def _start_stall_cancel(self, robot_id: str, task_id: str, now: float) -> Outgoing:
        assignment_id = self._next_assignment_id
        self._next_assignment_id += 1
        self._stalling[task_id] = (assignment_id, now)
        return Outgoing(assignment_id, robot_id, task_id, first=True)

    def _count_failure(self, robot_id: str, state: int, error_code: int) -> None:
        """같은 자리에서 연달아 실패한 횟수를 세고 stuck_after_failures에 닿으면 격리한다 (재시도로 되돌린 실패도 센다)."""
        limit = self.config.stuck_after_failures
        if limit <= 0 or state not in FINISHED:
            return
        if state == STATE_COMPLETED:
            self._fail_streak.pop(robot_id, None)
            return
        robot = self.robots.get(robot_id)
        if state != STATE_FAILED or error_code == ERROR_CANCELED or robot is None:
            return
        xy = robot.info.xy
        at, count = self._fail_streak.get(robot_id, (xy, 0))
        if math.dist(xy, at) > self.config.stuck_release_m:
            at, count = xy, 0
        self._fail_streak[robot_id] = (at, count + 1)
        if count + 1 >= limit:
            self._stuck_at[robot_id] = xy
            self.quarantine.add(robot_id)

    # ---- 출력 ----

    def assign(self, now: float, aging_now: Optional[float] = None) -> tuple[list[Outgoing], list[AssignmentRow]]:
        """큐의 작업을 놀고 있는 로봇에 맡긴다. 작업이나 후보가 없으면 알고리즘을 부르지 않는다.

        이미 다른 로봇이 맡았다고 보고한 작업은 맡기지 않고 그 로봇(주인)에게 넘긴다.
        aging_now: aging(DispatcherConfig.aging_rate)의 지금 시각. now(실제 시간, 재전송·생존 판정)와 달리
        add_task의 received_at(TaskEntry.received_at)과 같은 시계여야 한다 - 시뮬레이션에서는 시뮬레이션 시간.
        None이면 aging 끔.
        """
        aging = (Aging(self.config.aging_rate, aging_now)
                 if self.config.aging_rate > 0 and aging_now is not None else None)
        for t in self.tasks.values():
            if t.state == STATE_PENDING and not t.assignee:
                owner = self.claims.owner(t.info.task_id, now)
                if owner is not None:
                    self._hand_over(t, owner, STATE_COMPLETED if self.claims.completed(t.info.task_id, owner)
                                    else STATE_IN_PROGRESS)
        # 서버가 낸 충전을 먼저 보낸다 (그 로봇에게 다른 작업을 주지 않게). 복귀는 할당 알고리즘 뒤.
        # 수시 충전의 기회 충전 예약은 일반 업무 뒤(dispatch_directed)에 보낸다 (업무 우선)
        commands = self._assign_directed(TYPE_CHARGE, now, required_only=self.opportunity)
        # 짐을 실은 채 실패한 작업은 그 로봇에게 다시 낸다 (일반 배정·기회 충전보다 먼저: 그 로봇이 다른 일을 받지 않게)
        retry_commands, retry_rows = self._assign_loaded_retries(now)
        commands += retry_commands
        # aging은 받은 시각(received_at)으로 잰다. info.created(Task.created_time)는 기록용으로만 남긴다
        queued = self._station_free(
            [replace(t.info, created=t.received_at) for t in self.tasks.values()
             if t.state == STATE_PENDING and not t.assignee and not t.for_robot and not t.retry_robot
             and t.not_before <= now],
            aging)
        # 격리(quarantine): 취소 확인을 못 받은 로봇(수시 충전), 복귀가 끝내 실패한 갇힌 로봇
        reserved = self._reserved() | self.quarantine | set(self._proving) | self._clearing(now)
        free = [
            replace(r.info, load=r.load) for r in self.robots.values()
            if self._free(r, now) and r.info.robot_id not in reserved
        ]
        candidates = filter_candidates(free, self.config.min_battery_percent)
        if not queued or not candidates:
            # 후보가 없어도 하역 자리에 선 로봇은 미리 비키게 한다 (복귀 중인 로봇을 불러 맡길 수 있다)
            self._evict_standing(queued, now, pickup=False)
            return commands + self._assign_directed(TYPE_RETURN, now), retry_rows

        cost_name, cost_fn = self._current_cost_fn(now)
        route_cost = cost_fn if cost_name == 'route_time' else None
        cost_fn = make_battery_cost(cost_fn, self.config.chargers, self.config.energy, self.config.battery_weight)
        feasible = None
        if self.config.energy_check:
            queue = self.charge_queue(now) if self.config.charging_enabled else None
            feasible = make_energy_feasible(self.config.chargers, self.config.energy, queue,
                                            self.config.charge.low_percent if queue is not None else None)
        self._evict_standing(queued, now, pickup=False)
        if route_cost is not None:
            # 경로가 없는 (로봇, 작업)은 뺀다 (물리적 unreachable). 계산 시간 초과는 직선 시간으로 대신하고 빼지 않는다
            energy_ok = feasible

            def feasible(robot, task, energy_ok=energy_ok):
                return math.isfinite(route_cost(robot, task)) and (energy_ok is None or energy_ok(robot, task))
        feasible = self._not_standing_on(feasible, now)
        feasible = self._not_lost_robot(feasible, queued)
        result = self._assign_fn(queued, candidates, cost_fn, feasible, aging=aging)
        # 픽업 자리에 선 로봇이 그 작업을 못 맡았으면(배터리 등) 그 로봇도 비키게 한다
        self._evict_standing([info for info in queued if info.task_id not in result.assignments], now, pickup=True)
        if route_cost is not None:
            self._route_warnings(queued, result.unassigned, candidates, now)
        call_id = self._next_call_id
        self._next_call_id += 1
        by_id = {r.robot_id: r for r in candidates}

        rows = retry_rows
        for info in queued:
            robot_id = result.assignments.get(info.task_id)
            if robot_id is None:
                continue
            assignment_id = self._next_assignment_id
            self._next_assignment_id += 1
            task = self.tasks[info.task_id]
            task.assignee = robot_id
            task.assignment_id = assignment_id
            task.assigned_at = now
            task.phase = ''
            task.loaded = False
            task.departed = False
            robot = self.robots[robot_id]
            robot.task_id = info.task_id
            robot.load += 1
            self._pending[assignment_id] = _PendingAck(robot_id, info.task_id, now)
            commands.append(Outgoing(assignment_id, robot_id, info.task_id, first=True))
            rows.append(AssignmentRow(
                call_id, self.config.algorithm, cost_name, info.task_id, robot_id,
                cost_fn(by_id[robot_id], info)))
        for task_id in result.unassigned:
            rows.append(AssignmentRow(
                call_id, self.config.algorithm, cost_name, task_id, '', None))
        return commands + self._assign_directed(TYPE_RETURN, now), rows

    def plan_charging(self, now: float, t: Optional[float] = None) -> list[ChargeTask]:
        """자동 충전 (charging_enabled): 배터리 낮은 로봇에게 충전, 충전을 마친 로봇에게 대기 위치 복귀 작업을 만든다.

        만든 작업은 장부에 넣고(for_robot) 돌려준다. 노드가 payload를 붙인 뒤 assign()이 보낸다.
        보내기 전에 로봇이 죽으면(robot_timeout_s) 그 작업은 지운다. 충전 차례를 기다리는 로봇은 charge_waiting.
        t는 피크 대비용 일정 시각이다 (ChargeConfig.peaks와 같은 시계, 없으면 피크 대비를 끈다).
        """
        self.sched_t = t
        if self.opportunity:
            # 수시 충전: 인터럽트로 작업을 놓은 로봇도 _plan_required가 필수 충전으로 연다 (장부·출차 확인·비켜 세우기)
            return self._plan_required(now)
        alive = self._alive(now)
        # 배터리 부족 인터럽트로 작업을 놓은 로봇: 최소 운영 대수와 상관없이 가장 가까운 빈 충전기로 (자동 충전을 꺼도)
        created = self._charge_interrupted(alive, now)
        charging = self.config.charging_enabled and bool(self.config.chargers)
        # 충전도 배달 뒤 복귀도 꺼져 있어도, 안 움직여 작업을 되돌린 로봇의 복귀(_return_after)와 격리한 로봇의 다시
        # 시험(stuck_retry_s)은 내야 한다. 여기서 끝내면 그 로봇은 복귀도 일반 작업도 격리 로그도 없이 빠진다 (#399 리뷰)
        if not charging and not self._idle_return and not self._return_after and not self._stuck_retry_due():
            return created
        for task_id, entry in list(self.tasks.items()):
            if entry.for_robot and not entry.assignee and entry.state == STATE_PENDING and entry.for_robot not in alive:
                del self.tasks[task_id]
        if charging:
            reserved = self._reserved() | self.quarantine | set(self._proving)
            plan = plan_charging([r.info for r in alive.values()],
                                 {rid for rid, r in alive.items() if self._free(r, now) and rid not in reserved},
                                 self._charging(), self.config.chargers, self.config.charge, t)
            self.charge_waiting = plan.waiting
            by_name = {s.name: s for s in self.config.chargers}
            for order in plan.orders:
                self._return_after.discard(order.robot_id)
                created.append(self._add_directed(order.robot_id, TYPE_CHARGE, by_name[order.station], now))
        return created + self._plan_returns(alive, now)

    def _plan_returns(self, alive: dict[str, RobotEntry], now: float) -> list[ChargeTask]:
        """충전을 마친 로봇·배달 뒤 오래 쉰 로봇·작업이 쓸 자리에 선 로봇: 일을 받아 이미 떠났으면 그만, 아니면 빈
        대기 위치로 (legacy·opportunity 같음). 수시 충전에서는 plan_opportunity가 충전 보낼 로봇을 정한 뒤에 부른다."""
        self._retry_stuck(alive, now)
        self._mark_idle_returns(alive, now)
        created = []
        reserved = self._reserved()
        for rid in sorted(self._return_after):
            robot = alive.get(rid)
            if robot is None or robot.task_id:
                self._return_after.discard(rid)
                continue
            if rid in reserved or robot.info.mode in (MODE_ERROR, MODE_ESTOP):
                # 고장 모드(구역 후진 한도·위치 잃음, 스스로 풀림)·비상정지는 할당을 거절한다: 보내면 거절 → 다시 냄을 tick마다
                # 되풀이했다 (12/4 상태표 §8). 목록에 남겨 풀리면 낸다
                continue
            taken = {t.station for t in self.tasks.values()
                     if t.for_robot and t.info.task_type == TYPE_RETURN and t.state not in FINISHED}
            taken |= {s.name for s in self.config.wait_stations for other, r in alive.items()
                      if other != rid and math.dist(r.info.xy, s.xy) <= self.config.charge.occupied_radius_m}
            station = nearest_free(robot.info.xy, self.config.wait_stations, taken)
            if station is None:
                continue
            self._return_after.discard(rid)
            created.append(self._add_directed(rid, TYPE_RETURN, station, now))
        return created

    def charge_queue(self, now: float) -> ChargeQueue:
        """지금 충전 대기열 (에너지 예측 배정이 충전 차례 대기 시간을 추정하는 데 쓴다).

        대기 로봇 수는 마지막 plan_charging의 charge_waiting이다 (노드는 할당 직전에 부른다).
        """
        model = self.config.energy
        alive = [r for r in self.robots.values()
                 if not r.decentral and now - r.last_seen <= self.config.robot_timeout_s]
        charging = self._charging()
        by_name = {s.name: s.xy for s in self.config.chargers}
        remaining = tuple(charge_remaining_s(self.robots[rid].info, by_name.get(name, self.robots[rid].info.xy), model)
                          for rid, name in charging.items() if rid in self.robots)
        slots = max_charging(len(alive), self.config.charge, self.sched_t) - len(charging)
        free_chargers = len(self.config.chargers) - len(set(charging.values()))
        target = charge_target(self.sched_t, self.config.charge) or model.charge_target_percent
        cycle = max(0.0, target - self.config.charge.low_percent) / model.charge_per_s
        return ChargeQueue(remaining, len(self.charge_waiting), max(0, min(slots, free_chargers)), cycle)

    def stop_charging(self, now: float) -> list[Outgoing]:
        """피크 중 충전 목표(peak_target_percent)에 닿은 서버 충전 작업을 끝낼 취소 명령 (마지막 plan_charging 시각 기준).

        같은 작업에는 같은 명령 번호로 resend_interval_s마다 다시 보낸다 (로봇은 재전송으로 보고 같은 Ack만 낸다).
        로봇이 취소 완료(FAILED + ASSIGN_CANCELED)를 보고하면 대기 위치로 보낸다.
        """
        target = charge_target(self.sched_t, self.config.charge)
        out = []
        for task_id, entry in self.tasks.items():
            if not entry.for_robot or entry.info.task_type != TYPE_CHARGE or entry.state != STATE_IN_PROGRESS:
                continue
            robot = self.robots.get(entry.assignee)
            if robot is None:
                continue
            sent = self._stopping.get(task_id)
            if sent is None:
                if target is None or robot.info.battery_percent < target:
                    continue
                assignment_id = self._next_assignment_id
                self._next_assignment_id += 1
                self._stopping[task_id] = (assignment_id, now)
                out.append(Outgoing(assignment_id, entry.assignee, task_id, first=True))
            elif now - sent[1] >= self.config.resend_interval_s:
                self._stopping[task_id] = (sent[0], now)
                out.append(Outgoing(sent[0], entry.assignee, task_id, first=False))
        return out

    def interrupt_low_battery(self, now: float) -> list[Outgoing]:
        """작업 중 배터리 부족 인터럽트 (3단계, interrupt_enabled): 픽업 전 배송 작업의 취소 명령.

        지금 위치에서 그 작업을 끝내고 가장 가까운 충전기까지 갈 배터리가 없으면 취소한다. 같은 작업에는 같은 명령
        번호로 resend_interval_s마다 다시 보낸다. 로봇이 취소 완료(FAILED + ASSIGN_CANCELED)를 보고하면 on_status가
        작업을 큐로 되돌리고 로봇을 충전하러 보낸다. 그 전에 로봇이 픽업 도킹·짐 싣기로 넘어가면 재전송만 멈춘다.
        표시(_interrupting)는 그 작업의 끝 보고가 올 때까지 남긴다: 이미 떠난 취소는 거둘 수 없어서, 로봇이 그 취소로
        멈추면(FAILED + ASSIGN_CANCELED) 그것도 인터럽트 취소 완료로 받아 큐로 되돌려야 한다. 표시를 먼저 지우면 그
        보고가 평소 취소 규칙을 타 작업이 FAILED로 남는다 (#336 리뷰). 짐을 실은 로봇은 취소를 거절하고 끝까지 간다
        (amr_bt·가짜 로봇): 그때는 COMPLETED가 표시를 지운다.
        """
        if not self.config.interrupt_enabled or not self.config.chargers:
            return []
        model = replace(self.config.energy, reserve_percent=self.config.interrupt_reserve_percent)
        out = []
        for task_id, entry in self.tasks.items():
            sent = self._interrupting.get(task_id)
            if sent is not None:
                if entry.state in FINISHED or not entry.assignee:
                    del self._interrupting[task_id]
                elif entry.phase not in self.config.interruptible_phases:
                    # 그 사이 픽업 도킹·짐 싣기로 넘어갔다: 더 보내지 않는다. 표시는 끝 보고까지 남긴다 (위 설명)
                    pass
                elif now - sent[1] >= self.config.resend_interval_s:
                    self._interrupting[task_id] = (sent[0], now)
                    out.append(Outgoing(sent[0], entry.assignee, task_id, first=False))
                continue
            if (entry.for_robot or entry.state != STATE_IN_PROGRESS or not entry.assignee
                    or entry.phase not in self.config.interruptible_phases):
                continue
            robot = self.robots.get(entry.assignee)
            if robot is None or now - robot.last_seen > self.config.robot_timeout_s:
                continue
            need = required_percent(robot.info.xy, entry.info, self.config.chargers, model)
            if robot.info.battery_percent >= need:
                continue
            assignment_id = self._next_assignment_id
            self._next_assignment_id += 1
            self._interrupting[task_id] = (assignment_id, now)
            out.append(Outgoing(assignment_id, entry.assignee, task_id, first=True))
        return out

    def _stuck_retry_due(self) -> bool:
        """격리한 로봇을 다시 시험할 일이 있는지 (stuck_retry_s가 켜져 있고 대기 위치와 갇힌 로봇이 있다)."""
        return self.config.stuck_retry_s > 0 and bool(self.config.wait_stations) and bool(self._stuck_at)

    def _retry_stuck(self, alive: dict[str, RobotEntry], now: float) -> None:
        """갇힌 것으로 격리한 로봇을 stuck_retry_s 뒤에 대기 위치 복귀로 시험한다 (격리를 풀고 proving으로 옮긴다)."""
        for rid in list(self._stuck_since):
            if rid not in self._stuck_at:
                del self._stuck_since[rid]
        if self.config.stuck_retry_s <= 0 or not self.config.wait_stations:
            return
        for rid, xy in list(self._stuck_at.items()):
            since = self._stuck_since.setdefault(rid, now)
            robot = alive.get(rid)
            if now - since < self.config.stuck_retry_s or robot is None or robot.task_id:
                continue
            del self._stuck_at[rid]
            del self._stuck_since[rid]
            self._fail_streak.pop(rid, None)
            self.quarantine.discard(rid)
            self._proving[rid] = robot.info.xy
            self._return_after.add(rid)
            self.stuck_retry_count += 1

    def _track_still(self, robot: RobotEntry, now: float) -> None:
        """이동 단계의 일반 작업을 든 로봇이 stuck_release_m 안에 머문 시작 시각을 잰다 (stalled_cancels가 본다)."""
        rid = robot.info.robot_id
        task = self.tasks.get(robot.task_id) if robot.task_id else None
        # 예외 관리가 켜져 있으면 막힘 판단은 그쪽 한 곳이 한다 (주인 하나)
        counting = (self.config.stall_s > 0 and not self.config.exception_manager and task is not None and not task.for_robot
                    and task.state == STATE_IN_PROGRESS and task.phase in STALL_PHASES
                    and rid not in self.zone_waiting and rid not in self.stop_waiting)
        at = self._still.get(rid)
        if not counting:
            self._still.pop(rid, None)
            self._stalled_loaded.pop(rid, None)
        elif at is None or math.dist(robot.info.xy, at[0]) > self.config.stuck_release_m:
            self._still[rid] = (robot.info.xy, now)
            self._stalled_loaded.pop(rid, None)

    def stalled_cancels(self, now: float) -> list[Outgoing]:
        """안 움직이는 로봇 (stall_s): 픽업 전 작업의 취소 명령. 짐을 실은 로봇은 stalled_loaded()에 넣기만 한다.

        취소는 배터리 부족 인터럽트와 같은 길을 탄다: 같은 작업에는 같은 번호로 resend_interval_s마다 다시 보내고,
        로봇이 취소 완료(FAILED + ASSIGN_CANCELED)를 보고하면 on_status가 작업을 큐로 되돌리고 로봇을 대기 위치로 보낸다.
        그 전에 로봇이 싣기로 넘어가면 재전송만 멈춘다.
        """
        if self.config.stall_s <= 0 and not self._stalling:
            return []
        out = []
        for task_id, sent in list(self._stalling.items()):
            entry = self.tasks.get(task_id)
            if entry is None or entry.state in FINISHED or not entry.assignee:
                del self._stalling[task_id]
            elif (entry.phase in self.config.interruptible_phases
                  and now - sent[1] >= self.config.resend_interval_s):
                self._stalling[task_id] = (sent[0], now)
                out.append(Outgoing(sent[0], entry.assignee, task_id, first=False))
        for rid, (xy, since) in self._still.items():
            robot = self.robots.get(rid)
            if (robot is None or now - since < self.config.stall_s
                    or now - robot.last_seen > self.config.robot_timeout_s):
                continue
            task_id = robot.task_id
            entry = self.tasks.get(task_id)
            if entry is None or entry.assignee != rid or task_id in self._stalling or task_id in self._interrupting:
                continue
            if entry.phase not in self.config.interruptible_phases:
                self._stalled_loaded[rid] = xy
                continue
            out.append(self._start_stall_cancel(rid, task_id, now))
        return out

    def proving_robots(self) -> dict[str, tuple[float, float]]:
        """안 움직여서 작업을 되돌린 뒤 대기 위치 복귀로 움직일 수 있는지 보는 로봇 → 그때 위치."""
        return dict(self._proving)

    def stalled_loaded(self) -> dict[str, tuple[float, float]]:
        """짐을 실은 채 stall_s 넘게 안 움직이는 로봇 → 머문 위치. 취소하지 않는다 (움직이거나 단계가 바뀌면 빠진다)."""
        return dict(self._stalled_loaded)

    def interrupting(self) -> set[str]:
        """인터럽트 취소를 보내고 끝 보고(취소 완료·완료·실패)를 기다리는 작업."""
        return set(self._interrupting)

    def interrupt_need(self, task_id: str) -> Optional[float]:
        """인터럽트 판단에 쓴 필요 배터리 [%] (로그용). 맡은 로봇이 없으면 None."""
        entry = self.tasks.get(task_id)
        robot = self.robots.get(entry.assignee) if entry is not None and entry.assignee else None
        if robot is None or not self.config.chargers:
            return None
        model = replace(self.config.energy, reserve_percent=self.config.interrupt_reserve_percent)
        return required_percent(robot.info.xy, entry.info, self.config.chargers, model)

    # ---- 수시 충전 (charging.policy=opportunity, 명세 A.5) ----
    #
    # 노드가 한 번 배정할 때 부르는 순서 (모두 한 스레드에서 같은 장부를 본다):
    #   plan_charging (= _plan_required: 장부 정리 → 필수 충전 예약 → 자리가 없으면 기회 충전 하나를 비켜 세움 → 복귀)
    #   → assign (일반 업무, 기존 우선순위·aging·claim·에너지 검사 그대로)
    #   → plan_opportunity (수요 계산 → 모자라면 기회 충전 회수 → 남는 유휴 로봇 기회 충전 → 충전기 비우기)
    #   → dispatch_directed (새 충전·복귀 작업 발송) → charge_cancels (취소 명령 첫 발송·재전송)

    @property
    def opportunity(self) -> bool:
        """수시 충전이 켜져 있는지 (charging.enabled + policy opportunity + 충전기 있음)."""
        return (self.config.charging_enabled and self.config.charge.policy == POLICY_OPPORTUNITY
                and bool(self.config.chargers))

    def charge_phase(self, session: ChargeSession) -> str:
        """충전 장부의 지금 단계 (작업 장부·로봇 보고에서 읽는다)."""
        if session.cancel_assignment_id:
            return PHASE_CANCEL_PENDING
        task = self.tasks.get(session.task_id)
        if task is None or not task.assignee:
            return PHASE_RESERVED
        robot = self.robots.get(session.robot_id)
        if session.charging_started_at is not None or (robot is not None and robot.info.mode == MODE_CHARGING):
            return PHASE_CHARGING
        if task.phase == PHASE_DOCKING:
            return PHASE_DOCKING
        return PHASE_GO_CHARGE

    def plan_opportunity(self, now: float) -> list[ChargeTask]:
        """assign() 뒤: 수요가 모자라면 기회 충전을 회수하고, 남는 유휴 로봇을 기회 충전에 보낸다.

        만든 작업은 장부에 넣고 돌려준다 (노드가 payload를 붙인 뒤 dispatch_directed가 보낸다). 취소 명령은
        charge_cancels가 꺼낸다. 수요 계산은 last_demand에 남긴다.
        """
        if not self.opportunity:
            return []
        cfg, model = self.config.charge, self.config.energy
        radius = cfg.occupied_radius_m
        alive = self._alive(now)
        for s in list(self.sessions.values()):
            robot = self.robots.get(s.robot_id)
            if (s.reason == REASON_OPPORTUNITY and self.charge_phase(s) == PHASE_RESERVED and robot is not None
                    and robot.task_id and robot.task_id != s.task_id):
                # 보내기 전 기회 충전 예약의 로봇이 일반 업무를 맡았다: 예약을 지운다 (취소 명령 없음)
                self.tasks.pop(s.task_id, None)
                del self.sessions[s.task_id]
                self._event('cancel_unsent', s, detail='work')
        session_of = {s.robot_id: s for s in self.sessions.values()}
        # 운영 가능: 정상(오류·E-Stop·격리 아님) + 할당 하한 이상 + 필수 충전 중·인터럽트로 충전하러 갈 로봇 아님
        # (기회 충전 로봇은 넣는다)
        operable = [r for rid, r in alive.items() if self._healthy(r)
                    and r.info.battery_percent >= self.config.min_battery_percent and rid not in self._charge_now
                    and not (rid in session_of and session_of[rid].reason == REASON_REQUIRED)]
        n = len(operable)
        if cfg.min_in_service > n and alive:
            # 상태를 보낸 로봇이 하나도 없는 시작 직후는 알리지 않는다
            if not self._clamp_warned:
                self._clamp_warned = True
                self.charge_events.append(ChargeEvent(
                    'clamp', detail=f'min_in_service {cfg.min_in_service} > 운영 가능 {n}대 → {n}대로 본다'))
        elif cfg.min_in_service <= n:
            self._clamp_warned = False
        busy = sum(1 for r in alive.values()
                   if r.task_id and r.task_id in self.tasks and not self.tasks[r.task_id].for_robot)
        # 맡기지 못한 일반 작업. 스테이션 예약으로 잠깐 못 맡기는 작업은 로봇을 더 불러도 못 맡으니 뺀다
        queued = self._station_free([replace(t.info, created=t.received_at) for t in self.tasks.values()
                                     if t.state == STATE_PENDING and not t.assignee and not t.for_robot
                                     and not t.retry_robot and t.not_before <= now])
        feasible = self._feasible_fn(now)
        # 필요 대수에는 일하지 않는 운영 가능 로봇(유휴·기회 충전)이 맡을 수 있는 대기 작업만 센다. 그런 로봇이 아무도 못
        # 하는 작업(너무 멀어 에너지가 모자람 등)은 일하는 로봇이 끝내고 맡으니 busy로 이미 셌다. 세면 회수한 로봇이
        # 그 작업도 못 하고 충전도 못 한 채 서 있었다 (#377 리뷰)
        pool = [r for r in operable if not (r.task_id and r.task_id in self.tasks and not self.tasks[r.task_id].for_robot)]
        # 바쁠 때 업무로 돌릴 수 있는 필수 충전 로봇(busy_target_percent 이상)도 맡을 사람으로 본다
        busy_pool = [self.robots[s.robot_id] for s in self.sessions.values()
                     if cfg.busy_target_percent > 0 and s.reason == REASON_REQUIRED and not s.cancel_assignment_id
                     and s.robot_id in self.robots and self._battery(s.robot_id) >= cfg.busy_target_percent]
        servable = [t for t in queued if any(feasible(r.info, t) for r in pool + busy_pool)]
        rate, mean_s = self.demand.rate(now), self.demand.mean_service_s()
        required = required_robots(n, busy, len(servable), rate, mean_s, cfg)
        opp = [s for s in self.sessions.values() if s.reason == REASON_OPPORTUNITY and not s.cancel_assignment_id]
        recalling = [s for s in self.sessions.values() if s.cancel_reason in (CANCEL_DEMAND, CANCEL_BUSY_TARGET)]

        def can_take(entry: RobotEntry) -> bool:
            return any(feasible(entry.info, t) for t in servable)

        # 1) 회수. 실제 대기 작업이 있으면 급하다(최소 충전 시간 무시). 상태 보고가 늦어 아직 IDLE이 아닌 빈 로봇
        #    (방금 작업을 끝냄)은 곧 맡으므로 그만큼 덜 부른다
        soon_free = sum(1 for rid, r in alive.items() if not r.task_id and rid not in session_of and self._healthy(r)
                        and r.info.mode != MODE_IDLE and r.info.battery_percent >= self.config.min_battery_percent)
        urgent_n = max(0, len(servable) - len(recalling) - soon_free)
        order = sorted(opp, key=lambda s: recall_key(
            s.robot_id, self._battery(s.robot_id), self.charge_phase(s),
            s.robot_id in self.robots and can_take(self.robots[s.robot_id]), self._keep_charging(s.robot_id)))
        picked: list[ChargeSession] = []
        for s in order:                                   # 급한 몫: 대기 작업을 실제로 맡을 수 있는 로봇만
            if len(picked) >= urgent_n:
                break
            if s.robot_id in self.robots and can_take(self.robots[s.robot_id]):
                picked.append(s)
        # 급한 몫이 남으면 busy_target_percent 이상 충전한 필수 충전도 업무로 돌린다 (배터리 높은 순). 충전기가 일찍 비어
        # 충전을 기다리던 로봇이 들어가고, 일할 로봇이 0대가 되지 않게 한다
        busy_picked: list[ChargeSession] = []
        if cfg.busy_target_percent > 0 and len(picked) < urgent_n:
            for s in sorted((s for s in self.sessions.values()
                             if s.reason == REASON_REQUIRED and not s.cancel_assignment_id
                             and self._battery(s.robot_id) >= cfg.busy_target_percent),
                            key=lambda s: (-self._battery(s.robot_id), s.robot_id)):
                if len(picked) + len(busy_picked) >= urgent_n:
                    break
                if s.robot_id in self.robots and can_take(self.robots[s.robot_id]):
                    busy_picked.append(s)
        # 예측 몫: 필요 대수에 모자라는 만큼만 (급한 몫을 못 채웠다고 맡지도 못할 로봇을 더 부르지 않는다)
        total_n = max(len(picked), required - (n - len(opp)))
        for s in order:                                   # 예측 몫: 배터리 여유 + 최소 충전 시간
            if len(picked) >= total_n:
                break
            r = self.robots.get(s.robot_id)
            if s in picked or r is None or r.info.battery_percent < cfg.recall_min_percent:
                continue
            if s.charging_started_at is not None and now - s.charging_started_at < cfg.min_charge_s:
                continue
            picked.append(s)
        for s in picked:
            self._recall(s, CANCEL_DEMAND, now)
        for s in busy_picked:
            self._recall(s, CANCEL_BUSY_TARGET, now)

        # 2) 남는 유휴 로봇을 기회 충전. 필수 충전이 자리를 기다리면 새로 시작하지 않는다
        created: list[ChargeTask] = []
        opp_after = len(opp) - len(picked)
        slots = n - required - opp_after
        if not self.charge_slot_waiting:
            reserved = self._reserved()
            cands = sorted(
                (r for rid, r in alive.items()
                 if self._ready(r, now) and rid not in session_of and rid not in reserved
                 and cfg.low_percent <= r.info.battery_percent < cfg.opportunity_start_percent
                 and now >= self._cooldown_until.get(rid, -math.inf)
                 and now - self._idle_since.get(rid, now) >= cfg.min_idle_s),
                key=lambda r: (r.info.battery_percent, r.info.robot_id))
            for r in cands:
                if slots <= 0:
                    break
                rid = r.info.robot_id
                if servable and can_take(r):
                    continue                              # 맡을 작업이 있으면 일한다
                free = [s for s in self.config.chargers if s.name not in self._taken_chargers(alive, rid)]
                if not free:
                    break
                station = min(free, key=lambda s: (math.dist(r.info.xy, s.xy), s.name))
                travel = 0.0 if math.dist(r.info.xy, station.xy) <= radius else path_m(r.info.xy, station.xy, model)
                if arrival_percent(r.info.battery_percent, travel, model) < model.reserve_percent:
                    continue
                idle_s = predicted_idle_s(rate, n - opp_after - 1 - required, cfg)
                gain = opportunity_gain(r.info.battery_percent, travel, idle_s, cfg.dock_s, cfg.exit_s, model)
                if gain < cfg.min_net_gain_percent:
                    continue
                created.append(self._open_session(rid, station, REASON_OPPORTUNITY, now))
                opp_after += 1
                slots -= 1

        # 3) 충전기 위에 서서 충전하지 않는 유휴 로봇은 대기 위치로 비켜 준다: 기회 충전 기준 이상이거나,
        #    필수 충전이 자리를 기다리거나, cooldown이 끝났는데도 이번에 다시 고르지 않았을 때
        if self.config.wait_stations:
            chosen = {o.robot_id for o in created}
            for rid, r in alive.items():
                if rid in chosen or rid in session_of or rid in self._return_after or not self._ready(r, now):
                    continue
                if not any(math.dist(r.info.xy, s.xy) <= radius for s in self.config.chargers):
                    continue
                if (r.info.battery_percent >= cfg.opportunity_start_percent or self.charge_slot_waiting
                        or now >= self._cooldown_until.get(rid, -math.inf)):
                    self._return_after.add(rid)
        created += self._plan_returns(alive, now)

        self.last_demand = DemandSnapshot(
            operable=n, busy=busy, queued=len(queued), servable=len(servable), rate=rate, mean_service_s=mean_s,
            required=required,
            opportunity=opp_after, required_charging=sum(1 for s in self.sessions.values()
                                                         if s.reason == REASON_REQUIRED),
            recalling=len(recalling) + len(picked) + len(busy_picked))
        return created

    def dispatch_directed(self, now: float) -> list[Outgoing]:
        """plan_opportunity가 만든 충전·복귀 작업을 지금 보낼 수 있으면 보낸다 (assign과 같은 규칙)."""
        return self._assign_directed(TYPE_CHARGE, now) + self._assign_directed(TYPE_RETURN, now)

    def charge_cancels(self, now: float) -> list[Outgoing]:
        """수시 충전 취소 명령: 이번에 새로 정한 것(first) + resend_interval_s마다 같은 번호로 재전송.

        ACK는 수신 확인일 뿐이라 최종 보고(TaskStatus FAILED·COMPLETED)가 올 때까지 다시 보낸다. 재전송 한도
        (max_resends)를 넘으면 그 로봇을 격리(quarantine)해 업무를 주지 않고 경고한다 (충전기도 계속 잡는다).
        """
        out, self._new_cancels = self._new_cancels, []
        fresh = {o.assignment_id for o in out}
        for s in self.sessions.values():
            if not s.cancel_assignment_id or s.cancel_assignment_id in fresh:
                continue
            if now - s.last_cancel_sent_at < self.config.resend_interval_s:
                continue
            # due_resends(Ack 포기)와 같은 때: 재전송 max_resends번을 마친 뒤 다음 차례. 할당 명령과 달리 그 뒤에도 같은
            # 번호로 계속 보낸다 (로봇이 돌아오면 바로 멈추게. 그 사이 IDLE·작업 없음을 보고하면 cancel_inferred로 정리)
            if s.cancel_sends - 1 >= self.config.max_resends and s.robot_id not in self.quarantine:
                self.quarantine.add(s.robot_id)
                self._event('cancel_timeout', s, detail=f'재전송 {s.cancel_sends - 1}회에도 최종 보고 없음')
            s.last_cancel_sent_at = now
            s.cancel_sends += 1
            out.append(Outgoing(s.cancel_assignment_id, s.robot_id, s.task_id, first=False))
        return out

    def _plan_required(self, now: float) -> list[ChargeTask]:
        """assign() 전: 장부 정리 → 필수 충전(인터럽트 로봇, low_percent 밑) 예약 → 복귀 (plan_charging이 opportunity에서
        부른다).

        필수 충전은 최소 운영 대수로 묶지 않는다 (안전한 에너지가 먼저, 부족은 경고). 빈 충전기가 없고 기회 충전 로봇이
        충전기를 잡고 있으면 그중 하나를 비켜 세운다. 충전기까지 갈 배터리가 없다고 추정되면 보내지 않고 알린다.
        """
        alive = self._alive(now)
        for task_id, entry in list(self.tasks.items()):
            if entry.for_robot and not entry.assignee and entry.state == STATE_PENDING and entry.for_robot not in alive:
                del self.tasks[task_id]
                session = self.sessions.pop(task_id, None)
                if session is not None:
                    self._hold_if_near(session.robot_id, session.station)
                    # 로봇은 이 작업을 계속할 수 있다 (amr_bt는 끊겨도 받은 충전을 끝까지 한다). 돌아와 보고하면 같은
                    # 충전기로 장부를 다시 만든다 (_adopt_charge). 취소를 보내던 장부면 다시 만들 때 취소는 잊는다:
                    # 로봇이 아직 그 작업을 보고하면 취소를 못 받은 것이라, 다시 회수할지는 다음 계획이 정한다
                    self._lost_sessions[task_id] = (session.robot_id, session.station, session.reason)
        self._update_exiting(alive)
        cfg, model = self.config.charge, self.config.energy
        for s in self.sessions.values():
            robot = self.robots.get(s.robot_id)
            if s.reason == REASON_OPPORTUNITY and robot is not None and robot.info.battery_percent < cfg.low_percent:
                # 충전하러 가는 사이 필수 기준 밑으로 떨어졌다: 필수로 바꿔 자동 취소에서 뺀다
                s.reason = REASON_REQUIRED
                self._event('reclassified', s)
        in_session = {s.robot_id for s in self.sessions.values()}
        # 배터리 부족 인터럽트(3단계)로 작업을 놓은 로봇: 배터리 기준과 상관없이 필수 충전, 맨 앞에 본다
        self._charge_now = {rid for rid in self._charge_now if rid in self.robots and rid not in in_session}
        interrupted = sorted((alive[rid] for rid in self._charge_now if rid in alive),
                             key=lambda r: (r.info.battery_percent, r.info.robot_id))
        reserved = self._reserved()
        need = interrupted + sorted((r for rid, r in alive.items() if rid not in in_session and rid not in reserved
                                     and self._healthy(r) and r.info.battery_percent < cfg.low_percent),
                                    key=lambda r: (r.info.battery_percent, r.info.robot_id))
        self.charge_waiting = []
        self.charge_slot_waiting = []
        created = []
        # 필수 충전에 비켜 주는 중인 충전기: 취소를 보내고 최종 보고를 기다리는 것 + 취소는 끝났지만 아직 충전기 위인 것.
        # 뒤쪽을 빼면 비켜 준 로봇이 충전기를 떠나기 전까지 tick마다 기회 충전을 하나씩 더 끊었다 (#377 리뷰).
        # 상태가 끊긴 로봇은 언제 떠날지 모르니 세지 않는다 (그 충전기는 계속 잡힌 것으로 보고 다른 충전기를 비운다)
        # 충전을 끝내고 대기 위치로 가는 로봇·일을 받아 떠나는 로봇도 곧 비운다 (_leaving). 전에는 비켜 달라고 한 것만 세서
        # 그 2~3 s 사이에 기회 충전을 하나 더 끊었다 (11/30 정책 점검 2번). exit_timeout_s가 지나도 못 떠나면 세지 않는다
        freeing = (sum(1 for s in self.sessions.values() if s.cancel_reason in (CANCEL_REQUIRED_SLOT, CANCEL_BUSY_TARGET))
                   + sum(1 for rid in self.exiting if self._leaving(rid, alive, now)))
        for r in need:
            rid = r.info.robot_id
            if not self._ready(r, now):
                # 일하는 중인 로봇은 작업을 끝낸 뒤 본다 (음식·식기를 나르는 작업을 충전 때문에 취소하지 않는다)
                self.charge_waiting.append(rid)
                continue
            free = [s for s in self.config.chargers if s.name not in self._taken_chargers(alive, rid)]
            if not free:
                self.charge_waiting.append(rid)
                self.charge_slot_waiting.append(rid)
                if freeing > 0:
                    freeing -= 1                          # 이미 비켜 달라고 한 충전기를 기다린다
                    continue
                victims = sorted((s for s in self.sessions.values()
                                  if s.reason == REASON_OPPORTUNITY and not s.cancel_assignment_id),
                                 key=lambda s: recall_key(s.robot_id, self._battery(s.robot_id),
                                                          self.charge_phase(s), True,
                                                          self._keep_charging(s.robot_id)))
                if victims:
                    self._recall(victims[0], CANCEL_REQUIRED_SLOT, now)
                else:
                    self._event('shortage', robot_id=rid, battery=r.info.battery_percent,
                                detail='빈 충전기 없음 (필수·출차 중 로봇이 모두 쓰는 중)')
                continue
            station = min(free, key=lambda s: (math.dist(r.info.xy, s.xy), s.name))
            if arrival_percent(r.info.battery_percent, path_m(r.info.xy, station.xy, model), model) < 0.0:
                self.charge_waiting.append(rid)
                self._event('unreachable', robot_id=rid, station=station.name, battery=r.info.battery_percent,
                            detail='충전기까지 갈 배터리가 없다고 추정 → 보내지 않음, 운영자 확인 필요')
                continue
            self._charge_now.discard(rid)
            created.append(self._open_session(rid, station, REASON_REQUIRED, now))
        operable = sum(1 for rid, r in alive.items() if self._healthy(r) and rid not in in_session
                       and rid not in self._charge_now and r.info.battery_percent >= self.config.min_battery_percent)
        if created and operable - len(created) < min(cfg.min_in_service, len(alive)):
            self._event('shortage', detail=f'필수 충전 때문에 운영 가능 {operable - len(created)}대 < 최소 '
                                           f'{cfg.min_in_service}대 (안전한 에너지 먼저)')
        return created + self._plan_returns(alive, now)

    def _recall(self, s: ChargeSession, reason: str, now: float) -> None:
        """기회 충전을 끝낸다. 보내기 전 예약이면 지우고, 보냈으면 취소 명령을 만든다 (charge_cancels가 보낸다)."""
        self._cooldown_until[s.robot_id] = now + self.config.charge.cooldown_s
        task = self.tasks.get(s.task_id)
        if task is None or (not task.assignee and task.state == STATE_PENDING):
            self.tasks.pop(s.task_id, None)
            self.sessions.pop(s.task_id, None)
            self._event('cancel_unsent', s, detail=reason)
            return
        # Ack 전인 할당 명령은 더 보내지 않는다 (늦게 닿아도 로봇은 더 큰 번호인 취소를 이미 봐서 무시한다)
        for assignment_id, pending in list(self._pending.items()):
            if pending.task_id == s.task_id:
                del self._pending[assignment_id]
        s.cancel_assignment_id = self._next_assignment_id
        self._next_assignment_id += 1
        s.first_cancel_at = s.last_cancel_sent_at = now
        s.cancel_sends = 1
        s.cancel_reason = reason
        self._new_cancels.append(Outgoing(s.cancel_assignment_id, s.robot_id, s.task_id, first=True))
        self._event('cancel', s, detail=reason)

    def _open_session(self, robot_id: str, station: Station, reason: str, now: float) -> ChargeTask:
        self._return_after.discard(robot_id)
        self.exiting.pop(robot_id, None)
        self._exiting_since.pop(robot_id, None)
        self._yielding.discard(robot_id)
        # 필수는 legacy와 같은 이름(charge_*), 기회 충전은 charge_opp_* (하네스 지표는 둘 다 charge_로 센다)
        order = self._add_directed(robot_id, TYPE_CHARGE, station, now,
                                   kind='charge' if reason == REASON_REQUIRED else 'charge_opp')
        s = ChargeSession(robot_id, order.task_id, station.name, reason, now)
        self.sessions[order.task_id] = s
        self._event('reserve', s)
        return order

    def _close_session(self, task_id: str, state: int, error_code: int, now: float) -> None:
        """충전 작업의 최종 보고. 충전기 반경 안이면 출차 중으로 두고, 필수 충전에 자리를 비켜 준 것이면 대기 위치로."""
        s = self.sessions.pop(task_id)
        # 취소 확인을 못 받아 넣은 격리만 푼다. 이 실패로 방금 갇힌 로봇(같은 자리 연속 실패의 세 번째가 충전 작업)까지
        # 풀면, 격리했다는 기록(_stuck_at)은 남는데 작업은 계속 받는다 (#394 리뷰)
        if s.robot_id not in self._stuck_at:
            self.quarantine.discard(s.robot_id)
        canceled = state == STATE_FAILED and error_code == ERROR_CANCELED
        self._hold_if_near(s.robot_id, s.station)
        if canceled and s.cancel_reason in (CANCEL_REQUIRED_SLOT, CANCEL_BUSY_TARGET):
            # 그 충전기는 곧 빈다 (busy_target은 로봇이 업무를 받아 떠난다)
            if s.robot_id in self.exiting:
                self._yielding.add(s.robot_id)
        if canceled and s.cancel_reason == CANCEL_REQUIRED_SLOT:
            if self.config.wait_stations:
                self._return_after.add(s.robot_id)
        self._event('closed', s, detail='canceled' if canceled else
                    ('completed' if state == STATE_COMPLETED else 'failed'))

    def _session_robot_state(self, robot: RobotEntry, current_task_id: str, now: float) -> None:
        """RobotState로 충전 시작을 보고, 최종 보고가 유실된 취소를 정리한다."""
        s = self.sessions.get(robot.task_id) if robot.task_id else None
        if s is None:
            return
        if robot.info.mode == MODE_CHARGING and s.charging_started_at is None:
            s.charging_started_at = now
        if (s.cancel_assignment_id and not current_task_id and robot.info.mode == MODE_IDLE
                and s.first_cancel_at is not None and now - s.first_cancel_at >= self.config.resend_interval_s):
            # 취소 최종 보고(TaskStatus)는 못 받았지만 로봇은 그 작업 없이 놀고 있다 → 취소된 것으로 정리한다
            self._event('cancel_inferred', s, detail='TaskStatus 없이 로봇이 IDLE·작업 없음 보고')
            self.on_status(s.task_id, robot.info.robot_id, STATE_FAILED, ERROR_CANCELED, now=now)

    def _adopt_charge(self, robot: RobotEntry, task_id: str, now: float) -> None:
        """서버가 모르는 충전 작업을 보고한 로봇의 충전 장부를 다시 만든다 (11/30 정책 점검 1번).

        로봇이 reclaim_timeout_s 넘게 끊기면 그 충전 작업은 큐로 돌아갔다가 맡을 로봇이 안 보여 _plan_required가 지운다.
        서버를 다시 켜도 장부는 비어 있다. 그런데 로봇(amr_bt)은 받은 충전 작업을 끝까지 해서, 돌아온 로봇은 옛 충전 작업을
        계속 보고한다. 장부가 없으면 (가) 그 충전기를 다른 로봇에게 줘 한 충전기에 두 대가 가고, (나)(다) 그 로봇을 회수할
        수 없는데 "곧 빌 로봇"(soon_free)으로 세서 대기 작업이 60 s 넘게 기다렸다. 일반 업무의 "먼저 맡은 쪽이 주인"과
        같은 생각으로, 충전한 것을 버리지 않고 장부를 다시 만들어 다시 회수할 수 있게 한다.

        충전기: 끊길 때 지운 장부에 있으면 그 충전기, 없으면(서버 재시작) 로봇 위치에서 가장 가까운 충전기.
        그 충전기를 그사이 다른 로봇에게 줬으면, 충전기에 실제로 있는 쪽(반경 안 또는 도킹·충전 단계)이 남고 다른 쪽을
        취소로 비킨다 (CANCEL_CONFLICT). 둘 다 아직 가는 중이면 먼저 맡았던 돌아온 로봇이 남는다. 비킨 로봇은 취소가
        끝나면 다음 계획에서 다른 빈 충전기를 받는다 (필수면 _plan_required, 기회면 plan_opportunity).
        """
        rid = robot.info.robot_id
        lost = self._lost_sessions.pop(task_id, None)
        by_name = {s.name: s for s in self.config.chargers}
        if lost is not None and lost[0] == rid and lost[1] in by_name:
            station, reason = by_name[lost[1]], lost[2]
        else:
            station = min(self.config.chargers, key=lambda s: (math.dist(robot.info.xy, s.xy), s.name))
            reason = REASON_OPPORTUNITY if task_id.startswith(CHARGE_OPP_PREFIX) else REASON_REQUIRED
        info = TaskInfo(task_id=task_id, task_type=TYPE_CHARGE, dropoff_xy=station.xy, priority=CHARGE_PRIORITY,
                        created=now)
        self.tasks[task_id] = TaskEntry(info=info, for_robot=rid, station=station.name, received_at=now,
                                        state=STATE_IN_PROGRESS, assignee=rid, assigned_at=now)
        robot.task_id = task_id
        # 서버 재시작 뒤 새 충전 작업 번호가 돌아온 로봇의 옛 번호와 겹치면 add_task가 조용히 무시한다: 번호를 그 뒤로 민다
        tail = task_id.rsplit('_', 1)[-1]
        if tail.isdigit():
            self._next_charge = max(self._next_charge, int(tail) + 1)
        self._return_after.discard(rid)
        self.exiting.pop(rid, None)
        self._exiting_since.pop(rid, None)
        self._yielding.discard(rid)
        s = ChargeSession(rid, task_id, station.name, reason, now,
                          charging_started_at=now if robot.info.mode == MODE_CHARGING else None)
        self.sessions[task_id] = s
        self._event('adopted', s, detail='끊김·재시작 뒤 로봇이 보고한 충전 작업' + (
            '' if lost is not None else ' (충전기는 가장 가까운 곳으로 추정)'))
        radius = self.config.charge.occupied_radius_m
        alive = self._alive(now)
        rivals = [o for o in self.sessions.values()
                  if o.station == station.name and o.robot_id != rid and not o.cancel_assignment_id]
        mine_there = math.dist(robot.info.xy, station.xy) <= radius
        other_there = (any(self.charge_phase(o) in (PHASE_DOCKING, PHASE_CHARGING) for o in rivals)
                       or any(other != rid and math.dist(r.info.xy, station.xy) <= radius for other, r in alive.items()))
        if other_there and not mine_there:
            self._recall(s, CANCEL_CONFLICT, now)
            return
        for o in rivals:
            self._recall(o, CANCEL_CONFLICT, now)

    def _hold_if_near(self, robot_id: str, station_name: str) -> None:
        robot = self.robots.get(robot_id)
        station = next((s for s in self.config.chargers if s.name == station_name), None)
        if robot is not None and station is not None and \
                math.dist(robot.info.xy, station.xy) <= self.config.charge.occupied_radius_m:
            self.exiting[robot_id] = station_name
            self._exiting_since.setdefault(robot_id, robot.last_seen)

    def _leaving(self, robot_id: str, alive: dict[str, RobotEntry], now: float) -> bool:
        """출차 중(exiting)인 로봇이 곧 충전기를 비울지: 상태가 오고(끊긴 로봇은 언제 떠날지 모른다), 떠날 까닭이 있다
        (필수 충전에 비켜 줌 · 대기 위치로 갈 차례 · 일이나 복귀를 받음).

        exit_timeout_s 안에서만 센다: 그 뒤에도 반경 안이면 못 떠나는 것으로 보고 다른 충전기를 비운다 (설계안 v1 C3).
        0이면 예전처럼 비켜 준 로봇(_yielding)만 한도 없이 센다.
        """
        robot = alive.get(robot_id)
        if robot is None:
            return False
        limit = self.config.charge.exit_timeout_s
        if limit <= 0:
            return robot_id in self._yielding
        if now - self._exiting_since.get(robot_id, now) > limit:
            return False
        return robot_id in self._yielding or robot_id in self._return_after or bool(robot.task_id)

    def _update_exiting(self, alive: dict[str, RobotEntry]) -> None:
        """출차 확인: 로봇이 보고한 위치가 충전기 반경을 벗어나야 그 충전기를 놓는다 (sleep·ACK로 대신하지 않는다).
        상태가 끊긴 로봇은 마지막 위치 그대로 잡고 있다고 본다."""
        by_name = {s.name: s for s in self.config.chargers}
        for rid, name in list(self.exiting.items()):
            robot = alive.get(rid)
            if robot is None:
                continue
            station = by_name.get(name)
            if station is None or math.dist(robot.info.xy, station.xy) > self.config.charge.occupied_radius_m:
                del self.exiting[rid]
                self._exiting_since.pop(rid, None)
                self._yielding.discard(rid)
                self._event('exited', robot_id=rid, station=name, battery=robot.info.battery_percent)

    def _taken_chargers(self, alive: dict[str, RobotEntry], robot_id: str) -> set[str]:
        """robot_id가 쓸 수 없는 충전기: 끝나지 않은 충전 작업(예약·취소 대기 포함), 출차 중, 다른 로봇이 서 있는 곳."""
        radius = self.config.charge.occupied_radius_m
        taken = {name for rid, name in self._charging().items() if rid != robot_id}
        taken |= {name for rid, name in self.exiting.items() if rid != robot_id}
        taken |= {s.name for s in self.config.chargers for rid, r in alive.items()
                  if rid != robot_id and math.dist(r.info.xy, s.xy) <= radius}
        return taken

    def _feasible_fn(self, now: float):
        """(로봇, 작업)을 맡길 수 있는지: 할당 하한 + 에너지 예측(energy.enabled면) + 경로(route_time). assign()과 같은 기준."""
        energy = None
        if self.config.energy_check:
            energy = make_energy_feasible(self.config.chargers, self.config.energy, self.charge_queue(now),
                                          self.config.charge.low_percent)

        def feasible(robot: RobotInfo, task: TaskInfo) -> bool:
            return (robot.battery_percent >= self.config.min_battery_percent and (energy is None or energy(robot, task))
                    and self._route_ok(robot, task))

        return feasible

    def _alive(self, now: float) -> dict[str, RobotEntry]:
        """중앙 관제 소속이고 robot_timeout_s 안에 상태를 보낸 로봇."""
        return {rid: r for rid, r in self.robots.items()
                if not r.decentral and now - r.last_seen <= self.config.robot_timeout_s}

    def _healthy(self, robot: RobotEntry) -> bool:
        return robot.info.mode not in (MODE_ERROR, MODE_ESTOP) and robot.info.robot_id not in self.quarantine

    def _ready(self, robot: RobotEntry, now: float) -> bool:
        """지금 새 명령을 줄 수 있다: 맡은 작업 없음 + 로봇도 IDLE 보고 (취소·완료 뒤 상태 확인) + 정상."""
        return self._free(robot, now) and robot.info.mode == MODE_IDLE and self._healthy(robot)

    def _battery(self, robot_id: str) -> float:
        robot = self.robots.get(robot_id)
        return robot.info.battery_percent if robot is not None else 0.0

    def _keep_charging(self, robot_id: str) -> bool:
        """회수 순서에서 뒤로 보낼 기회 충전 로봇: 배터리가 low_percent + recall_low_margin_percent 밑 (recall_key)."""
        cfg = self.config.charge
        return cfg.recall_low_margin_percent > 0 and self._battery(robot_id) < cfg.low_percent + cfg.recall_low_margin_percent

    def _event(self, kind: str, s: Optional[ChargeSession] = None, **kwargs) -> None:
        if s is not None:
            kwargs.setdefault('robot_id', s.robot_id)
            kwargs.setdefault('task_id', s.task_id)
            kwargs.setdefault('station', s.station)
            kwargs.setdefault('reason', s.reason)
            kwargs.setdefault('battery', self._battery(s.robot_id))
        self.charge_events.append(ChargeEvent(kind, **kwargs))

    def charging_robots(self) -> dict[str, str]:
        """충전 작업을 맡았거나 맡을 로봇 → 충전기 (이동 중·충전 중 포함, 작업이 끝나면 빠진다)."""
        return self._charging()

    def due_resends(self, now: float) -> tuple[list[Outgoing], list[str]]:
        """Ack가 아직 없는 명령 중 재전송할 것과, 한도를 넘어 포기한 task_id를 돌려준다.

        포기한 작업은 큐로 돌아가 다음 assign()에서 다시 할당된다.
        """
        resend, given_up = [], []
        for assignment_id in sorted(self._pending):
            pending = self._pending[assignment_id]
            if now - pending.last_sent < self.config.resend_interval_s:
                continue
            if pending.sends - 1 >= self.config.max_resends:
                del self._pending[assignment_id]
                self._release(pending.task_id, pending.robot_id)
                given_up.append(pending.task_id)
                continue
            pending.sends += 1
            pending.last_sent = now
            resend.append(Outgoing(assignment_id, pending.robot_id, pending.task_id, first=False))
        return resend, given_up

    def set_robot_mode(self, robot_id: str, decentral: bool) -> list[str]:
        """하이브리드 로봇의 모드 (RobotFleetMode, architecture.md 5-2절). 분산 모드 로봇에게는 맡기지 않고,
        아직 확인되지 않은 명령은 거둬 큐로 되돌린다(task_id 목록). 이미 시작한 작업은 그 로봇이 끝까지 한다."""
        robot = self.robots.get(robot_id)
        if robot is None or robot.decentral == decentral:
            return []
        robot.decentral = decentral
        if not decentral:
            return []
        released = []
        for assignment_id, pending in list(self._pending.items()):
            if pending.robot_id == robot_id:
                del self._pending[assignment_id]
                self._release(pending.task_id, robot_id)
                released.append(pending.task_id)
        return released

    def robot_priority(self, robot_id: str) -> int:
        """로봇이 맡은 작업의 우선순위. 맡은 작업이 없으면 0 (구역 허가 순서에 쓴다)."""
        robot = self.robots.get(robot_id)
        task = self.tasks.get(robot.task_id) if robot is not None and robot.task_id else None
        return task.info.priority if task is not None else 0

    def reclaim_lost(self, now: float) -> list[tuple[str, str]]:
        """맡은 로봇의 RobotState가 reclaim_timeout_s 동안 없으면 작업을 큐로 되돌린다. (task_id, 죽은 robot_id) 목록.

        되돌린 작업은 다음 assign()에서 살아 있는 로봇에게 새 assignment_id로 간다. 죽은 로봇의 주장도 같은 시간 뒤
        빠진다(claims). 로봇이 살아 돌아와 옛 작업을 계속 보고하면 먼저 수락한 쪽이 주인이라 그 로봇이 다시 맡고,
        새로 맡은 로봇은 그 보고를 보고 스스로 물러난다(ERROR_TASK_TAKEN, architecture.md 5-2절).
        """
        if self.config.reclaim_timeout_s <= 0:
            return []
        reclaimed = []
        for robot_id, robot in self.robots.items():
            if not robot.task_id or now - robot.last_seen < self.config.reclaim_timeout_s:
                continue
            task_id = robot.task_id
            task = self.tasks.get(task_id)
            for assignment_id, pending in list(self._pending.items()):
                if pending.robot_id == robot_id:
                    del self._pending[assignment_id]
            carried = task is not None and task.loaded and not task.for_robot
            departed = task is not None and task.departed
            self._release(task_id, robot_id)
            if task is not None:
                task.reclaims += 1
            if carried and self._binds_cargo():
                # 짐을 실은 로봇의 소식이 끊겼다: 음식은 그 로봇 위에 있다. 큐로 보내면 잠깐 끊겼다 돌아온 그 로봇과 새로 실은
                # 로봇이 같은 음식을 나른다(12/5 새 눈 검토). 그 로봇에 묶어 두고, 포기는 _assign_loaded_retries 한 곳에서
                self._bind_cargo(task, robot_id, departed)
            elif carried:
                # 예외 관리를 끈 현장: 예전처럼 큐로 (다른 로봇이 새로 싣는다). 기록만 남긴다
                self._lost_cargo.append((task_id, robot_id, 'lost'))
            reclaimed.append((task_id, robot_id))
        return reclaimed

    def reclaim_orphans(self, now: float) -> list[tuple[str, str]]:
        """살아 있는 로봇이 orphan_timeout_s 동안 작업 없음을 보고한 작업을 큐로 되돌린다. (task_id, robot_id) 목록.

        로봇 프로그램(amr_bt)이 다시 떠 맡은 작업을 잊은 경우다. 되돌리는 방법은 reclaim_lost와 같다 (재시도로 세지 않고
        reclaims를 센다). 서버가 낸 충전·복귀는 같은 로봇에게 다시 나간다 (for_robot). 그사이 완료 보고가 늦게 오면
        on_status가 주인 규칙으로 정리한다.
        """
        limit = self.config.orphan_timeout_s
        if limit <= 0:
            return []
        out = []
        for robot_id, since in list(self._orphan_since.items()):
            robot = self.robots.get(robot_id)
            if robot is None or not robot.task_id:
                self._orphan_since.pop(robot_id, None)
                continue
            if now - since < limit or robot.decentral or now - robot.last_seen > self.config.robot_timeout_s:
                continue
            task_id = robot.task_id
            task = self.tasks.get(task_id)
            carried = task is not None and task.loaded and not task.for_robot and self._binds_cargo()
            departed = task is not None and task.departed
            self._release(task_id, robot_id)
            if task is not None:
                task.reclaims += 1
                if carried and task.state == STATE_PENDING:
                    # 로봇 프로그램만 다시 떴다: 음식은 아직 그 로봇 위에 있다. 다른 로봇에게 주면 음식이 두 번 나간다(12/5).
                    # 그 로봇에 묶어 다시 내고(_assign_loaded_retries), 싣고 떠난 뒤였으면 '이미 실음'을 실어 픽업을 건너뛰게 한다.
                    # 싣기 중이었으면 그 매장에서 싣기부터 다시 한다. 되풀이해 죽으면 포기도 그 한 곳에서 (orphan_loaded_max)
                    self._bind_cargo(task, robot_id, departed)
                    task.orphan_loaded += 1
            self._orphan_since.pop(robot_id, None)
            out.append((task_id, robot_id))
        return out

    def _binds_cargo(self) -> bool:
        """짐 실은 작업을 그 로봇에 묶어 두는 현장인가 (예외 관리 + 같은 로봇 재시도, 식당). 끈 현장은 예전처럼 큐로."""
        return self.config.exception_manager and self.config.retry_loaded_on_same_robot

    def _bind_cargo(self, task: TaskEntry, robot_id: str, departed: bool) -> None:
        """짐 실은 작업을 큐에 두되 그 로봇에게만 묶는다 (끊김·재시작 공통, 실패는 _fail_to_manager가 같은 칸을 쓴다)."""
        task.loaded = True
        task.departed = departed
        task.retry_robot = robot_id
        self._reset_bound_clocks(task)

    def _give_up_cargo(self, task: TaskEntry, reason: str, now: float) -> None:
        """묶어 둔 짐을 잃은 것으로 본다 (포기는 _assign_loaded_retries 이 한 곳에서만). 한 번에 함께:
        직원 호출 1번(노드가 take_lost_cargo로 꺼냄) · 그 로봇을 이 작업에서 빼기 · 배송은 큐로(주방이 새로 조리) ·
        회수(빈 그릇)는 닫기 - 그릇은 그 로봇 위에 있어 다른 로봇을 빈 테이블로 보낼 이유가 없다 (직원이 치운다)."""
        robot_id = task.retry_robot
        self._lost_cargo.append((task.info.task_id, robot_id, reason))
        self._reset_bound_clocks(task)
        task.retry_robot = ''
        task.loaded = False
        task.departed = False
        task.held = False
        if not self._binds_cargo():
            return                                   # 예외 관리를 끈 현장: 예전처럼 큐로만 (새 눈 검토 1번)
        task.lost_robots.add(robot_id)
        if self.config.lost_cargo_clear_s > 0:
            self._cargo_to_clear[robot_id] = now + self.config.lost_cargo_clear_s
        if task.info.task_type == TYPE_COLLECT:
            task.state = STATE_FAILED
        if reason == 'blocked':
            task.blocked_give_ups += 1
            if task.blocked_give_ups >= 2:
                # 두 로봇이 같은 주문에서 600 s씩 묶였다: 목적지(테이블 앞)가 막혔다. 다시 조리해 또 보내면 11분마다 음식 하나·
                # 직원 호출 하나가 되풀이되고, 다섯 대가 다 lost_robots에 들면 아무도 못 받는 PENDING으로 조용히 남는다
                # (12/5 새 눈 검토 3번). 주문을 닫고 직원이 손님에게 직접 (호출은 이번 포기로 이미 난다)
                task.state = STATE_FAILED

    @staticmethod
    def _reset_bound_clocks(task: TaskEntry) -> None:
        """짐 묶임 포기 시계(고장 모드 합·묶여 기다림 합)를 처음으로. 새 로봇·새 묶임마다 (12/5 새 눈 검토 1번: 안 지우면
        앞 로봇이 쌓은 시간을 다음 로봇이 물려받아 첫 실패에 바로 포기했다)."""
        task.error_s, task.error_seen = 0.0, None
        task.bound_s, task.bound_seen, task.bound_xy = 0.0, None, None

    def _clearing(self, now: float) -> set[str]:
        """일반 작업을 주지 않는 로봇: 짐을 포기해 직원이 치우기를 기다리는 로봇(lost_cargo_clear_s), 포기한 작업을 아직 하고
        있다고 보고하는 로봇 (주면 BT가 바쁘다며 거절하고 큐로 돌아와 RobotState마다 되풀이한다, 새 눈 검토 2번)."""
        for rid, until in list(self._cargo_to_clear.items()):
            if until <= now:
                del self._cargo_to_clear[rid]
        busy = {r.info.robot_id for r in self.robots.values()
                if r.reported_task and not r.task_id and r.reported_task in self.tasks
                and r.info.robot_id in self.tasks[r.reported_task].lost_robots}
        return set(self._cargo_to_clear) | busy

    def clear_cargo_of_robot(self, robot_id: str) -> bool:
        """직원이 그 로봇의 옛 짐을 치웠다 (staff_ack에 로봇 이름): 바로 일반 작업을 받을 수 있다."""
        return self._cargo_to_clear.pop(robot_id, None) is not None

    def take_lost_cargo(self, now: float = float('inf')) -> list[tuple[str, str, str]]:
        """잃은 짐 (task_id, robot_id, 이유 'lost'|'fault'|'restarts'|'blocked')을 꺼낸다. 노드가 직원을 부른다 (음식 회수, 새로 조리).
        now는 예전 호출 모양을 위해 남긴다 (끊김을 미루는 것은 이제 묶어 두기가 한다)."""
        out, self._lost_cargo = self._lost_cargo, []
        return out

    def backoff_due(self, now: float) -> bool:
        """지난 확인 뒤 간격(not_before)이 끝난 대기 주문이 있나. 노드가 tick마다 보고 있으면 assign()을 부른다
        (간격이 끝나는 것은 이벤트가 아니라서, 다른 이벤트가 없으면 주문이 큐에 그대로 서 있게 된다)."""
        last, self._backoff_checked = self._backoff_checked, now
        return any(last < t.not_before <= now for t in self.tasks.values()
                   if t.state == STATE_PENDING and not t.assignee)

    def clear_backoff(self, task_id: str) -> bool:
        """직원이 막은 것을 치웠다 (staff_ack에 task_id): 간격을 지우고 바로 맡길 수 있게 한다."""
        task = self.tasks.get(task_id)
        if task is None or task.not_before <= 0:
            return False
        task.not_before = 0.0
        return True

    def clear_backoff_of_robot(self, robot_id: str) -> list[str]:
        """직원이 로봇 이름으로 확인했다: 그 로봇이 마지막으로 실패한 주문의 간격을 지운다 (되풀이 실패 호출은 로봇에 묶여 나간다)."""
        out = []
        for t in self.tasks.values():
            if t.not_before > 0 and t.last_failed_robot == robot_id and t.state == STATE_PENDING:
                t.not_before = 0.0
                out.append(t.info.task_id)
        return out

    def assignment_loaded(self, task_id: str, robot_id: str) -> bool:
        """이 할당에 '이미 실음'(TaskAssignment.loaded)을 실을지: 서버 장부상 그 로봇이 이 배송의 짐을 실었다."""
        task = self.tasks.get(task_id)
        return (task is not None and not task.for_robot and task.loaded and task.departed
                and task.retry_robot == robot_id and task.info.pickup_xy is not None)

    def table_tasks(self, now: float, finished_keep_s: float = 0.0) -> list[TaskEntry]:
        """작업표(FleetTaskTable)에 실을 작업. finished_keep_s > 0이면 끝난 작업은 끝난 것을 처음 본 뒤 그 시간만 싣는다.

        끝난 작업을 계속 실으면 작업표가 실행 길이만큼 커진다 (12/4 restaurant_soak 4시간: 작업 621건, 건당 124 KB를
        1 s마다 로봇 5대에게). 바로 빼지 않는 까닭: 끊겼던 로봇은 작업표에 없는 방송 작업을 분산 모드에서 경매한다
        (amr_fleet_decentralized _on_task_table). 끊긴 동안 끝난 작업이 표에서 사라지면 그 작업을 다시 하게 되므로,
        끊김보다 넉넉히 길게 둔다. 0이면 예전처럼 모두 싣는다 (기본, 연구 1 조건 그대로). now는 늘어나기만 하면 된다.
        """
        if finished_keep_s <= 0:
            return list(self.tasks.values())
        out = []
        for task_id, t in self.tasks.items():
            if t.state not in FINISHED:
                self._finished_seen.pop(task_id, None)      # 되돌려 다시 맡긴 작업
                out.append(t)
            elif now - self._finished_seen.setdefault(task_id, now) < finished_keep_s:
                out.append(t)
        return out

    def pending_ids(self) -> set[int]:
        """Ack를 기다리는 assignment_id."""
        return set(self._pending)

    # ---- 내부 ----

    @property
    def _idle_return(self) -> bool:
        """배달 뒤 복귀가 켜져 있는지 (idle_return_s + 대기 위치 있음)."""
        return self.config.idle_return_s > 0 and bool(self.config.wait_stations)

    def _mark_idle_returns(self, alive: dict[str, RobotEntry], now: float) -> None:
        """일반 업무를 끝내고 idle_return_s 동안 새 작업을 못 받은 로봇을 복귀 대상(_return_after)에 넣는다.

        쉰 시간은 수시 충전과 같은 _idle_since다. 그 사이 일을 받았거나 서버가 충전·복귀를 낸 로봇(수시 충전이 먼저
        고른 로봇 포함), 이미 대기 위치에 선 로봇, 격리된 로봇은 넣지 않는다. 빈 대기 위치가 없으면 _plan_returns가
        다음에 다시 본다.
        """
        if not self._idle_return:
            return
        radius = self.config.charge.occupied_radius_m
        directed = {t.for_robot for t in self.tasks.values() if t.for_robot and t.state not in FINISHED}
        for rid in sorted(self._after_work):
            robot = alive.get(rid)
            if robot is None:
                continue
            if robot.task_id or rid in directed:
                self._after_work.discard(rid)
                continue
            if now - self._idle_since.get(rid, now) < self.config.idle_return_s:
                continue
            self._after_work.discard(rid)
            if rid in self.quarantine or any(math.dist(robot.info.xy, s.xy) <= radius
                                             for s in self.config.wait_stations):
                continue
            self._return_after.add(rid)

    def _standing(self, now: float) -> dict[str, tuple[float, float]]:
        """작업 없이 서 있는 살아 있는 로봇 → 위치 (standing_radius_m이 0이면 빈 dict).

        분산 모드 로봇도 넣는다 (몸은 그 자리에 있다). 비키라고 한 로봇(대기 위치 복귀·충전이 곧 나갈 로봇)은 뺀다.
        갇혀서 격리된 로봇은 비킬 수 없으므로 늘 넣는다.
        """
        if self.config.standing_radius_m <= 0:
            return {}
        leaving = self._return_after | {t.for_robot for t in self.tasks.values()
                                        if t.for_robot and not t.assignee and t.state == STATE_PENDING}
        # 짐 실은 재시도를 기다리는 로봇은 비키지 않는다(복귀를 안 낸다, _reserved): 실패 보고가 _return_after에 넣어도
        # "곧 비킬 로봇"으로 빼면 그 자리(테이블 앞)로 다른 작업이 와 앞 로봇을 민다 (상태표 §7-3, 12/4)
        leaving -= self._loaded_retry_robots()
        return {rid: r.info.xy for rid, r in self.robots.items()
                if not r.task_id and now - r.last_seen <= self.config.robot_timeout_s
                and (rid in self._stuck_at or rid not in leaving)}

    def _evict_standing(self, queued: list[TaskInfo], now: float, pickup: bool) -> None:
        """queued 작업의 하역 자리(pickup이면 픽업 자리)에 서 있는 로봇을 바로 대기 위치로 보낸다 (_return_after).

        배달 뒤 복귀(idle_return_s)가 켜져 있을 때만. 격리된 로봇과 분산 모드 로봇(명령이 안 닿는다)은 보내지 않는다.
        """
        if not queued or not self._idle_return:
            return
        radius = self.config.standing_radius_m
        for rid, xy in self._standing(now).items():
            if rid in self.quarantine or self.robots[rid].decentral:
                continue
            spots = [info.pickup_xy if pickup else info.dropoff_xy for info in queued]
            if any(spot is not None and math.dist(xy, spot) <= radius for spot in spots):
                self._return_after.add(rid)

    def recall_returns(self, now: float) -> list[Outgoing]:
        """대기 위치로 돌아가는 중인 로봇의 복귀 취소 명령: 큐의 작업이 놀고 있는 로봇보다 많을 때만.

        그 로봇이 맡을 수 있는 작업(배터리 하한, 서 있는 로봇의 자리)이 있을 때 가까운 로봇부터 모자란 수만큼 부른다.
        취소 완료(FAILED + ASSIGN_CANCELED)가 오면 로봇이 비고 다음 assign()이 맡긴다. 못 받으면 idle_return_s 뒤 다시
        돌아간다. 같은 작업에는 같은 명령 번호로 resend_interval_s마다 다시 보낸다. 충전 작업은 건드리지 않는다
        (충전 중인 로봇을 부르는 것은 수시 충전 plan_opportunity가 맡는다).
        """
        out = []
        for task_id, sent in list(self._recalling.items()):
            entry = self.tasks.get(task_id)
            if entry is None or entry.state in FINISHED or not entry.assignee:
                del self._recalling[task_id]
            elif now - sent[1] >= self.config.resend_interval_s:
                self._recalling[task_id] = (sent[0], now)
                out.append(Outgoing(sent[0], entry.assignee, task_id, first=False))
        if self.config.idle_return_s <= 0:
            return out
        queued = self._station_free([t.info for t in self.tasks.values()
                                     if t.state == STATE_PENDING and not t.assignee and not t.for_robot
                                     and not t.retry_robot and t.not_before <= now])
        reserved = self._reserved() | self.quarantine | set(self._proving) | self._clearing(now)
        free = sum(1 for r in self.robots.values()
                   if self._free(r, now) and r.info.robot_id not in reserved
                   and r.info.battery_percent >= self.config.min_battery_percent)
        short = len(queued) - free - len(self._recalling)
        if short <= 0:
            return out
        allowed = self._not_standing_on(None, now)
        returning = []
        for task_id, entry in self.tasks.items():
            if (not entry.for_robot or entry.info.task_type != TYPE_RETURN or not entry.assignee
                    or entry.state in FINISHED or task_id in self._recalling or entry.assignee in self._proving):
                continue
            robot = self.robots.get(entry.assignee)
            if (robot is None or robot.decentral or now - robot.last_seen > self.config.robot_timeout_s
                    or robot.info.battery_percent < self.config.min_battery_percent):
                continue
            able = [info for info in queued if (allowed is None or allowed(robot.info, info))
                    and self._route_ok(robot.info, info)]
            if able:
                near = min(math.dist(robot.info.xy, info.pickup_xy or info.dropoff_xy) for info in able)
                returning.append((near, task_id, entry.assignee))
        for _, task_id, robot_id in sorted(returning)[:short]:
            assignment_id = self._next_assignment_id
            self._next_assignment_id += 1
            self._recalling[task_id] = (assignment_id, now)
            out.append(Outgoing(assignment_id, robot_id, task_id, first=True))
        return out

    def stuck_robots(self) -> dict[str, tuple[float, float]]:
        """갇힌 것으로 보고 격리한 로봇(복귀가 끝내 실패, 같은 자리에서 연달아 실패) → 그때 위치.
        stuck_release_m 넘게 움직이면 빠진다."""
        return dict(self._stuck_at)

    def _not_standing_on(self, base: Optional[Callable[[RobotInfo, TaskInfo], bool]],
                         now: float) -> Optional[Callable[[RobotInfo, TaskInfo], bool]]:
        """base에 '다른 로봇이 서 있는 정차 자리를 쓰는 작업은 안 된다'를 더한 판정 (standing_radius_m).

        서 있는 로봇 = 맡은 작업이 없는 살아 있는 로봇 (분산 모드 포함: 몸은 그 자리에 있다). 작업 중인 로봇의 자리는
        스테이션 예약(_station_free)이 본다. 서 있는 로봇이 없거나 꺼져 있으면 base를 그대로 돌려준다.
        """
        radius = self.config.standing_radius_m
        standing = self._standing(now)
        if not standing:
            return base

        def feasible(robot: RobotInfo, task: TaskInfo) -> bool:
            if base is not None and not base(robot, task):
                return False
            return not any(rid != robot.robot_id and math.dist(xy, station) <= radius
                           for rid, xy in standing.items() for station in _stations(task))

        return feasible

    def _not_lost_robot(self, base: Optional[Callable[[RobotInfo, TaskInfo], bool]],
                        queued: list[TaskInfo]) -> Optional[Callable[[RobotInfo, TaskInfo], bool]]:
        """base에 '짐을 잃은 것으로 포기한 로봇에게는 그 작업을 다시 맡기지 않는다'를 더한다 (TaskEntry.lost_robots)."""
        lost = {i.task_id: self.tasks[i.task_id].lost_robots for i in queued
                if i.task_id in self.tasks and self.tasks[i.task_id].lost_robots}
        if not lost:
            return base

        def feasible(robot: RobotInfo, task: TaskInfo) -> bool:
            if robot.robot_id in lost.get(task.task_id, ()):
                return False
            return base is None or base(robot, task)

        return feasible

    def _free(self, robot: RobotEntry, now: float) -> bool:
        """맡은 작업이 없고 서버 명령이 닿는 살아 있는 로봇."""
        return not robot.task_id and not robot.decentral and now - robot.last_seen <= self.config.robot_timeout_s

    def _reserved(self) -> set[str]:
        """다른 작업을 주지 않는 로봇: 서버가 낸 충전이 기다리는 로봇(_charge_reserved), 짐을 실은 채 재시도를 기다리는 로봇.

        재시도를 기다리는 로봇(retry_robot)에게 충전·복귀를 먼저 내면 그 작업을 받는 순간 로봇이 실은 짐을 잊어
        (amr_bt held_cargo) 픽업부터 다시 한다 (#396 리뷰).
        """
        return self._charge_reserved() | {t.retry_robot for t in self.tasks.values()
                                          if t.retry_robot and not t.assignee and t.state == STATE_PENDING}

    def _loaded_retry_robots(self) -> set[str]:
        """짐을 실은 채 실패해 같은 작업의 재시도를 기다리는 로봇."""
        return {t.retry_robot for t in self.tasks.values()
                if t.retry_robot and not t.assignee and t.state == STATE_PENDING}

    def _charge_reserved(self) -> set[str]:
        """아직 보내지 않은 충전 작업이 기다리는 로봇, 인터럽트로 충전하러 갈 로봇.

        수시 충전의 기회 충전 예약은 넣지 않는다: 그 로봇이 일반 업무를 맡으면 예약을 지운다 (plan_opportunity).
        """
        return {t.for_robot for t in self.tasks.values()
                if t.for_robot and not t.assignee and t.state == STATE_PENDING and t.info.task_type == TYPE_CHARGE
                and not self._is_opportunity(t.info.task_id)} | self._charge_now

    def _charge_interrupted(self, alive: dict[str, RobotEntry], now: float) -> list[ChargeTask]:
        """인터럽트로 작업을 놓은 로봇에게 가장 가까운 빈 충전기 작업을 낸다. 빈 충전기가 없으면 다음에 다시 본다.

        수시 충전(opportunity)에서는 부르지 않는다: _plan_required가 같은 로봇을 필수 충전으로 연다.
        """
        created = []
        for rid in sorted(self._charge_now):
            robot = alive.get(rid)
            if robot is None:
                if rid not in self.robots:
                    self._charge_now.discard(rid)
                continue
            charging = self._charging()
            if rid in charging:
                self._charge_now.discard(rid)
                continue
            if robot.task_id:
                continue
            # 충전 중·예약된 충전기와 다른 로봇이 서 있는 충전기(충전을 마치고 일을 기다리는 로봇 등)는 뺀다
            # (_taken_chargers, 수시 충전과 같은 규칙). 자동 충전을 끄면 충전을 마친 로봇이 대기 위치로 가지 않고
            # 충전기 위에 남아, 다음 인터럽트 로봇이 같은 충전기로 갔다 (#336 리뷰)
            station = nearest_free(robot.info.xy, self.config.chargers, self._taken_chargers(alive, rid))
            if station is None:
                continue
            self._charge_now.discard(rid)
            self._return_after.discard(rid)
            created.append(self._add_directed(rid, TYPE_CHARGE, station, now))
        return created

    def _is_opportunity(self, task_id: str) -> bool:
        session = self.sessions.get(task_id)
        return session is not None and session.reason == REASON_OPPORTUNITY

    def _charging(self) -> dict[str, str]:
        """끝나지 않은 충전 작업의 로봇 → 충전기 이름. 작업 생성기가 낸 충전 작업도 센다 (충전기는 목적지에서 가장 가까운 곳)."""
        out = {}
        for t in self.tasks.values():
            robot_id = t.assignee or t.for_robot
            if t.info.task_type != TYPE_CHARGE or t.state in FINISHED or not robot_id:
                continue
            station = t.station
            if not station:
                near = nearest_free(t.info.dropoff_xy, self.config.chargers, set())
                station = near.name if near is not None else t.info.task_id
            out[robot_id] = station
        return out

    def _add_directed(self, robot_id: str, task_type: int, station: Station, now: float,
                      kind: Optional[str] = None) -> ChargeTask:
        kind = kind or ('charge' if task_type == TYPE_CHARGE else 'return')
        task_id = f'{kind}_{robot_id}_{self._next_charge:04d}'
        self._next_charge += 1
        info = TaskInfo(task_id=task_id, task_type=task_type, dropoff_xy=station.xy, priority=CHARGE_PRIORITY,
                        created=now)
        self.add_task(info, for_robot=robot_id, station=station.name)
        return ChargeTask(task_id, robot_id, task_type, station.name)

    def _assign_directed(self, task_type: int, now: float, required_only: bool = False) -> list[Outgoing]:
        """for_robot 작업 중 task_type인 것을 그 로봇이 비어 있으면 맡긴다.

        복귀는 할당 알고리즘 뒤에 본다. 그 사이 로봇이 일을 받았으면 보낸 적 없는 복귀 작업은 지운다.
        required_only: 수시 충전의 기회 충전 예약은 건너뛴다 (일반 업무 뒤에 보낸다).
        """
        commands = []
        for task_id, t in list(self.tasks.items()):
            if not t.for_robot or t.assignee or t.state != STATE_PENDING or t.info.task_type != task_type:
                continue
            if required_only and self._is_opportunity(task_id):
                continue
            robot = self.robots.get(t.for_robot)
            if robot is None:
                continue
            if robot.task_id:
                if task_type == TYPE_RETURN and t.failures == 0:
                    del self.tasks[task_id]
                continue
            if not self._free(robot, now):
                continue
            # 수시 충전: 취소·완료 뒤 로봇이 IDLE을 보고할 때까지 새 명령을 주지 않는다 (그 사이 일반 업무가 먼저)
            if self.opportunity and not self._ready(robot, now):
                continue
            assignment_id = self._next_assignment_id
            self._next_assignment_id += 1
            t.assignee = t.for_robot
            t.assignment_id = assignment_id
            t.phase = ''
            robot.task_id = task_id
            self._pending[assignment_id] = _PendingAck(t.for_robot, task_id, now)
            commands.append(Outgoing(assignment_id, t.for_robot, task_id, first=True))
        return commands

    def _assign_loaded_retries(self, now: float) -> tuple[list[Outgoing], list[AssignmentRow]]:
        """짐을 실은 뒤 실패한 작업(retry_robot)을 그 로봇이 비어 있으면 다시 맡긴다. (명령, assignments.csv 행).

        배터리 하한·에너지 검사·스테이션 예약은 보지 않는다: 짐이 이미 실려 있어 다른 로봇이 대신할 수 없다.
        짐 실은 작업의 포기는 여기 한 곳에서만 한다(_give_up_cargo): 끊김·재시작·실패 모두 그 전에는 그 로봇에 묶여 있다.
        서버가 낸 충전이 기다리는 로봇은 그 충전 뒤에 본다.
        """
        commands, rows = [], []
        reserved = self._charge_reserved()
        for t in self.tasks.values():
            if not t.retry_robot:
                continue
            if t.assignee or t.state != STATE_PENDING:
                t.bound_seen = None                  # 그 로봇이 다시 받아 달리는 동안은 기다린 시간으로 세지 않는다
                continue
            robot = self.robots.get(t.retry_robot)
            if robot is not None and robot.info.mode != MODE_ERROR:
                # 멀쩡한 로봇에 묶여 기다린 시간만 (고장 모드 시간은 error_s가 따로 센다: 둘이 겹치면 고장 길이 늘 늦어 'fault'가 안 난다)
                if t.bound_xy is not None and math.dist(robot.info.xy, t.bound_xy) > 1.0:
                    t.bound_s = 0.0      # 1 m 넘게 옮겨졌다(직원·나아감): 다른 자리의 막힘이라 처음부터 (새 눈 검토 2번)
                    t.bound_seen = None
                if t.bound_seen is not None:
                    t.bound_s += max(now - t.bound_seen, 0.0)
                else:
                    t.bound_xy = robot.info.xy
                t.bound_seen = now
            else:
                t.bound_seen = None
            # 포기는 여기 한 곳: 로봇 없음·격리 / 소식이 reclaim_timeout_s + lost_call_delay_s 넘게 끊김 / 프로그램이
            # orphan_loaded_max번 넘게 다시 뜸 / 고장 모드 시간 합이 loaded_error_give_up_s / 묶여 기다린 시간 합이
            # loaded_blocked_give_up_s (멀쩡한 로봇의 길 없음 되풀이). 그 전에는 그 로봇에 묶어 둔다
            # (예외 관리를 끈 현장은 예전처럼 reclaim_timeout_s에 바로)
            silent_limit = self.config.reclaim_timeout_s + (self.config.lost_call_delay_s if self._binds_cargo() else 0.0)
            gone = robot is None or t.retry_robot in self.quarantine or (
                self.config.reclaim_timeout_s > 0 and now - robot.last_seen >= silent_limit)
            reason = 'lost'
            if not gone and t.orphan_loaded > self.config.orphan_loaded_max:
                gone, reason = True, 'restarts'
            if not gone and self.config.loaded_error_give_up_s > 0:
                if robot.info.mode == MODE_ERROR:
                    if t.error_seen is not None:
                        t.error_s += min(now - t.error_seen, 5.0)     # 소식이 끊긴 틈은 세지 않는다
                    t.error_seen = now
                    if t.error_s >= self.config.loaded_error_give_up_s:
                        gone, reason = True, 'fault'
                else:
                    t.error_seen = None
            if (not gone and self.config.loaded_blocked_give_up_s > 0
                    and t.bound_s >= self.config.loaded_blocked_give_up_s):
                gone, reason = True, 'blocked'
            if gone:
                self._give_up_cargo(t, reason, now)
                continue
            if t.held or not self._free(robot, now) or t.retry_robot in reserved:
                continue
            if robot.info.mode in (MODE_ERROR, MODE_ESTOP):
                # 로봇이 스스로 못 받는 동안(구역 후진 한도·위치 잃음·비상정지)은 보내지 않고 기다린다: 보내면 거절 →
                # 큐로 → 다른 로봇이 픽업부터 다시 한다(음식 두 번). 그 상태가 풀리면(구역 60 s 자동 풀림, 위치 다시 잡음) 다시 낸다
                continue
            assignment_id = self._next_assignment_id
            self._next_assignment_id += 1
            call_id = self._next_call_id
            self._next_call_id += 1
            t.assignee = t.retry_robot
            t.assignment_id = assignment_id
            t.assigned_at = now
            robot.task_id = t.info.task_id
            robot.load += 1
            self._pending[assignment_id] = _PendingAck(t.retry_robot, t.info.task_id, now)
            commands.append(Outgoing(assignment_id, t.retry_robot, t.info.task_id, first=True))
            rows.append(AssignmentRow(call_id, self.config.algorithm, 'same_robot_retry', t.info.task_id,
                                      t.retry_robot, 0.0))
        return commands, rows

    def _station_free(self, queued: list[TaskInfo], aging: Optional[Aging] = None) -> list[TaskInfo]:
        """스테이션 예약(DispatcherConfig.station_clearance_m)에 걸리지 않는 작업만 남긴다 (순서는 그대로).

        맡겨진 작업의 스테이션은 끝날 때까지 잡혀 있다 (픽업 자리는 싣고 떠나면 먼저 풀린다, _held_stations). 큐 안에서
        같은 스테이션을 쓰는 작업끼리는 우선순위가 높은 하나만 이번에 남기고, 나머지는 큐에서 기다렸다가 다음 assign()에서
        다시 본다.
        """
        clearance = self.config.station_clearance_m
        if clearance <= 0:
            return queued
        taken = [xy for t in self.tasks.values() if t.assignee and t.state not in FINISHED
                 for xy in self._held_stations(t)]
        # 짐 실은 재시도를 기다리는 작업도 하역 자리를 쥔다: 실패와 다시 내기 사이(10~60 s)에 같은 테이블 주문이
        # 다른 로봇에 나가 그 앞에 선 로봇과 겹치지 않게 (상태표 §7-5, 12/4)
        taken += [t.info.dropoff_xy for t in self.tasks.values()
                  if t.retry_robot and not t.assignee and t.state == STATE_PENDING and t.info.dropoff_xy is not None]
        allowed = set()
        for info in sort_by_priority(queued, aging):
            mine = _stations(info)
            if any(math.dist(a, b) <= clearance for a in mine for b in taken):
                continue
            allowed.add(info.task_id)
            taken += mine
        return [info for info in queued if info.task_id in allowed]

    def _held_stations(self, task: TaskEntry) -> list:
        """맡겨진 작업이 지금 잡고 있는 스테이션 위치. 짐을 싣고 픽업에서 station_clearance_m보다 멀어진 배송은 하역만.

        "실었다"는 TaskEntry.loaded(#396: 로봇이 loading 이후 단계를 보고했다)를 그대로 읽는다. 싣는 중에는 로봇이
        픽업 앞에 있어 거리 조건에 걸린다. 싣고도 픽업 앞에 서 있으면(나오다 막힘) 계속 잡는다: 풀면 다음 로봇이 그
        자리로 와 앞 로봇을 민다. 로봇 위치를 모르면(보고 없음) 풀지 않는다.
        같은 로봇이 하역부터 다시 하는 재시도(retry_robot)는 loaded가 남아 있어 픽업을 다시 잡지 않는다.
        """
        info = task.info
        if task.loaded and info.pickup_xy is not None and info.dropoff_xy is not None:
            robot = self.robots.get(task.assignee)
            if robot is not None and math.dist(robot.info.xy, info.pickup_xy) > self.config.station_clearance_m:
                return [info.dropoff_xy]
        return _stations(info)

    def _confirm(self, robot_id: str, task_id: str) -> None:
        for assignment_id, pending in list(self._pending.items()):
            if pending.robot_id == robot_id and pending.task_id == task_id:
                del self._pending[assignment_id]

    def _hand_over(self, task: TaskEntry, robot_id: str, state: int) -> None:
        """작업의 맡은 로봇을 robot_id(주인)로 바꾼다. 원래 로봇에게 보내던 명령의 재전송은 그만둔다."""
        task_id = task.info.task_id
        old = task.assignee
        if old:
            self._confirm(old, task_id)
            self._release(task_id, old)
        task.assignee = robot_id
        task.assignment_id = 0
        task.state = state
        if robot_id in task.lost_robots:
            # 포기한 로봇이 그 작업을 이어(또는 끝내) 돌아왔다: 포기를 되돌린다 (직원 호출은 이미 나갔다)
            task.lost_robots.discard(robot_id)
            self._cargo_to_clear.pop(robot_id, None)
        robot = self.robots.get(robot_id)
        if robot is not None and state not in FINISHED:
            robot.task_id = task_id
            robot.load += 1

    def _release(self, task_id: str, robot_id: str) -> None:
        """작업을 큐로 되돌리고 로봇을 비운다. 전달되지 않은 할당이므로 load에서도 뺀다.

        그 로봇에게 보내던 인터럽트 취소도 버린다: 남겨 두면 큐에 있는 동안 빈 robot_id로 다시 보내고, 새로 맡은
        로봇에게는 옛 명령 번호로 가서(로봇은 지난 번호로 보고 무시) 그 작업에서 새 인터럽트가 나가지 않는다.
        """
        self._interrupting.pop(task_id, None)
        self._stalling.pop(task_id, None)
        task = self.tasks.get(task_id)
        if task is not None and task.assignee == robot_id and task.state not in FINISHED:
            task.state = STATE_PENDING
            task.assignee = ''
            task.assignment_id = 0
            # 그 로봇이 거절했거나 죽었다: 실은 짐에 기대지 않고 큐로 (다른 로봇이 픽업부터 한다)
            task.retry_robot = ''
            task.loaded = False
            task.departed = False
            self._reset_bound_clocks(task)
        robot = self.robots.get(robot_id)
        if robot is not None and robot.task_id == task_id:
            robot.task_id = ''
            # 서버가 낸 충전·복귀는 load에 넣지 않았다
            if task is None or not task.for_robot:
                robot.load = max(0, robot.load - 1)


# 로봇이 움직이고 있어야 하는 작업 단계 (amr_bt task_cycle.xml). 빈 문자열은 수락 직후 단계 보고 전.
# 도킹·싣기·내리기·충전은 서 있는 게 정상이라 뺀다 (stall_s)
STALL_PHASES = ('', 'move_to_pickup', 'move_to_dropoff')


def _stations(info: TaskInfo) -> list:
    """작업이 쓰는 스테이션 위치: 픽업(배송만)과 하역."""
    return [xy for xy in (info.pickup_xy, info.dropoff_xy) if xy is not None]
