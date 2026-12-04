#ifndef AMR_PLANNING_CORE__ESCAPE_HPP_
#define AMR_PLANNING_CORE__ESCAPE_HPP_

#include <cstdint>

#include "amr_planning_core/grid.hpp"

namespace amr_planning_core
{

// 출발 셀이 팽창 안(내접 253 이상)이라 전역 planner가 시작조차 못 할 때, 가장 가까운 지나갈 수 있는 셀을 찾는다.
// NavFn은 253 이상을 벽으로 보고 출발 셀 하나만 비워서, 로봇 중심(추정 위치)이 가구에서 내접 반경(식당 0.2785 m) 안이면
// 출발 주변이 모두 벽이라 어디로도 경로를 못 만든다 (11/30 restaurant_soak: amr_04가 c02 테이블, amr_05가 L03 벤치 옆에서
// 끝까지 경로 계획 실패 13,657번). docs/algorithms/navigation.md 3-8절.
struct EscapeConfig
{
  // 이 비용 이상인 셀은 planner가 못 지나간다 (NavFn COST_OBS_ROS 253)
  uint8_t blocked_cost = 253;
  // 찾는 동안 이 비용 이상(실제 장애물 254, 미지 255)은 건너지 않는다. 출발 셀만 예외다
  uint8_t lethal_cost = 254;
  // 출발에서 이 거리(셀 단위, 8방향 경로 길이)보다 먼 셀은 찾지 않는다
  double max_distance_cells = 10.0;
};

enum class EscapeStatus
{
  kNotNeeded,     // 출발 셀이 이미 지나갈 수 있다 - planner를 그대로 부른다
  kFound,         // cell이 가장 가까운 지나갈 수 있는 셀
  kNotFound,      // max_distance_cells 안에 없다 - planner를 그대로 부른다(실패한다)
  kOutOfBounds,   // 출발 셀이 격자 밖
};

struct EscapeResult
{
  EscapeStatus status = EscapeStatus::kNotNeeded;
  Cell cell;   // kFound일 때만
};

// 출발에서 8방향으로 넓혀 가며(거리 1·√2, 가까운 순) 처음 만나는 blocked_cost 미만 셀을 돌려준다.
EscapeResult findEscapeCell(const Grid & grid, const Cell & start, const EscapeConfig & config = EscapeConfig{});

}  // namespace amr_planning_core

#endif  // AMR_PLANNING_CORE__ESCAPE_HPP_
