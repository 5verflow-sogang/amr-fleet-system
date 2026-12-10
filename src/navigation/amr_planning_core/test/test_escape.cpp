#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "amr_planning_core/escape.hpp"
#include "amr_planning_core/grid.hpp"

namespace amr_planning_core
{
namespace
{

// 0.05 m 격자. 아래쪽 행 [0, obstacle_rows)이 장애물(254), 그 위 inscribed_rows 행이 내접 팽창(253), 나머지는 빈 칸
class TableGrid
{
public:
  TableGrid(int width, int height, int obstacle_rows, int inscribed_rows)
  : width_(width), costs_(static_cast<std::size_t>(width * height), 0)
  {
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        uint8_t cost = 0;
        if (y < obstacle_rows) {
          cost = 254;
        } else if (y < obstacle_rows + inscribed_rows) {
          cost = 253;
        }
        costs_[static_cast<std::size_t>(y * width + x)] = cost;
      }
    }
  }

  Grid grid() const
  {
    return Grid(static_cast<std::size_t>(width_), costs_.size() / static_cast<std::size_t>(width_), 0.05,
      costs_.data());
  }

private:
  int width_;
  std::vector<uint8_t> costs_;
};

// 출발이 팽창 밖이면 손대지 않는다 - planner 결과가 그대로다
TEST(Escape, FreeStartIsLeftAlone)
{
  const TableGrid table(40, 40, 10, 6);
  const EscapeResult result = findEscapeCell(table.grid(), Cell{20, 30});
  EXPECT_EQ(result.status, EscapeStatus::kNotNeeded);
}

// 11/30 amr_04: 테이블 쪽으로 밀려 중심이 내접 팽창 안. 테이블 반대쪽 가장 가까운 빈 칸으로 빠져나간다
TEST(Escape, StartInsideInflationFindsTheNearestFreeCellAwayFromTheTable)
{
  const TableGrid table(40, 40, 10, 6);   // 장애물 y 0~9, 내접 팽창 y 10~15
  const Cell start{20, 11};
  ASSERT_EQ(table.grid().cost(start), 253);
  const EscapeResult result = findEscapeCell(table.grid(), start);
  ASSERT_EQ(result.status, EscapeStatus::kFound);
  EXPECT_EQ(result.cell, (Cell{20, 16}));
  EXPECT_LT(table.grid().cost(result.cell), 253);
}

// 반경(0.5 m = 10셀) 안에 빈 칸이 없으면 찾지 않는다 - planner가 지금처럼 실패한다
TEST(Escape, NoFreeCellWithinTheLimitIsNotFound)
{
  const TableGrid table(40, 40, 10, 20);   // 내접 팽창이 y 10~29 (1.0 m)
  const Cell start{20, 11};
  EscapeConfig config;
  config.max_distance_cells = 10.0;
  EXPECT_EQ(findEscapeCell(table.grid(), start, config).status, EscapeStatus::kNotFound);
  config.max_distance_cells = 20.0;
  EXPECT_EQ(findEscapeCell(table.grid(), start, config).status, EscapeStatus::kFound);
}

// A* 목표 허용 오차(AStarGlobalPlanner goal_tolerance_m)가 쓰는 방식: 목표가 장애물(254) 안이면 장애물 셀도 건너서
// (lethal_cost 255) 가장 가까운 빈 칸을 찾는다. 기본값(254는 못 건넘)이면 둘레가 모두 254라 못 찾는다
TEST(Escape, GoalInsideAnObstacleIsMovedAcrossItWhenObstacleCellsMayBeCrossed)
{
  const TableGrid table(40, 40, 10, 6);   // 장애물 y 0~9, 내접 팽창 y 10~15
  const Cell goal{20, 7};
  ASSERT_EQ(table.grid().cost(goal), 254);
  EscapeConfig config;
  config.max_distance_cells = 10.0;
  EXPECT_EQ(findEscapeCell(table.grid(), goal, config).status, EscapeStatus::kNotFound);
  config.lethal_cost = 255;
  const EscapeResult result = findEscapeCell(table.grid(), goal, config);
  ASSERT_EQ(result.status, EscapeStatus::kFound);
  EXPECT_EQ(result.cell, (Cell{20, 16}));
  config.max_distance_cells = 8.0;   // 9셀 떨어져 있다
  EXPECT_EQ(findEscapeCell(table.grid(), goal, config).status, EscapeStatus::kNotFound);
}

}  // namespace
}  // namespace amr_planning_core
