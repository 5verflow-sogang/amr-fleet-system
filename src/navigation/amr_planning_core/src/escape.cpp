#include "amr_planning_core/escape.hpp"

#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace amr_planning_core
{

EscapeResult findEscapeCell(const Grid & grid, const Cell & start, const EscapeConfig & config)
{
  EscapeResult result;
  if (!grid.inBounds(start)) {
    result.status = EscapeStatus::kOutOfBounds;
    return result;
  }
  if (grid.cost(start) < config.blocked_cost) {
    result.status = EscapeStatus::kNotNeeded;
    return result;
  }

  const std::size_t width = grid.width();
  const auto index = [width](const Cell & c) {
      return static_cast<std::size_t>(c.y) * width + static_cast<std::size_t>(c.x);
    };
  std::vector<double> dist(width * grid.height(), std::numeric_limits<double>::infinity());
  using Entry = std::pair<double, Cell>;
  const auto later = [](const Entry & a, const Entry & b) {return a.first > b.first;};
  std::priority_queue<Entry, std::vector<Entry>, decltype(later)> open(later);
  dist[index(start)] = 0.0;
  open.push({0.0, start});

  static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const double diagonal = std::sqrt(2.0);

  while (!open.empty()) {
    const auto [d, cell] = open.top();
    open.pop();
    if (d > dist[index(cell)]) {
      continue;
    }
    if (cell != start && grid.cost(cell) < config.blocked_cost) {
      result.status = EscapeStatus::kFound;
      result.cell = cell;
      return result;
    }
    for (int k = 0; k < 8; ++k) {
      const Cell next{cell.x + kDx[k], cell.y + kDy[k]};
      if (!grid.inBounds(next) || grid.cost(next) >= config.lethal_cost) {
        continue;
      }
      const double next_dist = d + ((k < 4) ? 1.0 : diagonal);
      if (next_dist <= config.max_distance_cells && next_dist < dist[index(next)]) {
        dist[index(next)] = next_dist;
        open.push({next_dist, next});
      }
    }
  }
  result.status = EscapeStatus::kNotFound;
  return result;
}

}  // namespace amr_planning_core
