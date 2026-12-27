// 몸 둘레 칸 비용 (footprint_cost.hpp 설명). Nav2 Humble nav2_costmap_2d FootprintCollisionChecker와 같은 식·같은 순서.
// 이 파일은 빠른 수학(-ffast-math) 없이 빌드한다 (CMakeLists.txt) - nav2_costmap_2d와 반올림이 같아야 칸 번호가 같다

#include "amr_nav2_plugins/footprint_cost.hpp"

#include <cmath>

#include "nav2_util/line_iterator.hpp"

namespace amr_nav2_plugins::footprint_cost
{

// FootprintCollisionChecker::lineCost와 같은 순서
double lineCost(const GridView & g, int x0, int x1, int y0, int y1)
{
  double line_cost = 0.0;
  double point_cost = -1.0;
  for (nav2_util::LineIterator line(x0, y0, x1, y1); line.isValid(); line.advance()) {
    point_cost = g.pointCost(line.getX(), line.getY());
    if (point_cost == static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)) {
      return point_cost;
    }
    if (line_cost < point_cost) {
      line_cost = point_cost;
    }
  }
  return line_cost;
}

// FootprintCollisionChecker::footprintCostAtPose(x, y, theta, footprint) + footprintCost와 같은 결과.
// fx·fy = 로봇 좌표 꼭짓점 n개 (n ≥ 1)
double footprintCostAtPose(
  const GridView & g, const double * fx, const double * fy, std::size_t n,
  double x, double y, double theta)
{
  const double cos_th = std::cos(theta);
  const double sin_th = std::sin(theta);
  auto vertex = [&](std::size_t i, unsigned int & mx, unsigned int & my) {
      const double wx = x + (fx[i] * cos_th - fy[i] * sin_th);
      const double wy = y + (fx[i] * sin_th + fy[i] * cos_th);
      return g.worldToMap(wx, wy, mx, my);
    };

  unsigned int x0, x1, y0, y1;
  double footprint_cost = 0.0;
  if (!vertex(0, x0, y0)) {
    return static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  const unsigned int xstart = x0;
  const unsigned int ystart = y0;
  // Nav2는 꼭짓점 하나짜리에서 footprint.size() - 1 = 0번 돌고 첫 점→첫 점 선을 본다. x1·y1을 첫 점으로 두어 같게
  x1 = x0;
  y1 = y0;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    if (!vertex(i + 1, x1, y1)) {
      return static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE);
    }
    const double c = lineCost(g, x0, x1, y0, y1);
    if (c > footprint_cost) {
      footprint_cost = c;
    }
    x0 = x1;
    y0 = y1;
    if (footprint_cost == static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)) {
      return footprint_cost;
    }
  }
  const double c = lineCost(g, xstart, x1, ystart, y1);
  return c > footprint_cost ? c : footprint_cost;
}

}  // namespace amr_nav2_plugins::footprint_cost
