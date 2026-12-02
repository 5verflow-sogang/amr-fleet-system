// 몸 모양(footprint) 둘레 칸 비용 - Nav2 Humble FootprintCollisionChecker::footprintCostAtPose와 같은 결과, 할당 없이.
//
// Humble 1.1.20 MPPI ObstaclesCritic(consider_footprint)은 자세 하나마다
//   costmap_ros_->getRobotFootprint() (vector 복사) → footprintCostAtPose(값으로 받음: 복사) → 돌린 점을 push_back으로
//   새 vector에 (재할당 여러 번) → footprintCost(값으로 받음: 복사)
// 를 거쳐 힙 할당이 자세마다 7~8번 난다. 식당 좁은 통로에서는 batch 2000 × 56 스텝 = 11만 자세 거의 전부가 이 검사를 탄다.
// 여기서는 같은 계산(같은 double 식·같은 worldToMap·같은 Bresenham 순서·같은 일찍 끝내기)을 미리 받은 꼭짓점 배열과
// costmap 칸 배열 포인터로 한다. 결과가 Nav2와 비트 단위로 같은지는 test_footprint_cost.cpp가 식당 지도에서 본다.

#ifndef AMR_NAV2_PLUGINS__FOOTPRINT_COST_HPP_
#define AMR_NAV2_PLUGINS__FOOTPRINT_COST_HPP_

#include <cmath>
#include <cstddef>

#include "nav2_costmap_2d/cost_values.hpp"

namespace amr_nav2_plugins::footprint_cost
{

// costmap 칸 배열 보기 (Costmap2D getCharMap·크기·원점·해상도). 값은 score() 한 번 동안만 유효 (costmap 잠금 안)
struct GridView
{
  const unsigned char * cells{nullptr};
  unsigned int size_x{0};
  unsigned int size_y{0};
  double origin_x{0.0};
  double origin_y{0.0};
  double resolution{1.0};

  // Costmap2D::worldToMap과 같은 식
  inline bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
  {
    if (wx < origin_x || wy < origin_y) {
      return false;
    }
    mx = static_cast<unsigned int>((wx - origin_x) / resolution);
    my = static_cast<unsigned int>((wy - origin_y) / resolution);
    return mx < size_x && my < size_y;
  }

  inline double pointCost(int x, int y) const
  {
    return cells[static_cast<std::size_t>(y) * size_x + static_cast<std::size_t>(x)];
  }
};

// FootprintCollisionChecker::lineCost와 같은 순서
double lineCost(const GridView & g, int x0, int x1, int y0, int y1);

// FootprintCollisionChecker::footprintCostAtPose(x, y, theta, footprint) + footprintCost와 같은 결과.
// fx·fy = 로봇 좌표 꼭짓점 n개 (n ≥ 1).
// 정의는 src/footprint_cost.cpp에 따로 둔다: critic(footprint_obstacles_critic.cpp)은 Nav2 MPPI와 같은 -ffast-math로
// 빌드하는데, 꼭짓점 좌표 식이 그 옵션으로 달리 반올림되면 nav2_costmap_2d(빠른 수학 없이 빌드)와 칸 번호가 어긋날 수 있다
double footprintCostAtPose(
  const GridView & g, const double * fx, const double * fy, std::size_t n,
  double x, double y, double theta);

}  // namespace amr_nav2_plugins::footprint_cost

#endif  // AMR_NAV2_PLUGINS__FOOTPRINT_COST_HPP_
