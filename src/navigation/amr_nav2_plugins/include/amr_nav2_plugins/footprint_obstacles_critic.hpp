// MPPI critic: Nav2 Humble 1.1.20 ObstaclesCritic과 같은 비용, 몸 모양 검사만 할당 없이 (amr_nav2_plugins footprint_cost).
//
// 식당은 consider_footprint(몸 ⊕ 0.10 12각형)라 좁은 통로에서 batch 2000 × 56 스텝 자세 거의 전부가 몸 둘레 칸을 본다.
// Humble ObstaclesCritic은 그 자세마다 footprint vector를 세 번 복사하고 돌린 점을 새 vector에 push_back한다(할당 7~8번).
// 이 critic은 score() 한 번에 footprint·costmap 칸 배열·내접 반지름·unknown 추적 여부를 한 번만 읽어 두고, 나머지
// (비용 → 충돌·거리 판정, repulsion, collision_cost, fail_flag, 파라미터 이름·기본값)는 Humble 원본을 그대로 옮겼다.
// 원본: ros-navigation/navigation2 1.1.20 nav2_mppi_controller/src/critics/obstacles_critic.cpp (Apache-2.0)
//
// 파라미터 이름은 ObstaclesCritic과 같다 (critics 목록 이름만 FootprintObstaclesCritic). 값은 amr_bringup nav2_profile.py.

#ifndef AMR_NAV2_PLUGINS__FOOTPRINT_OBSTACLES_CRITIC_HPP_
#define AMR_NAV2_PLUGINS__FOOTPRINT_OBSTACLES_CRITIC_HPP_

#include <memory>
#include <vector>

#include "amr_nav2_plugins/footprint_cost.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_mppi_controller/critic_function.hpp"

namespace mppi::critics
{

class FootprintObstaclesCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

protected:
  struct PoseCost
  {
    float cost{0.0f};
    bool using_footprint{false};
  };

  inline bool inCollision(float cost) const;
  inline PoseCost costAtPose(float x, float y, float theta) const;
  inline float distanceToObstacle(const PoseCost & cost) const;
  float findCircumscribedCost(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap);
  // score() 한 번 동안 쓸 값 (costmap 잠금 안에서 읽는다 - MPPIController가 evalControl 동안 잡고 있다)
  void cacheFrame();

  amr_nav2_plugins::footprint_cost::GridView grid_;
  std::vector<double> footprint_x_;
  std::vector<double> footprint_y_;
  float inscribed_radius_{0.0f};
  bool tracking_unknown_{false};

  bool consider_footprint_{true};
  float collision_cost_{0};
  float inflation_scale_factor_{0}, inflation_radius_{0};

  float possibly_inscribed_cost_{0};
  float collision_margin_distance_{0};
  float near_goal_distance_{0};
  float circumscribed_cost_{0}, circumscribed_radius_{0};

  unsigned int power_{0};
  float repulsion_weight_{0}, critical_weight_{0};
};

}  // namespace mppi::critics

#endif  // AMR_NAV2_PLUGINS__FOOTPRINT_OBSTACLES_CRITIC_HPP_
