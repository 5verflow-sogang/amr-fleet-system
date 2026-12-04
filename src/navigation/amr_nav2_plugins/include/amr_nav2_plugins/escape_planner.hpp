#ifndef AMR_NAV2_PLUGINS__ESCAPE_PLANNER_HPP_
#define AMR_NAV2_PLUGINS__ESCAPE_PLANNER_HPP_

#include <memory>
#include <string>

#include "amr_planning_core/escape.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace amr_nav2_plugins
{

// 다른 전역 planner(inner_plugin, 기본 NavFn)를 감싼다. 출발 칸이 팽창 안(비용 escape_blocked_cost 이상)이면
// 가장 가까운 지나갈 수 있는 칸(amr_planning_core::findEscapeCell, escape_max_distance 안)에서 inner로 계획하고,
// 지금 위치 → 그 칸 직선을 경로 앞에 붙인다. 그 밖에는 inner를 그대로 부른다 - 출발이 팽창 밖이면 결과가 inner와
// 완전히 같고, 반경 안에 빈 칸이 없거나 그 칸에서 경로가 없으면 원래 출발에서 inner를 부른다(탈출 안 한 것과 같은
// 결과). 컨트롤러(DWA)는 254(실제 장애물)만 충돌로 보므로 그
// 직선을 따라 나온다. docs/algorithms/navigation.md 3-8절.
// 파라미터 (planner 이름 아래): inner_plugin, escape_max_distance(m), escape_blocked_cost. 나머지는 inner가 같은 이름
// 아래에서 읽는다 (예: GridBased.tolerance).
class EscapeGlobalPlanner : public nav2_core::GlobalPlanner
{
public:
  EscapeGlobalPlanner();
  ~EscapeGlobalPlanner() override;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

  std::size_t escapeCount() const {return escape_count_;}

private:
  // loader_가 inner_보다 먼저 만들어지고 나중에 없어져야 한다 (선언 순서)
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::GlobalPlanner>> loader_;
  nav2_core::GlobalPlanner::Ptr inner_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("EscapeGlobalPlanner")};
  rclcpp::Clock::SharedPtr clock_;
  amr_planning_core::EscapeConfig config_;
  double escape_max_distance_ = 0.5;
  std::size_t escape_count_ = 0;
};

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__ESCAPE_PLANNER_HPP_
