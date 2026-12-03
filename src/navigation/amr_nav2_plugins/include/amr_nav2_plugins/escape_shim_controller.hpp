#ifndef AMR_NAV2_PLUGINS__ESCAPE_SHIM_CONTROLLER_HPP_
#define AMR_NAV2_PLUGINS__ESCAPE_SHIM_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "amr_nav2_plugins/escape_supervisor.hpp"
#include "amr_planning_core/dwa.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace amr_nav2_plugins
{

// 다른 컨트롤러(escape_inner_plugin, 식당은 회전 shim + MPPI)를 감싸, DwaController(#395)와 같은 탈출을 더한다.
// 장애물에 몸이 escape_clear_margin [m] 안으로 붙어 escape_after_s [s] 넘게 못 움직이면, 안쪽 컨트롤러 대신
// DwaPlanner::computeEscapeCommand(느린 ±0.05 m/s 후보 6개 중 풋프린트 비용 합이 줄어드는 것)를 낸다.
// 판정·명령·같은 자리 반복 상한(EscapeRepeatLimit)은 DWA 탈출과 같은 코드·같은 값이다 - DWA와 MPPI를 비교할 때 탈출 유무가
// 섞이지 않게. 평소에는 안쪽 컨트롤러를 그대로 부른다(setPlan·속도 제한·수명 주기도 그대로 넘긴다).
class EscapeShimController : public nav2_core::Controller
{
public:
  EscapeShimController();
  ~EscapeShimController() override;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  nav2_core::Controller::Ptr inner_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("EscapeShimController")};
  rclcpp::Clock::SharedPtr clock_;

  // 탈출 계산만 쓴다 (평소 DWA 탐색은 부르지 않는다)
  std::unique_ptr<amr_planning_core::DwaPlanner> planner_;
  double escape_clear_margin_ = 0.20;
  // DwaController처럼 최종 목표 xy 허용 안(제자리 방향 맞추기)에서는 탈출을 보지 않는다 (DWA xy_goal_tolerance와 같은 값)
  double escape_xy_goal_tolerance_ = 0.25;
  // 경로 끝(목표)이 이만큼 [m] 넘게 바뀌면 새 목표로 보고 서 있는 시계를 지운다 - 지난 목표의 서 있던 시간을 새 목표가
  // 이어 쓰지 않게. 호출 간격으로 가르지 않는다: MPPI는 막히면 예외를 던져 controller_server가 중단·BT 복구로 넘어가
  // 같은 목표에서도 호출이 몇 초씩 끊긴다 (12/3 restaurant_escape B판)
  double escape_new_goal_m_ = 0.5;
  nav_msgs::msg::Path plan_;
  EscapeSupervisor supervisor_;
  amr_planning_core::EscapeRepeatLimit escape_repeats_;
  std::size_t escape_count_ = 0;
};

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__ESCAPE_SHIM_CONTROLLER_HPP_
