#ifndef AMR_NAV2_PLUGINS__PEOPLE_LAYER_HPP_
#define AMR_NAV2_PLUGINS__PEOPLE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_msgs/msg/robot_state.hpp"
#include "amr_msgs/msg/tracked_obstacle_array.hpp"
#include "amr_nav2_plugins/fleet_peers.hpp"
#include "amr_nav2_plugins/people.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"

namespace amr_nav2_plugins
{

// 손님을 "사람 + 개인 공간"으로 그리는 costmap 레이어 (식당 프로필 로컬·전역 costmap, amr_bringup nav2_profile.py).
// LiDAR(지면 0.38 m)에는 손님이 다리 몇 점으로만 보여서, MPPI가 손님과 의자 사이 0.65 m 틈으로 비집고 들어가 끼었다
// (12/3 장면 guest1_block40: 손님 간격 0.086 m). 추적 노드가 로봇마다 내는 perception/obstacles(위치·속도)는
// MPPI로 바꾼 뒤 아무도 쓰지 않았다(옛 DWA만). 이 층이 그 트랙을 몸 + 개인 공간 원(움직이면 1 s 앞까지 늘린 캡슐)으로 칠한다.
// planner_server·controller_server 안 플러그인이라 새 프로세스(DDS 참가자)가 없다. 계산은 people.hpp (gtest).
// FleetPeerLayer처럼 매 주기 새로 그리고 지난 자리는 bounds에 넣어 LayeredCostmap이 지우게 한다.
class PeopleLayer : public nav2_costmap_2d::Layer
{
public:
  PeopleLayer() = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;
  void reset() override {}
  bool isClearable() override {return false;}

private:
  void onObstacles(amr_msgs::msg::TrackedObstacleArray::ConstSharedPtr msg);
  void onState(amr_msgs::msg::RobotState::ConstSharedPtr msg);
  bool lookupPlanar(const std::string & target, const std::string & source, double & tx, double & ty, double & tyaw);
  std::shared_ptr<nav2_costmap_2d::CostmapLayer> findStaticLayer();

  std::mutex mutex_;
  PeopleSelector selector_;
  PeerTracker peers_;
  amr_msgs::msg::TrackedObstacleArray::ConstSharedPtr last_msg_;
  std::string robot_id_;
  std::string peer_frame_;
  std::string static_layer_name_;
  std::string static_map_frame_;
  std::weak_ptr<nav2_costmap_2d::CostmapLayer> static_layer_;
  bool static_layer_searched_{false};
  rclcpp::Subscription<amr_msgs::msg::TrackedObstacleArray>::SharedPtr obstacles_sub_;
  rclcpp::Subscription<amr_msgs::msg::RobotState>::SharedPtr states_sub_;

  // updateBounds가 계산해 updateCosts가 쓴다 (costmap 좌표계)
  std::vector<PersonShape> shapes_;
  bool has_last_bounds_{false};
  double last_min_x_{0.0};
  double last_min_y_{0.0};
  double last_max_x_{0.0};
  double last_max_y_{0.0};
};

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__PEOPLE_LAYER_HPP_
