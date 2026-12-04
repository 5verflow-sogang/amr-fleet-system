#include "amr_nav2_plugins/escape_planner.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_planning_core/grid.hpp"
#include "nav2_util/node_utils.hpp"

namespace amr_nav2_plugins
{

EscapeGlobalPlanner::EscapeGlobalPlanner()
: loader_(std::make_unique<pluginlib::ClassLoader<nav2_core::GlobalPlanner>>(
      "nav2_core", "nav2_core::GlobalPlanner"))
{
}

EscapeGlobalPlanner::~EscapeGlobalPlanner()
{
  inner_.reset();
}

void EscapeGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  name_ = name;
  costmap_ros_ = costmap_ros;
  auto node = parent.lock();
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  const std::string prefix = name_ + ".";
  std::string inner_plugin = "nav2_navfn_planner/NavfnPlanner";
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "inner_plugin", rclcpp::ParameterValue(inner_plugin));
  node->get_parameter(prefix + "inner_plugin", inner_plugin);
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "escape_max_distance", rclcpp::ParameterValue(escape_max_distance_));
  node->get_parameter(prefix + "escape_max_distance", escape_max_distance_);
  int blocked = static_cast<int>(config_.blocked_cost);
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "escape_blocked_cost", rclcpp::ParameterValue(blocked));
  node->get_parameter(prefix + "escape_blocked_cost", blocked);
  config_.blocked_cost = static_cast<uint8_t>(std::clamp(blocked, 1, 254));

  // inner는 같은 이름으로 configure한다 - 자기 파라미터(GridBased.tolerance 등)를 그대로 읽는다
  inner_ = loader_->createSharedInstance(inner_plugin);
  inner_->configure(parent, name_, tf, costmap_ros_);
  RCLCPP_INFO(
    logger_, "EscapeGlobalPlanner(%s): inner %s, 출발 비용 %d 이상이면 %.2f m 안 빈 셀로 빠져나가는 길을 앞에 붙인다",
    name_.c_str(), inner_plugin.c_str(), blocked, escape_max_distance_);
}

void EscapeGlobalPlanner::cleanup()
{
  if (inner_) {
    inner_->cleanup();
  }
}

void EscapeGlobalPlanner::activate()
{
  if (inner_) {
    inner_->activate();
  }
}

void EscapeGlobalPlanner::deactivate()
{
  if (inner_) {
    inner_->deactivate();
  }
}

nav_msgs::msg::Path EscapeGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  amr_planning_core::EscapeResult escape;
  geometry_msgs::msg::PoseStamped exit = start;
  double resolution = 0.05;
  {
    nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    unsigned int mx = 0;
    unsigned int my = 0;
    if (costmap->worldToMap(start.pose.position.x, start.pose.position.y, mx, my)) {
      resolution = costmap->getResolution();
      config_.max_distance_cells = escape_max_distance_ / resolution;
      const amr_planning_core::Grid grid(
        costmap->getSizeInCellsX(), costmap->getSizeInCellsY(), resolution, costmap->getCharMap());
      escape = amr_planning_core::findEscapeCell(
        grid, amr_planning_core::Cell{static_cast<int>(mx), static_cast<int>(my)}, config_);
      if (escape.status == amr_planning_core::EscapeStatus::kFound) {
        costmap->mapToWorld(
          static_cast<unsigned int>(escape.cell.x), static_cast<unsigned int>(escape.cell.y),
          exit.pose.position.x, exit.pose.position.y);
      }
    }
  }

  // 출발이 팽창 밖이거나(그대로) 반경 안에 빈 칸이 없으면(지금처럼 실패) 원래 planner 결과를 그대로 돌려준다
  if (escape.status != amr_planning_core::EscapeStatus::kFound) {
    if (escape.status == amr_planning_core::EscapeStatus::kNotFound) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "출발 (%.2f, %.2f)이 팽창 안인데 %.2f m 안에 빠져나갈 빈 칸이 없다",
        start.pose.position.x, start.pose.position.y, escape_max_distance_);
    }
    return inner_->createPlan(start, goal);
  }

  nav_msgs::msg::Path rest = inner_->createPlan(exit, goal);
  if (rest.poses.empty()) {
    // 빠져나간 칸에서 목표까지 경로가 없으면 원래 출발에서 한 번 더 - 탈출을 안 했을 때와 같은 결과를 돌려준다
    return inner_->createPlan(start, goal);
  }
  ++escape_count_;
  const double dx = exit.pose.position.x - start.pose.position.x;
  const double dy = exit.pose.position.y - start.pose.position.y;
  const double length = std::hypot(dx, dy);
  RCLCPP_WARN_THROTTLE(
    logger_, *clock_, 5000, "출발 (%.2f, %.2f)이 팽창 안 - (%.2f, %.2f)까지 %.2f m 직선을 경로 앞에 붙인다 (%zu번째)",
    start.pose.position.x, start.pose.position.y, exit.pose.position.x, exit.pose.position.y, length,
    escape_count_);

  // 지금 위치 → 빈 칸 직선 (격자 간격), 그 뒤는 원래 planner 경로 (첫 점은 빈 칸 자리라 뺀다)
  nav_msgs::msg::Path path;
  path.header = rest.header;
  const int steps = std::max(1, static_cast<int>(std::ceil(length / resolution)));
  path.poses.reserve(static_cast<std::size_t>(steps) + rest.poses.size());
  for (int i = 0; i < steps; ++i) {
    geometry_msgs::msg::PoseStamped pose = start;
    pose.header = rest.header;
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    pose.pose.position.x = start.pose.position.x + t * dx;
    pose.pose.position.y = start.pose.position.y + t * dy;
    path.poses.push_back(pose);
  }
  path.poses.insert(path.poses.end(), rest.poses.begin(), rest.poses.end());
  return path;
}

}  // namespace amr_nav2_plugins

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(amr_nav2_plugins::EscapeGlobalPlanner, nav2_core::GlobalPlanner)
