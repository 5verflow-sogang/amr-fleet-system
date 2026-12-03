#include "amr_nav2_plugins/escape_shim_controller.hpp"

#include <cmath>
#include <memory>
#include <string>

#include "amr_planning_core/grid.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"

namespace amr_nav2_plugins
{

namespace
{

template<typename T>
void declareAndGet(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name, T & value)
{
  nav2_util::declare_parameter_if_not_declared(node, name, rclcpp::ParameterValue(value));
  node->get_parameter(name, value);
}

}  // namespace

EscapeShimController::EscapeShimController()
: loader_(std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller"))
{
}

EscapeShimController::~EscapeShimController()
{
  inner_.reset();
}

void EscapeShimController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  name_ = name;
  costmap_ros_ = costmap_ros;
  auto node = parent.lock();
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  const std::string prefix = name + ".";

  // DwaController 탈출과 같은 이름·기본값 (nav2_params.yaml DWA 블록). 식당 값은 nav2_profile.py가 DWA 블록에서 옮겨 준다
  std::string inner_plugin = "nav2_rotation_shim_controller::RotationShimController";
  declareAndGet(node, prefix + "escape_inner_plugin", inner_plugin);
  amr_planning_core::DwaConfig config;
  double escape_after_s = 0.0;
  double escape_max_s = 10.0;
  int lethal_cost_threshold = static_cast<int>(config.lethal_cost_threshold);
  declareAndGet(node, prefix + "escape_after_s", escape_after_s);
  declareAndGet(node, prefix + "escape_clear_margin", escape_clear_margin_);
  declareAndGet(node, prefix + "escape_xy_goal_tolerance", escape_xy_goal_tolerance_);
  declareAndGet(node, prefix + "escape_max_s", escape_max_s);
  declareAndGet(node, prefix + "escape_speed", config.escape_speed);
  declareAndGet(node, prefix + "escape_turn_rate", config.escape_turn_rate);
  declareAndGet(node, prefix + "escape_time", config.escape_time);
  declareAndGet(node, prefix + "escape_dt", config.dt);
  declareAndGet(node, prefix + "escape_footprint_half_length", config.footprint_half_length);
  declareAndGet(node, prefix + "escape_footprint_half_width", config.footprint_half_width);
  declareAndGet(node, prefix + "escape_lethal_cost_threshold", lethal_cost_threshold);
  config.lethal_cost_threshold = static_cast<uint8_t>(lethal_cost_threshold);
  int escape_max_repeats = 3;
  double escape_repeat_radius = 1.0;
  double escape_repeat_reset_s = 60.0;
  declareAndGet(node, prefix + "escape_max_repeats", escape_max_repeats);
  declareAndGet(node, prefix + "escape_repeat_radius", escape_repeat_radius);
  declareAndGet(node, prefix + "escape_repeat_reset_s", escape_repeat_reset_s);
  escape_repeats_ = amr_planning_core::EscapeRepeatLimit(
    escape_max_repeats, escape_repeat_radius, escape_repeat_reset_s);
  supervisor_ = EscapeSupervisor(escape_after_s, escape_max_s);
  planner_ = std::make_unique<amr_planning_core::DwaPlanner>(config);

  // 안쪽 컨트롤러는 같은 이름으로 configure한다 - 파라미터(FollowPath.*)를 그대로 읽는다 (회전 shim과 같은 방식)
  inner_ = loader_->createSharedInstance(inner_plugin);
  inner_->configure(parent, name_, tf, costmap_ros_);
  RCLCPP_INFO(
    logger_, "EscapeShimController(%s): 안쪽 %s, 탈출 %s (%.1f s, %.2f m, 최대 %.1f s, %.2f m/s, 몸 %.3f x %.3f)",
    name_.c_str(), inner_plugin.c_str(), supervisor_.enabled() ? "켬" : "끔", escape_after_s,
    escape_clear_margin_, escape_max_s, config.escape_speed, 2 * config.footprint_half_length,
    2 * config.footprint_half_width);
}

void EscapeShimController::cleanup()
{
  if (inner_) {
    inner_->cleanup();
  }
}

void EscapeShimController::activate()
{
  if (inner_) {
    inner_->activate();
  }
}

void EscapeShimController::deactivate()
{
  supervisor_.end();
  if (inner_) {
    inner_->deactivate();
  }
}

void EscapeShimController::setPlan(const nav_msgs::msg::Path & path)
{
  if (!path.poses.empty() && !plan_.poses.empty()) {
    const auto & a = path.poses.back().pose.position;
    const auto & b = plan_.poses.back().pose.position;
    if (std::hypot(a.x - b.x, a.y - b.y) > escape_new_goal_m_ && !supervisor_.escaping()) {
      supervisor_.end();
    }
  }
  plan_ = path;
  inner_->setPlan(path);
}

void EscapeShimController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  inner_->setSpeedLimit(speed_limit, percentage);
}

geometry_msgs::msg::TwistStamped EscapeShimController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  if (!supervisor_.enabled()) {
    return inner_->computeVelocityCommands(pose, velocity, goal_checker);
  }
  const double now = clock_->now().seconds();
  // DwaController::computeVelocityCommands와 같다: 최종 목표 xy 허용 안이면 방향 맞추기만 하고 탈출은 보지 않는다
  // (시계도 그대로 둔다 - DWA는 그때 escapeCommand를 부르지 않는다)
  if (!supervisor_.escaping() && !plan_.poses.empty()) {
    const auto & goal = plan_.poses.back().pose.position;
    if (std::hypot(goal.x - pose.pose.position.x, goal.y - pose.pose.position.y) <= escape_xy_goal_tolerance_) {
      return inner_->computeVelocityCommands(pose, velocity, goal_checker);
    }
  }

  // DwaController::computeVelocityCommands와 같은 Grid·상태 (로컬 costmap 원점 기준)
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  amr_planning_core::RobotState state;
  amr_planning_core::DwaCommand escape;
  bool near = false;
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    const amr_planning_core::Grid grid(
      static_cast<std::size_t>(costmap->getSizeInCellsX()),
      static_cast<std::size_t>(costmap->getSizeInCellsY()),
      costmap->getResolution(), costmap->getCharMap());
    state.x = pose.pose.position.x - costmap->getOriginX();
    state.y = pose.pose.position.y - costmap->getOriginY();
    state.yaw = tf2::getYaw(pose.pose.orientation);
    state.v = velocity.linear.x;
    state.w = velocity.angular.z;
    near = planner_->footprintNearObstacle(grid, state.x, state.y, state.yaw, escape_clear_margin_);

    if (supervisor_.escaping()) {
      if (supervisor_.shouldContinue(now, near)) {
        escape = planner_->computeEscapeCommand(state, grid);
      }
      if (escape.status != amr_planning_core::DwaStatus::kOk) {
        const double elapsed = supervisor_.elapsed(now);
        RCLCPP_INFO(
          logger_, "탈출 끝 (%.1f s): %s", elapsed,
          !near ? "장애물에서 떨어졌다" :
          (supervisor_.shouldContinue(now, near) ? "더 멀어질 길이 없다" : "시간이 다 됐다"));
        supervisor_.end();
      }
    } else {
      // 컨트롤러가 불리는 동안은 목표가 남아 있다(Nav2 goal_checker가 끝내면 안 부른다) = DWA의 "가려는 중"
      const bool moving = std::abs(velocity.linear.x) > 0.01 || std::abs(velocity.angular.z) > 0.03;
      if (supervisor_.shouldStart(now, moving, near)) {
        const double stalled = supervisor_.stalledFor(now);
        // 반복 상한 좌표는 DwaController와 같게 로컬 costmap 원점 기준으로 넘긴다. 식당 로컬 costmap은 rolling window라
        // 이 값은 늘 창 가운데 근처다 - DWA 쪽도 그래서 "어디서든 마지막 탈출 뒤 reset_s 안"으로 센다. 비교가 같게 그대로 둔다
        if (!escape_repeats_.allowed(state.x, state.y, now)) {
          RCLCPP_INFO_THROTTLE(
            logger_, *clock_, 5000,
            "탈출 안 함: 같은 자리에서 %d번 했다 (장애물 %.2f m 안에서 %.1f s 못 움직임)",
            escape_repeats_.count(), escape_clear_margin_, stalled);
        } else {
          escape = planner_->computeEscapeCommand(state, grid);
          if (escape.status != amr_planning_core::DwaStatus::kOk) {
            RCLCPP_INFO_THROTTLE(
              logger_, *clock_, 5000,
              "탈출 못 함: 더 멀어질 후보 없음 (장애물 %.2f m 안에서 %.1f s 못 움직임)",
              escape_clear_margin_, stalled);
          } else {
            escape_repeats_.started(state.x, state.y, now);
            supervisor_.begin(now);
            ++escape_count_;
            RCLCPP_WARN(
              logger_, "탈출 시작 (%zu번째): 장애물 %.2f m 안에서 %.1f s 못 움직였다 (v %.2f m/s, w %.2f rad/s)",
              escape_count_, escape_clear_margin_, stalled, escape.v, escape.w);
          }
        }
      }
    }
  }

  if (escape.status == amr_planning_core::DwaStatus::kOk && supervisor_.escaping()) {
    geometry_msgs::msg::TwistStamped cmd_vel;
    cmd_vel.header.frame_id = pose.header.frame_id;
    cmd_vel.header.stamp = clock_->now();
    cmd_vel.twist.linear.x = escape.v;
    cmd_vel.twist.angular.z = escape.w;
    return cmd_vel;
  }
  return inner_->computeVelocityCommands(pose, velocity, goal_checker);
}

}  // namespace amr_nav2_plugins

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(amr_nav2_plugins::EscapeShimController, nav2_core::Controller)
