#include "amr_nav2_plugins/people_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace amr_nav2_plugins
{

static_assert(people_cost::LETHAL == nav2_costmap_2d::LETHAL_OBSTACLE, "people.hpp LETHAL");
static_assert(people_cost::RAMP_MAX < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE, "people.hpp RAMP_MAX");
static_assert(people_cost::NO_INFORMATION == nav2_costmap_2d::NO_INFORMATION, "people.hpp NO_INFORMATION");

void PeopleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("PeopleLayer: costmap 노드가 없다");
  }
  const PeopleConfig d;
  declareParameter("enabled", rclcpp::ParameterValue(true));
  // '/'로 시작하지 않으면 로봇 네임스페이스(/amr_01) 아래. costmap 노드 네임스페이스(/amr_01/local_costmap)가 아니다
  declareParameter("obstacles_topic", rclcpp::ParameterValue(std::string("perception/obstacles")));
  declareParameter("states_topic", rclcpp::ParameterValue(std::string("/fleet/robot_states")));
  declareParameter("robot_id", rclcpp::ParameterValue(std::string("")));
  declareParameter("body_radius", rclcpp::ParameterValue(d.body_radius));
  declareParameter("personal_space", rclcpp::ParameterValue(d.personal_space));
  declareParameter("ramp_width", rclcpp::ParameterValue(d.ramp_width));
  declareParameter("predict_time", rclcpp::ParameterValue(d.predict_time));
  declareParameter("moving_min_speed", rclcpp::ParameterValue(d.moving_min_speed));
  declareParameter("max_radius", rclcpp::ParameterValue(d.max_radius));
  declareParameter("peer_exclusion", rclcpp::ParameterValue(d.peer_exclusion));
  declareParameter("min_age", rclcpp::ParameterValue(d.min_age));
  declareParameter("track_timeout", rclcpp::ParameterValue(d.track_timeout));
  declareParameter("max_extrapolation", rclcpp::ParameterValue(d.max_extrapolation));
  declareParameter("static_match_distance", rclcpp::ParameterValue(d.static_match_distance));
  declareParameter("hold_time", rclcpp::ParameterValue(d.hold_time));
  // 가구·벽 조각을 거를 정적 지도 층 (이 costmap 안 플러그인 이름)과 그 지도 좌표계. 이름이 없으면 거르지 않는다
  declareParameter("static_layer", rclcpp::ParameterValue(std::string("static_layer")));
  declareParameter("static_map_frame", rclcpp::ParameterValue(std::string("map")));

  PeopleConfig c;
  std::string obstacles_topic;
  std::string states_topic;
  node->get_parameter(getFullName("enabled"), enabled_);
  node->get_parameter(getFullName("obstacles_topic"), obstacles_topic);
  node->get_parameter(getFullName("states_topic"), states_topic);
  node->get_parameter(getFullName("robot_id"), robot_id_);
  node->get_parameter(getFullName("body_radius"), c.body_radius);
  node->get_parameter(getFullName("personal_space"), c.personal_space);
  node->get_parameter(getFullName("ramp_width"), c.ramp_width);
  node->get_parameter(getFullName("predict_time"), c.predict_time);
  node->get_parameter(getFullName("moving_min_speed"), c.moving_min_speed);
  node->get_parameter(getFullName("max_radius"), c.max_radius);
  node->get_parameter(getFullName("peer_exclusion"), c.peer_exclusion);
  node->get_parameter(getFullName("min_age"), c.min_age);
  node->get_parameter(getFullName("track_timeout"), c.track_timeout);
  node->get_parameter(getFullName("max_extrapolation"), c.max_extrapolation);
  node->get_parameter(getFullName("static_match_distance"), c.static_match_distance);
  node->get_parameter(getFullName("hold_time"), c.hold_time);
  node->get_parameter(getFullName("static_layer"), static_layer_name_);
  node->get_parameter(getFullName("static_map_frame"), static_map_frame_);
  if (robot_id_.empty()) {
    robot_id_ = robotIdFromNamespace(node->get_namespace());
  }
  if (!obstacles_topic.empty() && obstacles_topic.front() != '/') {
    obstacles_topic = (robot_id_.empty() ? "/" : "/" + robot_id_ + "/") + obstacles_topic;
  }
  selector_ = PeopleSelector(c);
  // 다른 로봇 자리: FleetPeerLayer와 같은 외삽 (상태 2 Hz, 2 s 넘게 소식 없으면 뺀다)
  peers_ = PeerTracker(PeerTracker::Config{});

  // 추적 노드가 RELIABLE depth 10으로 낸다 (amr_tracking tracking_node.py)
  obstacles_sub_ = node->create_subscription<amr_msgs::msg::TrackedObstacleArray>(
    obstacles_topic, rclcpp::QoS(10).reliable(),
    std::bind(&PeopleLayer::onObstacles, this, std::placeholders::_1));
  states_sub_ = node->create_subscription<amr_msgs::msg::RobotState>(
    states_topic, rclcpp::QoS(10).reliable(),
    std::bind(&PeopleLayer::onState, this, std::placeholders::_1));
  current_ = true;
  RCLCPP_INFO(
    node->get_logger(),
    "PeopleLayer: %s 구독 (몸 %.2f + 개인 공간 %.2f m LETHAL, 경사 %.2f m, 예측 %.1f s, 로봇 자리 %.2f m 안 제외, "
    "정적 지도 %s %.2f m 안 제외, enabled %d)",
    obstacles_topic.c_str(), c.body_radius, c.personal_space, c.ramp_width, c.predict_time, c.peer_exclusion,
    static_layer_name_.c_str(), c.static_match_distance, enabled_);
}

void PeopleLayer::onObstacles(amr_msgs::msg::TrackedObstacleArray::ConstSharedPtr msg)
{
  std::vector<int32_t> ids;
  ids.reserve(msg->obstacles.size());
  for (const auto & o : msg->obstacles) {
    ids.push_back(o.track_id);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  selector_.update(rclcpp::Time(msg->header.stamp).seconds(), ids);
  last_msg_ = msg;
}

void PeopleLayer::onState(amr_msgs::msg::RobotState::ConstSharedPtr msg)
{
  if (msg->robot_id == robot_id_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  peer_frame_ = msg->header.frame_id;
  peers_.update(
    msg->robot_id, rclcpp::Time(msg->header.stamp).seconds(), msg->pose.position.x,
    msg->pose.position.y, tf2::getYaw(msg->pose.orientation));
}

bool PeopleLayer::lookupPlanar(
  const std::string & target, const std::string & source, double & tx, double & ty, double & tyaw)
{
  if (target == source) {
    tx = ty = tyaw = 0.0;
    return true;
  }
  try {
    const auto tf_msg = tf_->lookupTransform(target, source, tf2::TimePointZero);
    tx = tf_msg.transform.translation.x;
    ty = tf_msg.transform.translation.y;
    tyaw = tf2::getYaw(tf_msg.transform.rotation);
    return true;
  } catch (const tf2::TransformException & e) {
    auto node = node_.lock();
    if (node) {
      RCLCPP_WARN_THROTTLE(
        node->get_logger(), *node->get_clock(), 10000, "PeopleLayer: %s -> %s TF 없음: %s",
        source.c_str(), target.c_str(), e.what());
    }
    return false;
  }
}

std::shared_ptr<nav2_costmap_2d::CostmapLayer> PeopleLayer::findStaticLayer()
{
  if (!static_layer_searched_) {
    static_layer_searched_ = true;
    for (const auto & plugin : *layered_costmap_->getPlugins()) {
      if (plugin->getName() == static_layer_name_) {
        static_layer_ = std::dynamic_pointer_cast<nav2_costmap_2d::CostmapLayer>(plugin);
      }
    }
    auto node = node_.lock();
    if (node && static_layer_.expired()) {
      RCLCPP_WARN(
        node->get_logger(), "PeopleLayer: 정적 지도 층 '%s'가 없다 - 가구·벽 조각 트랙을 거르지 못한다",
        static_layer_name_.c_str());
    }
  }
  return static_layer_.lock();
}

void PeopleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  shapes_.clear();
  auto node = node_.lock();
  if (has_last_bounds_) {
    *min_x = std::min(*min_x, last_min_x_);
    *min_y = std::min(*min_y, last_min_y_);
    *max_x = std::max(*max_x, last_max_x_);
    *max_y = std::max(*max_y, last_max_y_);
    has_last_bounds_ = false;
  }
  if (!enabled_ || !node) {
    return;
  }
  const double now = node->now().seconds();

  amr_msgs::msg::TrackedObstacleArray::ConstSharedPtr msg;
  std::vector<PeerPose> peer_poses;
  std::string peer_frame;
  PeopleSelector selector;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    msg = last_msg_;
    peer_poses = peers_.predict(now);
    peer_frame = peer_frame_;
    selector = selector_;
  }
  if (!msg || selector.stale(now)) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), 30000,
      "PeopleLayer: 추적 트랙이 없거나 %.1f s 넘게 오래됨 - 사람을 그리지 않는다", selector.config().track_timeout);
    return;
  }
  if (msg->obstacles.empty()) {
    return;
  }

  const std::string costmap_frame = layered_costmap_->getGlobalFrameID();
  double tx = 0.0;
  double ty = 0.0;
  double tyaw = 0.0;
  if (!lookupPlanar(costmap_frame, msg->header.frame_id, tx, ty, tyaw)) {
    return;
  }
  const double c = std::cos(tyaw);
  const double s = std::sin(tyaw);
  std::vector<PersonTrack> tracks;
  tracks.reserve(msg->obstacles.size());
  for (const auto & o : msg->obstacles) {
    PersonTrack t;
    const double x = o.pose.pose.position.x;
    const double y = o.pose.pose.position.y;
    const double vx = o.twist.twist.linear.x;
    const double vy = o.twist.twist.linear.y;
    t.id = o.track_id;
    t.x = tx + c * x - s * y;
    t.y = ty + s * x + c * y;
    t.vx = c * vx - s * vy;
    t.vy = s * vx + c * vy;
    t.radius = o.radius;
    t.dynamic = o.is_dynamic;
    t.class_name = o.class_name;
    tracks.push_back(t);
  }

  std::vector<Point2> peers;
  if (!peer_poses.empty() && !peer_frame.empty()) {
    double px = 0.0;
    double py = 0.0;
    double pyaw = 0.0;
    if (lookupPlanar(costmap_frame, peer_frame, px, py, pyaw)) {
      const double pc = std::cos(pyaw);
      const double ps = std::sin(pyaw);
      for (const auto & p : peer_poses) {
        peers.push_back(Point2{px + pc * p.x - ps * p.y, py + ps * p.x + pc * p.y});
      }
    }
  }

  // 정적 지도(맵 좌표계 격자)에서 트랙 중심 static_match_distance 안에 LETHAL이 있는지
  PeopleSelector::StaticCheck on_static;
  auto static_layer = findStaticLayer();
  double mx0 = 0.0;
  double my0 = 0.0;
  double myaw = 0.0;
  if (static_layer && lookupPlanar(static_map_frame_, costmap_frame, mx0, my0, myaw)) {
    const double mc = std::cos(myaw);
    const double ms = std::sin(myaw);
    const double reach = selector.config().static_match_distance;
    nav2_costmap_2d::Costmap2D * grid = static_layer.get();
    on_static = [grid, mx0, my0, mc, ms, reach](double x, double y) {
        const double wx = mx0 + mc * x - ms * y;
        const double wy = my0 + ms * x + mc * y;
        std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
        const double res = grid->getResolution();
        const int n = static_cast<int>(std::ceil(reach / res));
        int ci = 0;
        int cj = 0;
        // 지도 밖 칸은 아래 범위 자르기로 빠진다 (지도 밖 트랙은 사람으로 둔다)
        grid->worldToMapNoBounds(wx, wy, ci, cj);
        const int sx = static_cast<int>(grid->getSizeInCellsX());
        const int sy = static_cast<int>(grid->getSizeInCellsY());
        for (int j = std::max(cj - n, 0); j <= std::min(cj + n, sy - 1); ++j) {
          for (int i = std::max(ci - n, 0); i <= std::min(ci + n, sx - 1); ++i) {
            if (grid->getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {
              continue;
            }
            double cx = 0.0;
            double cy = 0.0;
            grid->mapToWorld(i, j, cx, cy);
            // 칸 중심 거리 - 반 칸(칸 가장자리까지)
            if (std::hypot(cx - wx, cy - wy) - 0.5 * res <= reach) {
              return true;
            }
          }
        }
        return false;
      };
  }

  shapes_ = selector.select(now, tracks, peers, on_static);
  {
    // 그린 트랙을 원본 선택기에 기억시킨다 (다음 주기 유지). 그새 새 메시지가 와도 그 시각 기준으로 센다
    std::lock_guard<std::mutex> lock(mutex_);
    selector_.rememberDrawn(shapes_);
  }
  if (shapes_.empty()) {
    return;
  }
  // 내 몸(costmap footprint, 패딩 포함)과 core가 이미 겹친 사람은 soft
  std::vector<Point2> own;
  const double rc = std::cos(robot_yaw);
  const double rs = std::sin(robot_yaw);
  for (const auto & pt : getFootprint()) {
    own.push_back(Point2{robot_x + rc * pt.x - rs * pt.y, robot_y + rs * pt.x + rc * pt.y});
  }
  markSoft(shapes_, own);

  double bmin_x = std::numeric_limits<double>::max();
  double bmin_y = std::numeric_limits<double>::max();
  double bmax_x = std::numeric_limits<double>::lowest();
  double bmax_y = std::numeric_limits<double>::lowest();
  shapeBounds(shapes_, selector.config().ramp_width, bmin_x, bmin_y, bmax_x, bmax_y);
  *min_x = std::min(*min_x, bmin_x);
  *min_y = std::min(*min_y, bmin_y);
  *max_x = std::max(*max_x, bmax_x);
  *max_y = std::max(*max_y, bmax_y);
  has_last_bounds_ = true;
  last_min_x_ = bmin_x;
  last_min_y_ = bmin_y;
  last_max_x_ = bmax_x;
  last_max_y_ = bmax_y;
  RCLCPP_DEBUG(node->get_logger(), "PeopleLayer: 트랙 %zu개 중 사람 %zu명", tracks.size(), shapes_.size());
}

void PeopleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || shapes_.empty()) {
    return;
  }
  paintPeople(master_grid, shapes_, selector_.config().ramp_width, min_i, min_j, max_i, max_j);
}

}  // namespace amr_nav2_plugins

PLUGINLIB_EXPORT_CLASS(amr_nav2_plugins::PeopleLayer, nav2_costmap_2d::Layer)
