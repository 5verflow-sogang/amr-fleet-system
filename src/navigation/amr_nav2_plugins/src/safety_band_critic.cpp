#include "amr_nav2_plugins/safety_band_critic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <unordered_set>
#include <utility>

#include "tf2/exceptions.h"
#include "tf2/time.h"

// Humble nav2_mppi_controller는 xtensor를 xsimd로 빌드했다(xt::xtensor 할당자 = xsimd::aligned_allocator<float, 32>).
// CriticData 안 텐서를 같은 타입으로 읽어야 하므로 CMake가 xtensor::use_xsimd를 링크한다. 빠지면 여기서 멈춘다.
static_assert(XTENSOR_DEFAULT_ALIGNMENT == 32, "nav2_mppi_controller(Humble)와 같은 xtensor 정렬(xsimd 32)로 빌드해야 한다");

namespace mppi::critics
{

namespace sb = amr_nav2_plugins::safety_band;

namespace
{
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

void SafetyBandCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 100.0);
  // 안전 노드와 같은 판정 값 (amr_safety safety.yaml·safety_restaurant.yaml). 식당은 nav2_profile.py 기준 원본이 넣는다
  getParam(reaction_time_, "reaction_time", 0.3);
  getParam(decel_, "decel", 1.0);
  getParam(stop_margin_, "stop_margin", 0.05);
  getParam(band_minimum_, "band_minimum", 0.05);
  getParam(extra_margin_, "extra_margin", 0.03);
  getParam(side_margin_, "side_margin", 0.05);
  getParam(horizon_min_, "horizon_min", 0.5);
  getParam(hazard_dt_, "hazard_dt", 0.05);
  getParam(half_length_, "half_length", 0.2825);
  getParam(half_width_, "half_width", 0.2685);
  // 평활기가 MPPI 명령을 줄이는 회전 가속 (선 가속은 decel과 같은 a)
  getParam(angular_accel_, "angular_accel", 3.2);
  getParam(check_steps_, "check_steps", 3);
  getParam(step_stride_, "step_stride", 3);
  getParam(scan_topic_, "scan_topic", std::string("scan"));
  getParam(scan_timeout_, "scan_timeout", 0.5);
  getParam(point_cell_, "point_cell", 0.02);
  getParam(max_point_range_, "max_point_range", 2.5);

  auto node = parent_.lock();
  clock_ = node->get_clock();
  // controller_server 노드 이름공간(로봇별) 아래 상대 토픽 - 안전 노드와 같은 scan
  sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {onScan(msg);});
  RCLCPP_INFO(
    logger_, "SafetyBandCritic: %s 점으로 안전 노드 앞 띠(t %.2f s·a %.2f·s %.2f + 여유 %.2f m)·옆 %.2f m, "
    "앞 %d 스텝(간격 %d), 가중치 %.1f", scan_topic_.c_str(), reaction_time_, decel_, stop_margin_,
    extra_margin_, side_margin_, check_steps_, step_stride_, weight_);
}

void SafetyBandCritic::onScan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  // 받을 때 costmap 전역 좌표(odom)로 옮겨 둔다: score() 때는 로봇이 그 사이 움직였어도 지금 자세로 다시 몸 좌표를 만든다
  const std::string global = costmap_ros_->getGlobalFrameID();
  geometry_msgs::msg::TransformStamped tf;
  auto buffer = costmap_ros_->getTfBuffer();
  try {
    tf = buffer->lookupTransform(global, msg->header.frame_id, tf2_ros::fromMsg(msg->header.stamp));
  } catch (const tf2::TransformException &) {
    try {
      tf = buffer->lookupTransform(global, msg->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "SafetyBandCritic: scan TF 없음: %s", e.what());
      return;
    }
  }
  const double tx = tf.transform.translation.x;
  const double ty = tf.transform.translation.y;
  const double yaw = yawOf(tf.transform.rotation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);

  auto cloud = std::make_shared<Cloud>();
  cloud->stamp = rclcpp::Time(msg->header.stamp, clock_->get_clock_type());
  cloud->points.reserve(msg->ranges.size());
  // 2 cm 칸마다 한 점: 몸 근처 빔 간격은 0.5°에서 0.5 m 앞 4 mm라 겹친다. 버린 점은 남긴 점에서 칸 대각선(2.8 cm) 안이고,
  // critic 띠는 안전 노드보다 extra_margin(0.03 m)만큼 넓어 그 차이를 덮는다
  std::unordered_set<std::int64_t> cells;
  cells.reserve(msg->ranges.size());
  const double cell = point_cell_ > 0.0 ? point_cell_ : 0.0;
  for (std::size_t i = 0; i < msg->ranges.size(); ++i) {
    const double r = msg->ranges[i];
    // 안전 노드(gate.scan_body_points)와 같이 range_min 미만·range_max 초과·NaN·inf 빔은 뺀다.
    // max_point_range 밖은 어떤 명령으로도 앞 스텝 안에 닿지 않는다 (vx_max 0.8·wz_max 1.5에서 닿는 끝 약 2.1 m + 외접)
    if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max || r > max_point_range_) {
      continue;
    }
    const double a = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
    const double lx = r * std::cos(a);
    const double ly = r * std::sin(a);
    const double gx = tx + c * lx - s * ly;
    const double gy = ty + s * lx + c * ly;
    if (cell > 0.0) {
      const auto ix = static_cast<std::int64_t>(std::floor(gx / cell));
      const auto iy = static_cast<std::int64_t>(std::floor(gy / cell));
      if (!cells.insert((ix << 32) ^ (iy & 0xffffffffLL)).second) {
        continue;
      }
    }
    cloud->points.push_back({gx, gy});
  }
  std::lock_guard<std::mutex> lock(mutex_);
  cloud_ = std::move(cloud);
}

void SafetyBandCritic::score(CriticData & data)
{
  if (!enabled_) {
    return;
  }
  std::shared_ptr<const Cloud> cloud;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cloud = cloud_;
  }
  if (!cloud || cloud->points.empty()) {
    return;
  }
  // scan이 끊기면 안전 노드가 따로 세운다 (센서 고장). 낡은 점으로 비용을 매기지 않는다
  try {
    if ((clock_->now() - cloud->stamp).seconds() > scan_timeout_) {
      return;
    }
  } catch (const std::runtime_error &) {
    return;  // 시간 소스가 다르면 (시뮬 시작 직후) 이번 주기는 건너뛴다
  }

  // 지금 로봇 몸 좌표로 옮기고 차체 거리 오름차순 정렬 (pathBlocked가 가까운 점부터 보고 닿을 수 없는 거리에서 끊는다)
  const auto & pose = data.state.pose.pose;
  const double x0 = pose.position.x;
  const double y0 = pose.position.y;
  const double yaw0 = yawOf(pose.orientation);
  const double c0 = std::cos(yaw0);
  const double s0 = std::sin(yaw0);
  const std::size_t n = cloud->points.size();
  std::vector<sb::Point> body(n);
  std::vector<double> near(n);
  for (std::size_t j = 0; j < n; ++j) {
    const double ex = cloud->points[j].x - x0;
    const double ey = cloud->points[j].y - y0;
    body[j] = {c0 * ex + s0 * ey, -s0 * ex + c0 * ey};
    near[j] = sb::footprintClearance(body[j].x, body[j].y, half_length_, half_width_);
  }
  std::vector<std::size_t> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {return near[a] < near[b];});
  std::vector<sb::Point> points(n);
  std::vector<double> now(n);
  for (std::size_t j = 0; j < n; ++j) {
    points[j] = body[order[j]];
    now[j] = near[order[j]];
  }

  const auto & st = data.state;
  const auto & traj = data.trajectories;
  const std::size_t batch = data.costs.shape(0);
  const std::size_t steps = st.cvx.shape(1);
  const double dt = data.model_dt;
  const int stride = std::max(step_stride_, 1);
  sb::HazardRule rule{half_length_, half_width_, 0.0, side_margin_, true};

  for (std::size_t i = 0; i < batch; ++i) {
    int blocked = 0;
    for (int j = 0; j < check_steps_; ++j) {
      // 스텝 k (시각 k·dt): 로봇은 자세 P_k(k = 0이면 지금, 아니면 궤적 k−1번 점)에 있고, 직전 속도 vx[k]
      // (MPPI DiffDrive: vx[0] = 지금 속도, vx[k] = cvx[k−1])에서 새 명령 cvx[k]를 낸다
      const std::size_t k = static_cast<std::size_t>(j * stride);
      if (k >= steps) {
        break;
      }
      // 안전 노드가 보는 명령 = 평활기를 거친 값. 평활기는 한 주기에 a·dt(회전은 회전 가속·dt)까지만 바꾼다.
      // 감속 명령은 평활기가 덜 줄여 안전 노드가 더 빠른 속도의 띠로 본다 - 그 속도로 판정한다
      const double v_prev = st.vx(i, k);
      const double w_prev = st.wz(i, k);
      const double v = std::clamp(static_cast<double>(st.cvx(i, k)), v_prev - decel_ * dt, v_prev + decel_ * dt);
      const double w = std::clamp(
        static_cast<double>(st.cwz(i, k)), w_prev - angular_accel_ * dt, w_prev + angular_accel_ * dt);
      if (!(std::isfinite(v) && std::isfinite(w))) {
        continue;
      }
      // 안전 노드가 진행 경로로 멈춰 있을 때만 더하는 여유(hysteresis 0.03 m)를 critic은 늘 더한다:
      // 안 더하면 MPPI가 띠 끝까지 다가가고, 안전 노드가 한 번 세우면 여유만큼 넓어진 띠 안에 남아 MPPI는
      // 막힌 명령을 계속 고른다 (조용한 정지가 그대로 남는다)
      rule.front_margin = sb::frontBand(v, reaction_time_, decel_, stop_margin_, band_minimum_) + extra_margin_;
      const sb::Motion motion(v, w, sb::bandHorizon(v, reaction_time_, decel_, horizon_min_), hazard_dt_);
      double dx = 0.0;
      double dy = 0.0;
      double dyaw = 0.0;
      if (k > 0) {
        const double gx = traj.x(i, k - 1) - x0;
        const double gy = traj.y(i, k - 1) - y0;
        dx = c0 * gx + s0 * gy;
        dy = -s0 * gx + c0 * gy;
        dyaw = normalizeAngle(traj.yaws(i, k - 1) - yaw0);
      }
      if (sb::pathBlocked(points, now, motion, rule, dx, dy, dyaw)) {
        ++blocked;
      }
    }
    if (blocked > 0) {
      data.costs(i) += static_cast<float>(std::pow(static_cast<double>(weight_) * blocked, power_));
    }
  }
}

}  // namespace mppi::critics

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(mppi::critics::SafetyBandCritic, mppi::critics::CriticFunction)
