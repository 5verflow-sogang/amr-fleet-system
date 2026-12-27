#include "amr_nav2_plugins/lane_cost_layer.hpp"

#include <algorithm>
#include <stdexcept>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr_nav2_plugins
{

std::string LaneCostLayer::resolvePath(const std::string & path)
{
  const std::string scheme = "package://";
  if (path.rfind(scheme, 0) != 0) {
    return path;
  }
  const auto rest = path.substr(scheme.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos) {
    throw std::runtime_error("package:// 경로에 패키지 안 파일이 없다: " + path);
  }
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) + rest.substr(slash);
}

void LaneCostLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("LaneCostLayer: costmap 노드가 없다");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("mask_yaml", rclcpp::ParameterValue(std::string("")));
  // true(기본)면 마스크를 못 읽을 때 costmap 설정을 실패시킨다. 12/3까지는 ERROR 로그만 남기고 길 비용 없이 돌아
  // 측정·시연이 길 지도 없는 주행을 모르고 쟀다 (설계 허점 2). false면 옛 동작(층만 끔)
  declareParameter("required", rclcpp::ParameterValue(true));
  node->get_parameter(getFullName("enabled"), enabled_);
  bool required = true;
  node->get_parameter(getFullName("required"), required);
  node->get_parameter(getFullName("mask_yaml"), mask_path_);
  current_ = true;
  if (!enabled_) {
    RCLCPP_INFO(node->get_logger(), "LaneCostLayer %s: 꺼짐", name_.c_str());
    return;
  }
  // 마스크가 없거나 틀리면: required면 설정 실패(조용히 길 없이 돌지 않게), 아니면 층만 끈다
  std::string error;
  std::string resolved;
  try {
    resolved = resolvePath(mask_path_);
  } catch (const std::exception & e) {
    error = e.what();
  }
  if (resolved.empty() || !mask_.load(resolved, error)) {
    if (required) {
      throw std::runtime_error(
        "LaneCostLayer " + name_ + ": 마스크를 못 읽었다 (" + mask_path_ + "): " + error +
        " - 길 지도 없이 돌지 않는다 (required:=false면 층만 끈다)");
    }
    RCLCPP_ERROR(
      node->get_logger(), "LaneCostLayer %s: 마스크를 못 읽어 길 비용 없이 돈다 (%s): %s", name_.c_str(),
      mask_path_.c_str(), error.c_str());
    enabled_ = false;
    return;
  }
  RCLCPP_INFO(
    node->get_logger(), "LaneCostLayer %s: %s (%u x %u, %.3f m, 최댓값 %u)", name_.c_str(), resolved.c_str(),
    mask_.width(), mask_.height(), mask_.resolution(), static_cast<unsigned>(mask_.maxValue()));
}

void LaneCostLayer::matchSize()
{
  aligned_.clear();
  need_full_bounds_ = true;
}

void LaneCostLayer::realign(const nav2_costmap_2d::Costmap2D & master)
{
  aligned_ = mask_.alignTo(master);
  aligned_x_ = master.getSizeInCellsX();
  aligned_y_ = master.getSizeInCellsY();
  aligned_res_ = master.getResolution();
  aligned_ox_ = master.getOriginX();
  aligned_oy_ = master.getOriginY();
}

void LaneCostLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_ || mask_.empty() || !need_full_bounds_) {
    return;
  }
  // 마스크 범위 전체 (전역 costmap은 지도 크기라 이 범위가 지도와 같다)
  *min_x = std::min(*min_x, mask_.originX());
  *min_y = std::min(*min_y, mask_.originY());
  *max_x = std::max(*max_x, mask_.originX() + mask_.width() * mask_.resolution());
  *max_y = std::max(*max_y, mask_.originY() + mask_.height() * mask_.resolution());
  need_full_bounds_ = false;
}

void LaneCostLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || mask_.empty()) {
    return;
  }
  if (aligned_.empty() || aligned_x_ != master_grid.getSizeInCellsX() ||
    aligned_y_ != master_grid.getSizeInCellsY() || aligned_res_ != master_grid.getResolution() ||
    aligned_ox_ != master_grid.getOriginX() || aligned_oy_ != master_grid.getOriginY())
  {
    realign(master_grid);
  }
  applyLaneCost(aligned_, master_grid, min_i, min_j, max_i, max_j);
}

}  // namespace amr_nav2_plugins

PLUGINLIB_EXPORT_CLASS(amr_nav2_plugins::LaneCostLayer, nav2_costmap_2d::Layer)
