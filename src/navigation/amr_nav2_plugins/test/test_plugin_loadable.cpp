#include <gtest/gtest.h>

#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "pluginlib/class_loader.hpp"

// configure()는 호출하지 않는다(실제 LifecycleNode·Costmap2DROS가 필요해서 무겁다).
// 여기서는 plugins.xml 내보내기 + CMake 라이브러리 이름이 맞아서 pluginlib이
// 클래스를 찾고 기본 생성자로 만들 수 있는지만 확인한다.
TEST(DwaControllerPluginTest, LoadableAsNav2CoreController)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader(
    "nav2_core", "nav2_core::Controller");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::DwaController"));

  std::shared_ptr<nav2_core::Controller> controller;
  ASSERT_NO_THROW(controller = loader.createSharedInstance("amr_nav2_plugins::DwaController"));
  EXPECT_NE(controller, nullptr);
}

TEST(EscapeShimControllerPluginTest, LoadableAsNav2CoreController)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader(
    "nav2_core", "nav2_core::Controller");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::EscapeShimController"));

  std::shared_ptr<nav2_core::Controller> controller;
  ASSERT_NO_THROW(controller = loader.createSharedInstance("amr_nav2_plugins::EscapeShimController"));
  EXPECT_NE(controller, nullptr);
}

TEST(AStarGlobalPlannerPluginTest, LoadableAsNav2CoreGlobalPlanner)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::AStarGlobalPlanner"));

  std::shared_ptr<nav2_core::GlobalPlanner> planner;
  ASSERT_NO_THROW(planner = loader.createSharedInstance("amr_nav2_plugins::AStarGlobalPlanner"));
  EXPECT_NE(planner, nullptr);
}

TEST(EscapeGlobalPlannerPluginTest, LoadableAsNav2CoreGlobalPlanner)
{
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader(
    "nav2_core", "nav2_core::GlobalPlanner");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::EscapeGlobalPlanner"));
  // 감쌀 기본 inner(NavFn)도 같은 로더로 찾을 수 있어야 한다
  ASSERT_TRUE(loader.isClassAvailable("nav2_navfn_planner/NavfnPlanner"));

  std::shared_ptr<nav2_core::GlobalPlanner> planner;
  ASSERT_NO_THROW(planner = loader.createSharedInstance("amr_nav2_plugins::EscapeGlobalPlanner"));
  EXPECT_NE(planner, nullptr);
}

TEST(FleetPeerLayerPluginTest, LoadableAsCostmapLayer)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::FleetPeerLayer"));

  std::shared_ptr<nav2_costmap_2d::Layer> layer;
  ASSERT_NO_THROW(layer = loader.createSharedInstance("amr_nav2_plugins::FleetPeerLayer"));
  EXPECT_NE(layer, nullptr);
}
