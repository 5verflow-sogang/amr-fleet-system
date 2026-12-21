#include <gtest/gtest.h>

#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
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

TEST(LaneCostLayerPluginTest, LoadableAsCostmapLayer)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::LaneCostLayer"));

  std::shared_ptr<nav2_costmap_2d::Layer> layer;
  ASSERT_NO_THROW(layer = loader.createSharedInstance("amr_nav2_plugins::LaneCostLayer"));
  EXPECT_NE(layer, nullptr);
}

TEST(PeopleLayerPluginTest, LoadableAsCostmapLayer)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");

  ASSERT_TRUE(loader.isClassAvailable("amr_nav2_plugins::PeopleLayer"));

  std::shared_ptr<nav2_costmap_2d::Layer> layer;
  ASSERT_NO_THROW(layer = loader.createSharedInstance("amr_nav2_plugins::PeopleLayer"));
  EXPECT_NE(layer, nullptr);
}

TEST(SafetyBandCriticPluginTest, LoadableAsMppiCritic)
{
  // MPPI critic 관리자와 같은 로더(기준 패키지 nav2_mppi_controller)·같은 이름 규칙("mppi::critics::" + critics 목록 이름)
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader(
    "nav2_mppi_controller", "mppi::critics::CriticFunction");

  ASSERT_TRUE(loader.isClassAvailable("mppi::critics::SafetyBandCritic"));

  std::unique_ptr<mppi::critics::CriticFunction> critic;
  ASSERT_NO_THROW(
    critic.reset(loader.createUnmanagedInstance("mppi::critics::SafetyBandCritic")));
  EXPECT_NE(critic, nullptr);
}
