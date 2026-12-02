// LaneCostLayer (식당 길 비용 층): 마스크 읽기·좌표·max 결합·lethal 안 씀, 그리고 LayeredCostmap 안에서 실제로 얹히는지.
// 저장소의 식당 마스크(amr_bringup lanes/restaurant_lane_mask.yaml)도 읽어 본다.

#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "amr_nav2_plugins/lane_cost_layer.hpp"
#include "amr_nav2_plugins/lane_mask.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

using amr_nav2_plugins::LaneCostLayer;
using amr_nav2_plugins::LaneMask;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

namespace
{

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
[[maybe_unused]] const auto * const kEnv = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

std::string tempDir()
{
  char tmpl[] = "/tmp/lane_mask_testXXXXXX";
  const char * dir = mkdtemp(tmpl);
  return dir ? std::string(dir) : std::string("/tmp");
}

// 3 x 2 마스크: 위 행(y 큰 쪽) [10 20 30], 아래 행 [40 50 254]. 원점 (1.0, 2.0), 칸 0.5 m
std::string writeSmallMask(const std::string & dir, const std::string & mode = "raw")
{
  const std::string pgm = dir + "/m.pgm";
  {
    std::ofstream out(pgm, std::ios::binary);
    out << "P5\n# 생성물: 손으로 고치지 않는다\n3 2\n# 주석 하나 더\n255\n";
    const unsigned char px[6] = {10, 20, 30, 40, 50, 254};
    out.write(reinterpret_cast<const char *>(px), 6);
  }
  const std::string yaml = dir + "/m.yaml";
  std::ofstream out(yaml);
  out << "# 머리말\nimage: m.pgm\nmode: " << mode << "\nresolution: 0.5\norigin: [1.0, 2.0, 0.0]\nnegate: 0\n";
  return yaml;
}

}  // namespace

TEST(LaneMaskTest, ReadsPgmWithCommentsBottomRowFirst)
{
  LaneMask mask;
  std::string error;
  ASSERT_TRUE(mask.load(writeSmallMask(tempDir()), error)) << error;
  EXPECT_EQ(mask.width(), 3u);
  EXPECT_EQ(mask.height(), 2u);
  std::uint8_t c = 0;
  // 아래 행(y 2.0~2.5)이 PGM 둘째 줄
  ASSERT_TRUE(mask.costAt(1.1, 2.1, c));
  EXPECT_EQ(c, 40);
  ASSERT_TRUE(mask.costAt(2.4, 2.4, c));
  EXPECT_EQ(c, 254);
  ASSERT_TRUE(mask.costAt(1.6, 2.9, c));
  EXPECT_EQ(c, 20);
  EXPECT_FALSE(mask.costAt(0.9, 2.1, c));
  EXPECT_FALSE(mask.costAt(1.1, 3.01, c));
  EXPECT_EQ(mask.maxValue(), 254);
}

TEST(LaneMaskTest, RejectsNonRawModeAndMissingFiles)
{
  LaneMask mask;
  std::string error;
  EXPECT_FALSE(mask.load(writeSmallMask(tempDir(), "trinary"), error));
  EXPECT_NE(error.find("raw"), std::string::npos);
  EXPECT_FALSE(mask.load("/nonexistent/lane_mask.yaml", error));
  EXPECT_TRUE(mask.empty());
}

TEST(LaneMaskTest, ApplyIsMaxKeepsLethalAndUnknownAndNeverWritesLethal)
{
  nav2_costmap_2d::Costmap2D master(4, 1, 0.05, 0.0, 0.0, 0);
  master.setCost(0, 0, 0);
  master.setCost(1, 0, 100);
  master.setCost(2, 0, LETHAL_OBSTACLE);
  master.setCost(3, 0, NO_INFORMATION);
  // 마스크 값이 254(lethal)여도 252까지만 얹는다
  const std::vector<std::uint8_t> aligned = {254, 40, 40, 252};
  amr_nav2_plugins::applyLaneCost(aligned, master, 0, 0, 4, 1);
  EXPECT_EQ(master.getCost(0, 0), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1);
  EXPECT_EQ(master.getCost(1, 0), 100);  // max: 원래가 더 크면 그대로
  EXPECT_EQ(master.getCost(2, 0), LETHAL_OBSTACLE);
  EXPECT_EQ(master.getCost(3, 0), NO_INFORMATION);
  // bounds 밖은 건드리지 않는다
  nav2_costmap_2d::Costmap2D other(4, 1, 0.05, 0.0, 0.0, 0);
  amr_nav2_plugins::applyLaneCost({40, 40, 40, 40}, other, 1, 0, 3, 1);
  EXPECT_EQ(other.getCost(0, 0), 0);
  EXPECT_EQ(other.getCost(1, 0), 40);
  EXPECT_EQ(other.getCost(3, 0), 0);
}

TEST(LaneMaskTest, AlignsToCostmapWithDifferentResolutionByCellCenter)
{
  LaneMask mask;
  std::string error;
  ASSERT_TRUE(mask.load(writeSmallMask(tempDir()), error)) << error;
  // 0.25 m 칸, 원점 (0.5, 2.0): 칸 0~1은 마스크 밖(x < 1.0), 칸 2·3은 마스크 첫 열
  nav2_costmap_2d::Costmap2D master(8, 4, 0.25, 0.5, 2.0, 0);
  const auto aligned = mask.alignTo(master);
  ASSERT_EQ(aligned.size(), 32u);
  EXPECT_EQ(aligned[0], 0);
  EXPECT_EQ(aligned[2], 40);
  EXPECT_EQ(aligned[3], 40);
  EXPECT_EQ(aligned[4], 50);
  EXPECT_EQ(aligned[3 * 8 + 2], 10);
}

TEST(LaneMaskTest, RestaurantMaskHasNoLethalAndLaneIsFree)
{
  LaneMask mask;
  std::string error;
  ASSERT_TRUE(mask.load(RESTAURANT_LANE_MASK_YAML, error)) << error;
  // 경로 지도(restaurant_gt)와 같은 격자
  EXPECT_EQ(mask.width(), 500u);
  EXPECT_EQ(mask.height(), 340u);
  EXPECT_DOUBLE_EQ(mask.resolution(), 0.05);
  EXPECT_DOUBLE_EQ(mask.originX(), -12.5);
  EXPECT_DOUBLE_EQ(mask.originY(), -8.5);
  EXPECT_LT(mask.maxValue(), nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  std::uint8_t c = 255;
  // 1·2열 사이 세로 통로 가운데 (길 col_12)
  ASSERT_TRUE(mask.costAt(-7.275, -1.0, c));
  EXPECT_EQ(c, 0);
  // 남쪽 통로 길에서 0.5 m (관 안): 길 밖 비용
  ASSERT_TRUE(mask.costAt(-9.5, -6.1, c));
  EXPECT_GT(c, 0);
  EXPECT_LT(c, 100);
  // 남서쪽 빈 바닥 (길에서 1.2 m, 관 반폭 0.8 밖): narrow 252 - NavFn이 관 밖으로 경로를 내지 않는다
  ASSERT_TRUE(mask.costAt(-9.5, -6.8, c));
  EXPECT_EQ(c, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1);
}

TEST(LaneCostLayerTest, ResolvesPackagePaths)
{
  EXPECT_EQ(LaneCostLayer::resolvePath("/abs/mask.yaml"), "/abs/mask.yaml");
  EXPECT_THROW(LaneCostLayer::resolvePath("package://amr_nav2_plugins"), std::runtime_error);
  EXPECT_ANY_THROW(LaneCostLayer::resolvePath("package://no_such_package_xyz/lanes/m.yaml"));
}

TEST(LaneCostLayerTest, AddsMaskToLayeredCostmapWithMax)
{
  auto node = std::make_shared<nav2_util::LifecycleNode>("lane_cost_layer_test");
  node->declare_parameter("lane.enabled", rclcpp::ParameterValue(true));
  node->declare_parameter("lane.mask_yaml", rclcpp::ParameterValue(std::string(RESTAURANT_LANE_MASK_YAML)));
  // track_unknown false: 빈 칸 0에서 시작 (true면 NO_INFORMATION이라 층이 건드리지 않는다)
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  layers.resizeMap(500, 340, 0.05, -12.5, -8.5);
  tf2_ros::Buffer tf(node->get_clock());
  auto layer = std::make_shared<LaneCostLayer>();
  layer->initialize(&layers, "lane", &tf, node, nullptr);
  ASSERT_TRUE(layer->isEnabled());
  layers.addPlugin(layer);
  layers.updateMap(0.0, 0.0, 0.0);
  auto * master = layers.getCostmap();
  LaneMask mask;
  std::string error;
  ASSERT_TRUE(mask.load(RESTAURANT_LANE_MASK_YAML, error)) << error;
  // 빈 costmap(0) 위라 결과 = 마스크 그대로
  for (const auto & p : std::vector<std::pair<double, double>>{{-7.275, -1.0}, {-9.5, -6.8}, {7.95, 1.6}}) {
    unsigned int mx = 0, my = 0;
    ASSERT_TRUE(master->worldToMap(p.first, p.second, mx, my));
    std::uint8_t expected = 0;
    ASSERT_TRUE(mask.costAt(p.first, p.second, expected));
    EXPECT_EQ(master->getCost(mx, my), expected) << p.first << ", " << p.second;
  }
}

TEST(LaneCostLayerTest, MissingMaskFailsConfigureByDefault)
{
  // 조용히 길 지도 없이 돌지 않는다 (설계 허점 2)
  auto node = std::make_shared<nav2_util::LifecycleNode>("lane_cost_layer_required");
  node->declare_parameter("lane.mask_yaml", rclcpp::ParameterValue(std::string("/nonexistent/m.yaml")));
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  layers.resizeMap(10, 10, 0.05, 0.0, 0.0);
  tf2_ros::Buffer tf(node->get_clock());
  auto layer = std::make_shared<LaneCostLayer>();
  EXPECT_THROW(layer->initialize(&layers, "lane", &tf, node, nullptr), std::runtime_error);
}

TEST(LaneCostLayerTest, MissingMaskDisablesLayerWhenNotRequired)
{
  auto node = std::make_shared<nav2_util::LifecycleNode>("lane_cost_layer_missing");
  node->declare_parameter("lane.mask_yaml", rclcpp::ParameterValue(std::string("/nonexistent/m.yaml")));
  node->declare_parameter("lane.required", rclcpp::ParameterValue(false));
  nav2_costmap_2d::LayeredCostmap layers("map", false, false);
  layers.resizeMap(10, 10, 0.05, 0.0, 0.0);
  tf2_ros::Buffer tf(node->get_clock());
  auto layer = std::make_shared<LaneCostLayer>();
  ASSERT_NO_THROW(layer->initialize(&layers, "lane", &tf, node, nullptr));
  EXPECT_FALSE(layer->isEnabled());
  layers.addPlugin(layer);
  layers.updateMap(0.0, 0.0, 0.0);
  EXPECT_EQ(layers.getCostmap()->getCost(5, 5), 0);
}
