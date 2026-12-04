// 음식 주고받기 규칙 (include/amr_gazebo/handoff.hpp). 사건 순서는 시연 판 accept_demo_rb 2호 첫 작업 그대로
#include <gtest/gtest.h>

#include "amr_gazebo/handoff.hpp"

using namespace amr_gazebo::handoff;

namespace
{
// 카운터 (가운데 4.5, 5.0, 반폭 1.145×0.37, 윗면 0.9) · 식탁 t13 (-2.7, -4.3, 반폭 0.375×0.6, 윗면 0.727)
const std::vector<Surface> kS{{4.5, 5.0, 0.0, 1.145, 0.37, 0.9}, {-2.7, -4.3, 0.0, 0.375, 0.6, 0.727}};
const Pose kAtCounter{4.43, 3.77, 0.0, M_PI / 2};
const Pose kAtTable{-2.56, -2.91, 0.0, -M_PI / 2};
}  // namespace

TEST(Handoff, NearestSpotStaysInsideMargin)
{
  Pose p;
  ASSERT_TRUE(nearest_spot(kS, 4.43, 3.77, p));
  EXPECT_NEAR(p.x, 4.43, 1e-9);
  EXPECT_NEAR(p.y, 5.0 - 0.37 + kMargin, 1e-9);
  EXPECT_NEAR(p.z, 0.905, 1e-9);
  EXPECT_FALSE(nearest_spot({}, 0, 0, p));
}

TEST(Handoff, FullDeliveryCycle)
{
  Plate pl; Pose p;
  pl.on_status("task_s1_0002", 1, "move_to_pickup", 22.1, kAtCounter, kS);
  EXPECT_FALSE(pl.pose(30.0, kAtCounter, p));                  // 아직 없음
  pl.on_status("task_s1_0002", 1, "docking", 38.0, kAtCounter, kS);
  ASSERT_TRUE(pl.pose(38.5, kAtCounter, p));                   // 카운터 위
  EXPECT_NEAR(p.z, 0.905, 1e-9);
  pl.on_status("task_s1_0002", 1, "loading", 39.1, kAtCounter, kS);
  ASSERT_TRUE(pl.pose(40.1, kAtCounter, p));                   // 옮기는 중: 카운터와 쟁반 사이, 들어 올림
  EXPECT_GT(p.z, 0.905 + (1.06 - 0.905) / 2);
  EXPECT_GT(p.y, 3.77); EXPECT_LT(p.y, 4.78);
  pl.on_status("task_s1_0002", 1, "move_to_dropoff", 41.1, kAtCounter, kS);
  ASSERT_TRUE(pl.pose(60.0, kAtTable, p));                     // 쟁반 위 = 로봇을 따라감
  EXPECT_NEAR(p.x, kAtTable.x, 1e-6);
  EXPECT_NEAR(p.y, kAtTable.y + 0.05, 1e-6);
  EXPECT_NEAR(p.z, kTrayZ, 1e-9);
  pl.on_status("task_s1_0002", 1, "docking", 78.2, kAtTable, kS);   // 내리는 쪽 docking은 접시를 안 바꿈
  ASSERT_TRUE(pl.pose(78.5, kAtTable, p));
  EXPECT_NEAR(p.z, kTrayZ, 1e-9);
  pl.on_status("task_s1_0002", 1, "unloading", 79.3, kAtTable, kS);
  pl.on_status("task_s1_0002", 2, "", 81.4, kAtTable, kS);
  ASSERT_TRUE(pl.pose(82.0, kAtTable, p));                     // 식탁 위
  EXPECT_NEAR(p.z, 0.732, 1e-9);
  EXPECT_NEAR(p.y, -4.3 + 0.6 - kMargin, 1e-9);
  EXPECT_TRUE(pl.pose(81.4 + kHoldS - 0.1, kAtTable, p));
  EXPECT_FALSE(pl.pose(81.4 + kHoldS + 0.1, kAtTable, p));     // 머무름 뒤 사라짐
}

TEST(Handoff, RepeatedReportsIgnoredAndLoadingTimesOut)
{
  Plate pl; Pose p;
  pl.on_status("t1", 1, "loading", 10.0, kAtCounter, kS);
  pl.on_status("t1", 1, "loading", 11.5, kAtCounter, kS);      // 같은 보고 반복: 시작 시각 안 바뀜
  ASSERT_TRUE(pl.pose(12.1, kAtCounter, p));                   // 2 s 지나면 move_to_dropoff 전이라도 쟁반
  EXPECT_NEAR(p.z, kTrayZ, 1e-9);
  EXPECT_EQ(pl.where(), Where::kTray);
}

TEST(Handoff, FailedWhileLoadedKeepsPlateOnTray)
{
  Plate pl; Pose p;
  pl.on_status("t1", 1, "loading", 10.0, kAtCounter, kS);
  pl.on_status("t1", 1, "move_to_dropoff", 12.0, kAtCounter, kS);
  pl.on_status("t1", 3, "", 50.0, kAtTable, kS);
  ASSERT_TRUE(pl.pose(60.0, kAtTable, p));
  EXPECT_NEAR(p.z, kTrayZ, 1e-9);
  Plate empty;
  empty.on_status("t2", 1, "move_to_pickup", 1.0, kAtCounter, kS);
  empty.on_status("t2", 3, "", 5.0, kAtCounter, kS);
  EXPECT_FALSE(empty.pose(6.0, kAtCounter, p));
}

TEST(Handoff, ReturnTaskUsesDirtyDishes)
{
  Plate pl;
  pl.on_status("return_1_0003", 1, "docking", 5.0, kAtTable, kS);
  EXPECT_TRUE(pl.dirty());
  Plate food;
  food.on_status("task_s1_0002", 1, "docking", 5.0, kAtCounter, kS);
  EXPECT_FALSE(food.dirty());
}

TEST(Handoff, FollowCamBehindRobotAndSmooth)
{
  FollowCam cam;
  const Pose r{0, 0, 0, 0};
  const Pose c = cam.update(r, 0.033);
  EXPECT_NEAR(c.x, -2.6, 1e-9);
  EXPECT_NEAR(c.y, 0.8, 1e-9);
  EXPECT_NEAR(c.z, 1.9, 1e-9);
  const Pose c2 = cam.update({0, 0, 0, M_PI / 2}, 0.1);         // 로봇이 90° 돌아도 한 번에 따라 돌지 않음
  EXPECT_LT(std::atan2(c2.y, c2.x) - std::atan2(c.y, c.x), 0.3);
}
