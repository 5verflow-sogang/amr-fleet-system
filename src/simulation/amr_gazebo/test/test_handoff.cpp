// 음식·빈 그릇 주고받기 겉모습 규칙 (include/amr_gazebo/handoff.hpp)
#include <gtest/gtest.h>

#include "amr_gazebo/handoff.hpp"

using namespace amr_gazebo::handoff;

namespace
{
// 카운터 stall_3 (가운데 1.5, 5.0, 반폭 0.37×1.145(yaw -90°), 윗면 0.9) · 식탁 t04 (0.35, 1.7, 반폭 0.375×0.6, 윗면 0.727)
// · 퇴식 선반 1 (-1.15, -7.6, 반폭 0.4×0.34, 윗면 0.935)
const std::vector<Surface> kS{{1.5, 5.0, -M_PI / 2, 0.37, 1.145, 0.9}, {0.35, 1.7, 0.0, 0.375, 0.6, 0.727},
  {-1.15, -7.6, 0.0, 0.4, 0.34, 0.935}};
const std::vector<Station> kSt{{"stall_3", 1.5, 4.0, M_PI / 2}, {"t04", 0.35, 2.9, -M_PI / 2},
  {"return_1", -1.15, -6.6, -M_PI / 2}};
const Pose kAtStall{1.5, 4.0, 0.0, M_PI / 2};
const Pose kAtTable{0.35, 2.9, 0.0, -M_PI / 2};
const Pose kAtReturn{-1.15, -6.6, 0.0, -M_PI / 2};
const Pose kStaff{1.5, 5.62, 0.0, -M_PI / 2};          // 카운터 뒤 직원 (로봇 쪽을 봄)
const Pose kGuest{0.9, 2.0, 0.0, 2.3};                 // t04 북동 의자에서 일어나 로봇을 봄

HandLookup hands(bool guest_there)
{
  return [guest_there](Kind k, const std::string &) -> std::optional<Pose> {
           if (by_staff(k)) {return kStaff;}
           if (guest_there) {return kGuest;}
           return std::nullopt;
         };
}
}  // namespace

TEST(Handoff, KindFromStationAndPhase)
{
  EXPECT_EQ(kind_of("stall_3", "loading"), Kind::kStallLoad);
  EXPECT_EQ(kind_of("t04", "unloading"), Kind::kTableUnload);
  EXPECT_EQ(kind_of("t15", "loading"), Kind::kTableLoad);
  EXPECT_EQ(kind_of("return_2", "unloading"), Kind::kReturnUnload);
  EXPECT_EQ(kind_of("stall_3", "unloading"), Kind::kNone);
  EXPECT_EQ(kind_of("L01", "unloading"), Kind::kNone);       // 6인석은 아직 손님 동작 없음
  EXPECT_EQ(kind_of("wait_1", "loading"), Kind::kNone);
  EXPECT_EQ(staff_of("stall_3"), "staff_stall_3");
  EXPECT_EQ(staff_of("return_2"), "staff_return");
  ASSERT_NE(station_at(kSt, 0.4, 2.8), nullptr);
  EXPECT_EQ(station_at(kSt, 0.4, 2.8)->name, "t04");
  EXPECT_EQ(station_at(kSt, 0.35, 2.0), nullptr);            // 0.6 m 밖
}

TEST(Handoff, StallStaffLoadsFoodThroughHands)
{
  Robot r; const Timing tm = r.timing(Kind::kStallLoad);
  r.on_status("k1", 1, "docking", 10.0, kAtStall, "stall_3", kS);
  View v = r.update(10.5, kAtStall, hands(true));
  ASSERT_TRUE(v.food.shown);                                  // 카운터 직원 쪽에 담긴 음식
  EXPECT_NEAR(v.food.pose.z, 0.905, 1e-9);
  EXPECT_GT(v.food.pose.y, 5.0);
  r.on_status("k1", 1, "loading", 12.0, kAtStall, "stall_3", kS);
  EXPECT_EQ(r.staff_reaching(12.0 + tm.reach_on - 0.1), "");
  EXPECT_EQ(r.staff_reaching(12.0 + tm.reach_on + 0.1), "staff_stall_3");
  v = r.update(12.0 + tm.move_start + tm.move_s * 0.5, kAtStall, hands(true));
  ASSERT_TRUE(v.food.shown);                                  // 가운데 = 직원 손
  EXPECT_NEAR(v.food.pose.x, hand_of(kStaff).x, 1e-6);
  EXPECT_NEAR(v.food.pose.y, hand_of(kStaff).y, 1e-6);
  EXPECT_NEAR(v.food.pose.z, kHandZ, 1e-6);
  v = r.update(12.0 + tm.move_start + tm.move_s + 0.01, kAtStall, hands(true));
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);                   // 쟁반 위
  EXPECT_EQ(r.cargo(), Robot::Cargo::kFood);
  r.on_status("k1", 1, "move_to_dropoff", 21.0, kAtStall, "", kS);
  v = r.update(30.0, kAtTable, hands(true));
  EXPECT_NEAR(v.food.pose.x, tray(kAtTable).x, 1e-9);        // 로봇을 따라감
}

TEST(Handoff, GuestTakesFoodToTable)
{
  Robot r; const Timing tm = r.timing(Kind::kTableUnload);
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(20.0, kAtStall, hands(true));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  View v = r.update(50.0 + tm.move_start - 0.1, kAtTable, hands(true));
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);                   // 아직 쟁반
  v = r.update(50.0 + tm.move_start + tm.move_s * 0.5, kAtTable, hands(true));
  EXPECT_NEAR(v.food.pose.x, hand_of(kGuest).x, 1e-6);       // 손님 손
  v = r.update(50.0 + tm.move_start + tm.move_s + 0.01, kAtTable, hands(true));
  EXPECT_FALSE(v.food.shown);
  ASSERT_TRUE(v.food_left.shown);                             // 식탁 로봇 쪽 끝
  EXPECT_NEAR(v.food_left.pose.z, 0.732, 1e-9);
  EXPECT_NEAR(v.food_left.pose.y, 1.7 + 0.6 - kMargin, 1e-9);
  v = r.update(50.0 + tm.move_start + tm.move_s + kHoldS + 1.0, kAtTable, hands(true));
  EXPECT_FALSE(v.food_left.shown);
}

TEST(Handoff, NoGuestKeepsFoodOnTray)
{
  Robot r; const Timing tm = r.timing(Kind::kTableUnload);
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(20.0, kAtStall, hands(false));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  View v = r.update(50.0 + tm.move_start + tm.move_s + 1.0, kAtTable, hands(false));
  EXPECT_TRUE(r.missing());
  ASSERT_TRUE(v.food.shown);
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);
  EXPECT_FALSE(v.food_left.shown);
}

TEST(Handoff, ReturnRoundTrip)
{
  Robot r; const Timing tl = r.timing(Kind::kTableLoad), tu = r.timing(Kind::kReturnUnload);
  r.on_status("r1", 1, "loading", 0.0, kAtTable, "t04", kS);
  View v = r.update(1.0, kAtTable, hands(true));
  ASSERT_TRUE(v.dirty.shown);                                 // 다 먹은 그릇이 식탁 위에
  EXPECT_NEAR(v.dirty.pose.z, 0.732, 1e-9);
  EXPECT_FALSE(v.food.shown);
  v = r.update(tl.move_start + tl.move_s + 0.01, kAtTable, hands(true));
  EXPECT_NEAR(v.dirty.pose.z, kTrayZ, 1e-9);
  r.on_status("r1", 1, "move_to_dropoff", 12.0, kAtTable, "", kS);
  r.on_status("r1", 1, "unloading", 60.0, kAtReturn, "return_1", kS);
  EXPECT_EQ(r.staff_reaching(60.0 + tu.reach_on + 0.1), "staff_return");
  v = r.update(60.0 + tu.move_start + tu.move_s + 0.01, kAtReturn, hands(true));
  EXPECT_FALSE(v.dirty.shown);
  ASSERT_TRUE(v.dirty_left.shown);                            // 선반 위
  EXPECT_NEAR(v.dirty_left.pose.z, 0.94, 1e-9);
  EXPECT_LT(v.dirty_left.pose.y, -7.3);
}

TEST(Handoff, RobotLeavesEarly)
{
  // 직원: 떠나는 순간 쟁반에 놓은 것으로. 손님: 손 뻗기 전이면 안 받은 것으로 (음식은 쟁반에)
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.on_status("k1", 1, "move_to_dropoff", 2.0, kAtStall, "", kS);
  EXPECT_EQ(r.cargo(), Robot::Cargo::kFood);
  r.on_status("k1", 1, "unloading", 30.0, kAtTable, "t04", kS);
  r.on_status("k1", 2, "", 32.0, kAtTable, "", kS);
  View v = r.update(33.0, kAtTable, hands(true));
  EXPECT_TRUE(v.food.shown);
  EXPECT_FALSE(v.food_left.shown);
}

TEST(Handoff, RepeatedReportsIgnored)
{
  Robot r; const Timing tm = r.timing(Kind::kStallLoad);
  r.on_status("k1", 1, "loading", 10.0, kAtStall, "stall_3", kS);
  r.on_status("k1", 1, "loading", 11.5, kAtStall, "stall_3", kS);   // 시작 시각 안 바뀜
  r.update(10.0 + tm.move_start + tm.move_s + 0.01, kAtStall, hands(true));
  EXPECT_EQ(r.cargo(), Robot::Cargo::kFood);
}

TEST(Handoff, FollowCamBehindRobotAndSmooth)
{
  FollowCam cam;
  const Pose r{0, 0, 0, 0};
  const Pose c = cam.update(r, 0.033);
  EXPECT_NEAR(c.x, -2.6, 1e-9);
  EXPECT_NEAR(c.y, 0.8, 1e-9);
  EXPECT_NEAR(c.z, 1.9, 1e-9);
  const Pose c2 = cam.update({0, 0, 0, M_PI / 2}, 0.1);
  EXPECT_LT(std::atan2(c2.y, c2.x) - std::atan2(c.y, c.x), 0.3);
}
