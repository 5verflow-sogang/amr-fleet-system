// actor 애니메이션 고르기 (include/amr_gazebo/actor_anim.hpp): 앉기·서기·걷기는 예전 그대로, 손 뻗기(realism handoff)는 사이 동작을 거친다
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "amr_gazebo/actor_anim.hpp"

using namespace amr_gazebo::actor_anim;

namespace
{
constexpr double kSeat = -0.015, kReach = -0.05, kTr = 1.2, kDt = 0.01;

// z를 dur 동안 두고 거친 동작 이름을 차례로 (같은 이름 연속은 하나로)
void run(State & s, double z, bool moving, double dur, std::vector<std::string> & seen)
{
  for (double t = 0; t < dur; t += kDt) {
    step(s, want_of(z, moving, kSeat, kReach), moving, kDt, moving ? 0.007 : 0.0, 1.3 / 1.6, kTr);
    if (seen.empty() || seen.back() != s.anim) {seen.push_back(s.anim);}
  }
}
}  // namespace

TEST(ActorAnim, WantFromBodyHeight)
{
  EXPECT_EQ(want_of(0.0, false, kSeat, kReach), "idle");
  EXPECT_EQ(want_of(0.0, true, kSeat, kReach), "walk");
  EXPECT_EQ(want_of(-0.03, true, kSeat, kReach), "sit");     // 앉음이 걷기보다 먼저 (예전과 같음)
  EXPECT_EQ(want_of(-0.06, false, kSeat, kReach), "reach");
}

TEST(ActorAnim, SeatedGuestStandsReachesAndSitsBack)
{
  State s; std::vector<std::string> seen;
  run(s, -0.03, false, 3.0, seen);
  run(s, -0.06, false, 6.0, seen);
  run(s, -0.03, false, 4.0, seen);
  const std::vector<std::string> want{"sit_down", "sit", "stand_up", "reach_in", "reach", "reach_out",
    "sit_down", "sit"};
  EXPECT_EQ(seen, want);
}

TEST(ActorAnim, StaffIdleReachIdle)
{
  State s; std::vector<std::string> seen;
  run(s, 0.0, false, 1.0, seen);
  run(s, -0.06, false, 3.0, seen);
  run(s, 0.0, false, 3.0, seen);
  const std::vector<std::string> want{"idle", "reach_in", "reach", "reach_out", "idle"};
  EXPECT_EQ(seen, want);
}

TEST(ActorAnim, OldBehaviourUnchanged)
{
  State s; std::vector<std::string> seen;
  run(s, 0.0, true, 1.0, seen);
  run(s, -0.03, false, 3.0, seen);
  run(s, 0.0, true, 0.5, seen);           // 일어서는 중 걷기 시작 → 바로 걷기
  const std::vector<std::string> want{"walk", "sit_down", "sit", "stand_up", "walk"};
  EXPECT_EQ(seen, want);
}

TEST(ActorAnim, TransitionTimeStartsAtZeroAndStaysInside)
{
  State s;
  step(s, "reach", false, kDt, 0.0, 1.0, kTr);
  EXPECT_EQ(s.anim, "reach_in");
  EXPECT_DOUBLE_EQ(s.t, 0.0);
  for (int i = 0; i < 200; ++i) {
    step(s, "reach", false, kDt, 0.0, 1.0, kTr);
    if (s.anim == "reach_in") {EXPECT_LT(s.t, kTr);}
  }
  EXPECT_EQ(s.anim, "reach");
}

TEST(ActorAnim, SettleSkipsSitBandWhileDippingToReach)
{
  // 선 몸(z 0)을 손 뻗기(-0.07)로 내리는 0.1 s 동안 앉기 띠를 지나도 sit_down이 시작되지 않는다
  State s;
  const double dt = 0.01;
  for (int i = 0; i < 10; ++i) {step(s, want_of(0.0, false, -0.015, -0.05), false, dt, 0, 1, 1.2, 0.2);}
  EXPECT_EQ(s.anim, "idle");
  for (int i = 0; i < 10; ++i) {step(s, want_of(-0.03, false, -0.015, -0.05), false, dt, 0, 1, 1.2, 0.2);}
  EXPECT_EQ(s.anim, "idle");
  for (int i = 0; i < 25; ++i) {step(s, want_of(-0.07, false, -0.015, -0.05), false, dt, 0, 1, 1.2, 0.2);}
  EXPECT_EQ(s.anim, "reach_in");
  // 걷기 ↔ 서기는 기다리지 않는다
  State w;
  step(w, "idle", false, dt, 0, 1, 1.2, 0.2);
  step(w, "walk", true, dt, 0.01, 1, 1.2, 0.2);
  EXPECT_EQ(w.anim, "walk");
}

TEST(ActorAnim, SeatedGuestIsDrawnOnTheNearestChair)
{
  // 12/5: 0.583 m 의자 손님 몸이 위판에 밀려 의자 뒤로 10 cm 흘러도 actor는 의자 자리에 그린다 (0.25 m 안의 의자만)
  const std::vector<std::pair<double, double>> chairs{{-8.3, 2.0}, {-8.3, 1.4}, {-6.25, 2.0}};
  double sx = 0, sy = 0;
  ASSERT_TRUE(seat_of(-8.199, 2.0, chairs, 0.25, sx, sy));
  EXPECT_DOUBLE_EQ(sx, -8.3);
  EXPECT_DOUBLE_EQ(sy, 2.0);
  EXPECT_FALSE(seat_of(-7.9, 2.0, chairs, 0.25, sx, sy));     // 의자 40 cm 밖: 몸 자리
  double off = 0.0;
  for (int i = 0; i < 100; ++i) {off = ease_to(off, -0.1, 0.01, 0.3);}   // 1 s
  EXPECT_NEAR(off, -0.1, 0.005);
}
