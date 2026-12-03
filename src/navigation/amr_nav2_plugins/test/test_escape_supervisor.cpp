#include <gtest/gtest.h>

#include "amr_nav2_plugins/escape_supervisor.hpp"

using amr_nav2_plugins::EscapeSupervisor;

// DwaController::escapeCommand(#395)와 같은 시작·끝 규칙인지

TEST(EscapeSupervisor, OffWhenAfterIsZero)
{
  EscapeSupervisor s(0.0, 10.0);
  EXPECT_FALSE(s.enabled());
  EXPECT_FALSE(s.shouldStart(0.0, false, true));
  EXPECT_FALSE(s.shouldStart(100.0, false, true));
}

TEST(EscapeSupervisor, StartsOnlyAfterStandingNearLongEnough)
{
  EscapeSupervisor s(3.0, 10.0);
  EXPECT_FALSE(s.shouldStart(0.0, false, true));
  EXPECT_FALSE(s.shouldStart(2.9, false, true));
  EXPECT_TRUE(s.shouldStart(3.0, false, true));
  EXPECT_DOUBLE_EQ(s.stalledFor(3.0), 3.0);
}

TEST(EscapeSupervisor, MovingResetsStandingClock)
{
  EscapeSupervisor s(3.0, 10.0);
  EXPECT_FALSE(s.shouldStart(0.0, false, true));
  EXPECT_FALSE(s.shouldStart(2.0, true, true));   // 움직였다 -> 시계 지움
  EXPECT_FALSE(s.shouldStart(2.5, false, true));
  EXPECT_FALSE(s.shouldStart(5.0, false, true));  // 2.5 s만 섰다
  EXPECT_TRUE(s.shouldStart(5.5, false, true));
}

TEST(EscapeSupervisor, StandingClockRunsWhileFarButStartNeedsNear)
{
  // DWA와 같다: 멀리 서 있어도 시계는 가고, 가까워지는 순간 시작할 수 있다
  EscapeSupervisor s(3.0, 10.0);
  EXPECT_FALSE(s.shouldStart(0.0, false, false));
  EXPECT_FALSE(s.shouldStart(5.0, false, false));
  EXPECT_TRUE(s.shouldStart(5.1, false, true));
}

TEST(EscapeSupervisor, ContinuesWhileNearAndWithinMax)
{
  EscapeSupervisor s(3.0, 10.0);
  ASSERT_TRUE(s.shouldStart(3.0, false, true) || s.shouldStart(6.0, false, true));
  s.begin(6.0);
  EXPECT_TRUE(s.escaping());
  EXPECT_TRUE(s.shouldContinue(10.0, true));
  EXPECT_FALSE(s.shouldContinue(10.0, false));   // 떨어졌다
  EXPECT_TRUE(s.shouldContinue(16.0, true));
  EXPECT_FALSE(s.shouldContinue(16.1, true));    // 시간이 다 됐다
  s.end();
  EXPECT_FALSE(s.escaping());
  // 끝나면 서 있는 시계도 새로 - 바로 다시 시작하지 않는다
  EXPECT_FALSE(s.shouldStart(16.2, false, true));
  EXPECT_FALSE(s.shouldStart(19.1, false, true));
  EXPECT_TRUE(s.shouldStart(19.2, false, true));
}
