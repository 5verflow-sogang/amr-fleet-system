#include <gtest/gtest.h>

#include "amr_nav2_plugins/escape_supervisor.hpp"

using amr_nav2_plugins::EscapeSupervisor;

// DwaController::escapeCommand(#395)와 같은 시작·끝 규칙인지

TEST(EscapeSupervisor, StartsAfterStandingNearForAfterSeconds)
{
  EXPECT_FALSE(EscapeSupervisor(0.0, 10.0).shouldStart(100.0, false, true));  // 0이면 끔
  EscapeSupervisor s(3.0, 10.0);
  EXPECT_FALSE(s.shouldStart(0.0, false, false));  // 멀리 서 있어도 시계는 간다 (DWA와 같다)
  EXPECT_FALSE(s.shouldStart(2.0, true, true));    // 움직이면 시계를 지운다
  EXPECT_FALSE(s.shouldStart(2.5, false, false));
  EXPECT_FALSE(s.shouldStart(5.4, false, true));
  EXPECT_TRUE(s.shouldStart(5.5, false, true));
}

TEST(EscapeSupervisor, EndsWhenFarOrTimeUpAndRestartsClock)
{
  EscapeSupervisor s(3.0, 10.0);
  s.begin(6.0);
  EXPECT_TRUE(s.shouldContinue(16.0, true));
  EXPECT_FALSE(s.shouldContinue(10.0, false));  // 떨어졌다
  EXPECT_FALSE(s.shouldContinue(16.1, true));   // 시간이 다 됐다
  s.end();
  EXPECT_FALSE(s.escaping());
  EXPECT_FALSE(s.shouldStart(16.2, false, true));  // 끝나면 서 있는 시계도 새로
  EXPECT_FALSE(s.shouldStart(19.1, false, true));
  EXPECT_TRUE(s.shouldStart(19.2, false, true));
}
