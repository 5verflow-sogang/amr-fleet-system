#include <gtest/gtest.h>

#include <cmath>

#include "amr_nav2_plugins/fleet_peers.hpp"

using amr_nav2_plugins::PeerPose;
using amr_nav2_plugins::PeerTracker;
using amr_nav2_plugins::footprintCorners;
using amr_nav2_plugins::pointInPolygon;
using amr_nav2_plugins::robotIdFromNamespace;

TEST(PeerTracker, ExtrapolatesWithEstimatedVelocity)
{
  PeerTracker tracker;
  tracker.update("amr_02", 10.0, 0.0, 0.0, 0.0);
  tracker.update("amr_02", 10.5, 0.25, 0.0, 0.0);  // 0.5 m/s 동쪽
  const auto poses = tracker.predict(11.0);
  ASSERT_EQ(poses.size(), 1u);
  EXPECT_NEAR(poses[0].x, 0.5, 1e-9);
  EXPECT_NEAR(poses[0].y, 0.0, 1e-9);
}

TEST(PeerTracker, CapsExtrapolationAndDropsStale)
{
  PeerTracker::Config config;
  config.timeout_s = 2.0;
  config.max_extrapolation_s = 1.0;
  PeerTracker tracker(config);
  tracker.update("amr_02", 0.0, 0.0, 0.0, 0.0);
  tracker.update("amr_02", 0.5, 0.25, 0.0, 0.0);
  EXPECT_NEAR(tracker.predict(2.0)[0].x, 0.75, 1e-9);  // 1.5 s 지났지만 1.0 s까지만 민다
  EXPECT_TRUE(tracker.predict(2.6).empty());            // 2.1 s 소식 없음
}

TEST(PeerTracker, IgnoresOlderStateAndClampsSpeed)
{
  PeerTracker tracker;
  tracker.update("amr_02", 1.0, 0.0, 0.0, 0.0);
  tracker.update("amr_02", 0.5, 5.0, 5.0, 0.0);  // 늦게 온 옛 상태
  EXPECT_NEAR(tracker.predict(1.0)[0].x, 0.0, 1e-9);
  tracker.update("amr_02", 1.5, 5.0, 0.0, 0.0);  // 위치 튐: 10 m/s -> 2 m/s로 자른다
  EXPECT_NEAR(tracker.predict(2.0)[0].x, 6.0, 1e-9);
}

TEST(PeerTracker, NoVelocityAcrossLongGap)
{
  PeerTracker tracker;
  tracker.update("amr_02", 0.0, 0.0, 0.0, 0.0);
  tracker.update("amr_02", 5.0, 1.0, 0.0, 0.0);
  EXPECT_NEAR(tracker.predict(5.5)[0].x, 1.0, 1e-9);
}

TEST(PeerTracker, NoExtrapolationWhenClockBehind)
{
  PeerTracker tracker;
  tracker.update("amr_02", 10.0, 0.0, 0.0, 0.0);
  tracker.update("amr_02", 10.5, 0.25, 0.0, 0.0);
  EXPECT_NEAR(tracker.predict(10.4)[0].x, 0.25, 1e-9);
}

// 전역 costmap용 제자리 표시 (12/5): 지나가는 로봇은 still=false, 제자리에 min_still_s 넘게 있던 로봇만 still
TEST(PeerTracker, MinStillMarksMovingPeerNotStill)
{
  PeerTracker::Config config;
  config.min_still_s = 2.0;
  PeerTracker tracker(config);
  // 0.6 m/s로 통로를 가로지르는 로봇 (상태 2 Hz): 내내 안 보인다
  for (int i = 0; i <= 8; ++i) {
    tracker.update("amr_04", 0.5 * i, 0.0, -0.3 * i, -1.57);
    const auto poses = tracker.predict(0.5 * i + 0.1);
    ASSERT_EQ(poses.size(), 1u);
    EXPECT_FALSE(poses[0].still) << "t " << 0.5 * i;
  }
}

TEST(PeerTracker, MinStillShowsParkedPeerAfterDelay)
{
  PeerTracker::Config config;
  config.min_still_s = 2.0;
  PeerTracker tracker(config);
  // 매장 앞에서 싣는 중 (위치가 몇 cm씩 흔들려도 제자리)
  tracker.update("amr_03", 10.0, 4.57, 3.79, 1.57);
  tracker.update("amr_03", 10.5, 4.60, 3.80, 1.57);
  tracker.update("amr_03", 11.5, 4.55, 3.77, 1.57);
  EXPECT_FALSE(tracker.predict(11.9)[0].still);  // 1.9 s
  tracker.update("amr_03", 12.0, 4.58, 3.79, 1.57);
  const auto poses = tracker.predict(12.1);      // 2.1 s
  ASSERT_EQ(poses.size(), 1u);
  EXPECT_TRUE(poses[0].still);
  EXPECT_NEAR(poses[0].x, 4.58 + 0.02 * 0.1 / 0.5, 0.01);
  // 떠나면 (제자리 반경 밖) 바로 지나가는 로봇
  tracker.update("amr_03", 12.5, 4.58, 3.60, 1.57);
  EXPECT_FALSE(tracker.predict(12.6)[0].still);
}

TEST(PeerTracker, MinStillZeroKeepsOldBehaviour)
{
  PeerTracker tracker;  // 기본 0: 모두 still (지역 costmap은 움직이는 로봇도 벽)
  tracker.update("amr_04", 0.0, 0.0, 0.0, 0.0);
  tracker.update("amr_04", 0.5, 0.3, 0.0, 0.0);
  const auto poses = tracker.predict(0.6);
  ASSERT_EQ(poses.size(), 1u);
  EXPECT_TRUE(poses[0].still);
}

TEST(Footprint, RotatedRectangleWithPadding)
{
  const auto corners = footprintCorners(PeerPose{1.0, 2.0, M_PI / 2}, 0.3, 0.2, 0.05);
  ASSERT_EQ(corners.size(), 4u);
  // yaw 90도: 길이 방향이 y축
  EXPECT_NEAR(corners[0].x, 1.0 - 0.25, 1e-9);
  EXPECT_NEAR(corners[0].y, 2.0 + 0.35, 1e-9);
  EXPECT_TRUE(pointInPolygon(corners, 1.0, 2.3));
  EXPECT_FALSE(pointInPolygon(corners, 1.3, 2.0));
}

TEST(Footprint, PointInPolygonNeedsThreePoints)
{
  EXPECT_FALSE(pointInPolygon({{0.0, 0.0}, {1.0, 1.0}}, 0.5, 0.5));
}

TEST(RobotId, FromNamespace)
{
  EXPECT_EQ(robotIdFromNamespace("/amr_01"), "amr_01");
  EXPECT_EQ(robotIdFromNamespace("/amr_03/global_costmap"), "amr_03");
  EXPECT_EQ(robotIdFromNamespace("/"), "");
  EXPECT_EQ(robotIdFromNamespace(""), "");
}

// 상태로 머무는 로봇 (12/5): 작업 중(BUSY)이 아니면 곧바로 벽, BUSY는 오래 제자리일 때만
TEST(PeerTracker, StayByModeChargingErrorEstopStillAtOnce)
{
  PeerTracker::Config config;
  config.min_still_s = 30.0;
  config.idle_still_s = 15.0;
  config.stay_by_mode = true;
  PeerTracker tracker(config);
  tracker.update("amr_02", 0.0, 1.0, 1.0, 0.0, 2);   // CHARGING
  tracker.update("amr_03", 0.0, 3.0, 1.0, 0.0, 3);   // ERROR
  tracker.update("amr_04", 0.0, 5.0, 1.0, 0.0, 4);   // ESTOP
  tracker.update("amr_05", 0.0, 7.0, 1.0, 0.0, PeerTracker::kModeIdle);
  tracker.update("amr_06", 0.0, 9.0, 1.0, 0.0, PeerTracker::kModeBusy);
  for (const auto & p : tracker.predict(0.5)) {
    EXPECT_EQ(p.still, p.x < 6.0) << p.x;
  }
}

TEST(PeerTracker, StayByModeIdleIsWallOnlyAfterIdleStill)
{
  // 배달 끝 IDLE 창: 테이블 앞에서 IDLE이 됐다가 10 s(idle_return_s) 뒤 복귀로 BUSY → 그 사이 벽이 아니어야 경로가 안 뒤집힌다.
  // 대기 자리에 주차한 IDLE은 15 s 뒤 벽
  PeerTracker::Config config;
  config.min_still_s = 30.0;
  config.idle_still_s = 15.0;
  config.stay_by_mode = true;
  PeerTracker tracker(config);
  for (double t = 0.0; t <= 16.0; t += 0.5) {
    tracker.update("amr_03", t, 2.0, 2.0, 0.0, PeerTracker::kModeIdle);
    EXPECT_EQ(tracker.predict(t)[0].still, t >= 15.0) << t;
  }
}

TEST(PeerTracker, FallbackRadiusSurvivesStandoffYield)
{
  // 대치 해소가 0.6 m 물리고 다시 다가가도(still_radius 1.0 안) 제자리 시각이 안 새로 잡혀 대비 문턱이 온다
  PeerTracker::Config config;
  config.min_still_s = 30.0;
  config.still_radius_m = 1.0;
  config.stay_by_mode = true;
  PeerTracker tracker(config);
  for (double t = 0.0; t <= 31.0; t += 0.5) {
    const double x = (static_cast<int>(t) / 5) % 2 == 0 ? 2.0 : 2.6;   // 5 s마다 0.6 m 물렸다 돌아옴
    tracker.update("amr_03", t, x, 2.0, 0.0, PeerTracker::kModeBusy);
    EXPECT_EQ(tracker.predict(t)[0].still, t >= 30.0) << t;
  }
}

TEST(PeerTracker, StayByModeBusyWaitingPeerIsNotWallUntilFallback)
{
  // 마주 서서 기다리는 BUSY 로봇: 대치 해소(10 s)·양보(8 s) 동안은 벽이 아니고, 대비 문턱(60 s)을 넘으면 벽
  PeerTracker::Config config;
  config.min_still_s = 60.0;
  config.stay_by_mode = true;
  PeerTracker tracker(config);
  for (double t = 0.0; t <= 61.0; t += 0.5) {
    tracker.update("amr_03", t, 2.0, 2.0, 0.0, PeerTracker::kModeBusy);
    const auto peers = tracker.predict(t);
    ASSERT_EQ(peers.size(), 1u);
    EXPECT_EQ(peers[0].still, t >= 60.0) << t;
  }
}

TEST(PeerTracker, StayByModeOffIgnoresMode)
{
  PeerTracker::Config config;
  config.min_still_s = 60.0;
  PeerTracker tracker(config);
  tracker.update("amr_02", 0.0, 1.0, 1.0, 0.0, 2);   // CHARGING이어도 꺼져 있으면 시간만
  EXPECT_FALSE(tracker.predict(0.5)[0].still);
}
