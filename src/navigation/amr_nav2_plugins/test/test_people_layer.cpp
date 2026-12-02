#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "amr_nav2_plugins/people.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

using amr_nav2_plugins::PeopleConfig;
using amr_nav2_plugins::PeopleSelector;
using amr_nav2_plugins::PersonShape;
using amr_nav2_plugins::PersonTrack;
using amr_nav2_plugins::Point2;
using nav2_costmap_2d::Costmap2D;

namespace
{

// 식당 기준 원본 값 (amr_bringup nav2_profile.py RESTAURANT_PEOPLE_*)
PeopleConfig restaurantConfig()
{
  PeopleConfig c;
  c.body_radius = 0.25;
  c.personal_space = 0.10;   // 벽 = 몸 + 추적 오차 0.10 (12/3 개정: 개인 공간은 바깥 경사 비용)
  c.ramp_width = 0.5;
  c.predict_time = 1.0;
  c.moving_min_speed = 0.15;
  c.peer_exclusion = 0.4;
  c.min_age = 0.5;
  c.track_timeout = 1.0;
  return c;
}

PersonTrack track(int id, double x, double y, double vx = 0.0, double vy = 0.0, double radius = 0.12)
{
  PersonTrack t;
  t.id = id;
  t.x = x;
  t.y = y;
  t.vx = vx;
  t.vy = vy;
  t.radius = radius;
  t.dynamic = std::hypot(vx, vy) > 0.0;
  t.class_name = "unknown";
  return t;
}

// 같은 트랙을 t0부터 0.1 s(추적 10 Hz)마다 t1까지 넣는다
void feed(PeopleSelector & s, const std::vector<int32_t> & ids, double t0, double t1)
{
  for (double t = t0; t <= t1 + 1e-9; t += 0.1) {
    s.update(t, ids);
  }
}

// 4 x 4 m, 가운데 (0, 0)
Costmap2D grid(double resolution)
{
  const auto n = static_cast<unsigned int>(std::lround(4.0 / resolution));
  return Costmap2D(n, n, resolution, -2.0, -2.0, nav2_costmap_2d::FREE_SPACE);
}

unsigned char costAt(const Costmap2D & g, double x, double y)
{
  unsigned int mx = 0;
  unsigned int my = 0;
  EXPECT_TRUE(g.worldToMap(x, y, mx, my));
  return g.getCost(mx, my);
}

void paint(Costmap2D & g, const std::vector<PersonShape> & shapes, double ramp)
{
  amr_nav2_plugins::paintPeople(
    g, shapes, ramp, 0, 0, static_cast<int>(g.getSizeInCellsX()), static_cast<int>(g.getSizeInCellsY()));
}

std::vector<geometry_msgs::msg::Point> rect(double half_length, double half_width)
{
  std::vector<geometry_msgs::msg::Point> out;
  for (const auto & xy : {std::pair{half_length, half_width}, std::pair{-half_length, half_width},
      std::pair{-half_length, -half_width}, std::pair{half_length, -half_width}})
  {
    geometry_msgs::msg::Point p;
    p.x = xy.first;
    p.y = xy.second;
    out.push_back(p);
  }
  return out;
}

}  // namespace

TEST(PeopleLayer, StandingPersonIsLethalCoreAndRamp)
{
  // 2.5 cm·5 cm 칸 모두 같은 거리에서 같은 그림 (로컬 칸이 2.5 cm로 바뀌어도)
  for (const double res : {0.05, 0.025}) {
    PeopleSelector s(restaurantConfig());
    feed(s, {7}, 0.0, 1.0);
    const auto shapes = s.select(1.0, {track(7, 0.0, 0.0)}, {}, {});
    ASSERT_EQ(shapes.size(), 1u);
    EXPECT_NEAR(shapes[0].core, 0.35, 1e-9);   // 트랙 반경 0.12 < 몸 0.25 → 0.25 + 0.10
    Costmap2D g = grid(res);
    paint(g, shapes, 0.5);
    for (const double ang : {0.0, 1.0, 2.5, 4.0}) {
      const double c = std::cos(ang);
      const double sn = std::sin(ang);
      EXPECT_EQ(costAt(g, 0.30 * c, 0.30 * sn), nav2_costmap_2d::LETHAL_OBSTACLE) << res;
      const unsigned char ramp = costAt(g, 0.55 * c, 0.55 * sn);
      EXPECT_GT(ramp, 0) << res;
      EXPECT_LT(ramp, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) << res;
      EXPECT_EQ(costAt(g, 1.15 * c, 1.15 * sn), nav2_costmap_2d::FREE_SPACE) << res;
    }
    // 경사는 바깥으로 갈수록 준다
    EXPECT_GT(costAt(g, 0.5, 0.0), costAt(g, 0.7, 0.0));
  }
}

TEST(PeopleLayer, BigTrackRadiusGrowsCore)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {1}, 0.0, 1.0);
  const auto shapes = s.select(1.0, {track(1, 0.0, 0.0, 0.0, 0.0, 0.35)}, {}, {});
  ASSERT_EQ(shapes.size(), 1u);
  EXPECT_NEAR(shapes[0].core, 0.45, 1e-9);
}

TEST(PeopleLayer, MovingPersonStretchedOneSecondAhead)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {3}, 0.0, 1.0);
  // 메시지 시각 1.0, 지금 1.2: 0.2 s 외삽 → 시작 (0.2, 0), 1 s 뒤 (1.2, 0)
  const auto shapes = s.select(1.2, {track(3, 0.0, 0.0, 1.0, 0.0)}, {}, {});
  ASSERT_EQ(shapes.size(), 1u);
  EXPECT_NEAR(shapes[0].a.x, 0.2, 1e-9);
  EXPECT_NEAR(shapes[0].b.x, 1.2, 1e-9);
  Costmap2D g = grid(0.05);
  paint(g, shapes, 0.5);
  EXPECT_EQ(costAt(g, 1.5, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);   // 1 s 앞 + core 안
  EXPECT_EQ(costAt(g, 0.8, 0.30), nav2_costmap_2d::LETHAL_OBSTACLE);  // 캡슐 옆
  EXPECT_NE(costAt(g, -0.6, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);  // 뒤쪽은 늘리지 않는다

  // 속도 잡음(0.1 m/s < 0.15)은 늘리지도 외삽하지도 않는다
  const auto still = s.select(1.2, {track(3, 0.0, 0.0, 0.1, 0.0)}, {}, {});
  ASSERT_EQ(still.size(), 1u);
  EXPECT_NEAR(still[0].a.x, 0.0, 1e-9);
  EXPECT_NEAR(still[0].b.x, 0.0, 1e-9);
}

TEST(PeopleLayer, TracksAtOtherRobotsAreNotPeople)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {1, 2}, 0.0, 1.0);
  // 다른 로봇 (1.0, 1.0): 0.3 m 떨어진 트랙(로봇 가운데 봉)은 빼고, 0.6 m 떨어진 트랙(로봇 옆 손님)은 그린다
  const auto shapes = s.select(
    1.0, {track(1, 1.3, 1.0), track(2, 1.0, 1.6)}, {Point2{1.0, 1.0}}, {});
  ASSERT_EQ(shapes.size(), 1u);
  EXPECT_EQ(shapes[0].id, 2);
}

TEST(PeopleLayer, GhostTracksWaitMinAge)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {5}, 0.0, 0.3);
  EXPECT_TRUE(s.select(0.3, {track(5, 0.0, 0.0)}, {}, {}).empty());    // 0.3 s만 보임
  feed(s, {5}, 0.4, 0.6);
  EXPECT_EQ(s.select(0.6, {track(5, 0.0, 0.0)}, {}, {}).size(), 1u);    // 0.6 s
  // 한 번 사라졌다 다시 나온 같은 id는 처음부터 다시 센다
  s.update(0.7, {});
  feed(s, {5}, 0.8, 1.0);
  EXPECT_TRUE(s.select(1.0, {track(5, 0.0, 0.0)}, {}, {}).empty());
}

TEST(PeopleLayer, StaleTracksAreCleared)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {4}, 0.0, 1.0);
  EXPECT_EQ(s.select(1.9, {track(4, 0.0, 0.0)}, {}, {}).size(), 1u);
  EXPECT_TRUE(s.select(2.1, {track(4, 0.0, 0.0)}, {}, {}).empty());   // 추적 1.1 s 끊김
  EXPECT_TRUE(PeopleSelector(restaurantConfig()).select(0.0, {track(4, 0.0, 0.0)}, {}, {}).empty());

  // 레이어처럼 한 주기에 칠한 칸은 다음 주기에 다시 칠하지 않으면 없어진다 (LayeredCostmap이 bounds 안을 비운다)
  Costmap2D g = grid(0.05);
  paint(g, s.select(1.0, {track(4, 0.0, 0.0)}, {}, {}), 0.5);
  EXPECT_EQ(costAt(g, 0.0, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);
  g.resetMap(0, 0, g.getSizeInCellsX(), g.getSizeInCellsY());
  paint(g, s.select(2.1, {track(4, 0.0, 0.0)}, {}, {}), 0.5);
  EXPECT_EQ(costAt(g, 0.0, 0.0), nav2_costmap_2d::FREE_SPACE);
}

TEST(PeopleLayer, FurnitureClassAndSizeFilters)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {1, 2, 3, 4}, 0.0, 1.0);
  auto chair = track(1, 0.0, 0.0);
  chair.class_name = "chair";
  auto table = track(2, 1.0, 0.0, 0.0, 0.0, 0.6);   // 사람보다 큰 덩어리
  auto leg = track(3, -1.0, 0.0);                    // 정적 지도 위 (의자 다리)
  auto person_on_map = track(4, -1.0, 1.0);          // 카메라가 사람으로 본 트랙은 지도 위여도 그린다
  person_on_map.class_name = "person";
  auto on_static = [](double x, double) {return x < -0.5;};
  const auto shapes = s.select(1.0, {chair, table, leg, person_on_map}, {}, on_static);
  ASSERT_EQ(shapes.size(), 1u);
  EXPECT_EQ(shapes[0].id, 4);
}

TEST(PeopleLayer, GapBesideGuestIsClosed)
{
  // 12/3 guest1_block40: 손님(몸 0.25) 옆 0.65 m 틈 = 손님 표면과 1행 의자 사이. 손님 중심 (0, 0), 의자 면 y = 0.9
  const double chair_y = 0.25 + 0.65;
  for (const double res : {0.05, 0.025}) {
    Costmap2D g = grid(res);
    for (unsigned int j = 0; j < g.getSizeInCellsY(); ++j) {
      for (unsigned int i = 0; i < g.getSizeInCellsX(); ++i) {
        double wx = 0.0;
        double wy = 0.0;
        g.mapToWorld(i, j, wx, wy);
        if (wy >= chair_y) {
          g.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
    // MPPI 몸 모양 검사가 쓰는 키운 몸 = 서빙 로봇 0.565 x 0.537 ⊕ (e 0.05 + s 0.05), 동쪽을 보고 틈 안 어디든
    const auto body = rect(0.565 / 2 + 0.10, 0.537 / 2 + 0.10);
    nav2_costmap_2d::FootprintCollisionChecker<Costmap2D *> checker(&g);
    auto worst_free = [&]() {
        double best = 0.0;
        for (double y = 0.0; y <= chair_y; y += 0.01) {
          for (double x = -0.6; x <= 0.6; x += 0.05) {
            if (checker.footprintCostAtPose(x, y, 0.0, body) < nav2_costmap_2d::LETHAL_OBSTACLE) {
              best = std::max(best, y);
            }
          }
        }
        return best;
      };
    // 손님 다리만 보일 때(사람 층 없음)는 몸이 들어간다 (그날 일어난 일)
    EXPECT_GT(worst_free(), 0.5) << res;

    PeopleSelector s(restaurantConfig());
    feed(s, {9}, 0.0, 1.0);
    paint(g, s.select(1.0, {track(9, 0.0, 0.0)}, {}, {}), 0.5);
    // 몸 모양 검사는 몸 테두리만 보므로(몸이 core보다 크면 한가운데 자세는 안 걸린다) "틈을 지나가는 줄" 단위로 본다:
    // 틈 안 어느 높이 y로 동쪽으로 지나가도 도중 어딘가에서 LETHAL에 걸린다
    for (double y = 0.0; y <= chair_y; y += 0.01) {
      bool blocked = false;
      for (double x = -1.2; x <= 1.2 && !blocked; x += res) {
        blocked = checker.footprintCostAtPose(x, y, 0.0, body) >= nav2_costmap_2d::LETHAL_OBSTACLE;
      }
      EXPECT_TRUE(blocked) << "res " << res << " 틈 높이 " << y;
    }
  }
}

TEST(PeopleLayer, SoftWhenAlreadyInsideCore)
{
  PeopleSelector s(restaurantConfig());
  feed(s, {1, 2}, 0.0, 1.0);
  auto shapes = s.select(1.0, {track(1, 0.0, 0.0), track(2, 3.0, 0.0)}, {}, {});
  ASSERT_EQ(shapes.size(), 2u);
  // 내 몸 (0.5, 0) 중심 0.565 x 0.537: 앞 사람 core(0.35)와 이미 겹침, 3 m 밖 사람과는 안 겹침
  std::vector<Point2> own{{0.7825, 0.2685}, {0.2175, 0.2685}, {0.2175, -0.2685}, {0.7825, -0.2685}};
  amr_nav2_plugins::markSoft(shapes, own);
  EXPECT_TRUE(shapes[0].soft);
  EXPECT_FALSE(shapes[1].soft);
  Costmap2D g = grid(0.05);
  paint(g, {shapes[0]}, 0.5);
  EXPECT_EQ(costAt(g, 0.0, 0.0), amr_nav2_plugins::people_cost::RAMP_MAX);
  EXPECT_GT(costAt(g, 0.4, 0.0), costAt(g, 0.9, 0.0));   // 멀어질수록 비용이 준다 → 빠져나오는 쪽
}

TEST(PeopleLayer, DoesNotLowerOtherLayers)
{
  Costmap2D g = grid(0.05);
  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(g.worldToMap(0.6, 0.0, mx, my));   // 경사 자리
  g.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_TRUE(g.worldToMap(-0.6, 0.0, mx, my));
  g.setCost(mx, my, nav2_costmap_2d::NO_INFORMATION);
  PeopleSelector s(restaurantConfig());
  feed(s, {1}, 0.0, 1.0);
  paint(g, s.select(1.0, {track(1, 0.0, 0.0)}, {}, {}), 0.5);
  EXPECT_EQ(costAt(g, 0.6, 0.0), nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(costAt(g, -0.6, 0.0), nav2_costmap_2d::NO_INFORMATION);
}

TEST(PeopleLayer, SeatedGuestBesideAisleLeavesRoom)
{
  // 12/3 정답 지도 계산: 앉은 손님(의자 바깥, 통로 쪽) 중심에서 건너편 테이블까지 1.15 m (11곳 중 9곳).
  // 벽 0.35면 키운 몸(폭 0.737)이 지나갈 틈이 남는다. 개인 공간까지 벽(0.6)이면 닫힌다 - 그래서 개인 공간은 경사 비용
  const double far_y = 1.15;
  const auto body = rect(0.565 / 2 + 0.10, 0.537 / 2 + 0.10);
  auto passable = [&](double personal_space) {
      Costmap2D g = grid(0.025);
      for (unsigned int j = 0; j < g.getSizeInCellsY(); ++j) {
        for (unsigned int i = 0; i < g.getSizeInCellsX(); ++i) {
          double wx = 0.0;
          double wy = 0.0;
          g.mapToWorld(i, j, wx, wy);
          if (wy >= far_y) {
            g.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
          }
        }
      }
      PeopleConfig c = restaurantConfig();
      c.personal_space = personal_space;
      PeopleSelector s(c);
      feed(s, {9}, 0.0, 1.0);
      paint(g, s.select(1.0, {track(9, 0.0, 0.0)}, {}, {}), c.ramp_width);
      nav2_costmap_2d::FootprintCollisionChecker<Costmap2D *> checker(&g);
      // 손님 옆을 지나는 줄 x = -0.6 ~ 0.6 전부를 어떤 한 y로 지나갈 수 있나
      for (double y = 0.0; y <= far_y; y += 0.005) {
        bool ok = true;
        for (double x = -0.6; x <= 0.6 && ok; x += 0.05) {
          ok = checker.footprintCostAtPose(x, y, 0.0, body) < nav2_costmap_2d::LETHAL_OBSTACLE;
        }
        if (ok) {
          return true;
        }
      }
      return false;
    };
  EXPECT_TRUE(passable(0.10));
  EXPECT_FALSE(passable(0.35));
}

TEST(PeopleLayer, DrawnTrackHeldThroughFurnitureFlicker)
{
  // 앉은 손님 중심은 가구에서 0.20~0.25 m라 다리 점이 흔들리면 가구 대조(0.15 m)에 걸렸다 풀렸다 한다
  PeopleConfig c = restaurantConfig();
  c.hold_time = 1.5;
  PeopleSelector s(c);
  feed(s, {4}, 0.0, 1.0);
  bool near_chair = false;
  auto on_static = [&near_chair](double, double) {return near_chair;};
  auto shapes = s.select(1.0, {track(4, 0.0, 0.0)}, {}, on_static);
  ASSERT_EQ(shapes.size(), 1u);
  s.rememberDrawn(shapes);
  near_chair = true;   // 다음 메시지에서 가구 쪽으로 흔들림
  s.update(2.0, {4});
  const auto held = s.select(2.0, {track(4, 0.0, 0.0)}, {}, on_static);
  ASSERT_EQ(held.size(), 1u);   // 1.0 s: 아직 유지
  EXPECT_TRUE(held[0].held);
  s.rememberDrawn(held);        // 유지로 그린 것은 시계를 늘리지 않는다 (레이어가 매 주기 부른다)
  s.update(2.6, {4});
  EXPECT_TRUE(s.select(2.6, {track(4, 0.0, 0.0)}, {}, on_static).empty());    // 1.6 s: 가구로 본다
  // 한 번도 안 그린 트랙은 유지 없이 바로 뺀다
  PeopleSelector fresh(c);
  feed(fresh, {5}, 0.0, 1.0);
  EXPECT_TRUE(fresh.select(1.0, {track(5, 0.0, 0.0)}, {}, on_static).empty());
}
