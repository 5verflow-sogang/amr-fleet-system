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
const Pose kGuest{0.62, 2.35, 0.0, 2.3};               // t04 북동 의자에서 한 걸음 나와 로봇을 봄
// 직원 길 (realism_world.staff_paths 결과와 같은 모양)
const StaffPath kStallReach{"staff_stall_3", {{1.5, 5.614}}, 0, -M_PI / 2};
const StaffPath kStallOut{"staff_stall_3", {{1.5, 5.614}, {2.345, 5.614}, {2.345, 4.454}, {2.22, 4.3}}, 0, -M_PI / 2};
const StaffPath kReturn{"staff_return", {{0.0, -6.9}, {-0.45, -6.75}, {-0.45, -7.6}}, 1, M_PI / 2};

GuestLookup guest(bool there)
{
  return [there]() -> std::optional<Pose> {return there ? std::optional<Pose>(kGuest) : std::nullopt;};
}

double dist(const Pose & a, const Pose & b) {return std::hypot(a.x - b.x, a.y - b.y);}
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
  ASSERT_NE(station_at(kSt, 0.35 + 0.8, 2.9), nullptr);           // 0.8 m 벗어나 서도 (kStationFarR 1.0)
  EXPECT_EQ(station_at(kSt, 0.35 + 0.8, 2.9)->name, "t04");
  EXPECT_EQ(station_at(kSt, 0.35 + 1.1, 2.9), nullptr);
  EXPECT_EQ(station_at(kSt, 0.35, 1.8), nullptr);            // 1.0 m 밖
}

TEST(Handoff, DurationFromHashWithinContract)
{
  EXPECT_DOUBLE_EQ(unit_hash(""), 2166136261.0 / 4294967296.0);   // handoff_story.unit_hash와 같은 기준값
  EXPECT_DOUBLE_EQ(unit_hash("a"), 0xe40c292c / 4294967296.0);
  for (int i = 0; i < 50; ++i) {
    const double d = duration(Kind::kStallLoad, "k" + std::to_string(i), "loading");
    EXPECT_GE(d, 10.0); EXPECT_LT(d, 16.0);
  }
  EXPECT_EQ(duration(Kind::kTableLoad, "r1", "loading"), duration(Kind::kTableLoad, "r1", "loading"));
}

TEST(Handoff, StallStaffReachesOverCounter)
{
  Robot r;
  r.on_status("k1", 1, "docking", 10.0, kAtStall, "stall_3", kS);
  View v = r.update(10.5, kAtStall, guest(true));
  ASSERT_TRUE(v.food.shown);                                  // 카운터 직원 쪽에 담긴 음식
  EXPECT_NEAR(v.food.pose.z, 0.905, 1e-9);
  EXPECT_GT(v.food.pose.y, 5.0);
  r.on_status("k1", 1, "loading", 12.0, kAtStall, "stall_3", kS, &kStallReach);
  EXPECT_NEAR(r.done_at(), 12.0 + duration(Kind::kStallLoad, "k1", "loading"), 1e-9);
  EXPECT_GT(r.start(), 12.0);                                 // 알아채기까지 늦음
  EXPECT_EQ(r.staff(), "staff_stall_3");
  auto sp = r.staff_pose(r.start() - 0.1);
  ASSERT_TRUE(sp);
  EXPECT_NEAR(sp->second.x, 1.5, 1e-9); EXPECT_NEAR(sp->second.y, 5.614, 1e-9); EXPECT_EQ(sp->second.z, 0.0);
  // 놓는 동안: 제자리에서 몸을 내려 손을 뻗고, 로봇 쪽을 본다
  sp = r.staff_pose(r.done_at() - 0.2);
  ASSERT_TRUE(sp);
  EXPECT_EQ(sp->second.z, 1.0);
  EXPECT_NEAR(sp->second.x, 1.5, 1e-9); EXPECT_NEAR(sp->second.y, 5.614, 1e-9);
  EXPECT_NEAR(sp->second.yaw, -M_PI / 2, 0.05);
  v = r.update(r.done_at() + 0.01, kAtStall, guest(true));
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);                   // 쟁반 위
  EXPECT_EQ(r.cargo(), Robot::Cargo::kFood);
  r.on_status("k1", 1, "move_to_dropoff", r.done_at() + 2.0, kAtStall, "", kS);
  v = r.update(60.0, kAtTable, guest(true));
  EXPECT_NEAR(v.food.pose.x, tray(kAtTable).x, 1e-9);        // 로봇을 따라감
  EXPECT_FALSE(r.staff_pose(60.0));                           // 대본 끝: 제자리 (플러그인이 둔다)
}

TEST(Handoff, StallStaffWalksOutBesideRobot)
{
  Robot r;
  r.on_status("k1", 1, "docking", 0.0, kAtStall, "stall_3", kS);
  r.on_status("k2", 1, "loading", 10.0, kAtStall, "stall_3", kS, &kStallOut);
  EXPECT_GE(r.start(), 10.0);                                 // 대본이 매장 싣기 최소 10 s 안에 든다
  const double d = r.done_at();
  // 걷는 동안 그릇을 가슴 앞에 들고 간다
  double walk_t = -1;
  for (double t = r.start(); t < d; t += 0.05) {
    const auto sp = r.staff_pose(t);
    if (sp && std::abs(sp->second.x - 2.345) < 0.01 && sp->second.y < 5.2 && sp->second.y > 4.6) {walk_t = t; break;}
  }
  ASSERT_GT(walk_t, 0);
  View v = r.update(walk_t, kAtStall, guest(true));
  ASSERT_TRUE(v.food.shown);
  EXPECT_NEAR(v.food.pose.x, 2.345, 0.35);
  EXPECT_NEAR(v.food.pose.z, kCarryZ, 0.05);
  // 놓을 때: 로봇 옆 (2.22, 4.3), 로봇 쪽을 보고 손 뻗음 — 로봇 몸에서 0.4 m 넘게 떨어짐
  const auto sp = r.staff_pose(d - 0.1);
  ASSERT_TRUE(sp);
  EXPECT_NEAR(sp->second.x, 2.22, 1e-6); EXPECT_NEAR(sp->second.y, 4.3, 1e-6);
  EXPECT_EQ(sp->second.z, 1.0);
  EXPECT_NEAR(std::abs(sp->second.yaw), M_PI, 0.6);            // 쟁반(로봇 쪽 서남)을 본다
  EXPECT_GT(sp->second.x - 0.27 - kAtStall.x, 0.4);
  v = r.update(d + 0.01, kAtStall, guest(true));
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);
  // 출발 뒤 직원은 제자리로 걸어 돌아간다
  r.on_status("k2", 1, "move_to_dropoff", d + 2.0, kAtStall, "", kS);
  ASSERT_TRUE(r.staff_pose(d + 3.0));
  const double end = r.staff_busy_until();
  const auto back = r.staff_pose(end - 1e-3);
  ASSERT_TRUE(back);
  EXPECT_NEAR(back->second.x, 1.5, 1e-3); EXPECT_NEAR(back->second.y, 5.614, 1e-3);
}

TEST(Handoff, GuestStepsAndTakesFoodToTable)
{
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(30.0, kAtStall, guest(true));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  const double s = r.start();
  EXPECT_NEAR(r.done_at() - s, kGDone, 1e-9);
  View v = r.update(s + kGX1 - 0.2, kAtTable, guest(true));
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);                   // 아직 쟁반
  v = r.update(s + kGX2, kAtTable, guest(true));
  EXPECT_NEAR(v.food.pose.x, hand_of(kGuest).x, 1e-6);       // 손님 손
  EXPECT_LT(dist(hand_of(kGuest), tray(kAtTable)), 0.45);     // 한 걸음 나와 손이 쟁반 가까이
  v = r.update(s + kGX3 + 0.01, kAtTable, guest(true));
  EXPECT_FALSE(v.food.shown);
  ASSERT_TRUE(v.food_left.shown);                             // 식탁 로봇 쪽 끝
  EXPECT_NEAR(v.food_left.pose.z, 0.732, 1e-9);
  EXPECT_NEAR(v.food_left.pose.y, 1.7 + 0.6 - kMargin, 1e-9);
  v = r.update(s + kGX3 + kHoldS + 1.0, kAtTable, guest(true));
  EXPECT_FALSE(v.food_left.shown);
}

TEST(Handoff, NoGuestKeepsFoodOnTray)
{
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(30.0, kAtStall, guest(false));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  View v = r.update(r.start() + kGX3 + 1.0, kAtTable, guest(false));
  EXPECT_TRUE(r.missing());
  ASSERT_TRUE(v.food.shown);
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);
  EXPECT_FALSE(v.food_left.shown);
}

// 12/5 총괄 A: 단계 시작 때 손님이 없다가 늦게 와 손을 뻗으면 그때부터 그릇을 옮긴다 (그 전에는 쟁반 위에 그대로)
TEST(Handoff, LateGuestTakesFoodWhenReaching)
{
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(30.0, kAtStall, guest(false));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  View v = r.update(r.start() + kGX1, kAtTable, guest(false));
  EXPECT_TRUE(r.missing());
  ASSERT_TRUE(v.food.shown);
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);
  v = r.update(r.start() + kGX1 + 0.1, kAtTable, guest(false));     // kRelookS 안: 다시 안 찾음
  const double tl = 90.0;                                            // 늦은 손님이 손을 뻗고 있다
  v = r.update(tl, kAtTable, guest(true));
  EXPECT_TRUE(r.late());
  EXPECT_NEAR(r.start(), tl - kGDip - 0.05, 1e-9);
  EXPECT_NEAR(v.food.pose.z, kTrayZ, 1e-9);                          // 손에 닿기 전
  v = r.update(r.start() + kGX3 + 0.01, kAtTable, guest(true));
  EXPECT_FALSE(v.food.shown);
  ASSERT_TRUE(v.food_left.shown);                                    // 식탁 위에 놓였다
}

// 12/5 총괄 1~3 (연우 (가)): 나온 직원이 로봇 출발을 막지 않는다. 로봇은 신호 + handoff_leave_s(2 s)에 떠난다.
// 사람 대기(stop_reason WAIT_GUEST) = 길 앞 2.0 m 안, 길에서 몸 반폭 0.27 + 0.45 = 0.72 m 안인 사람 트랙.
// 떠나는 길은 정차 자리 → 배달 테이블 직선으로 본다 (직원 쪽으로 가장 가까운 동남쪽 t05 (3.4, 2.9)).
// 이웃 stall_4 (4.5, 4.0) 로봇이 서쪽 t04 (0.35, 2.9)로 떠나는 길도 직원 대본 내내 본다.
TEST(Handoff, WalkOutStaffClearsDepartingRobots)
{
  auto side = [](double ox, double oy, double gx, double gy, const Pose & p, double & along) {
      const double dx = gx - ox, dy = gy - oy, l = std::hypot(dx, dy);
      const double rx = p.x - ox, ry = p.y - oy;
      along = (rx * dx + ry * dy) / l;
      return std::fabs(rx * dy - ry * dx) / l;
    };
  for (const char * task : {"a1", "k7", "sst153", "q2"}) {
    Robot r;
    r.on_status(task, 1, "loading", 0.0, kAtStall, "stall_3", kS, &kStallOut);
    const double leave = r.done_at() + 2.0;
    for (double t = r.start(); t <= r.staff_busy_until(); t += 0.05) {
      auto sp = r.staff_pose(t);
      if (!sp) {continue;}
      const Pose p = sp->second;
      double along = 0.0;
      // 싣는 동안 로봇 옆에 서도 몸이 로봇 모서리(0.39)에 닿지 않는다
      EXPECT_GT(std::hypot(p.x - 1.5, p.y - 4.0), 0.39 + 0.25 + 0.1) << task << " t " << t;
      if (t >= leave) {
        // 떠날 때 로봇 모서리(0.39) + 몸(0.25) + 여유 0.25. 카운터 끝 칸으로 돌아가는 길(12/5)은 +2 s에 칸 입구(0.96 m)라
        // 옛 틈 길(1.16 m)보다 가깝다 — 둘 다 안전 노드 근접 저속(식당 0.4 m) 밖, 바깥 경고(1.5 m) 안으로 같은 띠
        EXPECT_GT(std::hypot(p.x - 1.5, p.y - 4.0), 0.39 + 0.25 + 0.25) << task << " t " << t;
        const double lat = side(1.5, 4.0, 3.4, 2.9, p, along);
        EXPECT_TRUE(along <= 0.0 || along >= 2.0 || lat > 0.8) << task << " t " << t << " 옆 " << lat;
      }
      const double lat4 = side(4.5, 4.0, 0.35, 2.9, p, along);
      EXPECT_TRUE(along <= 0.0 || along >= 2.0 || lat4 > 0.8) << task << " t " << t << " stall_4 옆 " << lat4;
    }
  }
}

// 로봇이 정차 자리에서 비켜 서면(Nav2 도착 0.25 m + 위치 오차) 직원도 실제 로봇 옆에 선다. 카운터 쪽으로는 안 따라간다
TEST(Handoff, WalkOutStaffFollowsActualRobotStop)
{
  StaffPath path = kStallOut;
  path.anchored = true; path.ax = 1.5; path.ay = 4.0; path.ayaw = M_PI / 2;
  struct Case {double dx, dy, ex, ey;};
  for (const Case & c : {Case{0.0, 0.0, 2.22, 4.3}, Case{0.25, -0.2, 2.47, 4.1}, Case{-0.25, 0.15, 1.97, 4.3}}) {
    Robot r;
    const Pose at{1.5 + c.dx, 4.0 + c.dy, 0.0, M_PI / 2};
    r.on_status("k1", 1, "loading", 0.0, at, "stall_3", kS, &path);
    const auto sp = r.staff_pose(r.done_at() - 0.1);
    ASSERT_TRUE(sp);
    EXPECT_NEAR(sp->second.x, c.ex, 1e-6) << c.dx << " " << c.dy;
    EXPECT_NEAR(sp->second.y, c.ey, 1e-6) << c.dx << " " << c.dy;
    EXPECT_GT(std::hypot(sp->second.x - at.x, sp->second.y - at.y), 0.39 + 0.25 + 0.05);   // 로봇 모서리에 안 닿음
    EXPECT_LT(sp->second.y + 0.25, 4.63);                                                  // 카운터 앞면 안 넘음
  }
}

// 12/5 총괄 3: 매장 직원은 주방 윗면(뒤)에서 음식을 집어 들고 나온다. 로봇이 닿을 때 카운터에 쟁반이 미리 생기지 않는다
TEST(Handoff, StallStaffFetchesFoodFromKitchen)
{
  const std::vector<Surface> s{kS[0], {1.5, 7.63, -M_PI / 2, 0.37, 1.145, 0.9}};   // + 주방 (1.5, 7.63)
  const StaffPath p{"staff_stall_3", {{1.5, 5.614}, {1.5, 6.95}, {2.345, 5.614}, {2.345, 4.454}, {2.22, 4.3}}, 1, -M_PI / 2};
  for (const char * task : {"a1", "k7", "sst153", "x9", "q2", "m5"}) {
    Robot r;
    r.on_status(task, 1, "docking", 0.0, kAtStall, "stall_3", s, &p);
    View v = r.update(1.0, kAtStall, guest(false));
    EXPECT_FALSE(v.food.shown) << task;                       // 카운터에 미리 안 생김
    r.on_status(task, 1, "loading", 5.0, kAtStall, "stall_3", s, &p);
    EXPECT_GE(r.start(), 5.0) << task;                        // 대본이 매장 싣기 최소 10 s 안에 든다
    v = r.update(r.start() + 0.01, kAtStall, guest(false));
    ASSERT_TRUE(v.food.shown) << task;
    EXPECT_GT(v.food.pose.y, 7.26) << task;                   // 주방 윗면 위
    EXPECT_NEAR(v.food.pose.z, 0.905, 1e-9);
    bool kitchen = false, carried_out = false;
    for (double t = r.start(); t < r.done_at(); t += 0.05) {
      const auto sp = r.staff_pose(t);
      ASSERT_TRUE(sp) << task;
      v = r.update(t, kAtStall, guest(false));
      if (std::abs(sp->second.y - 6.95) < 1e-6) {kitchen = true;}
      if (sp->second.y < 5.0 && v.food.shown && v.food.pose.z > 1.0) {carried_out = true;}   // 들고 나옴
      // 윗면(주방 0.905) 위가 아니면 직원 손 가까이 있다 (손 없이 떠다니지 않음). 쟁반(1.06)에 놓을 때도 직원 옆
      if (v.food.shown && std::abs(v.food.pose.z - 0.905) > 1e-6) {
        EXPECT_LE(std::hypot(v.food.pose.x - sp->second.x, v.food.pose.y - sp->second.y), 0.9) << task << " t " << t;
      }
    }
    EXPECT_TRUE(kitchen) << task; EXPECT_TRUE(carried_out) << task;
    // 돌아갈 때는 주방에 들르지 않고 제자리로
    for (double t = r.done_at(); t <= r.staff_busy_until(); t += 0.05) {
      const auto sp = r.staff_pose(t);
      if (sp) {EXPECT_LT(sp->second.y, 5.7) << task << " t " << t;}
    }
  }
}

TEST(Handoff, ReturnRoundTrip)
{
  Robot r;
  r.on_status("r1", 1, "loading", 0.0, kAtTable, "t04", kS);
  View v = r.update(1.0, kAtTable, guest(true));
  ASSERT_TRUE(v.dirty.shown);                                 // 다 먹은 그릇이 식탁 위에
  EXPECT_NEAR(v.dirty.pose.z, 0.732, 1e-9);
  EXPECT_FALSE(v.food.shown);
  v = r.update(r.start() + kGX3 + 0.01, kAtTable, guest(true));
  EXPECT_NEAR(v.dirty.pose.z, kTrayZ, 1e-9);
  r.on_status("r1", 1, "move_to_dropoff", 30.0, kAtTable, "", kS);
  r.on_status("r1", 1, "unloading", 60.0, kAtReturn, "return_1", kS, &kReturn);
  EXPECT_EQ(r.staff(), "staff_return");
  EXPECT_GE(r.start(), 60.0);
  // 받을 때는 로봇 옆 (-0.45, -6.75)에서 로봇을 보고, 넣을 때는 선반 옆 (-0.45, -7.6)에서 선반을 본다
  bool took = false, put = false;
  for (double t = r.start(); t < r.done_at(); t += 0.05) {
    const auto sp = r.staff_pose(t);
    if (!sp || sp->second.z < 0.5) {continue;}
    if (std::abs(sp->second.y + 6.75) < 1e-6) {took = true; EXPECT_NEAR(std::abs(sp->second.yaw), M_PI, 0.6);}
    if (std::abs(sp->second.y + 7.6) < 1e-6) {put = true; EXPECT_NEAR(std::abs(sp->second.yaw), M_PI, 0.3);}
  }
  EXPECT_TRUE(took); EXPECT_TRUE(put);
  v = r.update(r.done_at() + 0.01, kAtReturn, guest(true));
  EXPECT_FALSE(v.dirty.shown);
  ASSERT_TRUE(v.dirty_left.shown);                            // 선반 위
  EXPECT_NEAR(v.dirty_left.pose.z, 0.94, 1e-9);
  EXPECT_LT(v.dirty_left.pose.y, -7.3);
}

TEST(Handoff, BusyStaffLeavesDishesOnly)
{
  Robot r;
  r.on_status("r2", 1, "unloading", 60.0, kAtReturn, "return_1", kS, &kReturn, 70.0);   // 직원은 70 s까지 다른 로봇
  EXPECT_EQ(r.staff(), "");
  View v = r.update(r.done_at() + 0.01, kAtReturn, guest(true));
  EXPECT_TRUE(v.dirty_left.shown);
}

TEST(Handoff, RobotLeavesEarly)
{
  // 직원: 떠나는 순간 쟁반에 놓은 것으로. 손님: 손에 닿기 전이면 안 받은 것으로 (음식은 쟁반에)
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS, &kStallOut);
  r.on_status("k1", 1, "move_to_dropoff", 2.0, kAtStall, "", kS);
  EXPECT_EQ(r.cargo(), Robot::Cargo::kFood);
  EXPECT_FALSE(r.staff_pose(3.0));                            // 대본 중간에 끊김: 제자리
  r.on_status("k1", 1, "unloading", 30.0, kAtTable, "t04", kS);
  r.on_status("k1", 2, "", 32.0, kAtTable, "", kS);
  View v = r.update(33.0, kAtTable, guest(true));
  EXPECT_TRUE(v.food.shown);
  EXPECT_FALSE(v.food_left.shown);
}

TEST(Handoff, RepeatedReportsIgnored)
{
  Robot r;
  r.on_status("k1", 1, "loading", 10.0, kAtStall, "stall_3", kS, &kStallReach);
  const double done = r.done_at();
  r.on_status("k1", 1, "loading", 11.5, kAtStall, "stall_3", kS, &kStallReach);   // 시작 시각 안 바뀜
  EXPECT_EQ(r.done_at(), done);
  r.update(done + 0.01, kAtStall, guest(true));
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
