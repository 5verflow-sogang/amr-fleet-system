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
const StaffPath kReturn{"staff_return", {{0.0, -6.9}, {-0.45, -6.75}, {-0.45, -7.1}}, 1, M_PI / 2};

GuestLookup guest(bool there)
{
  return [there](std::string *) -> std::optional<Pose> {return there ? std::optional<Pose>(kGuest) : std::nullopt;};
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

// 0.05 s마다 update (플러그인은 1 kHz로 부른다. 손님이 몸을 다 돌려 멈춘 것을 보고 놓는다 — C안)
template <class G, class B = BodyLookup>
View step_to(Robot & r, double from, double to, const Pose & robot, const G & guest, const B & body = nullptr)
{
  View v;
  for (double t = from; t <= to + 1e-9; t += 0.05) {v = r.update(t, robot, guest, body);}
  return v;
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
  // 12/5 총괄 4: 받은 음식은 손에 든 채 의자로 돌아가고, 앉을 때 자기 자리 앞 식탁에 내려놓는다
  v = r.update(s + kGUndip - 0.05, kAtTable, guest(true));
  EXPECT_NEAR(v.food.pose.x, hand_of(kGuest).x, 1e-6);       // 아직 손에
  EXPECT_FALSE(r.take_placed());
  v = r.update(s + kGDone - 0.05, kAtTable, guest(true));
  EXPECT_NEAR(v.food.pose.x, held_of(kGuest, 0.0).x, 1e-6);  // 가슴 앞에 들고
  EXPECT_NEAR(v.food.pose.z, kCarryZ, 1e-6);
  v = step_to(r, s + kGDone, s + guest_place_el(M_PI) + kXferS + 0.01, kAtTable, guest(true));
  EXPECT_FALSE(v.food.shown);
  const auto placed = r.take_placed();
  ASSERT_TRUE(placed);                                        // 손님 바로 앞 식탁 가장자리 (0.62, 2.35)에서 가장 가까운 점
  EXPECT_NEAR(placed->x, 0.35 + 0.375 - kMargin, 1e-9);
  EXPECT_NEAR(placed->y, 1.7 + 0.6 - kMargin, 1e-9);
  EXPECT_NEAR(placed->z, 0.732, 1e-9);
  EXPECT_FALSE(r.take_placed());                              // 한 번만
  EXPECT_FALSE(v.food_left.shown);                            // 로봇 모델로는 안 남긴다 (식탁 접시 자리 Tables)
}

// 받은 손님 몸을 이름으로 따라간다: 의자로 돌아가 앉은 자리 앞에 놓는다
TEST(Handoff, GuestCarriesFoodBackToSeat)
{
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(30.0, kAtStall, guest(true));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  const double s = r.start();
  const Pose seat{0.62, 1.4, 0.0, M_PI};                     // t04 남동 의자, 식탁(서쪽)을 봄
  std::string asked;
  const GuestLookup named = [](std::string * n) -> std::optional<Pose> {if (n) {*n = "g04_se";} return kGuest;};
  const BodyLookup body = [&](const std::string & n) -> std::optional<Pose> {asked = n; return seat;};
  r.update(s + kGX1 + 0.01, kAtTable, named, body);
  View v = r.update(s + kGDone - 0.05, kAtTable, named, body);
  EXPECT_EQ(asked, "g04_se");
  EXPECT_NEAR(v.food.pose.x, held_of(seat, 0.0).x, 1e-6);
  step_to(r, s + kGDone, s + guest_place_el(M_PI) + kXferS + 0.01, kAtTable, named, body);
  const auto placed = r.take_placed();
  ASSERT_TRUE(placed);
  EXPECT_NEAR(placed->x, 0.35 + 0.375 - kMargin, 1e-9);
  EXPECT_NEAR(placed->y, 1.4, 1e-9);
}

// 식탁 접시: 로봇과 따로 남고, 같은 식탁 다음 배달도 앞 접시를 남긴다. 일행이 kTableEmptyS 넘게 비우면 치운다
TEST(Handoff, TablePlatesStayUntilPartyLeaves)
{
  Tables tb;
  EXPECT_EQ(tb.place("t04", 1, Pose{0.575, 2.15, 0.732, 0}, 10.0), 1);
  EXPECT_EQ(tb.place("t04", 1, Pose{0.575, 1.4, 0.732, 0}, 20.0), 0);   // 같은 모양 자리가 차 있으면 빈 자리
  const auto here = [](double, double) {return true;};
  const auto gone = [](double, double) {return false;};
  tb.tick(100.0, here);
  EXPECT_TRUE(tb.slot("t04", 1).shown); EXPECT_TRUE(tb.slot("t04", 0).shown);
  tb.tick(101.0, gone);                                       // 물 뜨러 잠깐: 남긴다
  tb.tick(101.0 + kTableEmptyS - 1.0, gone);
  EXPECT_TRUE(tb.slot("t04", 0).shown);
  tb.tick(102.0 + kTableEmptyS - 1.0, here);                  // 돌아옴: 다시 셈
  tb.tick(103.0 + kTableEmptyS, gone);
  EXPECT_TRUE(tb.slot("t04", 0).shown);
  tb.tick(104.0 + 2 * kTableEmptyS, gone);                    // 떠남
  EXPECT_FALSE(tb.slot("t04", 0).shown); EXPECT_FALSE(tb.slot("t04", 1).shown);
  // 회수: 가장 최근 접시를 가져간다
  tb.place("t05", 0, Pose{3.4, 2.15, 0.732, 0}, 1.0);
  tb.place("t05", 2, Pose{3.6, 2.15, 0.732, 0}, 2.0);
  const auto took = tb.take("t05");
  ASSERT_TRUE(took); EXPECT_NEAR(took->x, 3.6, 1e-9);
  EXPECT_FALSE(tb.slot("t05", 2).shown); EXPECT_TRUE(tb.slot("t05", 0).shown);
  EXPECT_FALSE(tb.take("t09"));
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
  EXPECT_FALSE(r.take_placed());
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
  v = step_to(r, r.start() + kGDone, r.start() + guest_place_el(M_PI) + kXferS + 0.01, kAtTable, guest(true));
  EXPECT_FALSE(v.food.shown);
  EXPECT_TRUE(r.take_placed());                                      // 식탁 위에 놓였다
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
  // 받을 때는 로봇 옆 (-0.45, -6.75)에서 로봇을 보고, 넣을 때는 선반 옆 카운터 앞 (-0.45, -7.1)에서 선반 쪽(서남)을 본다
  bool took = false, put = false;
  for (double t = r.start(); t < r.done_at(); t += 0.05) {
    const auto sp = r.staff_pose(t);
    if (!sp || sp->second.z < 0.5) {continue;}
    if (std::abs(sp->second.y + 6.75) < 1e-6) {took = true; EXPECT_NEAR(std::abs(sp->second.yaw), M_PI, 0.6);}
    if (std::abs(sp->second.y + 7.1) < 1e-6) {put = true; const double y = wrap(sp->second.yaw); EXPECT_LT(y, -M_PI / 2); EXPECT_GT(y, -M_PI + 0.1);}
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
  EXPECT_FALSE(r.take_placed());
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

// 12/5 총괄 1 (시안): 한가한 퇴식구 직원. 주기마다 움직이고, 로봇이 가까우면 제자리에서 그쪽으로 천천히 돈다
TEST(Handoff, IdleStaffMovesAndWatchesRobots)
{
  const Pose home{0.0, -6.9, 0.0, M_PI / 2};
  const std::vector<Pose> spots{{-0.45, -7.1, 0.0, -2.55}, {0.45, -7.1, 0.0, -0.59}};
  for (auto st : {Idle::Style::kTidy, Idle::Style::kLook}) {
    Idle idle("staff_return", home, spots, st);
    double moved = 0, turned = 0, vmax = 0; bool dipped = false; Pose last = idle.at(0.0, 0.0, std::nullopt);
    for (double t = 1.0 / 30; t < 2 * kIdlePeriodS; t += 1.0 / 30) {
      const Pose p = idle.at(t, 1.0 / 30, std::nullopt);
      const double d = std::hypot(p.x - last.x, p.y - last.y);
      moved += d; vmax = std::max(vmax, d * 30); turned += std::abs(wrap(p.yaw - last.yaw)); dipped |= p.z > 0.5;
      last = p;
    }
    EXPECT_TRUE(dipped);                                      // 손을 넣어 정리
    EXPECT_GT(turned, 1.0);                                   // 몸 방향을 바꾼다
    EXPECT_LE(vmax, kWalk + 1e-6);                            // 걷기 속도 안
    if (st == Idle::Style::kTidy) {EXPECT_GT(moved, 1.5);} else {EXPECT_LT(moved, 1e-6);}
  }
  // 로봇이 3.5 m 안: 제자리에서 그쪽으로, kIdleTurnRate로 돈다 (한 번에 튀지 않음)
  Idle idle("staff_return", home, spots, Idle::Style::kLook);
  double t = 0.0;
  for (; t < 60.0; t += 1.0 / 30) {                           // 둘러보기 동작이 끝난 제자리 순간을 찾는다
    const Pose p = idle.at(t, 1.0 / 30, std::nullopt);
    if (std::abs(wrap(p.yaw - home.yaw)) < 1e-3 && p.z < 0.5 && std::fmod(t - unit_hash("staff_return") * kIdlePeriodS + 300.0, kIdlePeriodS) > 20.0) {break;}
  }
  const std::pair<double, double> robot{-1.15, -6.6};         // 퇴식구 정차 자리 (서쪽 위)
  const double want = std::atan2(-6.6 + 6.9, -1.15);
  Pose p = idle.at(t + 1.0 / 30, 1.0 / 30, robot);
  EXPECT_LE(std::abs(wrap(p.yaw - home.yaw)), kIdleTurnRate / 30 + 1e-6);
  for (int i = 2; i < 60; ++i) {p = idle.at(t + i / 30.0, 1.0 / 30, robot);}
  EXPECT_NEAR(wrap(p.yaw - want), 0.0, 1e-3);
}

// 한가할 때 제자리 밖에 있던 직원은 주고받기 대본을 거기서 시작한다 (제자리로 튀지 않음)
TEST(Handoff, StaffScriptStartsWhereStaffIs)
{
  Robot r;
  const Pose at{-0.45, -7.1, 0.0, -2.55};
  r.on_status("r1", 1, "unloading", 60.0, kAtReturn, "return_1", kS, &kReturn, 0.0, &at);
  const auto sp = r.staff_pose(r.start());
  ASSERT_TRUE(sp);
  EXPECT_NEAR(sp->second.x, at.x, 1e-6); EXPECT_NEAR(sp->second.y, at.y, 1e-6);
  EXPECT_LT(r.start(), r.done_at());
}

// 새 눈 검토 12/5: 회수 로봇이 왔는데 손님이 안 건네고 떠나면, 식탁에서 빌린 접시는 같은 자리에 그대로
TEST(Handoff, UncollectedPlateStaysOnTable)
{
  Tables tb;
  tb.place("t04", 2, Pose{0.575, 2.15, 0.732, 0}, 10.0);
  Robot r;
  r.on_status("c1", 1, "loading", 50.0, kAtTable, "t04", kS);
  ASSERT_EQ(r.active(), Kind::kTableLoad);
  const auto took = tb.take_slot("t04");
  ASSERT_TRUE(took); EXPECT_EQ(took->first, 2);
  r.use_table_src(took->second);
  EXPECT_FALSE(tb.slot("t04", 2).shown);
  r.update(51.0, kAtTable, guest(false));
  r.on_status("c1", 1, "move_to_pickup", 52.0, kAtTable, "t04", kS);   // 손님 손 닿기 전에 떠남
  EXPECT_NE(r.cargo(), Robot::Cargo::kDirty);
  const auto back = r.take_unused_table_src();
  ASSERT_TRUE(back); EXPECT_EQ(back->first, "t04");
  tb.put_back(back->first, took->first, back->second, 52.0);
  EXPECT_TRUE(tb.slot("t04", 2).shown); EXPECT_NEAR(tb.slot("t04", 2).pose.x, 0.575, 1e-9);
  EXPECT_FALSE(r.take_unused_table_src());                      // 한 번만
}

// 새 눈 검토 12/5: 한가 동작 고리 중간에 일을 하고 돌아오면, 그 고리의 남은 동작으로 순간이동하지 않고 제자리에서 다음 고리를 기다린다
TEST(Handoff, IdleResumesAtHomeAfterTask)
{
  const Pose home{0.0, -6.9, 0.0, M_PI / 2};
  const std::vector<Pose> spots{{-0.45, -7.1, 0.0, -2.55}, {0.45, -7.1, 0.0, -0.59}};
  Idle idle("staff_return", home, spots, Idle::Style::kTidy);
  double t = 0.0; Pose p = home;
  for (; t < 2 * kIdlePeriodS; t += 1.0 / 30) {                // 선반 옆에 가 있는 순간
    p = idle.at(t, 1.0 / 30, std::nullopt);
    if (std::hypot(p.x - home.x, p.y - home.y) > 0.45) {break;}
  }
  ASSERT_GT(std::hypot(p.x - home.x, p.y - home.y), 0.45);
  idle.pause(-1.0);                                             // 일 대본 중 (고리 한가운데)
  const Pose q = idle.at(t + 1.0 / 30, 1.0 / 30, std::nullopt);
  EXPECT_LT(std::hypot(q.x - home.x, q.y - home.y), 1e-6);
  EXPECT_LE(std::abs(wrap(q.yaw - (-1.0))), kIdleScriptTurnRate / 30 + 1e-6);   // 방향도 튀지 않고 돌기 시작
  double moved = 0; Pose last = q;
  for (double u = t + 2.0 / 30; u < t + 2 * kIdlePeriodS; u += 1.0 / 30) {
    const Pose s = idle.at(u, 1.0 / 30, std::nullopt);
    moved += std::hypot(s.x - last.x, s.y - last.y); last = s;
  }
  EXPECT_GT(moved, 1.0);                                        // 다음 고리부터 다시 정리하러 간다
}

// 12/5 총괄 ③: 한가 동작은 사람 속도로 돈다 — 대본 돌기 180°/s, 로봇 쪽 돌아보기 kIdleTurnRate (약 70°/s) 넘지 않음
TEST(Handoff, IdleTurnsAtHumanSpeed)
{
  const Pose home{0.0, -6.9, 0.0, M_PI / 2};
  const std::vector<Pose> spots{{-0.45, -7.1, 0.0, -2.55}, {0.45, -7.1, 0.0, -0.59}};
  for (auto st : {Idle::Style::kTidy, Idle::Style::kLook}) {
    Idle idle("staff_return", home, spots, st);
    Pose last = idle.at(0.0, 0.0, std::nullopt);
    double wmax = 0.0;
    for (double t = 1.0 / 30; t < 3 * kIdlePeriodS; t += 1.0 / 30) {
      const Pose p = idle.at(t, 1.0 / 30, std::nullopt);
      wmax = std::max(wmax, std::abs(wrap(p.yaw - last.yaw)) * 30); last = p;
    }
    EXPECT_LE(wmax, kIdleScriptTurnRate + 1e-6);
  }
  EXPECT_LE(kIdleTurnRate, 1.6);                                // 90°/s 이하
}

// 쟁반들기_명세_v1: 든 쟁반 자리·방향은 Hold로 바꾼다 (기본 = 예전 가슴 앞 0.30 m·1.02 m·몸 방향). 손 뻗으면(r 1) 늘 손 끝
TEST(Handoff, HoldPoseConfigurable)
{
  const Pose b{1.0, 2.0, 0.0, M_PI / 2};
  const Pose d = held_of(b, 0.0);
  EXPECT_NEAR(d.x, 1.0, 1e-9); EXPECT_NEAR(d.y, 2.0 + kCarryFwd, 1e-9); EXPECT_NEAR(d.z, kCarryZ, 1e-9); EXPECT_NEAR(d.yaw, M_PI / 2, 1e-9);
  const Hold h{0.32, 0.99, 0.1, M_PI / 2};                    // 앞 0.32·높이 0.99·왼쪽 0.1, 긴 변을 몸 좌우로
  const Pose a = held_of(b, 0.0, h);
  EXPECT_NEAR(a.x, 1.0 - 0.1, 1e-9); EXPECT_NEAR(a.y, 2.32, 1e-9); EXPECT_NEAR(a.z, 0.99, 1e-9);
  EXPECT_NEAR(wrap(a.yaw - M_PI), 0.0, 1e-9);
  const Pose f = held_of(b, 1.0, h);
  EXPECT_NEAR(f.y, 2.0 + kHandFwd, 1e-9); EXPECT_NEAR(f.z, kHandZ, 1e-9); EXPECT_NEAR(f.x, 1.0, 1e-9); EXPECT_NEAR(f.yaw, M_PI / 2, 1e-9);
  // 옮기는 동안 방향도 고르게 돈다 (예전엔 시작에 도착 방향으로 튐)
  const Pose m = carry(Pose{0, 0, 1, 0.0}, Pose{1, 0, 1, M_PI / 2}, 0.5, 0.0);
  EXPECT_NEAR(m.yaw, M_PI / 4, 1e-9);
  // 로봇에 넣으면 대본 그릇 자리가 따른다
  Robot r; r.set_hold(h);
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS, &kStallOut);
  bool seen = false;
  for (double t = r.start(); t < r.done_at(); t += 0.05) {
    const View v = r.update(t, kAtStall, guest(false));
    const auto sp = r.staff_pose(t);
    if (v.food.shown && sp && sp->second.z < 0.5 && std::abs(v.food.pose.z - 0.99) < 1e-6) {seen = true; break;}
  }
  EXPECT_TRUE(seen);
}

// 쟁반 들기 신호 (12/5 연우 A안, guest-mix 신호 설계): 그릇이 손에 있는 동안만 든 사람 이름
TEST(Handoff, HolderWhileCarrying)
{
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS, &kStallOut);
  double first = -1, last = -1;
  for (double t = 0.0; t < r.done_at() + 5.0; t += 0.05) {
    r.update(t, kAtStall, guest(false));
    if (!r.holder().empty()) {
      EXPECT_EQ(r.holder(), "staff_stall_3"); EXPECT_TRUE(r.holder_is_staff());
      if (first < 0) {first = t;}
      last = t;
    }
  }
  ASSERT_GT(first, 0.0); EXPECT_GT(last - first, 1.0);
  EXPECT_TRUE(r.holder().empty());                             // 다 실은 뒤엔 없음
  // 손님: 받기 시작부터 식탁에 놓기 시작할 때까지(뒷걸음 끝 뒤 몸이 멈추면), 이름은 찾은 손님 몸
  Robot g;
  g.on_status("k2", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  g.update(30.0, kAtStall, guest(false));
  g.on_status("k2", 1, "unloading", 50.0, kAtTable, "t04", kS);
  const GuestLookup named = [](std::string * n) -> std::optional<Pose> {if (n) {*n = "g04_ne";} return kGuest;};
  bool held = false;
  for (double t = 50.0; t < g.start() + kGDone + kXferS + 1.0; t += 0.05) {
    g.update(t, kAtTable, named);
    if (t < g.start() + kGX1 - 0.1) {EXPECT_TRUE(g.holder().empty()) << t;}
    if (t > g.start() + kGX2 && t < g.start() + kGStepBack1) {EXPECT_EQ(g.holder(), "g04_ne") << t; EXPECT_FALSE(g.holder_is_staff()); held = true;}
  }
  EXPECT_TRUE(held);
  EXPECT_TRUE(g.holder().empty());
}

// 12/5 총괄 안전 검토 ③: 로봇이 3.5 m 안이면 tidy 고리를 시작하지 않는다 (제자리에서 로봇을 봄)
TEST(Handoff, IdleTidyWaitsWhileRobotNear)
{
  const Pose home{0.0, -6.9, 0.0, M_PI / 2};
  const std::vector<Pose> spots{{-0.45, -7.1, 0.0, -2.55}, {0.45, -7.1, 0.0, -0.59}};
  const std::pair<double, double> docked{-1.15, -6.6};
  Idle idle("staff_return", home, spots, Idle::Style::kTidy);
  double far = 0.0;
  for (double t = 0.0; t < 3 * kIdlePeriodS; t += 1.0 / 30) {
    const Pose p = idle.at(t, 1.0 / 30, docked);
    far = std::max(far, std::hypot(p.x - home.x, p.y - home.y));
  }
  EXPECT_LT(far, 1e-6);
  // 로봇이 떠나면 다음 고리부터 다시 나간다
  double moved = 0.0;
  for (double t = 3 * kIdlePeriodS; t < 5 * kIdlePeriodS; t += 1.0 / 30) {
    const Pose p = idle.at(t, 1.0 / 30, std::nullopt);
    moved = std::max(moved, std::hypot(p.x - home.x, p.y - home.y));
  }
  EXPECT_GT(moved, 0.45);
}

// 12/5 총괄 안전 검토 ②: 퇴식구 로봇이 정차 자리에서 0.25 m 안·방향 ±0.2 rad 어긋나 서도, 직원 몸(0.25)이 차체(0.6×0.5)에
// 0.1 m 넘게 떨어진다 — 받는 자리는 로봇을 따라가고, 선반 옆 자리는 로봇이 직원 쪽으로 오면 비키고, 돌아갈 때 로봇 옆을 안 지난다
TEST(Handoff, ReturnStaffClearsOffsetRobot)
{
  auto rect = [](const Pose & r, double x, double y) {
      const double dx = x - r.x, dy = y - r.y, c = std::cos(r.yaw), s = std::sin(r.yaw);
      const double lx = std::abs(c * dx + s * dy) - 0.3, ly = std::abs(-s * dx + c * dy) - 0.25;
      return std::hypot(std::max(lx, 0.0), std::max(ly, 0.0)) + std::min(std::max(lx, ly), 0.0);
    };
  StaffPath p = kReturn; p.anchored = true; p.ax = -1.15; p.ay = -6.6; p.ayaw = -M_PI / 2;
  double worst = 1e9;
  for (double ox = -0.25; ox <= 0.25 + 1e-9; ox += 0.125) {
    for (double oy = -0.25; oy <= 0.25 + 1e-9; oy += 0.125) {
      for (double oa : {-0.2, 0.0, 0.2}) {
        if (std::hypot(ox, oy) > 0.25 + 1e-9) {continue;}
        const Pose rp{-1.15 + ox, -6.6 + oy, 0.0, -M_PI / 2 + oa};
        Robot r;
        r.on_status("r1", 1, "unloading", 0.0, rp, "return_1", kS, &p);
        for (double t = 0.0; t < r.staff_busy_until() + 0.5; t += 0.05) {
          r.update(t, rp, guest(false));
          if (const auto sp = r.staff_pose(t)) {worst = std::min(worst, rect(rp, sp->second.x, sp->second.y));}
        }
      }
    }
  }
  EXPECT_GT(worst - 0.25, 0.1);
}

// 직원 대본 자리 기록 (gt_poses용): 0.1 s마다 한 번, 속도는 앞에 낸 자리와의 차이, 처음·되감김은 0
TEST(PoseSampler, PublishesAtPeriodWithVelocity)
{
  PoseSampler s(0.1);
  double vx, vy, wz;
  ASSERT_TRUE(s.due(1.0, Pose{0.0, 0.0, 0.0, 0.0}, vx, vy, wz));
  EXPECT_DOUBLE_EQ(vx, 0.0); EXPECT_DOUBLE_EQ(vy, 0.0); EXPECT_DOUBLE_EQ(wz, 0.0);
  EXPECT_FALSE(s.due(1.001, Pose{0.001, 0.0, 0.0, 0.0}, vx, vy, wz));     // 1 kHz PreUpdate 사이는 건너뛴다
  EXPECT_FALSE(s.due(1.099, Pose{0.099, 0.0, 0.0, 0.0}, vx, vy, wz));
  ASSERT_TRUE(s.due(1.1, Pose{0.11, -0.05, 0.0, 0.12}, vx, vy, wz));
  EXPECT_NEAR(vx, 1.1, 1e-9); EXPECT_NEAR(vy, -0.5, 1e-9); EXPECT_NEAR(wz, 1.2, 1e-9);
  ASSERT_TRUE(s.due(1.2, Pose{0.11, -0.05, 0.0, M_PI - 0.01}, vx, vy, wz));
  ASSERT_TRUE(s.due(1.3, Pose{0.11, -0.05, 0.0, -M_PI + 0.01}, vx, vy, wz));  // ±π 넘어도 한 바퀴 튀지 않는다
  EXPECT_NEAR(wz, 0.2, 1e-9);
  ASSERT_TRUE(s.due(0.5, Pose{1.0, 0.0, 0.0, 0.0}, vx, vy, wz));           // 시계 되감김(판 다시 시작) → 바로 내고 속도 0
  EXPECT_DOUBLE_EQ(vx, 0.0);
}

// 서 있는 로봇은 오고 갈 때만 잠깐 돌아본다 (12/5 B안 판: amr_04가 퇴식구에 서 있는 동안 34 s 내내 쳐다봄)
TEST(Handoff, IdleGlancesAtRobotOnlyWhenItComesAndGoes)
{
  const Pose home{0.0, -6.9, 0.0, M_PI / 2};
  const std::vector<Pose> spots{{-0.45, -7.1, 0.0, -2.55}, {0.45, -7.1, 0.0, -0.59}};
  const std::pair<double, double> robot{-1.15, -6.6};
  const double toward = std::atan2(-6.6 + 6.9, -1.15);
  for (auto st : {Idle::Style::kTidy, Idle::Style::kLook}) {
    Idle idle("staff_return", home, spots, st);
    double looked = 0.0, left_look = 0.0;
    for (double t = 0.0; t < 3 * kIdlePeriodS; t += 1.0 / 30) {        // 로봇이 90 s 서 있다
      const Pose p = idle.at(t, 1.0 / 30, robot);
      if (std::abs(wrap(p.yaw - toward)) < 0.1) {looked += 1.0 / 30;}
      EXPECT_LT(std::hypot(p.x - home.x, p.y - home.y), 1e-6);          // tidy도 로봇 옆으로 안 나감 (ff385412)
    }
    EXPECT_GT(looked, 1.5);                                              // 올 때 돌아본다
    EXPECT_LT(looked, kIdleGlanceS + 0.1);                               // 그 뒤로는 계속 쳐다보지 않는다
    for (double t = 3 * kIdlePeriodS; t < 3 * kIdlePeriodS + 6.0; t += 1.0 / 30) {   // 떠남: 한 번 더 돌아본다
      const Pose p = idle.at(t, 1.0 / 30, std::make_pair(-1.15, -2.0));
      if (std::abs(wrap(p.yaw - std::atan2(-2.0 + 6.9, -1.15))) < 0.15) {left_look += 1.0 / 30;}
    }
    EXPECT_GT(left_look, 0.5);
  }
}

// 12/5 연우 C안: 받은 손님은 뒷걸음하며 식탁 쪽으로 돈다. 그릇은 다 돌아 멈춘 뒤에 놓고, 로봇이 done에 떠나도 손에서 뛰지 않는다
TEST(Handoff, GuestPlacesAfterBackStepAndTurnEvenIfRobotLeft)
{
  Robot r;
  r.on_status("k1", 1, "loading", 0.0, kAtStall, "stall_3", kS);
  r.update(30.0, kAtStall, guest(true));
  r.on_status("k1", 1, "unloading", 50.0, kAtTable, "t04", kS);
  const double s = r.start();
  // 손님 몸: 6.6 s부터 0.75 s 뒷걸음(0.45 m), 로봇 쪽(124°)에서 식탁 축(180° — 위 그림 t04 북동 의자는 실제 56°, 여기선 크게 150°)
  // 으로 1.2 rad/s로 돈다
  const Pose out{0.71, 2.37, 0.0, 2.17};
  const double turn = 2.6;                                    // 150°
  const double turn_end = s + kGStepBack0 + turn / kGBackTurnRate;
  const GuestLookup named = [&](std::string * n) -> std::optional<Pose> {if (n) {*n = "g04_ne";} return out;};
  double now = 0.0;
  const BodyLookup body = [&](const std::string &) -> std::optional<Pose> {
      const double u = std::clamp((now - s - kGStepBack0) / 0.75, 0.0, 1.0);
      const double a = std::clamp((now - s - kGStepBack0) * kGBackTurnRate, 0.0, turn);
      return Pose{out.x + 0.26 * u, out.y - 0.37 * u, 0.0, wrap(out.yaw - a)};
    };
  View v;
  bool robot_left = false, placed_early = false, placing_seen = false;
  for (now = s + kGX1 - 0.3; now < s + guest_place_el(M_PI) + kXferS + 0.5; now += 0.02) {
    if (!robot_left && now >= s + kGDone + 0.1) {                 // 로봇이 done 뒤 떠난다
      r.on_status("k1", 1, "move_to_base", now, kAtTable, "", kS);
      robot_left = true;
    }
    v = r.update(now, kAtTable, named, body);
    if (now > s + kGX2 && v.food.shown && r.holder().empty()) {   // 놓는 동안: 그릇은 움직이지만 '든 사람'은 없다 (actor carry_out)
      placing_seen = true;
      EXPECT_GE(now, turn_end) << now - s;
    }
    if (now >= s + kGX2 && now < turn_end) {
      ASSERT_TRUE(v.food.shown) << now - s;                     // 도는 동안은 손에 (떠나는 순간 식탁으로 뛰지 않음)
      placed_early |= r.take_placed().has_value();
      EXPECT_EQ(r.holder(), "g04_ne");
    }
    // 뒷걸음 신호: 6.6 ~ 7.6 s
    const double el = now - s;
    if (el > kGStepBack0 + 0.01 && el < kGStepBack1 + kGBackSignalS - 0.01) {EXPECT_EQ(r.walking_back(now), "g04_ne") << el;}
    if (el < kGStepBack0 - 0.01 || el > kGStepBack1 + kGBackSignalS + 0.01) {EXPECT_EQ(r.walking_back(now), "") << el;}
  }
  EXPECT_FALSE(placed_early);
  EXPECT_TRUE(placing_seen);
  EXPECT_FALSE(v.food.shown);
  EXPECT_TRUE(r.take_placed());                                   // 다 돈 뒤 놓았다
  EXPECT_LT(turn_end + 0.3, s + guest_place_el(M_PI));            // 손님 노드 앉기 시각보다 앞에 놓기 시작 (아래 시험)
}

// 놓기(몸이 멈춘 뒤 ~0.3 s)는 손님 노드가 앉기 전에 끝난다: 노드 앉기 = guest_place_el(각도) + kXferS + 0.1 (handoff_story.guest_times)
TEST(Handoff, GuestPlaceTimeLeavesRoomBeforeSit)
{
  for (double turn : {0.0, 0.5, 1.0, 2.0, M_PI}) {
    const double settle = kGStepBack0 + std::max(kGStepBack1 - kGStepBack0, turn / kGBackTurnRate) + 0.3;  // 몸 멈춤 + 감지 0.2 s
    EXPECT_LE(settle, guest_place_el(turn)) << turn;
    EXPECT_GE(guest_place_el(turn), kGStepBack1) << turn;
  }
}
