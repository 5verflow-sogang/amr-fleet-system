// 음식·빈 그릇 주고받기 겉모습 규칙 (fleet_handoff_system 플러그인과 gtest가 같이 쓴다. Gazebo·ROS에 기대지 않는다).
//
// 누가 무엇을 하나는 로봇이 선 정차 자리(stations_restaurant.yaml 이름)와 판 /fleet/task_status 단계로 정한다
// (작업 이름에 기대지 않는다 — 키오스크·장면·관제 어디서 낸 작업이든 같다). 계약 ~/Downloads/시연이야기_1205/계약_주고받기.md:
//   매장 stall_N    loading   = 매장 직원이 카운터 옆 틈으로 나와 로봇 옆에서 쟁반에 올리고 '출발'을 누름 (12/5 연우 (가);
//                               realism staffreach면 카운터 뒤에서 손만 뻗고 안 닿는 만큼 그릇이 미끄러진다)  (kStallLoad)
//   테이블 tNN      unloading = 앉아 있던 손님이 일어나 한 걸음 와서 쟁반의 음식을 식탁에 옮기고 앉음       (kTableUnload)
//   테이블 tNN      loading   = 같은 동작으로 식탁의 빈 그릇을 쟁반에 올림                             (kTableLoad)
//   퇴식구 return_N unloading = 퇴식구 직원이 로봇 옆으로 와 빈 그릇을 받아 선반에 넣음                  (kReturnUnload)
// 걸리는 시간 d(단계 시작 t0부터 '받았어요/출발'까지)는 계약 범위 안에서 작업마다 고른다: task_id·phase 해시(FNV-1a) →
// 손님 노드(amr_gazebo.handoff_story)와 이 플러그인이 서로 묻지 않고 같은 값을 얻는다. 사람 동작(대본) 길이는 정해져 있고
// 나머지(d − 대본)는 사람이 로봇을 알아채기까지 늦음으로 대본 앞에 둔다. 단계 시작 때 받을 손님이 없으면 kRelookS마다
// 다시 찾아 늦게 와 손을 뻗은 손님 손으로 옮긴다. 신호 안전망(45 s 뒤 직원 대신)은 손님 노드 몫이고 여기엔 보이는 동작이 없다.
// 직원 몸은 플러그인이 대본대로 옮기고(걷기는 actor가 이동 거리로 안다), 손을 뻗을 때 몸을 reach_z로 내린다.
// 손님 몸은 dynamic_obstacles_node가 같은 손님 시각표(kG*)로 옮긴다. 플러그인은 손 뻗은 손님 몸을 찾아 그 손으로 그릇을 옮긴다.
// 사람이 없으면(테이블에 앉은 손님 없음) 그릇은 안 옮겨진다: 내릴 음식은 쟁반에 남고, 올릴 빈 그릇은 안 생긴다.
// 로봇이 '받았어요' 전에 떠나면(handoff_confirm 끔, 2 s 머묾) 직원 동작은 그 순간 끝낸 것으로, 손님은 손에 닿기 전이면 안 받은 것으로.
// 겉모습만: 그릇은 충돌체가 없고 라이다 높이(0.38 m)보다 위에 있다.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace amr_gazebo::handoff
{

constexpr double kLift = 0.10;        // 옮기는 동안 들어 올리는 높이 (m)
constexpr double kTableEmptyS = 60.0; // 식탁 접시: 일행이 모두 이만큼 자리를 비우면 치운다 (물 뜨러 잠깐 일어난 것은 남김, 12/5 총괄 5)
constexpr double kTableNearR = 1.6;   // 접시에서 이 안에 손님 몸이 있으면 그 식탁 일행이 있는 것
constexpr int kTableSlots = 3;        // 식탁마다 접시 자리 (같은 식탁 두 번째·세 번째 배달도 앞 접시를 남긴다)
constexpr double kHoldDirtyS = 15.0;  // 선반에 놓인 빈 그릇이 남는 시간
constexpr double kMargin = 0.15;      // 윗면 가장자리에서 안쪽 (m)
constexpr double kTrayX = -0.05;      // 쟁반 3단 윗면 가운데 (로봇 몸 기준 x, m) — serving.xacro
constexpr double kTrayZ = 1.06;       // 쟁반 3단 윗면 높이 (로봇 원점 기준, m)
constexpr double kHandFwd = 0.43;     // 손 뻗기 자세 손 위치 (몸 앞, guest_actor_pose.reach)
constexpr double kHandZ = 1.16;
constexpr double kCarryFwd = 0.30;    // 걸을 때 가슴 앞에 든 그릇
constexpr double kCarryZ = 1.02;
constexpr double kStationR = 0.6;     // 로봇이 이 안에 있으면 그 정차 자리에 선 것
constexpr double kStationFarR = 1.0;  // kStationR 안에 없으면 이 안의 가장 가까운 자리 (정차가 조금 어긋나도 주고받기는 한다, 12/5 총괄 C)
constexpr double kRelookS = 0.25;     // 받을 손님이 없으면 이 간격으로 다시 찾는다 (늦게 와 앉은 손님, 12/5 총괄 A)

// 직원 대본 (s). actor 사이 동작(reach_in·reach_out) 1.2 s + 동작 고르기 0.2 s
constexpr double kWalk = 1.1;         // 걷기 m/s
constexpr double kTurnS = 0.25;       // 서서 돌기
constexpr double kIdleScriptTurnRate = M_PI;  // 한가 동작의 서서 돌기 최고 rad/s (180°/s). 주고받기 대본은 kTurnS 고정 그대로 —
                                              // 늦게 돌면 떠나는 로봇 옆에서 늦게 비킨다 (WalkOutStaffClearsDepartingRobots, 12/5 총괄 ③)
constexpr double kReachInS = 1.4;
constexpr double kReachOutS = 1.4;
constexpr double kXferS = 0.7;        // 손 ↔ 쟁반·윗면 그릇 옮김
constexpr double kPressS = 0.3;       // 로봇 화면 '출발' 누르기

// 손님 시각표 (대본 시작부터, s) — amr_gazebo/handoff_story.py GUEST와 같아야 한다 (test_handoff_story가 이 파일과 맞춰 본다)
constexpr double kGStepOut0 = 1.4;    // 일어섬(stand_up) 뒤 로봇 쪽 한 걸음
constexpr double kGStepOut1 = 2.2;
constexpr double kGDip = 2.3;         // 손 뻗기 시작 (몸을 내림)
constexpr double kGX1 = 3.7;          // 그릇: 출발 자리 → 손
constexpr double kGX2 = 4.4;          // 그릇: 손 → 도착 자리
constexpr double kGX3 = 5.1;
constexpr double kGUndip = 5.2;
constexpr double kGStepBack0 = 6.6;
constexpr double kGStepBack1 = 7.4;
constexpr double kGDone = 7.8;        // '받았어요/보내기' (로봇 쪽. 손님은 그 뒤에도 뒷걸음·놓기·앉기를 이어 한다)
// 물러서기 (12/5 연우 C안): 몸을 돌려 걷지 않고 의자 쪽으로 한 걸음 뒷걸음하며 kGBackTurnRate로 식탁 쪽을 본다 (actor walk_back).
// 식탁을 다 보고 선 뒤 그릇을 놓고 앉는다. 도는 각도가 손님마다 달라 놓기 시각은 손님 노드(handoff_story.guest_times)가 각도로,
// 이 플러그인은 몸 방향이 멈춘 것을 보고 정한다 — 늦어도 180° 도는 손님 시각(guest_place_el(π))에는 놓는다
constexpr double kGBackTurnRate = 1.2;
constexpr double kGPlaceMargin = 0.45;
constexpr double kGBackSignalS = 0.2;   // walk_back 신호를 뒷걸음 끝 뒤 이만큼 더 (몸이 따라오는 꼬리)
inline double guest_place_el(double turn)
{
  return kGStepBack0 + std::max(kGStepBack1 - kGStepBack0, std::abs(turn) / kGBackTurnRate) + kGPlaceMargin;
}

struct Pose { double x{0}, y{0}, z{0}, yaw{0}; };

// 윗면 상자 (월드 기준 가운데·방향·반폭·윗면 높이)
struct Surface { double cx, cy, yaw, hx, hy, top; };

struct Station { std::string name; double x, y, yaw; };

// 직원 길: 정차 자리마다 (직원 이름, 점들[0 = 제자리], 그릇 집는 점 번호). 놓는 점 = 마지막
// anchor = 그 정차 자리 (x, y, yaw). 있으면 매장 직원이 로봇 옆에 서는 점(마지막 점)을 로봇이 실제로 선 자리만큼 옮긴다
struct StaffPath
{
  std::string staff; std::vector<std::pair<double, double>> pts; int pick{0}; double home_yaw{0};
  bool anchored{false}; double ax{0}, ay{0}, ayaw{0};
};

enum class Kind { kNone, kStallLoad, kTableUnload, kTableLoad, kReturnUnload };

struct Range { double lo, hi; };

// 계약 범위 (12/5 09:50 총괄 확정) — handoff_story.RANGES와 같다
inline Range range_of(Kind k)
{
  switch (k) {
    case Kind::kStallLoad: return {10.0, 16.0};
    case Kind::kTableUnload: return {8.0, 12.0};
    case Kind::kTableLoad: return {12.0, 20.0};
    case Kind::kReturnUnload: return {8.0, 14.0};
    default: return {0.0, 0.0};
  }
}

// FNV-1a 32비트 → [0, 1)
inline double unit_hash(const std::string & s)
{
  uint32_t h = 2166136261u;
  for (unsigned char c : s) {h ^= c; h *= 16777619u;}
  return h / 4294967296.0;
}

// 이 주고받기의 '받았어요/출발'까지 시간 (단계 시작부터)
inline double duration(Kind k, const std::string & task, const std::string & phase)
{
  const Range r = range_of(k);
  return r.lo + unit_hash(task + "/" + phase) * (r.hi - r.lo);
}

inline bool starts_with(const std::string & s, const std::string & p) {return s.rfind(p, 0) == 0;}

inline Kind kind_of(const std::string & station, const std::string & phase)
{
  const bool load = phase == "loading", unload = phase == "unloading";
  if (starts_with(station, "stall_") && load) {return Kind::kStallLoad;}
  if (starts_with(station, "return_") && unload) {return Kind::kReturnUnload;}
  if (station.size() == 3 && station[0] == 't' && std::isdigit(station[1]) && std::isdigit(station[2])) {
    if (unload) {return Kind::kTableUnload;}
    if (load) {return Kind::kTableLoad;}
  }
  return Kind::kNone;
}

inline bool by_staff(Kind k) {return k == Kind::kStallLoad || k == Kind::kReturnUnload;}

// 직원 몸 이름: stall_3 → staff_stall_3, return_1·return_2 → staff_return (퇴식구 직원 한 명)
inline std::string staff_of(const std::string & station)
{
  return starts_with(station, "return_") ? "staff_return" : "staff_" + station;
}

inline const Station * station_at(const std::vector<Station> & st, double x, double y)
{
  const Station * best = nullptr;
  double bd = kStationFarR;
  for (const auto & s : st) {
    const double d = std::hypot(s.x - x, s.y - y);
    if (d < bd) {bd = d; best = &s;}
  }
  return best;
}

// (x, y)에서 가장 가까운 윗면 위 점 (가장자리 kMargin 안). 윗면이 없으면 false
inline bool nearest_spot(const std::vector<Surface> & s, double x, double y, Pose & out)
{
  double best = 1e18;
  for (const auto & f : s) {
    const double c = std::cos(-f.yaw), sn = std::sin(-f.yaw);
    const double u = (x - f.cx) * c - (y - f.cy) * sn, v = (x - f.cx) * sn + (y - f.cy) * c;
    const double u2 = std::clamp(u, -f.hx + kMargin, std::max(-f.hx + kMargin, f.hx - kMargin));
    const double v2 = std::clamp(v, -f.hy + kMargin, std::max(-f.hy + kMargin, f.hy - kMargin));
    const double d = std::hypot(u - u2, v - v2);
    if (d < best) {
      best = d;
      out.x = f.cx + u2 * std::cos(f.yaw) - v2 * std::sin(f.yaw);
      out.y = f.cy + u2 * std::sin(f.yaw) + v2 * std::cos(f.yaw);
      out.z = f.top + 0.005;
    }
  }
  return best < 1e17;
}

inline Pose tray(const Pose & robot)
{
  return {robot.x + kTrayX * std::cos(robot.yaw), robot.y + kTrayX * std::sin(robot.yaw), robot.z + kTrayZ, robot.yaw};
}

inline Pose hand_of(const Pose & body)
{
  return {body.x + kHandFwd * std::cos(body.yaw), body.y + kHandFwd * std::sin(body.yaw), kHandZ, body.yaw};
}

// 든 그릇 자리: 손 뻗은 정도 r(0 = 가슴 앞, 1 = 팔 끝)
// 들고 있을 때 쟁반 가운데 자리 (몸 기준): 앞 fwd·높이 z·왼쪽 side(m), 쟁반 방향 = 몸 방향 + yaw.
// 기본값은 지금 모습 그대로. 들기 동작(guest-mix carry, 12/5 쟁반들기_명세_v1)이 생기면 그 손 자리로 SDF <carry_hold>에서 바꾼다
struct Hold { double fwd{kCarryFwd}, z{kCarryZ}, side{0.0}, yaw{0.0}; };

// 든 그릇 자리: 손 뻗은 정도 r(0 = 든 자리, 1 = 팔 끝 kHandFwd·kHandZ, 쟁반 방향 = 몸 방향)
inline Pose held_of(const Pose & body, double r, const Hold & h = Hold{})
{
  const double f = h.fwd + (kHandFwd - h.fwd) * r, z = h.z + (kHandZ - h.z) * r, sd = h.side * (1.0 - r);
  const double c = std::cos(body.yaw), sn = std::sin(body.yaw);
  return {body.x + f * c - sd * sn, body.y + f * sn + sd * c, z, body.yaw + h.yaw * (1.0 - r)};
}

// 로봇 앞 d m 지점에서 가장 가까운 윗면 위 점 (카운터 직원 쪽·식탁 로봇 쪽 끝·선반)
inline bool spot_ahead(const std::vector<Surface> & s, const Pose & robot, double d, Pose & out)
{
  if (!nearest_spot(s, robot.x + d * std::cos(robot.yaw), robot.y + d * std::sin(robot.yaw), out)) {return false;}
  out.yaw = robot.yaw;
  return true;
}

// a → b, 부드럽게 시작·끝, 가운데서 lift 들어 올림
inline Pose carry(const Pose & a, const Pose & b, double u, double lift = kLift)
{
  u = std::clamp(u, 0.0, 1.0);
  const double s = u * u * (3 - 2 * u);
  const double e = std::atan2(std::sin(b.yaw - a.yaw), std::cos(b.yaw - a.yaw));   // 방향도 같이 돌린다 (한 번에 튀지 않게)
  return {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s + lift * std::sin(M_PI * s), a.yaw + e * s};
}

inline double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// 직원 대본 자리를 판 기록(gt_poses)으로 내는 간격과 속도 (12/5 총괄: 직원은 겉모습 모델이라 물리 위치가 없어 로봇↔직원 거리를
// 못 쟀다). period마다 한 번 내고, 앞에 낸 자리와의 차이로 속도(월드 vx·vy, 회전 wz)를 준다. 처음·시계 되감김은 속도 0
class PoseSampler
{
public:
  explicit PoseSampler(double period = 0.1) : period_(period) {}
  bool due(double t, const Pose & p, double & vx, double & vy, double & wz)
  {
    if (has_ && t >= last_t_ && t - last_t_ < period_ - 1e-9) {return false;}
    const double dt = t - last_t_;
    if (has_ && dt > 1e-6) {
      vx = (p.x - last_.x) / dt; vy = (p.y - last_.y) / dt; wz = wrap(p.yaw - last_.yaw) / dt;
    } else {
      vx = vy = wz = 0.0;
    }
    has_ = true; last_t_ = t; last_ = p;
    return true;
  }

private:
  double period_;
  bool has_{false};
  double last_t_{0.0};
  Pose last_{};
};

// 직원 대본: 몸 자세 열쇠(시각·자리·방향·팔 뻗음 r·몸 내림)를 이어 붙이고, 그 사이를 고르게 잇는다
class Script
{
public:
  struct Key { double t, x, y, yaw, r; bool dip; };

  Script() = default;
  Script(double t, double x, double y, double yaw) {k_.push_back({t, x, y, yaw, 0.0, false});}

  double t() const {return k_.back().t;}
  const Key & last() const {return k_.back();}
  bool empty() const {return k_.empty();}
  double end() const {return k_.empty() ? 0.0 : k_.back().t;}

  void hold(double dt) {Key k = k_.back(); k.t += dt; k_.push_back(k);}
  void turn_to(double x, double y) {turn(std::atan2(y - k_.back().y, x - k_.back().x));}
  void turn(double yaw)
  {
    Key k = k_.back();
    if (std::abs(wrap(yaw - k.yaw)) < 0.05) {return;}
    const double e = wrap(yaw - k.yaw);
    k.t += turn_rate_ > 0.0 ? std::max(kTurnS, std::abs(e) / turn_rate_) : kTurnS; k.yaw = k.yaw + e; k_.push_back(k);
  }
  void walk(double x, double y)
  {
    const double d = std::hypot(x - k_.back().x, y - k_.back().y);
    if (d < 1e-3) {return;}
    turn_to(x, y);
    Key k = k_.back(); k.t += d / kWalk; k.x = x; k.y = y; k_.push_back(k);
  }
  void dip() {Key k = k_.back(); k.dip = true; k_.push_back(k); k.t += kReachInS; k.r = 1.0; k_.push_back(k);}
  void shift(double dt) {for (auto & k : k_) {k.t += dt;}}
  void set_turn_rate(double r) {turn_rate_ = r;}   // 0 = 돌기마다 kTurnS
  void undip() {Key k = k_.back(); k.dip = false; k_.push_back(k); k.t += kReachOutS; k.r = 0.0; k_.push_back(k);}

  // t에서 몸 자세 (z = 몸 내림이면 1, 아니면 0)와 팔 뻗음 r
  Pose at(double t, double * r = nullptr) const
  {
    if (k_.empty()) {return {};}
    size_t i = 0;
    while (i + 1 < k_.size() && k_[i + 1].t <= t) {++i;}
    const Key & a = k_[i];
    const Key & b = i + 1 < k_.size() ? k_[i + 1] : a;
    const double u = b.t > a.t ? std::clamp((t - a.t) / (b.t - a.t), 0.0, 1.0) : 1.0;
    if (r) {*r = a.r + (b.r - a.r) * u;}
    return {a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, a.dip ? 1.0 : 0.0, a.yaw + wrap(b.yaw - a.yaw) * u};
  }

private:
  std::vector<Key> k_;
  double turn_rate_{0.0};
};

// 보이는 그릇 하나 (없으면 shown false)
struct Item { bool shown{false}; Pose pose; };

struct View
{
  Item food, dirty, food_left, dirty_left;   // 옮기는·쟁반 위 / 식탁·선반에 놓인 것
};

// 손님 찾기: 그 로봇 앞에서 손 뻗은 손님 몸 자세 (없으면 nullopt). name에 그 손님 몸 이름을 적는다 (모르면 그대로)
using GuestLookup = std::function<std::optional<Pose>(std::string * name)>;
// 이름으로 지금 몸 자세 (받은 손님이 접시를 들고 의자로 돌아가는 동안 따라간다)
using BodyLookup = std::function<std::optional<Pose>(const std::string &)>;

// 로봇 한 대
class Robot
{
public:
  enum class Cargo { kNone, kFood, kDirty };

  // 판 사건 (같은 보고 반복은 무시). station = 로봇이 선 정차 자리 이름 ("" = 없음),
  // path = 그 자리 직원 길 (없으면 직원 없이 그릇만), staff_free = 그 직원이 언제부터 한가한가
  void on_status(const std::string & task, int state, const std::string & phase, double t, const Pose & robot,
                 const std::string & station, const std::vector<Surface> & surfaces,
                 const StaffPath * path = nullptr, double staff_free = 0.0, const Pose * staff_at = nullptr)
  {
    if (task == task_ && state == state_ && phase == phase_) {return;}
    surfaces_ = &surfaces;
    task_ = task; state_ = state; phase_ = phase;
    if (active_ != Kind::kNone && !(state == 1 && phase == active_phase_)) {leave(t, robot);}
    if (state != 1) {return;}
    // 매장에 닿음(docking): 직원이 담아 둔 음식이 카운터 직원 쪽에 놓여 있다
    // 직원이 주방에서 들고 나오는 길(집는 점 > 0)이면 카운터에 미리 놓지 않는다 (12/5 총괄 3: 쟁반이 손 없이 생김)
    if (phase == "docking" && starts_with(station, "stall_") && cargo_ == Cargo::kNone) {
      Pose p;
      if (!(path && path->pick > 0) && spot_ahead(surfaces, robot, 1.25, p)) {waiting_ = Item{true, p};}
      return;
    }
    const Kind k = kind_of(station, phase);
    if (k == Kind::kNone) {return;}
    if (active_ != Kind::kNone) {finish(t);}                  // 떠난 뒤 손님이 아직 들고 있던 것(detached)은 여기서 마저 놓는다
    active_ = k; active_phase_ = phase; station_ = station; t0_ = t; d_ = duration(k, task, phase);
    have_src_ = have_dst_ = false; guest_.reset(); guest_name_.clear(); last_body_ = Pose{}; table_src_ = false; seat_set_ = false; looked_ = false; missing_ = false; late_ = false; next_look_ = 0.0; script_ = Script(); staff_.clear();
    place_t_ = -1.0; samp_t_ = -1.0; still_n_ = 0;
    switch (k) {
      case Kind::kStallLoad:
        if (waiting_.shown) {src_ = waiting_.pose; have_src_ = true;}
        else if (path && path->pick > 0 && staff_free <= t && static_cast<size_t>(path->pick) < path->pts.size()) {
          // 주방 윗면(직원 제자리 → 집는 점 방향으로 0.45 m 더)의 음식: 직원이 돌아서 집어 들고 나온다
          const auto & h = path->pts[0]; const auto & k = path->pts[path->pick];
          const double dx = k.first - h.first, dy = k.second - h.second, l = std::max(1e-6, std::hypot(dx, dy));
          have_src_ = nearest_spot(surfaces, k.first + 0.45 * dx / l, k.second + 0.45 * dy / l, src_);
        } else {have_src_ = spot_ahead(surfaces, robot, 1.25, src_);}
        waiting_.shown = false;
        dirty_ = false;
        break;
      case Kind::kTableUnload:
        have_dst_ = spot_ahead(surfaces, robot, 0.75, dst_);
        dirty_ = cargo_ == Cargo::kDirty;
        if (cargo_ == Cargo::kNone) {cargo_ = Cargo::kFood;}   // 플러그인이 판 중간에 떴을 때도 쟁반에 음식이 있던 것으로
        break;
      case Kind::kTableLoad:
        have_src_ = spot_ahead(surfaces, robot, 0.75, src_);   // 다 먹은 그릇이 식탁 로봇 쪽 끝에
        dirty_ = true;
        break;
      case Kind::kReturnUnload:
        have_dst_ = spot_ahead(surfaces, robot, 0.9, dst_);
        dirty_ = true;
        if (cargo_ == Cargo::kNone) {cargo_ = Cargo::kDirty;}
        break;
      default: break;
    }
    if (by_staff(k)) {
      if (path && !path->pts.empty() && staff_free <= t) {build_staff(*path, robot, staff_at);}
      else {s_ = t0_ + std::max(0.0, d_ - 2 * kXferS); }       // 직원이 없거나 바쁨: 그릇만 (끝 무렵 옮김)
    } else {
      s_ = t0_ + std::max(0.0, d_ - kGDone);
    }
  }

  // 지금 보이는 것. guest = 손 뻗은 손님 찾기 (손님 동작 손에 닿기 직전에 한 번 부른다)
  View update(double t, const Pose & robot, const GuestLookup & guest, const BodyLookup & body = nullptr)
  {
    body_ = body;
    if (dirty_left_.shown && t > dirty_left_until_) {dirty_left_.shown = false;}
    View v;
    std::optional<Item> moving;
    holder_.clear();
    if (active_ != Kind::kNone) {moving = by_staff(active_) ? staff_item(t, robot) : guest_item(t, robot, guest);}
    if (!moving || !moving->shown) {holder_.clear();}          // 다 놓았거나 그릇이 없다
    v.dirty_left = dirty_left_;
    if (moving) {
      (dirty_ ? v.dirty : v.food) = *moving;
      return v;
    }
    if (cargo_ == Cargo::kFood) {v.food = {true, tray(robot)};}
    if (cargo_ == Cargo::kDirty) {v.dirty = {true, tray(robot)};}
    if (waiting_.shown) {v.food = waiting_;}
    return v;
  }

  // 대본이 도는 직원 몸 이름과 자세 (z = 1이면 손 뻗음). 대본이 끝났으면 nullopt
  std::optional<std::pair<std::string, Pose>> staff_pose(double t) const
  {
    if (staff_.empty() || script_.empty() || t > script_.end()) {return std::nullopt;}
    return std::make_pair(staff_, script_.at(t));
  }
  // 그 직원이 다시 한가해지는 시각 (대본 끝)
  double staff_busy_until() const {return staff_.empty() ? 0.0 : script_.end();}
  const std::string & staff() const {return staff_;}

  double start() const {return s_;}           // 사람 대본 시작 (t0 + 늦음)
  double done_at() const {return t0_ + d_;}   // '받았어요/출발' (손님 노드가 handoff_done을 내는 시각)
  const std::string & station() const {return station_;}
  Kind active() const {return active_;}
  bool missing() const {return missing_;}
  bool late() const {return late_;}
  Cargo cargo() const {return cargo_;}
  // 손님이 식탁에 막 내려놓은 음식 (한 번만 돌려준다) — 플러그인이 식탁 접시 자리(Tables)에 둔다
  std::optional<Pose> take_placed() {auto p = placed_; placed_.reset(); return p;}
  // 식탁 회수: 그 식탁에 놓인 접시 자리를 빈 그릇 출발 자리로 (플러그인이 단계 시작에 부른다)
  void set_hold(const Hold & h) {hold_ = h;}
  // 지금 그릇을 손에 든 사람 몸 이름 (없으면 빈 값) — 마지막 update 기준. actor 들기 동작 신호 (/guest_actor/carry/*)
  const std::string & holder() const {return holder_;}
  // 지금 뒷걸음하는 손님 몸 이름 (없으면 빈 값) — actor walk_back 신호 (/guest_actor/walk_back, 12/5 C안)
  std::string walking_back(double t) const
  {
    if (back_name_.empty() || t < back_s_ + kGStepBack0 || t >= back_s_ + kGStepBack1 + kGBackSignalS) {return "";}
    return back_name_;
  }
  bool holder_is_staff() const {return holder_staff_;}
  const Hold & hold() const {return hold_;}
  void use_table_src(const Pose & p) {if (active_ == Kind::kTableLoad) {src_ = p; have_src_ = true; table_src_ = true;}}
  // 회수하러 왔는데 손님이 손을 안 뻗고 로봇이 떠남: 식탁에서 빌려 온 접시를 (식탁, 자리) 그대로 돌려준다 (한 번만)
  std::optional<std::pair<std::string, Pose>> take_unused_table_src() {auto r = unused_src_; unused_src_.reset(); return r;}

private:
  void build_staff(const StaffPath & p, const Pose & robot, const Pose * from = nullptr)
  {
    const auto & q = p.pts;
    const int pick = std::clamp(p.pick, 0, static_cast<int>(q.size()) - 1);
    // 대본을 0초부터 짜서 길이를 재고, 늦음(d − 대본) 뒤로 민다. 직원이 제자리 밖(한가할 때 동작 중)이면 먼저 제자리로 걷는다
    const bool away = from && std::hypot(from->x - q[0].first, from->y - q[0].second) > 0.05;
    Script s(0.0, away ? from->x : q[0].first, away ? from->y : q[0].second, away ? from->yaw : p.home_yaw);
    if (away) {s.walk(q[0].first, q[0].second);}
    for (int i = 1; i <= pick; ++i) {
      double x = q[i].first, y = q[i].second;
      if (active_ == Kind::kReturnUnload && p.anchored && i == pick) {
        // 퇴식구 받는 자리(로봇 옆)도 실제 로봇 자리를 따라간다: 정차 자리 점에 고정하면 로봇이 직원 쪽으로 0.25 m 어긋나 섰을 때
        // 몸(0.25)이 차체에 0.10 m 겹친다 (12/5 총괄 안전 검토 ②, 오프라인 156가지 정차). 받는 자리는 선반·카운터에서 떨어져 있어 다 따라가도 된다
        x += robot.x - p.ax; y += robot.y - p.ay;
      }
      s.walk(x, y);
    }
    const Pose tr = tray(robot);
    double pick0 = 0, place0 = 0, done = 0;
    if (active_ == Kind::kStallLoad) {
      // 카운터의 쟁반을 가슴 앞으로 집어 든다 (손 뻗기 없이: 매장 싣기 10 s 안에 다 하려고)
      if (have_src_) {s.turn_to(src_.x, src_.y);}
      pick0 = s.t(); s.hold(kXferS);
    } else {
      s.turn_to(tr.x, tr.y); s.dip(); pick0 = s.t(); s.hold(kXferS); s.undip();
    }
    for (size_t i = pick + 1; i < q.size(); ++i) {
      double x = q[i].first, y = q[i].second;
      if (active_ == Kind::kStallLoad && p.anchored && i + 1 == q.size() && q.size() > 1) {
        // 로봇은 정차 자리에서 조금 비켜 선다(Nav2 도착 0.25 m + 위치 오차). 직원은 실제 로봇 옆에 선다: 옆 방향은 그대로 따라가고,
        // 카운터 쪽으로는 따라가지 않는다(몸이 카운터에 들어감) — 12/5 연우 (가)
        const double dx = robot.x - p.ax, dy = robot.y - p.ay, c = std::cos(p.ayaw), sn = std::sin(p.ayaw);
        const double fwd = std::min(0.0, dx * c + dy * sn), lat = -dx * sn + dy * c;
        x += fwd * c - lat * sn; y += fwd * sn + lat * c;
      }
      if (active_ == Kind::kReturnUnload && p.anchored && i + 1 == q.size()) {
        // 선반 옆 자리: 로봇이 직원 쪽(x)으로 어긋나 서면 그만큼 비켜 선다 (앞 모서리가 다가옴). 손은 조금 덜 닿고 그릇이 선반으로 미끄러진다
        const double side = x > p.ax ? 1.0 : -1.0;
        x += side * std::max(0.0, side * (robot.x - p.ax));
      }
      s.walk(x, y);
    }
    const Pose dst = active_ == Kind::kStallLoad ? tr : (have_dst_ ? dst_ : tr);
    s.turn_to(dst.x, dst.y); s.dip(); place0 = s.t(); s.hold(kXferS);
    if (active_ == Kind::kStallLoad) {s.hold(kPressS);}
    done = s.t();
    s.undip();
    // 돌아가기: 집는 점은 건너뛰고 제자리로 — 매장 직원은 주방에 들르지 않고, 퇴식구 직원은 선반에서 로봇 옆을 다시 지나지 않는다
    // (로봇이 아직 서 있으면 차체에 몸이 겹침: 직원 쪽으로 0.25 m 어긋난 정차에서 틈 -0.10 m, 12/5 총괄 안전 검토 ②)
    const int skip = pick;
    for (int i = static_cast<int>(q.size()) - 2; i >= 0; --i) {if (i != skip || i == 0) {s.walk(q[i].first, q[i].second);}}
    s.turn(p.home_yaw);
    // 늦음(d − 대본)만큼 뒤로 민다: 그동안 직원은 제자리 (로봇을 알아채기까지)
    shift_ = t0_ + std::max(0.0, d_ - done);
    s.shift(shift_);
    script_ = s;
    s_ = shift_;
    pick0_ = shift_ + pick0; place0_ = shift_ + place0; staff_done_ = shift_ + done;
    staff_ = p.staff;
  }

  std::optional<Item> staff_item(double t, const Pose & robot)
  {
    const bool load = active_ == Kind::kStallLoad;
    if (load && !have_src_) {return Item{};}                 // 올릴 자리를 못 찾음: 아무것도 안 보임
    const Pose src = load ? src_ : tray(robot);
    const Pose dst = load ? tray(robot) : (have_dst_ ? dst_ : tray(robot));
    if (staff_.empty()) {                                    // 직원 없이: 끝 무렵 src → dst
      const double u = (t - s_) / (2 * kXferS);
      if (u >= 1.0) {finish(t); return std::nullopt;}
      return Item{true, u <= 0.0 ? src : carry(src, dst, u)};
    }
    if (t < pick0_) {return Item{true, src};}
    holder_ = staff_; holder_staff_ = true;                    // 집기 시작 ~ 놓기 끝: 직원이 들고 있다
    double r = 0.0;
    const Pose body = script_.at(t, &r);
    if (t < pick0_ + kXferS) {return Item{true, carry(src, held_of(body, r, hold_), (t - pick0_) / kXferS, 0.04)};}
    if (t < place0_) {return Item{true, held_of(body, r, hold_)};}
    if (t < place0_ + kXferS) {return Item{true, carry(held_of(body, r, hold_), dst, (t - place0_) / kXferS, 0.04)};}
    finish(t);
    return std::nullopt;
  }

  std::optional<Item> guest_item(double t, const Pose & robot, const GuestLookup & guest)
  {
    const bool load = active_ == Kind::kTableLoad;
    if (load && !have_src_) {return Item{};}
    const Pose src = load ? src_ : tray(robot);
    const Pose dst = load ? tray(robot) : (have_dst_ ? dst_ : tray(robot));
    if (t < s_ + kGX1 - 0.1) {return Item{true, src};}
    if (looked_ && !guest_name_.empty()) {back_name_ = guest_name_; back_s_ = s_;}
    if (!looked_) {
      // 손님이 없으면 그릇은 제자리에 두고 kRelookS마다 다시 찾는다: 늦게 와 앉은 손님이 손을 뻗으면 그때부터 옮긴다
      // (손님 노드가 늦은 손님 대본을 그 순간 시작한다 — 손 뻗음이 보이는 때 = 대본 kGDip 직후)
      if (t < next_look_) {return Item{true, src};}
      if (guest) {guest_ = guest(&guest_name_);}
      if (!guest_) {missing_ = true; next_look_ = t + kRelookS; return Item{true, src};}
      looked_ = true;
      if (missing_) {s_ = t - kGDip - 0.05; late_ = true;}
      if (!guest_name_.empty()) {back_name_ = guest_name_; back_s_ = s_;}
    }
    const Pose hand = hand_of(*guest_);
    if (t < s_ + kGX1) {return Item{true, src};}
    holder_ = guest_name_; holder_staff_ = false;              // 받기 시작 ~ 로봇·식탁에 놓기 끝: 손님이 들고 있다
    if (t < s_ + kGX2) {return Item{true, carry(src, hand, (t - s_ - kGX1) / (kGX2 - kGX1), 0.04)};}
    if (load) {
      if (t < s_ + kGX3) {return Item{true, carry(hand, dst, (t - s_ - kGX2) / (kGX3 - kGX2), 0.04)};}
      finish(t);
      return std::nullopt;
    }
    // 배달: 손님이 받아 들고 의자로 돌아가 앉으며 자기 자리 앞 식탁에 내려놓는다 (12/5 총괄 4: 손을 거치지 않고 식탁에 생김)
    const Pose b = body_now();
    if (t < s_ + kGUndip) {return Item{true, hand_of(b)};}
    if (place_t_ < 0.0) {
      // 놓기: 뒷걸음이 끝나고 몸이 식탁 쪽으로 다 돌아 멈춘 뒤 (C안), 늦어도 180° 도는 손님 시각에
      if (t >= s_ + kGStepBack1 && settled(t, b)) {place_t_ = t;}
      else if (t >= s_ + guest_place_el(M_PI)) {place_t_ = t;}
      else {
        const double r = 1.0 - std::clamp((t - s_ - kGUndip) / kReachOutS, 0.0, 1.0);
        return Item{true, held_of(b, r, hold_)};
      }
    }
    if (!seat_set_) {seat_set_ = seat_spot(b);}
    const Pose to = seat_set_ ? seat_dst_ : dst;
    if (t < place_t_ + kXferS) {
      // 놓는 동안은 '든 사람'에서 뺀다: actor가 carry_out(앞 0.7 s 허리 굽혀 식탁에 놓기)을 쟁반 움직임과 같은 때 돈다 (12/5 guest-mix)
      holder_.clear();
      return Item{true, carry(held_of(b, 0.0, hold_), to, (t - place_t_) / kXferS, 0.04)};
    }
    finish(t);
    return std::nullopt;
  }

  // 몸이 0.1 s 간격 두 번 연달아 거의 멈춤 (돌기 < 0.15 rad/s, 걷기 < 0.05 m/s). 물리 몸이라 매 스텝 조금씩 움직인다
  bool settled(double t, const Pose & b)
  {
    if (samp_t_ < 0.0) {samp_t_ = t; samp_ = b; return false;}
    if (t - samp_t_ < 0.1) {return still_n_ >= 2;}
    const double dt = t - samp_t_;
    const bool still = std::abs(wrap(b.yaw - samp_.yaw)) / dt < 0.15 && std::hypot(b.x - samp_.x, b.y - samp_.y) / dt < 0.05;
    still_n_ = still ? still_n_ + 1 : 0;
    samp_t_ = t; samp_ = b;
    return still_n_ >= 2;
  }

  // 받은 손님 지금 몸 (이름으로 못 찾으면 손 뻗을 때 자세)
  Pose body_now()
  {
    if (body_ && !guest_name_.empty()) {
      if (const auto p = body_(guest_name_)) {last_body_ = *p; return *p;}
    }
    return guest_ ? (last_body_.x != 0.0 || last_body_.y != 0.0 ? last_body_ : *guest_) : Pose{};
  }

  // 앉는 손님 바로 앞 식탁 위 점 (가장자리 kMargin 안)
  bool seat_spot(const Pose & b)
  {
    Pose p;
    if (!surfaces_ || !nearest_spot(*surfaces_, b.x, b.y, p)) {return false;}
    seat_dst_ = p; seat_dst_.yaw = b.yaw;
    return true;
  }

  // 로봇이 단계를 끝냄(떠남). 사람 동작이 아직이면: 직원은 끝낸 것으로, 손님은 손에 닿기 전이면 안 받은 것으로
  void leave(double t, const Pose & robot)
  {
    (void)robot;
    if (by_staff(active_)) {
      finish(t);
      if (!staff_.empty() && t < staff_done_) {script_ = Script(); staff_.clear();}   // 대본 중간: 직원은 제자리로
    } else if (t >= s_ + kGX1 && guest_) {
      // 배달: 로봇은 done(kGDone)에 떠나지만 손님은 뒷걸음한 뒤 놓는다 — 떠나도 손님 손의 그릇은 그대로 따라가고 다 놓으면 끝
      // (12/5 C안. 예전에는 떠나는 순간 식탁으로 뛰었다). 다음 주고받기가 시작되면 그때 마저 놓는다 (on_status)
      if (active_ == Kind::kTableUnload && t < s_ + guest_place_el(M_PI) + kXferS) {return;}
      finish(t);
    } else {
      if (active_ == Kind::kTableLoad && table_src_) {unused_src_ = std::make_pair(station_, src_);}
      active_ = Kind::kNone;
    }
  }

  // 옮김을 끝낸 자리로
  void finish(double t)
  {
    switch (active_) {
      case Kind::kStallLoad: if (have_src_) {cargo_ = Cargo::kFood;} break;
      case Kind::kTableLoad: if (have_src_) {cargo_ = Cargo::kDirty;} break;
      case Kind::kTableUnload:
        if (guest_ && !seat_set_) {seat_set_ = seat_spot(body_now());}
        if (seat_set_) {placed_ = seat_dst_;} else if (have_dst_) {placed_ = dst_;}
        cargo_ = Cargo::kNone;
        break;
      case Kind::kReturnUnload:
        if (have_dst_) {dirty_left_ = {true, dst_}; dirty_left_until_ = t + kHoldDirtyS;}
        cargo_ = Cargo::kNone;
        break;
      default: break;
    }
    active_ = Kind::kNone;
  }

  std::string task_, phase_, active_phase_, station_, staff_;
  int state_{-1};
  Kind active_{Kind::kNone};
  double t0_{0}, d_{0}, s_{0}, shift_{0}, pick0_{0}, place0_{0}, staff_done_{0};
  Pose src_, dst_;
  bool have_src_{false}, have_dst_{false}, dirty_{false}, looked_{false}, missing_{false}, late_{false};
  double next_look_{0.0};
  std::optional<Pose> guest_;
  std::string guest_name_;
  BodyLookup body_;
  Pose last_body_, seat_dst_;
  bool table_src_{false};
  Hold hold_;
  std::string holder_;
  bool holder_staff_{false};
  double place_t_{-1.0}, samp_t_{-1.0};
  Pose samp_;
  int still_n_{0};
  std::string back_name_;
  double back_s_{0.0};
  std::optional<std::pair<std::string, Pose>> unused_src_;
  bool seat_set_{false};
  std::optional<Pose> placed_;
  const std::vector<Surface> * surfaces_{nullptr};
  Script script_;
  Cargo cargo_{Cargo::kNone};
  Item waiting_, food_left_, dirty_left_;
  double dirty_left_until_{0};
};

// 한가한 직원 (realism staff_idle, 12/5 총괄 1: 퇴식구 직원이 8분 내내 한 자세 — 마네킹 같음).
// 주기 kIdlePeriodS마다 정해진 동작 하나(이름 해시로 위상을 엇갈림, 무작위 수 안 씀). 로봇이 kIdleLookR 안에 들어오거나 나갈 때
// 제자리에 있으면 kIdleGlanceS 동안 그쪽을 돌아본다 (12/5: 서 있는 로봇을 30 s 넘게 쳐다보던 것 — 사람은 오고 갈 때 잠깐 본다).
//   tidy: 선반 옆 자리로 걸어가 손을 넣어 두 번 정리하고 돌아온다 (자리를 번갈아)
//   look: 제자리에서 왼쪽·오른쪽 선반을 차례로 보고, 앞에서 손을 뻗어 한 번 정리한다
constexpr double kIdlePeriodS = 30.0;
constexpr double kIdleLookR = 3.5;
constexpr double kIdleGlanceS = 4.0;   // 돌아보기 (돌기 약 1 s + 보기 약 3 s)
constexpr double kIdleTurnRate = 1.2;   // 로봇 쪽으로 돌 때 rad/s (약 70°/s: 사람이 무심히 돌아보는 몸 돌기 60~90°/s, 12/5 총괄 ③ — 2.5는 홱 돈다)

class Idle
{
public:
  enum class Style { kTidy, kLook };
  Idle() = default;
  Idle(const std::string & name, const Pose & home, std::vector<Pose> spots, Style st)
  : home_(home), spots_(std::move(spots)), st_(st), phase_(unit_hash(name) * kIdlePeriodS), yaw_(home.yaw) {}

  // t의 몸 자세 (z 1 = 손 뻗음). robot = 가장 가까운 로봇 (x, y), 없으면 nullopt. dt = 지난 부름부터
  Pose at(double t, double dt, const std::optional<std::pair<double, double>> & robot)
  {
    const int n = static_cast<int>(std::floor((t - phase_) / kIdlePeriodS));
    if (paused_) {paused_ = false; n_ = n; script_ = Script();}   // 일 마친 뒤: 이번 고리는 제자리에서 기다리고 다음 고리부터
    if (n != n_) {
      n_ = n; script_ = build(n * kIdlePeriodS + phase_, n);
      // tidy는 퇴식구 정차 자리 옆(약 0.5~0.9 m)으로 걸어간다: 로봇이 kIdleLookR 안이면 이번 고리는 나가지 않고 제자리에서 본다
      // (12/5 총괄 안전 검토 ③ — 다가오는·서 있는 로봇 옆으로 걸어 나가지 않음)
      if (st_ == Style::kTidy && robot && std::hypot(robot->first - home_.x, robot->second - home_.y) < kIdleLookR) {script_ = Script();}
    }
    Pose p = home_;
    if (!script_.empty() && t >= start_ && t <= script_.end()) {p = script_.at(t);}
    const bool at_home = std::hypot(p.x - home_.x, p.y - home_.y) < 0.05 && p.z < 0.5;
    const bool near = robot && std::hypot(robot->first - home_.x, robot->second - home_.y) < kIdleLookR;
    if (near != robot_near_) {robot_near_ = near; glance_until_ = t + kIdleGlanceS;}   // 오거나 떠날 때 한 번
    if (robot) {glance_at_ = *robot;}
    double want = p.yaw, rate = kIdleScriptTurnRate;
    if (at_home && t < glance_until_) {
      want = std::atan2(glance_at_.second - p.y, glance_at_.first - p.x); rate = kIdleTurnRate;
    }
    // 방향은 늘 따라가되 한 번에 튀지 않게 (로봇 보던 방향에서 대본으로 돌아갈 때도)
    const double e = wrap(want - yaw_), m = rate * std::max(0.0, dt);
    yaw_ = wrap(yaw_ + std::clamp(e, -m, m));
    p.yaw = yaw_;
    return p;
  }

  // 일 대본 중(한가하지 않음): 지금 방향을 기억하고, 끝난 뒤 하던 고리 중간으로 순간이동하지 않게
  void pause(double yaw) {paused_ = true; yaw_ = yaw;}

private:
  Script build(double c0, int n)
  {
    start_ = c0;
    Script s(c0, home_.x, home_.y, home_.yaw);
    s.set_turn_rate(kIdleScriptTurnRate);
    if (st_ == Style::kTidy && !spots_.empty()) {
      const Pose & sp = spots_[static_cast<size_t>(((n % static_cast<int>(spots_.size())) + spots_.size()) % spots_.size())];
      s.walk(sp.x, sp.y); s.turn(sp.yaw);
      s.dip(); s.hold(1.0); s.undip(); s.hold(0.6); s.dip(); s.hold(0.8); s.undip();
      s.walk(home_.x, home_.y); s.turn(home_.yaw);
    } else {
      s.turn(home_.yaw + 0.7); s.hold(4.0); s.turn(home_.yaw - 0.7); s.hold(4.0); s.turn(home_.yaw); s.hold(3.0);
      s.dip(); s.hold(1.2); s.undip();
    }
    return s;
  }

  Pose home_;
  std::vector<Pose> spots_;
  Style st_{Style::kLook};
  double phase_{0}, start_{0}, yaw_{0};
  int n_{std::numeric_limits<int>::min()};
  bool paused_{false};
  bool robot_near_{false};
  double glance_until_{-1.0};
  std::pair<double, double> glance_at_{0.0, 0.0};
  Script script_;
};

// 식탁에 놓인 음식 접시 (로봇과 따로, 식탁마다 kTableSlots 자리). 로봇이 다음 배달을 가도 남고(12/5 총괄 5: 30~40 s 뒤 사라짐),
// 그 식탁 일행이 모두 kTableEmptyS 넘게 자리를 비우거나(떠남) 회수 로봇이 빈 그릇으로 가져갈 때 치운다
class Tables
{
public:
  // 놓기: prefer 자리(로봇 음식 모양과 같은 모양)가 비었으면 거기, 아니면 빈 자리, 다 찼으면 가장 오래된 자리. 쓴 자리 번호
  int place(const std::string & table, int prefer, const Pose & p, double t)
  {
    auto & sl = m_[table];
    int k = -1;
    if (prefer >= 0 && prefer < kTableSlots && !sl[prefer].it.shown) {k = prefer;}
    for (int i = 0; k < 0 && i < kTableSlots; ++i) {if (!sl[i].it.shown) {k = i;}}
    if (k < 0) {
      k = 0;
      for (int i = 1; i < kTableSlots; ++i) {if (sl[i].t < sl[k].t) {k = i;}}
    }
    sl[k] = {Item{true, p}, t};
    empty_since_.erase(table);
    return k;
  }

  // 회수: 가장 최근 접시를 치우고 그 자리를 돌려준다 (없으면 nullopt)
  std::optional<Pose> take(const std::string & table)
  {
    const auto r = take_slot(table);
    return r ? std::optional<Pose>(r->second) : std::nullopt;
  }

  // take와 같고 자리 번호도 (돌려놓기용)
  std::optional<std::pair<int, Pose>> take_slot(const std::string & table)
  {
    auto it = m_.find(table);
    if (it == m_.end()) {return std::nullopt;}
    int k = -1;
    for (int i = 0; i < kTableSlots; ++i) {
      if (it->second[i].it.shown && (k < 0 || it->second[i].t > it->second[k].t)) {k = i;}
    }
    if (k < 0) {return std::nullopt;}
    it->second[k].it.shown = false;
    return std::make_pair(k, it->second[k].it.pose);
  }

  // 회수가 안 되어 접시를 같은 자리에 되돌림
  void put_back(const std::string & table, int k, const Pose & p, double t)
  {
    if (k < 0 || k >= kTableSlots) {return;}
    m_[table][k] = {Item{true, p}, t};
  }

  // occupied(x, y) = 그 점 kTableNearR 안에 손님 몸이 있나. 접시가 있는 식탁마다 접시 가운데로 본다
  template<class F>
  void tick(double t, F occupied)
  {
    for (auto & [table, sl] : m_) {
      double x = 0, y = 0; int n = 0;
      for (const auto & a : sl) {if (a.it.shown) {x += a.it.pose.x; y += a.it.pose.y; ++n;}}
      if (n == 0) {empty_since_.erase(table); continue;}
      if (occupied(x / n, y / n)) {empty_since_.erase(table); continue;}
      auto e = empty_since_.emplace(table, t).first;
      if (t - e->second > kTableEmptyS) {
        for (auto & a : sl) {a.it.shown = false;}
        empty_since_.erase(e);
      }
    }
  }

  Item slot(const std::string & table, int k) const
  {
    auto it = m_.find(table);
    return it == m_.end() || k < 0 || k >= kTableSlots ? Item{} : it->second[k].it;
  }

private:
  struct Slot { Item it; double t{0}; };
  std::map<std::string, std::array<Slot, kTableSlots>> m_;
  std::map<std::string, double> empty_since_;
};

// 따라가는 카메라: 로봇 뒤 back m·옆 side m·높이 h, 방향은 시간 상수 tau s로 부드럽게
class FollowCam
{
public:
  FollowCam(double back = 2.6, double side = 0.8, double h = 1.9, double tau = 2.0)
  : back_(back), side_(side), h_(h), tau_(tau) {}
  Pose update(const Pose & r, double dt)
  {
    if (!init_) {c_ = std::cos(r.yaw); s_ = std::sin(r.yaw); init_ = true;}
    const double a = std::clamp(dt / tau_, 0.0, 1.0);
    c_ += (std::cos(r.yaw) - c_) * a; s_ += (std::sin(r.yaw) - s_) * a;
    const double h = std::atan2(s_, c_);
    Pose p{r.x - back_ * std::cos(h) - side_ * std::sin(h), r.y - back_ * std::sin(h) + side_ * std::cos(h), h_, 0};
    p.yaw = std::atan2(r.y - p.y, r.x - p.x);
    return p;
  }

private:
  double back_, side_, h_, tau_, c_{1}, s_{0};
  bool init_{false};
};

}  // namespace amr_gazebo::handoff
