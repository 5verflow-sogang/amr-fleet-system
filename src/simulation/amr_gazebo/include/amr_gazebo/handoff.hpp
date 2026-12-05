// 음식·빈 그릇 주고받기 겉모습 규칙 (fleet_handoff_system 플러그인과 gtest가 같이 쓴다. Gazebo·ROS에 기대지 않는다).
//
// 누가 무엇을 하나는 로봇이 선 정차 자리(stations_restaurant.yaml 이름)와 판 /fleet/task_status 단계로 정한다
// (작업 이름에 기대지 않는다 — 키오스크·장면·관제 어디서 낸 작업이든 같다):
//   매장 stall_N  loading   = 직원이 카운터의 음식을 들어 로봇 쟁반에 올림        (kStallLoad)
//   테이블 tNN    unloading = 앉아 있던 손님이 일어나 쟁반의 음식을 꺼내 식탁에   (kTableUnload)
//   테이블 tNN    loading   = 손님이 일어나 식탁의 빈 그릇을 쟁반에 올림           (kTableLoad)
//   퇴식구 return_N unloading = 퇴식구 직원이 쟁반의 빈 그릇을 선반에              (kReturnUnload)
// 시각(단계 시작 t0부터): reach_on~reach_off 사람이 손을 뻗고, move_start부터 move_s 동안 그릇이 src → 손 → dst로 옮겨진다.
// done = 사람이 동작을 끝낸 시각 (dynamic_obstacles_node가 이때 /fleet/handoff_done을 낸다 — 같은 값을 amr_gazebo.handoff_story가 둘에 준다).
// 사람이 없으면(테이블에 앉은 손님 없음) 그릇은 안 옮겨진다: 내릴 음식은 쟁반에 남고, 올릴 빈 그릇은 안 생긴다.
// 로봇이 끝나기 전에 떠나면(판 단계가 바뀜) 그 순간 옮김을 끝낸 자리로 놓는다.
// 겉모습만: 그릇은 충돌체가 없고 라이다 높이(0.38 m)보다 위에 있다.
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace amr_gazebo::handoff
{

constexpr double kLift = 0.10;        // 옮기는 동안 들어 올리는 높이 (m)
constexpr double kHoldS = 40.0;       // 식탁에 놓인 음식이 남는 시간 (먹기 시작)
constexpr double kHoldDirtyS = 15.0;  // 선반에 놓인 빈 그릇이 남는 시간
constexpr double kMargin = 0.15;      // 윗면 가장자리에서 안쪽 (m)
constexpr double kTrayX = -0.05;      // 쟁반 3단 윗면 가운데 (로봇 몸 기준 x, m) — serving.xacro
constexpr double kTrayZ = 1.06;       // 쟁반 3단 윗면 높이 (로봇 원점 기준, m)
constexpr double kHandFwd = 0.43;     // 손 뻗기 자세 손 위치 (몸 앞, guest_actor_pose.reach)
constexpr double kHandZ = 1.16;
constexpr double kStationR = 0.6;     // 로봇이 이 안에 있으면 그 정차 자리에 선 것

struct Pose { double x{0}, y{0}, z{0}, yaw{0}; };

// 윗면 상자 (월드 기준 가운데·방향·반폭·윗면 높이)
struct Surface { double cx, cy, yaw, hx, hy, top; };

struct Station { std::string name; double x, y, yaw; };

enum class Kind { kNone, kStallLoad, kTableUnload, kTableLoad, kReturnUnload };

struct Timing { double reach_on, reach_off, move_start, move_s, done; };

// 기본 시각 (amr_gazebo/handoff_story.py TIMING과 같다 — 판에서는 realism_world가 그 값을 SDF로 넘긴다)
inline Timing default_timing(Kind k)
{
  switch (k) {
    case Kind::kStallLoad: return {1.0, 6.5, 3.0, 2.5, 9.0};
    case Kind::kTableUnload: return {0.5, 6.0, 3.2, 2.0, 8.0};
    case Kind::kTableLoad: return {0.5, 7.0, 3.4, 2.5, 10.0};
    case Kind::kReturnUnload: return {1.0, 6.5, 3.0, 2.5, 8.0};
    default: return {0, 0, 0, 0, 0};
  }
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
  double bd = kStationR;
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

// 로봇 앞 d m 지점에서 가장 가까운 윗면 위 점 (카운터 뒤쪽·식탁 로봇 쪽 끝·선반)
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
  return {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s + lift * std::sin(M_PI * s), b.yaw};
}

// src → (손) → dst. 손이 있으면 앞 절반은 src → 손, 뒤 절반은 손 → dst
inline Pose carry_via(const Pose & src, const std::optional<Pose> & hand, const Pose & dst, double u)
{
  if (!hand) {return carry(src, dst, u);}
  return u < 0.5 ? carry(src, *hand, u * 2.0, 0.04) : carry(*hand, dst, u * 2.0 - 1.0, 0.04);
}

// 보이는 그릇 하나 (없으면 shown false)
struct Item { bool shown{false}; Pose pose; };

struct View
{
  Item food, dirty, food_left, dirty_left;   // 옮기는·쟁반 위 / 식탁·선반에 놓인 것
};

// 손 찾기: kind와 정차 자리를 받아 손 뻗은 사람의 몸 자세 (없으면 nullopt). 손 위치는 hand_of(몸)
using HandLookup = std::function<std::optional<Pose>(Kind, const std::string & station)>;

// 로봇 한 대
class Robot
{
public:
  explicit Robot(std::map<Kind, Timing> timing = {}) : timing_(std::move(timing)) {}

  Timing timing(Kind k) const
  {
    auto it = timing_.find(k);
    return it == timing_.end() ? default_timing(k) : it->second;
  }

  // 판 사건 (같은 보고 반복은 무시). station = 로봇이 선 정차 자리 이름 ("" = 없음)
  void on_status(const std::string & task, int state, const std::string & phase, double t, const Pose & robot,
                 const std::string & station, const std::vector<Surface> & surfaces)
  {
    if (task == task_ && state == state_ && phase == phase_) {return;}
    task_ = task; state_ = state; phase_ = phase;
    if (active_ != Kind::kNone && !(state == 1 && phase == active_phase_)) {
      // 로봇이 옮김이 끝나기 전에 떠남: 직원은 이미 손에 든 것을 끝까지 놓은 것으로, 손님은 손을 뻗기 전이면 안 받은 것으로
      if (by_staff(active_) || hand_) {finish(t, robot);} else {active_ = Kind::kNone;}
    }
    if (state != 1) {return;}
    // 매장에 닿음(docking): 직원이 담아 둔 음식이 카운터 직원 쪽에 놓여 있다
    if (phase == "docking" && starts_with(station, "stall_") && cargo_ == Cargo::kNone) {
      Pose p;
      if (spot_ahead(surfaces, robot, 1.25, p)) {waiting_ = Item{true, p};}
      return;
    }
    const Kind k = kind_of(station, phase);
    if (k == Kind::kNone) {return;}
    active_ = k; active_phase_ = phase; station_ = station; t0_ = t; hand_.reset(); hand_done_ = false;
    have_src_ = have_dst_ = false;
    switch (k) {
      case Kind::kStallLoad:
        if (waiting_.shown) {src_ = waiting_.pose; have_src_ = true;}
        else {have_src_ = spot_ahead(surfaces, robot, 1.25, src_);}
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
  }

  // 지금 보이는 것. hand = 손 찾기 (move_start에 한 번 부른다)
  View update(double t, const Pose & robot, const HandLookup & hand)
  {
    if (food_left_.shown && t > food_left_until_) {food_left_.shown = false;}
    if (dirty_left_.shown && t > dirty_left_until_) {dirty_left_.shown = false;}
    double u = 0.0;
    if (active_ != Kind::kNone) {
      const Timing tm = timing(active_);
      const double el = t - t0_;
      if (el >= tm.move_start && !hand_done_) {
        hand_done_ = true;
        if (hand) {
          const auto body = hand(active_, station_);
          if (body) {hand_ = hand_of(*body);}
        }
        if (!by_staff(active_) && !hand_) {missing_ = true; active_ = Kind::kNone;}   // 손님이 없다: 안 옮긴다
      }
      u = tm.move_s > 0 ? (el - tm.move_start) / tm.move_s : 1.0;
      if (active_ != Kind::kNone && u >= 1.0) {finish(t, robot);}
    }
    View v;
    v.food_left = food_left_;
    v.dirty_left = dirty_left_;
    if (active_ == Kind::kNone) {
      if (cargo_ == Cargo::kFood) {v.food = {true, tray(robot)};}
      if (cargo_ == Cargo::kDirty) {v.dirty = {true, tray(robot)};}
      if (waiting_.shown) {v.food = waiting_;}
      return v;
    }
    const bool load = active_ == Kind::kStallLoad || active_ == Kind::kTableLoad;
    if (load && !have_src_) {return v;}                      // 올릴 자리를 못 찾음: 아무것도 안 보임
    const Pose src = load ? src_ : tray(robot);
    const Pose dst = load ? tray(robot) : (have_dst_ ? dst_ : tray(robot));
    const Item moving{true, u <= 0.0 ? src : carry_via(src, hand_, dst, u)};
    (dirty_ ? v.dirty : v.food) = moving;
    return v;
  }

  // 지금 손을 뻗고 있어야 하는 직원 이름 ("" = 없음)
  std::string staff_reaching(double t) const
  {
    if (active_ == Kind::kNone || !by_staff(active_)) {return "";}
    const Timing tm = timing(active_);
    const double el = t - t0_;
    return el >= tm.reach_on && el < tm.reach_off ? staff_of(station_) : "";
  }

  const std::string & station() const {return station_;}
  Kind active() const {return active_;}
  bool missing() const {return missing_;}
  enum class Cargo { kNone, kFood, kDirty };
  Cargo cargo() const {return cargo_;}

private:
  // 옮김을 끝낸 자리로 (시간이 다 됐거나 로봇이 떠남)
  void finish(double t, const Pose & robot)
  {
    switch (active_) {
      case Kind::kStallLoad: cargo_ = Cargo::kFood; break;
      case Kind::kTableLoad: if (have_src_) {cargo_ = Cargo::kDirty;} break;
      case Kind::kTableUnload:
        if (have_dst_) {food_left_ = {true, dst_}; food_left_until_ = t + kHoldS;}
        cargo_ = Cargo::kNone;
        break;
      case Kind::kReturnUnload:
        if (have_dst_) {dirty_left_ = {true, dst_}; dirty_left_until_ = t + kHoldDirtyS;}
        cargo_ = Cargo::kNone;
        break;
      default: break;
    }
    (void)robot;
    active_ = Kind::kNone;
  }

  std::map<Kind, Timing> timing_;
  std::string task_, phase_, active_phase_, station_;
  int state_{-1};
  Kind active_{Kind::kNone};
  double t0_{0};
  Pose src_, dst_;
  bool have_src_{false}, have_dst_{false}, dirty_{false}, hand_done_{false}, missing_{false};
  std::optional<Pose> hand_;
  Cargo cargo_{Cargo::kNone};
  Item waiting_, food_left_, dirty_left_;
  double food_left_until_{0}, dirty_left_until_{0};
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
