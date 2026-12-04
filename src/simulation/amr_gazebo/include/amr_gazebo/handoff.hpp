// 음식 주고받기 규칙 (fleet_handoff_system 플러그인과 gtest가 같이 쓴다. Gazebo·ROS에 기대지 않는다).
//
// 로봇 한 대 = 접시 하나. 판의 /fleet/task_status 단계에 맞춰 접시가 어디 있는지만 정한다:
//   픽업 docking 시작      → 가장 가까운 윗면(카운터) 위에 나타남 (직원이 올려 둔 것)
//   loading                → 윗면 → 쟁반, kMoveS 동안 살짝 들어 올리는 호
//   move_to_dropoff·docking → 쟁반 위 (로봇을 따라감)
//   unloading              → 쟁반 → 가장 가까운 윗면(식탁·퇴식대), kMoveS 동안
//   COMPLETED              → 그 윗면 위에 kHoldS(회수 작업은 kHoldDirtyS) 동안 남았다가 사라짐
//   FAILED                 → 실은 채면 다음 loading까지 쟁반 위, 아니면 사라짐
// 겉모습만 바꾼다: 접시는 충돌체가 없고 라이다 높이(0.38 m)보다 위에 있다.
#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace amr_gazebo::handoff
{

constexpr double kMoveS = 2.0;        // 판 loading·unloading 단계 길이(실측 약 2 s)와 같게
constexpr double kLift = 0.12;        // 옮기는 동안 들어 올리는 높이 (m)
constexpr double kHoldS = 40.0;
constexpr double kHoldDirtyS = 10.0;
constexpr double kMargin = 0.15;      // 윗면 가장자리에서 안쪽 (m)
constexpr double kTrayX = -0.05;      // 쟁반 3단 윗면 가운데 (로봇 몸 기준 x, m) — serving.xacro
constexpr double kTrayZ = 1.06;       // 쟁반 3단 윗면 높이 (로봇 원점 기준, m)

struct Pose { double x{0}, y{0}, z{0}, yaw{0}; };

// 윗면 상자 (월드 기준 가운데·방향·반폭·윗면 높이)
struct Surface { double cx, cy, yaw, hx, hy, top; };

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

// a → b, 부드럽게 시작·끝, 가운데서 kLift 들어 올림
inline Pose carry(const Pose & a, const Pose & b, double u)
{
  u = std::clamp(u, 0.0, 1.0);
  const double s = u * u * (3 - 2 * u);
  return {a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s, a.z + (b.z - a.z) * s + kLift * std::sin(M_PI * s), b.yaw};
}

enum class Where { kHidden, kSource, kLoading, kTray, kUnloading, kPlaced };

// 로봇 한 대의 접시
class Plate
{
public:
  // 판 사건 하나 (같은 단계 반복 보고는 무시). robot = 그 순간 로봇 자세
  void on_status(const std::string & task, int state, const std::string & phase, double t, const Pose & robot,
                 const std::vector<Surface> & surfaces)
  {
    if (task == task_ && state == state_ && phase == phase_) {return;}
    const bool new_task = task != task_;
    task_ = task; state_ = state; phase_ = phase;
    if (state == 2) {                                          // 완료
      if (where_ == Where::kUnloading || where_ == Where::kTray) {
        if (where_ == Where::kTray && !nearest_spot(surfaces, robot.x, robot.y, dst_)) {where_ = Where::kHidden; return;}
        where_ = Where::kPlaced; t0_ = t;
      }
      return;
    }
    if (state == 3) {                                          // 실패: 실은 채면 쟁반 위 유지
      if (where_ != Where::kTray && where_ != Where::kLoading && where_ != Where::kUnloading) {where_ = Where::kHidden;}
      else {where_ = Where::kTray;}
      return;
    }
    const bool loaded = where_ == Where::kTray || where_ == Where::kLoading || where_ == Where::kUnloading;
    // 픽업 도착(docking·loading, 아직 안 실음): 접시를 카운터에 둔다. 식탁에 남은 앞 접시는 이때 치운다 (로봇당 접시 하나)
    if ((phase == "docking" || phase == "loading") && !loaded && (new_task || where_ != Where::kSource)) {
      if (!nearest_spot(surfaces, robot.x, robot.y, src_)) {where_ = Where::kHidden; return;}
      src_.yaw = robot.yaw; where_ = Where::kSource; dirty_ = task.rfind("return", 0) == 0;
    }
    if (phase == "loading" && where_ == Where::kSource) {where_ = Where::kLoading; t0_ = t;}
    else if (phase == "move_to_dropoff" && (where_ == Where::kSource || where_ == Where::kLoading)) {where_ = Where::kTray;}
    else if (phase == "unloading" && where_ == Where::kTray) {
      if (!nearest_spot(surfaces, robot.x, robot.y, dst_)) {return;}
      dst_.yaw = robot.yaw; where_ = Where::kUnloading; t0_ = t;
    }
  }

  // 지금 접시 자세. false = 숨김 (바닥 밑으로)
  bool pose(double t, const Pose & robot, Pose & out)
  {
    switch (where_) {
      case Where::kHidden: return false;
      case Where::kSource: out = src_; return true;
      case Where::kLoading:
        if (t - t0_ >= kMoveS) {where_ = Where::kTray; out = tray(robot); return true;}
        out = carry(src_, tray(robot), (t - t0_) / kMoveS); return true;
      case Where::kTray: out = tray(robot); return true;
      case Where::kUnloading:
        if (t - t0_ >= kMoveS) {out = dst_; return true;}      // 완료 사건이 오면 kPlaced로
        out = carry(tray(robot), dst_, (t - t0_) / kMoveS); return true;
      case Where::kPlaced:
        if (t - t0_ >= (dirty_ ? kHoldDirtyS : kHoldS)) {where_ = Where::kHidden; return false;}
        out = dst_; return true;
    }
    return false;
  }

  bool dirty() const {return dirty_;}
  Where where() const {return where_;}

private:
  std::string task_, phase_;
  int state_{-1};
  Where where_{Where::kHidden};
  Pose src_, dst_;
  double t0_{0};
  bool dirty_{false};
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
