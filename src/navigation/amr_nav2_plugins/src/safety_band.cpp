#include "amr_nav2_plugins/safety_band.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace amr_nav2_plugins::safety_band
{

namespace
{
// collision.path_hazard와 같은 문턱: 이만큼 넘게 가까워져야 "가까워지는 점"이다 (그대로 나란히 가는 벽은 아님)
constexpr double kCloserEps = 1e-3;
// |v| 이 값 이하면 앞 띠를 보지 않는다 (제자리 회전), w 이 값 미만이면 직진으로 본다 - Python과 같은 값
constexpr double kLinearEps = 1e-3;
constexpr double kAngularEps = 1e-6;
}  // namespace

double frontBand(double linear_x, double reaction_time, double decel, double stop_margin, double minimum)
{
  if (!(std::isfinite(linear_x) && reaction_time >= 0.0 && decel > 0.0 && stop_margin >= 0.0 &&
    minimum >= 0.0))
  {
    throw std::invalid_argument("띠 입력이 잘못됐다: v=" + std::to_string(linear_x));
  }
  const double speed = std::abs(linear_x);
  return std::max(minimum, speed * reaction_time + speed * speed / (2.0 * decel) + stop_margin);
}

double bandHorizon(double linear_x, double reaction_time, double decel, double minimum)
{
  if (!(std::isfinite(linear_x) && reaction_time >= 0.0 && decel > 0.0 && minimum >= 0.0)) {
    throw std::invalid_argument("시간 입력이 잘못됐다: v=" + std::to_string(linear_x));
  }
  return std::max(minimum, reaction_time + std::abs(linear_x) / (2.0 * decel));
}

double footprintClearance(double x, double y, double half_length, double half_width)
{
  // std::hypot은 넘침 방지 처리로 sqrt보다 몇 배 느리다. 몸 근처 거리(< 수 m)라 넘침은 없다
  const double dx = std::max(std::abs(x) - half_length, 0.0);
  const double dy = std::max(std::abs(y) - half_width, 0.0);
  return std::sqrt(dx * dx + dy * dy);
}

Motion::Motion(double linear_x, double angular_z, double horizon, double dt)
: linear_x_(linear_x), angular_z_(angular_z)
{
  valid_ = std::isfinite(linear_x) && std::isfinite(angular_z) && std::isfinite(horizon) &&
    std::isfinite(dt) && dt > 0.0;
  if (!valid_) {
    return;
  }
  // numpy.arange(dt, horizon + dt/2, dt): 길이 ceil((stop − start)/step), 값 start + i·(두 번째 − 첫 번째)
  start_ = dt;
  const double stop = horizon + 0.5 * dt;
  const double count = std::ceil((stop - start_) / dt);
  if (!(count > 0.0)) {
    return;
  }
  count_ = static_cast<std::size_t>(count);
  delta_ = (start_ + dt) - start_;
  last_time_ = count_ == 1 ? start_ : start_ + static_cast<double>(count_ - 1) * delta_;
}

void Motion::build() const
{
  built_ = true;
  times_.resize(count_);
  px_.resize(count_);
  py_.resize(count_);
  cos_.resize(count_);
  sin_.resize(count_);
  // θ_i = w·(start + i·delta): (cos, sin)를 한 스텝 각 w·delta씩 돌려 간다
  double c = std::cos(angular_z_ * start_);
  double s = std::sin(angular_z_ * start_);
  const double cd = std::cos(angular_z_ * delta_);
  const double sd = std::sin(angular_z_ * delta_);
  const bool straight = std::abs(angular_z_) < kAngularEps;
  const double radius = straight ? 0.0 : linear_x_ / angular_z_;
  for (std::size_t i = 0; i < count_; ++i) {
    const double t = (i == 0) ? start_ : start_ + static_cast<double>(i) * delta_;
    times_[i] = t;
    cos_[i] = c;
    sin_[i] = s;
    if (straight) {
      px_[i] = linear_x_ * t;
      py_[i] = 0.0;
    } else {
      px_[i] = radius * s;
      py_[i] = radius * (1.0 - c);
    }
    const double cn = c * cd - s * sd;
    s = s * cd + c * sd;
    c = cn;
  }
}

Motion::Box Motion::zoneBox(const HazardRule & rule) const
{
  const double inf = std::numeric_limits<double>::infinity();
  Box box{inf, -inf, inf, -inf};
  if (!valid_ || count_ == 0) {
    return box;
  }
  if (!built_) {
    build();
  }
  const double side = std::max(rule.side_margin, 0.0);
  const double speed = std::abs(linear_x_);
  const bool forward = linear_x_ > kLinearEps;
  const bool backward = linear_x_ < -kLinearEps;
  const double y_half = rule.half_width + side;
  for (std::size_t i = 0; i < count_; ++i) {
    const double reach = rule.stopping_band ?
      std::max(rule.front_margin - speed * times_[i], 0.0) : rule.front_margin;
    const double front = rule.half_length + std::max(side, forward ? reach : 0.0);
    const double back = -rule.half_length - std::max(side, backward ? reach : 0.0);
    for (const double bx : {back, front}) {
      for (const double by : {-y_half, y_half}) {
        // τ 뒤 몸 좌표의 꼭짓점 → 판정 자세 몸 좌표: 몸 중심 (px, py), 회전 θ
        const double x = px_[i] + cos_[i] * bx - sin_[i] * by;
        const double y = py_[i] + sin_[i] * bx + cos_[i] * by;
        box.xmin = std::min(box.xmin, x);
        box.xmax = std::max(box.xmax, x);
        box.ymin = std::min(box.ymin, y);
        box.ymax = std::max(box.ymax, y);
      }
    }
  }
  // 반올림으로 경계 점을 잘못 거르지 않게 1 µm 넉넉히
  constexpr double kPad = 1e-6;
  box.xmin -= kPad;
  box.xmax += kPad;
  box.ymin -= kPad;
  box.ymax += kPad;
  return box;
}

bool Motion::pointHazard(const HazardRule & rule, double x, double y, double now) const
{
  if (!valid_ || count_ == 0) {
    return false;
  }
  if (!built_) {
    build();
  }
  const double hx = rule.half_length;
  const double hy = rule.half_width;
  const double speed = std::abs(linear_x_);
  const bool forward = linear_x_ > kLinearEps;
  const bool backward = linear_x_ < -kLinearEps;
  // 거리 비교는 제곱으로 (critic이 점 × 시각 × 샘플만큼 부르는 곳이라 sqrt를 뺀다). sqrt(c²) < r ⇔ c² < r² (r > 0),
  // 반올림 차이는 1e-16 m 수준이라 벡터 경계(≥ 5 mm)를 뒤집지 않는다
  const double closer = now - kCloserEps;
  if (!(closer > 0.0)) {
    return false;  // 이미 1 mm 안(겹침 포함)이면 더 가까워질 수 없다 (Python: clearance ≥ 0 < now − 1e-3 이 거짓)
  }
  const double closer2 = closer * closer;
  const double side2 = rule.side_margin * rule.side_margin;
  for (std::size_t i = 0; i < count_; ++i) {
    // τ 뒤 차체 좌표로 옮긴 점
    const double dx = x - px_[i];
    const double dy = y - py_[i];
    const double qx = cos_[i] * dx + sin_[i] * dy;
    const double qy = -sin_[i] * dx + cos_[i] * dy;
    const double ax = std::max(std::abs(qx) - hx, 0.0);
    const double ay = std::max(std::abs(qy) - hy, 0.0);
    const double clearance2 = ax * ax + ay * ay;
    if (!(clearance2 < closer2)) {
      continue;  // 가까워지지 않는다 - 멀어지는 명령은 막지 않는다
    }
    if (rule.side_margin >= 0.0 && clearance2 <= side2) {
      return true;
    }
    const double reach = rule.stopping_band ?
      std::max(rule.front_margin - speed * times_[i], 0.0) : rule.front_margin;
    if (forward && qx > hx && qx <= hx + reach && std::abs(qy) <= hy) {
      return true;
    }
    if (backward && qx < -hx && qx >= -hx - reach && std::abs(qy) <= hy) {
      return true;
    }
  }
  return false;
}

double Motion::reachBound(const HazardRule & rule) const
{
  const double circumscribed = std::hypot(rule.half_length, rule.half_width);
  const double t = lastTime();
  // 부동소수 오차로 경계 점을 잘못 끊지 않게 1 µm 넉넉히
  return std::max(rule.front_margin, rule.side_margin) +
         (std::abs(linear_x_) + std::abs(angular_z_) * circumscribed) * t + 1e-6;
}

std::optional<double> pathHazard(
  const std::vector<Point> & points, double linear_x, double angular_z, double length, double width,
  double front_margin, double side_margin, double horizon, double dt, bool stopping_band)
{
  if (!(std::isfinite(linear_x) && std::isfinite(angular_z))) {
    return std::nullopt;
  }
  const Motion motion(linear_x, angular_z, horizon, dt);
  const HazardRule rule{0.5 * length, 0.5 * width, front_margin, side_margin, stopping_band};
  std::optional<double> best;
  for (const auto & p : points) {
    if (!(std::isfinite(p.x) && std::isfinite(p.y))) {
      continue;
    }
    const double now = footprintClearance(p.x, p.y, rule.half_length, rule.half_width);
    if (motion.pointHazard(rule, p.x, p.y, now) && (!best || now < *best)) {
      best = now;
    }
  }
  return best;
}

bool pathBlocked(
  const std::vector<Point> & points, const std::vector<double> & now, const Motion & motion,
  const HazardRule & rule, double dx, double dy, double dyaw)
{
  if (!motion.valid() || motion.size() == 0) {
    return false;
  }
  const double bound = motion.reachBound(rule);
  const bool shifted = dx != 0.0 || dy != 0.0 || dyaw != 0.0;
  // 기준 몸 → 판정 자세 몸: 기준 좌표의 점 p → R(−dyaw)·(p − d). 몸 위 점은 최대 |d| + |dyaw|·외접 움직였다
  const double shift = std::hypot(dx, dy) + std::abs(dyaw) * std::hypot(rule.half_length, rule.half_width);
  const double c = std::cos(dyaw);
  const double s = std::sin(dyaw);
  const std::size_t n = std::min(points.size(), now.size());
  bool have_box = false;
  Motion::Box box{};
  for (std::size_t j = 0; j < n; ++j) {
    if (now[j] - shift > bound) {
      break;  // now 오름차순: 뒤 점은 모두 판정 자세에서도 bound보다 멀다
    }
    double x = points[j].x;
    double y = points[j].y;
    double near = now[j];
    if (shifted) {
      const double ex = x - dx;
      const double ey = y - dy;
      x = c * ex + s * ey;
      y = -s * ex + c * ey;
    }
    if (!have_box) {
      box = motion.zoneBox(rule);  // 거리 상한 안에 점이 하나라도 있을 때만 만든다
      have_box = true;
    }
    if (!box.contains(x, y)) {
      continue;
    }
    if (shifted) {
      near = footprintClearance(x, y, rule.half_length, rule.half_width);
      if (near > bound) {
        continue;
      }
    }
    if (motion.pointHazard(rule, x, y, near)) {
      return true;
    }
  }
  return false;
}

}  // namespace amr_nav2_plugins::safety_band
