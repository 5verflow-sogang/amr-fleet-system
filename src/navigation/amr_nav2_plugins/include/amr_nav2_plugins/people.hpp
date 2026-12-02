#ifndef AMR_NAV2_PLUGINS__PEOPLE_HPP_
#define AMR_NAV2_PLUGINS__PEOPLE_HPP_

// PeopleLayer의 ROS 없는 계산: 추적 트랙(perception/obstacles) 중 사람으로 볼 것을 고르고, 사람 + 개인 공간을
// costmap 비용으로 칠한다. gtest가 nav2_costmap_2d::Costmap2D에 그대로 칠해 본다.
//
// 그림 (숫자는 amr_bringup nav2_profile.py 식당 기준 원본에서 받는다):
//   중심선 = 지금 위치 → 움직이면 속도 방향 predict_time 뒤 위치 (등속 예측, 옛 DWA predict_dynamic_obstacles와 같은 모델:
//            amr_planning_core dwa.cpp evaluateDynamicObstacles의 obs + v·t)
//   중심선에서 core = 몸 반경 + 개인 공간 안 → LETHAL (지나갈 수 없음)
//   core ~ core + ramp_width → 252에서 1까지 선형 경사 (INSCRIBED 253 아래: 비용이지 벽은 아니다)

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include "amr_nav2_plugins/fleet_peers.hpp"

namespace amr_nav2_plugins
{

namespace people_cost
{
// nav2_costmap_2d/cost_values.hpp와 같은 값 (이 헤더를 ROS 없이 쓰려고 옮겨 적었다)
constexpr unsigned char FREE = 0;
constexpr unsigned char RAMP_MAX = 252;  // INSCRIBED_INFLATED_OBSTACLE(253) 바로 아래
constexpr unsigned char LETHAL = 254;
constexpr unsigned char NO_INFORMATION = 255;
}  // namespace people_cost

struct PeopleConfig
{
  double body_radius = 0.25;        // 사람 몸 반경 [m]. 트랙 반경이 더 크면 트랙 반경
  double personal_space = 0.35;     // 몸 밖 개인 공간 [m] (여기까지 LETHAL)
  double ramp_width = 0.5;          // 그 바깥 비용 경사 폭 [m]
  double predict_time = 1.0;        // 움직이는 사람을 속도 방향으로 늘려 그릴 시간 [s]
  double moving_min_speed = 0.15;   // 이 속력 [m/s] 미만이면 늘리지 않는다 (서 있는 사람의 추정 속도 잡음)
  double max_radius = 0.45;         // 트랙 반경이 이보다 크면 사람이 아니다 (테이블·벽 덩어리) [m]
  double peer_exclusion = 0.4;      // 다른 로봇 자리에서 이 거리 [m] 안 트랙은 로봇으로 보고 뺀다
  double min_age = 0.5;             // 처음 보인 뒤 이 시간 [s]이 지나야 그린다 (잠깐 생긴 유령 트랙)
  double track_timeout = 1.0;       // 추적 메시지가 이보다 오래되면 [s] 아무것도 그리지 않는다
  double max_extrapolation = 0.5;   // 메시지 시각 → 지금 외삽 상한 [s]
  double static_match_distance = 0.15;  // 트랙 중심 이 거리 [m] 안에 정적 지도 장애물 → 가구·벽 조각으로 보고 뺀다
  // 한 번 사람으로 그린 트랙은 가구 대조·반경 거르기에 걸려도 이 시간 [s] 더 그린다. 앉은 손님 중심이 가구에서 0.20~0.25 m라
  // static_match_distance와 여유가 0.05 m뿐 - 다리 점이 흔들리면 사람↔가구가 바뀌어 MPPI 길이 흔들린다 (12/3 설계 U4)
  double hold_time = 1.5;
};

// costmap 좌표계로 옮긴 트랙 하나
struct PersonTrack
{
  int32_t id = 0;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double radius = 0.0;
  bool dynamic = false;
  std::string class_name;
};

// 칠할 모양 하나: 선분 a→b에서 core 안 LETHAL, 그 밖 ramp_width 경사. soft면 core도 경사 최댓값(252)까지만
struct PersonShape
{
  Point2 a;
  Point2 b;
  double core = 0.6;
  int32_t id = 0;
  bool soft = false;
  bool held = false;   // 거르기에 걸렸지만 hold_time 유지로 그림 (유지 시계를 다시 늘리지 않는다)
};

inline double pointSegmentDistance(double px, double py, const Point2 & a, const Point2 & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  double t = 0.0;
  if (len2 > 1e-12) {
    t = std::clamp(((px - a.x) * dx + (py - a.y) * dy) / len2, 0.0, 1.0);
  }
  return std::hypot(px - (a.x + t * dx), py - (a.y + t * dy));
}

inline bool segmentsIntersect(const Point2 & p1, const Point2 & p2, const Point2 & q1, const Point2 & q2)
{
  auto cross = [](const Point2 & o, const Point2 & a, const Point2 & b) {
      return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
  const double d1 = cross(q1, q2, p1);
  const double d2 = cross(q1, q2, p2);
  const double d3 = cross(p1, p2, q1);
  const double d4 = cross(p1, p2, q2);
  return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}

// 선분 a→b와 다각형(내 몸) 사이 최소 거리. 겹치면 0
inline double segmentPolygonDistance(const Point2 & a, const Point2 & b, const std::vector<Point2> & polygon)
{
  if (polygon.size() < 3) {
    return std::numeric_limits<double>::infinity();
  }
  if (pointInPolygon(polygon, a.x, a.y) || pointInPolygon(polygon, b.x, b.y)) {
    return 0.0;
  }
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const Point2 & p = polygon[j];
    const Point2 & q = polygon[i];
    if (segmentsIntersect(a, b, p, q)) {
      return 0.0;
    }
    best = std::min(
      {best, pointSegmentDistance(a.x, a.y, p, q), pointSegmentDistance(b.x, b.y, p, q),
        pointSegmentDistance(p.x, p.y, a, b)});
  }
  return best;
}

// 중심선에서 거리 d인 칸의 비용
inline unsigned char personCost(double d, double core, double ramp_width, bool soft)
{
  if (d <= core) {
    return soft ? people_cost::RAMP_MAX : people_cost::LETHAL;
  }
  if (ramp_width <= 0.0 || d >= core + ramp_width) {
    return people_cost::FREE;
  }
  const double f = 1.0 - (d - core) / ramp_width;   // 1 (core 경계) → 0 (바깥 끝)
  const double cost = std::round(static_cast<double>(people_cost::RAMP_MAX) * f);
  return static_cast<unsigned char>(std::clamp(cost, 1.0, static_cast<double>(people_cost::RAMP_MAX)));
}

// 추적 메시지에서 사람으로 칠할 트랙을 고른다. (그린 뒤 hold_time 안인 트랙은 반경·가구 대조를 건너뛴다)
// - 클래스: 비었거나 unknown, person만 (카메라가 다른 클래스로 붙인 트랙은 사람이 아니다)
// - 반경: max_radius 이하 (사람은 LiDAR 높이에서 다리 둘 = 반경 0.1~0.35)
// - 다른 로봇 자리 peer_exclusion 안: 로봇 (식당 서빙 로봇은 LiDAR에 가운데 봉 하나로 보인다)
// - 정적 지도 장애물 static_match_distance 안 (person 클래스가 아니면): 테이블·의자 다리, 벽 조각
//   (식당 정답 지도는 로봇 키보다 낮은 물체를 전부 칠했다 - restaurant_gt.yaml. 추적 노드의 정적 지도 대조 R2는 꺼져 있다)
// - 처음 보인 뒤 min_age 미만: 유령 트랙. 마지막 메시지에 없는 트랙은 잊는다
// - 메시지가 track_timeout보다 오래되면 전부 지운다
class PeopleSelector
{
public:
  using StaticCheck = std::function<bool(double, double)>;

  PeopleSelector() = default;
  explicit PeopleSelector(const PeopleConfig & config)
  : config_(config) {}

  const PeopleConfig & config() const {return config_;}

  // 추적 메시지 하나 (stamp = 메시지 시각 [s]). 트랙 좌표계는 상관없다(유지 시간만 센다)
  void update(double stamp, const std::vector<int32_t> & ids)
  {
    if (has_stamp_ && stamp < stamp_) {
      first_seen_.clear();   // 시각이 거꾸로 감 (시뮬레이션 리셋)
      drawn_.clear();
    }
    std::map<int32_t, double> next;
    for (const int32_t id : ids) {
      auto it = first_seen_.find(id);
      next[id] = (it == first_seen_.end()) ? stamp : it->second;
    }
    first_seen_.swap(next);
    stamp_ = stamp;
    has_stamp_ = true;
  }

  bool stale(double now) const
  {
    return !has_stamp_ || now - stamp_ > config_.track_timeout;
  }

  double stamp() const {return stamp_;}

  // tracks: 마지막 메시지의 트랙(costmap 좌표계), peers: 다른 로봇 자리(costmap 좌표계),
  // on_static: (x, y)에서 static_match_distance 안에 정적 지도 장애물이 있으면 true (없으면 빈 함수)
  std::vector<PersonShape> select(
    double now, const std::vector<PersonTrack> & tracks, const std::vector<Point2> & peers,
    const StaticCheck & on_static) const
  {
    std::vector<PersonShape> out;
    if (stale(now)) {
      return out;
    }
    const double dt = std::clamp(now - stamp_, 0.0, config_.max_extrapolation);
    for (const PersonTrack & t : tracks) {
      const bool person_class = t.class_name == "person";
      if (!person_class && !t.class_name.empty() && t.class_name != "unknown") {
        continue;
      }
      const bool held = isHeld(t.id);
      bool filtered = t.radius > config_.max_radius;
      if (filtered && !held) {
        continue;
      }
      auto seen = first_seen_.find(t.id);
      if (seen == first_seen_.end() || stamp_ - seen->second < config_.min_age) {
        continue;
      }
      bool near_peer = false;
      for (const Point2 & p : peers) {
        if (std::hypot(t.x - p.x, t.y - p.y) <= config_.peer_exclusion) {
          near_peer = true;
          break;
        }
      }
      if (near_peer) {
        continue;
      }
      if (!person_class && on_static && on_static(t.x, t.y)) {
        if (!held) {
          continue;
        }
        filtered = true;
      }
      const double speed = std::hypot(t.vx, t.vy);
      const bool moving = speed >= config_.moving_min_speed;
      PersonShape shape;
      shape.id = t.id;
      shape.held = filtered;
      // 반경이 상한을 넘었는데 유지 중이면 상한으로 그린다 (유지가 큰 덩어리를 키우지 않게)
      shape.core = std::max(std::min(t.radius, config_.max_radius), config_.body_radius) + config_.personal_space;
      // 메시지 시각 → 지금 (움직일 때만, 서 있는 사람의 속도 잡음으로 미끄러지지 않게)
      shape.a = moving ? Point2{t.x + t.vx * dt, t.y + t.vy * dt} : Point2{t.x, t.y};
      shape.b = moving ?
        Point2{shape.a.x + t.vx * config_.predict_time, shape.a.y + t.vy * config_.predict_time} : shape.a;
      out.push_back(shape);
    }
    return out;
  }

  // 이번에 그린 모양들을 기억한다 (stamp = 그 추적 메시지 시각). 레이어가 select 뒤 원본 선택기에 알린다
  void rememberDrawn(const std::vector<PersonShape> & shapes)
  {
    for (const PersonShape & s : shapes) {
      if (!s.held) {
        drawn_[s.id] = stamp_;
      }
    }
    for (auto it = drawn_.begin(); it != drawn_.end(); ) {
      it = (stamp_ - it->second > config_.hold_time) ? drawn_.erase(it) : std::next(it);
    }
  }

  // 마지막으로 그린 뒤 hold_time 안이면 true (메시지 시각 기준)
  bool isHeld(int32_t id) const
  {
    auto it = drawn_.find(id);
    return it != drawn_.end() && stamp_ - it->second <= config_.hold_time;
  }

private:
  PeopleConfig config_;
  std::map<int32_t, double> drawn_;
  std::map<int32_t, double> first_seen_;
  double stamp_{0.0};
  bool has_stamp_{false};
};

// 내 몸이 이미 사람 core에 들어가 있으면 그 사람은 soft로: core를 LETHAL로 두면 MPPI 모든 궤적이 충돌이라 멀어지지도
// 못하고(FleetPeerLayer가 내 몸 칸을 비우는 것과 같은 이유), 전역 NavFn은 출발 칸이 막혀 경로를 못 낸다.
// soft면 core가 252라 비용은 크지만 벽은 아니고, 멀어질수록 비용이 줄어 빠져나오는 쪽이 고른다
inline void markSoft(std::vector<PersonShape> & shapes, const std::vector<Point2> & own_footprint)
{
  for (PersonShape & s : shapes) {
    s.soft = segmentPolygonDistance(s.a, s.b, own_footprint) < s.core;
  }
}

// 모양들이 차지하는 직사각형 (core + ramp)
inline void shapeBounds(
  const std::vector<PersonShape> & shapes, double ramp_width,
  double & min_x, double & min_y, double & max_x, double & max_y)
{
  for (const PersonShape & s : shapes) {
    const double r = s.core + ramp_width;
    min_x = std::min(min_x, std::min(s.a.x, s.b.x) - r);
    min_y = std::min(min_y, std::min(s.a.y, s.b.y) - r);
    max_x = std::max(max_x, std::max(s.a.x, s.b.x) + r);
    max_y = std::max(max_y, std::max(s.a.y, s.b.y) + r);
  }
}

// Grid: nav2_costmap_2d::Costmap2D와 같은 worldToMapEnforceBounds·mapToWorld·getCost·setCost.
// [min_i, max_i) × [min_j, max_j) 안만 칠한다. 이미 있는 값보다 클 때만 쓴다 (다른 층 장애물을 지우지 않는다).
// 알 수 없음(255)은 LETHAL일 때만 덮는다
template<class Grid>
void paintPeople(
  Grid & grid, const std::vector<PersonShape> & shapes, double ramp_width,
  int min_i, int min_j, int max_i, int max_j)
{
  for (const PersonShape & s : shapes) {
    const double r = s.core + ramp_width;
    int x0 = 0;
    int y0 = 0;
    int x1 = 0;
    int y1 = 0;
    grid.worldToMapEnforceBounds(std::min(s.a.x, s.b.x) - r, std::min(s.a.y, s.b.y) - r, x0, y0);
    grid.worldToMapEnforceBounds(std::max(s.a.x, s.b.x) + r, std::max(s.a.y, s.b.y) + r, x1, y1);
    x0 = std::max(x0, min_i);
    y0 = std::max(y0, min_j);
    x1 = std::min(x1, max_i - 1);
    y1 = std::min(y1, max_j - 1);
    for (int j = y0; j <= y1; ++j) {
      for (int i = x0; i <= x1; ++i) {
        double wx = 0.0;
        double wy = 0.0;
        grid.mapToWorld(i, j, wx, wy);
        const unsigned char cost = personCost(pointSegmentDistance(wx, wy, s.a, s.b), s.core, ramp_width, s.soft);
        if (cost == people_cost::FREE) {
          continue;
        }
        const unsigned char old = grid.getCost(i, j);
        if (old == people_cost::NO_INFORMATION) {
          if (cost == people_cost::LETHAL) {
            grid.setCost(i, j, cost);
          }
          continue;
        }
        if (cost > old) {
          grid.setCost(i, j, cost);
        }
      }
    }
  }
}

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__PEOPLE_HPP_
