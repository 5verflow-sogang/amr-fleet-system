#ifndef AMR_NAV2_PLUGINS__FLEET_PEERS_HPP_
#define AMR_NAV2_PLUGINS__FLEET_PEERS_HPP_

// FleetPeerLayer의 ROS 없는 계산: 다른 로봇 위치(/fleet/robot_states, 2 Hz)를 지금 시각으로 외삽하고
// 차체 사각형을 만든다. LiDAR 스캔면(지면 0.38 m)이 차체(0.03~0.33 m) 위를 지나 로봇끼리 서로를
// 못 보므로 위치 공유로 대신한다.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace amr_nav2_plugins
{

struct Point2
{
  double x;
  double y;
};

struct PeerPose
{
  double x;
  double y;
  double yaw;
  // 제자리에 min_still_s 넘게 있었나 (min_still_s 0이면 늘 true). 레이어가 서 있는 로봇과 지나가는 로봇을 다르게 그린다
  bool still = true;
};

class PeerTracker
{
public:
  // amr_msgs/RobotState MODE_* (메시지 헤더 없이 시험하려고 값으로 둔다. fleet_peer_layer.cpp static_assert가 맞춘다)
  static constexpr std::uint8_t kModeIdle = 0;
  static constexpr std::uint8_t kModeBusy = 1;

  struct Config
  {
    double timeout_s = 2.0;            // 이보다 오래 소식이 없으면 뺀다 (상태 주기 0.5 s의 4배)
    double max_extrapolation_s = 1.0;  // 외삽 상한. 그 뒤로는 마지막 속도로 더 밀지 않는다
    double max_speed = 2.0;            // 속도 추정 상한 (로봇 최대 2.0 m/s). 위치가 튀면 잘라 낸다
    double max_velocity_dt_s = 2.0;    // 두 상태 간격이 이보다 길면 속도를 추정하지 않는다
    // 이만큼 오래 제자리(still_radius_m 안)에 있던 로봇만 still로 표시한다. 0이면 모두 still (지역 costmap: 움직이는 로봇도 벽).
    // 전역 costmap용 (12/5 GCP 이야기 판): 지나가는 로봇을 벽으로 그리면 NavFn이 그때마다 반대쪽 먼 길로 바꿨다가 그 로봇이
    // 비키면 되돌아와, 매장에서 싣고 떠나는 로봇이 제자리 U턴을 두 번 했다 (경로 길이 8→14→10 m, 사건 46건 중 대부분이
    // 움직이는 로봇 곁). 서 있는 로봇(싣는 중·충전·대치로 선 로봇)만 전역이 돌아가고, 지나가는 로봇은 지역(MPPI·안전 노드)이 기다린다
    double min_still_s = 0.0;
    double still_radius_m = 0.10;      // 이보다 덜 움직였으면 제자리 (상태 위치 오차 수 cm보다 크게)
    // 상태로 머무는 로봇 가리기 (12/5): 켜면 CHARGING·ERROR·ESTOP은 곧바로 still, IDLE은 idle_still_s, BUSY(움직임·기다림·싣기·
    // 내리기)는 min_still_s를 넘게 제자리일 때만 still (대비). 시간만 보면 마주 서서 기다리는 로봇이 관제 대치 해소(10 s)·양보(8 s)보다
    // 먼저 벽이 되어 경로가 뒤집혔다 (맥 pick1, 문턱 8 s). "비켜 줄 로봇인가 머무를 로봇인가"는 상태가 안다.
    // IDLE을 곧바로 벽으로 두지 않는 까닭: 배달을 끝낸 로봇은 테이블 앞에서 잠깐(관제 idle_return_s) IDLE이었다가 복귀로 BUSY가 된다.
    // 그 사이만 벽이면 지나가는 로봇 경로가 벽→먼 길→원래 길로 뒤집힌다
    bool stay_by_mode = false;
    double idle_still_s = 0.0;
  };

  PeerTracker() = default;
  explicit PeerTracker(const Config & config)
  : config_(config) {}

  // 같은 로봇의 더 오래된(또는 같은 시각) 상태는 무시한다
  // mode: amr_msgs/RobotState MODE_* (MODE_BUSY = 1). stay_by_mode가 꺼져 있으면 안 쓴다
  void update(
    const std::string & id, double t, double x, double y, double yaw, std::uint8_t mode = kModeBusy)
  {
    auto it = peers_.find(id);
    if (it == peers_.end()) {
      peers_[id] = Peer{t, x, y, yaw, 0.0, 0.0, x, y, t, mode};
      return;
    }
    Peer & p = it->second;
    const double dt = t - p.t;
    if (dt <= 0.0) {
      return;
    }
    double vx = 0.0;
    double vy = 0.0;
    if (dt <= config_.max_velocity_dt_s) {
      vx = (x - p.x) / dt;
      vy = (y - p.y) / dt;
      const double speed = std::hypot(vx, vy);
      if (speed > config_.max_speed) {
        vx *= config_.max_speed / speed;
        vy *= config_.max_speed / speed;
      }
    }
    double still_x = p.still_x;
    double still_y = p.still_y;
    double still_since = p.still_since;
    if (std::hypot(x - still_x, y - still_y) > config_.still_radius_m) {
      still_x = x;
      still_y = y;
      still_since = t;
    }
    p = Peer{t, x, y, yaw, vx, vy, still_x, still_y, still_since, mode};
  }

  // now 기준 살아 있는 로봇들의 외삽 자세. 시계가 상태 시각보다 앞서 있지 않으면(age < 0) 외삽하지 않는다
  std::vector<PeerPose> predict(double now) const
  {
    std::vector<PeerPose> out;
    for (const auto & kv : peers_) {
      const Peer & p = kv.second;
      const double age = now - p.t;
      if (age > config_.timeout_s) {
        continue;
      }
      double need_s = config_.min_still_s;
      if (config_.stay_by_mode && p.mode != kModeBusy) {
        need_s = p.mode == kModeIdle ? config_.idle_still_s : 0.0;
      }
      const bool still = need_s <= 0.0 || now - p.still_since >= need_s;
      const double dt = std::clamp(age, 0.0, config_.max_extrapolation_s);
      out.push_back(PeerPose{p.x + p.vx * dt, p.y + p.vy * dt, p.yaw, still});
    }
    return out;
  }

  std::size_t size() const {return peers_.size();}

private:
  struct Peer
  {
    double t;
    double x;
    double y;
    double yaw;
    double vx;
    double vy;
    // 제자리 기준점과 그 자리에 머문 시작 시각 (still_radius_m 밖으로 나가면 새로 잡는다)
    double still_x;
    double still_y;
    double still_since;
    std::uint8_t mode;
  };
  Config config_;
  std::map<std::string, Peer> peers_;
};

// 중심 (x, y), 방향 yaw인 사각형(반길이·반폭 + padding)의 꼭짓점 4개 (반시계)
inline std::vector<Point2> footprintCorners(
  const PeerPose & pose, double half_length, double half_width, double padding)
{
  const double hl = half_length + padding;
  const double hw = half_width + padding;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  std::vector<Point2> out;
  for (const auto & local : {Point2{hl, hw}, Point2{-hl, hw}, Point2{-hl, -hw}, Point2{hl, -hw}}) {
    out.push_back(Point2{pose.x + c * local.x - s * local.y, pose.y + s * local.x + c * local.y});
  }
  return out;
}

// 다각형 안이면 true (짝홀 규칙). 꼭짓점이 3개 미만이면 false
inline bool pointInPolygon(const std::vector<Point2> & polygon, double x, double y)
{
  bool inside = false;
  const std::size_t n = polygon.size();
  if (n < 3) {
    return false;
  }
  for (std::size_t i = 0, j = n - 1; i < n; j = i++) {
    const Point2 & a = polygon[i];
    const Point2 & b = polygon[j];
    if ((a.y > y) != (b.y > y) && x < (b.x - a.x) * (y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

// 노드 네임스페이스("/amr_01" 또는 "/amr_01/sub")의 첫 칸 = 로봇 이름. 없으면 빈 문자열
inline std::string robotIdFromNamespace(const std::string & ns)
{
  const std::size_t start = ns.find_first_not_of('/');
  if (start == std::string::npos) {
    return "";
  }
  const std::size_t end = ns.find('/', start);
  return ns.substr(start, end == std::string::npos ? std::string::npos : end - start);
}

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__FLEET_PEERS_HPP_
