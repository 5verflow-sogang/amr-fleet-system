#ifndef AMR_NAV2_PLUGINS__SAFETY_BAND_HPP_
#define AMR_NAV2_PLUGINS__SAFETY_BAND_HPP_

#include <cstddef>
#include <optional>
#include <vector>

// 안전 노드(amr_safety)의 진행 경로 판정을 C++로 옮긴 것 (ROS 비의존).
// 원본: amr_perception_core/collision.py front_band·band_horizon·path_hazard(stopping_band=True).
// MPPI critic(SafetyBandCritic)이 샘플 궤적마다 "안전 노드가 이 명령을 막는가"를 같은 규칙으로 미리 본다 -
// 12/2 측정에서 안전 노드 정지 시간 대부분이 MPPI가 그 규칙을 몰라 막힐 궤적을 계속 고른 것(조용한 정지)이었다.
// Python과 결과가 같은지는 test_safety_band.cpp가 path_hazard_band_vectors.json으로 본다.
namespace amr_nav2_plugins::safety_band
{

struct Point
{
  double x;
  double y;
};

// 속도별 앞 정지 띠 [m] d(v) = |v|·t + v²/(2a) + s, 최소 minimum (collision.front_band).
// 입력이 잘못되면(v가 유한하지 않음, t·s·minimum < 0, a ≤ 0) std::invalid_argument.
double frontBand(double linear_x, double reaction_time, double decel, double stop_margin, double minimum);

// 띠와 짝인 내다보는 시간 [s] = t + |v|/(2a), 최소 minimum (collision.band_horizon).
double bandHorizon(double linear_x, double reaction_time, double decel, double minimum);

// 몸 좌표(x 앞·y 왼쪽, 원점 = 차체 중심) 점과 차체 사각형 사이 거리 [m], 안이면 0 (collision.footprint_clearance).
double footprintClearance(double x, double y, double half_length, double half_width);

// 판정 규칙 값 (몸 크기·띠·옆 여유)
struct HazardRule
{
  double half_length;
  double half_width;
  double front_margin;    // 지금 자리에서 잰 앞 띠 [m] (stopping_band면 frontBand + 여유)
  double side_margin;     // 옆·모서리 스침 여유 [m]
  bool stopping_band;     // true: τ 뒤 앞 띠 = max(front_margin − |v|τ, 0) (식당). false: 시각마다 같은 띠 (물류센터)
};

// 한 명령 (v, w)을 horizon 동안 등속 원호로 따라간 자세들. 점마다 삼각함수를 다시 계산하지 않게 한 번 만든다.
// 시각은 numpy arange(dt, horizon + dt/2, dt)와 같다: dt·(i+1)이 아니라 dt + i·dt (같은 반올림).
class Motion
{
public:
  Motion(double linear_x, double angular_z, double horizon, double dt);

  bool valid() const {return valid_;}
  double linearX() const {return linear_x_;}
  double angularZ() const {return angular_z_;}
  // 마지막 내다본 시각 [s] (자세가 없으면 0)
  double lastTime() const {return last_time_;}
  std::size_t size() const {return count_;}

  // 점 하나가 위험한가: 어느 시각에 지금(now = footprintClearance)보다 1 mm 넘게 가까워지면서
  // 앞 띠(진행 방향) 또는 옆 side_margin 안에 든다 (collision.path_hazard의 점별 조건 그대로)
  bool pointHazard(const HazardRule & rule, double x, double y, double now) const;

  // 위험할 수 있는 점의 지금 거리 상한 [m]. 이보다 먼 점은 pointHazard가 늘 false다:
  // 위험 ⇒ 그 시각 거리 ≤ max(front_margin, side_margin), 그리고 몸 위 점은 τ 동안 최대 |v|τ + |w|τ·외접만큼 움직인다
  // (원호의 현 ≤ 호, 회전은 외접 반지름 안의 점을 |w|τ·외접 이하로 옮긴다).
  double reachBound(const HazardRule & rule) const;

  // 위험할 수 있는 점이 들어갈 수 있는 상자 (판정 자세 몸 좌표, 축 정렬). 상자 밖 점은 pointHazard가 늘 false다:
  // 위험 ⇒ 어느 시각 τ에 그 시각 몸 좌표로 옆 판정(몸 ⊕ side) 또는 앞 띠 [hx, hx + reach(τ)] × [−hy, hy] 안이고,
  // 둘 다 사각형 [−hx − 뒤, hx + 앞] × [−hy − side, hy + side] 안이다. 그 사각형 꼭짓점을 모든 τ에 대해 옮겨 감싼다.
  // 거리 상한(reachBound)은 앞 띠 길이를 옆으로도 써서 좁은 통로 옆 벽(몸 옆 0.23 m)을 못 거른다 - 상자는 거른다
  struct Box
  {
    double xmin, xmax, ymin, ymax;
    bool contains(double x, double y) const {return x >= xmin && x <= xmax && y >= ymin && y <= ymax;}
  };
  Box zoneBox(const HazardRule & rule) const;

private:
  // 자세 표는 처음 쓸 때 만든다: critic에서 대부분의 (궤적, 스텝)은 닿을 수 있는 거리 안에 점이 없어
  // reachBound만 보고 끝난다. cos·sin은 덧셈 정리로 이어 계산한다(삼각함수 4번, 시각마다 2번이 아니라).
  // 오차는 시각 수 × 1e-16 수준이라 판정 경계(mm)와 상관없다
  void build() const;

  bool valid_{false};
  double linear_x_{0.0};
  double angular_z_{0.0};
  double start_{0.0};
  double delta_{0.0};
  double last_time_{0.0};
  std::size_t count_{0};
  mutable bool built_{false};
  mutable std::vector<double> times_, px_, py_, cos_, sin_;
};

// collision.path_hazard와 같은 결과: 위험한 점들 중 지금 차체에서 가장 가까운 거리 [m], 없으면 nullopt.
// 유한하지 않은 점은 뺀다. v·w가 유한하지 않으면 nullopt.
std::optional<double> pathHazard(
  const std::vector<Point> & points, double linear_x, double angular_z, double length, double width,
  double front_margin, double side_margin, double horizon, double dt = 0.05, bool stopping_band = false);

// critic용 빠른 판정: 위험한 점이 하나라도 있으면 true (pathHazard(...).has_value()와 같다).
// points·now는 기준 몸 좌표(지금 로봇 자세)의 점과 그 차체 거리이고 now 오름차순이어야 한다.
// 판정 자세가 기준에서 (dx, dy, dyaw) 옮겨진 자리면 점을 그 몸 좌표로 바꿔 본다 (dx·dy는 기준 몸 좌표).
// 기준 거리 − 옮긴 거리 상한(|d| + |dyaw|·외접)이 reachBound보다 크면 거기서 끊는다 (정렬돼 있어 뒤 점은 다 더 멀다).
bool pathBlocked(
  const std::vector<Point> & points, const std::vector<double> & now, const Motion & motion,
  const HazardRule & rule, double dx = 0.0, double dy = 0.0, double dyaw = 0.0);

}  // namespace amr_nav2_plugins::safety_band

#endif  // AMR_NAV2_PLUGINS__SAFETY_BAND_HPP_
