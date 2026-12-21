#ifndef AMR_NAV2_PLUGINS__SAFETY_BAND_CRITIC_HPP_
#define AMR_NAV2_PLUGINS__SAFETY_BAND_CRITIC_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "amr_nav2_plugins/safety_band.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

// MPPI(Humble 1.1.20) critic 관리자는 critics 목록 이름 앞에 "mppi::critics::"를 붙여 클래스를 찾는다
// (critic_manager.cpp getFullName). 그래서 우리 critic도 이 이름공간에 둔다.
namespace mppi::critics
{

// 안전 노드가 막을 궤적에 큰 비용 (식당 설계 원칙 3: 바깥 층이 먼저 비키고 안전 노드는 거의 안 걸리게).
// 12/2 MPPI 측정: 안전 노드 정지 대부분이 MPPI가 안전 노드 규칙(속도별 앞 띠·옆 s)을 몰라 막힐 명령을 계속 고르고,
// 안전 노드가 그 명령을 0으로 바꾸고, 진행 실패(10 s)마다 복구하는 "조용한 정지"였다.
// 샘플 궤적마다 앞 몇 스텝의 (명령, 자세)에 안전 노드와 같은 판정(amr_nav2_plugins::safety_band = collision.path_hazard
// stopping_band=True)을 돌려, 막히는 스텝 수 × cost_weight를 더한다.
//
// 입력은 costmap이 아니라 안전 노드와 같은 scan 원시 점이다:
// - 안전 노드는 costmap이 아니라 LiDAR 점을 본다. costmap LETHAL 칸은 5 cm 격자로 양자화돼(칸 중심 ±2.5 cm) 저속 띠
//   0.066 m와 같은 크기의 오차가 나고, 다른 로봇 레이어(FleetPeerLayer)처럼 안전 노드가 못 보는 것도 들어 있다
//   (그건 ObstaclesCritic이 이미 몸 모양으로 막는다)
// - 계산량: 로컬 창 6×6 m의 LETHAL 칸은 벽·테이블 둘레로 수백~천 칸이지만 scan은 720점이고, 받을 때 2 cm 칸으로 솎고
//   2.5 m 밖을 버리면 대개 수백 점이다. 거기서 궤적마다 "닿을 수 있는 거리" 안의 점만 본다(거리 정렬 + 끊기)
class SafetyBandCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

protected:
  void onScan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg);

  // 받은 scan 점 (costmap 전역 좌표 = 궤적과 같은 좌표, 받을 때 TF로 옮겨 둔다)
  struct Cloud
  {
    std::vector<amr_nav2_plugins::safety_band::Point> points;
    rclcpp::Time stamp;
  };

  std::mutex mutex_;
  std::shared_ptr<const Cloud> cloud_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Clock::SharedPtr clock_;

  // 파라미터 (식당 값은 amr_bringup nav2_profile.py 기준 원본에서 넣는다)
  unsigned int power_{1};
  float weight_{100.0f};
  double reaction_time_{0.3};
  double decel_{1.0};
  double angular_accel_{3.2};
  double stop_margin_{0.05};
  double band_minimum_{0.05};
  double extra_margin_{0.03};
  double side_margin_{0.05};
  double horizon_min_{0.5};
  double hazard_dt_{0.05};
  double half_length_{0.2825};
  double half_width_{0.2685};
  int check_steps_{3};
  int step_stride_{3};
  std::string scan_topic_{"scan"};
  double scan_timeout_{0.5};
  double point_cell_{0.02};
  double max_point_range_{2.5};
};

}  // namespace mppi::critics

#endif  // AMR_NAV2_PLUGINS__SAFETY_BAND_CRITIC_HPP_
