#ifndef AMR_NAV2_PLUGINS__LANE_COST_LAYER_HPP_
#define AMR_NAV2_PLUGINS__LANE_COST_LAYER_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "amr_nav2_plugins/lane_mask.hpp"
#include "nav2_costmap_2d/layer.hpp"

namespace amr_nav2_plugins
{

// 식당 "다닐 길 지도" 전역 costmap 층 (12/3 주행 설계 v2). 길 파일(amr_bringup lanes/restaurant_lanes.yaml)에서 만든
// 비용 마스크(길 위 0, 길 밖 중간 비용, 한 대 폭 미만 아주 비쌈, lethal 없음)를 읽어 전역 costmap에 max로 얹는다 →
// NavFn이 아무 빈 바닥이 아니라 검사한 길을 따른다.
// planner_server 안 플러그인이라 새 프로세스가 없다 (Nav2 KeepoutFilter는 마스크 서버 + 필터 정보 서버가 로봇마다 떠
// DDS 참가자 한계를 넘는다). 마스크는 시작할 때 한 번 읽는다 - 고치면 planner_server를 다시 띄운다.
// 파라미터: enabled, mask_yaml (절대 경로 또는 package://<패키지>/<share 안 경로>)
class LaneCostLayer : public nav2_costmap_2d::Layer
{
public:
  LaneCostLayer() = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;
  void matchSize() override;
  void reset() override {}
  bool isClearable() override {return false;}

  // package://<패키지>/<경로> → 그 패키지 share 폴더 안 경로. 그 밖은 그대로
  static std::string resolvePath(const std::string & path);

private:
  void realign(const nav2_costmap_2d::Costmap2D & master);

  LaneMask mask_;
  std::string mask_path_;
  // master 칸마다 마스크 값 (matchSize·크기 바뀜 때 다시 계산)
  std::vector<std::uint8_t> aligned_;
  unsigned int aligned_x_{0};
  unsigned int aligned_y_{0};
  double aligned_res_{0.0};
  double aligned_ox_{0.0};
  double aligned_oy_{0.0};
  // 처음(또는 다시 맞춘 뒤) 한 번 전체 영역을 bounds에 넣어 지도 전체에 얹게 한다
  bool need_full_bounds_{true};
};

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__LANE_COST_LAYER_HPP_
