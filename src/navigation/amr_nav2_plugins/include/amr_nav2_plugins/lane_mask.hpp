#ifndef AMR_NAV2_PLUGINS__LANE_MASK_HPP_
#define AMR_NAV2_PLUGINS__LANE_MASK_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"

namespace amr_nav2_plugins
{

// 식당 길 비용 마스크 (amr_bringup lane_map이 만든 map_server 꼴 yaml + 8비트 PGM, mode raw: 픽셀 = costmap 값).
// LaneCostLayer가 쓰는 ROS 비의존 부분 - 읽기, 세계 좌표 조회, costmap에 max로 얹기.
class LaneMask
{
public:
  // yaml을 읽고 옆 PGM을 읽는다. 실패하면 false와 이유. mode는 raw만 받는다 (픽셀이 곧 비용).
  bool load(const std::string & yaml_path, std::string & error);

  bool empty() const {return data_.empty();}
  unsigned int width() const {return width_;}
  unsigned int height() const {return height_;}
  double resolution() const {return resolution_;}
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}
  // 세계 좌표가 마스크 밖이면 false. 행 0이 아래쪽(y 작은 쪽)
  bool costAt(double wx, double wy, std::uint8_t & cost) const;
  std::uint8_t maxValue() const;

  // costmap 칸마다 그 칸 중심의 마스크 값 (마스크 밖 0). 크기 = size_x × size_y, 인덱스 = j * size_x + i.
  // 해상도·원점이 달라도 칸 중심으로 가장 가까운 마스크 칸을 고른다.
  std::vector<std::uint8_t> alignTo(const nav2_costmap_2d::Costmap2D & costmap) const;

private:
  unsigned int width_{0};
  unsigned int height_{0};
  double resolution_{0.0};
  double origin_x_{0.0};
  double origin_y_{0.0};
  std::vector<std::uint8_t> data_;
};

// 8비트 P5 PGM (머리말 # 주석 허용) → 행 0이 위쪽인 픽셀. 실패하면 false
bool readPgm(
  const std::string & path, unsigned int & width, unsigned int & height,
  std::vector<std::uint8_t> & pixels, std::string & error);

// 길 비용을 master에 max로 얹는다 ([min_i, max_i) × [min_j, max_j)). 모르는 칸(NO_INFORMATION)은 그대로 두고,
// 얹는 값은 내접(253) 아래로 자른다 - 길 비용은 NavFn이 막힌 칸으로 보지 않아야 한다 (다른 길이 없으면 지나간다)
void applyLaneCost(
  const std::vector<std::uint8_t> & aligned, nav2_costmap_2d::Costmap2D & master,
  int min_i, int min_j, int max_i, int max_j);

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__LANE_MASK_HPP_
