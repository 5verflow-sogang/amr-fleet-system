#include "amr_nav2_plugins/lane_mask.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <sstream>

#include "nav2_costmap_2d/cost_values.hpp"
#include "yaml-cpp/yaml.h"

namespace amr_nav2_plugins
{

namespace
{

// PGM 머리말 다음 토큰 (공백·# 주석 건너뜀)
bool nextToken(const std::string & data, std::size_t & pos, std::string & token)
{
  while (pos < data.size()) {
    if (std::isspace(static_cast<unsigned char>(data[pos]))) {
      ++pos;
    } else if (data[pos] == '#') {
      const auto eol = data.find('\n', pos);
      pos = eol == std::string::npos ? data.size() : eol + 1;
    } else {
      break;
    }
  }
  const auto start = pos;
  while (pos < data.size() && !std::isspace(static_cast<unsigned char>(data[pos]))) {
    ++pos;
  }
  token = data.substr(start, pos - start);
  return !token.empty();
}

std::string directoryOf(const std::string & path)
{
  const auto slash = path.find_last_of('/');
  return slash == std::string::npos ? std::string(".") : path.substr(0, slash);
}

}  // namespace

bool readPgm(
  const std::string & path, unsigned int & width, unsigned int & height,
  std::vector<std::uint8_t> & pixels, std::string & error)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    error = "PGM을 열 수 없다: " + path;
    return false;
  }
  const std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::size_t pos = 0;
  std::string magic, w, h, maxval;
  if (!nextToken(data, pos, magic) || magic != "P5" || !nextToken(data, pos, w) ||
    !nextToken(data, pos, h) || !nextToken(data, pos, maxval))
  {
    error = "8비트 P5 PGM 머리말이 아니다: " + path;
    return false;
  }
  try {
    width = static_cast<unsigned int>(std::stoul(w));
    height = static_cast<unsigned int>(std::stoul(h));
    if (std::stoul(maxval) > 255) {
      error = "16비트 PGM은 읽지 않는다: " + path;
      return false;
    }
  } catch (const std::exception &) {
    error = "PGM 크기를 읽을 수 없다: " + path;
    return false;
  }
  ++pos;  // 머리말 끝 공백 하나
  const std::size_t count = static_cast<std::size_t>(width) * height;
  if (width == 0 || height == 0 || data.size() < pos + count) {
    error = "PGM 픽셀이 모자란다: " + path;
    return false;
  }
  pixels.assign(data.begin() + static_cast<std::ptrdiff_t>(pos),
    data.begin() + static_cast<std::ptrdiff_t>(pos + count));
  return true;
}

bool LaneMask::load(const std::string & yaml_path, std::string & error)
{
  YAML::Node doc;
  try {
    doc = YAML::LoadFile(yaml_path);
  } catch (const std::exception & e) {
    error = "마스크 yaml을 읽을 수 없다: " + yaml_path + " (" + e.what() + ")";
    return false;
  }
  try {
    if (!doc["mode"] || doc["mode"].as<std::string>() != "raw") {
      error = "마스크 yaml mode가 raw가 아니다 (픽셀 = costmap 값이어야 한다): " + yaml_path;
      return false;
    }
    std::string image = doc["image"].as<std::string>();
    if (image.empty() || image[0] != '/') {
      image = directoryOf(yaml_path) + "/" + image;
    }
    const double resolution = doc["resolution"].as<double>();
    const auto origin = doc["origin"].as<std::vector<double>>();
    if (resolution <= 0.0 || origin.size() < 2) {
      error = "마스크 yaml resolution·origin이 이상하다: " + yaml_path;
      return false;
    }
    unsigned int w = 0, h = 0;
    std::vector<std::uint8_t> top_first;
    if (!readPgm(image, w, h, top_first, error)) {
      return false;
    }
    // PGM은 위쪽 행이 먼저 - costmap처럼 행 0이 아래쪽(y 작은 쪽)이 되게 뒤집는다
    data_.resize(top_first.size());
    for (unsigned int r = 0; r < h; ++r) {
      std::copy_n(
        top_first.begin() + static_cast<std::ptrdiff_t>(r) * w, w,
        data_.begin() + static_cast<std::ptrdiff_t>(h - 1 - r) * w);
    }
    width_ = w;
    height_ = h;
    resolution_ = resolution;
    origin_x_ = origin[0];
    origin_y_ = origin[1];
  } catch (const std::exception & e) {
    error = "마스크 yaml 키가 모자라거나 형식이 틀렸다: " + yaml_path + " (" + e.what() + ")";
    data_.clear();
    return false;
  }
  return true;
}

bool LaneMask::costAt(double wx, double wy, std::uint8_t & cost) const
{
  if (data_.empty()) {
    return false;
  }
  const double fx = std::floor((wx - origin_x_) / resolution_);
  const double fy = std::floor((wy - origin_y_) / resolution_);
  if (fx < 0.0 || fy < 0.0 || fx >= width_ || fy >= height_) {
    return false;
  }
  cost = data_[static_cast<std::size_t>(fy) * width_ + static_cast<std::size_t>(fx)];
  return true;
}

std::uint8_t LaneMask::maxValue() const
{
  return data_.empty() ? 0 : *std::max_element(data_.begin(), data_.end());
}

std::vector<std::uint8_t> LaneMask::alignTo(const nav2_costmap_2d::Costmap2D & costmap) const
{
  const unsigned int sx = costmap.getSizeInCellsX();
  const unsigned int sy = costmap.getSizeInCellsY();
  std::vector<std::uint8_t> out(static_cast<std::size_t>(sx) * sy, 0);
  for (unsigned int j = 0; j < sy; ++j) {
    for (unsigned int i = 0; i < sx; ++i) {
      double wx = 0.0, wy = 0.0;
      costmap.mapToWorld(i, j, wx, wy);
      std::uint8_t c = 0;
      if (costAt(wx, wy, c)) {
        out[static_cast<std::size_t>(j) * sx + i] = c;
      }
    }
  }
  return out;
}

void applyLaneCost(
  const std::vector<std::uint8_t> & aligned, nav2_costmap_2d::Costmap2D & master,
  int min_i, int min_j, int max_i, int max_j)
{
  const int sx = static_cast<int>(master.getSizeInCellsX());
  const int sy = static_cast<int>(master.getSizeInCellsY());
  if (aligned.size() != static_cast<std::size_t>(sx) * static_cast<std::size_t>(sy)) {
    return;
  }
  min_i = std::max(0, min_i);
  min_j = std::max(0, min_j);
  max_i = std::min(sx, max_i);
  max_j = std::min(sy, max_j);
  constexpr std::uint8_t kCap = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1;
  unsigned char * grid = master.getCharMap();
  for (int j = min_j; j < max_j; ++j) {
    const std::size_t row = static_cast<std::size_t>(j) * static_cast<std::size_t>(sx);
    for (int i = min_i; i < max_i; ++i) {
      const std::size_t k = row + static_cast<std::size_t>(i);
      const std::uint8_t lane = std::min(aligned[k], kCap);
      const unsigned char old = grid[k];
      if (lane > old && old != nav2_costmap_2d::NO_INFORMATION) {
        grid[k] = lane;
      }
    }
  }
}

}  // namespace amr_nav2_plugins
