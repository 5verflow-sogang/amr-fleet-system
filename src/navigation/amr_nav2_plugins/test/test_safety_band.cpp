// 안전 노드 진행 경로 판정 C++ 판(safety_band)이 Python(amr_perception_core collision.py)과 같은지.
// 시험 벡터: amr_perception_core/test/data/path_hazard_band_vectors.json (make_path_hazard_band_vectors.py가 Python으로 만든다).
//
// 경계 허용 오차: C++도 double로 Python(numpy float64)과 같은 식·같은 순서(시각 = numpy arange 방식)로 계산해
// 띠·시간은 1e-12, 거리는 1e-9까지 같아야 한다. 위험 여부는 정확히 같아야 한다 - 벡터의 경계 경우는 띠 끝에서
// 5 mm 이상 떨어지게 만들어져 있어(예: 0.6 m/s 띠 0.41 vs 점 0.40·0.42) 반올림 차이(1e-15 m)로 뒤집히지 않는다.
// critic은 궤적 좌표(float)를 double로 바꿔 쓰므로 실제 운용에서는 1e-6 m 수준 차이가 날 수 있다 - 띠 여유 0.03 m에 비해 무시한다.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "amr_nav2_plugins/safety_band.hpp"

namespace sb = amr_nav2_plugins::safety_band;

namespace
{

nlohmann::json loadVectors()
{
  std::ifstream in(SAFETY_BAND_VECTORS);
  if (!in) {
    ADD_FAILURE() << "시험 벡터를 못 읽음: " << SAFETY_BAND_VECTORS;
    return {};
  }
  return nlohmann::json::parse(in);
}

std::vector<sb::Point> pointsOf(const nlohmann::json & arr)
{
  std::vector<sb::Point> out;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto & p : arr) {
    out.push_back({p[0].is_null() ? nan : p[0].get<double>(), p[1].is_null() ? nan : p[1].get<double>()});
  }
  return out;
}

// critic처럼 유한한 점만, 차체 거리 오름차순으로
void sortByClearance(
  const std::vector<sb::Point> & in, double hl, double hw, std::vector<sb::Point> & pts, std::vector<double> & now)
{
  std::vector<std::pair<double, sb::Point>> tmp;
  for (const auto & p : in) {
    if (std::isfinite(p.x) && std::isfinite(p.y)) {
      tmp.push_back({sb::footprintClearance(p.x, p.y, hl, hw), p});
    }
  }
  std::sort(tmp.begin(), tmp.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  pts.clear();
  now.clear();
  for (const auto & t : tmp) {
    now.push_back(t.first);
    pts.push_back(t.second);
  }
}

// 판정 자세(몸 좌표 점 q)를 기준 몸 좌표로: 자세가 기준에서 (dx, dy, dyaw)면 p = d + R(dyaw)·q
sb::Point toReference(const sb::Point & q, double dx, double dy, double dyaw)
{
  const double c = std::cos(dyaw);
  const double s = std::sin(dyaw);
  return {dx + c * q.x - s * q.y, dy + s * q.x + c * q.y};
}

}  // namespace

TEST(SafetyBandVectors, MatchPythonPathHazard)
{
  const auto doc = loadVectors();
  ASSERT_TRUE(doc.contains("vectors"));
  const auto & vectors = doc["vectors"];
  ASSERT_GE(vectors.size(), 20u);
  for (const auto & vec : vectors) {
    const std::string name = vec["name"];
    SCOPED_TRACE(name);
    const auto & in = vec["input"];
    const auto & ex = vec["expected"];
    const double v = in["linear_x"];
    const double w = in["angular_z"];
    const double length = in["length"];
    const double width = in["width"];
    const double margin = sb::frontBand(v, in["reaction_time"], in["decel"], in["stop_margin"], in["minimum"]) +
      in["extra_margin"].get<double>();
    const double horizon = sb::bandHorizon(v, in["reaction_time"], in["decel"], in["horizon_min"]);
    EXPECT_NEAR(margin, ex["front_margin"].get<double>(), 1e-12);
    EXPECT_NEAR(horizon, ex["horizon"].get<double>(), 1e-12);

    const auto points = pointsOf(in["points"]);
    const double side = in["side_margin"];
    const double dt = in["dt"];
    const auto result = sb::pathHazard(points, v, w, length, width, margin, side, horizon, dt, true);
    ASSERT_EQ(result.has_value(), ex["hazard"].get<bool>());
    if (result) {
      EXPECT_NEAR(*result, ex["clearance"].get<double>(), 1e-9);
    } else {
      EXPECT_TRUE(ex["clearance"].is_null());
    }

    // critic 경로(정렬 + 끊기)도 같은 답
    std::vector<sb::Point> pts;
    std::vector<double> now;
    sortByClearance(points, 0.5 * length, 0.5 * width, pts, now);
    const sb::Motion motion(v, w, horizon, dt);
    const sb::HazardRule rule{0.5 * length, 0.5 * width, margin, side, true};
    EXPECT_EQ(sb::pathBlocked(pts, now, motion, rule), result.has_value());

    // 궤적 뒤쪽 스텝처럼 판정 자세가 기준에서 옮겨진 경우: 같은 점을 기준 좌표로 놓고 옮긴 자세로 판정해도 같은 답
    const double dx = 0.37;
    const double dy = -0.21;
    const double dyaw = 0.6;
    std::vector<sb::Point> ref;
    for (const auto & p : points) {
      if (std::isfinite(p.x) && std::isfinite(p.y)) {
        ref.push_back(toReference(p, dx, dy, dyaw));
      }
    }
    sortByClearance(ref, 0.5 * length, 0.5 * width, pts, now);
    EXPECT_EQ(sb::pathBlocked(pts, now, motion, rule, dx, dy, dyaw), result.has_value());
  }
}

TEST(SafetyBand, FrontBandAndHorizonMatchDocumentedValues)
{
  // collision.front_band 설명의 값: 0.8 m/s → 0.61, 0.3 → 0.185, 0.05 → 0.066 m
  EXPECT_NEAR(sb::frontBand(0.8, 0.3, 1.0, 0.05, 0.05), 0.61, 1e-12);
  EXPECT_NEAR(sb::frontBand(0.3, 0.3, 1.0, 0.05, 0.05), 0.185, 1e-12);
  EXPECT_NEAR(sb::frontBand(-0.05, 0.3, 1.0, 0.05, 0.05), 0.06625, 1e-12);
  EXPECT_NEAR(sb::frontBand(0.0, 0.3, 1.0, 0.0, 0.05), 0.05, 1e-12);
  EXPECT_NEAR(sb::bandHorizon(0.8, 0.3, 1.0, 0.5), 0.7, 1e-12);
  EXPECT_NEAR(sb::bandHorizon(0.1, 0.3, 1.0, 0.5), 0.5, 1e-12);
  EXPECT_THROW(sb::frontBand(std::nan(""), 0.3, 1.0, 0.05, 0.05), std::invalid_argument);
  EXPECT_THROW(sb::frontBand(0.5, 0.3, 0.0, 0.05, 0.05), std::invalid_argument);
  EXPECT_THROW(sb::bandHorizon(0.5, -0.1, 1.0, 0.5), std::invalid_argument);
}

TEST(SafetyBand, StopCommandIsNeverBlocked)
{
  // 정지 명령은 아무 점도 가까워지지 않는다 - MPPI는 늘 막히지 않는 선택지(서기)를 갖는다
  const std::vector<sb::Point> points{{0.30, 0.0}, {0.0, 0.28}, {-0.29, 0.1}, {0.2, -0.27}};
  EXPECT_FALSE(sb::pathHazard(points, 0.0, 0.0, 0.565, 0.537, 0.08, 0.05, 0.5, 0.05, true).has_value());
}

TEST(SafetyBand, NonFiniteCommandIsNotHazard)
{
  const std::vector<sb::Point> points{{0.35, 0.0}};
  EXPECT_FALSE(sb::pathHazard(points, std::nan(""), 0.0, 0.565, 0.537, 0.1, 0.05, 0.5).has_value());
  EXPECT_FALSE(sb::pathHazard(points, 0.3, INFINITY, 0.565, 0.537, 0.1, 0.05, 0.5).has_value());
}

// 끊기(reachBound·정렬)가 답을 바꾸지 않는지: 무작위 점·명령·자세에서 전부 보는 pathHazard와 같아야 한다
TEST(SafetyBand, PathBlockedEqualsFullScanOnRandomScenes)
{
  std::mt19937 rng(20261203);
  std::uniform_real_distribution<double> coord(-1.6, 1.6);
  std::uniform_real_distribution<double> speed(-0.3, 0.8);
  std::uniform_real_distribution<double> turn(-1.5, 1.5);
  std::uniform_real_distribution<double> shift(-0.3, 0.3);
  const double hl = 0.2825;
  const double hw = 0.2685;
  int hazards = 0;
  for (int trial = 0; trial < 3000; ++trial) {
    std::vector<sb::Point> q;  // 판정 자세 몸 좌표
    const int n = 1 + trial % 40;
    for (int j = 0; j < n; ++j) {
      q.push_back({coord(rng), coord(rng)});
    }
    const double v = trial % 7 == 0 ? 0.0 : speed(rng);
    const double w = trial % 5 == 0 ? 0.0 : turn(rng);
    const double margin = sb::frontBand(v, 0.3, 1.0, 0.05, 0.05) + 0.03;
    const double horizon = sb::bandHorizon(v, 0.3, 1.0, 0.5);
    const auto full = sb::pathHazard(q, v, w, 2 * hl, 2 * hw, margin, 0.05, horizon, 0.05, true);
    hazards += full.has_value();
    const double dx = trial % 3 == 0 ? 0.0 : shift(rng);
    const double dy = trial % 3 == 0 ? 0.0 : shift(rng);
    const double dyaw = trial % 3 == 0 ? 0.0 : shift(rng);
    std::vector<sb::Point> ref;
    for (const auto & p : q) {
      ref.push_back(toReference(p, dx, dy, dyaw));
    }
    std::vector<sb::Point> pts;
    std::vector<double> now;
    sortByClearance(ref, hl, hw, pts, now);
    const sb::Motion motion(v, w, horizon, 0.05);
    const sb::HazardRule rule{hl, hw, margin, 0.05, true};
    ASSERT_EQ(sb::pathBlocked(pts, now, motion, rule, dx, dy, dyaw), full.has_value())
      << "trial " << trial << " v " << v << " w " << w;
  }
  // 위험·안전 경우가 둘 다 충분히 섞였는지
  EXPECT_GT(hazards, 300);
  EXPECT_LT(hazards, 2700);
}

// 계산량: critic 한 주기(batch 2000 × 앞 스텝 1·3·4개, 간격 3·3·2)를 식당 좁은 통로 장면에서 잰다. 결과는 출력만 한다 -
// 빌드 종류(최적화 여부)·기계에 따라 몇 배 달라 시간 기준으로 실패시키지 않는다.
// 장면: 폭 1.0 m 통로(aisle_5, 몸 옆 0.23 m 벽) + 앞 0.6 m 카운터, 1 cm 간격 점을 2 cm 칸으로 솎음
TEST(SafetyBand, CriticCycleCostInNarrowAisle)
{
  const double hl = 0.2825;
  const double hw = 0.2685;
  std::vector<sb::Point> raw;
  for (double x = -2.0; x <= 2.0; x += 0.01) {
    raw.push_back({x, 0.5});
    raw.push_back({x, -0.5});
  }
  for (double y = -0.5; y <= 0.5; y += 0.01) {
    raw.push_back({hl + 0.6, y});
  }
  std::vector<sb::Point> cloud;
  {
    std::vector<std::pair<long, long>> seen;
    for (const auto & p : raw) {
      const std::pair<long, long> key{std::lround(std::floor(p.x / 0.02)), std::lround(std::floor(p.y / 0.02))};
      if (std::find(seen.begin(), seen.end(), key) == seen.end()) {
        seen.push_back(key);
        cloud.push_back(p);
      }
    }
  }
  std::vector<sb::Point> pts;
  std::vector<double> now;
  sortByClearance(cloud, hl, hw, pts, now);

  std::mt19937 rng(7);
  std::normal_distribution<double> dv(0.5, 0.2);
  std::normal_distribution<double> dw(0.0, 0.4);
  const int batch = 2000;
  const double dt = 0.05;
  for (const auto & [steps, stride] : {std::pair{1, 3}, std::pair{3, 3}, std::pair{4, 2}}) {
    int blocked = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < batch; ++i) {
      double x = 0.0;
      double y = 0.0;
      double yaw = 0.0;
      for (int k = 0; k < 8; ++k) {
        const double v = std::clamp(dv(rng), 0.0, 0.8);
        const double w = std::clamp(dw(rng), -1.5, 1.5);
        if (k % stride == 0 && k / stride < steps) {
          sb::HazardRule rule{hl, hw, sb::frontBand(v, 0.3, 1.0, 0.05, 0.05) + 0.03, 0.05, true};
          const sb::Motion motion(v, w, sb::bandHorizon(v, 0.3, 1.0, 0.5), 0.05);
          blocked += sb::pathBlocked(pts, now, motion, rule, x, y, yaw);
        }
        x += v * std::cos(yaw) * dt;
        y += v * std::sin(yaw) * dt;
        yaw += w * dt;
      }
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "[critic 계산량] 점 " << pts.size() << "개, batch " << batch << " × 앞 스텝 " << steps
              << "(간격 " << stride << "): " << ms << " ms (막힘 " << blocked << ")" << std::endl;
    EXPECT_GT(blocked, 0);  // 장면이 실제로 판정을 돌렸는지 (카운터·벽 쪽 샘플은 막힌다)
  }
}
