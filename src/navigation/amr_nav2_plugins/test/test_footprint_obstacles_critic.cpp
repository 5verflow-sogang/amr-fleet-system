// FootprintObstaclesCritic이 Nav2 Humble ObstaclesCritic과 같은 비용을 내는지, 그리고 얼마나 빠른지.
//
// 1) 몸 둘레 칸 비용: amr footprint_cost::footprintCostAtPose vs nav2_costmap_2d::FootprintCollisionChecker를
//    식당 정답 지도(restaurant_gt) + 팽창 costmap에서 무작위 자세 20만 개 × footprint 3종(12각형·8각형·사각형)으로 비교
// 2) critic 전체: 두 critic을 같은 Costmap2DROS(팽창 레이어 0.55·3.0, 식당 로컬 footprint 12각형)·같은 파라미터로 만들고
//    폭 1.0 m 통로(x 7.95)에서 굴린 샘플 궤적 2000 × 56으로 score() → costs·fail_flag가 비트 단위로 같아야 한다.
//    시간은 출력만 한다 (빌드 종류·기계에 따라 몇 배 달라 시간으로 실패시키지 않는다)

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "amr_nav2_plugins/footprint_cost.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "nav2_mppi_controller/critic_data.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/tools/parameters_handler.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace fc = amr_nav2_plugins::footprint_cost;

namespace
{

constexpr double kRes = 0.05;
constexpr double kOx = -12.5;
constexpr double kOy = -8.5;

// 식당 로컬 footprint (amr_bringup nav2_profile.py grown_footprint: 몸 0.565 x 0.537 ⊕ 0.10, 12각형)
const std::vector<std::array<double, 2>> kDodecagon = {
  {0.2825, 0.3685}, {0.3532, 0.3392}, {0.3825, 0.2685}, {0.3825, -0.2685}, {0.3532, -0.3392},
  {0.2825, -0.3685}, {-0.2825, -0.3685}, {-0.3532, -0.3392}, {-0.3825, -0.2685}, {-0.3825, 0.2685},
  {-0.3532, 0.3392}, {-0.2825, 0.3685}};
const std::vector<std::array<double, 2>> kOctagon = {
  {0.3825, 0.3099}, {0.3825, -0.3099}, {0.3239, -0.3685}, {-0.3239, -0.3685}, {-0.3825, -0.3099},
  {-0.3825, 0.3099}, {-0.3239, 0.3685}, {0.3239, 0.3685}};
const std::vector<std::array<double, 2>> kRect = {
  {0.3825, 0.3685}, {0.3825, -0.3685}, {-0.3825, -0.3685}, {-0.3825, 0.3685}};

std::string footprintString(const std::vector<std::array<double, 2>> & fp)
{
  std::string s = "[";
  for (std::size_t i = 0; i < fp.size(); ++i) {
    s += (i ? ", [" : "[") + std::to_string(fp[i][0]) + ", " + std::to_string(fp[i][1]) + "]";
  }
  return s + "]";
}

// restaurant_gt.pgm (P5, 128 미만 = 점유) → 행 0이 아래쪽인 점유 배열
std::vector<unsigned char> loadMap(int & w, int & h)
{
  std::ifstream in(RESTAURANT_MAP_PGM, std::ios::binary);
  EXPECT_TRUE(in.good()) << RESTAURANT_MAP_PGM;
  std::string magic;
  int maxval;
  in >> magic >> w >> h >> maxval;
  in.get();
  std::vector<unsigned char> raw(static_cast<std::size_t>(w) * h);
  in.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
  std::vector<unsigned char> occ(raw.size());
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      occ[(h - 1 - r) * w + c] = raw[r * w + c] < 128;
    }
  }
  return occ;
}

// 점유 칸 둘레에서 cost(거리 칸 수)로 퍼뜨린다 (InflationLayer와 같은 거리 → 비용, 반경 밖 0)
template<typename CostFn>
void fill(nav2_costmap_2d::Costmap2D & cm, const std::vector<unsigned char> & occ, int w, int h,
  double radius, CostFn cost)
{
  const int cells = static_cast<int>(std::ceil(radius / kRes));
  std::vector<unsigned char> out(occ.size(), 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (!occ[y * w + x]) {
        continue;
      }
      out[y * w + x] = nav2_costmap_2d::LETHAL_OBSTACLE;
      for (int dy = -cells; dy <= cells; ++dy) {
        for (int dx = -cells; dx <= cells; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          const double d = std::hypot(dx, dy);
          if (nx < 0 || ny < 0 || nx >= w || ny >= h || d * kRes > radius + 1e-9) {
            continue;
          }
          out[ny * w + nx] = std::max(out[ny * w + nx], cost(d));
        }
      }
    }
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      cm.setCost(x, y, out[y * w + x]);
    }
  }
}

}  // namespace

TEST(FootprintCost, SameAsNav2FootprintCollisionChecker)
{
  int w = 0;
  int h = 0;
  const auto occ = loadMap(w, h);
  nav2_costmap_2d::Costmap2D cm(w, h, kRes, kOx, kOy);
  // 팽창 모양 (식당 로컬: 내접 0.3685, 배율 3.0, 반경 0.55)
  fill(cm, occ, w, h, 0.55, [](double d) -> unsigned char {
      if (d == 0) {return nav2_costmap_2d::LETHAL_OBSTACLE;}
      if (d * kRes <= 0.3685) {return nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;}
      return static_cast<unsigned char>(252 * std::exp(-3.0 * (d * kRes - 0.3685)));
    });
  // NO_INFORMATION도 섞는다 (최대값 비교 순서까지 같아야 한다)
  std::mt19937 rng(11);
  std::uniform_int_distribution<int> cx(0, w - 1);
  std::uniform_int_distribution<int> cy(0, h - 1);
  for (int k = 0; k < 300; ++k) {
    cm.setCost(cx(rng), cy(rng), nav2_costmap_2d::NO_INFORMATION);
  }

  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> nav2(&cm);
  fc::GridView g{cm.getCharMap(), cm.getSizeInCellsX(), cm.getSizeInCellsY(), cm.getOriginX(), cm.getOriginY(),
    cm.getResolution()};
  // 지도 밖으로 반쯤 나가는 자세도 (꼭짓점이 지도 밖 → LETHAL)
  std::uniform_real_distribution<float> ux(kOx - 0.5, kOx + w * kRes + 0.5);
  std::uniform_real_distribution<float> uy(kOy - 0.5, kOy + h * kRes + 0.5);
  std::uniform_real_distribution<float> ut(-4.0f, 4.0f);
  int lethal = 0;
  int partial = 0;
  for (const auto * fp : {&kDodecagon, &kOctagon, &kRect}) {
    nav2_costmap_2d::Footprint footprint;
    std::vector<double> fx;
    std::vector<double> fy;
    for (const auto & p : *fp) {
      geometry_msgs::msg::Point pt;
      pt.x = p[0];
      pt.y = p[1];
      footprint.push_back(pt);
      fx.push_back(p[0]);
      fy.push_back(p[1]);
    }
    for (int k = 0; k < 200000; ++k) {
      // MPPI는 float 자세를 double로 넘긴다 - 같게
      const float x = ux(rng);
      const float y = uy(rng);
      const float t = ut(rng);
      const double a = nav2.footprintCostAtPose(x, y, t, footprint);
      const double b = fc::footprintCostAtPose(g, fx.data(), fy.data(), fx.size(), x, y, t);
      ASSERT_EQ(a, b) << "x " << x << " y " << y << " t " << t << " n " << fx.size();
      lethal += a == nav2_costmap_2d::LETHAL_OBSTACLE;
      partial += a > 0 && a < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    }
  }
  // 충돌·팽창 사이·빈 곳이 다 충분히 섞였는지
  EXPECT_GT(lethal, 10000);
  EXPECT_GT(partial, 10000);
}

class CriticEquivalence : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // 모든 노드에 같은 값 (costmap 노드·critic 부모 노드). critic 두 개는 같은 값을 각자 이름 아래에서 읽는다
    // 따옴표가 없으면 yaml 목록으로 읽혀 문자열 파라미터 footprint와 타입이 안 맞는다
    const std::string fp = "footprint:=\"" + footprintString(kDodecagon) + "\"";
    std::vector<std::string> args = {
      "test", "--ros-args", "--log-level", "error",
      "-p", "plugins:=[inflation_layer]",
      "-p", "inflation_layer.plugin:=nav2_costmap_2d::InflationLayer",
      "-p", "inflation_layer.inflation_radius:=0.55",
      "-p", "inflation_layer.cost_scaling_factor:=3.0",
      "-p", fp,
      "-p", "footprint_padding:=0.0",
      "-p", "global_frame:=map",
      "-p", "rolling_window:=false",
      "-p", "width:=25", "-p", "height:=17",
      "-p", "origin_x:=-12.5", "-p", "origin_y:=-8.5", "-p", "resolution:=0.05",
    };
    for (const std::string critic : {"Nav2", "Amr"}) {
      for (const std::string kv : {
          "consider_footprint:=true", "collision_margin_distance:=0.1", "inflation_radius:=0.55",
          "cost_scaling_factor:=3.0", "repulsion_weight:=1.5", "critical_weight:=20.0",
          "collision_cost:=10000.0", "near_goal_distance:=0.5", "cost_power:=1"})
      {
        args.push_back("-p");
        args.push_back("FollowPath." + critic + "." + kv);
      }
    }
    std::vector<const char *> argv;
    for (const auto & a : args) {
      argv.push_back(a.c_str());
    }
    rclcpp::init(static_cast<int>(argv.size()), argv.data());
  }

  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(CriticEquivalence, SameCostsAsNav2ObstaclesCritic)
{
  int w = 0;
  int h = 0;
  const auto occ = loadMap(w, h);
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap", "/", "local_costmap");
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  std::shared_ptr<nav2_costmap_2d::InflationLayer> inflation;
  for (auto & layer : *costmap_ros->getLayeredCostmap()->getPlugins()) {
    if (auto il = std::dynamic_pointer_cast<nav2_costmap_2d::InflationLayer>(layer)) {
      inflation = il;
    }
  }
  ASSERT_TRUE(inflation);
  ASSERT_EQ(static_cast<int>(costmap_ros->getCostmap()->getSizeInCellsX()), w);
  fill(*costmap_ros->getCostmap(), occ, w, h, 0.55, [&](double d) {return inflation->computeCost(d);});

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
  mppi::ParametersHandler handler(node);
  pluginlib::ClassLoader<mppi::critics::CriticFunction> loader(
    "nav2_mppi_controller", "mppi::critics::CriticFunction");
  std::unique_ptr<mppi::critics::CriticFunction> nav2(
    loader.createUnmanagedInstance("mppi::critics::ObstaclesCritic"));
  std::unique_ptr<mppi::critics::CriticFunction> amr(
    loader.createUnmanagedInstance("mppi::critics::FootprintObstaclesCritic"));
  nav2->on_configure(node, "FollowPath", "FollowPath.Nav2", costmap_ros, &handler);
  amr->on_configure(node, "FollowPath", "FollowPath.Amr", costmap_ros, &handler);
  handler.start();

  // 폭 1.0 m 통로(x 7.45~8.45) 가운데에서 남쪽으로: 무작위 속도 열로 굴린 궤적 (벽에 닿는 것·안 닿는 것 섞임)
  const std::size_t batch = 2000;
  const std::size_t steps = 56;
  const float dt = 0.05f;
  mppi::models::State state;
  state.reset(batch, steps);
  state.pose.pose.position.x = 7.95;
  state.pose.pose.position.y = 1.0;
  mppi::models::Trajectories traj;
  traj.reset(batch, steps);
  std::mt19937 rng(5);
  std::normal_distribution<float> dv(0.0f, 0.2f);
  std::normal_distribution<float> dw(0.0f, 0.6f);
  for (std::size_t i = 0; i < batch; ++i) {
    float x = 7.95f + dv(rng) * 0.3f;
    float y = 1.0f;
    float yaw = static_cast<float>(-M_PI / 2) + dw(rng) * 0.2f;
    float v = std::max(0.0f, 0.5f + dv(rng));
    float wz = dw(rng);
    for (std::size_t j = 0; j < steps; ++j) {
      v = std::clamp(v + dv(rng) * 0.2f, 0.0f, 0.8f);
      wz = std::clamp(wz + dw(rng) * 0.2f, -1.5f, 1.5f);
      yaw += wz * dt;
      x += v * std::cos(yaw) * dt;
      y += v * std::sin(yaw) * dt;
      traj.x(i, j) = x;
      traj.y(i, j) = y;
      traj.yaws(i, j) = yaw;
    }
  }
  // 경로: 통로 가운데 남쪽 (near_goal 판정용 끝점이 멀다 → repulsion도 더해진다)
  mppi::models::Path path;
  path.reset(60);
  for (std::size_t k = 0; k < 60; ++k) {
    path.x(k) = 7.95f;
    path.y(k) = 1.0f - 0.05f * k;
    path.yaws(k) = static_cast<float>(-M_PI / 2);
  }

  auto run = [&](mppi::critics::CriticFunction & critic, xt::xtensor<float, 1> & costs, bool & fail,
      double & ms) {
      costs = xt::zeros<float>({batch});
      float model_dt = dt;
      mppi::CriticData data{state, traj, path, costs, model_dt, false, nullptr, nullptr, std::nullopt,
        std::nullopt};
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_ros->getCostmap()->getMutex());
      const auto t0 = std::chrono::steady_clock::now();
      critic.score(data);
      ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      fail = data.fail_flag;
    };

  xt::xtensor<float, 1> a;
  xt::xtensor<float, 1> b;
  bool fail_a = false;
  bool fail_b = false;
  double best_a = 1e9;
  double best_b = 1e9;
  for (int rep = 0; rep < 5; ++rep) {
    double ms_a = 0;
    double ms_b = 0;
    run(*nav2, a, fail_a, ms_a);
    run(*amr, b, fail_b, ms_b);
    best_a = std::min(best_a, ms_a);
    best_b = std::min(best_b, ms_b);
  }
  ASSERT_EQ(a.size(), b.size());
  std::size_t collide = 0;
  std::size_t touched = 0;
  for (std::size_t i = 0; i < batch; ++i) {
    ASSERT_EQ(a(i), b(i)) << "궤적 " << i;
    collide += a(i) >= 10000.0f;
    touched += a(i) > 0.0f && a(i) < 10000.0f;
  }
  EXPECT_EQ(fail_a, fail_b);
  // 충돌 궤적과 벽에 가까운(비용만 붙은) 궤적이 둘 다 있어야 비교가 의미 있다
  EXPECT_GT(collide, 50u);
  EXPECT_GT(touched, 50u);
  std::printf(
    "[ critic 시간 ] 통로 batch %zu x %zu: Nav2 ObstaclesCritic %.2f ms, FootprintObstaclesCritic %.2f ms "
    "(5번 중 최소). 충돌 %zu, 비용만 %zu\n", batch, steps, best_a, best_b, collide, touched);

  nav2.reset();
  amr.reset();
  costmap_ros->on_cleanup(rclcpp_lifecycle::State());
}
