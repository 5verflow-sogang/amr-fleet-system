// MPPI 제어 한 주기 계산 시간 벤치 (Gazebo 없이).
//
// controller_server가 주기마다 부르는 FollowPath.computeVelocityCommands()만 떼어, 식당 정답 지도(restaurant_gt)를
// 채운 costmap·고정 경로·명령을 그대로 적분한 가짜 odom·지도에서 쏜 가짜 scan으로 반복해 재고 JSON 한 줄을 낸다.
// 파라미터(FollowPath·local_costmap·goal checker)는 --ros-args --params-file로 받는다 - tools/dev/mppi_cycle_bench.py가
// amr_bringup nav2_profile.py(식당 프로필)에서 실제 값과 같은 yaml을 만들어 변형(footprint·batch·critic)별로 넘긴다.
//
// 잰 값:
//  - wall_ms: 한 번 부른 벽시계 시간 (다른 프로세스와 CPU를 나눠 쓰면 늘어난다)
//  - cpu_ms : 그 스레드가 실제로 쓴 CPU 시간 (CLOCK_THREAD_CPUTIME_ID) - 기계가 바빠도 덜 흔들린다
// 시간은 computeVelocityCommands 안(MPPI 최적화·critic·shim)만이다. scan 받기(SafetyBandCritic onScan)는
// 실제 controller_server에서도 제어 주기 밖 실행기 스레드에서 돌아 따로 잰다(scan_cb_ms).
//
// 장면 (지도 좌표, restaurant_gt 원점 -12.5, -8.5):
//  - open : 홀 북쪽 넓은 길 y 3.7, x -6 → 4 (벽·테이블까지 1.2 m, 몸 모양 검사가 거의 안 걸림)
//  - aisle: 테이블 열 사이 폭 1.0 m 통로 x 7.95, y 3.6 → -2.6 (모든 자세가 몸 모양 검사)
//  - crowd: 폭 1.5 m 통로 x 5.0, y 3.6 → -2.6 + 통로 가장자리에 손님 3명(반지름 0.2 m 원)
//  - goal : aisle 통로를 y 1.0에서 멈추고 목표 방향이 경로와 90° (shim 제자리 회전 + MPPI 목표 근처)
//  - route: 매장 앞 넓은 길 x 1.5 → -1.18 (y 3.7)에서 90° 꺾어 앉은 손님 열 사이 1.37 m 세로 통로로 y -2.6까지 (속도 측정)
//
// 속도(12/5): vx = 잰 주기마다 실제로 낸 선속도 분포. --accel a면 평활기처럼 실제 속도가 명령으로 가속 a [m/s²]까지만 따라가고,
// --vcap v면 실제 속도를 v에서 자른다 (평활기 max_velocity). 둘 다 없으면(0) 명령을 그대로 적분한다(이전과 같음)

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace
{

struct Grid
{
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<unsigned char> occupied;  // 1 = 점유 (행 0 = 아래쪽, costmap과 같은 방향)

  bool inside(int mx, int my) const {return mx >= 0 && my >= 0 && mx < width && my < height;}
  bool occ(int mx, int my) const {return !inside(mx, my) || occupied[my * width + mx];}
  bool occWorld(double x, double y) const
  {
    return occ(
      static_cast<int>(std::floor((x - origin_x) / resolution)),
      static_cast<int>(std::floor((y - origin_y) / resolution)));
  }
};

// map_server trinary pgm (P5): 128 미만 = 점유. 이미지 맨 윗줄이 지도 위쪽이라 뒤집는다
Grid loadPgm(const std::string & path, double resolution, double ox, double oy)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("지도 pgm을 못 엶: " + path);
  }
  std::string magic;
  in >> magic;
  if (magic != "P5") {
    throw std::runtime_error("P5 pgm만 읽는다: " + path);
  }
  auto next = [&in]() {
      std::string tok;
      while (in >> tok) {
        if (tok[0] == '#') {
          std::string rest;
          std::getline(in, rest);
          continue;
        }
        return std::stoi(tok);
      }
      throw std::runtime_error("pgm 머리말이 짧다");
    };
  Grid g;
  g.width = next();
  g.height = next();
  next();  // maxval
  in.get();
  std::vector<unsigned char> raw(static_cast<std::size_t>(g.width) * g.height);
  in.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
  g.resolution = resolution;
  g.origin_x = ox;
  g.origin_y = oy;
  g.occupied.assign(raw.size(), 0);
  for (int r = 0; r < g.height; ++r) {
    for (int c = 0; c < g.width; ++c) {
      g.occupied[(g.height - 1 - r) * g.width + c] = raw[r * g.width + c] < 128 ? 1 : 0;
    }
  }
  return g;
}

struct Scene
{
  std::vector<std::array<double, 2>> waypoints;
  double goal_yaw_offset{0.0};
  std::vector<std::array<double, 3>> people;  // x, y, 반지름
};

Scene makeScene(const std::string & name)
{
  Scene s;
  if (name == "open") {
    s.waypoints = {{-6.0, 3.7}, {4.0, 3.7}};
  } else if (name == "aisle") {
    s.waypoints = {{7.95, 3.6}, {7.95, -2.6}};
  } else if (name == "crowd") {
    s.waypoints = {{5.0, 3.6}, {5.0, -2.6}};
    s.people = {{5.55, 1.8, 0.2}, {4.45, 0.2, 0.2}, {5.55, -1.4, 0.2}};
  } else if (name == "route") {
    s.waypoints = {{1.5, 3.7}, {-1.18, 3.7}, {-1.18, -2.6}};
  } else if (name == "goal") {
    s.waypoints = {{7.95, 3.6}, {7.95, 1.0}};
    s.goal_yaw_offset = M_PI / 2;
  } else {
    throw std::runtime_error("장면 이름: open|aisle|crowd|goal|route - " + name);
  }
  return s;
}

void stampPeople(Grid & g, const Scene & s)
{
  for (const auto & p : s.people) {
    const int r = static_cast<int>(std::ceil(p[2] / g.resolution));
    const int cx = static_cast<int>(std::floor((p[0] - g.origin_x) / g.resolution));
    const int cy = static_cast<int>(std::floor((p[1] - g.origin_y) / g.resolution));
    for (int dy = -r; dy <= r; ++dy) {
      for (int dx = -r; dx <= r; ++dx) {
        if (std::hypot(dx, dy) * g.resolution <= p[2] && g.inside(cx + dx, cy + dy)) {
          g.occupied[(cy + dy) * g.width + cx + dx] = 1;
        }
      }
    }
  }
}

// costmap을 지도 점유 + 팽창(InflationLayer::computeCost 그대로)으로 채운다. 실제 로컬 창(6x6 m)보다 크지만
// critic 계산량은 칸 조회 수로 정해져 지도 크기와 무관하다
void fillCostmap(
  nav2_costmap_2d::Costmap2DROS & costmap_ros, const Grid & g)
{
  std::shared_ptr<nav2_costmap_2d::InflationLayer> inflation;
  for (auto & layer : *costmap_ros.getLayeredCostmap()->getPlugins()) {
    if (auto il = std::dynamic_pointer_cast<nav2_costmap_2d::InflationLayer>(layer)) {
      inflation = il;
    }
  }
  if (!inflation) {
    throw std::runtime_error("local_costmap plugins에 inflation_layer가 있어야 한다");
  }
  auto * cm = costmap_ros.getCostmap();
  if (static_cast<int>(cm->getSizeInCellsX()) != g.width ||
    static_cast<int>(cm->getSizeInCellsY()) != g.height)
  {
    throw std::runtime_error("costmap 크기가 지도와 다르다 (width·height·origin 파라미터)");
  }
  // Humble InflationLayer에는 반경 getter가 없다 - 레이어가 선언한 파라미터를 읽는다
  const double radius = costmap_ros.get_parameter("inflation_layer.inflation_radius").as_double();
  const int cells = static_cast<int>(std::ceil(radius / g.resolution));
  std::vector<unsigned char> cost(g.occupied.size(), nav2_costmap_2d::FREE_SPACE);
  for (int y = 0; y < g.height; ++y) {
    for (int x = 0; x < g.width; ++x) {
      if (!g.occupied[y * g.width + x]) {
        continue;
      }
      cost[y * g.width + x] = nav2_costmap_2d::LETHAL_OBSTACLE;
      // 빈 칸과 닿은 점유 칸에서만 퍼뜨린다 (속 칸은 어차피 LETHAL)
      bool edge = false;
      for (int k = 0; k < 4 && !edge; ++k) {
        const int nx = x + (k == 0) - (k == 1);
        const int ny = y + (k == 2) - (k == 3);
        edge = g.inside(nx, ny) && !g.occupied[ny * g.width + nx];
      }
      if (!edge) {
        continue;
      }
      for (int dy = -cells; dy <= cells; ++dy) {
        for (int dx = -cells; dx <= cells; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (!g.inside(nx, ny)) {
            continue;
          }
          const double d = std::hypot(dx, dy);
          if (d * g.resolution > radius + 1e-9) {
            continue;
          }
          const unsigned char c = inflation->computeCost(d);
          auto & cur = cost[ny * g.width + nx];
          cur = std::max(cur, c);
        }
      }
    }
  }
  for (int y = 0; y < g.height; ++y) {
    for (int x = 0; x < g.width; ++x) {
      cm->setCost(x, y, cost[y * g.width + x]);
    }
  }
}

nav_msgs::msg::Path makePath(const Scene & s, const std::string & frame)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = frame;
  for (std::size_t i = 0; i + 1 < s.waypoints.size(); ++i) {
    const auto & a = s.waypoints[i];
    const auto & b = s.waypoints[i + 1];
    const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
    const double yaw = std::atan2(b[1] - a[1], b[0] - a[0]);
    const int n = std::max(1, static_cast<int>(std::ceil(len / 0.05)));
    for (int k = 0; k <= n; ++k) {
      if (k == 0 && i > 0) {
        continue;
      }
      geometry_msgs::msg::PoseStamped p;
      p.header.frame_id = frame;
      p.pose.position.x = a[0] + (b[0] - a[0]) * k / n;
      p.pose.position.y = a[1] + (b[1] - a[1]) * k / n;
      tf2::Quaternion q;
      q.setRPY(0, 0, yaw);
      p.pose.orientation.x = q.x();
      p.pose.orientation.y = q.y();
      p.pose.orientation.z = q.z();
      p.pose.orientation.w = q.w();
      path.poses.push_back(p);
    }
  }
  auto & last = path.poses.back();
  const double yaw = 2.0 * std::atan2(last.pose.orientation.z, last.pose.orientation.w) + s.goal_yaw_offset;
  tf2::Quaternion q;
  q.setRPY(0, 0, yaw);
  last.pose.orientation.z = q.z();
  last.pose.orientation.w = q.w();
  return path;
}

// 몸 사각형(여유 없이)에서 가장 가까운 점유 칸 중심까지 거리 [m] (겹치면 0). 1 m 밖은 보지 않는다 (1.0을 돌려줌)
double bodyClearance(const Grid & g, double x, double y, double yaw, double hl, double hw)
{
  const int r = static_cast<int>(std::ceil(1.0 / g.resolution));
  const int cx = static_cast<int>(std::floor((x - g.origin_x) / g.resolution));
  const int cy = static_cast<int>(std::floor((y - g.origin_y) / g.resolution));
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  double best = 1.0;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if (!g.occ(cx + dx, cy + dy)) {
        continue;
      }
      const double wx = g.origin_x + (cx + dx + 0.5) * g.resolution - x;
      const double wy = g.origin_y + (cy + dy + 0.5) * g.resolution - y;
      const double bx = std::abs(c * wx + s * wy) - hl;
      const double by = std::abs(-s * wx + c * wy) - hw;
      const double d = std::hypot(std::max(bx, 0.0), std::max(by, 0.0));
      best = std::min(best, d);
    }
  }
  return best;
}

// 경로 점까지 가장 가까운 거리 [m] (경로 0.05 m 간격이라 옆 오차와 같다)
double pathError(const nav_msgs::msg::Path & path, double x, double y)
{
  double best = 1e9;
  for (const auto & p : path.poses) {
    best = std::min(best, std::hypot(p.pose.position.x - x, p.pose.position.y - y));
  }
  return best;
}

double threadCpuMs()
{
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
}

struct Stats
{
  double mean{0}, p50{0}, p95{0}, p99{0}, max{0};
};

Stats stats(std::vector<double> v)
{
  Stats s;
  if (v.empty()) {
    return s;
  }
  std::sort(v.begin(), v.end());
  auto q = [&v](double p) {return v[static_cast<std::size_t>(p * (v.size() - 1))];};
  s.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
  s.p50 = q(0.5);
  s.p95 = q(0.95);
  s.p99 = q(0.99);
  s.max = v.back();
  return s;
}

std::string statsJson(const Stats & s)
{
  char buf[200];
  std::snprintf(
    buf, sizeof(buf), "{\"mean\": %.3f, \"p50\": %.3f, \"p95\": %.3f, \"p99\": %.3f, \"max\": %.3f}",
    s.mean, s.p50, s.p95, s.p99, s.max);
  return buf;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  std::string scene_name = "aisle";
  std::string map_pgm;
  double resolution = 0.05;
  double ox = -12.5;
  double oy = -8.5;
  int cycles = 300;
  int warmup = 30;
  bool scan_on = true;
  // 한 주기 시간 = 명령을 적분하는 간격 (controller_frequency의 역수, 드라이버가 넘긴다)
  double dt = 0.05;
  double accel = 0.0;
  double vcap = 0.0;
  for (std::size_t i = 1; i + 1 < args.size(); i += 2) {
    const std::string & k = args[i];
    const std::string & v = args[i + 1];
    if (k == "--scene") {scene_name = v;} else if (k == "--map") {map_pgm = v;} else if (k == "--resolution") {
      resolution = std::stod(v);
    } else if (k == "--origin-x") {ox = std::stod(v);} else if (k == "--origin-y") {oy = std::stod(v);} else if (
      k == "--cycles")
    {
      cycles = std::stoi(v);
    } else if (k == "--warmup") {warmup = std::stoi(v);} else if (k == "--scan") {scan_on = v != "0";} else if (
      k == "--dt")
    {
      dt = std::stod(v);
    } else if (k == "--accel") {accel = std::stod(v);} else if (k == "--vcap") {vcap = std::stod(v);} else {
      std::cerr << "모르는 인자: " << k << "\n";
      return 2;
    }
  }
  if (map_pgm.empty()) {
    std::cerr << "--map <restaurant_gt.pgm> 필요\n";
    return 2;
  }

  const Scene scene = makeScene(scene_name);
  Grid grid = loadPgm(map_pgm, resolution, ox, oy);
  stampPeople(grid, scene);

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
  // shim·MPPI가 부모 노드에서 읽는다 (controller_server가 선언하는 값)
  if (!node->has_parameter("controller_frequency")) {
    node->declare_parameter("controller_frequency", 20.0);
  }
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap", "/", "local_costmap");
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  fillCostmap(*costmap_ros, grid);
  const std::string global_frame = costmap_ros->getGlobalFrameID();
  const std::string base_frame = costmap_ros->getBaseFrameID();
  auto tf = costmap_ros->getTfBuffer();

  pluginlib::ClassLoader<nav2_core::Controller> controller_loader("nav2_core", "nav2_core::Controller");
  pluginlib::ClassLoader<nav2_core::GoalChecker> goal_loader("nav2_core", "nav2_core::GoalChecker");
  const std::string controller_type = node->declare_parameter("FollowPath.plugin", std::string());
  const std::string goal_type = node->declare_parameter("general_goal_checker.plugin", std::string());
  auto goal_checker = goal_loader.createSharedInstance(goal_type);
  goal_checker->initialize(node, "general_goal_checker", costmap_ros);
  auto controller = controller_loader.createSharedInstance(controller_type);

  // map → 로봇 TF (shim·path handler·SafetyBandCritic scan이 쓴다)
  auto setPose = [&](double x, double y, double yaw, const rclcpp::Time & stamp) {
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = global_frame;
      t.header.stamp = stamp;
      t.child_frame_id = base_frame;
      t.transform.translation.x = x;
      t.transform.translation.y = y;
      tf2::Quaternion q;
      q.setRPY(0, 0, yaw);
      t.transform.rotation.x = q.x();
      t.transform.rotation.y = q.y();
      t.transform.rotation.z = q.z();
      t.transform.rotation.w = q.w();
      tf->setTransform(t, "bench", false);
    };

  const auto path = makePath(scene, global_frame);
  const auto & start = path.poses.front().pose;
  const double start_yaw = 2.0 * std::atan2(start.orientation.z, start.orientation.w);
  setPose(start.position.x, start.position.y, start_yaw, node->now());

  controller->configure(node, "FollowPath", tf, costmap_ros);
  controller->activate();
  controller->setPlan(path);

  auto helper = std::make_shared<rclcpp::Node>("bench_scan_pub");
  auto scan_pub = helper->create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  exec.add_node(helper);

  double x = start.position.x;
  double y = start.position.y;
  double yaw = start_yaw;
  geometry_msgs::msg::Twist speed;
  std::vector<double> wall;
  std::vector<double> cpu;
  std::vector<double> scan_cb;
  int fails = 0;
  int goals = 0;
  int restarts = 0;
  int since_start = 0;
  double travelled = 0.0;
  // 주행 품질: 몸(여유 없이)–장애물 거리, 경로에서 벗어난 거리 (잰 주기만)
  const double half_length = 0.2825;
  const double half_width = 0.2685;
  std::vector<double> clearance;
  std::vector<double> path_error;
  std::vector<double> vx;
  // 명령 떨림: 주기 사이 명령 변화 |Δv|·|Δw| (평활기 앞, MPPI가 낸 그대로), wz 부호 바뀜 (|wz| 0.05 넘는 것끼리)
  std::vector<double> dv;
  std::vector<double> dw;
  int wz_flips = 0;
  double last_cmd_v = 0.0;
  double last_cmd_w = 0.0;
  int last_w_sign = 0;
  double measured_travel = 0.0;

  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = base_frame;
  scan.angle_min = -M_PI;
  scan.angle_increment = 2 * M_PI / 720;
  scan.angle_max = scan.angle_min + scan.angle_increment * 719;
  scan.range_min = 0.1;
  scan.range_max = 10.0;
  scan.ranges.resize(720);

  auto restart = [&]() {
      x = start.position.x;
      y = start.position.y;
      yaw = start_yaw;
      speed = geometry_msgs::msg::Twist();
      since_start = 0;
      // Humble nav2_core::Controller에는 reset()이 없다 - MPPI는 reset_period(1 s)가 지나야 스스로 지운다.
      // 새 경로를 주는 것이 controller_server가 새 목표를 받을 때와 같다
      goal_checker->reset();
      controller->setPlan(path);
    };

  for (int i = 0; i < warmup + cycles; ++i) {
    const rclcpp::Time now = node->now();
    setPose(x, y, yaw, now);
    if (scan_on) {
      scan.header.stamp = now;
      for (std::size_t b = 0; b < scan.ranges.size(); ++b) {
        const double a = yaw + scan.angle_min + b * scan.angle_increment;
        const double ca = std::cos(a);
        const double sa = std::sin(a);
        float r = std::numeric_limits<float>::infinity();
        for (double d = scan.range_min; d <= scan.range_max; d += 0.02) {
          if (grid.occWorld(x + d * ca, y + d * sa)) {
            r = static_cast<float>(d);
            break;
          }
        }
        scan.ranges[b] = r;
      }
      scan_pub->publish(scan);
      const double c0 = threadCpuMs();
      exec.spin_some(std::chrono::milliseconds(5));
      if (i >= warmup) {
        scan_cb.push_back(threadCpuMs() - c0);
      }
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = global_frame;
    pose.header.stamp = now;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();

    geometry_msgs::msg::TwistStamped cmd;
    const auto w0 = std::chrono::steady_clock::now();
    const double c0 = threadCpuMs();
    bool ok = true;
    try {
      cmd = controller->computeVelocityCommands(pose, speed, goal_checker.get());
    } catch (const std::exception & e) {
      ok = false;
    }
    const double c1 = threadCpuMs();
    const auto w1 = std::chrono::steady_clock::now();
    if (i >= warmup) {
      wall.push_back(std::chrono::duration<double, std::milli>(w1 - w0).count());
      cpu.push_back(c1 - c0);
    }
    if (!ok) {
      ++fails;
      ++restarts;
      restart();
      continue;
    }
    // 명령을 그대로 적분한 가짜 odom (평활기·지연 없음)
    const double v_prev = speed.linear.x;
    if (i >= warmup && since_start > 0) {
      dv.push_back(std::abs(cmd.twist.linear.x - last_cmd_v));
      dw.push_back(std::abs(cmd.twist.angular.z - last_cmd_w));
      const int sign = cmd.twist.angular.z > 0.05 ? 1 : (cmd.twist.angular.z < -0.05 ? -1 : 0);
      if (sign != 0 && last_w_sign != 0 && sign != last_w_sign) {
        ++wz_flips;
      }
      if (sign != 0) {
        last_w_sign = sign;
      }
    }
    last_cmd_v = cmd.twist.linear.x;
    last_cmd_w = cmd.twist.angular.z;
    speed = cmd.twist;
    if (accel > 0.0) {
      speed.linear.x = std::clamp(speed.linear.x, v_prev - accel * dt, v_prev + accel * dt);
    }
    if (vcap > 0.0) {
      speed.linear.x = std::min(speed.linear.x, vcap);
    }
    yaw += speed.angular.z * dt;
    x += speed.linear.x * std::cos(yaw) * dt;
    y += speed.linear.x * std::sin(yaw) * dt;
    travelled += std::abs(speed.linear.x) * dt;
    if (i >= warmup) {
      measured_travel += std::abs(speed.linear.x) * dt;
      vx.push_back(speed.linear.x);
      clearance.push_back(bodyClearance(grid, x, y, yaw, half_length, half_width));
      path_error.push_back(pathError(path, x, y));
    }
    ++since_start;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    q.setRPY(0, 0, yaw);
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    if (goal_checker->isGoalReached(pose.pose, path.poses.back().pose, speed)) {
      ++goals;
      restart();
    } else if (since_start > 600) {
      ++restarts;
      restart();
    }
  }

  std::sort(clearance.begin(), clearance.end());
  const double clear_min = clearance.empty() ? 0.0 : clearance.front();
  const double clear_p5 = clearance.empty() ? 0.0 : clearance[clearance.size() / 20];
  const double below_margin = clearance.empty() ? 0.0 :
    static_cast<double>(std::count_if(clearance.begin(), clearance.end(), [](double d) {return d < 0.10;})) /
    clearance.size();
  std::printf(
    "{\"scene\": \"%s\", \"controller\": \"%s\", \"cycles\": %d, \"dt\": %.4f, \"wall_ms\": %s, "
    "\"cpu_ms\": %s, \"scan_cb_ms\": %s, \"fails\": %d, \"goals\": %d, \"restarts\": %d, \"travelled_m\": %.2f, "
    "\"mean_speed\": %.3f, \"clearance_min\": %.3f, \"clearance_p5\": %.3f, \"below_margin_frac\": %.4f, "
    "\"path_error\": %s, \"vx\": %s, \"dv\": %s, \"dw\": %s, \"wz_flips_per_min\": %.1f}\n",
    scene_name.c_str(), controller_type.c_str(), cycles, dt, statsJson(stats(wall)).c_str(),
    statsJson(stats(cpu)).c_str(), statsJson(stats(scan_cb)).c_str(), fails, goals, restarts, travelled,
    measured_travel / (cycles * dt), clear_min, clear_p5, below_margin, statsJson(stats(path_error)).c_str(),
    statsJson(stats(vx)).c_str(), statsJson(stats(dv)).c_str(), statsJson(stats(dw)).c_str(),
    wz_flips / (cycles * dt / 60.0));
  std::fflush(stdout);

  controller->deactivate();
  controller->cleanup();
  controller.reset();
  goal_checker.reset();
  costmap_ros->on_cleanup(rclcpp_lifecycle::State());
  costmap_ros.reset();
  rclcpp::shutdown();
  return 0;
}
