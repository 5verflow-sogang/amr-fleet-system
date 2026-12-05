// 로봇 위 상태 표시 (robot_status:=true): 실제 서빙 로봇처럼 지금 하는 일을 로봇 위 화면·몸 LED·쟁반 불로 보인다.
//
// 시스템 하나가 모든 로봇을 맡는다 (로봇별 프로세스·노드 없음, DDS 참가자 +1). 빈 모델 하나에 붙여 스폰한다
// (system.launch.py robot_status:=true → ros_gz_sim create -string):
//   <plugin filename="amr_robot_status" name="amr_gazebo::RobotStatusDisplay">
//     <config>.../robot_status_display.yaml</config> <textures>.../materials/textures</textures>
//   </plugin>
//
// 하는 일
//   - 이름이 amr_NN인 모델을 찾으면 그 몸 링크(canonical) 아래에 시각 요소를 붙인다 (충돌체·질량 없음):
//     머리 위 화면(번호 칸·상태 글 칸·목적지/배터리 칸 + LED 테두리), 몸 아래 LED 띠 4개, 바닥 번짐 1개, 쟁반 둘레 불 9개.
//     URDF 번호판(number_*)은 화면 번호 칸과 겹치므로 바닥 아래로 내린다.
//   - 글자판은 미리 그린 텍스처(scripts/make_status_textures.py)다. 상태가 바뀌면 맞는 판을 화면 자리로 올리고 앞의 판은
//     바닥 아래로 내린다 (처음 쓰는 판만 그때 만든다). Fortress는 실행 중 텍스처 바꾸기를 렌더링에 안 넘기고(12/5 시험),
//     시각 요소 자세와 VisualCmd 색은 넘긴다.
//   - 색(LED 띠·테두리·바닥 번짐·쟁반 불)은 VisualCmd로 바꾼다. 쟁반 불은 사람 손을 기다릴 때(싣기·꺼내기) 깜빡인다.
//   - 상태는 관제 토픽에서 정한다 (include/amr_gazebo/robot_status_logic.hpp). 시뮬 0.1 s마다, 바뀔 때만 손댄다.
//   - <force>amr_01:unload_food:t05;amr_02:charging::64</force>: ROS 없이 상태를 고정한다 (정지 화면·시안용).
//
// 라이다 스캔 평면(지면 0.33~0.405 m)에는 아무것도 두지 않는다: 몸 띠는 0.05~0.075 m, 화면은 1.29 m 위.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/SdfEntityCreator.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/CanonicalLink.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/Visual.hh>
#include <ignition/gazebo/components/VisualCmd.hh>
#include <ignition/math/Color.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/msgs/Utility.hh>
#include <ignition/msgs/visual.pb.h>
#include <ignition/plugin/Register.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>
#include <sdf/Material.hh>
#include <sdf/Pbr.hh>
#include <sdf/Visual.hh>
#include <yaml-cpp/yaml.h>

#include <rclcpp/rclcpp.hpp>
#include <amr_msgs/msg/fleet_task_table.hpp>
#include <amr_msgs/msg/robot_state.hpp>
#include <amr_msgs/msg/stop_reason.hpp>
#include <amr_msgs/msg/task_assignment.hpp>
#include <amr_msgs/msg/task_status.hpp>

#include "amr_gazebo/robot_status_logic.hpp"

namespace amr_gazebo
{
namespace ig = ignition::gazebo;
using ignition::math::Color;
using ignition::math::Pose3d;
using ignition::math::Vector3d;

namespace
{
constexpr double HIDDEN_Z = -3.0;   // 안 쓰는 판: 바닥 아래 (모든 카메라·라이다 밖)

struct StateStyle
{
  std::string color;
  bool tray_blink = false;
  std::string sub;  // dest / battery / none
};

struct Config
{
  std::map<std::string, Color> colors;
  std::map<std::string, StateStyle> states;
  int battery_step = 5;
  double yield_on_s = 1.0, yield_hold_s = 2.0, blink_period_s = 1.0;
  bool floor_glow = true;
  double cx = 0.15, z = 1.30, sx = 0.30, sy = 0.40, row1 = 0.17, num_y = 0.13, bezel = 0.015;
};

Config LoadConfig(const std::string & path)
{
  Config c;
  YAML::Node y = YAML::LoadFile(path);
  for (const auto & kv : y["colors"]) {
    const auto v = kv.second.as<std::vector<double>>();
    c.colors[kv.first.as<std::string>()] = Color(v.at(0), v.at(1), v.at(2), 1.0);
  }
  for (const auto & kv : y["states"]) {
    StateStyle s;
    s.color = kv.second["color"].as<std::string>();
    s.tray_blink = kv.second["tray_blink"].as<bool>(false);
    s.sub = kv.second["sub"].as<std::string>("none");
    c.states[kv.first.as<std::string>()] = s;
  }
  c.battery_step = y["battery_step"].as<int>(5);
  c.yield_on_s = y["yield_on_s"].as<double>(1.0);
  c.yield_hold_s = y["yield_hold_s"].as<double>(2.0);
  c.blink_period_s = y["blink_period_s"].as<double>(1.0);
  c.floor_glow = y["floor_glow"].as<bool>(true);
  const auto s = y["screen"];
  c.cx = s["center_x"].as<double>(); c.z = s["z"].as<double>();
  c.sx = s["size_x"].as<double>(); c.sy = s["size_y"].as<double>();
  c.row1 = s["row1_x"].as<double>(); c.num_y = s["number_y"].as<double>();
  c.bezel = s["bezel"].as<double>();
  return c;
}

// 로봇 한 대 몫의 ROS 소식 (ROS 스레드가 쓰고 PreUpdate가 읽는다)
struct RobotNews
{
  status::Inputs in;
  std::string status_task_id;   // 마지막 task_status의 task_id (current_task_id와 맞을 때만 단계로 쓴다)
  bool waiting_guest = false;
};
}  // namespace

class RobotStatusDisplay : public ig::System, public ig::ISystemConfigure, public ig::ISystemPreUpdate
{
public:
  ~RobotStatusDisplay() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spin_.joinable()) {
      spin_.join();
    }
  }

  void Configure(const ig::Entity &, const std::shared_ptr<const sdf::Element> & _sdf,
                 ig::EntityComponentManager &, ig::EventManager & _em) override
  {
    events_ = &_em;
    const std::string cfg_path = _sdf->Get<std::string>("config");
    textures_ = _sdf->Get<std::string>("textures");
    cfg_ = LoadConfig(cfg_path);
    base_l_ = _sdf->Get<double>("base_length", base_l_).first;
    base_w_ = _sdf->Get<double>("base_width", base_w_).first;
    tray_front_ = _sdf->Get<double>("tray_front", tray_front_).first;
    tray_back_ = _sdf->Get<double>("tray_back", -base_l_ / 2).first;
    tray_w_ = _sdf->Get<double>("tray_width", base_w_ - 0.06).first;
    plate_yaw_ = _sdf->Get<double>("plate_yaw", plate_yaw_).first;
    front_roll_ = _sdf->Get<double>("front_roll", front_roll_).first;
    pattern_ = std::regex(_sdf->Get<std::string>("robot_pattern", "amr_[0-9]+").first);
    const std::string force = _sdf->Get<std::string>("force", "").first;
    if (!force.empty()) {
      ParseForce(force);
    } else {
      StartRos();
    }
    ignmsg << "amr_robot_status: 설정 " << cfg_path << ", 상태 " << cfg_.states.size() << "개"
           << (force.empty() ? " (관제 토픽)" : " (고정: " + force + ")") << "\n";
  }

  void PreUpdate(const ig::UpdateInfo & _info, ig::EntityComponentManager & _ecm) override
  {
    const double t = std::chrono::duration<double>(_info.simTime).count();
    if (t < next_t_)
      return;
    next_t_ = t + 0.1;
    if (t >= next_search_t_) {
      next_search_t_ = t + 2.0;
      FindRobots(_ecm);
    }
    for (auto & [name, r] : robots_) {
      status::Display want;
      if (forced_.count(name)) {
        want = forced_[name];
      } else {
        RobotNews news;
        {
          std::lock_guard<std::mutex> lk(mu_);
          news = news_[name];
        }
        news.in.yield_active = r.yield.update(news.waiting_guest, t);
        want = status::decide(news.in, cfg_.battery_step);
      }
      if (!r.built) {
        Build(_ecm, name, r);
      }
      if (want != r.shown) {
        Show(_ecm, name, r, want);
      }
      Blink(_ecm, r, t);
    }
  }

private:
  struct Robot
  {
    ig::Entity link = ig::kNullEntity;
    int number = 0;
    bool built = false;
    status::Display shown;
    bool first = true;
    std::map<std::string, ig::Entity> plates;      // 텍스처 이름 → 시각 요소
    std::string slot_num, slot_state, slot_sub;    // 지금 화면 칸에 올린 텍스처
    std::string slot_fstate, slot_fsub;            // 앞 화면 (look:=realistic, 탑 앞면) 칸
    bool front = false;                            // 앞 화면이 있나 (look_front_screen 시각 요소)
    std::vector<ig::Entity> leds;                  // 테두리·몸 띠·바닥 번짐 (상태 색)
    std::vector<ig::Entity> trays;                 // 쟁반 불
    Color color;
    bool blink = false;
    bool blink_on = true;
    status::YieldFilter yield;
  };

  // ---------- ROS ----------
  void StartRos()
  {
    if (!rclcpp::ok()) {
      rclcpp::InitOptions opts;
      opts.shutdown_on_signal = false;   // Gazebo의 Ctrl-C 처리를 뺏지 않는다
      rclcpp::init(0, nullptr, opts, rclcpp::SignalHandlerOptions::None);
    }
    node_ = std::make_shared<rclcpp::Node>("robot_status_display");
    // best_effort 구독은 reliable 발행자와도 맞는다
    const auto qos = rclcpp::QoS(50).best_effort();
    using namespace amr_msgs::msg;
    subs_.push_back(node_->create_subscription<RobotState>("/fleet/robot_states", qos,
      [this](RobotState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        auto & n = news_[m->robot_id];
        n.in.have_state = true;
        n.in.mode = m->mode;
        n.in.battery = m->battery_percent;
        if (n.in.current_task_id != m->current_task_id) {
          n.in.current_task_id = m->current_task_id;
          ApplyTask(n);
        }
      }));
    subs_.push_back(node_->create_subscription<TaskStatus>("/fleet/task_status", qos,
      [this](TaskStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        auto & n = news_[m->robot_id];
        if (n.status_task_id != m->task_id) {
          n.in.prev_phase.clear();
        } else if (n.in.phase != m->phase) {
          n.in.prev_phase = n.in.phase;
        }
        n.status_task_id = m->task_id;
        n.in.have_status = true;
        n.in.task_state = m->state;
        n.in.phase = m->phase;
        n.in.error_code = m->error.code;
        // robot_states보다 task_status가 먼저 오면 그 작업을 지금 작업으로 본다
        if (m->state <= TaskStatus::STATE_IN_PROGRESS && n.in.current_task_id != m->task_id) {
          n.in.current_task_id = m->task_id;
        }
        ApplyTask(n);
      }));
    subs_.push_back(node_->create_subscription<TaskAssignment>("/fleet/task_assignments", qos,
      [this](TaskAssignment::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        RememberTask(m->task);
      }));
    subs_.push_back(node_->create_subscription<FleetTaskTable>("/fleet/task_table", qos,
      [this](FleetTaskTable::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        for (const auto & rec : m->records) {
          RememberTask(rec.task);
        }
      }));
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_ = std::thread([this]() { executor_->spin(); });
  }

  // 로봇을 찾으면 그 로봇의 stop_reason을 구독한다 (로봇마다 구독 하나, 같은 노드 안)
  void SubscribeStopReason(const std::string & robot)
  {
    if (!node_)
      return;
    const auto qos = rclcpp::QoS(10).best_effort();
    subs_.push_back(node_->create_subscription<amr_msgs::msg::StopReason>("/" + robot + "/stop_reason", qos,
      [this, robot](amr_msgs::msg::StopReason::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        auto & n = news_[robot];
        n.in.stop_reason = m->reason;
        n.in.stop_detail = m->detail;
        n.waiting_guest = m->reason == "WAIT_GUEST";
      }));
  }

  struct TaskInfo
  {
    uint8_t type;
    std::string pickup, dropoff;
  };

  void RememberTask(const amr_msgs::msg::Task & t)
  {
    tasks_[t.task_id] = TaskInfo{t.task_type, t.pickup_station_id, t.dropoff_station_id};
    for (auto & [name, n] : news_) {
      if (n.in.current_task_id == t.task_id)
        ApplyTask(n);
    }
  }

  void ApplyTask(RobotNews & n)
  {
    // 단계는 지금 작업의 것만 쓴다 (끝난 작업의 마지막 단계가 남지 않게)
    if (n.status_task_id != n.in.current_task_id) {
      n.in.have_status = false;
      n.in.phase.clear();
      n.in.prev_phase.clear();
    }
    auto it = tasks_.find(n.in.current_task_id);
    n.in.have_task = it != tasks_.end();
    if (n.in.have_task) {
      n.in.task_type = it->second.type;
      n.in.pickup = it->second.pickup;
      n.in.dropoff = it->second.dropoff;
    }
  }

  void ParseForce(const std::string & spec)
  {
    // 로봇:상태:목적지:배터리 ; 로봇:상태...
    std::stringstream ss(spec);
    std::string item;
    while (std::getline(ss, item, ';')) {
      std::vector<std::string> f;
      std::stringstream is(item);
      std::string p;
      while (std::getline(is, p, ':'))
        f.push_back(p);
      if (f.size() < 2)
        continue;
      status::Display d;
      d.state = f[1];
      if (f.size() > 2)
        d.dest = f[2];
      if (f.size() > 3 && !f[3].empty())
        d.battery_cell = status::battery_cell(std::stod(f[3]), cfg_.battery_step);
      forced_[f[0]] = d;
    }
  }

  // ---------- Gazebo ----------
  void FindRobots(ig::EntityComponentManager & ecm)
  {
    ecm.Each<ig::components::Model, ig::components::Name>(
      [&](const ig::Entity & e, const ig::components::Model *, const ig::components::Name * n) {
        const std::string & name = n->Data();
        if (robots_.count(name) || !std::regex_match(name, pattern_))
          return true;
        ig::Entity link = ig::kNullEntity;
        ecm.Each<ig::components::Link, ig::components::CanonicalLink, ig::components::ParentEntity>(
          [&](const ig::Entity & l, const ig::components::Link *, const ig::components::CanonicalLink *,
              const ig::components::ParentEntity * pe) {
            if (pe->Data() == e)
              link = l;
            return true;
          });
        if (link == ig::kNullEntity)
          return true;
        Robot r;
        r.link = link;
        const auto pos = name.find_last_of('_');
        try {
          r.number = std::stoi(name.substr(pos + 1));
        } catch (...) {
          r.number = 0;
        }
        robots_[name] = r;
        SubscribeStopReason(name);
        ignmsg << "amr_robot_status: " << name << " 표시 붙임\n";
        return true;
      });
  }

  ig::Entity MakeBox(ig::EntityComponentManager & ecm, ig::Entity parent, const std::string & name,
                     const Vector3d & size, const Pose3d & pose, const Color & color,
                     const std::string & texture = "", double transparency = 0.0)
  {
    sdf::Visual v;
    v.SetName(name);
    v.SetRawPose(pose);
    sdf::Box b;
    b.SetSize(size);
    sdf::Geometry g;
    g.SetType(sdf::GeometryType::BOX);
    g.SetBoxShape(b);
    v.SetGeom(g);
    sdf::Material m;
    if (texture.empty()) {
      m.SetDiffuse(color);
      m.SetAmbient(color);
      m.SetEmissive(color * 0.6);
    } else {
      // 글자판: 텍스처 그대로 (빛 영향 적게 자체 발광)
      m.SetDiffuse(Color(1, 1, 1, 1));
      m.SetAmbient(Color(1, 1, 1, 1));
      m.SetEmissive(Color(1, 1, 1, 1));
      sdf::PbrWorkflow wf;
      wf.SetType(sdf::PbrWorkflowType::METAL);
      wf.SetAlbedoMap(texture);
      wf.SetEmissiveMap(texture);   // 화면처럼 스스로 빛난다 (조명에 따라 바래지 않게)
      wf.SetMetalness(0.0);
      wf.SetRoughness(0.9);
      sdf::Pbr pbr;
      pbr.SetWorkflow(sdf::PbrWorkflowType::METAL, wf);
      m.SetPbrMaterial(pbr);
    }
    v.SetMaterial(m);
    v.SetTransparency(transparency);
    v.SetCastShadows(false);
    ig::SdfEntityCreator creator(ecm, *events_);
    const ig::Entity e = creator.CreateEntities(&v);
    creator.SetParent(e, parent);
    return e;
  }

  void Build(ig::EntityComponentManager & ecm, const std::string & name, Robot & r)
  {
    r.built = true;
    // URDF 번호판 숨기기 (번호는 화면 왼쪽 칸에 그린다)
    ecm.Each<ig::components::Visual, ig::components::Name, ig::components::ParentEntity, ig::components::Pose>(
      [&](const ig::Entity & v, const ig::components::Visual *, const ig::components::Name * n,
          const ig::components::ParentEntity * pe, ig::components::Pose * p) {
        if (pe->Data() == r.link && n->Data().find("look_front_screen") != std::string::npos) {
          r.front = true;
        }
        if (pe->Data() == r.link && n->Data().find("number_") != std::string::npos) {
          auto q = p->Data();
          q.Pos().Z() += HIDDEN_Z;
          *p = ig::components::Pose(q);
          ecm.SetChanged(v, ig::components::Pose::typeId, ig::ComponentState::OneTimeChange);
        }
        return true;
      });
    const Color dark(0.08, 0.08, 0.1, 1);
    const Color c = cfg_.colors.count("idle") ? cfg_.colors["idle"] : Color::White;
    // 화면 LED 테두리 (판 밑, 둘레로 bezel만큼 보인다)
    r.leds.push_back(MakeBox(ecm, r.link, name + "_status_bezel",
      Vector3d(cfg_.sx + 2 * cfg_.bezel, cfg_.sy + 2 * cfg_.bezel, 0.008),
      Pose3d(cfg_.cx, 0, cfg_.z - 0.004, 0, 0, 0), c));
    // 몸 아래 LED 띠 (범퍼 높이 0.05~0.075 m, 몸 겉면에서 3 mm 밖)
    const double bz = 0.0625, bh = 0.025, bt = 0.006;
    r.leds.push_back(MakeBox(ecm, r.link, name + "_status_band_f", Vector3d(bt, base_w_, bh),
      Pose3d(base_l_ / 2 + 0.003, 0, bz, 0, 0, 0), c));
    r.leds.push_back(MakeBox(ecm, r.link, name + "_status_band_b", Vector3d(bt, base_w_, bh),
      Pose3d(-base_l_ / 2 - 0.003, 0, bz, 0, 0, 0), c));
    r.leds.push_back(MakeBox(ecm, r.link, name + "_status_band_l", Vector3d(base_l_, bt, bh),
      Pose3d(0, base_w_ / 2 + 0.003, bz, 0, 0, 0), c));
    r.leds.push_back(MakeBox(ecm, r.link, name + "_status_band_r", Vector3d(base_l_, bt, bh),
      Pose3d(0, -base_w_ / 2 - 0.003, bz, 0, 0, 0), c));
    if (cfg_.floor_glow) {
      // 몸 LED가 바닥에 번진 빛: 몸보다 7 cm 넓은 반투명 판 (몸에 가려 둘레만 보인다)
      r.leds.push_back(MakeBox(ecm, r.link, name + "_status_glow", Vector3d(base_l_ + 0.14, base_w_ + 0.14, 0.002),
        Pose3d(0, 0, 0.004, 0, 0, 0), c, "", 0.45));
    }
    // 쟁반 불: 쟁반 둘레 왼쪽·오른쪽·뒤 (앞은 기둥·머리 밑)
    const double tl = tray_front_ - tray_back_, tmx = (tray_front_ + tray_back_) / 2, s = 0.012;
    int k = 0;
    for (double gz : {0.55, 0.80, 1.05}) {
      const std::string tn = name + "_status_tray" + std::to_string(++k);
      r.trays.push_back(MakeBox(ecm, r.link, tn + "_l", Vector3d(tl, s, s),
        Pose3d(tmx, tray_w_ / 2 + s / 2, gz, 0, 0, 0), dark));
      r.trays.push_back(MakeBox(ecm, r.link, tn + "_r", Vector3d(tl, s, s),
        Pose3d(tmx, -tray_w_ / 2 - s / 2, gz, 0, 0, 0), dark));
      r.trays.push_back(MakeBox(ecm, r.link, tn + "_b", Vector3d(s, tray_w_ + 2 * s, s),
        Pose3d(tray_back_ - s / 2, 0, gz, 0, 0, 0), dark));
    }
    r.color = c;
  }

  // 화면 칸에 텍스처 판 올리기. slot: 0 번호, 1 상태, 2 목적지/배터리 (머리 위), 3 상태, 4 목적지/배터리 (앞 화면)
  // 같은 텍스처라도 칸마다 판이 따로다 (이름 = 칸 + 텍스처)
  void PutPlate(ig::EntityComponentManager & ecm, const std::string & name, Robot & r, int slot,
                const std::string & tex_in)
  {
    const std::string tex = tex_in.empty() ? "" : (slot >= 3 ? "f_" : "") + tex_in;
    std::string & cur = slot == 0 ? r.slot_num : slot == 1 ? r.slot_state : slot == 2 ? r.slot_sub :
                        slot == 3 ? r.slot_fstate : r.slot_fsub;
    if (cur == tex)
      return;
    if (!cur.empty() && r.plates.count(cur)) {
      SetPose(ecm, r.plates[cur], SlotPose(slot, true));
    }
    cur = tex;
    if (tex.empty())
      return;
    auto it = r.plates.find(tex);
    if (it == r.plates.end()) {
      const Vector3d size = SlotSize(slot);
      r.plates[tex] = MakeBox(ecm, r.link, name + "_status_" + tex, size, SlotPose(slot, false), Color::White,
                              textures_ + "/" + tex_in + ".png");
    } else {
      SetPose(ecm, it->second, SlotPose(slot, false));
    }
  }

  // 판 크기 (로봇 x = 앞뒤, y = 좌우). 텍스처 위쪽 = 로봇 앞(+x)
  Vector3d SlotSize(int slot) const
  {
    const double row2 = cfg_.sx - cfg_.row1;
    if (slot == 3)   // 앞 화면: 세운 판 (두께 x). 상태 칸 비율 그대로 폭 0.36
      return Vector3d(0.004, front_w_, front_w_ * cfg_.row1 / (cfg_.sy - cfg_.num_y));
    if (slot == 4)
      return Vector3d(0.004, front_w_, front_w_ * row2 / cfg_.sy);
    if (slot == 0)
      return Vector3d(cfg_.row1, cfg_.num_y, 0.004);
    if (slot == 1)
      return Vector3d(cfg_.row1, cfg_.sy - cfg_.num_y, 0.004);
    return Vector3d(row2, cfg_.sy, 0.004);
  }

  Pose3d SlotPose(int slot, bool hidden) const
  {
    if (slot >= 3) {
      const double h3 = SlotSize(3).Z(), h4 = SlotSize(4).Z(), gap = 0.01;
      const double top = front_z_ + (h3 + gap + h4) / 2;
      const double z = slot == 3 ? top - h3 / 2 : top - h3 - gap - h4 / 2;
      return Pose3d(front_x_, 0, hidden ? HIDDEN_Z : z, front_roll_, 0, 0);
    }
    const double front = cfg_.cx + cfg_.sx / 2;
    const double x1 = front - cfg_.row1 / 2, x2 = front - cfg_.row1 - (cfg_.sx - cfg_.row1) / 2;
    const double left = cfg_.sy / 2;
    double x = x2, y = 0;
    if (slot == 0) {
      x = x1;
      y = left - cfg_.num_y / 2;
    } else if (slot == 1) {
      x = x1;
      y = left - cfg_.num_y - (cfg_.sy - cfg_.num_y) / 2;
    }
    return Pose3d(x, y, hidden ? HIDDEN_Z : cfg_.z + 0.002, 0, 0, plate_yaw_);
  }

  void SetPose(ig::EntityComponentManager & ecm, ig::Entity e, const Pose3d & p)
  {
    auto * c = ecm.Component<ig::components::Pose>(e);
    if (!c)
      return;
    *c = ig::components::Pose(p);
    ecm.SetChanged(e, ig::components::Pose::typeId, ig::ComponentState::OneTimeChange);
  }

  void SetColor(ig::EntityComponentManager & ecm, ig::Entity e, const Color & c, double alpha = 1.0)
  {
    ignition::msgs::Visual msg;
    msg.set_id(e);
    auto * mat = msg.mutable_material();
    Color d = c;
    d.A(alpha);
    ignition::msgs::Set(mat->mutable_diffuse(), d);
    ignition::msgs::Set(mat->mutable_ambient(), d);
    Color em = c * 0.6;
    em.A(alpha);
    ignition::msgs::Set(mat->mutable_emissive(), em);
    auto * cmd = ecm.Component<ig::components::VisualCmd>(e);
    if (cmd) {
      *cmd = ig::components::VisualCmd(msg);
      ecm.SetChanged(e, ig::components::VisualCmd::typeId, ig::ComponentState::OneTimeChange);
    } else {
      ecm.CreateComponent(e, ig::components::VisualCmd(msg));
    }
  }

  void Show(ig::EntityComponentManager & ecm, const std::string & name, Robot & r, const status::Display & d)
  {
    auto st = cfg_.states.find(d.state);
    if (st == cfg_.states.end()) {
      ignwarn << "amr_robot_status: 모르는 상태 '" << d.state << "'\n";
      return;
    }
    if (r.first || d.state != r.shown.state || d.dest != r.shown.dest) {
      const std::string line = name + " → " + d.state + (d.dest.empty() ? "" : " " + d.dest);
      ignmsg << "amr_robot_status: " << line << "\n";
      if (node_) {
        // 판 로그(launch 출력)에 남긴다: Gazebo -v 2에서는 ignmsg가 안 보인다
        RCLCPP_INFO(node_->get_logger(), "%s", line.c_str());
      }
    }
    r.first = false;
    r.shown = d;
    if (r.number > 0)
      PutPlate(ecm, name, r, 0, "num_" + std::to_string(r.number));
    PutPlate(ecm, name, r, 1, "state_" + d.state);
    std::string sub;
    if (st->second.sub == "dest" && !d.dest.empty() && HaveTexture("dest_" + d.dest))
      sub = "dest_" + d.dest;
    else if (st->second.sub == "battery" && d.battery_cell >= 0)
      sub = "batt_" + std::to_string(d.battery_cell);
    PutPlate(ecm, name, r, 2, sub.empty() ? "blank" : sub);
    if (r.front) {
      PutPlate(ecm, name, r, 3, "state_" + d.state);
      PutPlate(ecm, name, r, 4, sub.empty() ? "blank" : sub);
    }
    const Color c = cfg_.colors.count(st->second.color) ? cfg_.colors[st->second.color] : Color::White;
    r.color = c;
    for (size_t i = 0; i < r.leds.size(); ++i) {
      const bool glow = cfg_.floor_glow && i + 1 == r.leds.size();
      SetColor(ecm, r.leds[i], c, glow ? 0.55 : 1.0);
    }
    r.blink = st->second.tray_blink;
    r.blink_on = !r.blink_on;  // 아래 Blink가 바로 다시 칠하게
    if (!r.blink) {
      for (auto e : r.trays)
        SetColor(ecm, e, Color(0.08, 0.08, 0.1, 1));
    }
  }

  void Blink(ig::EntityComponentManager & ecm, Robot & r, double t)
  {
    if (!r.blink)
      return;
    const bool on = std::fmod(t, cfg_.blink_period_s) < cfg_.blink_period_s / 2;
    if (on == r.blink_on)
      return;
    r.blink_on = on;
    for (auto e : r.trays)
      SetColor(ecm, e, on ? r.color : Color(0.08, 0.08, 0.1, 1));
  }

  bool HaveTexture(const std::string & tex)
  {
    auto it = tex_exists_.find(tex);
    if (it != tex_exists_.end())
      return it->second;
    FILE * f = std::fopen((textures_ + "/" + tex + ".png").c_str(), "rb");
    const bool ok = f != nullptr;
    if (f)
      std::fclose(f);
    tex_exists_[tex] = ok;
    return ok;
  }

  ig::EventManager * events_ = nullptr;
  Config cfg_;
  std::string textures_;
  double base_l_ = 0.565, base_w_ = 0.537, tray_front_ = 0.185, tray_back_ = -0.2825, tray_w_ = 0.477;
  double plate_yaw_ = 0.0;
  // 앞 화면 (serving_look.xacro look_front_screen: 탑 앞면 x 0.205, 지면 0.82 중심, 0.38 x 0.40)
  double front_x_ = 0.2095, front_z_ = 0.82, front_w_ = 0.36, front_roll_ = 0.0;
  std::regex pattern_;
  double next_t_ = 0.0, next_search_t_ = 0.0;
  std::map<std::string, Robot> robots_;
  std::map<std::string, status::Display> forced_;
  std::map<std::string, bool> tex_exists_;

  std::mutex mu_;
  std::map<std::string, RobotNews> news_;
  std::map<std::string, TaskInfo> tasks_;
  rclcpp::Node::SharedPtr node_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_;
};

}  // namespace amr_gazebo

IGNITION_ADD_PLUGIN(amr_gazebo::RobotStatusDisplay, ignition::gazebo::System,
                    amr_gazebo::RobotStatusDisplay::ISystemConfigure,
                    amr_gazebo::RobotStatusDisplay::ISystemPreUpdate)
