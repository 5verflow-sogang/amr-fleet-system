// 판 월드 겉모습 플러그인 (월드 system): 음식·빈 그릇 주고받기 + 직원 손 뻗기 + 로봇 따라가는 카메라.
// /fleet/task_status를 Gazebo 프로세스 안에서 구독한다 (로봇별 새 프로세스 없음). 규칙은 include/amr_gazebo/handoff.hpp.
// 움직이는 것은 충돌체 없는 겉모습 모델과 직원의 보이지 않는 몸(static, 충돌체 없음)뿐이다 — 로봇·손님 물리에 닿지 않는다.
// 직원 몸은 대본대로 옮기고(actor가 이동 거리로 걷는다), 손을 뻗을 때 reach_z로 내린다 (amr_guest_actor가 손을 뻗는다).
// 손님 몸은 dynamic_obstacles_node가 같은 손님 시각표로 옮긴다. 걸리는 시간은 task_id 해시로 양쪽이 같은 값을 얻는다.
// /fleet/handoff_done은 여기서 내지 않는다: dynamic_obstacles_node가 낸다 (amr_gazebo/handoff_story.py).
//
// <plugin filename="amr_fleet_handoff_system" name="amr_gazebo::FleetHandoff">
//   <topic>/fleet/task_status</topic>
//   <robot>amr_01</robot> ...                         그릇 모델 food_·dirty_·food_left_·dirty_left_<로봇>이 월드에 있어야 한다
//   <surface>cx cy yaw hx hy top</surface> ...         그릇을 놓을 윗면 (식탁·카운터·퇴식 선반)
//   <station>name x y yaw</station> ...                정차 자리 (stations_restaurant.yaml)
//   <staff_path>stall_3 staff_stall_3 pick home_yaw x0 y0 x1 y1 ...</staff_path> ...  정차 자리마다 직원 길
//                                                       (0 = 제자리, pick = 그릇 집는 점, 마지막 = 놓는 점). 없으면 그릇만 옮김
//   <reach_z>-0.07</reach_z>                           손 뻗는 직원 몸 높이 (amr_guest_actor reach_z -0.05보다 아래)
//   <follow_robot>amr_02</follow_robot>                (선택) 카메라 모델 <follow_model>을 그 로봇 뒤로
// </plugin>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/PoseCmd.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>
#include <rclcpp/rclcpp.hpp>
#include <amr_msgs/msg/task_status.hpp>

#include "amr_gazebo/handoff.hpp"

namespace amr_gazebo
{
namespace ig = ignition::gazebo;
namespace ho = handoff;

class FleetHandoff : public ig::System, public ig::ISystemConfigure, public ig::ISystemPreUpdate
{
public:
  ~FleetHandoff() override
  {
    if (exec_) {exec_->cancel();}
    if (spin_.joinable()) {spin_.join();}
  }

  void Configure(const ig::Entity &, const std::shared_ptr<const sdf::Element> & sdf, ig::EntityComponentManager &,
                 ig::EventManager &) override
  {
    auto e = std::const_pointer_cast<sdf::Element>(sdf);
    const std::string topic = e->Get<std::string>("topic", "/fleet/task_status").first;
    for (auto r = e->HasElement("robot") ? e->GetElement("robot") : nullptr; r; r = r->GetNextElement("robot")) {
      robots_.emplace(r->Get<std::string>(), ho::Robot());
    }
    for (auto s = e->HasElement("surface") ? e->GetElement("surface") : nullptr; s; s = s->GetNextElement("surface")) {
      std::istringstream in(s->Get<std::string>());
      ho::Surface f{}; in >> f.cx >> f.cy >> f.yaw >> f.hx >> f.hy >> f.top;
      if (in) {surfaces_.push_back(f);}
    }
    for (auto s = e->HasElement("station") ? e->GetElement("station") : nullptr; s; s = s->GetNextElement("station")) {
      std::istringstream in(s->Get<std::string>());
      ho::Station st{}; in >> st.name >> st.x >> st.y >> st.yaw;
      if (in) {stations_.push_back(st);}
    }
    for (auto s = e->HasElement("staff_path") ? e->GetElement("staff_path") : nullptr; s;
         s = s->GetNextElement("staff_path")) {
      std::istringstream in(s->Get<std::string>());
      std::string station; ho::StaffPath p; double x, y;
      in >> station >> p.staff >> p.pick >> p.home_yaw;
      while (in >> x >> y) {p.pts.emplace_back(x, y);}
      if (!p.pts.empty()) {
        for (const auto & st : stations_) {
          if (st.name == station) {p.anchored = true; p.ax = st.x; p.ay = st.y; p.ayaw = st.yaw;}
        }
        staff_[p.staff] = ho::Pose{p.pts[0].first, p.pts[0].second, 0.0, p.home_yaw};
        paths_[station] = p;
      }
    }
    reach_z_ = e->Get<double>("reach_z", reach_z_).first;
    guest_reach_z_ = e->Get<double>("guest_reach_z", guest_reach_z_).first;
    follow_robot_ = e->Get<std::string>("follow_robot", "").first;
    follow_model_ = e->Get<std::string>("follow_model", "realism_follow").first;

    // 같은 Gazebo 서버의 다른 rclcpp 플러그인(robot_status_system)과 기본 context 하나 = DDS 참가자 하나를 같이 쓴다.
    // 누가 먼저 떠도 같게: Gazebo의 Ctrl-C·SIGTERM 처리를 뺏지 않는다 (robot_status_system과 같은 init)
    if (!rclcpp::ok()) {
      rclcpp::InitOptions opts;
      opts.shutdown_on_signal = false;
      rclcpp::init(0, nullptr, opts, rclcpp::SignalHandlerOptions::None);
    }
    node_ = std::make_shared<rclcpp::Node>("fleet_handoff_sim");
    sub_ = node_->create_subscription<amr_msgs::msg::TaskStatus>(
      topic, rclcpp::QoS(50).reliable(), [this](amr_msgs::msg::TaskStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_); inbox_.push_back(*m);
      });
    exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(node_);
    spin_ = std::thread([this] {exec_->spin();});
    ignmsg << "[FleetHandoff] " << robots_.size() << " robots, " << surfaces_.size() << " surfaces, "
           << stations_.size() << " stations, " << staff_.size() << " staff, topic " << topic
           << (follow_robot_.empty() ? "" : ", follow " + follow_robot_) << std::endl;
  }

  void PreUpdate(const ig::UpdateInfo & info, ig::EntityComponentManager & ecm) override
  {
    if (info.paused) {return;}
    const double t = std::chrono::duration<double>(info.simTime).count();
    std::deque<amr_msgs::msg::TaskStatus> msgs;
    {std::lock_guard<std::mutex> lk(mu_); msgs.swap(inbox_);}
    for (const auto & m : msgs) {
      auto it = robots_.find(m.robot_id);
      if (it == robots_.end()) {continue;}
      ho::Pose rp;
      if (!pose_of(ecm, m.robot_id, rp)) {continue;}
      const ho::Station * st = ho::station_at(stations_, rp.x, rp.y);
      const std::string station = st ? st->name : "";
      const ho::Kind before = it->second.active();
      const auto pit = paths_.find(station);
      const ho::StaffPath * path = pit == paths_.end() ? nullptr : &pit->second;
      double free = 0.0;                                       // 같은 직원이 다른 로봇 대본 중이면 그 끝
      for (const auto & [rid, other] : robots_) {
        if (rid != m.robot_id && path && other.staff() == path->staff) {free = std::max(free, other.staff_busy_until());}
      }
      it->second.on_status(m.task_id, m.state, m.phase, t, rp, station, surfaces_, path, free);
      if (it->second.active() != ho::Kind::kNone && before == ho::Kind::kNone) {
        ignmsg << "[FleetHandoff] " << m.robot_id << " " << m.phase << " @ " << station << " t " << t << " start "
               << it->second.start() << " done " << it->second.done_at()
               << (it->second.staff().empty() ? "" : " staff " + it->second.staff()) << "\n";
      }
    }
    if (t - last_ < 1.0 / 30.0) {return;}                     // 겉모습은 30 Hz면 충분
    const double dt = t - last_; last_ = t;

    std::map<std::string, ho::Pose> staff_now;
    for (auto & [rid, rob] : robots_) {
      ho::Pose rp;
      if (!pose_of(ecm, rid, rp)) {continue;}
      const ho::View v = rob.update(t, rp, [&]() {return reaching_guest(ecm, rp);});
      show(ecm, "food_" + rid, v.food, rp);
      show(ecm, "dirty_" + rid, v.dirty, rp);
      show(ecm, "food_left_" + rid, v.food_left, rp);
      show(ecm, "dirty_left_" + rid, v.dirty_left, rp);
      if (const auto sp = rob.staff_pose(t)) {staff_now[sp->first] = sp->second;}
    }
    for (const auto & [name, home] : staff_) {
      auto it = staff_now.find(name);
      ho::Pose p = it == staff_now.end() ? home : it->second;
      p.z = p.z > 0.5 ? reach_z_ : 0.0;                        // 대본 z 1 = 손 뻗음 → 몸을 내린다
      set_pose(ecm, name, p);
    }
    if (!follow_robot_.empty()) {
      ho::Pose rp;
      if (pose_of(ecm, follow_robot_, rp)) {set_pose(ecm, follow_model_, cam_.update(rp, dt));}
    }
  }

private:
  // 로봇 1.6 m 안에서 손을 뻗고 있는(몸 z < guest_reach_z) 손님 몸 — dynamic_obstacles_node가 내린다
  std::optional<ho::Pose> reaching_guest(ig::EntityComponentManager & ecm, const ho::Pose & robot)
  {
    std::optional<ho::Pose> best;
    double bd = 1.6;
    ecm.Each<ig::components::Model, ig::components::Name, ig::components::Pose>(
      [&](const ig::Entity &, const ig::components::Model *, const ig::components::Name * n,
          const ig::components::Pose * p) -> bool {
        const auto & q = p->Data();
        // 숨긴 그릇 모형(z -5, 로봇 밑)·직원·로봇은 손님이 아니다 (12/5 새 눈: 숨긴 그릇이 손님으로 잡혀 손님 없이도 그릇이 옮겨짐)
        const std::string & nm = n->Data();
        if (q.Pos().Z() >= guest_reach_z_ || q.Pos().Z() < -0.5 || staff_.count(nm) || robots_.count(nm) ||
          ho::starts_with(nm, "food_") || ho::starts_with(nm, "dirty_")) {return true;}
        const double d = std::hypot(q.Pos().X() - robot.x, q.Pos().Y() - robot.y);
        if (d < bd) {bd = d; best = ho::Pose{q.Pos().X(), q.Pos().Y(), 0.0, q.Rot().Yaw()};}
        return true;
      });
    return best;
  }

  void show(ig::EntityComponentManager & ecm, const std::string & name, const ho::Item & it, const ho::Pose & r)
  {
    set_pose(ecm, name, it.shown ? it.pose : ho::Pose{r.x, r.y, -5.0, 0.0});
  }

  ig::Entity model(ig::EntityComponentManager & ecm, const std::string & name)
  {
    auto it = ent_.find(name);
    if (it != ent_.end() && it->second != ig::kNullEntity) {return it->second;}
    const auto e = ecm.EntityByComponents(ig::components::Model(), ig::components::Name(name));
    if (e != ig::kNullEntity) {ent_[name] = e;}
    return e;
  }

  bool pose_of(ig::EntityComponentManager & ecm, const std::string & name, ho::Pose & out)
  {
    const auto e = model(ecm, name);
    if (e == ig::kNullEntity) {return false;}
    const auto p = ig::worldPose(e, ecm);
    out = {p.Pos().X(), p.Pos().Y(), p.Pos().Z(), p.Rot().Yaw()};
    return true;
  }

  void set_pose(ig::EntityComponentManager & ecm, const std::string & name, const ho::Pose & p)
  {
    const auto e = model(ecm, name);
    if (e == ig::kNullEntity) {return;}
    const ignition::math::Pose3d pose(p.x, p.y, p.z, 0, 0, p.yaw);
    auto * cmd = ecm.Component<ig::components::WorldPoseCmd>(e);
    if (!cmd) {ecm.CreateComponent(e, ig::components::WorldPoseCmd(pose));}
    else {cmd->Data() = pose;}
    ecm.SetChanged(e, ig::components::WorldPoseCmd::typeId, ig::ComponentState::OneTimeChange);
  }

  std::map<std::string, ho::Robot> robots_;
  std::vector<ho::Surface> surfaces_;
  std::vector<ho::Station> stations_;
  std::map<std::string, ho::Pose> staff_;                    // 직원 몸 → 제자리
  std::map<std::string, ho::StaffPath> paths_;               // 정차 자리 → 직원 길
  std::map<std::string, ig::Entity> ent_;
  double reach_z_{-0.07}, guest_reach_z_{-0.05};
  std::string follow_robot_, follow_model_;
  ho::FollowCam cam_;
  double last_{-1.0};
  std::mutex mu_;
  std::deque<amr_msgs::msg::TaskStatus> inbox_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<amr_msgs::msg::TaskStatus>::SharedPtr sub_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  std::thread spin_;
};

}  // namespace amr_gazebo

IGNITION_ADD_PLUGIN(amr_gazebo::FleetHandoff, ignition::gazebo::System, amr_gazebo::FleetHandoff::ISystemConfigure,
                    amr_gazebo::FleetHandoff::ISystemPreUpdate)
