// 판 월드 겉모습 플러그인 (월드 system): 음식·빈 그릇 주고받기 + 직원 손 뻗기 + 로봇 따라가는 카메라.
// /fleet/task_status를 Gazebo 프로세스 안에서 구독한다 (로봇별 새 프로세스 없음). 규칙은 include/amr_gazebo/handoff.hpp.
// 움직이는 것은 충돌체 없는 겉모습 모델과 직원의 보이지 않는 몸(static, 충돌체 없음)뿐이다 — 로봇·손님 물리에 닿지 않는다.
// 직원 몸을 reach_z 아래로 내리면 그 몸에 붙은 actor(amr_guest_actor)가 손을 뻗는다 (손님은 dynamic_obstacles_node가 같은 방법으로).
// /fleet/handoff_done은 여기서 내지 않는다: 사람 동작 시각과 함께 dynamic_obstacles_node가 낸다 (같은 시각표 handoff_story.py).
//
// <plugin filename="amr_fleet_handoff_system" name="amr_gazebo::FleetHandoff">
//   <topic>/fleet/task_status</topic>
//   <robot>amr_01</robot> ...                         그릇 모델 food_·dirty_·food_left_·dirty_left_<로봇>이 월드에 있어야 한다
//   <surface>cx cy yaw hx hy top</surface> ...         그릇을 놓을 윗면 (식탁·카운터·퇴식 선반)
//   <station>name x y yaw</station> ...                정차 자리 (stations_restaurant.yaml)
//   <timing>kind reach_on reach_off move_start move_s done</timing>  kind = stall_load|table_unload|table_load|return_unload
//   <staff>staff_stall_1</staff> ...                   직원 몸 모델 (없으면 그릇만 옮김)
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
    std::map<ho::Kind, ho::Timing> timing;
    for (auto s = e->HasElement("timing") ? e->GetElement("timing") : nullptr; s; s = s->GetNextElement("timing")) {
      std::istringstream in(s->Get<std::string>());
      std::string k; ho::Timing tm{};
      in >> k >> tm.reach_on >> tm.reach_off >> tm.move_start >> tm.move_s >> tm.done;
      static const std::map<std::string, ho::Kind> names{{"stall_load", ho::Kind::kStallLoad},
        {"table_unload", ho::Kind::kTableUnload}, {"table_load", ho::Kind::kTableLoad},
        {"return_unload", ho::Kind::kReturnUnload}};
      if (in && names.count(k)) {timing[names.at(k)] = tm;}
    }
    for (auto r = e->HasElement("robot") ? e->GetElement("robot") : nullptr; r; r = r->GetNextElement("robot")) {
      robots_.emplace(r->Get<std::string>(), ho::Robot(timing));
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
    for (auto s = e->HasElement("staff") ? e->GetElement("staff") : nullptr; s; s = s->GetNextElement("staff")) {
      staff_[s->Get<std::string>()] = {};
    }
    reach_z_ = e->Get<double>("reach_z", reach_z_).first;
    guest_reach_z_ = e->Get<double>("guest_reach_z", guest_reach_z_).first;
    follow_robot_ = e->Get<std::string>("follow_robot", "").first;
    follow_model_ = e->Get<std::string>("follow_model", "realism_follow").first;

    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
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
      it->second.on_status(m.task_id, m.state, m.phase, t, rp, station, surfaces_);
      if (it->second.active() != ho::Kind::kNone && before == ho::Kind::kNone) {
        ignmsg << "[FleetHandoff] " << m.robot_id << " " << m.phase << " @ " << station << " (t " << t << ")\n";
      }
    }
    if (t - last_ < 1.0 / 30.0) {return;}                     // 겉모습은 30 Hz면 충분
    const double dt = t - last_; last_ = t;

    std::set<std::string> reaching;
    std::map<std::string, ho::Pose> reach_target;            // 직원 → 그 로봇 (얼굴 돌릴 곳)
    for (auto & [rid, rob] : robots_) {
      ho::Pose rp;
      if (!pose_of(ecm, rid, rp)) {continue;}
      auto lookup = [&](ho::Kind k, const std::string & station) -> std::optional<ho::Pose> {
          if (ho::by_staff(k)) {
            ho::Pose sp;
            if (pose_of(ecm, ho::staff_of(station), sp)) {return sp;}
            return std::nullopt;
          }
          return reaching_guest(ecm, rp);
        };
      const ho::View v = rob.update(t, rp, lookup);
      show(ecm, "food_" + rid, v.food, rp);
      show(ecm, "dirty_" + rid, v.dirty, rp);
      show(ecm, "food_left_" + rid, v.food_left, rp);
      show(ecm, "dirty_left_" + rid, v.dirty_left, rp);
      const std::string s = rob.staff_reaching(t);
      if (!s.empty()) {reaching.insert(s); reach_target[s] = rp;}
    }
    for (auto & [name, base] : staff_) {
      const ig::Entity en = model(ecm, name);
      if (en == ig::kNullEntity) {continue;}
      if (!base) {
        const auto p = ig::worldPose(en, ecm);
        base = ho::Pose{p.Pos().X(), p.Pos().Y(), 0.0, p.Rot().Yaw()};
      }
      ho::Pose p = *base;
      if (reaching.count(name)) {
        p.z = reach_z_;
        const auto & r = reach_target[name];
        p.yaw = std::atan2(r.y - p.y, r.x - p.x);             // 그 로봇 쪽으로 돈다 (매장 직원은 원래 로봇 쪽)
      }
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
        if (q.Pos().Z() >= guest_reach_z_ || staff_.count(n->Data()) || robots_.count(n->Data())) {return true;}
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
  std::map<std::string, std::optional<ho::Pose>> staff_;     // 직원 몸 → 처음 자세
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
