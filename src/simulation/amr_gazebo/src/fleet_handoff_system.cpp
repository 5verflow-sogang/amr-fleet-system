// 판 월드 겉모습 플러그인 (월드 system): 음식 주고받기 + 로봇 따라가는 카메라.
// /fleet/task_status를 Gazebo 프로세스 안에서 구독한다 (로봇별 새 프로세스 없음). 규칙은 include/amr_gazebo/handoff.hpp.
// 움직이는 것은 충돌체 없는 겉모습 모델뿐이다 (접시 food_<로봇>·dirty_<로봇>, 카메라 모델) — 로봇·손님·라이다에 닿지 않는다.
//
// <plugin filename="amr_fleet_handoff_system" name="amr_gazebo::FleetHandoff">
//   <topic>/fleet/task_status</topic>
//   <robot>amr_01</robot> ...                       접시 모델 food_amr_01·dirty_amr_01이 월드에 있어야 한다
//   <surface>cx cy yaw hx hy top</surface> ...       접시를 놓을 윗면 (식탁·카운터·퇴식대)
//   <follow_robot>amr_02</follow_robot>              (선택) 카메라 모델 <follow_model>을 그 로봇 뒤로
//   <follow_model>realism_follow</follow_model>
// </plugin>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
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
      robots_[r->Get<std::string>()] = {};
    }
    for (auto s = e->HasElement("surface") ? e->GetElement("surface") : nullptr; s; s = s->GetNextElement("surface")) {
      std::istringstream in(s->Get<std::string>());
      ho::Surface f{}; in >> f.cx >> f.cy >> f.yaw >> f.hx >> f.hy >> f.top;
      if (in) {surfaces_.push_back(f);}
    }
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
    ignmsg << "[FleetHandoff] " << robots_.size() << " robots, " << surfaces_.size() << " surfaces, topic " << topic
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
      if (!robot_pose(ecm, m.robot_id, rp)) {continue;}
      it->second.on_status(m.task_id, m.state, m.phase, t, rp, surfaces_);
    }
    if (t - last_ < 1.0 / 30.0) {return;}                     // 겉모습은 30 Hz면 충분
    const double dt = t - last_; last_ = t;
    for (auto & [rid, plate] : robots_) {
      ho::Pose rp, fp;
      if (!robot_pose(ecm, rid, rp)) {continue;}
      const bool shown = plate.pose(t, rp, fp);
      set_pose(ecm, "food_" + rid, shown && !plate.dirty() ? fp : hidden(rp));
      set_pose(ecm, "dirty_" + rid, shown && plate.dirty() ? fp : hidden(rp));
    }
    if (!follow_robot_.empty()) {
      ho::Pose rp;
      if (robot_pose(ecm, follow_robot_, rp)) {set_pose(ecm, follow_model_, cam_.update(rp, dt));}
    }
  }

private:
  static ho::Pose hidden(const ho::Pose & r) {return {r.x, r.y, -5.0, 0.0};}

  ig::Entity model(ig::EntityComponentManager & ecm, const std::string & name)
  {
    auto it = ent_.find(name);
    if (it != ent_.end() && it->second != ig::kNullEntity) {return it->second;}
    const auto e = ecm.EntityByComponents(ig::components::Model(), ig::components::Name(name));
    if (e != ig::kNullEntity) {ent_[name] = e;}
    return e;
  }

  bool robot_pose(ig::EntityComponentManager & ecm, const std::string & name, ho::Pose & out)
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

  std::map<std::string, ho::Plate> robots_;
  std::vector<ho::Surface> surfaces_;
  std::map<std::string, ig::Entity> ent_;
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
