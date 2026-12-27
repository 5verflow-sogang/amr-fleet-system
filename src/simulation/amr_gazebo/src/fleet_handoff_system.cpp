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
//                                                      (순서 = 음식 모양 a·b·c 순번, realism_world와 같음)
//   <table>t01</table> ...                             (선택) 식탁 접시 모델 plate_<식탁>_<0..2>가 월드에 있어야 한다.
//                                                      손님이 받은 음식은 로봇 모델 대신 이 식탁 접시로 남는다
//   <surface>cx cy yaw hx hy top</surface> ...         그릇을 놓을 윗면 (식탁·카운터·퇴식 선반)
//   <station>name x y yaw</station> ...                정차 자리 (stations_restaurant.yaml)
//   <staff_path>stall_3 staff_stall_3 pick home_yaw x0 y0 x1 y1 ...</staff_path> ...  정차 자리마다 직원 길
//                                                       (0 = 제자리, pick = 그릇 집는 점, 마지막 = 놓는 점). 없으면 그릇만 옮김
//   <staff_idle>staff_return tidy|look x y yaw ...</staff_idle>  (선택) 한가할 때 동작 (handoff.hpp Idle), 점 = 정리하는 자리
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
#include <tuple>
#include <vector>

#include <ignition/common/Console.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/gazebo/components/PoseCmd.hh>
#include <ignition/gazebo/components/Static.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <amr_msgs/msg/task_status.hpp>
#include <nav_msgs/msg/odometry.hpp>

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
      order_[r->Get<std::string>()] = static_cast<int>(order_.size());
    }
    for (auto s = e->HasElement("table") ? e->GetElement("table") : nullptr; s; s = s->GetNextElement("table")) {
      table_names_.push_back(s->Get<std::string>());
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
    for (auto s = e->HasElement("staff_idle") ? e->GetElement("staff_idle") : nullptr; s;
         s = s->GetNextElement("staff_idle")) {
      std::istringstream in(s->Get<std::string>());
      std::string name, style; in >> name >> style;
      std::vector<ho::Pose> spots; double x, y, a;
      while (in >> x >> y >> a) {spots.push_back({x, y, 0.0, a});}
      const auto h = staff_.find(name);
      if (h != staff_.end() && (style == "tidy" || style == "look")) {
        idle_.emplace(name, ho::Idle(name, h->second, spots, style == "tidy" ? ho::Idle::Style::kTidy : ho::Idle::Style::kLook));
      }
    }
    reach_z_ = e->Get<double>("reach_z", reach_z_).first;
    if (e->Get<bool>("carry_signal", false).first) {           // 쟁반 들기 신호 (actor 플러그인이 carry·carry_walk를 고른다)
      carry_pub_staff_ = gz_.Advertise<ignition::msgs::StringMsg>(e->Get<std::string>("carry_topic_staff", "/guest_actor/carry/staff").first);
      carry_pub_guest_ = gz_.Advertise<ignition::msgs::StringMsg>(e->Get<std::string>("carry_topic_guest", "/guest_actor/carry/guest").first);
      back_pub_ = gz_.Advertise<ignition::msgs::StringMsg>(e->Get<std::string>("walk_back_topic", "/guest_actor/walk_back").first);
      carry_on_ = true;
    }
    if (e->HasElement("carry_hold")) {                         // 든 쟁반 자리 "앞 높이 [왼쪽 [방향]]" (기본 = handoff.hpp Hold)
      std::istringstream in(e->Get<std::string>("carry_hold"));
      ho::Hold h; in >> h.fwd >> h.z;
      if (!(in >> h.side)) {h.side = 0.0;}
      if (!(in >> h.yaw)) {h.yaw = 0.0;}
      for (auto & [rid, rob] : robots_) {(void)rid; rob.set_hold(h);}
      ignmsg << "[FleetHandoff] carry_hold " << h.fwd << " " << h.z << " " << h.side << " " << h.yaw << "\n";
    }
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
    // 직원 대본 자리 → <staff_odom_prefix><이름>/ground_truth/odom (nav_msgs/Odometry, 월드, 10 Hz 시뮬레이션 시각). 직원은
    // 충돌체 없는 겉모습 모델이라 물리 위치가 없다: gt_poses 기록기가 받아 로봇↔직원 거리를 잰다 (12/5 총괄, TTC 정지 원인 확인)
    const std::string prefix = e->Get<std::string>("staff_odom_prefix", "/realism/staff/").first;
    for (const auto & [name, home] : staff_) {
      (void)home;
      staff_odom_[name] = {node_->create_publisher<nav_msgs::msg::Odometry>(prefix + name + "/ground_truth/odom", 10),
                           ho::PoseSampler(0.1)};
    }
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
      const auto at = path ? staff_last_.find(path->staff) : staff_last_.end();
      it->second.on_status(m.task_id, m.state, m.phase, t, rp, station, surfaces_, path, free,
                           at == staff_last_.end() ? nullptr : &at->second);
      if (it->second.active() == ho::Kind::kTableLoad && before == ho::Kind::kNone && !table_names_.empty()) {
        if (const auto plate = tables_.take_slot(station)) {                 // 먹은 접시를 빈 그릇으로 가져간다
          it->second.use_table_src(plate->second); taken_slot_[m.robot_id] = plate->first;
        }
      }
      if (it->second.active() != ho::Kind::kNone && before == ho::Kind::kNone) {
        ignmsg << "[FleetHandoff] " << m.robot_id << " " << m.phase << " @ " << station << " t " << t << " start "
               << it->second.start() << " done " << it->second.done_at()
               << (it->second.staff().empty() ? "" : " staff " + it->second.staff()) << "\n";
      }
    }
    if (t - last_ < 1.0 / 30.0) {return;}                     // 겉모습은 30 Hz면 충분
    const double dt = t - last_; last_ = t;

    std::map<std::string, ho::Pose> staff_now;
    std::set<std::string> hold_staff, hold_guest, back_guest;  // 지금 그릇을 든 몸 이름 · 뒷걸음하는 손님
    for (auto & [rid, rob] : robots_) {
      ho::Pose rp;
      if (!pose_of(ecm, rid, rp)) {continue;}
      const ho::View v = rob.update(t, rp, [&](std::string * nm) {return reaching_guest(ecm, rp, nm);},
                                    [&](const std::string & nm) {return body_pose(ecm, nm);});
      show(ecm, "food_" + rid, v.food, rp);
      show(ecm, "dirty_" + rid, v.dirty, rp);
      show(ecm, "food_left_" + rid, v.food_left, rp);
      show(ecm, "dirty_left_" + rid, v.dirty_left, rp);
      if (const auto back = rob.take_unused_table_src()) {        // 손님이 안 건넴: 접시는 식탁에 그대로
        tables_.put_back(back->first, taken_slot_[rid], back->second, t);
      }
      if (const auto placed = rob.take_placed()) {
        if (!table_names_.empty()) {tables_.place(rob.station(), order_[rid] % ho::kTableSlots, *placed, t);}
      }
      if (const auto sp = rob.staff_pose(t)) {staff_now[sp->first] = sp->second;}
      if (!rob.holder().empty()) {(rob.holder_is_staff() ? hold_staff : hold_guest).insert(rob.holder());}
      const std::string wb = rob.walking_back(t);
      if (!wb.empty()) {back_guest.insert(wb);}
    }
    if (carry_on_) {publish_carry(t, hold_staff, hold_guest, back_guest);}
    if (!table_names_.empty()) {
      // 손님 몸 = static 아닌 모델 중 로봇·그릇·카메라가 아닌 것. 앉은 몸(z < kSeatedZ)이면 kTableNearR, 선 몸은 가까이(지나가는 사람으로
      // 접시가 안 치워지지 않게)만 그 식탁 사람으로 본다
      std::vector<std::tuple<double, double, bool>> guests;
      ecm.Each<ig::components::Model, ig::components::Name, ig::components::Pose>(
        [&](const ig::Entity & en, const ig::components::Model *, const ig::components::Name * n,
            const ig::components::Pose * p) -> bool {
          const std::string & nm = n->Data();
          const auto * st = ecm.Component<ig::components::Static>(en);
          if ((st && st->Data()) || robots_.count(nm) || ho::starts_with(nm, "food_") || ho::starts_with(nm, "dirty_") ||
            ho::starts_with(nm, "plate_") || ho::starts_with(nm, "realism_") || p->Data().Pos().Z() < -0.5) {return true;}
          guests.emplace_back(p->Data().Pos().X(), p->Data().Pos().Y(), p->Data().Pos().Z() < kSeatedZ);
          return true;
        });
      tables_.tick(t, [&](double x, double y) {
          for (const auto & [gx, gy, seated] : guests) {
            if (std::hypot(gx - x, gy - y) < (seated ? ho::kTableNearR : kStandNearR)) {return true;}
          }
          return false;
        });
      const ho::Pose hide{0.0, 0.0, -5.0, 0.0};
      for (const auto & tb : table_names_) {
        for (int k = 0; k < ho::kTableSlots; ++k) {
          const ho::Item it = tables_.slot(tb, k);
          const std::string nm = "plate_" + tb + "_" + std::to_string(k);
          auto & last = plate_last_[nm];                        // 바뀔 때만 옮긴다 (접시 45개를 매 프레임 옮기지 않게)
          if (last.first && last.second.shown == it.shown && (!it.shown || (last.second.pose.x == it.pose.x &&
            last.second.pose.y == it.pose.y))) {continue;}
          last = {true, it};
          set_pose(ecm, nm, it.shown ? it.pose : hide);
        }
      }
    }
    for (const auto & [name, home] : staff_) {
      auto it = staff_now.find(name);
      ho::Pose p = it == staff_now.end() ? home : it->second;
      auto id = idle_.find(name);
      if (it == staff_now.end() && id != idle_.end()) {
        std::optional<std::pair<double, double>> near;                // 가장 가까운 로봇
        double bd = 1e9;
        for (const auto & [rid, rob] : robots_) {
          (void)rob; ho::Pose rp;
          if (pose_of(ecm, rid, rp) && std::hypot(rp.x - home.x, rp.y - home.y) < bd) {
            bd = std::hypot(rp.x - home.x, rp.y - home.y); near = std::make_pair(rp.x, rp.y);
          }
        }
        p = id->second.at(t, dt, near);
      } else if (id != idle_.end()) {
        id->second.pause(p.yaw);
      }
      staff_last_[name] = p;
      p.z = p.z > 0.5 ? reach_z_ : 0.0;                        // 대본 z 1 = 손 뻗음 → 몸을 내린다
      set_pose(ecm, name, p);
      publish_staff(name, p, t);
    }
    if (!follow_robot_.empty()) {
      ho::Pose rp;
      if (pose_of(ecm, follow_robot_, rp)) {set_pose(ecm, follow_model_, cam_.update(rp, dt));}
    }
  }

private:
  // 든 사람 목록을 쉼표로 (상태 통째). 바뀔 때 + 0.5 s마다 다시 — 받는 쪽은 3 s 안 오면 푼다 (guest-mix 신호 설계 12/5)
  static std::string joined(const std::set<std::string> & s)
  {
    std::string out;
    for (const auto & n : s) {out += (out.empty() ? "" : ",") + n;}
    return out;
  }
  // walk_back = 뒷걸음하는 손님 (12/5 C안, guest-mix walk_back 클립). 규칙은 carry와 같다
  void publish_carry(double t, const std::set<std::string> & staff, const std::set<std::string> & guest,
                     const std::set<std::string> & back)
  {
    const std::string a = joined(staff), b = joined(guest), c = joined(back);
    if (a == carry_last_staff_ && b == carry_last_guest_ && c == back_last_ && t - carry_sent_t_ < 0.5) {return;}
    ignition::msgs::StringMsg m;
    m.set_data(a); carry_pub_staff_.Publish(m);
    m.set_data(b); carry_pub_guest_.Publish(m);
    m.set_data(c); back_pub_.Publish(m);
    carry_last_staff_ = a; carry_last_guest_ = b; back_last_ = c; carry_sent_t_ = t;
  }

  void publish_staff(const std::string & name, const ho::Pose & p, double t)
  {
    auto it = staff_odom_.find(name);
    double vx, vy, wz;
    if (it == staff_odom_.end() || !it->second.second.due(t, p, vx, vy, wz)) {return;}
    nav_msgs::msg::Odometry m;
    m.header.stamp.sec = static_cast<int32_t>(std::floor(t));
    m.header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    m.header.frame_id = "world";
    m.child_frame_id = name;
    m.pose.pose.position.x = p.x; m.pose.pose.position.y = p.y; m.pose.pose.position.z = p.z;
    m.pose.pose.orientation.z = std::sin(p.yaw / 2); m.pose.pose.orientation.w = std::cos(p.yaw / 2);
    m.twist.twist.linear.x = std::cos(p.yaw) * vx + std::sin(p.yaw) * vy;    // 몸 앞쪽 (Odometry 관례: 속도는 몸 기준)
    m.twist.twist.linear.y = -std::sin(p.yaw) * vx + std::cos(p.yaw) * vy;
    m.twist.twist.angular.z = wz;
    it->second.first->publish(m);
  }

  // 로봇 1.6 m 안에서 손을 뻗고 있는(몸 z < guest_reach_z) 손님 몸 — dynamic_obstacles_node가 내린다
  std::optional<ho::Pose> reaching_guest(ig::EntityComponentManager & ecm, const ho::Pose & robot, std::string * name = nullptr)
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
        if (d < bd) {bd = d; best = ho::Pose{q.Pos().X(), q.Pos().Y(), 0.0, q.Rot().Yaw()}; if (name) {*name = nm;}}
        return true;
      });
    return best;
  }

  std::optional<ho::Pose> body_pose(ig::EntityComponentManager & ecm, const std::string & name)
  {
    ho::Pose p;
    if (!pose_of(ecm, name, p)) {return std::nullopt;}
    return p;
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
  std::map<std::string, int> order_;                         // 로봇 → SDF 순번 (음식 모양)
  std::vector<std::string> table_names_;
  ho::Tables tables_;
  std::map<std::string, std::pair<bool, ho::Item>> plate_last_;
  std::map<std::string, int> taken_slot_;
  ignition::transport::Node gz_;
  ignition::transport::Node::Publisher carry_pub_staff_, carry_pub_guest_;
  bool carry_on_{false};
  ignition::transport::Node::Publisher back_pub_;
  std::string back_last_{"-"};
  std::string carry_last_staff_{"-"}, carry_last_guest_{"-"};
  double carry_sent_t_{-1e9};                    // 회수 로봇 → 식탁에서 빌린 접시 자리
  static constexpr double kSeatedZ{-0.015};                 // 앉은 손님 몸 높이 (dynamic_obstacles seated_dip, guest_actor seated_z)
  static constexpr double kStandNearR{0.9};                 // 선 손님은 이만큼 가까워야 그 식탁 사람
  std::vector<ho::Surface> surfaces_;
  std::vector<ho::Station> stations_;
  std::map<std::string, ho::Pose> staff_;                    // 직원 몸 → 제자리
  std::map<std::string, std::pair<rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr, ho::PoseSampler>> staff_odom_;
  std::map<std::string, ho::StaffPath> paths_;
  std::map<std::string, ho::Idle> idle_;                     // 한가할 때 동작 (staff_idle)
  std::map<std::string, ho::Pose> staff_last_;              // 직원 몸 마지막 자세 (대본 시작을 거기서)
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
