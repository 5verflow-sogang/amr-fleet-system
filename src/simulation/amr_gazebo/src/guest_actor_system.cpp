// 식당 손님 겉모습: actor(뼈대 있는 사람)를 손님 몸(보이지 않는 동적 장애물 모델)에 붙여 걷기·서기·앉기를 보인다.
//
// 손님 움직임(위치·방향)은 그대로 dynamic_obstacles_node가 몸 모델(VelocityControl)로 낸다. 이 시스템은 겉모습만 바꾼다:
//   - 매 스텝 actor 위치·방향 = 몸 모델 위치·방향 (actor TrajectoryPose)
//   - 몸이 움직이면 "walk"를 이동 거리만큼 재생 (발이 미끄러지지 않게: 애니메이션 시간 += 거리 / walk_anim_speed × cadence_gain)
//   - 몸이 서 있으면 "idle"(체중 옮김·숨·고개 돌리기), 앉아 있으면 "sit_down" 뒤 "sit"(먹기·이야기), 일어나면 "stand_up"
//   - 앉음 신호: 노드가 앉은 손님 몸을 seated_dip(기본 3 cm) 내린다 (dynamic_obstacles_node seated_dip_m). 몸 z < seated_z면 앉음
//   - 손 뻗기 신호 (realism handoff): 몸 z < reach_z(기본 -0.05)면 선 채로 두 손을 앞으로 뻗는다 (앉아 있었으면 일어서서).
//     손님은 dynamic_obstacles_node가, 매장·퇴식구 직원은 fleet_handoff_system이 몸을 내린다. 고르는 규칙 include/amr_gazebo/actor_anim.hpp
// actor SDF 안에 넣는다 (dynamic_obstacles.launch.py guest_look:=actor가 손님마다 띄운다):
//   <plugin filename="amr_guest_actor" name="amr_gazebo::GuestActor"><target>routine_01</target></plugin>
// 애니메이션 이름은 actor SDF의 <animation name="walk|idle|sit|sit_down|stand_up|reach|reach_in|reach_out">와 같아야 한다 (models/guest_actor).
// <lively>true</lively>(seated_still 판만)면 앉음을 sit_eat·sit_talk_l·sit_talk_r·sit_talk_f·sit_rest 중 손님·바퀴마다 고르고,
// 앉기·일어서기는 sit_down_t·stand_up_t를 튼다 (actor_anim::pick_sit_kind·shown_name, guest_actor_sdf가 애니메이션을 더 넣는다).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Actor.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/common/Console.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>

#include "amr_gazebo/actor_anim.hpp"

namespace amr_gazebo
{
namespace ig = ignition::gazebo;

class GuestActor : public ig::System, public ig::ISystemConfigure, public ig::ISystemPreUpdate
{
public:
  void Configure(const ig::Entity & _entity, const std::shared_ptr<const sdf::Element> & _sdf,
                 ig::EntityComponentManager & _ecm, ig::EventManager &) override
  {
    actor_ = _entity;
    target_ = _sdf->Get<std::string>("target");
    walkAnimSpeed_ = _sdf->Get<double>("walk_anim_speed", walkAnimSpeed_).first;
    cadenceGain_ = _sdf->Get<double>("cadence_gain", cadenceGain_).first;
    moveOn_ = _sdf->Get<double>("move_on_speed", moveOn_).first;
    moveOff_ = _sdf->Get<double>("move_off_speed", moveOff_).first;
    seatedZ_ = _sdf->Get<double>("seated_z", seatedZ_).first;
    reachZ_ = _sdf->Get<double>("reach_z", reachZ_).first;
    transitionS_ = _sdf->Get<double>("transition_s", transitionS_).first;
    settleS_ = _sdf->Get<double>("settle_s", settleS_).first;
    roll_ = _sdf->Get<double>("roll", roll_).first;
    seatSnapM_ = _sdf->Get<double>("seat_snap_m", seatSnapM_).first;
    // 손님마다 다른 위상 (서기·앉기 고리가 모두 같은 박자로 움직이지 않게)
    st_.t = static_cast<double>(std::hash<std::string>{}(target_) % 12000) / 1000.0;
    // lively(seated_still 판만): 손님마다 고리 동작 박자 0.85~1.15배, 처음 앉을 때 위상도 손님마다 (actor_anim::State)
    lively_ = _sdf->Get<bool>("lively", false).first;
    if (lively_) {
      // 해시는 actor_anim::fnv1a (관문 앉은손님_박자.py가 같은 값을 다시 센다)
      st_.rate = 0.85 + 0.30 * static_cast<double>(actor_anim::fnv1a(target_ + "/rate") % 1000) / 999.0;
      st_.phase = static_cast<double>(actor_anim::fnv1a(target_ + "/phase") % 12000) / 1000.0;
    }
    st_.anim = "idle";
    if (!_ecm.Component<ig::components::AnimationName>(actor_))
      _ecm.CreateComponent(actor_, ig::components::AnimationName(st_.anim));
    if (!_ecm.Component<ig::components::AnimationTime>(actor_))
      _ecm.CreateComponent(actor_, ig::components::AnimationTime());
    if (!_ecm.Component<ig::components::TrajectoryPose>(actor_))
      _ecm.CreateComponent(actor_, ig::components::TrajectoryPose(ignition::math::Pose3d(0, 0, HIDDEN_Z, roll_, 0, 0)));
  }

  void PreUpdate(const ig::UpdateInfo & _info, ig::EntityComponentManager & _ecm) override
  {
    // 멈춤 검사는 dt로만 한다: 재생 도구는 Gazebo를 멈춘 채 multi_step으로 진행하는데, 그때도 dt > 0이다
    const double dt = std::chrono::duration<double>(_info.dt).count();
    if (dt <= 0.0)
      return;
    if (body_ == ig::kNullEntity) {
      // 몸은 actor 뒤에 스폰된다. 찾을 때까지 actor는 바닥 아래(HIDDEN_Z)에 있고, 전체 검색은 시뮬 0.5 s마다만
      const double now = std::chrono::duration<double>(_info.simTime).count();
      if (now < nextSearchT_)
        return;
      nextSearchT_ = now + 0.5;
      if (firstSearchT_ < 0.0)
        firstSearchT_ = now;
      body_ = _ecm.EntityByComponents(ig::components::Model(), ig::components::Name(target_));
      if (chairs_.empty()) {
        // 의자 자리 (월드의 정적 모델 이름에 "_chair"가 있는 것. 앉은 손님을 그 자리에 그린다, actor_anim::seat_of)
        _ecm.Each<ig::components::Model, ig::components::Name, ig::components::Pose>(
          [&](const ig::Entity &, const ig::components::Model *, const ig::components::Name * n,
              const ig::components::Pose * q) -> bool {
            if (n->Data().find("_chair") != std::string::npos)
              chairs_.emplace_back(q->Data().Pos().X(), q->Data().Pos().Y());
            return true;
          });
      }
      if (body_ == ig::kNullEntity) {
        if (!warned_ && now - firstSearchT_ > 10.0) {
          ignwarn << "amr_guest_actor: 몸 모델 '" << target_ << "'을 10 s 넘게 못 찾음 (actor는 바닥 아래에 숨긴 채)\n";
          warned_ = true;
        }
        return;
      }
    }
    auto poseComp = _ecm.Component<ig::components::Pose>(body_);
    if (!poseComp)
      return;
    const auto & p = poseComp->Data();   // 몸 모델은 월드 바로 아래라 월드 자세
    const double simT = std::chrono::duration<double>(_info.simTime).count();
    double dist = 0.0;
    if (havePose_)
      dist = std::hypot(p.Pos().X() - last_.Pos().X(), p.Pos().Y() - last_.Pos().Y());
    last_ = p;
    // 속도 = 자세가 바뀐 사이의 거리 / 걸린 시간. 판(VelocityControl)은 매 스텝 바뀌고, 재생(set_pose 프레임마다 한 번)은
    // 프레임 사이 여러 스텝 동안 그대로라 스텝마다 나누면 0과 큰 값이 번갈아 나온다. 0.3 s 넘게 그대로면 멈춤
    if (!havePose_) {
      lastChangeT_ = simT;
      havePose_ = true;
    } else if (dist > 1e-6) {
      const double span = std::max(simT - lastChangeT_, dt);
      speedRaw_ = dist / span;
      lastChangeT_ = simT;
    } else if (simT - lastChangeT_ > 0.3) {
      speedRaw_ = 0.0;
    }
    // 시간 기준 저역 통과 (0.15 s): 부딪힘·한 프레임 튐에 걷기가 깜빡이지 않게
    speedLp_ += dt / (0.15 + dt) * (speedRaw_ - speedLp_);
    if (!moving_ && speedLp_ > moveOn_)
      moving_ = true;
    else if (moving_ && speedLp_ < moveOff_)
      moving_ = false;
    const std::string want = actor_anim::want_of(p.Pos().Z(), moving_, seatedZ_, reachZ_);
    actor_anim::step(st_, want, moving_, dt, dist, cadenceGain_ / walkAnimSpeed_, transitionS_, settleS_);

    if (lively_ && st_.anim == "sit") {
      // 고리 한 바퀴마다 앉은 동작을 새로 고른다 (먹기·대화·쉬기, actor_anim::pick_sit_kind). 일행 = 1 m 안 앉은 손님 몸
      const long cyc = static_cast<long>(std::floor(st_.t / SIT_LOOP_S));
      if (cyc != sitCycle_) {
        sitCycle_ = cyc;
        double best = 1.0, bearing = 0.0;
        bool mate = false;
        _ecm.Each<ig::components::Model, ig::components::Pose>(
          [&](const ig::Entity & e, const ig::components::Model *, const ig::components::Pose * q) -> bool {
            const auto & o = q->Data().Pos();
            if (e == body_ || o.Z() >= seatedZ_ || o.Z() <= reachZ_)
              return true;
            const double d = std::hypot(o.X() - p.Pos().X(), o.Y() - p.Pos().Y());
            if (d > 0.3 && d < best) {
              best = d;
              mate = true;
              const double a = std::atan2(o.Y() - p.Pos().Y(), o.X() - p.Pos().X()) - p.Rot().Yaw();
              bearing = std::atan2(std::sin(a), std::cos(a));
            }
            return true;
          });
        sitKind_ = actor_anim::pick_sit_kind(
          static_cast<std::size_t>(actor_anim::fnv1a(target_ + "/" + std::to_string(cyc))), mate, bearing);
      }
    } else if (st_.anim != "sit") {
      sitCycle_ = -1000000;
    }
    const std::string shown = actor_anim::shown_name(st_.anim, lively_, sitKind_);
    auto nameComp = _ecm.Component<ig::components::AnimationName>(actor_);
    if (nameComp && nameComp->Data() != shown) {
      *nameComp = ig::components::AnimationName(shown);
      _ecm.SetChanged(actor_, ig::components::AnimationName::typeId, ig::ComponentState::OneTimeChange);
    }
    auto timeComp = _ecm.Component<ig::components::AnimationTime>(actor_);
    if (timeComp) {
      *timeComp = ig::components::AnimationTime(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(st_.t)));
      _ecm.SetChanged(actor_, ig::components::AnimationTime::typeId, ig::ComponentState::PeriodicChange);
    }
    // 앉아 있는 동안은 가까운 의자 자리에 그린다 (겉모습만, actor_anim::seat_of). 앉기·일어나기 사이 동작 동안 부드럽게 옮긴다
    double gx = 0.0, gy = 0.0, sx = 0.0, sy = 0.0;
    if ((st_.anim == "sit" || st_.anim == "sit_down") &&
      actor_anim::seat_of(p.Pos().X(), p.Pos().Y(), chairs_, seatSnapM_, sx, sy))
    {
      gx = sx - p.Pos().X();
      gy = sy - p.Pos().Y();
    }
    offX_ = actor_anim::ease_to(offX_, gx, dt, 0.3);
    offY_ = actor_anim::ease_to(offY_, gy, dt, 0.3);
    auto trajComp = _ecm.Component<ig::components::TrajectoryPose>(actor_);
    if (trajComp) {
      *trajComp = ig::components::TrajectoryPose(
        ignition::math::Pose3d(p.Pos().X() + offX_, p.Pos().Y() + offY_, 0.0, roll_, 0.0, p.Rot().Yaw()));
      _ecm.SetChanged(actor_, ig::components::TrajectoryPose::typeId, ig::ComponentState::PeriodicChange);
    }
  }

private:
  ig::Entity actor_{ig::kNullEntity};
  ig::Entity body_{ig::kNullEntity};
  std::string target_;
  actor_anim::State st_;
  double speedLp_{0.0};
  double speedRaw_{0.0};
  double lastChangeT_{0.0};
  bool moving_{false};
  bool havePose_{false};
  ignition::math::Pose3d last_;
  double nextSearchT_{0.0};
  double firstSearchT_{-1.0};
  bool warned_{false};
  static constexpr double HIDDEN_Z{-10.0};
  // 걷기 애니메이션의 발 속도 [m/s] (MaleVisitorWalk 디딤발 뒤로 1.6 m/s, gen_guest_actor.py에서 잼)
  double walkAnimSpeed_{1.6};
  // 손님은 0.5~0.8 m/s로 걷는다. 발 속도 그대로면 큰 걸음을 느리게 딛는다 → 걸음을 조금 빨리 (발은 조금 미끄러짐)
  double cadenceGain_{1.3};
  double moveOn_{0.10};
  double moveOff_{0.05};
  double seatedZ_{-0.015};
  double reachZ_{-0.05};
  double transitionS_{1.2};
  double settleS_{0.2};      // 몸 높이로 정하는 동작(앉기·손 뻗기) 고르기 시간 (actor_anim::settle)
  double roll_{0.0};
  std::vector<std::pair<double, double>> chairs_;
  bool lively_{false};
  std::string sitKind_{"eat"};
  long sitCycle_{-1000000};
  static constexpr double SIT_LOOP_S{12.0};   // gen_guest_actor.py LOOP_S (앉음 고리 길이)
  double seatSnapM_{0.0};    // sdf seat_snap_m: 이 안의 의자에 그린다 (0 = 끔, 기본). gpu_lidar가 actor 메시를 보므로
                             // 켜면 라이다 점도 옮겨진다 → seated_still 판에서만 guest_actor_sdf가 0.25로 켠다
  double offX_{0.0};
  double offY_{0.0};
};
}  // namespace amr_gazebo

IGNITION_ADD_PLUGIN(amr_gazebo::GuestActor, ignition::gazebo::System,
                    amr_gazebo::GuestActor::ISystemConfigure, amr_gazebo::GuestActor::ISystemPreUpdate)
