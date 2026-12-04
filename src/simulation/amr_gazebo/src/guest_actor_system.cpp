// 식당 손님 겉모습: actor(뼈대 있는 사람)를 손님 몸(보이지 않는 동적 장애물 모델)에 붙여 걷기·서기·앉기를 보인다.
//
// 손님 움직임(위치·방향)은 그대로 dynamic_obstacles_node가 몸 모델(VelocityControl)로 낸다. 이 시스템은 겉모습만 바꾼다:
//   - 매 스텝 actor 위치·방향 = 몸 모델 위치·방향 (actor TrajectoryPose)
//   - 몸이 움직이면 "walk"를 이동 거리만큼 재생 (발이 미끄러지지 않게: 애니메이션 시간 += 거리 / walk_anim_speed × cadence_gain)
//   - 몸이 서 있으면 "idle"(체중 옮김·숨·고개 돌리기), 앉아 있으면 "sit_down" 뒤 "sit"(먹기·이야기), 일어나면 "stand_up"
//   - 앉음 신호: 노드가 앉은 손님 몸을 seated_dip(기본 3 cm) 내린다 (dynamic_obstacles_node seated_dip_m). 몸 z < seated_z면 앉음
// actor SDF 안에 넣는다 (dynamic_obstacles.launch.py guest_look:=actor가 손님마다 띄운다):
//   <plugin filename="amr_guest_actor" name="amr_gazebo::GuestActor"><target>routine_01</target></plugin>
// 애니메이션 이름은 actor SDF의 <animation name="walk|idle|sit|sit_down|stand_up">와 같아야 한다 (models/guest_actor).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Actor.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/Pose.hh>
#include <ignition/common/Console.hh>
#include <ignition/math/Pose3.hh>
#include <ignition/plugin/Register.hh>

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
    transitionS_ = _sdf->Get<double>("transition_s", transitionS_).first;
    roll_ = _sdf->Get<double>("roll", roll_).first;
    // 손님마다 다른 위상 (서기·앉기 고리가 모두 같은 박자로 움직이지 않게)
    animT_ = static_cast<double>(std::hash<std::string>{}(target_) % 12000) / 1000.0;
    anim_ = "idle";
    if (!_ecm.Component<ig::components::AnimationName>(actor_))
      _ecm.CreateComponent(actor_, ig::components::AnimationName(anim_));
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
    const bool seated = p.Pos().Z() < seatedZ_;

    // 하고 싶은 동작 → 앉기·일어서기는 사이 동작을 한 번 거친다
    // 앉음(몸 z 내림)이 걷기보다 먼저: 앉은 손님이 로봇에 밀려 몸이 움직여도 일어섰다 앉지 않는다 (재생키트와 같음)
    std::string want = seated ? "sit" : (moving_ ? "walk" : "idle");
    if (transLeft_ > 0.0 && anim_ == "stand_up" && moving_) {
      // 일어서는 중에 몸이 벌써 걷기 시작하면 일어선 동작 그대로 미끄러지지 않게 바로 걷는다
      transLeft_ = 0.0;
      SetAnim("walk");
    } else if (transLeft_ > 0.0) {
      transLeft_ -= dt;
      animT_ = std::min(animT_ + dt, transitionS_ - 1e-3);
      if (transLeft_ <= 0.0) {
        SetAnim(anim_ == "sit_down" ? "sit" : want);
        animT_ = 0.0;
      }
    } else if (anim_ == "sit" && want != "sit") {
      SetAnim("stand_up");
      transLeft_ = transitionS_;
    } else if (anim_ != "sit" && want == "sit") {
      SetAnim("sit_down");
      transLeft_ = transitionS_;
    } else if (want != anim_) {
      SetAnim(want);
    } else if (anim_ == "walk") {
      animT_ += dist / walkAnimSpeed_ * cadenceGain_;
    } else {
      animT_ += dt;
    }

    auto nameComp = _ecm.Component<ig::components::AnimationName>(actor_);
    if (nameComp && nameComp->Data() != anim_) {
      *nameComp = ig::components::AnimationName(anim_);
      _ecm.SetChanged(actor_, ig::components::AnimationName::typeId, ig::ComponentState::OneTimeChange);
    }
    auto timeComp = _ecm.Component<ig::components::AnimationTime>(actor_);
    if (timeComp) {
      *timeComp = ig::components::AnimationTime(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(animT_)));
      _ecm.SetChanged(actor_, ig::components::AnimationTime::typeId, ig::ComponentState::PeriodicChange);
    }
    auto trajComp = _ecm.Component<ig::components::TrajectoryPose>(actor_);
    if (trajComp) {
      *trajComp = ig::components::TrajectoryPose(
        ignition::math::Pose3d(p.Pos().X(), p.Pos().Y(), 0.0, roll_, 0.0, p.Rot().Yaw()));
      _ecm.SetChanged(actor_, ig::components::TrajectoryPose::typeId, ig::ComponentState::PeriodicChange);
    }
  }

private:
  void SetAnim(const std::string & _name)
  {
    // 사이 동작은 처음부터, 고리 동작은 이어서 (같은 손님이 서기↔걷기를 오갈 때 박자가 튀지 않게 시각은 그대로)
    if (_name == "sit_down" || _name == "stand_up")
      animT_ = 0.0;
    anim_ = _name;
  }

  ig::Entity actor_{ig::kNullEntity};
  ig::Entity body_{ig::kNullEntity};
  std::string target_;
  std::string anim_;
  double animT_{0.0};
  double transLeft_{0.0};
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
  double transitionS_{1.2};
  double roll_{0.0};
};
}  // namespace amr_gazebo

IGNITION_ADD_PLUGIN(amr_gazebo::GuestActor, ignition::gazebo::System,
                    amr_gazebo::GuestActor::ISystemConfigure, amr_gazebo::GuestActor::ISystemPreUpdate)
