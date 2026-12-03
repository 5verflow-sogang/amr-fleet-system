#ifndef AMR_NAV2_PLUGINS__ESCAPE_SUPERVISOR_HPP_
#define AMR_NAV2_PLUGINS__ESCAPE_SUPERVISOR_HPP_

namespace amr_nav2_plugins
{

// 탈출 시작·끝 시계 (EscapeShimController가 쓴다). DwaController::escapeCommand(#395)와 같은 규칙을 ROS 없이 시험하려고 뺐다:
// - 로봇이 서 있는(움직이지 않는) 시간이 after_s [s] 넘게 이어지고, 그때 몸이 장애물 가까이(near)면 탈출을 시작해도 된다.
//   서 있는 시계는 장애물에서 멀어도 계속 간다 - 서 있는 채로 장애물이 다가오면 그 즉시 시작할 수 있다 (DWA와 같다).
// - 탈출 중에는 아직 가까이 있고 max_s [s]가 안 지났을 때만 이어 간다. 끝나면 두 시계를 다 지운다.
// after_s 0 이하면 꺼짐(늘 안쪽 컨트롤러).
class EscapeSupervisor
{
public:
  EscapeSupervisor() = default;
  EscapeSupervisor(double after_s, double max_s)
  : after_s_(after_s), max_s_(max_s) {}

  bool enabled() const {return after_s_ > 0.0;}
  bool escaping() const {return started_ >= 0.0;}

  // 탈출 중이 아닐 때 주기마다 부른다. true면 지금 탈출을 시도한다
  bool shouldStart(double now, bool moving, bool near)
  {
    if (!enabled() || moving) {
      stalled_since_ = -1.0;
      return false;
    }
    if (stalled_since_ < 0.0) {
      stalled_since_ = now;
    }
    return near && now - stalled_since_ >= after_s_;
  }

  double stalledFor(double now) const {return stalled_since_ < 0.0 ? 0.0 : now - stalled_since_;}

  void begin(double now) {started_ = now;}

  double elapsed(double now) const {return escaping() ? now - started_ : 0.0;}

  // 탈출 중일 때 주기마다 부른다. false면 끝낸다 (end()를 부른다)
  bool shouldContinue(double now, bool near) const {return near && now - started_ <= max_s_;}

  void end()
  {
    started_ = -1.0;
    stalled_since_ = -1.0;
  }

private:
  double after_s_ = 0.0;
  double max_s_ = 10.0;
  double stalled_since_ = -1.0;
  double started_ = -1.0;
};

}  // namespace amr_nav2_plugins

#endif  // AMR_NAV2_PLUGINS__ESCAPE_SUPERVISOR_HPP_
