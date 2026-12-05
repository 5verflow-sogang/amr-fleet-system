// 손님·직원 actor 애니메이션 고르기 (src/guest_actor_system.cpp). Gazebo 없이 시험한다 (test/test_actor_anim.cpp).
//
// 하고 싶은 동작(want)은 몸 z와 움직임으로 정한다:
//   z < reach_z  → "reach"  (선 채로 두 손을 앞으로 뻗어 쟁반을 건네고 받음, realism handoff — 노드·플러그인이 몸을 더 내림)
//   z < seated_z → "sit"
//   움직임       → "walk",  아니면 "idle"
// 고리 동작(idle·walk·sit·reach) 사이는 사이 동작을 한 번 거친다:
//   sit → (stand_up) → idle/walk/reach,   reach → (reach_out) → idle/walk/sit,
//   idle·walk → (sit_down) → sit,          idle·walk → (reach_in) → reach
// 앉은 손님이 손을 뻗을 때: sit → stand_up → reach_in → reach → reach_out → sit_down → sit
#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace amr_gazebo
{
namespace actor_anim
{

inline bool is_transition(const std::string & a)
{
  return a == "sit_down" || a == "stand_up" || a == "reach_in" || a == "reach_out";
}

// 사이 동작이 끝나면 놓이는 고리 동작
inline std::string settled(const std::string & a)
{
  if (a == "sit_down") {return "sit";}
  if (a == "reach_in") {return "reach";}
  if (a == "stand_up" || a == "reach_out") {return "idle";}
  return a;
}

// 지금 고리 동작 cur에서 want로 가려면 다음에 틀 것 (사이 동작이거나 want 그대로)
inline std::string next(const std::string & cur, const std::string & want)
{
  if (cur == want) {return want;}
  if (cur == "sit") {return "stand_up";}
  if (cur == "reach") {return "reach_out";}
  if (want == "sit") {return "sit_down";}
  if (want == "reach") {return "reach_in";}
  return want;
}

inline std::string want_of(double z, bool moving, double seated_z, double reach_z)
{
  if (z < reach_z) {return "reach";}
  if (z < seated_z) {return "sit";}
  return moving ? "walk" : "idle";
}

struct State
{
  std::string anim{"idle"};
  double t{0.0};      // 애니메이션 시각
  double left{0.0};   // 사이 동작 남은 시간
  std::string stable;   // 고르기를 거친 want (settle_s > 0일 때)
  std::string pending;
  double pending_t{0.0};
  // 손님마다 다른 박자 (12/5 '복제처럼 같은 박자'): 고리 동작(앉음·서기·손 뻗기) 시각은 rate 배로 흐르고, 처음 고리에
  // 놓일 때는 phase에서 시작한다. 판 시작에 앉은 손님은 모두 같은 순간 sit_down을 끝내 예전엔 시각 0에서 같이 움직였다.
  // 그 뒤 앉기는 0에서 시작한다 (사이 동작 끝 자세와 이어지게). 기본 rate 1·phase 0이면 예전과 같다.
  double rate{1.0};
  double phase{0.0};
  bool first_loop{true};
};

inline bool z_driven(const std::string & a) {return a == "sit" || a == "reach";}

// 몸 높이로 정하는 동작(sit·reach)은 settle_s 동안 같은 값이어야 바꾼다: 서 있는 몸(z 0)을 손 뻗기(-0.07)로 내리는 동안
// 앉기 띠(-0.015 ~ -0.05)를 잠깐 지나가며 sit_down(1.2 s)이 시작되지 않게 (12/5). 걷기 ↔ 서기는 바로.
inline std::string settle(State & s, const std::string & want, double dt, double settle_s)
{
  if (settle_s <= 0.0) {return want;}
  if (s.stable.empty()) {s.stable = want;}
  if (want == s.stable || !(z_driven(want) || z_driven(s.stable))) {
    s.stable = want; s.pending.clear(); s.pending_t = 0.0;
    return want;
  }
  if (want == s.pending) {s.pending_t += dt;} else {s.pending = want; s.pending_t = dt;}
  if (s.pending_t >= settle_s) {s.stable = want; s.pending.clear(); s.pending_t = 0.0;}
  return s.stable;
}

// 한 스텝. dist = 이번 스텝 몸 이동 거리 (걷기 박자), walk_gain = 1 / walk_anim_speed × cadence_gain
inline void step(State & s, const std::string & want_raw, bool moving, double dt, double dist, double walk_gain,
                 double transition_s, double settle_s = 0.0)
{
  const std::string want = settle(s, want_raw, dt, settle_s);
  auto set = [&](const std::string & a) {
      if (is_transition(a)) {s.t = 0.0; s.left = transition_s;}
      s.anim = a;     // 고리 동작은 시각을 이어서 (서기↔걷기 박자가 튀지 않게)
    };
  if (s.left > 0.0 && s.anim == "stand_up" && moving && want == "walk") {
    // 일어서는 중에 몸이 벌써 걷기 시작하면 일어선 동작 그대로 미끄러지지 않게 바로 걷는다
    s.left = 0.0;
    set("walk");
    return;
  }
  if (s.left > 0.0) {
    s.left -= dt;
    s.t = std::min(s.t + dt, transition_s - 1e-3);
    if (s.left > 0.0) {return;}
    s.left = 0.0;
    s.anim = settled(s.anim);
    s.t = s.first_loop ? s.phase : 0.0;
    s.first_loop = false;
    const std::string n = next(s.anim, want);
    if (n != s.anim) {set(n);}
    return;
  }
  const std::string n = next(s.anim, want);
  if (n != s.anim) {
    set(n);
  } else if (s.anim == "walk") {
    s.t += dist * walk_gain;
  } else {
    s.t += dt * s.rate;
  }
}

// 앉은 손님을 그릴 의자 자리. 몸(구 반지름 0.25 m)은 식탁 가운데에서 0.583 m인 의자(x -7.275 통로 옆, 11/6 로봇용으로
// 0.12 m 당김)에서 식탁 위판에 밀려 의자 자리까지 못 들어가고 앉은 채 뒤로 약 10 cm 흐른다 → actor가 몸을 따라가면 엉덩이가
// 등받이를 뚫는다 (12/5). 앉아 있는 동안은 max_d 안 가장 가까운 의자(월드 *_chair_* 모델) 자리에 그린다. 몸·충돌은
// 그대로지만 gpu_lidar는 actor 메시를 보므로 라이다 점(정강이)은 같이 옮겨진다 → 기본 끔(max_d 0). 의자가 없으면 false
inline bool seat_of(double x, double y, const std::vector<std::pair<double, double>> & chairs, double max_d,
                    double & sx, double & sy)
{
  double best = max_d;
  bool found = false;
  for (const auto & c : chairs) {
    const double d = std::hypot(c.first - x, c.second - y);
    if (d < best) {
      best = d;
      sx = c.first;
      sy = c.second;
      found = true;
    }
  }
  return found;
}

// 그리는 자리 어긋남을 tau [s]로 부드럽게 (앉을 때 의자로, 일어날 때 몸으로 미끄러지듯 옮긴다)
inline double ease_to(double cur, double goal, double dt, double tau)
{
  return cur + (goal - cur) * std::min(1.0, dt / tau);
}

}  // namespace actor_anim
}  // namespace amr_gazebo
