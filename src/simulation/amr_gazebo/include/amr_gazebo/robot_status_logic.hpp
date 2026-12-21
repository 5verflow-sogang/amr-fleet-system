// 로봇 위 상태 표시: 관제 토픽 값 → 화면에 띄울 상태 (src/robot_status_system.cpp가 쓴다). ROS·Gazebo 없이 시험한다.
//
// 원천 (새 토픽 없음):
//   /fleet/robot_states   mode·battery_percent·current_task_id
//   /fleet/task_status    phase (move_to_pickup / loading / move_to_dropoff / unloading / docking / charging)
//   /fleet/task_assignments, /fleet/task_table   작업 종류·pickup·dropoff 스테이션
//   /<robot>/stop_reason  WAIT_GUEST(60 s 넘으면 detail 앞 "직원 호출")·BLOCKED
// 상태 이름·글·색은 config/robot_status_display.yaml states와 같다.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace amr_gazebo
{
namespace status
{

// amr_msgs 값 (RobotState.MODE_*, Task.TYPE_*, TaskStatus.STATE_*)과 같다
enum Mode : uint8_t { MODE_IDLE = 0, MODE_BUSY = 1, MODE_CHARGING = 2, MODE_ERROR = 3, MODE_ESTOP = 4 };
enum TaskType : uint8_t { TYPE_DELIVERY = 0, TYPE_CHARGE = 1, TYPE_RETURN = 2, TYPE_COLLECT = 3 };
enum TaskState : uint8_t { STATE_PENDING = 0, STATE_IN_PROGRESS = 1, STATE_COMPLETED = 2, STATE_FAILED = 3 };

struct Inputs
{
  bool have_state = false;     // /fleet/robot_states를 한 번이라도 받았나
  uint8_t mode = MODE_IDLE;
  double battery = -1.0;       // %
  std::string current_task_id;
  // 지금 작업 (current_task_id와 같은 작업의 마지막 task_status)
  bool have_task = false;      // 작업 내용(종류·스테이션)을 아나
  uint8_t task_type = TYPE_DELIVERY;
  std::string pickup, dropoff;
  bool have_status = false;
  uint8_t task_state = STATE_PENDING;
  std::string phase;
  std::string prev_phase;      // 같은 작업에서 바로 앞 단계 (docking이 받는 쪽인지 주는 쪽인지 가른다)
  uint16_t error_code = 0;     // 마지막 task_status의 error.code (IN_PROGRESS인데 0이 아니면 사람 손을 너무 오래 기다림)
  // 멈춘 까닭 (StopReason.reason, detail)
  std::string stop_reason, stop_detail;
  bool yield_active = false;   // WAIT_GUEST가 yield_on_s 넘게 이어졌거나, 풀린 뒤 yield_hold_s 안
};

struct Display
{
  std::string state = "idle";
  std::string dest;            // 스테이션 이름 (목적지 칸). 비면 칸 없음
  int battery_cell = -1;       // 배터리 칸 % (battery_step 단위). -1이면 칸 없음
  bool operator==(const Display & o) const
  {
    return state == o.state && dest == o.dest && battery_cell == o.battery_cell;
  }
  bool operator!=(const Display & o) const { return !(*this == o); }
};

inline int battery_cell(double pct, int step)
{
  if (pct < 0.0 || step <= 0)
    return -1;
  const int v = static_cast<int>(std::lround(std::clamp(pct, 0.0, 100.0) / step)) * step;
  return std::clamp(v, 0, 100);
}

inline bool starts_with(const std::string & s, const std::string & p)
{
  return s.size() >= p.size() && s.compare(0, p.size(), p) == 0;
}

// 이동 단계 (사람 앞 기다림을 띄워도 되는 단계)
inline bool moving_phase(const std::string & phase)
{
  return phase.empty() || phase == "move_to_pickup" || phase == "move_to_dropoff" || phase == "docking";
}

// 배달·회수의 docking(정차 자리 맞추기)은 앞 이동 단계로 본다: 받으러 가다 맞추면 아직 받으러 가는 중, 주러 가다 맞추면 주러 가는 중
// (12/5 재생 확인: stall_3 앞 docking 1 s 동안 '배달 중 → 15번 테이블'이 떴다)
inline std::string task_phase(const std::string & phase, const std::string & prev_phase)
{
  if (phase != "docking")
    return phase;
  return (prev_phase == "move_to_dropoff" || prev_phase == "loading") ? "move_to_dropoff" : "move_to_pickup";
}

inline Display decide(const Inputs & in, int battery_step = 5)
{
  Display d;
  const int batt = battery_cell(in.battery, battery_step);
  if (!in.have_state)
    return d;  // 관제 소식이 아직 없으면 대기 중
  // 1) 사람이 와야 하는 것이 가장 먼저 (빨강)
  if (in.mode == MODE_ESTOP || in.mode == MODE_ERROR) {
    d.state = "stopped";
    return d;
  }
  if (in.stop_reason == "BLOCKED") {
    d.state = "stuck";
    return d;
  }
  if (in.stop_reason == "WAIT_GUEST" && starts_with(in.stop_detail, "직원 호출")) {
    d.state = "staff_call";
    return d;
  }
  // 싣기·내리기에서 사람 신호를 너무 오래 기다림 (handoff_confirm: IN_PROGRESS + TASK_TIMEOUT → 관제 직원 호출, 로봇은 계속 기다림)
  if (in.have_status && in.task_state == STATE_IN_PROGRESS && in.error_code != 0 &&
      (in.phase == "loading" || in.phase == "unloading")) {
    d.state = "staff_call";
    return d;
  }
  // 2) 충전
  const bool active = in.have_status && !in.current_task_id.empty() &&
    (in.task_state == STATE_PENDING || in.task_state == STATE_IN_PROGRESS);
  if (in.mode == MODE_CHARGING || (active && in.phase == "charging")) {
    d.state = "charging";
    d.battery_cell = batt;
    return d;
  }
  if (!active || !in.have_task) {
    // 작업 없음. 작업은 있는데 내용을 모르면(관제 재시작 등) 글 없이 가는 중만
    if (active)
      d.state = in.phase == "loading" ? "load_food" : in.phase == "unloading" ? "unload_food" : "deliver";
    return d;
  }
  // 3) 사람 앞 기다림 (가는 중에만, 노랑)
  if (in.yield_active && moving_phase(in.phase)) {
    d.state = "yield";
    return d;
  }
  // 4) 작업 단계
  const bool collect = in.task_type == TYPE_COLLECT;
  const std::string ph = task_phase(in.phase, in.prev_phase);
  switch (in.task_type) {
    case TYPE_DELIVERY:
    case TYPE_COLLECT:
      if (ph.empty() || ph == "move_to_pickup") {
        d.state = collect ? "go_collect" : "go_pickup";
        d.dest = in.pickup;
      } else if (ph == "loading") {
        d.state = collect ? "load_dishes" : "load_food";
        d.dest = in.pickup;
      } else if (ph == "move_to_dropoff") {
        d.state = collect ? "go_return" : "deliver";
        d.dest = in.dropoff;
      } else if (ph == "unloading") {
        d.state = collect ? "unload_dishes" : "unload_food";
        d.dest = in.dropoff;
      } else {
        d.state = collect ? "go_return" : "deliver";
        d.dest = in.dropoff;
      }
      break;
    case TYPE_CHARGE:
      d.state = in.phase == "docking" ? "docking" : "go_charge";
      d.battery_cell = batt;
      break;
    case TYPE_RETURN:
    default:
      d.state = "go_wait";
      break;
  }
  return d;
}

// 사람 앞 기다림 거르기: WAIT_GUEST가 on_s 넘게 이어지면 켜고, 풀린 뒤 hold_s 동안 남긴다
class YieldFilter
{
public:
  YieldFilter(double on_s = 1.0, double hold_s = 2.0) : on_s_(on_s), hold_s_(hold_s) {}
  bool update(bool waiting_guest, double t)
  {
    if (waiting_guest) {
      if (since_ < 0.0)
        since_ = t;
      if (t - since_ >= on_s_)
        active_until_ = t + hold_s_;
    } else {
      since_ = -1.0;
    }
    return t <= active_until_;
  }

private:
  double on_s_, hold_s_;
  double since_ = -1.0;
  double active_until_ = -1e9;
};

}  // namespace status
}  // namespace amr_gazebo
