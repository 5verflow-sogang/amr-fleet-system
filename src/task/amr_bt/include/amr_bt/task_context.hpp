// BT 노드와 ROS 층(amr_bt_node)이 같이 보는 작업 상태.
// BT 노드는 rclcpp를 직접 쓰지 않고 이 구조체의 함수(now, report, nav, dock)만 부른다. 그래서 ROS 없이 테스트할 수 있다.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "amr_msgs/msg/error_info.hpp"
#include "amr_msgs/msg/task.hpp"
#include "geometry_msgs/msg/pose.hpp"

namespace amr_bt
{

// 액션 1건의 진행 상황. 실패면 code(ErrorInfo 대역)와 설명을 채운다
struct ActionStatus
{
  enum State {kRunning, kSucceeded, kFailed};
  State state = kRunning;
  uint16_t code = amr_msgs::msg::ErrorInfo::NONE;
  std::string message;
};

// 목표를 보내고(start) 진행을 묻고(poll) 취소한다(cancel). ROS 층은 액션 클라이언트로, 테스트는 가짜로 채운다.
// start는 이전 목표를 버리고 새로 보낸다. poll은 마지막 start의 결과만 돌려준다
template<typename Goal>
struct ActionPort
{
  std::function<void(const Goal &)> start;
  std::function<ActionStatus()> poll;
  std::function<void()> cancel;
};

// 시간만 흘려 흉내 내는 ActionPort (use_nav2·use_docking이 false일 때). seconds 뒤 성공
template<typename Goal>
ActionPort<Goal> make_stub_port(std::function<double()> now, double seconds)
{
  auto until = std::make_shared<std::optional<double>>();
  ActionPort<Goal> port;
  port.start = [now, seconds, until](const Goal &) {*until = now() + seconds;};
  port.poll = [now, until]() {
      ActionStatus s;
      if (until->has_value() && now() >= until->value()) {
        s.state = ActionStatus::kSucceeded;
      }
      return s;
    };
  port.cancel = [until]() {until->reset();};
  return port;
}

struct TaskContext
{
  // TaskStatus 발행: (state, phase, error, end). end면 end_time을 채우는 마지막 이벤트
  using ReportFn = std::function<void(
        uint8_t state, const std::string & phase, const amr_msgs::msg::ErrorInfo & error, bool end)>;

  // 노드 시계 [s] (use_sim_time이면 시뮬레이션 시간)
  std::function<double()> now;
  ReportFn report;

  // 이동(Nav2 navigate_to_pose, map 기준 자세)과 도킹(docking/dock, station_id)
  ActionPort<geometry_msgs::msg::Pose> nav;
  ActionPort<std::string> dock;

  // 싣기·내리기 시간 [s]. 명세상 도킹 뒤 가상 적재·하역 이벤트라 시간만 흘린다
  double dwell_s = 2.0;

  // ---- 사람과 주고받기 (handoff_confirm, 시연이야기_1205 계약_주고받기.md) ----
  // 끄면(기본) 싣기·내리기는 dwell_s만 흘린다 (지금과 같다). 켜면 loading·unloading에서 사람이 끝냈다는 신호
  // (/fleet/handoff_done, 이 로봇·이 작업·이 단계)를 기다리고, 받은 뒤 handoff_leave_s가 지나면 떠난다.
  // handoff_timeout_s(0이면 끔)를 넘기면 직원 호출을 한 번 알리고(TaskStatus IN_PROGRESS + TASK_TIMEOUT) 계속 기다린다:
  // 음식·그릇이 사람 손에 있는지 모르는 채 떠나지 않는다 (기다림은 실패가 아니다, 12/3 목표 문장). 직원이 끝내면
  // 직원이 같은 신호(by staff)를 낸다
  bool handoff_confirm = false;
  double handoff_timeout_s = 60.0;
  double handoff_leave_s = 2.0;
  // 받은 신호: "<task_id>/<phase>" → 받은 시각. 같은 작업을 다시 받아도(실은 채 실패 뒤 다시) 남긴다 - 사람이 이미
  // 끝낸 일을 또 기다리지 않게. 오래된 것은 note_handoff가 지운다
  std::map<std::string, double> handoff_done;
  static constexpr double kHandoffKeepS = 600.0;

  static std::string handoff_key(const std::string & task_id, const std::string & phase)
  {
    return task_id + "/" + phase;
  }

  void note_handoff(const std::string & task_id, const std::string & phase, double t)
  {
    for (auto it = handoff_done.begin(); it != handoff_done.end(); ) {
      it = (t - it->second > kHandoffKeepS) ? handoff_done.erase(it) : std::next(it);
    }
    handoff_done.emplace(handoff_key(task_id, phase), t);   // 두 번 눌러도 처음 시각
  }

  // ---- MoveTo 규칙 (amr_bt.yaml) ----
  double nav_timeout_s = 300.0;   // 멈춘 시간을 뺀 이동 시간 상한 → NAV_TIMEOUT
  int nav_retries = 2;            // Nav2가 실패(abort)하면 다시 보내는 횟수
  double pause_timeout_s = 60.0;  // 구역 때문에 한 번 멈춘 채 이만큼 지나면 실패 → TRAFFIC_LEASE_TIMEOUT
  // 위치 복구 때문에 한 번 멈춘 채 이만큼 지나면 실패 → LOCALIZATION_LOST. 복구 노드가 시도 1번에 최대 28 s
  // (정지 10 + 회전 15 + 확인 3), 3번이면 약 84 s라 구역보다 길게 둔다 (#178)
  double kidnap_pause_timeout_s = 120.0;
  // 작업 하나의 전체 시간 상한 [s] (0이면 끔) → TASK_TIMEOUT. 멈춤 상한은 멈출 때마다 다시 세고 이동 상한은
  // 멈춘 시간을 빼서, 구역 대기 59 s → 잠깐 진행을 되풀이하면 작업이 끝나지 않고 BUSY로 남는다 (BT 점검 이슈 2)
  double task_timeout_s = 1800.0;
  double task_since = 0.0;        // 지금 작업을 받은 시각 (assign)
  double resume_hold_s = 0.3;     // 진행 상태가 이만큼 이어져야 다시 보낸다 (한 틱짜리 idle 걸러냄)

  // ---- 가상 배터리 (amr_bt_node가 battery.hpp 모델로 채운다) ----
  double battery_percent = 100.0;
  bool charging = false;          // Charge 노드가 켠다. 켜져 있으면 배터리가 찬다 (RobotState MODE_CHARGING)
  double charge_target = 100.0;   // 이만큼 차면 충전 작업 COMPLETED [%]
  double charge_timeout_s = 600.0;

  // ---- 다른 노드가 내는 상태 (amr_bt_node가 구독해 채운다). 아무도 안 내면 기본값 = 진행 ----
  std::string zone_state = "idle";        // zone_client/state (#137)
  std::string kidnap_state = "tracking";  // kidnap_recovery/state (#79)

  // ---- 작업 상태 ----
  std::optional<amr_msgs::msg::Task> task;   // 수락한 작업. 없으면 IDLE
  amr_msgs::msg::ErrorInfo failure;          // FAILED로 끝낼 때 보낼 원인 (코드 + 설명)
  std::string phase;                         // 지금 단계 (TaskStatus.phase)
  bool loaded = false;                       // 이 작업에서 짐 싣기(phase loading)를 시작했는지 (ReportPhase가 켠다)
  // 짐을 실은 뒤 실패한 배송의 task_id: 짐이 아직 로봇에 있다. 같은 작업이 다시 오면 픽업을 건너뛰고 목적지부터 간다
  // (needs_pickup). 전에는 재시도가 픽업부터 다시 해, 이미 실은 음식을 두고 매장에 또 갔다. 다른 작업을 받거나
  // 그 작업을 끝내면 지운다
  std::string held_cargo;

  bool busy() const {return task.has_value();}

  // 픽업 → 목적지 흐름인지 (DELIVERY, 빈 그릇 회수 COLLECT). 트리의 IsDelivery가 쓴다
  bool is_delivery() const
  {
    return task.has_value() &&
           (task->task_type == amr_msgs::msg::Task::TYPE_DELIVERY ||
           task->task_type == amr_msgs::msg::Task::TYPE_COLLECT);
  }

  // 짐을 실은 배송인지. 이때는 서버 취소(ACTION_CANCEL)를 거절하고 끝까지 간다: 취소가 늦게 닿은 배터리 부족
  // 인터럽트(픽업 전에만 끊는다)가 실은 짐을 버리지 않게 한다 (#336 리뷰). 픽업 도킹까지는 취소를 받는다
  bool carrying() const {return is_delivery() && loaded;}

  // 픽업하러 가야 하는지. 짐을 실은 채 실패했던 작업을 다시 받았으면(assign이 loaded를 켠다) 건너뛴다.
  // 트리의 NeedsPickup이 쓴다
  bool needs_pickup() const {return is_delivery() && !loaded;}

  // server_loaded: 서버 장부상 이 로봇이 이 작업의 짐을 이미 실었다 (TaskAssignment.loaded, 12/5). amr_bt가 다시 뜨면
  // held_cargo가 사라지므로, 그 뒤 같은 작업을 다시 받아도 픽업(주방)에 또 가서 음식이 두 번 나가지 않게 서버 기억을 믿는다
  void assign(const amr_msgs::msg::Task & t, bool server_loaded = false)
  {
    task = t;
    // 실은 채 실패했던 그 작업이면 실은 상태로 시작한다 (취소도 처음부터 거절한다, carrying)
    loaded = is_delivery() && ((!held_cargo.empty() && held_cargo == t.task_id) || server_loaded);
    held_cargo.clear();
    task_since = now ? now() : 0.0;
    failure = amr_msgs::msg::ErrorInfo();
    phase.clear();
  }

  // 동작 노드가 실패 원인을 남긴다. 그 노드가 FAILURE를 돌려주면 FailTask가 이 값으로 FAILED를 보낸다.
  // code는 ErrorInfo 대역 (200 주행 / 300 교통 / 900 도킹 …). 하네스가 코드로 실패 원인을 나눈다
  void fail(uint16_t code, const std::string & message)
  {
    failure.code = code;
    failure.message = message;
  }

  // completed: 작업을 끝까지 했는지 (내리기까지). 아니면(실패·시간 초과·취소) 실은 짐은 그대로 로봇에 있다
  void clear(bool completed = false)
  {
    held_cargo = (!completed && carrying()) ? task->task_id : std::string();
    task.reset();
    phase.clear();
    loaded = false;
  }
};

}  // namespace amr_bt
