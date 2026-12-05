// 로봇 1대의 작업 수행 노드: Fleet 서버와 메시지를 주고받고 BT(task_cycle.xml)를 돌린다.
//
// 서버 → 로봇: <prefix>/task_assignments, <prefix>/heartbeat
//   prefix = server_topic_prefix. 기본 /fleet (서버 원본), 장애 주입기를 거치면 fleet (→ /<ns>/fleet/...)
// 로봇 → 서버: /fleet/task_assignment_acks, /fleet/task_status, /fleet/robot_states
// 로봇 안: navigate_to_pose (Nav2, use_nav2), docking/dock (Dock.action, use_docking) 액션 클라이언트.
//   zone_client/state (#137)·kidnap_recovery/state (#79)를 구독해 MoveTo가 멈추고 다시 보낸다
//
// 수신 규칙은 TaskAssignment.msg 주석과 amr_fleet_manager 가짜 로봇(robot_sim.AssignmentFilter)을 따른다.

#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "amr_bt/assignment_filter.hpp"
#include "amr_bt/battery.hpp"
#include "amr_bt/bt_nodes.hpp"
#include "amr_bt/handoff_signal.hpp"
#include "amr_bt/process_finder.hpp"
#include "amr_bt/task_context.hpp"
#include "amr_msgs/action/dock.hpp"
#include "amr_msgs/msg/error_info.hpp"
#include "amr_msgs/msg/fleet_heartbeat.hpp"
#include "amr_msgs/msg/robot_state.hpp"
#include "amr_msgs/msg/task_assignment.hpp"
#include "amr_msgs/msg/task_assignment_ack.hpp"
#include "amr_msgs/msg/task_status.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/loggers/bt_zmq_publisher.h"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace amr_bt
{

using amr_msgs::msg::ErrorInfo;
using amr_msgs::msg::FleetHeartbeat;
using amr_msgs::msg::RobotState;
using amr_msgs::msg::TaskAssignment;
using amr_msgs::msg::TaskAssignmentAck;
using amr_msgs::msg::TaskStatus;
using DockAction = amr_msgs::action::Dock;
using NavigateToPose = nav2_msgs::action::NavigateToPose;

// 액션 클라이언트를 TaskContext의 ActionPort(start·poll·cancel)로 감싼다.
// - start: 이전 목표를 취소하고 새 목표를 보낸다. 서버가 아직 없으면 server_wait_s까지 poll마다 다시 본다
// - 수락·결과 콜백은 목표 번호(gen)가 지금 것일 때만 반영한다. 버린 옛 목표가 늦게 수락되면 바로 취소한다
template<typename ActionT>
class ActionClientPort
{
public:
  using Goal = typename ActionT::Goal;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using ToStatus = std::function<ActionStatus(const typename GoalHandle::WrappedResult &)>;

  // progress_timeout_s > 0: 보낸 목표에 수락·피드백·결과가 이 시간(노드 시계) 넘게 하나도 안 오면 서버가 멈춘 것으로 본다
  // (아래 check_server_alive). 피드백을 촘촘히 내는 서버(Nav2 navigate_to_pose: BT 한 바퀴마다)에만 켠다. 0이면 끔
  ActionClientPort(
    rclcpp::Node * node, const std::string & name, double server_wait_s, ToStatus to_status,
    double progress_timeout_s = 0.0)
  : node_(node), name_(name), server_wait_s_(server_wait_s), to_status_(std::move(to_status)),
    progress_timeout_s_(progress_timeout_s),
    client_(rclcpp_action::create_client<ActionT>(node, name)) {}

  // 응답 없음으로 끝난 마지막 시각(노드 시계 s). 없으면 음수. 그 뒤 서버가 응답하면(수락·피드백·결과) 지운다
  double unresponsive_at() const {return unresponsive_at_;}
  // 응답이 오지 않은 채 잇따른 응답 없음 수 (응답이 오면 0). 관제 쉬는 시간을 늘리는 데 쓴다 (12/4 23:35 v2a: 60 s마다 풀려
  // 굳은 로봇이 또 일을 받았다)
  int fault_streak() const {return fault_streak_;}
  bool seen_ready() const {return seen_ready_;}
  // 서버 프로세스를 끊어 다시 띄우게 했다 (amr_bt nav_kill_on_hang_n). 잇따름을 1로 되돌려 쉬는 시간을 처음 값(새 Nav2가
  // 뜰 시간)부터 다시 재고, 바로 다시 보내지 않게 응답 없음 시각을 지금으로 둔다
  void note_restarted()
  {
    unresponsive_at_ = node_->now().seconds();
    fault_streak_ = 1;
    no_response_count_ = 0;
  }
  // 서버가 그래프에 보이면 "한 번 보였다"로 적는다. 목표를 한 번도 안 보낸 채 굳은 로봇(12/4 v2a amr_05)도 그 뒤
  // "server not available"을 응답 없음으로 치게 한다
  void note_ready_if_visible()
  {
    if (!seen_ready_ && client_->action_server_is_ready()) {
      seen_ready_ = true;
    }
  }

  void start(const Goal & goal)
  {
    cancel();
    const double now = node_->now().seconds();
    if (unresponsive_at_ >= 0.0 && now - unresponsive_at_ < progress_timeout_s_) {
      // 방금 응답 없음으로 끝난 서버에 바로 다시 보내면(MoveTo 재시도) 같은 시간을 또 기다린다. 바로 실패로 돌려준다.
      // 그 뒤(작업 실패 → MODE_ERROR 쉬는 동안 nav_fault_hold_s)가 지나 다시 받은 작업은 그대로 보내 서버를 다시 본다
      status_.state = ActionStatus::kFailed;
      status_.code = ErrorInfo::NAV_TIMEOUT;
      status_.message = name_ + " server not responding";
      return;
    }
    pending_ = goal;
    wait_since_ = now;
    try_send();
  }

  ActionStatus poll()
  {
    if (pending_) {
      try_send();
    } else if (sent_ && status_.state == ActionStatus::kRunning) {
      check_server_alive();
    }
    return status_;
  }

  // 서버가 그래프에 보이나 (목표와 상관없이). 쉬는 로봇의 Nav2가 사라졌는지 보는 데 쓴다
  bool server_ready() const {return client_->action_server_is_ready();}

  void cancel()
  {
    ++gen_;
    sent_ = false;
    lost_since_ = -1.0;
    pending_.reset();
    if (handle_) {
      client_->async_cancel_goal(handle_);
      handle_.reset();
    }
    status_ = ActionStatus();
  }

private:
  void try_send()
  {
    if (!client_->action_server_is_ready()) {
      if (node_->now().seconds() - wait_since_ > server_wait_s_) {
        pending_.reset();
        status_.state = ActionStatus::kFailed;
        status_.message = name_ + " server not available";
        mark_down_if_seen();
      }
      return;
    }
    seen_ready_ = true;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
    const uint64_t gen = gen_;
    options.goal_response_callback = [this, gen](typename GoalHandle::SharedPtr handle) {
        if (gen != gen_) {
          if (handle) {
            client_->async_cancel_goal(handle);
          }
          return;
        }
        if (!handle) {
          status_.state = ActionStatus::kFailed;
          status_.message = name_ + " goal rejected";
          if (progress_timeout_s_ > 0.0 && seen_progress_) {
            // 한 번 일했던 서버가 거절 = 다시 뜬 Nav2가 활성화되지 못함(bt_navigator가 inactive면 목표를 거절한다) 등.
            // 그대로면 받는 일마다 바로 실패만 되풀이하고 아무도 안 끊는다(12/5 새 눈 검토) → 응답 없음으로 친다.
            // 기동 중(아직 한 번도 피드백·결과를 안 준 서버)의 거절은 Nav2가 켜지는 중이라 치지 않는다
            unresponsive_at_ = node_->now().seconds();
            ++fault_streak_;
            status_.code = ErrorInfo::NAV_TIMEOUT;
          }
          return;
        }
        handle_ = handle;
        // 수락만으로는 회복으로 치지 않는다: 목표는 받지만 BT가 돌지 않는 Nav2(피드백 없음)면 수락 때마다 잇따름이
        // 0으로 돌아가 쉬는 시간이 안 늘어난다 (12/4 23:40 새 눈 검토). 진행 시계만 새로 잰다. 피드백·결과가 와야 회복
        last_progress_ = node_->now().seconds();
      };
    options.feedback_callback = [this, gen](
      typename GoalHandle::SharedPtr, const std::shared_ptr<const typename ActionT::Feedback>) {
        if (gen == gen_) {
          mark_progress();
        }
      };
    options.result_callback = [this, gen](const typename GoalHandle::WrappedResult & result) {
        if (gen != gen_) {
          return;
        }
        handle_.reset();
        mark_progress();
        status_ = to_status_(result);
      };
    client_->async_send_goal(*pending_, options);
    pending_.reset();
    sent_ = true;
    lost_since_ = -1.0;
    last_progress_ = node_->now().seconds();
  }

  // 한 번 보였던 서버가 server_wait_s 넘게 안 보임 = 굳어서 그래프에서 빠짐(12/4 21:56 sigstop_r1 amr_05: 쉬다 굳은 뒤 받은
  // 일이 "server not available"로만 끝나 MODE_ERROR가 안 돼 관제가 또 맡겼다). 진행 감시가 켜져 있을 때만 응답 없음으로 친다.
  // 기동 직후(한 번도 안 보임)는 Nav2가 아직 안 뜬 것이라 치지 않는다
  void mark_down_if_seen()
  {
    if (progress_timeout_s_ > 0.0 && seen_ready_) {
      unresponsive_at_ = node_->now().seconds();
      ++fault_streak_;
      status_.code = ErrorInfo::NAV_TIMEOUT;
    }
  }

  void mark_progress()
  {
    seen_progress_ = true;
    last_progress_ = node_->now().seconds();
    unresponsive_at_ = -1.0;
    no_response_count_ = 0;
    fault_streak_ = 0;
  }

  // 보낸 목표를 수행하던 서버가 사라짐: 서버 프로세스가 죽으면(Nav2 bt_navigator·도킹 서버) 수락·결과 콜백이 영영 오지
  // 않아, 전에는 작업 전체 시간 상한(task_timeout_s 1800 s)까지 "진행 중"으로 섰다 (12/3 생존 감시 점검). 서버가 그래프에서
  // server_wait_s 넘게 안 보이면 실패로 끝내 작업을 FAILED로 보고하게 한다 (서버가 큐로 되돌려 다시 맡긴다). 그사이 바퀴는
  // 안전 노드가 입력 끊김으로 세운다 (cmd_timeout). 서버가 다시 뜨면(launch respawn) 다음 목표는 그대로 보낼 수 있다
  //
  // 서버 프로세스가 죽지 않고 굳으면(12/4 시연 판 amr_05 nav2_container: 모든 Nav2 로그가 끊기고 CPU 0.04 코어) DDS는
  // 한동안 살아 있어 그래프에는 서버가 보인다. 그래서 위 검사로는 시뮬 45 s 넘게 "진행 중"으로 섰고, 관제는 그동안 이 로봇에
  // 일을 맡기고 다른 로봇을 비키게 했다. progress_timeout_s가 켜져 있으면 수락·피드백·결과가 그만큼 안 올 때도 실패로 끝낸다
  void check_server_alive()
  {
    const double now = node_->now().seconds();
    if (progress_timeout_s_ > 0.0 && now - last_progress_ > progress_timeout_s_) {
      // 수락 뒤 피드백이 끊김 = 굳음, 바로 응답 없음으로 친다. 수락 전 = 디스커버리 경합으로 첫 목표가 사라졌을 수 있다
      // (그래프에 보여도 목표 요청 reader가 아직 안 붙음). 그래서 수락 전 응답 없음은 두 번 잇따라야 친다
      // (한 번이면 MoveTo 재시도가 다시 보낸다)
      const bool accepted = static_cast<bool>(handle_);
      ++no_response_count_;
      ++gen_;
      if (handle_) {
        client_->async_cancel_goal(handle_);
        handle_.reset();
      }
      sent_ = false;
      lost_since_ = -1.0;
      if (accepted || no_response_count_ >= 2) {
        unresponsive_at_ = now;
        ++fault_streak_;
      }
      status_.state = ActionStatus::kFailed;
      status_.code = ErrorInfo::NAV_TIMEOUT;
      status_.message = name_ + " server not responding (no feedback for " +
        std::to_string(static_cast<int>(now - last_progress_)) + " s)";
      return;
    }
    if (client_->action_server_is_ready()) {
      seen_ready_ = true;
      lost_since_ = -1.0;
      return;
    }
    if (lost_since_ < 0.0) {
      lost_since_ = now;
      return;
    }
    if (now - lost_since_ > server_wait_s_) {
      ++gen_;              // 늦게 오는 옛 목표의 콜백은 버린다
      handle_.reset();
      sent_ = false;
      lost_since_ = -1.0;
      status_.state = ActionStatus::kFailed;
      status_.message = name_ + " server lost during goal";
      mark_down_if_seen();
    }
  }

  rclcpp::Node * node_;
  std::string name_;
  double server_wait_s_;
  ToStatus to_status_;
  double progress_timeout_s_;
  double last_progress_ = 0.0;
  double unresponsive_at_ = -1.0;
  int no_response_count_ = 0;   // 응답 없음으로 끝난 목표가 잇따른 수 (응답이 오면 0)
  int fault_streak_ = 0;        // 응답 없음으로 친 횟수, 응답이 오면 0
  typename rclcpp_action::Client<ActionT>::SharedPtr client_;
  typename GoalHandle::SharedPtr handle_;
  std::optional<Goal> pending_;
  double wait_since_ = 0.0;
  // 목표를 보냈고 아직 결과가 없다 / 서버가 그래프에서 처음 안 보인 시각 (음수면 보임)
  bool sent_ = false;
  bool seen_ready_ = false;     // 서버가 한 번이라도 보였나 (기동 전 "없음"과 굳어 빠진 "없음"을 가른다)
  bool seen_progress_ = false;  // 서버가 피드백·결과를 한 번이라도 줬나 (기동 중 거절과 일하던 서버의 거절을 가른다)
  double lost_since_ = -1.0;
  uint64_t gen_ = 0;
  ActionStatus status_;
};

class AmrBtNode : public rclcpp::Node
{
public:
  AmrBtNode()
  : rclcpp::Node("amr_bt")
  {
    // 비우면 네임스페이스(/amr_01 → amr_01)를 쓴다. config yaml의 ""가 기본값을 덮어쓰므로 빈 값을 따로 처리한다
    robot_id_ = declare_parameter<std::string>("robot_id", "");
    if (robot_id_.empty()) {
      const std::string ns = get_namespace();
      robot_id_ = ns.substr(ns.find_last_of('/') + 1);
    }
    if (robot_id_.empty()) {
      throw std::invalid_argument("robot_id가 비었다: 네임스페이스(예: amr_01)로 띄우거나 robot_id를 준다");
    }
    const auto prefix = declare_parameter<std::string>("server_topic_prefix", "/fleet");
    const auto tree_file = declare_parameter<std::string>(
      "tree_file",
      ament_index_cpp::get_package_share_directory("amr_bt") + "/behavior_trees/task_cycle.xml");
    const double tick_hz = declare_parameter<double>("tick_hz", 10.0);
    const double state_rate_hz = declare_parameter<double>("state_rate_hz", 2.0);
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "");
    if (base_frame_.empty()) {
      base_frame_ = robot_id_ + "/base_footprint";
    }
    // 이동 거리(distance_traveled·배터리)는 odom 기준으로 잰다. map 기준이면 AMCL 보정·kidnap 순간 이동만큼
    // 부풀어서다 (#141 하연 리뷰). odom → base_footprint는 연속이다 (EKF 로컬)
    odom_frame_ = declare_parameter<std::string>("odom_frame", "");
    if (odom_frame_.empty()) {
      odom_frame_ = robot_id_ + "/odom";
    }
    BatteryConfig battery;
    battery.initial_percent = declare_parameter<double>("battery.initial_percent", 100.0);
    battery.move_per_m = declare_parameter<double>("battery.move_per_m", 0.05);
    battery.idle_per_s = declare_parameter<double>("battery.idle_per_s", 0.002);
    battery.charge_per_s = declare_parameter<double>("battery.charge_per_s", 0.5);
    battery_ = Battery(battery);
    // 이보다 낮으면 충전이 아닌 작업을 ASSIGN_BATTERY_LOW로 거부한다 (서버 min_battery_percent 20 %보다 낮게)
    reject_below_percent_ = declare_parameter<double>("battery.reject_below_percent", 10.0);
    task_log_file_ = declare_parameter<std::string>("task_log_file", "");

    ctx_ = std::make_shared<TaskContext>();
    ctx_->now = [this]() {return now().seconds();};
    ctx_->report = [this](uint8_t state, const std::string & phase, const ErrorInfo & error,
        bool end) {publish_status(state, phase, error, end);};
    ctx_->dwell_s = declare_parameter<double>("dwell_s", 2.0);
    // 사람과 주고받기 (TaskContext 설명). 끄면 구독도 만들지 않는다 (지금과 같다)
    ctx_->handoff_confirm = declare_parameter<bool>("handoff_confirm", false);
    ctx_->handoff_timeout_s = declare_parameter<double>("handoff_timeout_s", 60.0);
    ctx_->handoff_leave_s = declare_parameter<double>("handoff_leave_s", 2.0);
    ctx_->nav_timeout_s = declare_parameter<double>("nav_timeout_s", 300.0);
    ctx_->nav_retries = static_cast<int>(declare_parameter<int64_t>("nav_retries", 2));
    ctx_->pause_timeout_s = declare_parameter<double>("pause_timeout_s", 60.0);
    ctx_->kidnap_pause_timeout_s = declare_parameter<double>("kidnap_pause_timeout_s", 120.0);
    ctx_->task_timeout_s = declare_parameter<double>("task_timeout_s", 1800.0);
    ctx_->resume_hold_s = declare_parameter<double>("resume_hold_s", 0.3);
    kidnap_stale_s_ = declare_parameter<double>("kidnap_state_stale_s", 5.0);
    // 0이면 끔 (쉬는 중 주기 감시는 시험 없음 → amr_bt.yaml도 0. 일 받을 때 사라짐은 ActionClientPort::mark_down_if_seen, 12/4)
    nav_down_s_ = declare_parameter<double>("nav_down_s", 0.0);
    ctx_->charge_target = declare_parameter<double>("battery.charge_target_percent", 100.0);
    ctx_->charge_timeout_s = declare_parameter<double>("battery.charge_timeout_s", 600.0);
    ctx_->battery_percent = battery_.percent();
    setup_actions();

    BT::BehaviorTreeFactory factory;
    register_nodes(factory, ctx_);
    tree_ = factory.createTreeFromFile(tree_file);
    // Groot 실시간 모니터링 (ZMQ). 로봇마다 다른 포트를 준다 (publisher = groot_port, server = groot_port + 1)
    const int groot_port = static_cast<int>(declare_parameter<int64_t>("groot_port", 0));
    if (groot_port > 0) {
      groot_ = std::make_unique<BT::PublisherZMQ>(tree_, 25, groot_port, groot_port + 1);
      RCLCPP_INFO(get_logger(), "Groot 모니터링: 포트 %d/%d", groot_port, groot_port + 1);
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // 이 노드에 구독을 붙이고 별도 스레드를 띄우지 않는다 (기본값은 내부 노드 + 스레드를 하나 더 만든다)
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    // TODO(하연, api.md 6절): QoS 기본값이 정해지면 맞춘다. 지금은 Fleet 서버와 같은 RELIABLE depth 10
    const auto qos = rclcpp::QoS(10).reliable();
    ack_pub_ = create_publisher<TaskAssignmentAck>("/fleet/task_assignment_acks", qos);
    status_pub_ = create_publisher<TaskStatus>("/fleet/task_status", qos);
    state_pub_ = create_publisher<RobotState>("/fleet/robot_states", qos);
    assignment_sub_ = create_subscription<TaskAssignment>(
      prefix + "/task_assignments", qos,
      [this](const TaskAssignment & msg) {on_assignment(msg);});
    heartbeat_sub_ = create_subscription<FleetHeartbeat>(
      prefix + "/heartbeat", qos,
      [this](const FleetHeartbeat & msg) {
        if (filter_.on_heartbeat(msg.epoch)) {
          RCLCPP_INFO(get_logger(), "서버 재시작 감지 (epoch=%u), 명령 번호 기준 초기화", msg.epoch);
        }
      });
    // 로봇 안 상태 토픽 (네임스페이스 안 상대 이름). 내는 노드가 없으면 기본값(진행)을 그대로 둔다
    zone_state_sub_ = create_subscription<std_msgs::msg::String>(
      "zone_client/state", 10,
      [this](const std_msgs::msg::String & msg) {
        on_state("zone_client", ctx_->zone_state, msg.data);
      });
    kidnap_state_sub_ = create_subscription<std_msgs::msg::String>(
      "kidnap_recovery/state", 10,
      [this](const std_msgs::msg::String & msg) {
        kidnap_stamp_ = now();
        on_state("kidnap_recovery", ctx_->kidnap_state, msg.data);
      });

    if (ctx_->handoff_confirm) {
      // 사람 신호는 관제 서버를 거치지 않으므로 장애 주입기 중계(prefix)가 아니라 원본 토픽을 듣는다
      handoff_sub_ = create_subscription<std_msgs::msg::String>(
        "/fleet/handoff_done", qos,
        [this](const std_msgs::msg::String & msg) {on_handoff(msg.data);});
    }
    RCLCPP_INFO(
      get_logger(), "사람과 주고받기: handoff_confirm=%s handoff_timeout_s=%.1f handoff_leave_s=%.1f",
      ctx_->handoff_confirm ? "true" : "false", ctx_->handoff_timeout_s, ctx_->handoff_leave_s);

    // 노드 시계 기준 (use_sim_time이면 시뮬레이션 시간)
    tick_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / tick_hz),
      [this]() {
        if (expire_task(tree_, *ctx_)) {
          RCLCPP_WARN(get_logger(), "작업 전체 시간 상한 %.0f s 초과 → FAILED(TASK_TIMEOUT)", ctx_->task_timeout_s);
        }
        tree_.tickRoot();
      });
    state_timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / state_rate_hz),
      [this]() {
        expire_kidnap_state();
        publish_state();
      });

    RCLCPP_INFO(
      get_logger(), "amr_bt %s 시작: 구독 %s/task_assignments, 트리 %s", robot_id_.c_str(),
      prefix.c_str(), tree_file.c_str());
  }

  ~AmrBtNode() override {tree_.haltTree();}

private:
  // use_nav2·use_docking이면 액션 클라이언트, 아니면 시간만 흘리는 자리채움 (1단계 하네스는 Nav2 없이 돈다)
  void setup_actions()
  {
    const bool use_nav2 = declare_parameter<bool>("use_nav2", false);
    const bool use_docking = declare_parameter<bool>("use_docking", false);
    const auto nav_action = declare_parameter<std::string>("nav_action", "navigate_to_pose");
    const auto dock_action = declare_parameter<std::string>("dock_action", "docking/dock");
    const double server_wait_s = declare_parameter<double>("server_wait_s", 10.0);
    // Nav2가 굳었는지: 보낸 목표에 수락·피드백·결과가 이 시간(s, 노드 시계) 넘게 안 오면 실패로 끝낸다. 0이면 끔 (ActionClientPort)
    const double nav_progress_timeout_s = declare_parameter<double>("nav_progress_timeout_s", 0.0);
    // 그렇게 끝난 뒤 이 시간(s) 동안 MODE_ERROR로 할당에서 빠진다. 지나면 다음 작업으로 서버를 다시 본다
    nav_fault_hold_s_ = declare_parameter<double>("nav_fault_hold_s", 60.0);
    nav_fault_hold_max_s_ = declare_parameter<double>("nav_fault_hold_max_s", 300.0);
    // 응답 없음이 응답 없이 이만큼 잇따르면 자기 Nav2 컨테이너 프로세스를 SIGKILL로 끊는다 → launch respawn이 다시 띄운다
    // (nav2.launch.py nav2_respawn). 0이면 끔
    nav_kill_on_hang_n_ = declare_parameter<int>("nav_kill_on_hang_n", 0);
    const double stub_move_s = declare_parameter<double>("stub_move_s", 5.0);
    const double stub_dock_s = declare_parameter<double>("stub_dock_s", 1.0);

    if (use_nav2) {
      nav_client_ = std::make_unique<ActionClientPort<NavigateToPose>>(
        this, nav_action, server_wait_s,
        [](const auto & result) {
          ActionStatus s;
          if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            s.state = ActionStatus::kSucceeded;
            return s;
          }
          // Humble NavigateToPose 결과에는 오류 코드가 없다. 경로를 못 찾았거나 제어·복구가 다 실패한 경우다
          s.state = ActionStatus::kFailed;
          s.code = ErrorInfo::NAV_NO_PATH;
          s.message = result.code == rclcpp_action::ResultCode::ABORTED ?
            "navigate_to_pose aborted" : "navigate_to_pose canceled";
          return s;
        }, nav_progress_timeout_s);
      ctx_->nav.start = [this](const geometry_msgs::msg::Pose & pose) {
          NavigateToPose::Goal goal;
          goal.pose.header.frame_id = global_frame_;
          goal.pose.header.stamp = now();
          goal.pose.pose = pose;
          nav_client_->start(goal);
        };
      ctx_->nav.poll = [this]() {
          const auto status = nav_client_->poll();
          kill_nav2_if_hung();
          return status;
        };
      ctx_->nav.cancel = [this]() {nav_client_->cancel();};
    } else {
      ctx_->nav = make_stub_port<geometry_msgs::msg::Pose>(ctx_->now, stub_move_s);
    }

    if (use_docking) {
      dock_client_ = std::make_unique<ActionClientPort<DockAction>>(
        this, dock_action, server_wait_s,
        [](const auto & result) {
          ActionStatus s;
          if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
            result.result->success)
          {
            s.state = ActionStatus::kSucceeded;
            return s;
          }
          s.state = ActionStatus::kFailed;
          if (result.result) {
            s.code = result.result->error_code;
            s.message = result.result->message;
          }
          if (s.code == ErrorInfo::NONE) {
            s.code = DockAction::Result::UNKNOWN;
          }
          return s;
        });
      ctx_->dock.start = [this](const std::string & station_id) {
          DockAction::Goal goal;
          goal.station_id = station_id;
          dock_client_->start(goal);
        };
      ctx_->dock.poll = [this]() {return dock_client_->poll();};
      ctx_->dock.cancel = [this]() {dock_client_->cancel();};
    } else {
      ctx_->dock = make_stub_port<std::string>(ctx_->now, stub_dock_s);
    }
    RCLCPP_INFO(
      get_logger(), "이동 %s, 도킹 %s", use_nav2 ? nav_action.c_str() : "자리채움",
      use_docking ? dock_action.c_str() : "자리채움");    // 판마다 켜졌는지 로그 한 줄로 확인한다 (12/4: 켜는 값이 안 실린 채 도는 판을 막기)
    RCLCPP_INFO(
      get_logger(), "Nav2 굳음 감시: nav_progress_timeout_s=%.1f nav_fault_hold_s=%.1f nav_fault_hold_max_s=%.1f nav_down_s=%.1f "
      "nav_kill_on_hang_n=%d (0 = 끔)",
      nav_progress_timeout_s, nav_fault_hold_s_, nav_fault_hold_max_s_, nav_down_s_, nav_kill_on_hang_n_);
  }

  // Nav2가 응답 없이 nav_kill_on_hang_n번 잇따라 응답 없음이면(굳음 감시가 친 것: 수락 뒤 피드백 끊김, 수락 없음 2번,
  // 한 번 보인 서버가 사라짐) 자기 네임스페이스의 nav2_container를 SIGKILL → launch respawn이 다시 띄우고 부품을 다시 싣는다.
  // 수락 뒤만 세지 않는 이유: 프로세스가 통째로 서면(12/4 시연 판 amr_05, 힙 깨짐 의심) 목표 수락조차 안 온다.
  // 일하던 서버의 목표 거절(다시 뜬 뒤 활성화 실패)도 센다.
  // 죽인 뒤에는 새로 N번이 쌓여야 또 죽인다 (다시 뜬 Nav2가 또 굳으면 그때). 응답이 한 번 오면 처음부터 센다
  void kill_nav2_if_hung()
  {
    const int streak = nav_client_->fault_streak();
    if (streak == 0) {
      faults_at_kill_ = 0;
      return;
    }
    if (nav_kill_on_hang_n_ <= 0 || streak - faults_at_kill_ < nav_kill_on_hang_n_) {
      return;
    }
    const auto args = nav2_container_args(get_namespace());
    const auto pids = find_processes_with_args("/proc", args, static_cast<int>(::getpid()));
    if (pids.empty()) {
      // 따로 뜬 노드(nav2_composition:=false)나 다른 컴퓨터의 Nav2: 끊을 프로세스가 없다. 쉬는 시간만 늘어난다
      faults_at_kill_ = streak;
      RCLCPP_WARN(
        get_logger(), "Nav2 응답 없음 %d번 잇따름 - 끊을 nav2_container(%s %s)를 못 찾음, 쉬기만 한다",
        streak, args[0].c_str(), args[1].c_str());
      return;
    }
    ++nav_kills_;
    faults_at_kill_ = streak;
    if (pids.size() > 1) {
      // 같은 프로세스 공간에 같은 이름 로봇이 둘(한 컨테이너에 판 둘 등): 어느 것이 내 것인지 모르니 남의 것을 끊지 않는다
      RCLCPP_WARN(
        get_logger(), "Nav2 응답 없음 %d번 잇따름 - nav2_container(%s)가 %zu개라 안 끊음, 쉬기만 한다",
        streak, args[1].c_str(), pids.size());
      return;
    }
    const int rc = ::kill(pids.front(), SIGKILL);
    RCLCPP_ERROR(
      get_logger(), "Nav2 응답 없음 %d번 잇따름 → nav2_container pid %d SIGKILL %s (이 로봇 %d번째, launch respawn이 다시 띄운다)",
      streak, pids.front(), rc == 0 ? "보냄" : "실패", nav_kills_);
    if (rc == 0) {
      // 끊지 못했으면(권한 등) 쉬는 시간은 그대로 두 배씩 늘린다
      nav_client_->note_restarted();
      faults_at_kill_ = nav_client_->fault_streak();
    }
  }

  // 작업을 받아도 움직일 수 없는 상태: 이유(오류 코드, 설명). 없으면 nullopt.
  // 받으면 MoveTo가 멈춘 채 기다리다 FAILED를 내고, 서버가 IDLE로 돌아온 로봇에 또 할당하는 것을 되풀이한다.
  // 그래서 이 동안은 RobotState.mode를 MODE_ERROR로 내고(서버는 MODE_IDLE에만 할당) 새 할당을 거부한다
  std::optional<std::pair<uint16_t, std::string>> unable_reason() const
  {
    if (ctx_->zone_state == "failed") {
      // zone_client가 후진 안전 한도로 멈춰 선 상태(#137). zone_client가 failed_release_s(60 s) 뒤 스스로 풀어
      // 상태가 failed에서 벗어나면 다시 받는다 (12/3 최종설계 U12, 전에는 사람이 확인할 때까지 무기한)
      return std::make_pair(ErrorInfo::TRAFFIC_BACKING_FAILED, std::string("zone_client failed, auto release pending"));
    }
    if (nav_client_ && nav_fault_hold_s_ > 0.0) {
      // Nav2가 응답 없음으로 작업을 끝냈다 (ActionClientPort progress_timeout_s). 그대로 IDLE을 내면 관제가 또 맡기고,
      // 대치 해소가 이 로봇을 비킬 수 있는 로봇으로 묶는다(12/4 시연 판: 굳은 amr_05에 할당 6번, 양보 지시 10번).
      // MODE_ERROR면 관제는 맡기지 않고 대치 묶음에서도 뺀다 (비킬 쪽 장애물로만 본다)
      const double at = nav_client_->unresponsive_at();
      if (at >= 0.0 && now().seconds() - at < fault_hold_s()) {
        return std::make_pair(ErrorInfo::NAV_TIMEOUT, std::string("navigate_to_pose not responding"));
      }
    }
    if (ctx_->kidnap_state == "failed") {
      // 위치 복구가 실패한 상태(#79). 복구 노드가 failed에서도 수렴하면 tracking으로 돌아오고 그때 다시 받는다.
      // 위치 잃음용 ErrorInfo 코드가 없어 MoveTo 멈춤 초과와 같은 NAV_TIMEOUT을 쓴다 (#148)
      return std::make_pair(ErrorInfo::LOCALIZATION_LOST, std::string("localization lost (kidnap_recovery failed)"));
    }
    if (nav_down_) {
      // 한 번 보였던 navigate_to_pose 서버가 nav_down_s 넘게 안 보임 (12/4 시연 판 amr_05: nav2_container가 죽지 않고
      // 통째로 멈춰 응답이 없었는데(서버가 그래프에서 사라졌는지는 미확인), IDLE로 돌아온 이 로봇에 작업을 6번 더 맡겨 매번 실패했다).
      // 서버가 다시 보이면(재시작·회복) 바로 다시 받는다. 전용 코드가 없어 NAV_TIMEOUT을 쓴다
      return std::make_pair(ErrorInfo::NAV_TIMEOUT, std::string("navigate_to_pose server not available (Nav2 down)"));
    }
    return std::nullopt;
  }

  void on_state(const char * source, std::string & slot, const std::string & value)
  {
    if (slot != value) {
      RCLCPP_INFO(get_logger(), "%s 상태 %s → %s", source, slot.c_str(), value.c_str());
      slot = value;
    }
  }

  // 복구 노드는 check_hz(2 Hz)마다 상태를 낸다. 노드가 죽거나 scan·odom이 끊겨 kidnap_state_stale_s 넘게
  // 안 오면 마지막 값(failed 등)을 버리고 기본값으로 돌린다. 안 그러면 MODE_ERROR·멈춤이 풀리지 않는다
  void expire_kidnap_state()
  {
    if (!kidnap_stamp_ || ctx_->kidnap_state == "tracking") {
      return;
    }
    const double age = (now() - *kidnap_stamp_).seconds();
    if (age > kidnap_stale_s_) {
      RCLCPP_WARN(
        get_logger(), "kidnap_recovery/state %.1f s 동안 안 옴, %s → tracking (기본값)",
        age, ctx_->kidnap_state.c_str());
      ctx_->kidnap_state = "tracking";
      kidnap_stamp_.reset();
    }
  }

  // 사람이 싣기·내리기를 끝냈다 (/fleet/handoff_done). 이 로봇 것만 남긴다. 지금 하는 작업이 아니어도 남긴다:
  // 실은 채 실패한 작업을 다시 받으면(#396) 이미 끝낸 내리기를 또 기다리지 않게
  void on_handoff(const std::string & data)
  {
    const auto s = parse_handoff(data);
    if (!s) {
      RCLCPP_WARN(get_logger(), "handoff_done을 못 읽음: %s", data.substr(0, 200).c_str());
      return;
    }
    if (s->robot_id != robot_id_) {
      return;
    }
    const bool current = ctx_->busy() && ctx_->task->task_id == s->task_id && ctx_->phase == s->phase;
    ctx_->note_handoff(s->task_id, s->phase, now().seconds());
    RCLCPP_INFO(
      get_logger(), "%s %s 끝 신호 (%s, %s)%s", s->task_id.c_str(), s->phase.c_str(),
      s->by.empty() ? "?" : s->by.c_str(), s->station.c_str(), current ? "" : " - 지금 그 단계가 아님, 남겨 둠");
  }

  void on_assignment(const TaskAssignment & msg)
  {
    if (msg.robot_id != robot_id_) {
      return;
    }
    AckReply reply;
    switch (filter_.classify(msg.assignment_id)) {
      case AssignmentKind::kStale:
        return;
      case AssignmentKind::kDuplicate:
        reply = *filter_.last_reply();
        break;
      case AssignmentKind::kNew:
        reply = handle(msg);
        filter_.record(msg.assignment_id, reply);
        break;
    }
    TaskAssignmentAck ack;
    ack.header.stamp = now();
    ack.robot_id = robot_id_;
    ack.assignment_id = msg.assignment_id;
    ack.assignment_stamp = msg.header.stamp;
    ack.result = reply.result;
    ack.error.code = reply.error_code;
    ack.error.message = reply.error_message;
    ack_pub_->publish(ack);
  }

  AckReply handle(const TaskAssignment & msg)
  {
    AckReply reply;
    reply.result = TaskAssignmentAck::RESULT_ACCEPTED;
    if (msg.action == TaskAssignment::ACTION_CANCEL) {
      // Ack보다 먼저 정리를 끝낸다 (FAILED 발행 → 작업 비움). 그래야 바로 뒤 새 할당을 ALREADY_BUSY로 거부하지 않는다.
      // 하던 작업이 아니면 이미 끝난 것이므로 그대로 수락한다. 가짜 로봇(fake_robot_node)과 같은 순서다.
      // FAILED에 ASSIGN_CANCELED를 붙여 서버가 다시 할당하지 않게 한다 (#107, 가짜 로봇과 같음)
      // 짐을 실은 배송은 끊지 않고 거절한다 (TaskContext::carrying, 가짜 로봇과 같음)
      if (ctx_->busy() && ctx_->task->task_id == msg.task.task_id && ctx_->carrying()) {
        reply.result = TaskAssignmentAck::RESULT_REJECTED;
        reply.error_code = ErrorInfo::ASSIGN_ALREADY_BUSY;
        reply.error_message = "cargo loaded (phase " + ctx_->phase + ")";
        RCLCPP_WARN(
          get_logger(), "작업 취소 거절: %s는 짐을 실었다 (%s)", msg.task.task_id.c_str(), ctx_->phase.c_str());
        return reply;
      }
      if (cancel_task(tree_, *ctx_, msg.task.task_id, canceled_error())) {
        RCLCPP_INFO(get_logger(), "작업 취소: %s", msg.task.task_id.c_str());
      }
      return reply;
    }
    if (battery_.percent() < reject_below_percent_ && msg.task.task_type != amr_msgs::msg::Task::TYPE_CHARGE) {
      reply.result = TaskAssignmentAck::RESULT_REJECTED;
      reply.error_code = ErrorInfo::ASSIGN_BATTERY_LOW;
      reply.error_message = "battery " + std::to_string(static_cast<int>(battery_.percent())) + " %";
      return reply;
    }
    if (const auto unable = unable_reason()) {
      reply.result = TaskAssignmentAck::RESULT_REJECTED;
      reply.error_code = unable->first;
      reply.error_message = unable->second;
      return reply;
    }
    if (ctx_->busy()) {
      reply.result = TaskAssignmentAck::RESULT_REJECTED;
      reply.error_code = ErrorInfo::ASSIGN_ALREADY_BUSY;
      reply.error_message = "busy with " + ctx_->task->task_id;
      return reply;
    }
    ctx_->assign(msg.task, msg.loaded);
    start_time_ = now();
    distance_ = 0.0;
    last_xy_.reset();
    publish_status(TaskStatus::STATE_PENDING, "", ErrorInfo(), false);
    RCLCPP_INFO(
      get_logger(), "작업 수락: %s (assignment_id=%u)%s", msg.task.task_id.c_str(),
      msg.assignment_id, ctx_->carrying() ? (msg.loaded ? " - 서버: 이미 실음, 픽업 건너뜀" : " - 실은 짐 그대로, 픽업 건너뜀") : "");
    return reply;
  }

  void publish_status(uint8_t state, const std::string & phase, const ErrorInfo & error, bool end)
  {
    if (!ctx_->task) {
      return;
    }
    TaskStatus msg;
    msg.header.stamp = now();
    msg.task_id = ctx_->task->task_id;
    msg.robot_id = robot_id_;
    msg.state = state;
    msg.phase = phase;
    msg.error = error;
    msg.start_time = start_time_;
    if (end) {
      msg.end_time = msg.header.stamp;
    }
    msg.distance_traveled = static_cast<float>(distance_);
    status_pub_->publish(msg);
    if (end) {
      write_task_log(msg);
    }
    if (state == TaskStatus::STATE_IN_PROGRESS && error.code != ErrorInfo::NONE) {
      // 진행 중 오류 = 사람 신호를 handoff_timeout_s 넘게 못 받음 → 직원 호출을 알리고 계속 기다린다 (Dwell)
      RCLCPP_WARN(
        get_logger(), "작업 %s %s 사람 신호 없음 → 직원 호출 알림 (code=%u): %s", msg.task_id.c_str(), phase.c_str(),
        error.code, error.message.c_str());
    }
    if (state == TaskStatus::STATE_FAILED) {
      RCLCPP_WARN(
        get_logger(), "작업 %s FAILED (%s, code=%u): %s", msg.task_id.c_str(), phase.c_str(),
        error.code, error.message.c_str());
    }
  }

  // 작업 로그 (명세: 시작·종료 시각, 이동 거리, 소요 시간, 결과를 분석 가능한 형태로). 파일을 주면 끝날 때 한 줄씩
  void write_task_log(const TaskStatus & msg)
  {
    if (task_log_file_.empty() || !ctx_->task) {
      return;
    }
    const bool fresh = !std::ifstream(task_log_file_).good();
    std::ofstream out(task_log_file_, std::ios::app);
    if (!out) {
      RCLCPP_WARN_ONCE(get_logger(), "작업 로그 파일을 열 수 없다: %s", task_log_file_.c_str());
      return;
    }
    if (fresh) {
      out << "robot_id,task_id,task_type,item_type,state,phase,error_code,error_message,"
        "start_s,end_s,duration_s,distance_m,battery_percent\n";
    }
    const double start = rclcpp::Time(msg.start_time).seconds();
    const double end = rclcpp::Time(msg.end_time).seconds();
    std::string message = msg.error.message;
    std::replace(message.begin(), message.end(), ',', ';');
    out << robot_id_ << ',' << msg.task_id << ',' << static_cast<int>(ctx_->task->task_type) << ','
        << static_cast<int>(ctx_->task->item_type) << ','
        << (msg.state == TaskStatus::STATE_COMPLETED ? "COMPLETED" : "FAILED") << ',' << msg.phase << ','
        << msg.error.code << ',' << message << ',' << std::fixed << start << ',' << end << ','
        << (end - start) << ',' << msg.distance_traveled << ',' << battery_.percent() << '\n';
  }

  // 쉬는 동안에도 Nav2 서버가 살아 있나 본다. 기동 중(아직 한 번도 안 보임)은 세지 않는다:
  // 기동 실패는 판 합격 기준(Nav2 5/5 active)이 따로 잡고, 여기서 세면 모든 로봇이 기동마다 MODE_ERROR를 낸다
  void update_nav_down()
  {
    if (nav_client_ && !nav_client_->seen_ready()) {
      nav_client_->note_ready_if_visible();
    }
    if (!nav_client_ || nav_down_s_ <= 0.0) {
      return;
    }
    const bool ready = nav_client_->server_ready();
    if (ready) {
      nav_seen_ready_ = true;
      nav_lost_since_.reset();
      if (nav_down_) {
        RCLCPP_INFO(get_logger(), "navigate_to_pose 서버 다시 보임, 작업 다시 받음");
      }
      nav_down_ = false;
      return;
    }
    if (!nav_seen_ready_) {
      return;
    }
    if (!nav_lost_since_) {
      nav_lost_since_ = now();
    }
    const double lost = (now() - *nav_lost_since_).seconds();
    if (!nav_down_ && lost > nav_down_s_) {
      nav_down_ = true;
      RCLCPP_WARN(get_logger(), "navigate_to_pose 서버 %.1f s 동안 안 보임: Nav2 멈춤으로 보고 할당에서 뺌", lost);
    }
  }

  void publish_state()
  {
    update_nav_down();
    RobotState msg;
    msg.header.stamp = now();
    double step = 0.0;   // 지난 주기 뒤 이동 거리 (배터리 모델)
    msg.header.frame_id = global_frame_;
    msg.robot_id = robot_id_;
    try {
      const auto t = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
      msg.pose.position.x = t.transform.translation.x;
      msg.pose.position.y = t.transform.translation.y;
      msg.pose.position.z = t.transform.translation.z;
      msg.pose.orientation = t.transform.rotation;
    } catch (const tf2::TransformException & e) {
      // 위치 추정(map → odom)이 아직 없으면 원점을 보낸다
      msg.pose.orientation.w = 1.0;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "%s → %s TF 없음, pose를 원점으로 보낸다: %s",
        global_frame_.c_str(), base_frame_.c_str(), e.what());
    }
    // TaskStatus.distance_traveled·배터리: 이 주기(state_rate_hz)마다 odom 위 이동 거리를 더한다
    try {
      const auto t = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
      const double x = t.transform.translation.x;
      const double y = t.transform.translation.y;
      if (last_xy_) {
        step = std::hypot(x - last_xy_->first, y - last_xy_->second);
        if (ctx_->busy()) {
          distance_ += step;
        }
      }
      last_xy_ = std::make_pair(x, y);
    } catch (const tf2::TransformException &) {
      // odom이 아직 없으면 이번 주기는 거리 0 (경고는 위 pose 쪽에서 낸다)
    }
    const double t = now().seconds();
    if (last_state_t_ > 0.0) {
      battery_.update(t - last_state_t_, step, ctx_->charging);
    }
    last_state_t_ = t;
    ctx_->battery_percent = battery_.percent();
    if (ctx_->charging) {
      msg.mode = RobotState::MODE_CHARGING;
      msg.current_task_id = ctx_->task ? ctx_->task->task_id : "";
    } else if (ctx_->busy()) {
      msg.mode = RobotState::MODE_BUSY;
      msg.current_task_id = ctx_->task->task_id;
      msg.item_type = ctx_->task->item_type;
    } else if (const auto unable = unable_reason()) {
      msg.mode = RobotState::MODE_ERROR;   // 서버는 MODE_IDLE에만 할당한다
      if (!error_since_) {
        error_since_ = now();
        RCLCPP_WARN(get_logger(), "MODE_ERROR 시작, 할당에서 빠짐: %s", unable->second.c_str());
      }
    } else {
      msg.mode = RobotState::MODE_IDLE;
    }
    // 할당에서 빠진 시간을 로그로 남긴다 (#166 리뷰: 복구가 맞는데 failed로 끝난 로봇이 얼마나 빠지는지)
    if (msg.mode != RobotState::MODE_ERROR && error_since_) {
      RCLCPP_INFO(
        get_logger(), "MODE_ERROR 해제 (%.1f s 동안 할당에서 빠짐)", (now() - *error_since_).seconds());
      error_since_.reset();
    }
    msg.battery_percent = static_cast<float>(battery_.percent());
    msg.last_assignment_id = filter_.last_id();
    state_pub_->publish(msg);
  }

  std::string robot_id_;
  std::string global_frame_;
  std::string base_frame_;
  std::string odom_frame_;
  Battery battery_;
  double reject_below_percent_ = 10.0;
  double last_state_t_ = 0.0;
  std::string task_log_file_;
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  double distance_ = 0.0;
  std::optional<std::pair<double, double>> last_xy_;
  double kidnap_stale_s_ = 5.0;
  std::optional<rclcpp::Time> kidnap_stamp_;   // kidnap_recovery/state 마지막 수신 시각
  std::optional<rclcpp::Time> error_since_;    // MODE_ERROR로 들어간 시각
  double nav_fault_hold_s_ = 60.0;             // Nav2 응답 없음 뒤 MODE_ERROR로 쉬는 시간 (첫 번째)
  double nav_fault_hold_max_s_ = 300.0;        // 잇따른 응답 없음마다 두 배로 늘리는 상한
  int nav_kill_on_hang_n_ = 0;                 // 응답 없음이 이만큼 잇따르면 nav2_container를 끊는다 (0 = 끔)
  int faults_at_kill_ = 0;                     // 마지막으로 끊었을 때의 잇따름 수 (그 뒤 새로 N번 쌓여야 또 끊는다)
  int nav_kills_ = 0;                          // 끊은 횟수 (로그용)

  // 응답 없음이 잇따르면 쉬는 시간을 두 배씩 늘린다 (60 → 120 → 240 → … 상한). 굳은 채인 로봇이 60 s마다 풀려 일을 받고
  // 그 일을 늦게 하던 것(12/4 v2a amr_01: 일반 작업 1건·비키기 지시 1건). 응답이 한 번 오면 처음으로 돌아간다
  double fault_hold_s() const
  {
    const int streak = std::max(1, nav_client_ ? nav_client_->fault_streak() : 1);
    double hold = nav_fault_hold_s_;
    for (int i = 1; i < streak && hold < nav_fault_hold_max_s_; ++i) {
      hold *= 2.0;
    }
    return std::min(hold, std::max(nav_fault_hold_s_, nav_fault_hold_max_s_));
  }
  double nav_down_s_ = 0.0;                    // 한 번 보였던 Nav2 서버가 이만큼 안 보이면 할당에서 뺀다
  bool nav_seen_ready_ = false;                // 기동 뒤 서버를 한 번이라도 봤나
  bool nav_down_ = false;
  std::optional<rclcpp::Time> nav_lost_since_;

  AssignmentFilter filter_;
  std::shared_ptr<TaskContext> ctx_;
  std::unique_ptr<ActionClientPort<NavigateToPose>> nav_client_;
  std::unique_ptr<ActionClientPort<DockAction>> dock_client_;
  BT::Tree tree_;
  std::unique_ptr<BT::PublisherZMQ> groot_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<TaskAssignmentAck>::SharedPtr ack_pub_;
  rclcpp::Publisher<TaskStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<RobotState>::SharedPtr state_pub_;
  rclcpp::Subscription<TaskAssignment>::SharedPtr assignment_sub_;
  rclcpp::Subscription<FleetHeartbeat>::SharedPtr heartbeat_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr zone_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr kidnap_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr handoff_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;
};

}  // namespace amr_bt

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<amr_bt::AmrBtNode>());
  rclcpp::shutdown();
  return 0;
}
