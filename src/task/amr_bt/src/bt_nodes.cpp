#include "amr_bt/bt_nodes.hpp"

#include <algorithm>

#include "amr_bt/check_battery.hpp"
#include "amr_msgs/action/dock.hpp"
#include "amr_msgs/msg/task_status.hpp"

namespace amr_bt
{

using amr_msgs::msg::ErrorInfo;
using amr_msgs::msg::TaskStatus;
using DockResult = amr_msgs::action::Dock::Result;

namespace
{

// MoveTo·Dock의 goal/station 포트 값 ("pickup" 또는 "dropoff")
std::string station_port(const BT::TreeNode & node, const char * port)
{
  auto value = node.getInput<std::string>(port);
  if (!value || (value.value() != "pickup" && value.value() != "dropoff")) {
    throw BT::RuntimeError(node.name(), ": ", port, " 포트는 pickup 또는 dropoff");
  }
  return value.value();
}

// 작업의 스테이션 이름 (which: pickup·dropoff)
const std::string & station_id(const TaskContext & ctx, const std::string & which)
{
  return which == "pickup" ? ctx.task->pickup_station_id : ctx.task->dropoff_station_id;
}

}  // namespace

WaitForTask::WaitForTask(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus WaitForTask::onStart() {return onRunning();}

BT::NodeStatus WaitForTask::onRunning()
{
  return ctx_->busy() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

IsDelivery::IsDelivery(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus IsDelivery::tick()
{
  return ctx_->is_delivery() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

NeedsPickup::NeedsPickup(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus NeedsPickup::tick()
{
  return ctx_->needs_pickup() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

IsCharge::IsCharge(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus IsCharge::tick()
{
  const bool charge = ctx_->busy() && ctx_->task->task_type == amr_msgs::msg::Task::TYPE_CHARGE;
  return charge ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

HasStation::HasStation(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::ConditionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus HasStation::tick()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::FAILURE;
  }
  return station_id(*ctx_, station_port(*this, "station")).empty() ?
         BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

ReportPhase::ReportPhase(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus ReportPhase::tick()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::FAILURE;
  }
  auto phase = getInput<std::string>("phase");
  if (!phase) {
    throw BT::RuntimeError("ReportPhase: phase 포트가 없다: ", phase.error());
  }
  ctx_->phase = phase.value();
  // 싣기 시작 = 실음 (2 s 머묾뿐이라). 사람과 주고받기를 켜면 직원이 싣는 데 오래 걸리고 그동안 실패·취소될 수 있어,
  // 실제로 실었다는 신호를 받고 싣기가 끝날 때(Dwell) 켠다 - 안 그러면 다시 받을 때 픽업을 건너뛰고 빈 채 테이블로 간다
  if (ctx_->phase == "loading" && !ctx_->handoff_confirm) {
    ctx_->loaded = true;
  }
  ctx_->report(TaskStatus::STATE_IN_PROGRESS, ctx_->phase, ErrorInfo(), false);
  return BT::NodeStatus::SUCCESS;
}

PauseReason pause_reason(const TaskContext & ctx)
{
  PauseReason r;
  // zone_client/state (#137): waiting(허가 대기)·blocked(거부)·backing(회수돼 후진 중)이면 멈춘다.
  // failed는 후진 안전 한도를 넘어 그 자리에 선 상태라 바로 실패(TRAFFIC_BACKING_FAILED)로 관제에 보고한다.
  // zone_client가 60 s 뒤 스스로 풀지만 그동안 작업을 쥐고 있지 않게 기다리지 않는다
  const auto & zone = ctx.zone_state;
  if (zone == "failed") {
    r.pause = r.abort = true;
    r.code = ErrorInfo::TRAFFIC_BACKING_FAILED;
    r.why = "zone_client failed (backing safety stop)";
    return r;
  }
  // kidnap_recovery/state (#79): failed는 복구 노드가 시도를 다 하고 포기한 상태라 기다리지 않고 바로 실패한다
  // (#166 민지 리뷰). 쉬는 중이면 amr_bt_node가 MODE_ERROR로 할당에서 빼고, 사람이 다시 잡아 tracking이 되면 돌아온다
  if (ctx.kidnap_state == "failed") {
    r.pause = r.abort = true;
    r.code = ErrorInfo::LOCALIZATION_LOST;
    r.why = "localization lost (kidnap_recovery failed)";
    return r;
  }
  if (zone == "waiting" || zone == "blocked" || zone == "backing") {
    r.pause = true;
    r.code = ErrorInfo::TRAFFIC_LEASE_TIMEOUT;
    r.why = "zone " + zone;
    r.timeout_s = ctx.pause_timeout_s;
    return r;
  }
  // 그 밖에 tracking이 아니면(settling·rotating) 위치를 다시 잡는 중이라 멈춘다
  if (ctx.kidnap_state != "tracking") {
    r.pause = true;
    r.code = ErrorInfo::LOCALIZATION_LOST;
    r.why = "localization " + ctx.kidnap_state;
    r.timeout_s = ctx.kidnap_pause_timeout_s;
  }
  return r;
}

MoveTo::MoveTo(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx)) {}

void MoveTo::send(double now)
{
  ctx_->nav.start(goal_);
  active_ = true;
  active_since_ = now;
}

BT::NodeStatus MoveTo::fail(uint16_t code, const std::string & message)
{
  if (active_) {
    ctx_->nav.cancel();
    active_ = false;
  }
  ctx_->fail(code, "move to " + goal_name_ + ": " + message);
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus MoveTo::onStart()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::FAILURE;
  }
  goal_name_ = station_port(*this, "goal");
  goal_ = goal_name_ == "pickup" ? ctx_->task->pickup_pose : ctx_->task->dropoff_pose;
  retries_ = 0;
  moving_s_ = 0.0;
  go_since_.reset();
  const double now = ctx_->now();
  if (pause_reason(*ctx_).pause) {
    active_ = false;
    paused_since_ = now;
  } else {
    send(now);
  }
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus MoveTo::onRunning()
{
  if (!ctx_->busy()) {
    return fail(ErrorInfo::NONE, "task cleared");
  }
  const double now = ctx_->now();
  const PauseReason reason = pause_reason(*ctx_);

  if (active_) {
    if (reason.pause) {
      // 멈춤: Nav2 목표를 취소한다. 진행 상태로 돌아오면 같은 목표를 다시 보낸다
      ctx_->nav.cancel();
      active_ = false;
      moving_s_ += now - active_since_;
      paused_since_ = now;
      go_since_.reset();
      return BT::NodeStatus::RUNNING;
    }
    const ActionStatus s = ctx_->nav.poll();
    if (s.state == ActionStatus::kSucceeded) {
      active_ = false;
      return BT::NodeStatus::SUCCESS;
    }
    if (s.state == ActionStatus::kFailed) {
      active_ = false;
      if (retries_ < ctx_->nav_retries) {
        ++retries_;
        send(now);   // 지난 진행 시간은 그대로 쌓는다 (재시도가 타임아웃을 늘리지 않게)
        return BT::NodeStatus::RUNNING;
      }
      const uint16_t code = s.code != ErrorInfo::NONE ? s.code : ErrorInfo::NAV_NO_PATH;
      return fail(code, s.message + " (" + std::to_string(retries_ + 1) + " attempts)");
    }
    if (moving_s_ + (now - active_since_) > ctx_->nav_timeout_s) {
      return fail(ErrorInfo::NAV_TIMEOUT, "not reached in " + std::to_string(ctx_->nav_timeout_s) + " s");
    }
    return BT::NodeStatus::RUNNING;
  }

  // 멈춤 중
  if (reason.abort) {
    return fail(reason.code, reason.why);
  }
  // 상한은 지금 멈춘 이유의 것. 진행 상태로 돌아와 resume_hold_s를 기다리는 중이면 구역 상한(짧은 쪽)
  const double limit = reason.pause ? reason.timeout_s : ctx_->pause_timeout_s;
  if (now - paused_since_ > limit) {
    return fail(
      reason.pause ? reason.code : ErrorInfo::NAV_TIMEOUT,
      "paused over " + std::to_string(limit) + " s (" + (reason.pause ? reason.why : "resuming") + ")");
  }
  if (reason.pause) {
    go_since_.reset();
    return BT::NodeStatus::RUNNING;
  }
  // 진행 상태가 resume_hold_s 이어져야 다시 보낸다. 후진 → 반납 → 재요청 사이 한 틱 idle 같은 것을 거른다
  if (!go_since_) {
    go_since_ = now;
  }
  if (now - *go_since_ >= ctx_->resume_hold_s) {
    send(now);
  }
  return BT::NodeStatus::RUNNING;
}

void MoveTo::onHalted()
{
  if (active_) {
    ctx_->nav.cancel();
    active_ = false;
  }
}

Dock::Dock(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus Dock::onStart()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::FAILURE;
  }
  const auto which = station_port(*this, "station");
  station_id_ = station_id(*ctx_, which);
  if (station_id_.empty()) {
    return BT::NodeStatus::SUCCESS;   // 스테이션 이름 없이 자세만 받은 작업: 도킹할 곳이 없다
  }
  const auto key = ctx_->task->task_id + "/" + which;
  if (key != attempt_key_) {
    attempt_key_ = key;
    attempt_ = 0;
  }
  ++attempt_;
  ctx_->dock.start(station_id_);
  active_ = true;
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Dock::onRunning()
{
  if (!ctx_->busy()) {
    onHalted();
    return BT::NodeStatus::FAILURE;
  }
  const ActionStatus s = ctx_->dock.poll();
  if (s.state == ActionStatus::kRunning) {
    return BT::NodeStatus::RUNNING;
  }
  active_ = false;
  if (s.state == ActionStatus::kSucceeded) {
    return BT::NodeStatus::SUCCESS;
  }
  // 900번대는 Dock.action error_code 그대로 (ErrorInfo 900번대와 같은 값)
  const uint16_t code = s.code != ErrorInfo::NONE ? s.code : DockResult::UNKNOWN;
  ctx_->fail(
    code, "docking at " + station_id_ + " failed " + std::to_string(attempt_) + " times: " +
    s.message);
  return BT::NodeStatus::FAILURE;
}

void Dock::onHalted()
{
  if (active_) {
    ctx_->dock.cancel();
    active_ = false;
  }
}

Dwell::Dwell(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus Dwell::onStart()
{
  const auto seconds = getInput<double>("seconds");
  started_ = ctx_->now();
  until_ = started_ + (seconds ? seconds.value() : ctx_->dwell_s);
  confirm_ = ctx_->handoff_confirm && !seconds && ctx_->busy() &&
    (ctx_->phase == "loading" || ctx_->phase == "unloading");
  key_ = confirm_ ? TaskContext::handoff_key(ctx_->task->task_id, ctx_->phase) : std::string();
  called_ = false;
  return onRunning();
}

BT::NodeStatus Dwell::onRunning()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::FAILURE;
  }
  const double now = ctx_->now();
  if (!confirm_) {
    return now >= until_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
  const auto done = ctx_->handoff_done.find(key_);
  if (done != ctx_->handoff_done.end()) {
    // 사람이 손을 뗀 뒤 handoff_leave_s 있다가 떠난다. 닿기 전에 누른 신호는 닿은 때부터 센다
    if (now < std::max(done->second, started_) + ctx_->handoff_leave_s) {
      return BT::NodeStatus::RUNNING;
    }
    if (ctx_->phase == "loading") {
      ctx_->loaded = true;      // 사람이 실었다 (ReportPhase 설명)
    }
    return BT::NodeStatus::SUCCESS;
  }
  if (!called_ && ctx_->handoff_timeout_s > 0.0 && now - started_ >= ctx_->handoff_timeout_s) {
    // 직원 호출 한 번: 관제 예외 관리가 TASK_TIMEOUT 진행 보고를 직원 호출로 받는다. 떠나지 않고 계속 기다린다
    called_ = true;
    ErrorInfo error;
    error.code = ErrorInfo::TASK_TIMEOUT;
    error.message = "handoff timeout: " + ctx_->phase + " waited " +
      std::to_string(static_cast<int>(now - started_)) + " s, calling staff";
    ctx_->report(TaskStatus::STATE_IN_PROGRESS, ctx_->phase, error, false);
  }
  return BT::NodeStatus::RUNNING;
}

Charge::Charge(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::StatefulActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus Charge::onStart()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::FAILURE;
  }
  ctx_->charging = true;
  since_ = ctx_->now();
  return onRunning();
}

BT::NodeStatus Charge::onRunning()
{
  if (!ctx_->busy()) {
    ctx_->charging = false;
    return BT::NodeStatus::FAILURE;
  }
  if (ctx_->battery_percent >= ctx_->charge_target) {
    ctx_->charging = false;
    return BT::NodeStatus::SUCCESS;
  }
  if (ctx_->now() - since_ > ctx_->charge_timeout_s) {
    ctx_->charging = false;
    ctx_->fail(ErrorInfo::CHARGE_TIMEOUT, "charging not done in " + std::to_string(ctx_->charge_timeout_s) + " s");
    return BT::NodeStatus::FAILURE;
  }
  return BT::NodeStatus::RUNNING;
}

void Charge::onHalted()
{
  ctx_->charging = false;
}

FinishTask::FinishTask(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus FinishTask::tick()
{
  ctx_->report(TaskStatus::STATE_COMPLETED, "", ErrorInfo(), true);
  ctx_->clear(true);
  return BT::NodeStatus::SUCCESS;
}

FailTask::FailTask(
  const std::string & name, const BT::NodeConfiguration & config,
  std::shared_ptr<TaskContext> ctx)
: BT::SyncActionNode(name, config), ctx_(std::move(ctx)) {}

BT::NodeStatus FailTask::tick()
{
  if (!ctx_->busy()) {
    return BT::NodeStatus::SUCCESS;
  }
  // 코드는 실패한 동작 노드가 ctx.fail()로 남긴 값. 원인을 모르면 NONE
  ErrorInfo error = ctx_->failure;
  if (error.message.empty()) {
    error.message = "failed in phase " + ctx_->phase;
  }
  ctx_->report(TaskStatus::STATE_FAILED, ctx_->phase, error, true);
  ctx_->clear();
  return BT::NodeStatus::SUCCESS;
}

bool cancel_task(
  BT::Tree & tree, TaskContext & ctx, const std::string & task_id, const ErrorInfo & error)
{
  if (!ctx.busy() || ctx.task->task_id != task_id) {
    return false;
  }
  // 멈춘 뒤 다음 tick은 WaitForTask부터 다시 시작한다 (진행 중이던 MoveTo·Dock은 halt에서 목표 취소)
  tree.haltTree();
  ctx.report(TaskStatus::STATE_FAILED, ctx.phase, error, true);
  ctx.clear();
  return true;
}

bool expire_task(BT::Tree & tree, TaskContext & ctx)
{
  if (!ctx.busy() || ctx.task_timeout_s <= 0.0 || ctx.now() - ctx.task_since <= ctx.task_timeout_s) {
    return false;
  }
  ErrorInfo error;
  error.code = ErrorInfo::TASK_TIMEOUT;
  error.message = "task not done in " + std::to_string(static_cast<int>(ctx.task_timeout_s)) + " s";
  tree.haltTree();   // 진행 중이던 MoveTo·Dock·Charge는 halt에서 목표 취소·충전 끔
  ctx.report(TaskStatus::STATE_FAILED, ctx.phase, error, true);
  ctx.clear();
  return true;
}

ErrorInfo canceled_error()
{
  ErrorInfo error;
  error.code = ErrorInfo::ASSIGN_CANCELED;
  error.message = "canceled";
  return error;
}

namespace
{

// ctx를 생성자로 넘기는 노드 등록
template<typename T>
void register_with_context(
  BT::BehaviorTreeFactory & factory, const std::string & id, std::shared_ptr<TaskContext> ctx)
{
  BT::NodeBuilder builder = [ctx](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<T>(name, config, ctx);
    };
  factory.registerBuilder<T>(id, builder);
}

}  // namespace

void register_nodes(BT::BehaviorTreeFactory & factory, std::shared_ptr<TaskContext> ctx)
{
  register_with_context<WaitForTask>(factory, "WaitForTask", ctx);
  register_with_context<IsDelivery>(factory, "IsDelivery", ctx);
  register_with_context<NeedsPickup>(factory, "NeedsPickup", ctx);
  register_with_context<IsCharge>(factory, "IsCharge", ctx);
  register_with_context<HasStation>(factory, "HasStation", ctx);
  register_with_context<ReportPhase>(factory, "ReportPhase", ctx);
  register_with_context<MoveTo>(factory, "MoveTo", ctx);
  register_with_context<Dock>(factory, "Dock", ctx);
  register_with_context<Dwell>(factory, "Dwell", ctx);
  register_with_context<Charge>(factory, "Charge", ctx);
  register_with_context<FinishTask>(factory, "FinishTask", ctx);
  register_with_context<FailTask>(factory, "FailTask", ctx);
  register_with_context<CheckBattery>(factory, "CheckBattery", ctx);
}

}  // namespace amr_bt
