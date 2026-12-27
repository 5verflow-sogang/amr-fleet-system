// task_cycle.xml을 ROS 없이 돌린다: 가짜 시계를 넘기며 tick하고 TaskStatus 순서를 본다.
// 이동·도킹은 가짜 ActionPort(FakeAction)로 결과·걸리는 시간을 정한다
#include <gtest/gtest.h>

#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "amr_bt/battery.hpp"
#include "amr_bt/bt_nodes.hpp"
#include "amr_bt/handoff_signal.hpp"
#include "amr_bt/task_context.hpp"
#include "amr_msgs/action/dock.hpp"
#include "amr_msgs/msg/task.hpp"
#include "amr_msgs/msg/task_status.hpp"

using amr_bt::ActionStatus;
using amr_msgs::msg::ErrorInfo;
using amr_msgs::msg::Task;
using amr_msgs::msg::TaskStatus;
using DockResult = amr_msgs::action::Dock::Result;

namespace
{

struct Event
{
  std::string task_id;
  uint8_t state;
  std::string phase;
  std::string error;
  uint16_t code;
  bool end;
};

// 가짜 액션: start 뒤 duration 초가 지나면 outcomes[시도 번호]를 돌려준다 (목록을 넘으면 성공)
struct FakeAction
{
  double duration = 1.0;
  std::vector<ActionStatus> outcomes;
  int starts = 0;
  int cancels = 0;
  bool active = false;
  double started_at = 0.0;

  template<typename Goal>
  amr_bt::ActionPort<Goal> port(const double * clock)
  {
    amr_bt::ActionPort<Goal> p;
    p.start = [this, clock](const Goal &) {
        ++starts;
        active = true;
        started_at = *clock;
      };
    p.poll = [this, clock]() {
        ActionStatus s;
        if (active && *clock - started_at >= duration) {
          const size_t i = static_cast<size_t>(starts - 1);
          s = i < outcomes.size() ? outcomes[i] : ActionStatus{ActionStatus::kSucceeded, 0, ""};
        }
        return s;
      };
    p.cancel = [this]() {
        if (active) {
          ++cancels;
        }
        active = false;
      };
    return p;
  }
};

ActionStatus failed(uint16_t code, const std::string & message)
{
  return ActionStatus{ActionStatus::kFailed, code, message};
}

class TaskCycleTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ctx = std::make_shared<amr_bt::TaskContext>();
    ctx->now = [this]() {return clock;};
    ctx->report = [this](uint8_t state, const std::string & phase, const ErrorInfo & error,
        bool end) {
        events.push_back(
          {ctx->task ? ctx->task->task_id : "", state, phase, error.message, error.code, end});
      };
    nav.duration = 5.0;
    dock.duration = 1.0;
    ctx->nav = nav.port<geometry_msgs::msg::Pose>(&clock);
    ctx->dock = dock.port<std::string>(&clock);
    ctx->dwell_s = 2.0;
    amr_bt::register_nodes(factory, ctx);
    tree = factory.createTreeFromFile(TREE_FILE);
  }

  // dt마다 tick. 작업이 끝나 IDLE이 되면 멈춘다
  void run(double seconds, double dt = 0.1)
  {
    for (double t = 0; t < seconds; t += dt) {
      expire_task(tree, *ctx);   // amr_bt_node의 tick 타이머와 같은 순서
      tree.tickRoot();
      clock += dt;
      if (ctx->task == std::nullopt && !events.empty() && events.back().end) {
        return;
      }
    }
  }

  std::vector<std::string> phases() const
  {
    std::vector<std::string> out;
    for (const auto & e : events) {
      out.push_back(std::to_string(e.state) + ":" + e.phase);
    }
    return out;
  }

  static Task make_task(
    const std::string & id, uint8_t type, const std::string & pickup = "",
    const std::string & dropoff = "")
  {
    Task t;
    t.task_id = id;
    t.task_type = type;
    t.pickup_station_id = pickup;
    t.dropoff_station_id = dropoff;
    return t;
  }

  double clock = 0.0;
  FakeAction nav;
  FakeAction dock;
  std::shared_ptr<amr_bt::TaskContext> ctx;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
  std::vector<Event> events;
};

const std::string P = std::to_string(TaskStatus::STATE_IN_PROGRESS) + ":";
const std::string DONE = std::to_string(TaskStatus::STATE_COMPLETED) + ":";
const std::string FAILED = std::to_string(TaskStatus::STATE_FAILED) + ":";

// 명세 KPI: BT 노드 15개 이상 (서브트리를 펼친 실제 트리 기준)
TEST_F(TaskCycleTest, TreeHasAtLeast15Nodes)
{
  const size_t n = tree.nodes.size();   // v3: 서브트리 안 노드까지 모두 담긴다
  std::cout << "BT nodes: " << n << std::endl;
  EXPECT_GE(n, 15u);
}

TEST_F(TaskCycleTest, IdleWithoutTask)
{
  run(3.0);
  EXPECT_TRUE(events.empty());
  EXPECT_EQ(nav.starts, 0);
}

// architecture.md 5-1절: 이동 → 도킹 → 싣기 → 이동 → 도킹 → 내리기 → COMPLETED
TEST_F(TaskCycleTest, DeliveryRunsAllPhases)
{
  run(1.0);
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "dock_1", "rack_a1"));
  run(60.0);
  const std::vector<std::string> expected = {
    P + "move_to_pickup", P + "docking", P + "loading",
    P + "move_to_dropoff", P + "docking", P + "unloading", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_TRUE(events.back().end);
  EXPECT_FALSE(ctx->busy());
  EXPECT_EQ(nav.starts, 2);
  EXPECT_EQ(dock.starts, 2);
  // (이동 5 s + 도킹 1 s + 싣기 2 s) ×2 = 16 s. 단계가 바뀔 때마다 tick(0.1 s)이 하나씩 더 든다
  EXPECT_NEAR(clock, 1.0 + 16.0, 1.5);
}

// 빈 그릇 회수: 테이블(pickup) → 반납 카트(dropoff). 배송과 같은 단계를 돈다
TEST_F(TaskCycleTest, CollectRunsLikeDelivery)
{
  ctx->assign(make_task("collect_1", Task::TYPE_COLLECT, "table_3", "return_cart"));
  run(60.0);
  const std::vector<std::string> expected = {
    P + "move_to_pickup", P + "docking", P + "loading",
    P + "move_to_dropoff", P + "docking", P + "unloading", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_EQ(nav.starts, 2);
  EXPECT_FALSE(ctx->busy());
}

// 스테이션 이름 없이 자세만 받은 작업은 도킹을 건너뛴다
TEST_F(TaskCycleTest, DeliveryWithoutStationsSkipsDocking)
{
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY));
  run(60.0);
  const std::vector<std::string> expected = {
    P + "move_to_pickup", P + "loading", P + "move_to_dropoff", P + "unloading", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_EQ(dock.starts, 0);
}

TEST_F(TaskCycleTest, ChargeDocksAtCharger)
{
  ctx->assign(make_task("charge_1", Task::TYPE_CHARGE, "", "charger_c1"));
  run(60.0);
  const std::vector<std::string> expected = {P + "move_to_dropoff", P + "docking", P + "charging", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_EQ(dock.starts, 1);
}

// 충전: 도킹 뒤 charging 단계에서 배터리가 charge_target까지 찰 때까지 기다린다 (ctx.charging 켬)
TEST_F(TaskCycleTest, ChargeWaitsUntilFull)
{
  ctx->battery_percent = 30.0;
  ctx->charge_target = 90.0;
  ctx->assign(make_task("charge_1", Task::TYPE_CHARGE, "", "charger_c1"));
  bool saw_charging = false;
  for (int i = 0; i < 2000 && ctx->busy(); ++i) {
    tree.tickRoot();
    clock += 0.1;
    if (ctx->charging) {
      saw_charging = true;
      ctx->battery_percent += 0.05;   // 0.5 %/s
    }
  }
  EXPECT_TRUE(saw_charging);
  EXPECT_FALSE(ctx->charging);
  EXPECT_GE(ctx->battery_percent, 90.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
  // 이동 5 s + 도킹 1 s + 충전 60 %/0.5 = 120 s
  EXPECT_NEAR(clock, 126.0, 2.0);
}

TEST_F(TaskCycleTest, ChargeTimeout)
{
  ctx->battery_percent = 30.0;
  ctx->charge_timeout_s = 10.0;
  ctx->assign(make_task("charge_1", Task::TYPE_CHARGE, "", "charger_c1"));
  run(60.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().phase, "charging");
  EXPECT_EQ(events.back().code, ErrorInfo::CHARGE_TIMEOUT);
  EXPECT_FALSE(ctx->charging);
}

// 작업 전체 상한: 구역 대기 50 s → 잠깐 진행을 되풀이하면 멈춤 상한(60 s)에도 이동 상한(멈춘 시간 뺌)에도
// 안 걸려 끝나지 않는다. task_timeout_s에서 끊는다 (BT 점검 이슈 2)
TEST_F(TaskCycleTest, TaskTimeoutStopsEndlessPauseResume)
{
  nav.duration = 1e6;
  ctx->task_timeout_s = 300.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  for (int i = 0; i < 10 && ctx->busy(); ++i) {
    ctx->zone_state = "waiting";
    run(50.0);
    ctx->zone_state = "approaching";
    run(1.0);
  }
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::TASK_TIMEOUT);
  EXPECT_EQ(events.back().phase, "move_to_dropoff");
  EXPECT_FALSE(ctx->busy());
  EXPECT_NEAR(clock, 300.0, 1.0);
  EXPECT_EQ(nav.cancels, nav.starts);   // 끝낼 때 Nav2 목표도 취소
}

TEST_F(TaskCycleTest, TaskTimeoutOffWhenZero)
{
  nav.duration = 1e6;
  ctx->task_timeout_s = 0.0;
  ctx->nav_timeout_s = 1e6;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(5000.0);
  EXPECT_TRUE(ctx->busy());
}

// 충전 중 취소: charging을 끈다
TEST_F(TaskCycleTest, CancelDuringCharging)
{
  ctx->battery_percent = 30.0;
  ctx->assign(make_task("charge_1", Task::TYPE_CHARGE, "", "charger_c1"));
  run(10.0);
  ASSERT_TRUE(ctx->charging);
  ASSERT_TRUE(amr_bt::cancel_task(tree, *ctx, "charge_1", amr_bt::canceled_error()));
  EXPECT_FALSE(ctx->charging);
  EXPECT_EQ(events.back().phase, "charging");
}

TEST_F(TaskCycleTest, ReturnDoesNotDock)
{
  ctx->assign(make_task("return_1", Task::TYPE_RETURN, "", "wait_1"));
  run(60.0);
  const std::vector<std::string> expected = {P + "move_to_dropoff", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_EQ(dock.starts, 0);
}

// ---- 도킹 재시도 (명세: 3회 실패 시 대체 작업) ----

TEST_F(TaskCycleTest, DockRetriesThenSucceeds)
{
  dock.outcomes = {failed(DockResult::FAILED_TO_DETECT_DOCK, "no marker"),
    failed(DockResult::FAILED_TO_CONTROL, "error 3 cm")};
  ctx->assign(make_task("charge_1", Task::TYPE_CHARGE, "", "charger_c1"));
  run(60.0);
  EXPECT_EQ(dock.starts, 3);
  const std::vector<std::string> expected = {P + "move_to_dropoff", P + "docking", P + "charging", DONE};
  EXPECT_EQ(phases(), expected);   // 재시도해도 docking 보고는 한 번
}

// 3번 다 실패하면 마지막 Dock.action 코드로 FAILED → 서버가 다른 로봇에 다시 할당한다
TEST_F(TaskCycleTest, DockFailsThreeTimes)
{
  const auto miss = failed(DockResult::FAILED_TO_DETECT_DOCK, "no marker");
  dock.outcomes = {miss, miss, miss};
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "dock_1", "rack_a1"));
  run(60.0);
  EXPECT_EQ(dock.starts, 3);
  EXPECT_EQ(nav.starts, 1);   // 픽업에서 끝났다
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().phase, "docking");
  EXPECT_EQ(events.back().code, DockResult::FAILED_TO_DETECT_DOCK);
  EXPECT_NE(events.back().error.find("dock_1 failed 3 times"), std::string::npos)
    << events.back().error;
  EXPECT_FALSE(ctx->busy());
}

// 다음 작업은 시도 횟수를 새로 센다
TEST_F(TaskCycleTest, DockAttemptsResetPerTask)
{
  const auto miss = failed(DockResult::FAILED_TO_DETECT_DOCK, "no marker");
  dock.outcomes = {miss, miss, miss, miss};   // 다음 작업 첫 시도도 실패, 두 번째에 성공
  ctx->assign(make_task("a", Task::TYPE_CHARGE, "", "charger_c1"));
  run(60.0);
  ctx->assign(make_task("b", Task::TYPE_CHARGE, "", "charger_c1"));
  run(60.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
  EXPECT_EQ(dock.starts, 5);
}

// ---- 이동: Nav2 실패·타임아웃 ----

TEST_F(TaskCycleTest, NavRetriesThenFails)
{
  ctx->nav_retries = 2;
  const auto abort = failed(ErrorInfo::NAV_NO_PATH, "navigate_to_pose aborted");
  nav.outcomes = {abort, abort, abort};
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(60.0);
  EXPECT_EQ(nav.starts, 3);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().phase, "move_to_dropoff");
  EXPECT_EQ(events.back().code, ErrorInfo::NAV_NO_PATH);
  EXPECT_NE(events.back().error.find("3 attempts"), std::string::npos) << events.back().error;
}

TEST_F(TaskCycleTest, NavRetrySucceeds)
{
  nav.outcomes = {failed(ErrorInfo::NAV_NO_PATH, "aborted")};
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(60.0);
  EXPECT_EQ(nav.starts, 2);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

TEST_F(TaskCycleTest, NavTimeout)
{
  nav.duration = 1000.0;
  ctx->nav_timeout_s = 10.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(30.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::NAV_TIMEOUT);
  EXPECT_EQ(nav.cancels, 1);
  EXPECT_NEAR(clock, 10.0, 0.5);
}

// ---- 이동: 구역(zone_client/state)·위치 복구(kidnap_recovery/state)로 멈춤과 재개 ----

TEST_F(TaskCycleTest, ZoneWaitingPausesAndResumes)
{
  nav.duration = 1000.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(2.0);
  ASSERT_EQ(nav.starts, 1);
  ctx->zone_state = "waiting";
  run(5.0);
  EXPECT_EQ(nav.cancels, 1);   // 멈춤: Nav2 목표 취소
  EXPECT_EQ(nav.starts, 1);
  EXPECT_TRUE(ctx->busy());    // MoveTo는 RUNNING으로 기다린다
  nav.duration = 3.0;
  ctx->zone_state = "approaching";
  run(1.0);
  EXPECT_EQ(nav.starts, 2);    // resume_hold_s(0.3 s) 뒤 같은 목표를 다시 보낸다
  run(10.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

// 멈춤 중 진행 상태가 한 틱만 나오면(후진 → 반납 → 재요청 사이 idle) 다시 보내지 않는다
TEST_F(TaskCycleTest, ResumeHoldFiltersBlip)
{
  nav.duration = 1000.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(1.0);
  ctx->zone_state = "backing";
  run(2.0);
  ctx->zone_state = "idle";
  run(0.1);
  ctx->zone_state = "waiting";
  run(2.0);
  EXPECT_EQ(nav.starts, 1);
  EXPECT_EQ(nav.cancels, 1);
}

// 같은 진행 상태가 1초마다 다시 와도 진행 중이면 목표를 다시 보내지 않는다
TEST_F(TaskCycleTest, RepeatedGoStateDoesNotResend)
{
  nav.duration = 1000.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  for (int i = 0; i < 5; ++i) {
    ctx->zone_state = "approaching";
    run(1.0);
  }
  EXPECT_EQ(nav.starts, 1);
  EXPECT_EQ(nav.cancels, 0);
}

TEST_F(TaskCycleTest, ZonePauseTimeout)
{
  nav.duration = 1000.0;
  ctx->pause_timeout_s = 20.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(1.0);
  ctx->zone_state = "blocked";
  run(30.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::TRAFFIC_LEASE_TIMEOUT);
}

// 멈춘 시간은 이동 타임아웃에 넣지 않는다
TEST_F(TaskCycleTest, PausedTimeNotCountedInNavTimeout)
{
  nav.duration = 1000.0;
  ctx->nav_timeout_s = 10.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(6.0);
  ctx->zone_state = "waiting";
  run(20.0);
  ASSERT_TRUE(ctx->busy());
  ctx->zone_state = "inside";
  run(3.0);
  EXPECT_TRUE(ctx->busy());   // 진행 6 s + 3 s < 10 s
  run(5.0);
  EXPECT_EQ(events.back().code, ErrorInfo::NAV_TIMEOUT);
}

// zone_client가 후진 안전 한도로 멈춘 상태(failed)는 기다려도 안 풀려 바로 실패한다
TEST_F(TaskCycleTest, ZoneFailedAborts)
{
  nav.duration = 1000.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(1.0);
  ctx->zone_state = "backing";
  run(1.0);
  ctx->zone_state = "failed";
  run(0.3);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::TRAFFIC_BACKING_FAILED);
}

// 위치 복구 failed는 복구 노드가 포기한 상태라 기다리지 않고 바로 실패한다 (#166 민지 리뷰)
TEST_F(TaskCycleTest, KidnapFailedAbortsImmediately)
{
  nav.duration = 1000.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(1.0);
  ctx->kidnap_state = "rotating";
  run(2.0);
  ASSERT_TRUE(ctx->busy());
  ctx->kidnap_state = "failed";
  run(0.3);
  EXPECT_FALSE(ctx->busy());
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::LOCALIZATION_LOST);
}

// 위치 복구 멈춤은 구역(pause_timeout_s)보다 긴 kidnap_pause_timeout_s까지 기다린다 (#178: 시도 3번 약 84 s)
TEST_F(TaskCycleTest, KidnapPauseUsesItsOwnTimeout)
{
  nav.duration = 1000.0;
  ctx->pause_timeout_s = 60.0;
  ctx->kidnap_pause_timeout_s = 120.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(1.0);
  ctx->kidnap_state = "rotating";
  run(90.0);
  EXPECT_TRUE(ctx->busy());   // 구역 상한 60 s는 넘었지만 위치 복구 상한 120 s 안
  run(40.0);
  EXPECT_FALSE(ctx->busy());
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::LOCALIZATION_LOST);
}

TEST_F(TaskCycleTest, KidnapPausesUntilTracking)
{
  nav.duration = 1000.0;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(1.0);
  ctx->kidnap_state = "rotating";
  run(5.0);
  EXPECT_EQ(nav.cancels, 1);
  ctx->kidnap_state = "tracking";
  run(1.0);
  EXPECT_EQ(nav.starts, 2);
}

// 작업 시작 때 이미 멈춤 상태면 목표를 보내지 않고 기다린다
TEST_F(TaskCycleTest, StartWhilePaused)
{
  ctx->kidnap_state = "settling";
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(3.0);
  EXPECT_EQ(nav.starts, 0);
  ctx->kidnap_state = "tracking";
  run(20.0);
  EXPECT_EQ(nav.starts, 1);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

// ---- 취소 ----

// 취소는 다음 tick을 기다리지 않고 그 자리에서 FAILED를 보내고 작업을 비운다. 진행 중 Nav2 목표도 취소한다
TEST_F(TaskCycleTest, CancelFailsImmediately)
{
  ctx->assign(make_task("task_2", Task::TYPE_DELIVERY));
  run(3.0);   // move_to_pickup 중
  ASSERT_TRUE(amr_bt::cancel_task(tree, *ctx, "task_2", amr_bt::canceled_error()));
  ASSERT_GE(events.size(), 2u);
  EXPECT_EQ(events.back().task_id, "task_2");
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().phase, "move_to_pickup");
  EXPECT_EQ(events.back().error, "canceled");
  EXPECT_EQ(events.back().code, ErrorInfo::ASSIGN_CANCELED);   // 서버가 다시 할당하지 않는 코드 (#107)
  EXPECT_TRUE(events.back().end);
  EXPECT_FALSE(ctx->busy());
  EXPECT_EQ(nav.cancels, 1);

  // 이후 tick에서 취소된 작업에 아무것도 더 보내지 않는다
  const auto n = events.size();
  run(10.0);
  EXPECT_EQ(events.size(), n);
}

// 하연 리뷰 1: 취소 직후(다음 tick 전) 들어온 새 할당을 받을 수 있어야 한다
TEST_F(TaskCycleTest, NewTaskRightAfterCancel)
{
  ctx->assign(make_task("old", Task::TYPE_DELIVERY));
  run(3.0);
  ASSERT_TRUE(amr_bt::cancel_task(tree, *ctx, "old", amr_bt::canceled_error()));
  ASSERT_FALSE(ctx->busy());   // amr_bt_node는 busy()면 ALREADY_BUSY로 거부한다
  ctx->assign(make_task("new", Task::TYPE_RETURN));
  run(30.0);

  // 하연 리뷰 2: 취소된 작업(old)의 FAILED 뒤에는 old 이벤트가 하나도 없어야 한다
  std::vector<std::string> seq;
  for (const auto & e : events) {
    seq.push_back(e.task_id + "/" + std::to_string(e.state) + ":" + e.phase);
  }
  const std::vector<std::string> expected = {
    "old/" + P + "move_to_pickup", "old/" + FAILED + "move_to_pickup",
    "new/" + P + "move_to_dropoff", "new/" + DONE};
  EXPECT_EQ(seq, expected);
}

// 짐을 싣기 시작하면 carrying(): amr_bt_node가 서버 취소를 거절한다. 그 전(이동·픽업 도킹)과 작업이 끝난 뒤는 아니다
TEST_F(TaskCycleTest, CarryingFromLoadingUntilTaskEnds)
{
  ctx->assign(make_task("task_c", Task::TYPE_DELIVERY));
  run(3.0);
  ASSERT_EQ(ctx->phase, "move_to_pickup");
  EXPECT_FALSE(ctx->carrying());
  for (int i = 0; i < 2000 && ctx->busy() && ctx->phase != "loading"; ++i) {
    run(0.1);
  }
  ASSERT_EQ(ctx->phase, "loading");
  EXPECT_TRUE(ctx->carrying());
  for (int i = 0; i < 2000 && ctx->busy() && ctx->phase != "move_to_dropoff"; ++i) {
    run(0.1);
  }
  ASSERT_EQ(ctx->phase, "move_to_dropoff");
  EXPECT_TRUE(ctx->carrying());
  run(600.0);
  ASSERT_FALSE(ctx->busy());
  EXPECT_FALSE(ctx->carrying());
  // 다음 작업은 다시 싣기 전부터 시작한다
  ctx->assign(make_task("task_d", Task::TYPE_DELIVERY));
  EXPECT_FALSE(ctx->carrying());
}

// 짐을 실은 뒤 목적지로 가다 실패한 배송을 같은 로봇이 다시 받으면 픽업을 건너뛰고 목적지부터 한다.
// 전에는 처음부터 다시 해, 이미 실은 음식을 두고 매장에 또 갔다
TEST_F(TaskCycleTest, RetryOfLoadedDeliverySkipsPickup)
{
  ctx->nav_retries = 2;
  const auto abort = failed(ErrorInfo::NAV_NO_PATH, "navigate_to_pose aborted");
  nav.outcomes = {ActionStatus{ActionStatus::kSucceeded, 0, ""}, abort, abort, abort};
  ctx->assign(make_task("task_r", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(120.0);
  ASSERT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  ASSERT_EQ(events.back().phase, "move_to_dropoff");
  EXPECT_EQ(ctx->held_cargo, "task_r");
  EXPECT_FALSE(ctx->carrying());        // 작업이 없는 동안은 취소할 것도 없다

  events.clear();
  const int nav_before = nav.starts;
  const int dock_before = dock.starts;
  ctx->assign(make_task("task_r", Task::TYPE_DELIVERY, "stall_1", "t05"));
  EXPECT_TRUE(ctx->carrying());         // 처음부터 실은 상태: 서버 취소를 거절한다
  EXPECT_TRUE(ctx->held_cargo.empty());
  run(120.0);
  const std::vector<std::string> expected = {P + "move_to_dropoff", P + "docking", P + "unloading", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_EQ(nav.starts - nav_before, 1);
  EXPECT_EQ(dock.starts - dock_before, 1);
  EXPECT_TRUE(ctx->held_cargo.empty());
  // 끝낸 뒤 같은 번호가 또 오면 처음부터 한다
  ctx->assign(make_task("task_r", Task::TYPE_DELIVERY, "stall_1", "t05"));
  EXPECT_FALSE(ctx->carrying());
}

// amr_bt가 다시 떠서 로봇 쪽 기억(held_cargo)이 없어도 서버가 '이미 실음'(TaskAssignment.loaded)이라 하면 픽업을 건너뛴다
// (12/5: 재시작한 BT가 실은 짐을 두고 주방에 또 가서 음식이 두 번 나가는 것을 막는다)
TEST_F(TaskCycleTest, ServerLoadedSkipsPickupAfterRestart)
{
  ASSERT_TRUE(ctx->held_cargo.empty());
  ctx->assign(make_task("task_s", Task::TYPE_DELIVERY, "stall_1", "t05"), true);
  EXPECT_TRUE(ctx->carrying());         // 처음부터 실은 상태: 서버 취소를 거절한다
  run(120.0);
  const std::vector<std::string> expected = {P + "move_to_dropoff", P + "docking", P + "unloading", DONE};
  EXPECT_EQ(phases(), expected);
  EXPECT_EQ(nav.starts, 1);
  EXPECT_EQ(dock.starts, 1);
  // 빈 그릇 회수도 같다
  events.clear();
  ctx->assign(make_task("collect_s", Task::TYPE_COLLECT, "t05", "return_1"), true);
  EXPECT_TRUE(ctx->carrying());
  run(120.0);
  EXPECT_EQ(phases(), expected);
}

// 싣고 가는 흐름이 없는 작업(충전·복귀)은 서버가 loaded를 켜도 실은 것으로 치지 않는다. 안 켜면 지금과 같다
TEST_F(TaskCycleTest, ServerLoadedIgnoredForNonDeliveryAndOffByDefault)
{
  ctx->assign(make_task("return_s", Task::TYPE_RETURN, "", "wait_1"), true);
  EXPECT_FALSE(ctx->carrying());
  EXPECT_FALSE(ctx->loaded);
  ctx->clear();
  ctx->assign(make_task("charge_s", Task::TYPE_CHARGE, "", "charger_c1"), true);
  EXPECT_FALSE(ctx->carrying());
  ctx->clear();
  ctx->assign(make_task("task_n", Task::TYPE_DELIVERY, "stall_1", "t05"), false);
  EXPECT_FALSE(ctx->carrying());
  EXPECT_TRUE(ctx->needs_pickup());
}

// 싣기 전에 실패한 작업, 다른 작업은 픽업부터 한다
TEST_F(TaskCycleTest, RetrySkipsPickupOnlyForTheSameLoadedTask)
{
  ctx->nav_retries = 0;
  const auto abort = failed(ErrorInfo::NAV_NO_PATH, "navigate_to_pose aborted");
  nav.outcomes = {abort};
  ctx->assign(make_task("task_a", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(60.0);
  ASSERT_EQ(events.back().phase, "move_to_pickup");
  EXPECT_TRUE(ctx->held_cargo.empty());
  ctx->assign(make_task("task_a", Task::TYPE_DELIVERY, "stall_1", "t05"));
  EXPECT_FALSE(ctx->carrying());
  run(120.0);
  ASSERT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);

  // 실은 뒤 실패 → 다른 작업을 받으면 실은 표시를 버리고 픽업부터
  nav.outcomes.assign(static_cast<size_t>(nav.starts) + 1, ActionStatus{ActionStatus::kSucceeded, 0, ""});
  nav.outcomes.push_back(abort);
  ctx->assign(make_task("task_b", Task::TYPE_COLLECT, "t05", "return_1"));
  run(120.0);
  ASSERT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  ASSERT_EQ(ctx->held_cargo, "task_b");
  events.clear();
  ctx->assign(make_task("task_c", Task::TYPE_DELIVERY, "stall_1", "t05"));
  EXPECT_FALSE(ctx->carrying());
  EXPECT_TRUE(ctx->held_cargo.empty());
  run(120.0);
  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.front().phase, "move_to_pickup");
}

// 시간 초과로 끝나도 실은 짐은 남는다
TEST_F(TaskCycleTest, TimedOutLoadedDeliveryKeepsCargo)
{
  ctx->task_timeout_s = 12.0;
  nav.duration = 5.0;
  ctx->assign(make_task("task_t", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(60.0);
  ASSERT_EQ(events.back().code, ErrorInfo::TASK_TIMEOUT);
  EXPECT_EQ(ctx->held_cargo, "task_t");
}

// 픽업이 없는 작업(충전·복귀)은 언제나 취소를 받는다
TEST_F(TaskCycleTest, ChargeAndReturnNeverCarrying)
{
  ctx->assign(make_task("return_c", Task::TYPE_RETURN, "", "wait_1"));
  run(3.0);
  EXPECT_FALSE(ctx->carrying());
}

// 도킹 중 취소: Dock.action 목표도 취소한다
TEST_F(TaskCycleTest, CancelDuringDocking)
{
  dock.duration = 100.0;
  ctx->assign(make_task("task_3", Task::TYPE_DELIVERY, "dock_1", "rack_a1"));
  run(7.0);
  ASSERT_EQ(ctx->phase, "docking");
  ASSERT_TRUE(amr_bt::cancel_task(tree, *ctx, "task_3", amr_bt::canceled_error()));
  EXPECT_EQ(events.back().phase, "docking");
  EXPECT_EQ(dock.cancels, 1);
}

// 싣기(Dwell) 중 취소도 같은 단계 이름으로 FAILED
TEST_F(TaskCycleTest, CancelDuringLoading)
{
  ctx->assign(make_task("task_3", Task::TYPE_DELIVERY));
  run(6.0);   // 이동 5 s 뒤 loading 중
  ASSERT_EQ(ctx->phase, "loading");
  ASSERT_TRUE(amr_bt::cancel_task(tree, *ctx, "task_3", amr_bt::canceled_error()));
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().phase, "loading");
}

// 하던 작업이 아닌 취소(이미 끝났거나 다른 작업)는 무시하고 하던 작업을 계속한다
TEST_F(TaskCycleTest, CancelOfOtherTaskIgnored)
{
  ctx->assign(make_task("mine", Task::TYPE_RETURN));
  run(1.0);
  EXPECT_FALSE(amr_bt::cancel_task(tree, *ctx, "someone_else", amr_bt::canceled_error()));
  EXPECT_TRUE(ctx->busy());
  run(30.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

TEST_F(TaskCycleTest, NextTaskAfterCompletion)
{
  ctx->assign(make_task("a", Task::TYPE_RETURN));
  run(30.0);
  ctx->assign(make_task("b", Task::TYPE_RETURN));
  run(30.0);
  const std::vector<std::string> expected = {P + "move_to_dropoff", DONE, P + "move_to_dropoff", DONE};
  EXPECT_EQ(phases(), expected);
}

// ---- 사람과 주고받기 (handoff_confirm) ----

// 끄면(기본) 신호와 상관없이 dwell_s만 흘린다 - 지금과 같다
TEST_F(TaskCycleTest, HandoffOffKeepsDwell)
{
  ASSERT_FALSE(ctx->handoff_confirm);
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "dock_1", "rack_a1"));
  run(60.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
  EXPECT_NEAR(clock, 16.0, 1.5);
}

// 켜면 싣기에서 사람 신호를 기다리고, 받은 뒤 handoff_leave_s 있다가 떠난다. 내리기도 같다
TEST_F(TaskCycleTest, HandoffWaitsForSignalThenLeaves)
{
  ctx->handoff_confirm = true;
  ctx->handoff_leave_s = 2.0;
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(30.0);                                  // 이동 5 + 도킹 1 뒤 계속 싣기
  ASSERT_EQ(ctx->phase, "loading");
  EXPECT_EQ(nav.starts, 1);
  ctx->note_handoff("task_1", "unloading", clock);   // 다른 단계 신호는 싣기를 끝내지 않는다
  ctx->note_handoff("other", "loading", clock);      // 다른 작업 신호도
  run(5.0);
  ASSERT_EQ(ctx->phase, "loading");
  ctx->note_handoff("task_1", "loading", clock);
  run(1.8);
  EXPECT_EQ(ctx->phase, "loading");           // 손을 뗀 뒤 2 s는 그대로
  run(0.4);
  EXPECT_EQ(ctx->phase, "move_to_dropoff");
  // 내리기 신호는 위에서 미리 받았다 (닿은 때부터 2 s 뒤 떠난다)
  run(30.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

// 신호가 handoff_timeout_s 넘게 안 오면 직원 호출을 한 번 알리고(IN_PROGRESS + TASK_TIMEOUT) 떠나지 않는다.
// 직원이 끝내면(같은 신호) 떠난다
TEST_F(TaskCycleTest, HandoffTimeoutCallsStaffOnceAndKeepsWaiting)
{
  ctx->handoff_confirm = true;
  ctx->handoff_timeout_s = 60.0;
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY));   // 도킹 없이: 이동 5 s 뒤 loading
  run(5.5);
  ASSERT_EQ(ctx->phase, "loading");
  run(200.0);
  ASSERT_EQ(ctx->phase, "loading");
  int calls = 0;
  for (const auto & e : events) {
    if (e.state == TaskStatus::STATE_IN_PROGRESS && e.code == ErrorInfo::TASK_TIMEOUT) {
      ++calls;
      EXPECT_EQ(e.phase, "loading");
    }
  }
  EXPECT_EQ(calls, 1);
  ctx->note_handoff("task_1", "loading", clock);
  ctx->note_handoff("task_1", "unloading", clock);
  run(30.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

// 매장에서 직원을 기다리는 동안은 아직 안 실었다: 서버 취소를 받고, 작업 상한으로 실패하면 짐 없음으로 끝난다
// (다시 받으면 매장부터 - 빈 채로 테이블에 가지 않는다). 직원 신호 뒤부터 실음
TEST_F(TaskCycleTest, HandoffStallWaitIsNotLoadedUntilStaffSignals)
{
  ctx->handoff_confirm = true;
  ctx->handoff_timeout_s = 0.0;               // 호출 끔
  ctx->task_timeout_s = 100.0;
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(50.0);
  ASSERT_EQ(ctx->phase, "loading");
  EXPECT_FALSE(ctx->carrying());
  run(100.0);
  EXPECT_FALSE(ctx->busy());
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().code, ErrorInfo::TASK_TIMEOUT);
  EXPECT_EQ(events.back().phase, "loading");
  EXPECT_TRUE(ctx->held_cargo.empty());
  events.clear();
  ctx->task_timeout_s = 1800.0;
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(10.0);
  EXPECT_EQ(phases().front(), P + "move_to_pickup");
  ASSERT_EQ(ctx->phase, "loading");
  ctx->note_handoff("task_1", "loading", clock);
  run(3.0);
  EXPECT_EQ(ctx->phase, "move_to_dropoff");
  EXPECT_TRUE(ctx->carrying());
}

// 매장에서 기다리는 중 서버 취소: 아직 안 실었으니 받는다 (노드의 carrying 확인을 지난다) → 기다림을 끝내고 FAILED
TEST_F(TaskCycleTest, HandoffWaitFailsWhenTaskCanceled)
{
  ctx->handoff_confirm = true;
  ctx->assign(make_task("task_3", Task::TYPE_DELIVERY));
  run(10.0);
  ASSERT_EQ(ctx->phase, "loading");
  EXPECT_FALSE(ctx->carrying());
  ASSERT_TRUE(amr_bt::cancel_task(tree, *ctx, "task_3", amr_bt::canceled_error()));
  EXPECT_EQ(events.back().state, TaskStatus::STATE_FAILED);
  EXPECT_EQ(events.back().phase, "loading");
  EXPECT_FALSE(ctx->busy());
  EXPECT_TRUE(ctx->held_cargo.empty());
}

// #396: 실은 채 실패한 배송을 다시 받으면 픽업을 건너뛰고, 내리기에서 사람 신호를 기다린다
TEST_F(TaskCycleTest, HandoffRetryOfLoadedDeliveryWaitsAtDropoff)
{
  ctx->handoff_confirm = true;
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(7.0);
  ctx->note_handoff("task_1", "loading", clock);
  run(4.0);
  ASSERT_EQ(ctx->phase, "move_to_dropoff");
  nav.outcomes = {ActionStatus{}, failed(ErrorInfo::NAV_NO_PATH, "x"), failed(ErrorInfo::NAV_NO_PATH, "x"),
    failed(ErrorInfo::NAV_NO_PATH, "x")};
  run(60.0);
  ASSERT_FALSE(ctx->busy());
  ASSERT_EQ(ctx->held_cargo, "task_1");
  nav.outcomes.clear();
  events.clear();
  ctx->assign(make_task("task_1", Task::TYPE_DELIVERY, "stall_1", "t05"));
  run(60.0);
  ASSERT_EQ(ctx->phase, "unloading");
  EXPECT_EQ(phases().front(), P + "move_to_dropoff");
  ctx->note_handoff("task_1", "unloading", clock);
  run(10.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

// 충전은 Dwell을 쓰지 않아 켜도 그대로다 (복귀도)
TEST_F(TaskCycleTest, HandoffDoesNotAffectReturn)
{
  ctx->handoff_confirm = true;
  ctx->assign(make_task("r", Task::TYPE_RETURN));
  run(30.0);
  EXPECT_EQ(events.back().state, TaskStatus::STATE_COMPLETED);
}

TEST(HandoffSignalTest, ParsesContractShape)
{
  const auto s = amr_bt::parse_handoff(
    R"({"robot_id": "amr_03", "task_id": "kiosk_t05_ab12cd34_stall_1", "phase": "unloading", "by": "guest", "station": "t05"})");
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(s->robot_id, "amr_03");
  EXPECT_EQ(s->task_id, "kiosk_t05_ab12cd34_stall_1");
  EXPECT_EQ(s->phase, "unloading");
  EXPECT_EQ(s->by, "guest");
  EXPECT_EQ(s->station, "t05");
  EXPECT_FALSE(amr_bt::parse_handoff(R"({"robot_id": "amr_03", "task_id": "x", "phase": "docking"})"));
  EXPECT_FALSE(amr_bt::parse_handoff(R"({"task_id": "x", "phase": "loading"})"));
  EXPECT_FALSE(amr_bt::parse_handoff("not json"));
}

TEST(HandoffSignalTest, OldSignalsAreForgotten)
{
  amr_bt::TaskContext ctx;
  ctx.note_handoff("a", "loading", 0.0);
  ctx.note_handoff("a", "loading", 5.0);      // 두 번 눌러도 처음 시각
  EXPECT_DOUBLE_EQ(ctx.handoff_done.at("a/loading"), 0.0);
  ctx.note_handoff("b", "loading", 700.0);
  EXPECT_EQ(ctx.handoff_done.count("a/loading"), 0u);
  EXPECT_EQ(ctx.handoff_done.count("b/loading"), 1u);
}

TEST(BatteryTest, DrainsAndCharges)
{
  amr_bt::BatteryConfig cfg;
  cfg.initial_percent = 50.0;
  cfg.move_per_m = 0.1;
  cfg.idle_per_s = 0.01;
  cfg.charge_per_s = 1.0;
  amr_bt::Battery b(cfg);
  b.update(10.0, 20.0, false);            // 20 m × 0.1 + 10 s × 0.01 = 2.1 %
  EXPECT_NEAR(b.percent(), 47.9, 1e-9);
  b.update(10.0, 0.0, true);              // 충전 10 %
  EXPECT_NEAR(b.percent(), 57.9, 1e-9);
  b.update(100.0, 0.0, true);
  EXPECT_DOUBLE_EQ(b.percent(), 100.0);   // 상한
  b.update(1.0, 5000.0, false);
  EXPECT_DOUBLE_EQ(b.percent(), 0.0);     // 하한
  b.update(-1.0, 10.0, false);            // 시간이 거꾸로면 무시
  EXPECT_DOUBLE_EQ(b.percent(), 0.0);
}

// 하연 리뷰 3: 동작 노드가 ctx.fail(code, …)로 남긴 오류 코드가 FAILED 보고에 실린다
TEST(FailTaskTest, FailureCarriesErrorCode)
{
  auto ctx = std::make_shared<amr_bt::TaskContext>();
  std::vector<ErrorInfo> errors;
  ctx->now = []() {return 0.0;};
  ctx->report = [&errors](uint8_t state, const std::string &, const ErrorInfo & error, bool) {
      if (state == TaskStatus::STATE_FAILED) {
        errors.push_back(error);
      }
    };
  BT::BehaviorTreeFactory factory;
  amr_bt::register_nodes(factory, ctx);
  auto tree = factory.createTreeFromText(R"(
    <root main_tree_to_execute="T"><BehaviorTree ID="T">
      <Sequence><WaitForTask/>
        <Fallback>
          <Sequence><ReportPhase phase="move_to_pickup"/><AlwaysFailure/></Sequence>
          <FailTask/>
        </Fallback>
      </Sequence>
    </BehaviorTree></root>)");
  Task t;
  t.task_id = "fail_1";
  ctx->assign(t);
  ctx->fail(ErrorInfo::NAV_TIMEOUT, "goal not reached in time");
  tree.tickRoot();
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].code, ErrorInfo::NAV_TIMEOUT);
  EXPECT_EQ(errors[0].message, "goal not reached in time");
  EXPECT_FALSE(ctx->busy());
}

}  // namespace
