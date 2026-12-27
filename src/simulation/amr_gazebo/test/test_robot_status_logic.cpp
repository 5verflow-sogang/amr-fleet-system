// 로봇 위 상태 표시: 관제 토픽 값 → 상태 (include/amr_gazebo/robot_status_logic.hpp)
#include <gtest/gtest.h>

#include "amr_gazebo/robot_status_logic.hpp"

using namespace amr_gazebo::status;

namespace
{
Inputs busy(uint8_t type, const std::string & phase)
{
  Inputs in;
  in.have_state = true;
  in.mode = MODE_BUSY;
  in.battery = 63.0;
  in.current_task_id = "task_1";
  in.have_task = true;
  in.task_type = type;
  in.pickup = type == TYPE_COLLECT ? "t05" : "stall_3";
  in.dropoff = type == TYPE_COLLECT ? "return_1" : "t05";
  in.have_status = true;
  in.task_state = STATE_IN_PROGRESS;
  in.phase = phase;
  return in;
}
}  // namespace

TEST(RobotStatus, NoNewsIsIdle)
{
  EXPECT_EQ(decide(Inputs{}).state, "idle");
  Inputs in;
  in.have_state = true;
  EXPECT_EQ(decide(in).state, "idle");
}

TEST(RobotStatus, DeliveryFlow)
{
  auto d = decide(busy(TYPE_DELIVERY, "move_to_pickup"));
  EXPECT_EQ(d.state, "go_pickup");
  EXPECT_EQ(d.dest, "stall_3");
  d = decide(busy(TYPE_DELIVERY, "loading"));
  EXPECT_EQ(d.state, "load_food");
  EXPECT_EQ(d.dest, "stall_3");
  d = decide(busy(TYPE_DELIVERY, "move_to_dropoff"));
  EXPECT_EQ(d.state, "deliver");
  EXPECT_EQ(d.dest, "t05");
  d = decide(busy(TYPE_DELIVERY, "unloading"));
  EXPECT_EQ(d.state, "unload_food");
  EXPECT_EQ(d.dest, "t05");
  // 수락 직후 (PENDING, 단계 없음) = 받으러 가는 중
  auto in = busy(TYPE_DELIVERY, "");
  in.task_state = STATE_PENDING;
  EXPECT_EQ(decide(in).state, "go_pickup");
}

TEST(RobotStatus, DockingFollowsPreviousMove)
{
  // 매장 앞 docking = 아직 받으러 가는 중 (12/5 재생 확인 전엔 '배달 중 → 테이블'이 떴다)
  auto in = busy(TYPE_DELIVERY, "docking");
  in.prev_phase = "move_to_pickup";
  auto d = decide(in);
  EXPECT_EQ(d.state, "go_pickup");
  EXPECT_EQ(d.dest, "stall_3");
  in.prev_phase = "";                     // 앞 단계를 못 받았어도 (중간에 켜짐) 받는 쪽으로
  EXPECT_EQ(decide(in).state, "go_pickup");
  in.prev_phase = "move_to_dropoff";      // 테이블 앞 docking = 배달 중
  d = decide(in);
  EXPECT_EQ(d.state, "deliver");
  EXPECT_EQ(d.dest, "t05");
  auto c = busy(TYPE_COLLECT, "docking");
  c.prev_phase = "move_to_dropoff";
  EXPECT_EQ(decide(c).state, "go_return");
  c.prev_phase = "move_to_pickup";
  EXPECT_EQ(decide(c).state, "go_collect");
  // docking 중 사람 앞 기다림도 띄운다
  in.yield_active = true;
  EXPECT_EQ(decide(in).state, "yield");
}

TEST(RobotStatus, CollectFlow)
{
  EXPECT_EQ(decide(busy(TYPE_COLLECT, "move_to_pickup")).state, "go_collect");
  EXPECT_EQ(decide(busy(TYPE_COLLECT, "loading")).state, "load_dishes");
  auto d = decide(busy(TYPE_COLLECT, "move_to_dropoff"));
  EXPECT_EQ(d.state, "go_return");
  EXPECT_EQ(d.dest, "return_1");
  EXPECT_EQ(decide(busy(TYPE_COLLECT, "unloading")).state, "unload_dishes");
}

TEST(RobotStatus, ChargeAndReturn)
{
  auto d = decide(busy(TYPE_CHARGE, "move_to_dropoff"));
  EXPECT_EQ(d.state, "go_charge");
  EXPECT_EQ(d.battery_cell, 65);
  EXPECT_EQ(decide(busy(TYPE_CHARGE, "docking")).state, "docking");
  EXPECT_EQ(decide(busy(TYPE_CHARGE, "charging")).state, "charging");
  auto in = busy(TYPE_CHARGE, "charging");
  in.mode = MODE_CHARGING;
  in.current_task_id.clear();
  EXPECT_EQ(decide(in).state, "charging");
  EXPECT_EQ(decide(busy(TYPE_RETURN, "move_to_dropoff")).state, "go_wait");
}

TEST(RobotStatus, FinishedTaskIsIdle)
{
  auto in = busy(TYPE_DELIVERY, "unloading");
  in.task_state = STATE_COMPLETED;
  EXPECT_EQ(decide(in).state, "idle");
  in.task_state = STATE_FAILED;
  EXPECT_EQ(decide(in).state, "idle");
}

TEST(RobotStatus, PeopleFirst)
{
  auto in = busy(TYPE_DELIVERY, "move_to_dropoff");
  in.yield_active = true;
  EXPECT_EQ(decide(in).state, "yield");
  // 싣는 중에는 사람 앞 기다림을 띄우지 않는다 (사람이 옆에 있는 것이 정상)
  in.phase = "loading";
  EXPECT_EQ(decide(in).state, "load_food");
  in.phase = "move_to_dropoff";
  in.stop_reason = "WAIT_GUEST";
  in.stop_detail = "직원 호출: 62 s";
  EXPECT_EQ(decide(in).state, "staff_call");
  in.stop_reason = "BLOCKED";
  EXPECT_EQ(decide(in).state, "stuck");
  in.mode = MODE_ESTOP;
  EXPECT_EQ(decide(in).state, "stopped");
}

TEST(RobotStatus, HandoffTimeoutCallsStaff)
{
  // 사람 신호를 60 s 넘게 못 받으면 IN_PROGRESS + 오류 코드 (table-kiosk handoff_timeout) → 직원을 불렀어요
  auto in = busy(TYPE_DELIVERY, "unloading");
  in.error_code = 204;
  EXPECT_EQ(decide(in).state, "staff_call");
  in.phase = "move_to_dropoff";   // 가는 중의 오류 코드는 표시를 바꾸지 않는다 (재시도 중)
  EXPECT_EQ(decide(in).state, "deliver");
}

TEST(RobotStatus, UnknownTaskContent)
{
  auto in = busy(TYPE_DELIVERY, "move_to_dropoff");
  in.have_task = false;
  auto d = decide(in);
  EXPECT_EQ(d.state, "deliver");
  EXPECT_TRUE(d.dest.empty());
}

TEST(RobotStatus, BatteryCell)
{
  EXPECT_EQ(battery_cell(63.0, 5), 65);
  EXPECT_EQ(battery_cell(62.4, 5), 60);
  EXPECT_EQ(battery_cell(104.0, 5), 100);
  EXPECT_EQ(battery_cell(-1.0, 5), -1);
}

TEST(RobotStatus, YieldFilter)
{
  YieldFilter f(1.0, 2.0);
  EXPECT_FALSE(f.update(true, 0.0));
  EXPECT_FALSE(f.update(true, 0.5));   // 스치는 사람은 안 띄운다
  EXPECT_TRUE(f.update(true, 1.0));
  EXPECT_TRUE(f.update(false, 2.5));   // 풀린 뒤 2 s 남김
  EXPECT_FALSE(f.update(false, 3.1));
  EXPECT_FALSE(f.update(true, 3.2));   // 다시 1 s 기다림
}
