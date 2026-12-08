// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// Hands off during the vendor's auto-charge: every Charge value, the dock call until the robot
// reports its task, the settle time after it, a refused dock, a robot that reports no Charge.
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "deep_protocol/charge.hpp"
#include "deep_protocol/state.hpp"

namespace dp = deep_protocol;
using dp::ChargeTask;

TEST(ChargeGuard, NoTaskHandsOn)
{
  dp::ChargeGuard guard;
  EXPECT_EQ(guard.task(0.0), ChargeTask::kNone);  // nothing reported yet
  EXPECT_EQ(guard.reason(0.0), "");
  guard.report(0, 1.0);
  EXPECT_EQ(guard.task(1.0), ChargeTask::kNone);
  EXPECT_EQ(guard.reason(1.0), "");
  EXPECT_EQ(guard.charge(), 0);
  EXPECT_DOUBLE_EQ(guard.settle_sec(), dp::kChargeSettle);
}

TEST(ChargeGuard, EveryChargeButIdleIsATask)
{
  const std::vector<std::pair<int, std::string>> cases = {
    {1, "the vendor's auto-charge runs (docking): hands off until it ends; undock stops it"},
    {2, "the vendor's auto-charge runs (charging): hands off until it ends; undock leaves the "
      "dock"},
    {3, "the vendor's auto-charge runs (undocking): hands off until it ends"},
    {4, "the vendor's charge task is in error: hands off until it is cleared with the vendor "
      "remote or app"},
    {5, "the vendor's auto-charge runs (on the dock, no current): hands off until it ends; "
      "undock leaves the dock"},
    {6, "the robot charges by cable: hands off until it reports idle"},
    {7, "the robot reports Charge 7: hands off until it reports idle"},
  };
  for (const auto & [charge, reason] : cases) {
    dp::ChargeGuard guard;
    guard.report(charge, 10.0);
    EXPECT_EQ(guard.task(10.0), ChargeTask::kRunning) << charge;
    EXPECT_EQ(guard.task(1e6), ChargeTask::kRunning) << charge;  // as long as it is reported
    EXPECT_EQ(guard.reason(10.0), reason) << charge;
  }
}

TEST(ChargeGuard, SettleTimeAfterTheTask)
{
  dp::ChargeGuard guard(5.0);
  guard.report(2, 0.0);
  guard.report(3, 100.0);  // leaving the dock
  EXPECT_EQ(guard.task(101.0), ChargeTask::kRunning);
  guard.report(0, 120.0);  // idle again: the robot still switches its usage mode
  EXPECT_EQ(guard.task(120.0), ChargeTask::kSettling);
  EXPECT_EQ(guard.reason(120.0), "the vendor's charge task ended: hands off for 5.0 s more");
  guard.report(0, 122.0);  // more idle reports do not extend it
  EXPECT_EQ(guard.task(124.9), ChargeTask::kSettling);
  EXPECT_EQ(guard.reason(124.9), "the vendor's charge task ended: hands off for 0.1 s more");
  EXPECT_EQ(guard.task(125.0), ChargeTask::kNone);
  EXPECT_EQ(guard.reason(125.0), "");

  guard.report(1, 130.0);  // a new task during or after the settle time
  EXPECT_EQ(guard.task(130.0), ChargeTask::kRunning);
  guard.report(0, 131.0);
  EXPECT_EQ(guard.task(135.9), ChargeTask::kSettling);
  EXPECT_EQ(guard.task(136.0), ChargeTask::kNone);

  dp::ChargeGuard none(0.0);  // no settle time
  none.report(1, 0.0);
  none.report(0, 1.0);
  EXPECT_EQ(none.task(1.0), ChargeTask::kNone);
}

TEST(ChargeGuard, DockHoldsUntilTheRobotReportsItsTask)
{
  dp::ChargeGuard guard(5.0);
  guard.report(0, 0.0);
  guard.dock_sent(1.0);  // before Charge 1 leaves
  EXPECT_EQ(guard.task(1.0), ChargeTask::kDockCalled);
  EXPECT_EQ(guard.reason(1.0), "dock called: hands off until the robot reports its charge task");
  guard.dock_answered(false, 2.0);  // accepted
  guard.report(0, 2.5);  // the state from before the task
  guard.report(0, 7.0);
  EXPECT_EQ(guard.task(7.0), ChargeTask::kDockCalled);
  guard.report(1, 7.4);
  EXPECT_EQ(guard.task(7.4), ChargeTask::kRunning);
  guard.report(2, 60.0);
  EXPECT_EQ(guard.task(60.0), ChargeTask::kRunning);
  guard.report(0, 600.0);  // cancelled or left the dock
  EXPECT_EQ(guard.task(600.0), ChargeTask::kSettling);
  EXPECT_EQ(guard.task(605.0), ChargeTask::kNone);
}

TEST(ChargeGuard, AcceptedDockWithoutATaskEndsAfterTheSettleTime)
{
  dp::ChargeGuard guard(5.0);
  guard.report(0, 0.0);
  guard.dock_sent(1.0);
  guard.dock_answered(false, 2.0);  // accepted or no answer
  guard.report(0, 7.0);
  EXPECT_EQ(guard.task(7.0), ChargeTask::kDockCalled);
  guard.report(0, 7.1);  // idle for more than the settle time after the answer: no task started
  EXPECT_EQ(guard.task(7.1), ChargeTask::kNone);

  dp::ChargeGuard silent(5.0);  // only a report ends it: none come while the link is down
  silent.report(0, 0.0);
  silent.dock_sent(1.0);
  silent.dock_answered(false, 2.0);
  EXPECT_EQ(silent.task(60.0), ChargeTask::kDockCalled);
  silent.report(1, 61.0);  // the first report after the reconnect shows the task
  EXPECT_EQ(silent.task(61.0), ChargeTask::kRunning);
}

TEST(ChargeGuard, RefusedDockStartsNoTask)
{
  dp::ChargeGuard guard(5.0);
  guard.report(0, 0.0);
  guard.dock_sent(1.0);
  guard.dock_answered(true, 2.0);  // "Not allowed operation"
  EXPECT_EQ(guard.task(2.0), ChargeTask::kNone);

  guard.report(4, 3.0);  // refused because the task is in error: the reports decide
  guard.dock_sent(4.0);
  guard.dock_answered(true, 5.0);
  EXPECT_EQ(guard.task(5.0), ChargeTask::kRunning);
}

TEST(ChargeGuard, ADockCallHoldsThroughItsClear)
{
  // dock clears the vendor's task in error (Charge 2), waits for idle, then sends Charge 1:
  // hands off all along, even with no settle time and long idle reports in between.
  dp::ChargeGuard guard(0.0);
  guard.report(4, 0.0);
  guard.dock_sent(1.0);  // before Charge 2
  EXPECT_EQ(guard.task(1.0), ChargeTask::kRunning);
  guard.report(4, 1.5);
  guard.report(0, 2.0);  // cleared: idle
  EXPECT_EQ(guard.task(2.0), ChargeTask::kDockCalled);
  guard.report(0, 30.0);
  EXPECT_EQ(guard.task(30.0), ChargeTask::kDockCalled);
  EXPECT_EQ(
    guard.reason(30.0), "dock called: hands off until the robot reports its charge task");
  guard.dock_sent(30.5);  // before Charge 1
  guard.dock_answered(false, 31.0);  // accepted: held until the robot reports its task
  EXPECT_EQ(guard.task(31.0), ChargeTask::kDockCalled);
  guard.report(1, 32.0);
  EXPECT_EQ(guard.task(32.0), ChargeTask::kRunning);

  dp::ChargeGuard refused(0.0);  // Charge 1 refused again after the clear: the call ends
  refused.report(0, 0.0);
  refused.dock_sent(1.0);
  refused.report(0, 20.0);
  EXPECT_EQ(refused.task(20.0), ChargeTask::kDockCalled);
  refused.dock_answered(true, 21.0);
  EXPECT_EQ(refused.task(21.0), ChargeTask::kNone);
}

TEST(ChargeGuard, IdleReportsDoNotEndADockCallStillWaitingForItsAnswer)
{
  dp::ChargeGuard guard(5.0);
  guard.report(0, 0.0);
  guard.dock_sent(1.0);
  guard.report(0, 7.0);  // more than settle_sec after the request, no answer yet
  EXPECT_EQ(guard.task(7.0), ChargeTask::kDockCalled);
  guard.dock_answered(false, 8.0);  // then idle reports for settle_sec after the answer end it
  guard.report(0, 13.0);
  EXPECT_EQ(guard.task(13.0), ChargeTask::kDockCalled);
  guard.report(0, 13.1);
  EXPECT_EQ(guard.task(13.1), ChargeTask::kNone);
}

TEST(ChargeGuard, RobotWithoutAChargeReportHoldsTillUndock)
{
  dp::ChargeGuard guard(5.0);
  guard.report(-1, 0.0);  // the basic status has no Charge
  EXPECT_EQ(guard.task(0.0), ChargeTask::kNone);
  guard.dock_sent(1.0);
  guard.dock_answered(false, 2.0);
  guard.report(-1, 100.0);
  EXPECT_EQ(guard.task(1000.0), ChargeTask::kDockCalled);
  EXPECT_EQ(
    guard.reason(1000.0),
    "dock called, the robot reports no charge state: hands off until undock");
  guard.undock_accepted(1000.0);
  EXPECT_EQ(guard.task(1000.0), ChargeTask::kSettling);
  EXPECT_EQ(guard.task(1005.0), ChargeTask::kNone);
}

TEST(ChargeGuard, UndockFollowsTheReportsWhenTheRobotReportsCharge)
{
  dp::ChargeGuard guard(5.0);
  guard.report(2, 0.0);
  guard.undock_accepted(1.0);  // the robot leaves the dock by itself
  EXPECT_EQ(guard.task(1.0), ChargeTask::kRunning);
  guard.report(3, 2.0);
  EXPECT_EQ(guard.task(30.0), ChargeTask::kRunning);
  guard.report(0, 40.0);
  EXPECT_EQ(guard.task(44.0), ChargeTask::kSettling);
  EXPECT_EQ(guard.task(45.0), ChargeTask::kNone);

  dp::ChargeGuard idle(5.0);
  idle.report(0, 0.0);
  idle.undock_accepted(1.0);  // nothing ran: nothing held
  EXPECT_EQ(idle.task(1.0), ChargeTask::kNone);
}

TEST(ChargeGuard, ChargeNotReportedKeepsWhatIsKnown)
{
  dp::ChargeGuard guard(5.0);
  guard.report(2, 0.0);
  guard.report(-1, 1.0);
  EXPECT_EQ(guard.task(1.0), ChargeTask::kRunning);
  EXPECT_EQ(guard.charge(), 2);
}

TEST(ChargeGuard, NegativeSettleTimeIsZero)
{
  dp::ChargeGuard guard(-3.0);
  EXPECT_DOUBLE_EQ(guard.settle_sec(), 0.0);
}

TEST(ChargeTexts, TasksAndFaults)
{
  EXPECT_EQ(dp::charge_task_text(0), "idle");
  EXPECT_EQ(dp::charge_task_text(1), "docking");
  EXPECT_EQ(dp::charge_task_text(2), "charging");
  EXPECT_EQ(dp::charge_task_text(3), "undocking");
  EXPECT_EQ(dp::charge_task_text(4), "error");
  EXPECT_EQ(dp::charge_task_text(5), "on the dock, no current");
  EXPECT_EQ(dp::charge_task_text(6), "charging by cable");
  EXPECT_EQ(dp::charge_task_text(-1), "Charge -1");

  const std::vector<dp::Fault> faults = {
    {0x8306, "fs_usage_high", 3},
    {0x940A, "charge_departure_timeout", 4},
    {0x9411, "charge_motion_state_error", 4},
    {0x1008, "soft_emergency_stop", 4},
  };
  const auto charge = dp::charge_faults(faults);
  ASSERT_EQ(charge.size(), 2u);
  EXPECT_EQ(charge[0].code, 0x940A);
  EXPECT_EQ(charge[1].code, 0x9411);
  EXPECT_EQ(
    dp::faults_text(charge),
    "0x940A charge_departure_timeout (ERROR), 0x9411 charge_motion_state_error (ERROR)");
  EXPECT_TRUE(dp::charge_faults({}).empty());
}

TEST(ChargeClear, OnlyATaskInError)
{
  EXPECT_TRUE(dp::charge_clear_allowed(4));
  EXPECT_FALSE(dp::charge_clear_allowed(0));  // idle: a task just started may not show yet
  for (int busy : {1, 2, 3, 5, 6}) {  // the task runs, the robot charges or is on the dock
    EXPECT_FALSE(dp::charge_clear_allowed(busy)) << busy;
  }
  EXPECT_FALSE(dp::charge_clear_allowed(7));   // unknown
  EXPECT_FALSE(dp::charge_clear_allowed(-1));  // not reported
}

TEST(ChargeClear, RefusedAsNotAllowed)
{
  EXPECT_TRUE(dp::charge_start_not_allowed(0xE008, "Not allowed operation"));
  EXPECT_TRUE(dp::charge_start_not_allowed(0xE008, ""));
  EXPECT_TRUE(dp::charge_start_not_allowed(0xE009, "not allowed operation"));  // the text
  EXPECT_FALSE(dp::charge_start_not_allowed(0xE007, "No operation permission"));
  EXPECT_FALSE(dp::charge_start_not_allowed(0xE009, "operation failure"));
  EXPECT_FALSE(dp::charge_start_not_allowed(-1, "no answer from the robot in 3.0 s"));
}

TEST(ChargeTexts, AFaultDoesNotHideTheHandsOff)
{
  // Seen on the robot while charging: a listed WARN fault made diagnostics ERROR "fault: ...",
  // which came before WARN "control not held: <why>", so the reason never showed.
  dp::ChargeGuard guard;
  guard.report(2, 0.0);
  const std::string faults = dp::faults_text({{0x8306, "fs_usage_high", 3}});
  EXPECT_EQ(
    dp::fault_status_text(faults, guard.reason(0.0)),
    "fault: 0x8306 fs_usage_high (WARN); control not held: the vendor's auto-charge runs "
    "(charging): hands off until it ends; undock leaves the dock");
  EXPECT_EQ(dp::fault_status_text(faults, ""), "fault: 0x8306 fs_usage_high (WARN)");
}
