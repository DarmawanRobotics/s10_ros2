// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// Taking control on a drive command: every rule of plan_take_control, the state check after
// the usage mode step and the gait a take sets.
#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "deep_protocol/control.hpp"
#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"

namespace dp = deep_protocol;

namespace
{

const dp::Velocity kForward{0.3, 0.0, 0.0};

// Stood up by another tool: RL control, the regular usage mode, the basic gait, at rest.
dp::RobotState standing_regular()
{
  dp::RobotState s;
  s.have_basic = true;
  s.have_motion = true;
  s.motion_state = 17;
  s.usage_mode = dp::usage_mode::kRegular;
  s.gait = dp::gait::kBasic;
  return s;
}

// Linked, enabled, idle, no failure.
dp::TakeControlContext ready()
{
  dp::TakeControlContext c;
  c.linked = true;
  return c;
}

class TakeControl : public ::testing::Test
{
protected:
  void SetUp() override
  {
    s10_ = dp::find_model("s10");
    m20s_ = dp::find_model("m20s");
    ASSERT_NE(s10_, nullptr);
    ASSERT_NE(m20s_, nullptr);
  }

  dp::TakeControlPlan plan(
    const dp::RobotState & state, const dp::Velocity & command = kForward,
    const dp::TakeControlContext & context = ready()) const
  {
    return dp::plan_take_control(state, *s10_, command, context);
  }

  // Refused with exactly `reason`.
  void expect_refused(const dp::TakeControlPlan & p, const std::string & reason) const
  {
    EXPECT_FALSE(p.take);
    EXPECT_FALSE(p.gait.has_value());
    EXPECT_EQ(p.reason, reason);
  }

  const dp::ModelInfo * s10_{nullptr};
  const dp::ModelInfo * m20s_{nullptr};
};

}  // namespace

TEST_F(TakeControl, DriveCommandWhileStandingTakesIt)
{
  const auto p = plan(standing_regular());
  EXPECT_TRUE(p.take);
  ASSERT_TRUE(p.gait.has_value());
  EXPECT_EQ(*p.gait, dp::gait::kFlatNavigation);
  EXPECT_EQ(p.reason, "");

  auto s = standing_regular();
  s.motion_state = 1;  // stand, before RL control
  EXPECT_TRUE(plan(s).take);
  s.usage_mode = dp::usage_mode::kAssist;
  EXPECT_TRUE(plan(s).take);
}

TEST_F(TakeControl, NavigationGaitForTheRobotsGait)
{
  auto s = standing_regular();
  s.gait = dp::gait::kStairRegular;
  ASSERT_TRUE(plan(s).gait.has_value());
  EXPECT_EQ(*plan(s).gait, dp::gait::kStairNavigation);

  for (int code : {dp::gait::kFlatNavigation, dp::gait::kStairNavigation}) {
    s.gait = code;
    const auto p = plan(s);
    EXPECT_TRUE(p.take) << code;
    EXPECT_FALSE(p.gait.has_value()) << code;  // a navigation gait already: kept
  }

  EXPECT_EQ(dp::navigation_gait_for(dp::gait::kBasic), dp::gait::kFlatNavigation);
  EXPECT_EQ(dp::navigation_gait_for(dp::gait::kHighObstacle), dp::gait::kFlatNavigation);
  EXPECT_EQ(dp::navigation_gait_for(dp::gait::kStairRegular), dp::gait::kStairNavigation);
  EXPECT_EQ(dp::navigation_gait_for(0), dp::gait::kFlatNavigation);  // no gait reported
  EXPECT_FALSE(dp::navigation_gait_for(dp::gait::kFlatNavigation).has_value());
  EXPECT_FALSE(dp::navigation_gait_for(dp::gait::kStairNavigation).has_value());
}

TEST_F(TakeControl, OffByTheParameter)
{
  auto c = ready();
  c.enabled = false;
  expect_refused(
    plan(standing_regular(), kForward, c),
    "control not held: stand_up or control_right (take_control_on_cmd_vel is false)");
}

TEST_F(TakeControl, NeedsTheLinkAndABasicStatus)
{
  auto c = ready();
  c.linked = false;
  expect_refused(plan(standing_regular(), kForward, c), "no link to the robot");

  dp::RobotState none;  // linked, no report yet: idle, usage mode -1
  none.have_motion = true;
  expect_refused(plan(none), "no basic status from the robot yet");
}

TEST_F(TakeControl, NothingToTakeInTheNavigationMode)
{
  auto s = standing_regular();
  s.usage_mode = dp::usage_mode::kNavigation;
  expect_refused(plan(s), "in the Navigation usage mode already");
}

TEST_F(TakeControl, NearZeroCommandNeverTakesIt)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::string at_rest = "control not held: the next drive command takes it";
  for (const auto & v : {dp::Velocity{0.0, 0.0, 0.0}, dp::Velocity{0.05, -0.02, 0.03},
      dp::Velocity{dp::kDriveCommand, -dp::kDriveCommand, dp::kDriveCommand},
      dp::Velocity{nan, nan, nan}})
  {
    expect_refused(plan(standing_regular(), v), at_rest);
  }
  const double above = dp::kDriveCommand + 0.01;
  for (const auto & v : {dp::Velocity{above, 0.0, 0.0}, dp::Velocity{-above, 0.0, 0.0},
      dp::Velocity{0.0, above, 0.0}, dp::Velocity{0.0, 0.0, -above}})
  {
    EXPECT_TRUE(plan(standing_regular(), v).take) << v.vx << " " << v.vy << " " << v.wz;
  }
}

TEST_F(TakeControl, OnlyWhileStanding)
{
  auto s = standing_regular();
  s.motion_state = 4;
  expect_refused(plan(s), "not standing (sit): stand_up first");
  s.motion_state = -2;
  expect_refused(plan(s), "not standing (soft emergency stop): stand_up first");
  s.motion_state = 0;
  expect_refused(plan(s), "not standing (idle): stand_up first");
  s.motion_state = 2;
  expect_refused(plan(s), "not standing (joint damping): stand_up first");
  s.motion_state = 3;
  expect_refused(plan(s), "not standing (power-on damping): stand_up first");
}

TEST_F(TakeControl, NotWithTheHardwareEmergencyStop)
{
  auto s = standing_regular();
  s.hard_estop = 1;
  expect_refused(plan(s), "hardware emergency stop pressed");
}

TEST_F(TakeControl, NotWhileAnotherControllerMovesTheRobot)
{
  const std::string moves = "the robot moves (another controller drives it)";
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double fast = dp::kStoppedSpeed + 0.01;
  auto s = standing_regular();
  s.linear_x = fast;
  expect_refused(plan(s), moves);
  s = standing_regular();
  s.linear_y = -fast;
  expect_refused(plan(s), moves);
  s = standing_regular();
  s.angular_z = fast;
  expect_refused(plan(s), moves);
  s = standing_regular();
  s.linear_x = nan;  // unknown counts as moving
  expect_refused(plan(s), moves);

  s = standing_regular();
  s.linear_x = dp::kStoppedSpeed;  // noise of a robot at rest
  s.angular_z = -dp::kStoppedSpeed;
  EXPECT_TRUE(plan(s).take);

  s = standing_regular();
  s.have_motion = false;  // no speed measured yet
  expect_refused(plan(s), "no motion report from the robot yet");
}

TEST_F(TakeControl, NeverDuringTheVendorsChargeTask)
{
  // The robot's charge task runs, a dock call waits for it, or it ended within the settle time:
  // the take refuses with the guard's reason, before every rule but the link.
  const std::string charging =
    "the vendor's auto-charge runs (charging): hands off until it ends; undock leaves the dock";
  auto c = ready();
  c.hands_off = charging;
  expect_refused(plan(standing_regular(), kForward, c), charging);
  auto s = standing_regular();
  s.usage_mode = dp::usage_mode::kNavigation;  // the vendor's task sets it
  expect_refused(plan(s, kForward, c), charging);
  c.unfinished = true;
  expect_refused(plan(s, kForward, c), charging);
  c.hands_off = "the vendor's charge task ended: hands off for 2.0 s more";
  expect_refused(plan(standing_regular(), kForward, c), c.hands_off);
  c.linked = false;
  expect_refused(plan(standing_regular(), kForward, c), "no link to the robot");
  c = ready();
  c.hands_off = "";
  EXPECT_TRUE(plan(standing_regular(), kForward, c).take);
}

TEST_F(TakeControl, NotDuringAnotherSequence)
{
  auto c = ready();
  c.busy = true;
  expect_refused(plan(standing_regular(), kForward, c), "busy: a stand, sit or gait call runs");
}

TEST_F(TakeControl, OneTryPerRetryPeriodAfterAFailure)
{
  auto c = ready();
  c.retry_period = 2.0;
  c.since_failure = 0.5;
  expect_refused(plan(standing_regular(), kForward, c), "next take in 1.5 s (a take failed)");
  c.since_failure = 1.99;
  EXPECT_FALSE(plan(standing_regular(), kForward, c).take);
  c.since_failure = 2.0;
  EXPECT_TRUE(plan(standing_regular(), kForward, c).take);
  c.since_failure = std::numeric_limits<double>::infinity();  // none yet
  EXPECT_TRUE(plan(standing_regular(), kForward, c).take);
  c.retry_period = 0.0;
  c.since_failure = 0.0;
  EXPECT_TRUE(plan(standing_regular(), kForward, c).take);
}

TEST_F(TakeControl, NoneAfterAnEmergencyStopUntilStandUpOrControlRight)
{
  // However long ago, and before the robot reports the soft emergency stop (still RL control).
  auto c = ready();
  c.estopped = true;
  const std::string estop = "emergency_stop was called: stand_up or control_right first";
  expect_refused(plan(standing_regular(), kForward, c), estop);
  c.retry_period = 0.0;
  expect_refused(plan(standing_regular(), kForward, c), estop);
  auto s = standing_regular();
  s.motion_state = -2;
  expect_refused(plan(s, kForward, c), estop);
  c.estopped = false;  // stand_up or control_right since
  EXPECT_TRUE(plan(standing_regular(), kForward, c).take);
}

TEST_F(TakeControl, WaitsForTheReportsAfterAServiceCall)
{
  // The state still shows the robot standing at rest: it is from before the call.
  auto c = ready();
  c.reports_pending = true;
  expect_refused(
    plan(standing_regular(), kForward, c),
    "waiting for the robot's report after a service call");
  c.reports_pending = false;
  auto s = standing_regular();
  s.motion_state = 4;  // the report after the sit
  expect_refused(plan(s, kForward, c), "not standing (sit): stand_up first");
}

TEST_F(TakeControl, NeedsARecentMotionReport)
{
  auto c = ready();
  c.motion_age = dp::kMotionReportAge + 0.1;
  expect_refused(plan(standing_regular(), kForward, c), "no motion report for 0.6 s");
  c.motion_age = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(plan(standing_regular(), kForward, c).take);
  c.motion_age = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(plan(standing_regular(), kForward, c).take);
  c.motion_age = dp::kMotionReportAge;
  EXPECT_TRUE(plan(standing_regular(), kForward, c).take);
}

TEST_F(TakeControl, AnUnfinishedTakeIsTakenAgainInTheNavigationMode)
{
  // A take set the Navigation usage mode, then failed or stopped: cmd_vel is dropped till a
  // take finishes, so the next one runs from the Navigation usage mode, by the same rules.
  auto s = standing_regular();
  s.usage_mode = dp::usage_mode::kNavigation;
  auto c = ready();
  c.unfinished = true;
  auto p = plan(s, kForward, c);
  EXPECT_TRUE(p.take);
  ASSERT_TRUE(p.gait.has_value());
  EXPECT_EQ(*p.gait, dp::gait::kFlatNavigation);  // the gait step failed: again
  s.gait = dp::gait::kFlatNavigation;
  p = plan(s, kForward, c);
  EXPECT_TRUE(p.take);
  EXPECT_FALSE(p.gait.has_value());

  c.since_failure = 0.5;
  expect_refused(plan(s, kForward, c), "next take in 1.5 s (a take failed)");
  c.since_failure = std::numeric_limits<double>::infinity();
  expect_refused(plan(s, dp::Velocity{}, c), "control not held: the next drive command takes it");
  s.linear_x = 0.3;
  expect_refused(plan(s, kForward, c), "the robot moves (another controller drives it)");
  c.estopped = true;  // stopped by emergency_stop
  expect_refused(
    plan(s, kForward, c), "emergency_stop was called: stand_up or control_right first");
}

TEST_F(TakeControl, ReasonIsTheFirstRuleThatFails)
{
  auto s = standing_regular();
  s.motion_state = 4;
  s.hard_estop = 1;
  s.linear_x = 1.0;
  auto c = ready();
  c.since_failure = 0.0;
  c.motion_age = 1.0;
  const dp::Velocity zero{};
  EXPECT_EQ(plan(s, zero, c).reason, "hardware emergency stop pressed");
  c.reports_pending = true;
  EXPECT_EQ(
    plan(s, zero, c).reason, "waiting for the robot's report after a service call");
  c.estopped = true;
  EXPECT_EQ(plan(s, zero, c).reason, "emergency_stop was called: stand_up or control_right first");
  c.busy = true;
  EXPECT_EQ(plan(s, zero, c).reason, "busy: a stand, sit or gait call runs");
  c.enabled = false;
  EXPECT_EQ(
    plan(s, zero, c).reason,
    "control not held: stand_up or control_right (take_control_on_cmd_vel is false)");
  c.hands_off = "dock called: hands off until the robot reports its charge task";
  EXPECT_EQ(plan(s, zero, c).reason, c.hands_off);
  c.linked = false;
  EXPECT_EQ(plan(s, zero, c).reason, "no link to the robot");

  s = standing_regular();
  c = ready();
  c.since_failure = 0.0;
  c.motion_age = 1.0;
  EXPECT_EQ(plan(s, kForward, c).reason, "no motion report for 1.0 s");
  c.motion_age = 0.0;
  EXPECT_EQ(plan(s, kForward, c).reason, "next take in 2.0 s (a take failed)");

  s.motion_state = -2;  // after emergency_stop: stand_up first, also once the retry period is over
  c = ready();
  c.since_failure = 0.1;
  EXPECT_EQ(plan(s, kForward, c).reason, "not standing (soft emergency stop): stand_up first");
}

TEST_F(TakeControl, StateCheckAfterTheUsageMode)
{
  // After the usage mode step: navigation, still standing at rest; the gait may follow, or the
  // take finishes with the robot's navigation gait.
  auto s = standing_regular();
  s.usage_mode = dp::usage_mode::kNavigation;
  EXPECT_EQ(dp::take_control_blocker(s, *s10_), "");
  s.motion_state = -2;  // emergency_stop came in between
  EXPECT_EQ(
    dp::take_control_blocker(s, *s10_), "not standing (soft emergency stop): stand_up first");
  s.motion_state = 4;  // sat down (the report after a sit came late)
  s.gait = dp::gait::kFlatNavigation;
  EXPECT_EQ(dp::take_control_blocker(s, *s10_), "not standing (sit): stand_up first");
  s = standing_regular();
  s.hard_estop = 1;
  EXPECT_EQ(dp::take_control_blocker(s, *s10_), "hardware emergency stop pressed");
  s = standing_regular();
  s.angular_z = 0.3;
  EXPECT_EQ(
    dp::take_control_blocker(s, *s10_), "the robot moves (another controller drives it)");
  s = standing_regular();
  s.have_basic = false;  // reconnected meanwhile: no report on the new connection yet
  s.have_motion = false;
  EXPECT_EQ(dp::take_control_blocker(s, *s10_), "no basic status from the robot yet");
}

TEST_F(TakeControl, SameRulesOnTheM20S)
{
  auto s = standing_regular();
  EXPECT_TRUE(dp::plan_take_control(s, *m20s_, kForward, ready()).take);
  s.motion_state = 2;  // joint damping: the M20 S soft stop
  EXPECT_EQ(
    dp::plan_take_control(s, *m20s_, kForward, ready()).reason,
    "not standing (joint damping): stand_up first");
}
