// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#include "deep_protocol/control.hpp"

#include <cmath>
#include <cstdio>

#include "deep_protocol/messages.hpp"

namespace deep_protocol
{

namespace
{

// Not at rest: |value| above `limit`, or not a number (unknown counts as moving).
bool moving(double value, double limit)
{
  return !(std::abs(value) <= limit);
}

// A command above kDriveCommand on one axis; not a number never drives.
bool drives(const Velocity & command)
{
  return std::abs(command.vx) > kDriveCommand || std::abs(command.vy) > kDriveCommand ||
         std::abs(command.wz) > kDriveCommand;
}

std::string seconds_text(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", value);
  return text;
}

TakeControlPlan refused(const std::string & reason)
{
  TakeControlPlan plan;
  plan.reason = reason;
  return plan;
}

}  // namespace

TakeControlPlan plan_take_control(
  const RobotState & state, const ModelInfo & model, const Velocity & command,
  const TakeControlContext & context)
{
  if (!context.linked) {
    return refused("no link to the robot");
  }
  if (!context.hands_off.empty()) {
    return refused(context.hands_off);
  }
  if (state.have_basic && state.usage_mode == usage_mode::kNavigation && !context.unfinished) {
    return refused("in the Navigation usage mode already");
  }
  if (!context.enabled) {
    return refused(
      "control not held: stand_up or control_right (take_control_on_cmd_vel is false)");
  }
  if (context.busy) {
    return refused("busy: a stand, sit or gait call runs");
  }
  if (context.estopped) {
    return refused("emergency_stop was called: stand_up or control_right first");
  }
  if (context.reports_pending) {
    return refused("waiting for the robot's report after a service call");
  }
  const auto blocker = take_control_blocker(state, model);
  if (!blocker.empty()) {
    return refused(blocker);
  }
  if (!(context.motion_age <= kMotionReportAge)) {
    return refused("no motion report for " + seconds_text(context.motion_age));
  }
  if (context.since_failure < context.retry_period) {
    return refused(
      "next take in " + seconds_text(context.retry_period - context.since_failure) +
      " (a take failed)");
  }
  if (!drives(command)) {
    return refused("control not held: the next drive command takes it");
  }
  TakeControlPlan plan;
  plan.take = true;
  plan.gait = navigation_gait_for(state.gait);
  return plan;
}

std::string take_control_blocker(const RobotState & state, const ModelInfo & model)
{
  if (!state.have_basic) {
    return "no basic status from the robot yet";
  }
  if (state.hard_estop == 1) {
    return "hardware emergency stop pressed";
  }
  if (!is_standing(model, state.motion_state)) {
    return "not standing (" + motion_state_text(state.motion_state) + "): stand_up first";
  }
  if (!state.have_motion) {
    return "no motion report from the robot yet";
  }
  if (moving(state.linear_x, kStoppedSpeed) || moving(state.linear_y, kStoppedSpeed) ||
    moving(state.angular_z, kStoppedSpeed))
  {
    return "the robot moves (another controller drives it)";
  }
  return "";
}

std::optional<int> navigation_gait_for(int gait_code)
{
  switch (gait_code) {
    case gait::kFlatNavigation:
    case gait::kStairNavigation:
      return std::nullopt;
    case gait::kStairRegular:
      return gait::kStairNavigation;
    default:
      return gait::kFlatNavigation;
  }
}

}  // namespace deep_protocol
