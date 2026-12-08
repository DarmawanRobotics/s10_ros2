// When a drive command takes control by itself: the decision, free of ROS and of the link.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// The velocity command works only in the Navigation usage mode. A robot stood up by the vendor
// remote or another tool stands in the regular mode, where the driver drops cmd_vel; a drive
// command then takes control when that is safe: usage mode navigation, then a navigation gait
// when the robot has none. The command itself is dropped; the next ones drive.
#ifndef DEEP_PROTOCOL__CONTROL_HPP_
#define DEEP_PROTOCOL__CONTROL_HPP_

#include <limits>
#include <optional>
#include <string>

#include "deep_protocol/model.hpp"
#include "deep_protocol/motion.hpp"
#include "deep_protocol/state.hpp"

namespace deep_protocol
{

// m/s, rad/s: a measured speed above this on one axis: the robot moves (no gait switch, no take).
constexpr double kStoppedSpeed = 0.05;
// m/s, rad/s: a command above this on one axis drives. At or below it on every axis it is a
// stick at rest or noise, which never takes control.
constexpr double kDriveCommand = 0.1;
// s: an older motion report does not show whether the robot moves (no take).
constexpr double kMotionReportAge = 0.5;

// What the driver knows besides the robot's state.
struct TakeControlContext
{
  bool enabled{true};    // take_control_on_cmd_vel
  bool linked{false};    // status reports arrive
  // Why the driver keeps its hands off the robot (the vendor's charge task, ChargeGuard); ""
  // when it does not.
  std::string hands_off;
  bool busy{false};      // a stand, sit, gait or dock call (or another take) runs
  bool estopped{false};  // emergency_stop since the last stand_up or control_right
  // A service call that changes the robot's state (stand, sit, emergency stop, usage mode,
  // charging) runs, or no basic status and motion report came after it yet: the state may be
  // from before it.
  bool reports_pending{false};
  double motion_age{0.0};  // s since the last motion report
  // A take set the Navigation usage mode, then failed or stopped: cmd_vel stays dropped, and a
  // drive command takes control again (from the Navigation usage mode too).
  bool unfinished{false};
  // s since the last failed take; no take before retry_period has passed.
  double since_failure{std::numeric_limits<double>::infinity()};
  double retry_period{2.0};  // s: take_control_retry_sec
};

struct TakeControlPlan
{
  bool take{false};         // set the Navigation usage mode now
  std::optional<int> gait;  // then this navigation gait; nullopt: the robot has one
  std::string reason;       // why not, when take is false
};

// Whether the (clamped) `command` takes control now: linked, hands on (no charge task of the
// vendor: `reason` is then the hands_off text), not in the Navigation usage mode yet (unless a
// take is unfinished), enabled, no other sequence, no emergency stop since the last stand_up or
// control_right, the reports after the last service call that changes the robot's state,
// nothing in the robot's state against it (take_control_blocker), a motion report within
// kMotionReportAge, no failed take within the retry period, and a command above kDriveCommand.
// Checked in this order: `reason` names the first that fails.
TakeControlPlan plan_take_control(
  const RobotState & state, const ModelInfo & model, const Velocity & command,
  const TakeControlContext & context);

// What in the robot's state forbids a take, or its steps after the usage mode; "" when nothing
// does. Needed: a basic status, no hardware emergency stop, a standing state (never after a
// soft emergency stop, nor sitting, idle or damping: those need stand_up), a motion report, and
// stopped (no other controller moves the robot).
std::string take_control_blocker(const RobotState & state, const ModelInfo & model);

// The navigation gait a take sets: stair (navigation) for stair (regular), flat (navigation) for
// any other gait; nullopt when `gait_code` is a navigation gait already (kept).
std::optional<int> navigation_gait_for(int gait_code);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__CONTROL_HPP_
