// The vendor's auto-charge (dock, charge, leave the dock): while it runs the driver keeps its
// hands off the robot. The decision, free of ROS and of the link.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// Charge (basic status): 0 idle, 1 going to the dock, 2 charging, 3 leaving the dock, 4 error,
// 5 on the dock without current, 6 charging by cable. The robot runs the whole task itself: it
// sets the Navigation usage mode at the start and the regular one a few seconds after the end
// (3.8 s after a cancel, CD1 PRO), and anything else that moves the robot breaks it: protocol
// velocity commands during the exit drove the robot away (the exit timed out, 0x940A), a gait
// call was accepted in the middle of the exit, and a motion state change while charging raises
// 0x9411. Hands off: no cmd_vel is forwarded (no zero either), no take of control, and no stand,
// sit, gait or usage mode call, while the robot reports a task (any Charge but 0, charging by
// cable included), through a dock call and after it until the robot reports its task, and for
// settle_sec after the robot reports idle again. emergency_stop and undock always pass.
#ifndef DEEP_PROTOCOL__CHARGE_HPP_
#define DEEP_PROTOCOL__CHARGE_HPP_

#include <limits>
#include <string>
#include <vector>

#include "deep_protocol/state.hpp"

namespace deep_protocol
{

// s: hands off this long after the robot reports idle again (the robot sets the regular usage
// mode 3.8 s after a cancel); also how long idle reports after an accepted dock call may come
// before the robot reports its task.
constexpr double kChargeSettle = 5.0;

// Charge (basic status) values a dock call acts on.
constexpr int kChargeIdle = 0;
constexpr int kChargeError = 4;

// Why the driver keeps its hands off the robot.
enum class ChargeTask
{
  kNone,        // no task: hands on
  kDockCalled,  // a dock call, the robot has not reported its task yet
  kRunning,     // the robot reports a task: any Charge but 0
  kSettling,    // the robot reports idle again, less than settle_sec ago
};

class ChargeGuard
{
public:
  explicit ChargeGuard(double settle_sec = kChargeSettle);

  // A basic status: its Charge (-1: not reported) at `now` (steady s).
  void report(int charge, double now);
  // Charge 1 is about to leave: hands off from here on, before the request, and whatever the
  // robot reports until dock_answered. A dock call that clears the vendor's task first (Charge 2)
  // calls it before its first request and again before Charge 1: it holds through the clear.
  void dock_sent(double now);
  // The robot's answer to Charge 1, the end of the dock call. A refusal (an ErrorCode) started
  // no task: what dock_sent held ends (so does a call that sent no Charge 1 after its clear).
  // Accepted or not answered: held until the robot reports its task; idle reports for
  // settle_sec after this end it (no task started), and without a reported Charge only an
  // accepted undock ends it.
  void dock_answered(bool refused, double now);
  // Charge 0 was accepted. Without a reported Charge the dock's hold ends settle_sec later;
  // with one, the reports decide.
  void undock_accepted(double now);

  ChargeTask task(double now) const;
  // Why the driver keeps its hands off now, and what ends it; "" when it does not.
  std::string reason(double now) const;
  int charge() const {return charge_;}
  double settle_sec() const {return settle_sec_;}

private:
  double settle_sec_;
  int charge_{-1};          // the last reported Charge; -1 none yet
  bool dock_held_{false};   // dock_sent, and the robot has not reported its task since
  bool dock_calling_{false};  // from dock_sent to dock_answered: held whatever is reported
  double dock_at_{0.0};     // when the dock call was sent or answered (steady s)
  double settle_end_{-std::numeric_limits<double>::infinity()};  // hands on from then (steady s)
};

// The task a Charge value names, for logs and answers: "docking", "charging", "undocking",
// "error", "on the dock, no current", "charging by cable", "idle"; "Charge 7" when unknown.
std::string charge_task_text(int charge);

// Whether a dock call may clear the vendor's charge task with Charge 2 (the forced reset, which
// cuts the charging current) while the robot reports `charge`: only a task in error (4). Never
// while its task runs (1 docking, 2 charging, 3 undocking, 5 on the dock, 6 charging by cable),
// while idle (0: a task the robot has started may not show yet), for an unknown value, or
// without a reported Charge (-1).
bool charge_clear_allowed(int charge);

// Whether the robot refused Charge 1 as an operation it does not allow now (ErrorCode 0xE008,
// "Not allowed operation"): seen while its charge task ran or was in error.
bool charge_start_not_allowed(int error_code, const std::string & message);

// The active faults of the auto-charge (0x94xx: arrival and departure timeouts, obstacles, a
// motion change while charging, ...).
std::vector<Fault> charge_faults(const std::vector<Fault> & faults);

// The diagnostics message while the robot lists faults (level ERROR): "fault: <faults>", then
// "; control not held: <hands_off>" while the driver keeps its hands off, so a listed fault never
// hides the vendor's charge task.
std::string fault_status_text(const std::string & faults, const std::string & hands_off);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__CHARGE_HPP_
