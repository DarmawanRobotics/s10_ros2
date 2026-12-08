// The driver's velocity and odometry logic, free of ROS and of the link: the clamp, the
// command timeout, when a command is sent, and the planar dead reckoning.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#ifndef DEEP_PROTOCOL__MOTION_HPP_
#define DEEP_PROTOCOL__MOTION_HPP_

#include <limits>
#include <optional>

namespace deep_protocol
{

struct Velocity
{
  double vx{0.0};  // m/s, +x forward
  double vy{0.0};  // m/s, +y left
  double wz{0.0};  // rad/s, CCW
};

struct VelocityLimits
{
  double max_vx{0.0};
  double max_vy{0.0};
  double max_wz{0.0};
};

// Each axis clamped to +-max; a non-finite value becomes 0.
Velocity clamp(const Velocity & v, const VelocityLimits & limits);

bool is_zero(const Velocity & v);

// What to send at each control tick: the last command while it is younger than `cmd_timeout`,
// then zero for `zero_hold` more seconds, then nothing (the robot is left alone).
class VelocityGate
{
public:
  VelocityGate(double cmd_timeout, double zero_hold);
  void command(const Velocity & v, double now);
  // Forget the last command: the next output is nothing until a new command arrives.
  void reset();
  std::optional<Velocity> output(double now) const;
  // A command younger than `cmd_timeout` that is not zero.
  bool moving(double now) const;

private:
  double cmd_timeout_;
  double zero_hold_;
  bool have_{false};
  Velocity last_;
  double stamp_{0.0};
};

// Sends a SendPacer lets go back to back: a command that its source's jitter, or the network,
// brought in early still leaves on receipt.
constexpr double kSendBurst = 2.0;

// When a velocity command leaves with send_on_command (the protocol path): each command as it
// comes, one send per `min_gap` on average (the robot's rate) with a burst of kSendBurst, a stop
// never held, and a keepalive while no command comes. A token bucket: a send takes a token, one
// comes back every min_gap up to kSendBurst, so any second holds at most kSendBurst + 1 / min_gap
// sends (and the stops). A hard gap from the last send instead held most commands of a stick at
// that very rate: one a hair early waited for a control tick, which made the next one early too.
// The pacer only decides when: what leaves is always the gate's output (VelocityGate), so
// cmd_timeout and zero_hold act as with a send at every control tick.
class SendPacer
{
public:
  // min_gap: s per send on average (0: nothing is paced). keepalive: s without a send before the
  // gate's output is sent again (1 / control_frequency). tick: s between two on_tick calls; a
  // keepalive is due at the tick nearest to `keepalive` after the last send (with a token).
  // Negative values count as 0.
  SendPacer(double min_gap, double keepalive, double tick);
  // A command (clamped) came at `now`; true: send now. A zero after a motion command is never
  // held. Any other command (a zero after a zero too) is sent when a token is there, else held:
  // on_tick sends the gate's output once one is.
  bool on_command(const Velocity & v, double now);
  // A control tick at `now`; true: send now, a held command or a keepalive, with a token.
  bool on_tick(double now);
  // `v`, the gate's output, left at `now`: it takes a token (a stop sent without one, what is
  // there).
  void sent(const Velocity & v, double now);
  // Nothing held any more (the gate has nothing to send); the last send still counts.
  void reset();
  bool holding() const {return holding_;}

private:
  // The tokens at `now`: those left after the last send, one more per min_gap since, up to
  // kSendBurst.
  double tokens(double now) const;

  double min_gap_;
  double keepalive_;
  double tick_;
  bool holding_{false};
  bool stopped_{true};  // the last send was a zero, or nothing was sent
  double last_sent_{-std::numeric_limits<double>::infinity()};
  double tokens_{kSendBurst};  // left after the last send
};

// Planar odometry from body velocities; the heading from an absolute yaw when there is one
// (taken relative to the first yaw seen), else integrated from wz.
class OdomIntegrator
{
public:
  void reset();
  void update(const Velocity & body, double dt, std::optional<double> absolute_yaw);
  double x() const {return x_;}
  double y() const {return y_;}
  double yaw() const {return yaw_;}

private:
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  std::optional<double> yaw_origin_;
};

// Angle wrapped to (-pi, pi].
double wrap_angle(double angle);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__MOTION_HPP_
