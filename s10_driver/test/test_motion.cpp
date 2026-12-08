// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "deep_protocol/motion.hpp"

namespace dp = deep_protocol;

namespace
{

struct Sent
{
  double t;
  dp::Velocity v;
};

using Commands = std::vector<std::pair<double, dp::Velocity>>;

// The protocol path with send_on_command: each command into the gate and the pacer at its time,
// the control timer at 100 Hz from 0 to `end`; what leaves and when.
std::vector<Sent> paced(const Commands & commands, double end)
{
  dp::VelocityGate gate(0.5, 1.0);
  dp::SendPacer pacer(0.02, 1.0 / 20.0, 0.01);
  std::vector<Sent> out;
  const auto send = [&](double t) {
      if (const auto v = gate.output(t)) {
        out.push_back({t, *v});
        pacer.sent(*v, t);
      } else {
        pacer.reset();
      }
    };
  std::size_t next = 0;
  for (int k = 0; k / 100.0 <= end; ++k) {
    const double tick = k / 100.0;
    for (; next < commands.size() && commands[next].first <= tick; ++next) {
      const auto & [t, v] = commands[next];
      gate.command(v, t);
      if (pacer.on_command(v, t)) {
        send(t);
      }
    }
    if (pacer.on_tick(tick)) {
      send(tick);
    }
  }
  return out;
}

// Today's protocol path: the gate's output at every tick of a 20 Hz timer.
std::vector<Sent> ticked(const Commands & commands, double end)
{
  dp::VelocityGate gate(0.5, 1.0);
  std::vector<Sent> out;
  std::size_t next = 0;
  for (int k = 0; k / 20.0 <= end; ++k) {
    const double tick = k / 20.0;
    for (; next < commands.size() && commands[next].first <= tick; ++next) {
      gate.command(commands[next].second, commands[next].first);
    }
    if (const auto v = gate.output(tick)) {
      out.push_back({tick, *v});
    }
  }
  return out;
}

}  // namespace

TEST(Clamp, EachAxisAndNonFinite)
{
  const dp::VelocityLimits limits{1.67, 0.4, 1.0};
  const auto v = dp::clamp({3.0, -1.0, 0.5}, limits);
  EXPECT_DOUBLE_EQ(v.vx, 1.67);
  EXPECT_DOUBLE_EQ(v.vy, -0.4);
  EXPECT_DOUBLE_EQ(v.wz, 0.5);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto z = dp::clamp({nan, inf, -inf}, limits);
  EXPECT_TRUE(dp::is_zero(z));
}

TEST(Gate, CommandThenZeroThenNothing)
{
  dp::VelocityGate gate(0.5, 1.0);
  EXPECT_FALSE(gate.output(0.0).has_value());  // no command yet: nothing is sent
  gate.command({0.3, 0.0, 0.1}, 10.0);
  ASSERT_TRUE(gate.output(10.4).has_value());
  EXPECT_DOUBLE_EQ(gate.output(10.4)->vx, 0.3);
  EXPECT_TRUE(gate.moving(10.4));
  ASSERT_TRUE(gate.output(10.6).has_value());  // cmd_timeout passed: zero
  EXPECT_TRUE(dp::is_zero(*gate.output(10.6)));
  EXPECT_FALSE(gate.moving(10.6));
  EXPECT_TRUE(gate.output(11.5).has_value());
  EXPECT_FALSE(gate.output(11.6).has_value());  // after the zero hold: the robot is left alone
}

TEST(Gate, ResetForgetsTheCommand)
{
  dp::VelocityGate gate(0.5, 1.0);
  gate.command({0.3, 0.0, 0.0}, 1.0);
  gate.reset();
  EXPECT_FALSE(gate.output(1.1).has_value());
  EXPECT_FALSE(gate.moving(1.1));
}

TEST(SendPacer, AStopLeavesAtOnce)
{
  dp::SendPacer pacer(0.02, 0.05, 0.01);
  EXPECT_TRUE(pacer.on_command({0.3, 0.0, 0.0}, 10.0));  // nothing sent before: at once
  pacer.sent({0.3, 0.0, 0.0}, 10.0);
  EXPECT_TRUE(pacer.on_command({0.4, 0.0, 0.0}, 10.002));  // the burst's second token
  pacer.sent({0.4, 0.0, 0.0}, 10.002);
  EXPECT_TRUE(pacer.on_command({}, 10.004));  // a zero after a motion, no token left: at once
  pacer.sent({}, 10.004);
  EXPECT_FALSE(pacer.holding());
  EXPECT_FALSE(pacer.on_command({0.2, 0.0, 0.0}, 10.010));  // the stop took what was left
  EXPECT_FALSE(pacer.on_tick(10.020));  // 0.8 token
  EXPECT_TRUE(pacer.on_tick(10.030));
}

TEST(SendPacer, ACommandWithoutATokenIsHeldThenSent)
{
  dp::VelocityGate gate(0.5, 1.0);
  dp::SendPacer pacer(0.02, 0.05, 0.01);
  const auto command = [&](double vx, double t) {
      gate.command({vx, 0.0, 0.0}, t);
      return pacer.on_command({vx, 0.0, 0.0}, t);
    };
  ASSERT_TRUE(command(0.3, 1.000));  // a full bucket: two at once
  pacer.sent(*gate.output(1.000), 1.000);
  ASSERT_TRUE(command(0.35, 1.004));
  pacer.sent(*gate.output(1.004), 1.004);

  EXPECT_FALSE(command(0.4, 1.008));  // no token left: held
  EXPECT_TRUE(pacer.holding());
  EXPECT_FALSE(command(0.5, 1.012));  // a newer one replaces it in the gate
  EXPECT_FALSE(pacer.on_tick(1.015));  // 0.75 token
  ASSERT_TRUE(pacer.on_tick(1.025));   // 1.25: the gate's output, the latest command
  EXPECT_DOUBLE_EQ(gate.output(1.025)->vx, 0.5);
  pacer.sent(*gate.output(1.025), 1.025);
  EXPECT_FALSE(pacer.holding());
  EXPECT_FALSE(pacer.on_tick(1.035));  // nothing held, no keepalive due

  EXPECT_TRUE(command(0.6, 1.046));  // a token again: at once
}

TEST(SendPacer, AZeroAfterAZeroWaitsForAToken)
{
  // The robot was sent a stop already: more zeros keep to the robot's rate.
  dp::SendPacer pacer(0.02, 0.05, 0.01);
  pacer.sent({}, 5.0);
  EXPECT_TRUE(pacer.on_command({}, 5.001));  // the burst's second token
  pacer.sent({}, 5.001);
  EXPECT_FALSE(pacer.on_command({}, 5.005));  // none left: held
  EXPECT_FALSE(pacer.on_tick(5.015));
  EXPECT_TRUE(pacer.on_tick(5.025));
}

TEST(SendPacer, AJitteredStickAtTheRateLeavesOnReceipt)
{
  // A stick at 1 / min_gap (50 Hz) on a 20 ms schedule, each command up to 2 ms early or late,
  // then two bunched by the network: each leaves on receipt, none waits for a tick or is
  // replaced by the next. A hard gap from the last send held two thirds of them.
  Commands commands;
  for (int i = 0; i < 100; ++i) {
    const double t = 0.003 + 0.02 * i + 0.002 * std::sin(1.7 * i);
    commands.push_back({t, {0.3 + 0.001 * i, 0.0, 0.0}});
  }
  const double last = commands.back().first;
  commands.push_back({last + 0.030, {0.5, 0.0, 0.0}});
  commands.push_back({last + 0.031, {0.6, 0.0, 0.0}});
  const auto sends = paced(commands, last + 0.1);
  for (std::size_t i = 0; i < commands.size(); ++i) {
    const auto & [t, v] = commands[i];
    const bool on_receipt = std::any_of(
      sends.begin(), sends.end(), [t = t, vx = v.vx](const Sent & s) {
        return s.t == t && s.v.vx == vx;
      });
    EXPECT_TRUE(on_receipt) << i;
  }
}

TEST(SendPacer, TheRateStaysCapped)
{
  // A source at 200 Hz: about 1 / min_gap sends a second, never more than kSendBurst +
  // 1 / min_gap in any second; each the latest command.
  Commands commands;
  for (int i = 0; i < 600; ++i) {  // 3 s
    commands.push_back({0.001 + 0.005 * i, {0.1 + 0.0001 * i, 0.0, 0.0}});
  }
  const auto sends = paced(commands, 3.0);
  std::size_t most = 0;
  for (std::size_t i = 0, j = 0; i < sends.size(); ++i) {
    while (sends[i].t - sends[j].t >= 1.0) {
      ++j;
    }
    most = std::max(most, i - j + 1);
  }
  EXPECT_LE(most, 52u);
  EXPECT_GE(most, 50u);
  EXPECT_GE(sends.size(), 148u);  // 50 a second over 3 s, plus the burst
  EXPECT_LE(sends.size(), 152u);
}

TEST(SendPacer, KeepaliveOnlyAfterSilence)
{
  Commands commands;
  for (int i = 0; i <= 10; ++i) {  // every 25 ms, from 3 ms to 253 ms
    commands.push_back({0.003 + 0.025 * i, {0.1 + 0.01 * i, 0.0, 0.0}});
  }
  const auto sends = paced(commands, 0.4);
  ASSERT_GE(sends.size(), commands.size() + 2);
  for (std::size_t i = 0; i < commands.size(); ++i) {  // each on receipt, nothing in between
    EXPECT_DOUBLE_EQ(sends[i].t, commands[i].first) << i;
    EXPECT_DOUBLE_EQ(sends[i].v.vx, commands[i].second.vx) << i;
  }
  // 50 ms without a command (keepalive = 1 / control_frequency): the last command again, at the
  // tick nearest to 50 ms after the last send, then every 50 ms.
  const auto & first = sends[commands.size()];
  const auto & second = sends[commands.size() + 1];
  EXPECT_NEAR(first.t, 0.30, 1e-9);
  EXPECT_DOUBLE_EQ(first.v.vx, commands.back().second.vx);
  EXPECT_NEAR(second.t - first.t, 0.05, 1e-9);
}

TEST(SendPacer, AfterCmdTimeoutZerosThenNothingAsBefore)
{
  // One command, then silence: the command until cmd_timeout, zeros for zero_hold, then nothing;
  // what leaves and when is what a send at every 20 Hz tick gave.
  const Commands commands = {{0.0, {0.3, 0.0, 0.1}}};
  const auto sends = paced(commands, 2.0);
  const auto before = ticked(commands, 2.0);
  ASSERT_EQ(sends.size(), before.size());
  for (std::size_t i = 0; i < sends.size(); ++i) {
    EXPECT_NEAR(sends[i].t, before[i].t, 1e-9) << i;
    EXPECT_DOUBLE_EQ(sends[i].v.vx, before[i].v.vx) << i;
    EXPECT_DOUBLE_EQ(sends[i].v.wz, before[i].v.wz) << i;
  }
  ASSERT_EQ(sends.size(), 31u);  // 0, 0.05, ..., 1.5 s
  EXPECT_DOUBLE_EQ(sends[10].v.vx, 0.3);  // 0.5 s: cmd_timeout
  EXPECT_TRUE(dp::is_zero(sends[11].v));
  EXPECT_NEAR(sends.back().t, 1.5, 1e-9);  // cmd_timeout + zero_hold, then nothing
  EXPECT_TRUE(dp::is_zero(sends.back().v));
}

TEST(SendPacer, NoGapSendsEveryCommand)
{
  dp::SendPacer pacer(-1.0, 0.05, 0.01);  // a negative gap counts as 0
  pacer.sent({0.3, 0.0, 0.0}, 1.0);
  EXPECT_TRUE(pacer.on_command({0.4, 0.0, 0.0}, 1.0));
  pacer.sent({}, 1.0);
  EXPECT_TRUE(pacer.on_command({}, 1.0));
}

TEST(Odom, StraightThenTurnIntegrated)
{
  dp::OdomIntegrator odom;
  odom.update({1.0, 0.0, 0.0}, 0.0, std::nullopt);  // first sample: no step
  for (int i = 0; i < 100; ++i) {
    odom.update({1.0, 0.0, 0.0}, 0.01, std::nullopt);
  }
  EXPECT_NEAR(odom.x(), 1.0, 1e-9);
  EXPECT_NEAR(odom.y(), 0.0, 1e-9);
  for (int i = 0; i < 100; ++i) {
    odom.update({0.0, 0.0, M_PI / 2.0}, 0.01, std::nullopt);
  }
  EXPECT_NEAR(odom.yaw(), M_PI / 2.0, 1e-9);
  for (int i = 0; i < 100; ++i) {
    odom.update({0.5, 0.0, 0.0}, 0.01, std::nullopt);  // now along +y
  }
  EXPECT_NEAR(odom.x(), 1.0, 1e-9);
  EXPECT_NEAR(odom.y(), 0.5, 1e-9);
}

TEST(Odom, StrafeLeftIsPlusY)
{
  dp::OdomIntegrator odom;
  for (int i = 0; i < 10; ++i) {
    odom.update({0.0, 0.2, 0.0}, 0.1, std::nullopt);
  }
  EXPECT_NEAR(odom.y(), 0.2, 1e-9);
}

TEST(Odom, AbsoluteYawIsRelativeToTheFirst)
{
  dp::OdomIntegrator odom;
  odom.update({0.0, 0.0, 0.0}, 0.0, 2.0);
  EXPECT_NEAR(odom.yaw(), 0.0, 1e-12);
  odom.update({0.0, 0.0, 0.0}, 0.02, 2.5);
  EXPECT_NEAR(odom.yaw(), 0.5, 1e-12);
  odom.update({0.0, 0.0, 0.0}, 0.02, 2.0 + M_PI + 0.1);  // wraps
  EXPECT_NEAR(odom.yaw(), -M_PI + 0.1, 1e-9);
  odom.reset();
  EXPECT_DOUBLE_EQ(odom.x(), 0.0);
  EXPECT_DOUBLE_EQ(odom.yaw(), 0.0);
}

TEST(Odom, GapIsNoStep)
{
  dp::OdomIntegrator odom;
  odom.update({1.0, 0.0, 0.0}, 5.0, std::nullopt);
  EXPECT_DOUBLE_EQ(odom.x(), 0.0);
}

TEST(Angle, Wrap)
{
  EXPECT_NEAR(dp::wrap_angle(3.0 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(dp::wrap_angle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-12);
  EXPECT_NEAR(dp::wrap_angle(0.1), 0.1, 1e-12);
}
