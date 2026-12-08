// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// The client against a fake robot on 127.0.0.1: plain TCP and TLS (a self-signed certificate
// made at test time), the heartbeat, the status reports, calls, link loss and reconnection.
#include <gtest/gtest.h>

#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "deep_protocol/charge.hpp"
#include "deep_protocol/client.hpp"
#include "deep_protocol/control.hpp"
#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"
#include "fake_robot.hpp"

namespace dp = deep_protocol;
using namespace std::chrono_literals;
using deep_protocol_test::Certificate;
using deep_protocol_test::FakeRobot;
using deep_protocol_test::wait_for;

namespace
{

dp::ClientConfig config_for(int port, bool tls)
{
  dp::ClientConfig config;
  config.transport.host = "127.0.0.1";
  config.transport.port = port;
  config.transport.tls = tls;
  config.transport.connect_timeout = 0.5;
  config.heartbeat_period = 0.1;
  config.link_timeout = 0.5;
  config.reconnect_period = 0.1;
  return config;
}

struct LinkLog
{
  std::mutex mutex;
  std::vector<std::pair<bool, std::string>> events;

  dp::Client::Callbacks callbacks()
  {
    dp::Client::Callbacks c;
    c.on_link = [this](bool up, const std::string & why) {
        std::lock_guard<std::mutex> lock(mutex);
        events.emplace_back(up, why);
      };
    return c;
  }

  std::size_t size()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return events.size();
  }
};

}  // namespace

TEST(Client, PlainTcpStateCallsAndVelocity)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_EQ(client.stream_description(), "TCP");
  ASSERT_TRUE(wait_for([&] {return client.state().have_device;}, 2000ms));
  const auto state = client.state();
  EXPECT_EQ(state.model, "CD1");
  EXPECT_EQ(state.usage_mode, 1);
  ASSERT_EQ(state.batteries.size(), 1u);
  EXPECT_DOUBLE_EQ(state.batteries[0].level, 55.0);
  EXPECT_EQ(state.batteries[0].serial.size(), 1500u);  // joined from two sub-packets

  const auto ok = client.call(dp::set_usage_mode(dp::usage_mode::kNavigation), 2.0);
  EXPECT_TRUE(ok.ok) << ok.message;
  EXPECT_EQ(ok.error_code, 0);
  const auto mode = robot.last(dp::type::kDevice, dp::command::kUsageMode);
  ASSERT_TRUE(mode.has_value());
  EXPECT_EQ(mode->items["Mode"], 1);

  robot.error_code = 0xE007;
  const auto denied = client.call(dp::set_motion_state(1), 2.0);
  EXPECT_FALSE(denied.ok);
  EXPECT_EQ(denied.error_code, 0xE007);

  EXPECT_TRUE(client.send(dp::velocity(0.2, 0.0, 0.1)));
  ASSERT_TRUE(
    wait_for(
      [&] {return robot.count(dp::type::kMotion, dp::command::kVelocity) == 1;}, 2000ms));
  EXPECT_DOUBLE_EQ(robot.last(dp::type::kMotion, dp::command::kVelocity)->items["X"], 0.2);
  EXPECT_GE(robot.count(dp::type::kHeartbeat, dp::command::kHeartbeat), 1);
  client.stop();
}

TEST(Client, CallWithoutAnswerTimesOut)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  robot.answer = false;
  const auto start = std::chrono::steady_clock::now();
  const auto r = client.call(dp::set_gait(dp::gait::kFlatNavigation), 0.3);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error_code, -1);
  EXPECT_NE(r.message.find("no answer"), std::string::npos) << r.message;
  EXPECT_LT(std::chrono::steady_clock::now() - start, 2s);
}

TEST(Client, StartWithoutRobotWaitsAndLogsOnce)
{
  int port = 0;
  {
    FakeRobot probe(nullptr);  // a port that is free once the probe is gone
    port = probe.port();
  }
  LinkLog log;
  dp::Client client(config_for(port, false), log.callbacks());
  client.start();
  std::this_thread::sleep_for(700ms);  // several attempts
  EXPECT_FALSE(client.linked());
  EXPECT_EQ(log.size(), 1u);
  EXPECT_FALSE(client.send(dp::velocity(0.1, 0.0, 0.0)));
  const auto r = client.call(dp::set_motion_state(1), 0.2);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.message, "no link to the robot");
  client.stop();
}

TEST(Client, LinkLossAndReconnect)
{
  FakeRobot robot(nullptr);
  LinkLog log;
  dp::Client client(config_for(robot.port(), false), log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  robot.push_reports = false;  // the robot stops reporting: link lost after link_timeout
  ASSERT_TRUE(wait_for([&] {return !client.linked();}, 3000ms));
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    ASSERT_GE(log.events.size(), 2u);
    EXPECT_FALSE(log.events[1].first);
    EXPECT_NE(log.events[1].second.find("no status report"), std::string::npos);
  }
  robot.push_reports = true;
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_GE(robot.accepted.load(), 2);
  EXPECT_GE(client.reconnects(), 2u);
}

TEST(Client, ReportsCountOnTheirConnectionOnly)
{
  // A take needs the robot's state now: after a link loss, the basic status and the motion
  // report of the earlier connection no longer count, until they arrive again.
  FakeRobot robot(nullptr);
  robot.usage_mode = dp::usage_mode::kRegular;
  robot.push_motion = true;
  dp::Client client(config_for(robot.port(), false));
  client.start();
  const auto * s10 = dp::find_model("s10");
  ASSERT_NE(s10, nullptr);
  const auto plan = [&] {
      dp::TakeControlContext context;
      context.linked = client.linked();
      return dp::plan_take_control(client.state(), *s10, {0.3, 0.0, 0.0}, context);
    };
  ASSERT_TRUE(
    wait_for(
      [&] {
        const auto s = client.state();
        return client.linked() && s.have_basic && s.have_motion;
      }, 3000ms));
  EXPECT_TRUE(plan().take) << plan().reason;

  robot.push_basic = false;  // from the reconnect on: the device status only (the link is up)
  robot.push_motion = false;
  robot.push_reports = false;  // link lost after link_timeout
  ASSERT_TRUE(wait_for([&] {return !client.linked();}, 3000ms));
  robot.push_reports = true;
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  std::this_thread::sleep_for(300ms);  // device reports, nothing else
  ASSERT_TRUE(client.linked());
  EXPECT_FALSE(client.state().have_basic);
  EXPECT_FALSE(client.state().have_motion);
  EXPECT_EQ(plan().reason, "no basic status from the robot yet");

  robot.push_basic = true;
  ASSERT_TRUE(wait_for([&] {return client.state().have_basic;}, 2000ms));
  EXPECT_FALSE(client.state().have_motion);
  EXPECT_EQ(plan().reason, "no motion report from the robot yet");

  robot.push_motion = true;
  ASSERT_TRUE(wait_for([&] {return client.state().have_motion;}, 2000ms));
  EXPECT_TRUE(plan().take) << plan().reason;
  client.stop();
}

TEST(Client, ChargeTaskFromTheBasicStatusAndTheDockAnswer)
{
  // The guard follows the robot's Charge in the basic status; a Charge 1 the robot refuses
  // (0xE008: its task runs or is in error) releases the dock's hold, an accepted one keeps it
  // until the robot reports its task.
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked() && client.state().have_basic;}, 3000ms));
  const auto now = [] {
      return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    };
  dp::ChargeGuard guard(0.3);
  guard.report(client.state().charge, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kNone);

  guard.dock_sent(now());
  const auto accepted = client.call(dp::autonomous_charge(dp::charge::kStart), 2.0);
  ASSERT_TRUE(accepted.ok) << accepted.message;
  guard.dock_answered(!accepted.ok && accepted.error_code >= 0, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kDockCalled);
  const auto request = robot.last(dp::type::kCharge, dp::command::kCharge);
  ASSERT_TRUE(request.has_value());
  EXPECT_EQ(request->items["Charge"], 1);

  robot.charge = 1;  // the robot reports its task: going to the dock
  ASSERT_TRUE(wait_for([&] {return client.state().charge == 1;}, 2000ms));
  guard.report(client.state().charge, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kRunning);
  robot.charge = 0;  // cancelled: idle again
  ASSERT_TRUE(wait_for([&] {return client.state().charge == 0;}, 2000ms));
  guard.report(client.state().charge, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kSettling);
  EXPECT_TRUE(wait_for([&] {return guard.task(now()) == dp::ChargeTask::kNone;}, 2000ms));

  robot.error_code = 0xE008;  // "Not allowed operation"
  guard.dock_sent(now());
  const auto refused = client.call(dp::autonomous_charge(dp::charge::kStart), 2.0);
  EXPECT_FALSE(refused.ok);
  EXPECT_EQ(refused.error_code, 0xE008);
  guard.dock_answered(!refused.ok && refused.error_code >= 0, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kNone);
  client.stop();
}

TEST(Client, StopSendsWhatIsQueued)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_TRUE(client.send(dp::velocity(0.0, 0.0, 0.0)));
  client.stop();
  EXPECT_FALSE(client.linked());
  EXPECT_TRUE(
    wait_for(
      [&] {return robot.count(dp::type::kMotion, dp::command::kVelocity) == 1;}, 2000ms));
}

TEST(Client, TlsWithoutVerification)
{
  Certificate cert;
  FakeRobot robot(&cert);
  dp::Client client(config_for(robot.port(), true));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_NE(client.stream_description().find("TLS"), std::string::npos)
    << client.stream_description();
  EXPECT_TRUE(client.call(dp::set_usage_mode(1), 2.0).ok);
}

TEST(Client, TlsVerifiedWithTheRobotCertificate)
{
  Certificate cert;
  FakeRobot robot(&cert);
  auto config = config_for(robot.port(), true);
  config.transport.tls_verify = true;
  config.transport.tls_ca_file = cert.pem_path;
  dp::Client client(config);
  client.start();
  EXPECT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
}

TEST(Client, TlsVerificationRejectsAnUnknownCertificate)
{
  Certificate cert;
  FakeRobot robot(&cert);
  auto config = config_for(robot.port(), true);
  config.transport.tls_verify = true;  // system CAs only: the self-signed certificate fails
  LinkLog log;
  dp::Client client(config, log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return log.size() == 1;}, 3000ms));
  EXPECT_FALSE(client.linked());
  std::lock_guard<std::mutex> lock(log.mutex);
  EXPECT_NE(log.events[0].second.find("TLS handshake"), std::string::npos)
    << log.events[0].second;
}
