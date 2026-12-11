// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// The driver node (src/driver_node.cpp, built in without its main()) against the fake robot:
// cmd_vel sent on receipt (send_on_command) and at the control rate without it, nothing sent
// during the vendor's charge task, before a basic status of a new connection or after the
// shutdown's zero, dock deciding on a basic status from after the call, and dock clearing a task
// in error (Charge 2, then Charge 1 once more) with its hands off all along.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "deep_protocol/messages.hpp"
#include "fake_robot.hpp"

// src/driver_node.cpp
std::shared_ptr<rclcpp::Node> make_deep_driver_node(const rclcpp::NodeOptions & options);

namespace
{

namespace dp = deep_protocol;
using deep_protocol_test::FakeRobot;
using deep_protocol_test::wait_for;
using Trigger = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

class RosContext : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};

[[maybe_unused]] ::testing::Environment * const kRos =
  ::testing::AddGlobalTestEnvironment(new RosContext);

bool is_velocity(const dp::Message & m)
{
  return m.type == dp::type::kMotion && m.command == dp::command::kVelocity;
}

// A velocity command as sent() lists it: "0" a zero, "v" any other.
std::string velocity_text(const dp::Message & m)
{
  const bool zero = m.items.value("X", 1.0) == 0.0 && m.items.value("Y", 1.0) == 0.0 &&
    m.items.value("Yaw", 1.0) == 0.0;
  return zero ? "0" : "v";
}

bool is_charge(const dp::Message & m, int value)
{
  return m.type == dp::type::kCharge && m.command == dp::command::kCharge &&
         m.items.value("Charge", -1) == value;
}

FakeRobot::Answer refused_not_allowed()
{
  FakeRobot::Answer a;
  a.error_code = dp::error_code::kNotAllowed;
  a.error_message = "Not allowed operation";
  return a;
}

bool contains(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

// The driver node against a fake robot on its own executor, and a tester node beside it with
// cmd_vel, the services and charge_state.
class DriverNode : public ::testing::Test
{
protected:
  // `context`: the nodes' and the executor's (its shutdown is a SIGINT); null: the default one.
  void start(
    const std::map<std::string, rclcpp::ParameterValue> & parameters,
    const rclcpp::Context::SharedPtr & context = nullptr)
  {
    static std::atomic<int> runs{0};
    const std::string ns = "/driver_test_" + std::to_string(++runs);
    std::map<std::string, rclcpp::ParameterValue> all = {
      {"robot_ip", rclcpp::ParameterValue("127.0.0.1")},
      {"port", rclcpp::ParameterValue(robot_.port())},
      {"transport", rclcpp::ParameterValue("tcp")},
      {"heartbeat_rate", rclcpp::ParameterValue(10.0)},  // a basic status every 0.1 s
      {"reconnect_period", rclcpp::ParameterValue(0.1)},
      {"connect_timeout", rclcpp::ParameterValue(0.5)},
      {"request_timeout", rclcpp::ParameterValue(2.0)},
      {"imu_source", rclcpp::ParameterValue("none")},
    };
    for (const auto & [name, value] : parameters) {
      all[name] = value;
    }
    std::vector<rclcpp::Parameter> overrides;
    for (const auto & [name, value] : all) {
      overrides.emplace_back(name, value);
    }
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    options.parameter_overrides(overrides);
    rclcpp::NodeOptions tester_options;
    rclcpp::ExecutorOptions executor_options;
    if (context) {
      options.context(context);
      tester_options.context(context);
      executor_options.context = context;
    }
    driver_ = make_deep_driver_node(options);

    tester_ = std::make_shared<rclcpp::Node>("driver_tester", ns, tester_options);
    cmd_pub_ = tester_->create_publisher<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    charge_sub_ = tester_->create_subscription<std_msgs::msg::String>(
      "charge_state", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        charge_state_ = msg->data;
      });
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
      executor_options, 6);
    executor_->add_node(driver_);
    executor_->add_node(tester_);
    spin_ = std::thread([this] {executor_->spin();});
  }

  void TearDown() override {stop();}

  // Stops the nodes: start may follow.
  void stop()
  {
    stop_driving();
    if (executor_) {
      executor_->cancel();
      spin_.join();
      executor_->remove_node(tester_);
      executor_->remove_node(driver_);
      executor_.reset();
    }
    clients_.clear();
    charge_sub_.reset();
    cmd_pub_.reset();
    tester_.reset();
    driver_.reset();  // zero (unless hands off), then the connection closes
    std::lock_guard<std::mutex> lock(mutex_);
    charge_state_.clear();
  }

  void drive(double vx)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    cmd_pub_->publish(msg);
  }

  // cmd_vel every `period` on a thread till stop_driving, by default at 50 Hz as Dharma's mux
  // sends a pushed stick; 0: as fast as it goes.
  void start_driving(double vx, std::chrono::milliseconds period = 20ms)
  {
    driving_ = true;
    driver_thread_ = std::thread(
      [this, vx, period] {
        while (driving_) {
          drive(vx);
          if (period.count() > 0) {
            std::this_thread::sleep_for(period);
          } else {
            std::this_thread::yield();
          }
        }
      });
  }

  void stop_driving()
  {
    driving_ = false;
    if (driver_thread_.joinable()) {
      driver_thread_.join();
    }
  }

  // Publishes `vx` until the robot gets a velocity command: the driver holds control.
  bool drive_until_sent(double vx)
  {
    const int before = velocity_count();
    return wait_for(
      [&] {
        drive(vx);
        return velocity_count() > before;
      }, 5000ms);
  }

  int velocity_count()
  {
    return robot_.count(dp::type::kMotion, dp::command::kVelocity);
  }

  bool wait_charge_state(const std::string & value)
  {
    return wait_for(
      [&] {
        std::lock_guard<std::mutex> lock(mutex_);
        return charge_state_ == value;
      }, 5000ms);
  }

  // Calls a Trigger service of the driver and waits for its answer.
  std::shared_future<Trigger::Response::SharedPtr> call_async(const std::string & name)
  {
    auto client = tester_->create_client<Trigger>(name);
    clients_.push_back(client);
    EXPECT_TRUE(client->wait_for_service(5s)) << name;
    return client->async_send_request(std::make_shared<Trigger::Request>()).future.share();
  }

  Trigger::Response call(const std::string & name)
  {
    auto future = call_async(name);
    if (future.wait_for(30s) != std::future_status::ready) {
      ADD_FAILURE() << name << ": no answer";
      return Trigger::Response();
    }
    return *future.get();
  }

  // What the robot got, in order: "v" a velocity command, "0" a zero velocity command, "C<n>"
  // Charge n; heartbeats and other requests are left out.
  std::vector<std::string> sent()
  {
    std::vector<std::string> out;
    for (const auto & r : robot_.received()) {
      const auto & m = r.message;
      if (is_velocity(m)) {
        out.push_back(velocity_text(m));
      } else if (m.type == dp::type::kCharge && m.command == dp::command::kCharge) {
        out.push_back("C" + std::to_string(m.items.value("Charge", -1)));
      }
    }
    return out;
  }

  // sent() from the first Charge request on.
  std::vector<std::string> sent_from_dock()
  {
    const auto all = sent();
    const auto first = std::find_if(
      all.begin(), all.end(), [](const std::string & s) {return s[0] == 'C';});
    return {first, all.end()};
  }

  int charge_requests(int value)
  {
    int n = 0;
    for (const auto & r : robot_.received()) {
      n += is_charge(r.message, value) ? 1 : 0;
    }
    return n;
  }

  // The robot falls silent till the driver drops the link (link_timeout), then reports `charge`
  // on the new connection with motion and device reports but no basic status yet (on the robot
  // it comes at 2 Hz, the motion report at 10 Hz). How many messages the robot had received when
  // the driver connected again; nullopt if it did not.
  std::optional<std::size_t> reconnect_without_basic_status(int charge)
  {
    const int accepted = robot_.accepted;
    robot_.push_reports = false;
    if (!wait_for([&] {return robot_.accepted > accepted;}, 5000ms)) {
      return std::nullopt;
    }
    const auto at = robot_.received().size();
    robot_.charge = charge;
    robot_.push_basic = false;
    robot_.push_motion = true;
    robot_.push_reports = true;
    std::this_thread::sleep_for(300ms);  // linked again on the reports of a few heartbeats
    return at;
  }

  // The velocity commands the robot received from message `from` on, as sent() lists them.
  std::vector<std::string> velocities_from(std::size_t from)
  {
    std::vector<std::string> out;
    const auto received = robot_.received();
    for (auto i = from; i < received.size(); ++i) {
      if (is_velocity(received[i].message)) {
        out.push_back(velocity_text(received[i].message));
      }
    }
    return out;
  }

  FakeRobot robot_{nullptr};
  rclcpp::Node::SharedPtr driver_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr charge_sub_;
  std::vector<rclcpp::Client<Trigger>::SharedPtr> clients_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_;
  std::atomic<bool> driving_{false};
  std::thread driver_thread_;
  std::mutex mutex_;
  std::string charge_state_;
};

// ---- send_on_command ----

TEST_F(DriverNode, SendOnCommandSendsEachCommandOnReceipt)
{
  // A keepalive only after 1 s without a send: every command that leaves within a fraction of
  // that left on receipt, not at a control tick.
  start(
    {{"send_on_command", rclcpp::ParameterValue(true)},
      {"control_frequency", rclcpp::ParameterValue(1.0)},
      {"min_send_gap", rclcpp::ParameterValue(0.02)}});
  ASSERT_TRUE(wait_charge_state("idle"));
  ASSERT_TRUE(drive_until_sent(0.2));

  std::vector<std::pair<double, std::chrono::steady_clock::time_point>> published;
  for (int i = 1; i <= 10; ++i) {  // 50 ms apart: more than min_send_gap
    const double vx = 0.3 + 0.01 * i;
    published.emplace_back(vx, std::chrono::steady_clock::now());
    drive(vx);
    std::this_thread::sleep_for(50ms);
  }
  std::this_thread::sleep_for(200ms);
  const auto received = robot_.received();
  std::vector<double> latencies_ms;
  for (const auto & [vx, at] : published) {
    const auto it = std::find_if(
      received.begin(), received.end(), [vx = vx](const FakeRobot::Received & r) {
        return is_velocity(r.message) && r.message.items.value("X", 0.0) == vx;
      });
    ASSERT_NE(it, received.end()) << "the command " << vx << " never left";
    latencies_ms.push_back(std::chrono::duration<double, std::milli>(it->at - at).count());
  }
  std::sort(latencies_ms.begin(), latencies_ms.end());
  RecordProperty("latency_ms_p50", std::to_string(latencies_ms[latencies_ms.size() / 2]));
  RecordProperty("latency_ms_max", std::to_string(latencies_ms.back()));
  EXPECT_LT(latencies_ms.back(), 300.0);  // a control tick: up to 1000 ms
}

TEST_F(DriverNode, SendOnCommandSendsAFiftyHzStickOnReceipt)
{
  // A stick at 50 Hz as a timer publishes it (a 20 ms schedule, 1 / min_send_gap at the default
  // min_send_gap): each command leaves on receipt. A hard gap from the last send held most of
  // them for the 100 Hz tick and let a sixth never leave.
  start({{"send_on_command", rclcpp::ParameterValue(true)}});
  ASSERT_TRUE(wait_charge_state("idle"));
  ASSERT_TRUE(drive_until_sent(0.2));

  constexpr int kCommands = 250;  // 5 s
  std::vector<std::chrono::steady_clock::time_point> published(kCommands);
  const auto first = std::chrono::steady_clock::now() + 50ms;
  for (int i = 0; i < kCommands; ++i) {
    std::this_thread::sleep_until(first + i * 20ms);
    published[i] = std::chrono::steady_clock::now();
    drive(0.3 + 0.001 * i);
  }
  std::this_thread::sleep_for(200ms);
  const auto received = robot_.received();
  std::vector<double> latencies_ms;
  int never = 0;
  for (int i = 0; i < kCommands; ++i) {
    const double vx = 0.3 + 0.001 * i;
    const auto it = std::find_if(
      received.begin(), received.end(), [vx](const FakeRobot::Received & r) {
        return is_velocity(r.message) && r.message.items.value("X", 0.0) == vx;
      });
    if (it == received.end()) {
      ++never;
    } else {
      latencies_ms.push_back(
        std::chrono::duration<double, std::milli>(it->at - published[i]).count());
    }
  }
  ASSERT_FALSE(latencies_ms.empty());
  std::sort(latencies_ms.begin(), latencies_ms.end());
  const double p50 = latencies_ms[latencies_ms.size() / 2];
  const double p99 = latencies_ms[latencies_ms.size() * 99 / 100];
  RecordProperty("latency_ms_p50", std::to_string(p50));
  RecordProperty("latency_ms_p99", std::to_string(p99));
  EXPECT_EQ(never, 0) << "commands replaced by the next before they left";
  EXPECT_LT(p99, 5.0) << "p50 " << p50 << " ms";
}

TEST_F(DriverNode, ShutdownWhileDrivingEndsWithAZero)
{
  // SIGINT or SIGTERM: the context's pre-shutdown callback stops the robot while the executor
  // still spins and cmd_vel still comes, each command sent on receipt. The last velocity command
  // the robot gets is the shutdown's zero, else it walks on till its 2 s heartbeat timeout.
  for (int run = 0; run < 3; ++run) {
    SCOPED_TRACE("run " + std::to_string(run));
    auto context = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init_options;
    init_options.auto_initialize_logging(false);
    context->init(0, nullptr, init_options);
    start(
      {{"send_on_command", rclcpp::ParameterValue(true)},
        {"min_send_gap", rclcpp::ParameterValue(0.0)}}, context);
    ASSERT_TRUE(wait_charge_state("idle"));
    const auto from = robot_.received().size();
    ASSERT_TRUE(drive_until_sent(0.3));
    start_driving(0.3, 0ms);  // as fast as it goes
    std::this_thread::sleep_for(200ms);
    context->shutdown("test: SIGINT");
    stop();
    const auto velocities = velocities_from(from);
    ASSERT_FALSE(velocities.empty());
    EXPECT_EQ(velocities.back(), "0") << velocities.size() << " velocity commands";
  }
}

TEST_F(DriverNode, NothingLeavesOnANewConnectionBeforeItsBasicStatus)
{
  // The link drops while a stick is pushed, and meanwhile the vendor's charge task starts. On
  // the new connection the motion reports come before the basic status: the earlier
  // connection's usage mode and Charge must not let a command go, at the control tick or on
  // receipt.
  for (const bool on_receipt : {false, true}) {
    SCOPED_TRACE(on_receipt ? "send_on_command" : "control tick");
    robot_.charge = 0;
    robot_.push_basic = true;
    robot_.push_motion = false;
    start({{"send_on_command", rclcpp::ParameterValue(on_receipt)}});
    ASSERT_TRUE(wait_charge_state("idle"));
    ASSERT_TRUE(drive_until_sent(0.3));
    start_driving(0.3);
    const auto from = reconnect_without_basic_status(1);  // docking meanwhile
    ASSERT_TRUE(from.has_value());
    std::this_thread::sleep_for(500ms);  // linked on motion reports only
    robot_.push_basic = true;  // then the basic status: docking, hands off
    ASSERT_TRUE(wait_charge_state("docking"));
    std::this_thread::sleep_for(300ms);
    stop_driving();
    EXPECT_TRUE(velocities_from(*from).empty()) << velocities_from(*from).size();
    stop();
  }
}

TEST_F(DriverNode, WithoutSendOnCommandTheControlTickSends)
{
  // Today's path: the gate's output at control_frequency, the latest command only.
  start({{"control_frequency", rclcpp::ParameterValue(2.0)}});
  ASSERT_TRUE(wait_charge_state("idle"));
  ASSERT_TRUE(drive_until_sent(0.2));
  const auto before = robot_.received().size();
  for (int i = 1; i <= 10; ++i) {
    drive(0.3 + 0.01 * i);
    std::this_thread::sleep_for(50ms);
  }
  std::this_thread::sleep_for(100ms);
  std::set<double> values;
  const auto received = robot_.received();
  for (auto i = before; i < received.size(); ++i) {
    if (is_velocity(received[i].message)) {
      values.insert(received[i].message.items.value("X", 0.0));
    }
  }
  EXPECT_LE(values.size(), 3u);  // 0.6 s at 2 Hz
}

TEST_F(DriverNode, HeightIsTheReportedBodyHeight)
{
  // MotionStatus Height (m, base_link above the floor) for the floor of the perception
  robot_.push_motion = true;
  start({});
  std::mutex mutex;
  std::optional<float> height;
  auto sub = tester_->create_subscription<std_msgs::msg::Float32>(
    "height", rclcpp::SensorDataQoS(), [&](const std_msgs::msg::Float32::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex);
      height = msg->data;
    });
  ASSERT_TRUE(
    wait_for(
      [&] {
        std::lock_guard<std::mutex> lock(mutex);
        return height.has_value();
      }, 5000ms));
  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_NEAR(*height, 0.385F, 1e-6F);
  }
  sub.reset();
}

TEST_F(DriverNode, CableChargingIsLineChargingNotTheDock)
{
  // Charge 6 (by cable) is its own word: Dharma takes charging for the robot on its dock. The
  // battery charges and the hands stay off, as on the dock.
  robot_.charge = 6;
  start({{"charge_settle_sec", rclcpp::ParameterValue(2.0)}});
  ASSERT_TRUE(wait_charge_state("line_charging"));
  std::mutex mutex;
  std::optional<uint8_t> status;
  auto battery = tester_->create_subscription<sensor_msgs::msg::BatteryState>(
    "battery", rclcpp::SensorDataQoS(),
    [&](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex);
      if (msg->present) {
        status = msg->power_supply_status;
      }
    });
  ASSERT_TRUE(
    wait_for(
      [&] {
        std::lock_guard<std::mutex> lock(mutex);
        return status.has_value();
      }, 5000ms));
  {
    std::lock_guard<std::mutex> lock(mutex);
    EXPECT_EQ(*status, sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING);
  }
  for (int i = 0; i < 20; ++i) {
    drive(0.3);
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(velocity_count(), 0);  // hands off, as on the dock

  robot_.charge = 2;  // on the dock
  ASSERT_TRUE(wait_charge_state("charging"));
  battery.reset();
}

TEST_F(DriverNode, SendOnCommandSendsNothingDuringTheChargeTask)
{
  robot_.charge = 2;  // charging
  start(
    {{"send_on_command", rclcpp::ParameterValue(true)},
      {"charge_settle_sec", rclcpp::ParameterValue(2.0)}});
  ASSERT_TRUE(wait_charge_state("charging"));
  for (int i = 0; i < 40; ++i) {  // pushed sticks and zeros: nothing, no zero either
    drive(i % 2 ? 0.3 : 0.0);
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(velocity_count(), 0);

  robot_.charge = 0;  // the task ended: hands off for charge_settle_sec more
  ASSERT_TRUE(wait_charge_state("idle"));
  for (int i = 0; i < 20; ++i) {
    drive(0.3);
    std::this_thread::sleep_for(20ms);
  }
  EXPECT_EQ(velocity_count(), 0);
  EXPECT_TRUE(drive_until_sent(0.3));  // hands on again
}

// ---- dock: clearing a task in error ----

TEST_F(DriverNode, DockClearsAnErrorThenStartsCharging)
{
  // The vendor's task in error: Charge 2, idle, then Charge 1, answered after 1 s while the
  // robot reports idle, longer than charge_settle_sec: the dock call's own hold keeps the sticks
  // out until the robot reports its task.
  robot_.charge = 4;
  robot_.respond(
    [this](const dp::Message & m) {
      FakeRobot::Answer ok;
      if (is_charge(m, dp::charge::kClear)) {
        robot_.set_charge_after(0, 100ms);  // cleared: idle a moment later
      } else if (is_charge(m, dp::charge::kStart)) {
        ok.delay = 1000ms;
        robot_.set_charge_after(1, 1000ms);  // going to the dock
      }
      return ok;
    });
  start(
    {{"send_on_command", rclcpp::ParameterValue(true)},
      {"charge_settle_sec", rclcpp::ParameterValue(0.5)}});
  ASSERT_TRUE(wait_charge_state("error"));
  start_driving(0.3);
  const auto res = call("dock");
  EXPECT_TRUE(res.success) << res.message;
  EXPECT_TRUE(contains(res.message, "cleared the vendor's charge error (Charge 2), then "
    "autonomous charging started")) << res.message;
  ASSERT_TRUE(wait_charge_state("docking"));
  std::this_thread::sleep_for(200ms);
  stop_driving();
  // Charge 2, idle, Charge 1; no velocity at all: hands off from the error on.
  EXPECT_EQ(sent(), (std::vector<std::string>{"C2", "C1"}));
}

TEST_F(DriverNode, DockClearsAStartRefusedInErrorThenStartsCharging)
{
  // Charge 1 refused as not allowed, and the robot's next basic status shows its task in error:
  // Charge 2, then Charge 1 once more. The clear is answered after 1 s of idle reports, longer
  // than charge_settle_sec: only the dock call's own hold keeps the sticks out.
  auto starts = std::make_shared<std::atomic<int>>(0);
  robot_.respond(
    [this, starts](const dp::Message & m) {
      FakeRobot::Answer ok;
      if (is_charge(m, dp::charge::kStart) && ++*starts == 1) {
        robot_.set_charge_after(4, 0ms);  // in error
        return refused_not_allowed();
      }
      if (is_charge(m, dp::charge::kClear)) {
        ok.delay = 1000ms;
        robot_.set_charge_after(0, 100ms);  // cleared: idle a moment later
      } else if (is_charge(m, dp::charge::kStart)) {
        robot_.set_charge_after(1, 0ms);  // going to the dock
      }
      return ok;
    });
  start(
    {{"send_on_command", rclcpp::ParameterValue(true)},
      {"charge_settle_sec", rclcpp::ParameterValue(0.5)}});
  ASSERT_TRUE(wait_charge_state("idle"));
  ASSERT_TRUE(drive_until_sent(0.3));
  start_driving(0.3);
  std::this_thread::sleep_for(200ms);
  const auto res = call("dock");
  EXPECT_TRUE(res.success) << res.message;
  EXPECT_TRUE(contains(res.message, "Charge 1 was refused (Not allowed operation, "
    "charge_state error): cleared the vendor's charge task (Charge 2), then autonomous charging "
    "started")) << res.message;
  ASSERT_TRUE(wait_charge_state("docking"));
  std::this_thread::sleep_for(200ms);
  stop_driving();
  // One zero before the first Charge 1 (Dharma's motion stops), then no velocity at all.
  const auto all = sent();
  const auto first = std::find(all.begin(), all.end(), "C1");
  ASSERT_NE(first, all.end());
  ASSERT_NE(first, all.begin());
  EXPECT_EQ(*(first - 1), "0");
  EXPECT_EQ(sent_from_dock(), (std::vector<std::string>{"C1", "C2", "C1"}));
}

TEST_F(DriverNode, DockLeavesAStartRefusedWhileIdle)
{
  // Charge 1 refused as not allowed while the robot reports idle: no Charge 2. A task the robot
  // has started (the vendor remote or app) and not reported yet refuses too, and Charge 2 would
  // end it.
  robot_.respond(
    [](const dp::Message & m) {
      return is_charge(m, dp::charge::kStart) ? refused_not_allowed() : FakeRobot::Answer();
    });
  start({});
  ASSERT_TRUE(wait_charge_state("idle"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(
    res.message, "start autonomous charging failed: Not allowed operation (charge_state idle), "
    "not cleared: dock clears only a task in error; the vendor remote or app may be needed");
  EXPECT_EQ(sent_from_dock(), (std::vector<std::string>{"C1"}));
}

TEST_F(DriverNode, DockNeverClearsWhileTheTaskRuns)
{
  // Refused, and the robot reports its task (docking) after the answer: no Charge 2.
  robot_.respond(
    [this](const dp::Message & m) {
      if (is_charge(m, dp::charge::kStart)) {
        robot_.set_charge_after(1, 0ms);
        return refused_not_allowed();
      }
      return FakeRobot::Answer();
    });
  start({});
  ASSERT_TRUE(wait_charge_state("idle"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(
    res.message, "start autonomous charging failed: Not allowed operation (charge_state "
    "docking), not cleared: Charge 2 is never sent while the vendor's task runs");
  EXPECT_EQ(charge_requests(dp::charge::kClear), 0);
  EXPECT_EQ(charge_requests(dp::charge::kStart), 1);
}

TEST_F(DriverNode, DockWhileChargingSendsNothing)
{
  robot_.charge = 2;
  start({});
  ASSERT_TRUE(wait_charge_state("charging"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_TRUE(contains(res.message, "not sent: the vendor's auto-charge runs (charging)"))
    << res.message;
  EXPECT_TRUE(sent().empty());
}

TEST_F(DriverNode, DockClearThatNeverReachesIdleFails)
{
  robot_.charge = 4;  // stays in error after Charge 2
  start({{"dock_clear_timeout", rclcpp::ParameterValue(0.5)}});
  ASSERT_TRUE(wait_charge_state("error"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(
    res.message, "cleared the vendor's charge error (Charge 2), but the robot still reports "
    "charge_state error 0.5 s after: Charge 1 not sent; the vendor remote or app may be needed");
  EXPECT_EQ(sent(), (std::vector<std::string>{"C2"}));
}

TEST_F(DriverNode, DockClearsOncePerCall)
{
  // Refused after the clear while the robot reports idle: the fault, and what may help; no
  // second Charge 2, and the gait is left alone.
  robot_.charge = 4;
  robot_.push_faults = true;
  robot_.fault = 0x9409;
  robot_.respond(
    [this](const dp::Message & m) {
      if (is_charge(m, dp::charge::kClear)) {
        robot_.set_charge_after(0, 100ms);
      }
      return is_charge(m, dp::charge::kStart) ? refused_not_allowed() : FakeRobot::Answer();
    });
  start({});
  ASSERT_TRUE(wait_charge_state("error"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(
    res.message, "cleared the vendor's charge error (Charge 2), then start autonomous charging "
    "failed: Not allowed operation (charge_state idle, 0x9409 charge_arrival_timeout (ERROR)): "
    "the vendor remote or app may be needed; the robot stays idle: the vendor's auto-charge may "
    "want the basic gait, which the driver does not set");
  EXPECT_EQ(sent_from_dock(), (std::vector<std::string>{"C2", "C1"}));
  EXPECT_EQ(robot_.count(dp::type::kMotion, dp::command::kGait), 0);
}

TEST_F(DriverNode, DockWithoutAutoClearAnswersAsBefore)
{
  robot_.respond(
    [](const dp::Message & m) {
      return is_charge(m, dp::charge::kStart) ? refused_not_allowed() : FakeRobot::Answer();
    });
  start({{"dock_auto_clear", rclcpp::ParameterValue(false)}});
  ASSERT_TRUE(wait_charge_state("idle"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(
    res.message, "start autonomous charging failed: Not allowed operation (charge_state idle)");
  EXPECT_EQ(sent_from_dock(), (std::vector<std::string>{"C1"}));

  robot_.charge = 4;  // an error: refused, nothing sent
  ASSERT_TRUE(wait_charge_state("error"));
  const auto in_error = call("dock");
  EXPECT_FALSE(in_error.success);
  EXPECT_EQ(
    in_error.message, "not sent: the vendor's charge task is in error: hands off until it is "
    "cleared with the vendor remote or app");
  EXPECT_EQ(sent_from_dock(), (std::vector<std::string>{"C1"}));
}

TEST_F(DriverNode, EmergencyStopEndsTheDockCallBeforeCharge1)
{
  robot_.charge = 4;
  robot_.respond(
    [this](const dp::Message & m) {
      if (is_charge(m, dp::charge::kClear)) {
        robot_.set_charge_after(0, 1500ms);  // a slow clear
      }
      return FakeRobot::Answer();
    });
  start({{"dock_clear_timeout", rclcpp::ParameterValue(3.0)}});
  ASSERT_TRUE(wait_charge_state("error"));
  auto dock = call_async("dock");
  ASSERT_TRUE(wait_for([&] {return charge_requests(dp::charge::kClear) == 1;}, 3000ms));
  const auto estop = call("emergency_stop");
  EXPECT_TRUE(estop.success) << estop.message;
  ASSERT_EQ(dock.wait_for(10s), std::future_status::ready);
  const auto res = dock.get();
  EXPECT_FALSE(res->success);
  EXPECT_EQ(
    res->message, "cleared the vendor's charge error (Charge 2), then stopped: emergency_stop "
    "was called; Charge 1 not sent");
  std::this_thread::sleep_for(1700ms);  // the robot reports idle: still no Charge 1
  EXPECT_EQ(charge_requests(dp::charge::kStart), 0);
}

TEST_F(DriverNode, DockDoesNotClearAfterAnEmergencyStop)
{
  // The vendor's task docks and a person steps in its way: emergency_stop breaks it (Charge 4).
  // A dock call then clears nothing and starts nothing (people first), till stand_up or
  // control_right; the vendor remote or app clears it.
  robot_.charge = 1;
  start({});
  ASSERT_TRUE(wait_charge_state("docking"));
  const auto estop = call("emergency_stop");
  ASSERT_TRUE(estop.success) << estop.message;
  robot_.charge = 4;
  ASSERT_TRUE(wait_charge_state("error"));
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(
    res.message, "not sent: the vendor's charge task is in error: hands off until it is cleared "
    "with the vendor remote or app; not cleared: emergency_stop was called since the last "
    "stand_up or control_right");
  EXPECT_EQ(charge_requests(dp::charge::kClear), 0);
  EXPECT_EQ(charge_requests(dp::charge::kStart), 0);
}

TEST_F(DriverNode, TheErrorSaysDockClearsIt)
{
  // With dock_auto_clear the reason of a task in error (refusals, the log, diagnostics) says
  // dock clears it; after an emergency_stop dock does not, and the reason does not say it.
  robot_.charge = 4;
  start({});
  ASSERT_TRUE(wait_charge_state("error"));
  const auto stand = call("stand_up");
  EXPECT_FALSE(stand.success);
  EXPECT_EQ(
    stand.message, "the vendor's charge task is in error: hands off until it is cleared with "
    "the vendor remote or app; dock clears it");
  ASSERT_TRUE(call("emergency_stop").success);
  const auto control = call("control_right");
  EXPECT_FALSE(control.success);
  EXPECT_EQ(
    control.message, "the vendor's charge task is in error: hands off until it is cleared with "
    "the vendor remote or app");
}

TEST_F(DriverNode, ASecondDockDuringAClearSaysADockRuns)
{
  // A dock call that clears takes seconds (Dharma's call times out after 10 s): a second dock, or
  // a stand_up, says a dock call runs.
  robot_.charge = 4;
  robot_.respond(
    [this](const dp::Message & m) {
      if (is_charge(m, dp::charge::kClear)) {
        robot_.set_charge_after(0, 1500ms);  // a slow clear
      }
      return FakeRobot::Answer();
    });
  start({{"dock_clear_timeout", rclcpp::ParameterValue(3.0)}});
  ASSERT_TRUE(wait_charge_state("error"));
  auto first = call_async("dock");
  ASSERT_TRUE(wait_for([&] {return charge_requests(dp::charge::kClear) == 1;}, 3000ms));
  const auto second = call("dock");
  EXPECT_FALSE(second.success);
  EXPECT_EQ(second.message, "busy: a dock call runs; charge_state shows where it is");
  const auto stand = call("stand_up");
  EXPECT_EQ(stand.message, "busy: a dock call runs; charge_state shows where it is");
  ASSERT_EQ(first.wait_for(10s), std::future_status::ready);
  EXPECT_TRUE(first.get()->success) << first.get()->message;
  EXPECT_EQ(charge_requests(dp::charge::kClear), 1);
}

TEST_F(DriverNode, DockAfterAReconnectWaitsForItsBasicStatus)
{
  // The robot was in error when the link dropped; meanwhile the vendor remote cleared it and the
  // robot docked: it charges. On the new connection the motion reports come first and the state
  // keeps the earlier connection's Charge 4: dock waits for a basic status from after the call
  // and sends nothing into the charging (Charge 2 would cut it).
  robot_.charge = 4;
  start({{"request_timeout", rclcpp::ParameterValue(1.0)}});
  ASSERT_TRUE(wait_charge_state("error"));
  ASSERT_TRUE(reconnect_without_basic_status(2).has_value());
  const auto res = call("dock");
  EXPECT_FALSE(res.success);
  EXPECT_EQ(res.message, "not sent: no basic status from the robot in 1.0 s");
  robot_.push_basic = true;
  ASSERT_TRUE(wait_charge_state("charging"));
  const auto again = call("dock");
  EXPECT_FALSE(again.success);
  EXPECT_TRUE(contains(again.message, "not sent: the vendor's auto-charge runs (charging)"))
    << again.message;
  EXPECT_TRUE(sent().empty());
}

TEST_F(DriverNode, DockAfterAReconnectSendsNothingIntoATaskStartedMeanwhile)
{
  // Idle when the link dropped; meanwhile the vendor's task started. dock waits for the new
  // connection's basic status: docking, so neither the zero nor Charge 1 goes.
  start({});
  ASSERT_TRUE(wait_charge_state("idle"));
  ASSERT_TRUE(reconnect_without_basic_status(1).has_value());
  auto dock = call_async("dock");
  std::this_thread::sleep_for(300ms);
  robot_.push_basic = true;  // docking
  ASSERT_EQ(dock.wait_for(10s), std::future_status::ready);
  const auto res = dock.get();
  EXPECT_FALSE(res->success);
  EXPECT_TRUE(contains(res->message, "not sent: the vendor's auto-charge runs (docking)"))
    << res->message;
  EXPECT_TRUE(sent().empty());
}

}  // namespace
