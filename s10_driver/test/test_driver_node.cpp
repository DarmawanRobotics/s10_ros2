// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// The driver node (src/driver_node.cpp, built in without its main()) against the fake robot:
// cmd_vel sent on receipt (send_on_command) and at the control rate without it, and nothing sent
// during the vendor's charge task.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "deep_protocol/messages.hpp"
#include "fake_robot.hpp"

// src/driver_node.cpp
std::shared_ptr<rclcpp::Node> make_deep_driver_node(const rclcpp::NodeOptions & options);

namespace
{

namespace dp = deep_protocol;
using deep_protocol_test::FakeRobot;
using deep_protocol_test::wait_for;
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

// The driver node against a fake robot on its own executor, and a tester node beside it with
// cmd_vel and charge_state.
class DriverNode : public ::testing::Test
{
protected:
  void start(const std::map<std::string, rclcpp::ParameterValue> & parameters)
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
    driver_ = make_deep_driver_node(options);

    tester_ = std::make_shared<rclcpp::Node>("driver_tester", ns);
    cmd_pub_ = tester_->create_publisher<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    charge_sub_ = tester_->create_subscription<std_msgs::msg::String>(
      "charge_state", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        charge_state_ = msg->data;
      });
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 6);
    executor_->add_node(driver_);
    executor_->add_node(tester_);
    spin_ = std::thread([this] {executor_->spin();});
  }

  void TearDown() override
  {
    if (executor_) {
      executor_->cancel();
      spin_.join();
      executor_->remove_node(tester_);
      executor_->remove_node(driver_);
    }
    charge_sub_.reset();
    cmd_pub_.reset();
    tester_.reset();
    driver_.reset();  // zero (unless hands off), then the connection closes
  }

  void drive(double vx)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    cmd_pub_->publish(msg);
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

  FakeRobot robot_{nullptr};
  rclcpp::Node::SharedPtr driver_;
  rclcpp::Node::SharedPtr tester_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr charge_sub_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_;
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

}  // namespace
