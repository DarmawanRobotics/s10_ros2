// The ROS 2 driver node: the Dharma robot driver contract v1 over the DEEP Robotics protocol.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
// The packages differ only in DEEP_DEFAULT_MODEL (CMakeLists.txt) and the executable name.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

#ifdef DEEP_WITH_DRDDS
#include "drdds/msg/nav_cmd.hpp"
#endif

#include "deep_protocol/charge.hpp"
#include "deep_protocol/client.hpp"
#include "deep_protocol/control.hpp"
#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"
#include "deep_protocol/motion.hpp"
#include "deep_protocol/state.hpp"

#ifndef DEEP_DEFAULT_MODEL
#error "DEEP_DEFAULT_MODEL must name the default model (s10, m20s)"
#endif

namespace dp = deep_protocol;
using std::placeholders::_1;
using std::placeholders::_2;
using Trigger = std_srvs::srv::Trigger;

namespace
{

constexpr double kMotionStale = 0.5;   // s: no motion report this long, no odometry
constexpr double kImuStale = 0.5;      // s: an older /IMU sample gives no heading
constexpr double kPacedTickRate = 100.0;  // Hz: the control timer with send_on_command

double steady_now()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string join(const std::vector<std::string> & items)
{
  std::string out;
  for (const auto & item : items) {
    out += (out.empty() ? "" : ", ") + item;
  }
  return out;
}

// Yaw of a quaternion; nullopt when it is not a unit quaternion (no orientation given).
std::optional<double> yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 0.1) {
    return std::nullopt;
  }
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::Quaternion quaternion_rpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  geometry_msgs::msg::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

std::string seconds_text(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", value);
  return text;
}

double finite_mean(const std::vector<double> & values)
{
  double sum = 0.0;
  int count = 0;
  for (double v : values) {
    if (std::isfinite(v)) {
      sum += v;
      ++count;
    }
  }
  return count > 0 ? sum / count : dp::kUnknown;
}

}  // namespace

class DeepDriverNode : public rclcpp::Node
{
public:
  explicit DeepDriverNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node(std::string(DEEP_DEFAULT_MODEL) + "_driver", options),
    gate_(0.5, 1.0),
    pacer_(0.0, 0.05, 0.05)
  {
    read_parameters();

    const auto qos = rclcpp::QoS(10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", qos);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", rclcpp::QoS(50));
    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery", qos);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", qos);
    // the body height the robot stands at (MotionStatus Height): base_link above the floor
    height_pub_ = create_publisher<std_msgs::msg::Float32>("height", qos);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", qos);
    charge_pub_ = create_publisher<std_msgs::msg::String>(
      "charge_state", rclcpp::QoS(1).reliable().transient_local());
    if (publish_tf_) {
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
#ifdef DEEP_WITH_DRDDS
    if (via_topic_) {
      nav_cmd_pub_ = create_publisher<drdds::msg::NavCmd>(nav_cmd_topic_, qos);
    }
#endif

    // cmd_vel and the control timer in their own group, off the IMU (200 Hz) and the odometry;
    // the latest command only (KeepLast 1, reliable, volatile: the mux's command QoS).
    control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions cmd_options;
    cmd_options.callback_group = control_group_;
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      std::bind(&DeepDriverNode::on_cmd_vel, this, _1), cmd_options);
    if (imu_source_ == "topic") {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_input_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DeepDriverNode::on_imu, this, _1));
    }

    services_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    add_service("stand_up", &DeepDriverNode::on_stand_up);
    add_service("sit_down", &DeepDriverNode::on_sit_down);
    add_service("emergency_stop", &DeepDriverNode::on_emergency_stop);
    add_service("control_right", &DeepDriverNode::on_control_right);
    add_service("dock", &DeepDriverNode::on_dock);
    add_service("undock", &DeepDriverNode::on_undock);
    add_service("flat_gait", &DeepDriverNode::on_flat_gait);
    add_service("stairs_gait", &DeepDriverNode::on_stairs_gait);

    control_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_rate_),
      std::bind(&DeepDriverNode::on_control_tick, this), control_group_);
    odom_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / odom_rate_),
      std::bind(&DeepDriverNode::on_odom_tick, this));
    slow_timer_ = create_wall_timer(
      std::chrono::seconds(1), std::bind(&DeepDriverNode::on_slow_tick, this));

    dp::Client::Callbacks callbacks;
    callbacks.on_report = [this](dp::Report report, const dp::RobotState & state) {
        on_report(report, state);
      };
    callbacks.on_link = [this](bool up, const std::string & why) {on_link(up, why);};
    client_ = std::make_unique<dp::Client>(client_config_, callbacks);
    client_->start();

    char velocity_path[160];
    if (via_topic_) {
      std::snprintf(velocity_path, sizeof(velocity_path), "%s at 10 Hz", nav_cmd_topic_.c_str());
    } else if (send_on_command_) {
      std::snprintf(
        velocity_path, sizeof(velocity_path), "protocol velocity command on receipt (one per "
        "%.3f s on average, a burst of %.0f; again after %.3f s without one)", min_send_gap_,
        dp::kSendBurst, 1.0 / control_frequency_);
    } else {
      std::snprintf(
        velocity_path, sizeof(velocity_path), "protocol velocity command at %.1f Hz",
        control_frequency_);
    }
    RCLCPP_INFO(
      get_logger(), "%s: %s %s:%d, cmd_vel -> %s, limits %.2f m/s, %.2f m/s, %.2f rad/s%s, "
      "hands off during the vendor's charge task and %.1f s after%s",
      model_->name.c_str(), client_config_.transport.tls ? "TLS" : "TCP",
      client_config_.transport.host.c_str(), client_config_.transport.port, velocity_path,
      limits_.max_vx, limits_.max_vy, limits_.max_wz,
      take_on_cmd_vel_ ? ", a drive command takes control while the robot stands" : "",
      charge_settle_, dock_auto_clear_ ? ", dock clears a task in error once" : "");
    take_thread_ = std::thread([this] {take_loop();});  // last: nothing after it throws
  }

  ~DeepDriverNode() override
  {
    shutdown_robot();
  }

  // Zero, then close the connection; safe to call twice.
  void shutdown_robot()
  {
    if (shut_down_.exchange(true)) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(take_mutex_);  // the take thread sees shut_down_
    }
    take_cv_.notify_all();
    {
      // After shut_down_: a command checked under this lock before it has left already, none
      // leaves after it (may_send), so the zero below is the last velocity command.
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();
    }
    const auto hands_off_reason = hands_off();
    if (client_ && client_->linked() && hands_off_reason.empty()) {
      send_velocity(dp::Velocity{});
      RCLCPP_INFO(get_logger(), "shutdown: zero velocity sent");
    } else if (client_ && client_->linked()) {
      RCLCPP_INFO(get_logger(), "shutdown: nothing sent (%s)", hands_off_reason.c_str());
    }
    if (client_) {
      client_->stop();  // also ends a call the take thread waits on
    }
    if (take_thread_.joinable()) {
      take_thread_.join();
    }
  }

private:
  using ServiceHandler = void (DeepDriverNode::*)(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response>);

  void add_service(const std::string & name, ServiceHandler handler)
  {
    services_.push_back(
      create_service<Trigger>(
        name, std::bind(handler, this, _1, _2), rclcpp::ServicesQoS(), services_group_));
  }

  void read_parameters()
  {
    const auto model_key = declare_parameter<std::string>("model", DEEP_DEFAULT_MODEL);
    model_ = dp::find_model(model_key);
    if (model_ == nullptr) {
      throw std::invalid_argument(
              "model '" + model_key + "' unknown; known: " + join(dp::model_keys()));
    }

    auto & transport = client_config_.transport;
    transport.host = declare_parameter<std::string>("robot_ip", "10.21.33.103");
    transport.port = static_cast<int>(declare_parameter<int64_t>("port", 30003));
    const auto kind = declare_parameter<std::string>("transport", "tls");
    if (kind != "tls" && kind != "tcp") {
      throw std::invalid_argument("transport must be tls or tcp, not '" + kind + "'");
    }
    transport.tls = kind == "tls";
    transport.tls_verify = declare_parameter<bool>("tls_verify", false);
    transport.tls_ca_file = declare_parameter<std::string>("tls_ca_file", "");
    transport.connect_timeout = declare_parameter<double>("connect_timeout", 2.0);
    if (transport.tls && !transport.tls_verify) {
      RCLCPP_WARN(
        get_logger(), "tls_verify is false: the robot's TLS certificate is not checked "
        "(it is self-signed); set tls_verify and tls_ca_file to check it");
    }

    double heartbeat_rate = declare_parameter<double>("heartbeat_rate", 2.0);
    if (!(heartbeat_rate >= 1.0)) {
      RCLCPP_WARN(get_logger(), "heartbeat_rate %.2f below 1 Hz: using 1 Hz", heartbeat_rate);
      heartbeat_rate = 1.0;
    }
    client_config_.heartbeat_period = 1.0 / heartbeat_rate;
    client_config_.link_timeout = declare_parameter<double>("link_timeout", 1.0);
    client_config_.reconnect_period = declare_parameter<double>("reconnect_period", 1.0);
    request_timeout_ = declare_parameter<double>("request_timeout", 3.0);
    stand_timeout_ = declare_parameter<double>("stand_timeout", 15.0);

    const double cmd_timeout = declare_parameter<double>("cmd_timeout", 0.5);
    const double zero_hold = declare_parameter<double>("zero_hold", 1.0);
    gate_ = dp::VelocityGate(cmd_timeout, zero_hold);
    control_frequency_ = std::max(1.0, declare_parameter<double>("control_frequency", 20.0));

    const auto via = declare_parameter<std::string>("velocity_via", "protocol");
    if (via != "protocol" && via != "topic") {
      throw std::invalid_argument("velocity_via must be protocol or topic, not '" + via + "'");
    }
    nav_cmd_topic_ = declare_parameter<std::string>("nav_cmd_topic", "/NAV_CMD");
    via_topic_ = via == "topic";
#ifndef DEEP_WITH_DRDDS
    if (via_topic_) {
      RCLCPP_ERROR(
        get_logger(), "velocity_via topic needs the driver built with -DWITH_DRDDS=ON "
        "(drdds/msg/NavCmd): using the protocol velocity command");
      via_topic_ = false;
    }
#endif
    // Each command on receipt (the protocol path): the control timer at kPacedTickRate asks the
    // pacer; control_frequency is the keepalive. Off: the gate's output at control_frequency.
    send_on_command_ = declare_parameter<bool>("send_on_command", false);
    min_send_gap_ = std::max(0.0, declare_parameter<double>("min_send_gap", 0.02));
    if (send_on_command_ && via_topic_) {
      RCLCPP_WARN(
        get_logger(), "send_on_command needs velocity_via protocol: %s at 10 Hz",
        nav_cmd_topic_.c_str());
      send_on_command_ = false;
    }
    control_rate_ = via_topic_ ? 10.0 :
      send_on_command_ ? std::max(kPacedTickRate, control_frequency_) : control_frequency_;
    pacer_ = dp::SendPacer(min_send_gap_, 1.0 / control_frequency_, 1.0 / control_rate_);

    limits_.max_vx = declare_parameter<double>("max_vx", model_->max_vx);
    limits_.max_vy = declare_parameter<double>("max_vy", model_->max_vy);
    limits_.max_wz = declare_parameter<double>("max_wz", model_->max_wz);
    take_on_cmd_vel_ = declare_parameter<bool>("take_control_on_cmd_vel", true);
    take_retry_ = std::max(0.0, declare_parameter<double>("take_control_retry_sec", 2.0));
    charge_settle_ = std::max(
      0.0, declare_parameter<double>("charge_settle_sec", dp::kChargeSettle));
    charge_ = dp::ChargeGuard(charge_settle_);
    dock_auto_clear_ = declare_parameter<bool>("dock_auto_clear", true);
    dock_clear_timeout_ = std::max(0.0, declare_parameter<double>("dock_clear_timeout", 5.0));

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    publish_tf_ = declare_parameter<bool>("publish_tf", false);
    odom_rate_ = std::max(1.0, declare_parameter<double>("odom_rate", 50.0));
    odom_yaw_source_ = declare_parameter<std::string>("odom_yaw_source", "imu");
    if (odom_yaw_source_ != "imu" && odom_yaw_source_ != "integrate") {
      throw std::invalid_argument("odom_yaw_source must be imu or integrate");
    }

    imu_source_ = declare_parameter<std::string>("imu_source", "topic");
    if (imu_source_ != "topic" && imu_source_ != "protocol" && imu_source_ != "none") {
      throw std::invalid_argument("imu_source must be topic, protocol or none");
    }
    imu_input_topic_ = declare_parameter<std::string>("imu_input_topic", "/IMU");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    joint_names_ = declare_parameter<std::vector<std::string>>(
      "joint_names", model_->joint_names);
  }

  // ---- link and reports (I/O thread) ----

  void on_link(bool up, const std::string & why)
  {
    {
      std::lock_guard<std::mutex> lock(reason_mutex_);
      link_reason_ = up ? "" : why;
    }
    if (up) {
      RCLCPP_INFO(get_logger(), "robot link up: %s", why.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();  // link lost: zero; nothing stale is sent after a reconnect
    }
    if (ever_linked_) {
      RCLCPP_ERROR(get_logger(), "robot link lost: %s; reconnecting", why.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "waiting for the robot: %s", why.c_str());
    }
  }

  std::string link_reason() const
  {
    std::lock_guard<std::mutex> lock(reason_mutex_);
    return link_reason_;
  }

  void on_report(dp::Report report, const dp::RobotState & state)
  {
    ever_linked_ = true;
    if (report == dp::Report::kMotion) {
      {
        std::lock_guard<std::mutex> lock(motion_mutex_);
        motion_ = dp::Velocity{state.linear_x, state.linear_y, state.angular_z};
        motion_yaw_ = state.yaw;
        motion_stamp_ = steady_now();
      }
      publish_joints(state);
      publish_height(state);
      if (imu_source_ == "protocol") {
        publish_protocol_imu(state);
      }
    } else if (report == dp::Report::kBasic) {
      const double now = steady_now();
      {
        std::lock_guard<std::mutex> lock(charge_mutex_);
        charge_.report(state.charge, now);
      }
      {
        // After the guard: a call that sees this stamp (wait_charge) sees the guard with it.
        std::lock_guard<std::mutex> lock(motion_mutex_);
        basic_stamp_ = now;
      }
      const auto charge = dp::charge_state_text(state.charge);
      if (!charge.empty() && charge != last_charge_state_) {
        last_charge_state_ = charge;
        std_msgs::msg::String msg;
        msg.data = charge;
        charge_pub_->publish(msg);
      }
      if (state.charge != last_charge_) {
        if (last_charge_ >= 0 || state.charge > 0) {
          RCLCPP_INFO(
            get_logger(), "charge: %s (Charge %d)", dp::charge_task_text(state.charge).c_str(),
            state.charge);
        }
        last_charge_ = state.charge;
      }
      if (!model_checked_ && !state.model.empty()) {
        model_checked_ = true;
        if (!dp::model_matches(*model_, state.model)) {
          RCLCPP_WARN(
            get_logger(), "the robot reports model '%s'; this driver is set for %s",
            state.model.c_str(), model_->name.c_str());
        }
      }
    }
  }

  void publish_height(const dp::RobotState & state)
  {
    // 0 when the report has no Height (or the robot gives none): nothing rather than a floor at
    // base_link
    if (!(state.height > 0.0)) {
      return;
    }
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(state.height);
    height_pub_->publish(msg);
  }

  void publish_joints(const dp::RobotState & state)
  {
    if (state.joints.empty()) {
      return;
    }
    if (state.joints.size() != joint_names_.size()) {
      RCLCPP_WARN_ONCE(
        get_logger(), "the robot reports %zu joint angles, joint_names has %zu: no joint_states",
        state.joints.size(), joint_names_.size());
      return;
    }
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = joint_names_;
    msg.position = state.joints;
    joint_pub_->publish(msg);
  }

  void publish_protocol_imu(const dp::RobotState & state)
  {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now();
    msg.header.frame_id = imu_frame_;
    msg.orientation = quaternion_rpy(state.roll, state.pitch, state.yaw);
    msg.angular_velocity.x = state.omega[0];
    msg.angular_velocity.y = state.omega[1];
    msg.angular_velocity.z = state.omega[2];
    msg.linear_acceleration.x = state.acceleration[0];
    msg.linear_acceleration.y = state.acceleration[1];
    msg.linear_acceleration.z = state.acceleration[2];
    for (int i : {0, 4, 8}) {
      msg.orientation_covariance[i] = 0.01;
      msg.angular_velocity_covariance[i] = 0.001;
      msg.linear_acceleration_covariance[i] = 0.01;
    }
    imu_pub_->publish(msg);
  }

  // ---- ROS inputs ----

  // Why the driver keeps its hands off the robot now (the vendor's charge task); "" when not.
  std::string hands_off()
  {
    std::lock_guard<std::mutex> lock(charge_mutex_);
    return hands_off_locked(steady_now());
  }

  // hands_off() under charge_mutex_: the ChargeGuard's reason, and for a task in error that dock
  // clears it when it would (dock_auto_clear, no emergency_stop since the last stand_up or
  // control_right).
  std::string hands_off_locked(double now) const
  {
    auto why = charge_.reason(now);
    if (charge_.charge() == dp::kChargeError && dock_auto_clear_ && !estopped()) {
      why += "; dock clears it";
    }
    return why;
  }

  bool control_held(const dp::RobotState & state) const
  {
    return client_->linked() && state.usage_mode == dp::usage_mode::kNavigation;
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const auto v = dp::clamp({msg->linear.x, msg->linear.y, msg->angular.z}, limits_);
    const auto why = hands_off();
    if (!why.empty()) {
      // The vendor's charge task drives: nothing is forwarded, no take (zeros neither).
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "cmd_vel ignored: %s", why.c_str());
      return;
    }
    if (taking_) {
      return;  // a take runs: dropped until control is held
    }
    if (!control_held(client_->state()) || take_unfinished_) {
      request_take(v);  // dropped; a drive command may take control
      return;
    }
    std::lock_guard<std::mutex> lock(gate_mutex_);
    const double now = steady_now();
    if (!send_on_command_) {
      gate_.command(v, now);  // the control tick sends it
      return;
    }
    // On receipt: sent under the gate lock after the control tick's checks, so a dock call's
    // hold (taken under it too) comes before this command leaves or after, never between the
    // check and the send.
    if (!may_send(client_->state(), hands_off())) {
      gate_.reset();
      pacer_.reset();
      return;
    }
    gate_.command(v, now);
    if (pacer_.on_command(v, now)) {
      send_gate_output(now);
    }
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    sensor_msgs::msg::Imu out = *msg;
    out.header.frame_id = imu_frame_;
    if (out.header.stamp.sec == 0 && out.header.stamp.nanosec == 0) {
      out.header.stamp = now();
    }
    imu_pub_->publish(out);
    const auto yaw = msg->orientation_covariance[0] < 0.0 ? std::nullopt :
      yaw_of(msg->orientation);
    std::lock_guard<std::mutex> lock(motion_mutex_);
    imu_yaw_ = yaw;
    imu_stamp_ = steady_now();
  }

  // ---- timers ----

  void send_velocity(const dp::Velocity & v)
  {
#ifdef DEEP_WITH_DRDDS
    if (via_topic_) {
      drdds::msg::NavCmd msg;
      const auto stamp = now();
      msg.header.frame_id = 0;
      msg.header.timestamp.sec = static_cast<int32_t>(stamp.nanoseconds() / 1000000000LL);
      msg.header.timestamp.nsec = static_cast<uint32_t>(stamp.nanoseconds() % 1000000000LL);
      msg.data.x_vel = static_cast<float>(v.vx);
      msg.data.y_vel = static_cast<float>(v.vy);
      msg.data.yaw_vel = static_cast<float>(v.wz);
      nav_cmd_pub_->publish(msg);
      return;
    }
#endif
    client_->send(dp::velocity(v.vx, v.vy, v.wz));
  }

  // Whether a velocity command may leave now, `why` being the hands-off reason (ChargeGuard): not
  // during the vendor's charge task, without the link or control, after a take that did not
  // finish, nor once the driver stops (shutdown_robot sets shut_down_ before it takes gate_mutex_:
  // nothing leaves after its zero). state.charge too: a basic status that shows a task may be in
  // the state before the guard has it (on_report comes after the state update). The usage mode
  // and Charge count from a basic status of this connection only: after a reconnect the state
  // keeps the earlier connection's until the first, and the motion report may come before it.
  // Checked under gate_mutex_.
  bool may_send(const dp::RobotState & state, const std::string & why) const
  {
    return !shut_down_ && state.have_basic && why.empty() && state.charge <= 0 &&
           control_held(state) && !take_unfinished_;
  }

  // Under gate_mutex_: sends the gate's output (nothing after zero_hold) and tells the pacer.
  void send_gate_output(double now)
  {
    if (const auto out = gate_.output(now)) {
      send_velocity(*out);
      pacer_.sent(*out, now);
    } else {
      pacer_.reset();  // nothing to send: nothing is held
    }
  }

  void on_control_tick()
  {
    const auto state = client_->state();
    dp::ChargeTask task = dp::ChargeTask::kNone;
    std::string why;
    {
      // Sends under the gate lock: a dock call's hold (taken under it too) comes before this
      // command leaves or after, never between the check and the send.
      std::lock_guard<std::mutex> lock(gate_mutex_);
      const double now = steady_now();
      {
        std::lock_guard<std::mutex> charge_lock(charge_mutex_);
        task = charge_.task(now);
        why = hands_off_locked(now);
      }
      if (!may_send(state, why)) {
        // The vendor's charge task, no link or no control: nothing is sent (no zero either),
        // a stale command is dropped.
        gate_.reset();
        pacer_.reset();
      } else if (!send_on_command_ || pacer_.on_tick(now)) {
        // At control_frequency; with send_on_command a held command or a keepalive.
        send_gate_output(now);
      }
    }
    log_charge_task(task, why);
  }

  // Once per change: hands off for the vendor's charge task, or hands on again.
  void log_charge_task(dp::ChargeTask task, const std::string & why)
  {
    if (task == logged_task_) {
      return;
    }
    const bool was_off = logged_task_ != dp::ChargeTask::kNone;
    logged_task_ = task;
    if (task == dp::ChargeTask::kNone) {
      RCLCPP_INFO(
        get_logger(), "the vendor's charge task is over: cmd_vel, taking control and the stand, "
        "sit, gait and usage mode calls are back");
    } else if (!was_off) {
      RCLCPP_INFO(
        get_logger(), "hands off: %s; cmd_vel dropped (no zero), no take of control, stand, "
        "sit, gait and usage mode calls refused; emergency_stop and undock pass", why.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "hands off: %s", why.c_str());
    }
  }

  void on_odom_tick()
  {
    dp::Velocity v;
    std::optional<double> yaw;
    const double t = steady_now();
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      if (t - motion_stamp_ > kMotionStale) {
        last_odom_ = 0.0;  // no motion reports: no odometry, no step over the gap
        return;
      }
      v = motion_;
      if (odom_yaw_source_ == "imu") {
        if (imu_source_ == "topic" && imu_yaw_ && t - imu_stamp_ <= kImuStale) {
          yaw = imu_yaw_;
        } else if (imu_source_ == "protocol") {
          yaw = motion_yaw_;
        }
      }
    }
    const double dt = last_odom_ > 0.0 ? t - last_odom_ : 0.0;
    last_odom_ = t;
    odom_.update(v, dt, yaw);

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
    msg.header.frame_id = odom_frame_;
    msg.child_frame_id = base_frame_;
    msg.pose.pose.position.x = odom_.x();
    msg.pose.pose.position.y = odom_.y();
    msg.pose.pose.orientation = quaternion_rpy(0.0, 0.0, odom_.yaw());
    msg.twist.twist.linear.x = v.vx;
    msg.twist.twist.linear.y = v.vy;
    msg.twist.twist.angular.z = v.wz;
    // Dead reckoning on a planar robot: x, y, yaw observed; z, roll, pitch not.
    const double unobserved = 1e3;
    msg.pose.covariance = {0.05, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0,
      0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, 0.03};
    msg.twist.covariance = {0.01, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0,
      0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, unobserved, 0, 0, 0, 0, 0, 0, 0.01};
    odom_pub_->publish(msg);

    if (tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = msg.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = odom_.x();
      tf.transform.translation.y = odom_.y();
      tf.transform.rotation = msg.pose.pose.orientation;
      tf_->sendTransform(tf);
    }
  }

  void on_slow_tick()
  {
    const auto state = client_->state();
    publish_battery(state);
    publish_diagnostics(state);
  }

  void publish_battery(const dp::RobotState & state)
  {
    sensor_msgs::msg::BatteryState msg;
    msg.header.stamp = now();
    msg.voltage = static_cast<float>(dp::kUnknown);
    msg.current = static_cast<float>(dp::kUnknown);
    msg.charge = static_cast<float>(dp::kUnknown);
    msg.capacity = static_cast<float>(dp::kUnknown);
    msg.design_capacity = static_cast<float>(dp::kUnknown);
    msg.percentage = static_cast<float>(dp::kUnknown);
    msg.temperature = static_cast<float>(dp::kUnknown);
    msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
    msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
    msg.power_supply_technology =
      sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
    msg.present = false;
    if (client_->linked() && state.have_device && !state.batteries.empty()) {
      std::vector<double> volts, levels, temps;
      bool charging = false;
      std::string serials;
      for (const auto & b : state.batteries) {
        volts.push_back(b.voltage);
        levels.push_back(b.level);
        temps.push_back(b.temperature);
        charging = charging || b.charging;
        serials += (serials.empty() || b.serial.empty() ? "" : ",") + b.serial;
      }
      const double level = finite_mean(levels);
      msg.voltage = static_cast<float>(finite_mean(volts));
      msg.percentage = static_cast<float>(
        std::isfinite(level) ? std::clamp(level / 100.0, 0.0, 1.0) : dp::kUnknown);
      msg.temperature = static_cast<float>(finite_mean(temps));
      charging = charging || dp::charge_powered(state.charge);
      msg.power_supply_status = charging ?
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING :
        sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
      msg.present = true;
      msg.serial_number = serials;
    }
    battery_pub_->publish(msg);
  }

  void publish_diagnostics(const dp::RobotState & state)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const bool linked = client_->linked();
    const bool taking = taking_;
    const bool unfinished = take_unfinished_;
    const auto why = hands_off();
    // cmd_vel is dropped during the vendor's charge task, during a take, and after one that did
    // not finish.
    const bool control = control_held(state) && why.empty() && !taking && !unfinished;
    std::string faults = linked ? dp::faults_text(state.faults) : "";
    if (linked && state.hard_estop == 1) {
      faults = "hardware emergency stop pressed" + std::string(faults.empty() ? "" : ", ") +
        faults;
    }

    DiagnosticStatus status;
    const std::string ns = get_namespace();
    status.name = (ns == "/" ? "" : ns.substr(1) + "/") + "driver";
    status.hardware_id = model_->name;
    if (!linked) {
      status.level = DiagnosticStatus::ERROR;
      const auto reason = link_reason();
      status.message = "no link to the robot" + (reason.empty() ? "" : ": " + reason);
    } else if (!faults.empty()) {
      status.level = DiagnosticStatus::ERROR;  // the hands-off reason follows the faults
      status.message = dp::fault_status_text(faults, why);
    } else if (!why.empty()) {
      status.level = DiagnosticStatus::WARN;
      status.message = "control not held: " + why;
    } else if (taking) {
      status.level = DiagnosticStatus::WARN;
      status.message = "taking control: a drive command while the robot stands";
    } else if (!control) {
      status.level = DiagnosticStatus::WARN;
      status.message = "control not held: " + (unfinished && control_held(state) ?
        std::string("taking control did not finish (usage mode navigation set)") :
        "usage mode " + dp::usage_mode_text(state.usage_mode));
      if (!take_on_cmd_vel_) {
        status.message += " (stand_up or control_right sets navigation)";
      } else if (estopped()) {
        status.message += " (after emergency_stop: stand_up or control_right)";
      } else {
        status.message +=
          "; the next drive command takes it while the robot stands (or stand_up / control_right)";
      }
    } else {
      status.level = DiagnosticStatus::OK;
      status.message = "ok";
    }
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(kv);
      };
    std::string mode;
    if (linked && state.have_basic) {
      mode = dp::usage_mode_text(state.usage_mode) + ", " +
        dp::motion_state_text(state.motion_state) + ", " + dp::gait_text(state.gait);
    }
    add("connected", linked ? "true" : "false");
    add("control", control ? "held" : "not held");
    add("mode", mode);
    add("faults", faults);
    add(
      "model", state.model.empty() ? model_->name :
      model_->name + " (" + state.model + (state.version.empty() ? "" : " " + state.version) +
      ")");
    add("firmware", "not reported by the protocol");
    add("transport", linked ? client_->stream_description() : "");
    add("velocity_via", via_topic_ ? nav_cmd_topic_ : "protocol");
    add("charge", dp::charge_state_text(state.charge));
    add("messages_received", std::to_string(client_->messages_received()));

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    array.status.push_back(status);
    diag_pub_->publish(array);
  }

  // ---- services ----

  bool require_link(Trigger::Response & res)
  {
    if (client_->linked()) {
      return true;
    }
    res.success = false;
    res.message = "no link to the robot";
    return false;
  }

  // Stand, sit, gait and usage mode calls: refused while the vendor's charge task runs.
  bool require_hands_on(Trigger::Response & res)
  {
    const auto why = hands_off();
    if (why.empty()) {
      return true;
    }
    res.success = false;
    res.message = why;
    return false;
  }

  // The answer of a call that finds the sequence lock taken: a dock call that holds it says so
  // (its clear takes seconds), `otherwise` names the others.
  std::string busy_text(const std::string & otherwise) const
  {
    return dock_running_ ? "busy: a dock call runs; charge_state shows where it is" : otherwise;
  }

  bool step(Trigger::Response & res, const std::string & what, const dp::Request & request)
  {
    const auto r = client_->call(request, request_timeout_);
    if (!r.ok) {
      res.success = false;
      res.message = what + " failed: " + r.message;
      RCLCPP_WARN(get_logger(), "%s", res.message.c_str());
    }
    return r.ok;
  }

  void stop_motion()
  {
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();
    }
    send_velocity(dp::Velocity{});
  }

  void on_stand_up(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    const uint64_t estop_epoch = estop_epoch_.load();  // an emergency_stop during it still counts
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res->success = false;
      res->message = busy_text("busy: another stand, sit or gait call runs");
      return;
    }
    if (!require_hands_on(*res)) {
      return;
    }
    const ReportFence fence(*this);  // ends before the sequence lock is released
    if (!require_link(*res) ||
      !step(*res, "usage mode navigation", dp::set_usage_mode(dp::usage_mode::kNavigation)))
    {
      return;
    }
    // Standing already (RL control too, e.g. stood up by the vendor remote or another tool):
    // the S10 does not answer a stand command there (no reply in 3 s, CD1 PRO), so only the
    // usage mode and the gait are set.
    const bool was_standing = dp::is_standing(*model_, client_->state().motion_state);
    if (!was_standing && !step(*res, "stand", dp::set_motion_state(model_->stand))) {
      return;
    }
    const double deadline = steady_now() + stand_timeout_;
    int state = 0;
    while (true) {
      state = client_->state().motion_state;
      if (dp::is_standing(*model_, state)) {
        break;
      }
      if (steady_now() > deadline || !client_->linked()) {
        res->success = false;
        res->message = "not standing after " + std::to_string(static_cast<int>(stand_timeout_)) +
          " s: motion state " + dp::motion_state_text(state);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!step(*res, "flat navigation gait", dp::set_gait(dp::gait::kFlatNavigation))) {
      return;
    }
    control_given(estop_epoch);
    res->success = true;
    res->message = std::string(was_standing ? "already standing (" : "standing (") +
      dp::motion_state_text(state) + "), navigation mode, flat navigation gait";
  }

  void on_sit_down(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res->success = false;
      res->message = busy_text("busy: another stand, sit or gait call runs");
      return;
    }
    if (!require_hands_on(*res)) {
      return;
    }
    const ReportFence fence(*this);  // ends before the sequence lock is released
    if (!require_link(*res)) {
      return;
    }
    stop_motion();
    if (step(*res, "sit", dp::set_motion_state(model_->sit))) {
      res->success = true;
      res->message = "sitting down";
    }
  }

  void on_emergency_stop(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    // Always accepted: no control or sequence needed. Without a link only the hardware
    // emergency stop can stop the robot.
    ++estop_epoch_;  // a take stops before its next step; none starts till stand_up, control_right
    const ReportFence fence(*this);
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      gate_.reset();
    }
    if (!client_->linked()) {
      res->success = false;
      res->message = "no link to the robot: use the hardware emergency stop";
      RCLCPP_ERROR(get_logger(), "emergency_stop: %s", res->message.c_str());
      return;
    }
    send_velocity(dp::Velocity{});
    const auto r = client_->call(dp::set_motion_state(model_->soft_estop), request_timeout_);
    res->success = r.ok;
    res->message = r.ok ? "soft emergency stop (" + dp::motion_state_text(model_->soft_estop) +
      ")" : "soft emergency stop failed: " + r.message;
    RCLCPP_WARN(get_logger(), "emergency_stop: %s", res->message.c_str());
  }

  void on_control_right(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    const uint64_t estop_epoch = estop_epoch_.load();  // an emergency_stop during it still counts
    if (!require_hands_on(*res)) {
      return;
    }
    const ReportFence fence(*this);
    if (!require_link(*res)) {
      return;
    }
    if (step(*res, "usage mode navigation", dp::set_usage_mode(dp::usage_mode::kNavigation))) {
      control_given(estop_epoch);
      res->success = true;
      res->message = "no arbitration (the protocol has no control right); usage mode set to "
        "navigation";
    }
  }

  // The vendor's auto-charge: Charge 1 only while the robot reports no task (its precondition:
  // Charge 1 was refused, "Not allowed operation", while a task ran or was in error, and
  // accepted in the regular and in the Navigation usage mode alike), in a basic status sent
  // after the call came: after a reconnect the state keeps the earlier connection's Charge until
  // the first one, and on a live link it can be a status period old. Before Charge 1 one zero
  // stops Dharma's motion; from then on the driver keeps its hands off (ChargeGuard): it sends no
  // usage mode, gait, posture or velocity until the task is over. With dock_auto_clear, a task in
  // error (Charge 4) is cleared once with Charge 2 (the forced reset; never while the task runs
  // or idle, nor after an emergency_stop since the last stand_up or control_right: people
  // first), and Charge 1 goes once more when the robot reports idle: hands off through all of
  // it.
  void on_dock(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    // An emergency_stop or undock during the call stops it before its next request.
    const uint64_t estop_epoch = estop_epoch_.load();
    const uint64_t undock_epoch = undock_epoch_.load();
    const bool may_clear = dock_auto_clear_ && !estopped();
    // No stand, sit, gait call or take of control in between (they hold the same lock).
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res->success = false;
      res->message = busy_text("busy: a stand, sit or gait call or a take of control runs");
      return;
    }
    const DockRunning running(*this);  // ends before the sequence lock is released
    const ReportFence fence(*this);  // ends before the sequence lock is released
    if (!require_link(*res)) {
      return;
    }
    // A basic status from after the call came (the ChargeGuard has it when its stamp shows), as
    // soon as the robot's answer to a request.
    const auto now_seen = wait_charge(
      steady_now(), request_timeout_, [](int) {return true;}, estop_epoch, undock_epoch);
    if (!now_seen.stopped.empty() || !now_seen.fresh) {
      res->success = false;
      res->message = "not sent: " + (!now_seen.stopped.empty() ? now_seen.stopped :
        "no basic status from the robot in " + seconds_text(request_timeout_));
      RCLCPP_WARN(get_logger(), "dock %s", res->message.c_str());
      return;
    }
    std::string why;
    bool in_error = false;  // a task in error refuses Charge 1: with dock_auto_clear, cleared first
    {
      std::lock_guard<std::mutex> lock(charge_mutex_);
      why = hands_off_locked(steady_now());
      in_error = charge_.charge() == dp::kChargeError;
    }
    if (!(in_error && may_clear) && (!why.empty() || in_error)) {
      const auto faults = dp::faults_text(dp::charge_faults(client_->state().faults));
      res->success = false;
      res->message = "not sent: " + why + (faults.empty() ? "" : " (" + faults + ")") +
        (in_error && dock_auto_clear_ ?
        "; not cleared: emergency_stop was called since the last stand_up or control_right" : "");
      RCLCPP_WARN(get_logger(), "dock %s", res->message.c_str());
      return;
    }
    hold_for_dock();  // hands off before anything leaves, until the call ends
    if (in_error) {
      RCLCPP_WARN(
        get_logger(), "dock: the vendor's charge task is in error (%s): clearing it (Charge 2)",
        charge_status(dp::kChargeError).c_str());
      clear_and_start(*res, "", "the vendor's charge error", estop_epoch, undock_epoch);
      return;
    }
    send_velocity(dp::Velocity{});  // Dharma's motion stops before the vendor's task starts
    const auto r = client_->call(dp::autonomous_charge(dp::charge::kStart), request_timeout_);
    if (r.ok || !may_clear || !dp::charge_start_not_allowed(r.error_code, r.message)) {
      answer_dock(*res, r, "", false);
      return;
    }
    // Refused as not allowed: cleared when the robot's next basic status reports its task in
    // error (the state from before the answer may be older). Not while it reports idle: a task
    // the robot has started and not reported yet refuses too, and Charge 2 would end it.
    const auto seen = wait_charge(
      steady_now(), dock_clear_timeout_, [](int) {return true;}, estop_epoch, undock_epoch);
    if (!seen.stopped.empty() || !seen.fresh || !dp::charge_clear_allowed(seen.charge)) {
      end_dock_call(true);
      res->success = false;
      res->message = "start autonomous charging failed: " + r.message + " (" +
        charge_status(seen.charge) + "), not cleared: " + (
        !seen.stopped.empty() ? seen.stopped :
        !seen.fresh ? "no basic status from the robot after the answer" :
        seen.charge > 0 ? "Charge 2 is never sent while the vendor's task runs" :
        "dock clears only a task in error; the vendor remote or app may be needed");
      RCLCPP_WARN(get_logger(), "dock: %s", res->message.c_str());
      return;
    }
    const auto refused = "Charge 1 was refused (" + r.message + ", " +
      charge_status(seen.charge) + "): ";
    RCLCPP_WARN(
      get_logger(), "dock: %sclearing the vendor's charge task (Charge 2)", refused.c_str());
    clear_and_start(*res, refused, "the vendor's charge task", estop_epoch, undock_epoch);
  }

  // Hands off before a Charge request leaves (ChargeGuard::dock_sent), under the gate lock: a
  // velocity command leaves before this or not at all, until the guard lets go.
  void hold_for_dock()
  {
    std::lock_guard<std::mutex> lock(gate_mutex_);
    {
      std::lock_guard<std::mutex> charge_lock(charge_mutex_);
      charge_.dock_sent(steady_now());
    }
    gate_.reset();
    pacer_.reset();
  }

  // The end of a dock call: `refused` when no task was started (ChargeGuard::dock_answered).
  void end_dock_call(bool refused)
  {
    std::lock_guard<std::mutex> lock(charge_mutex_);
    charge_.dock_answered(refused, steady_now());
  }

  // "charge_state error, 0x940A charge_departure_timeout (ERROR)": the robot's Charge and its
  // active charge faults, for dock's answers.
  std::string charge_status(int charge) const
  {
    const auto faults = dp::faults_text(dp::charge_faults(client_->state().faults));
    return "charge_state " + dp::charge_task_text(charge) + (faults.empty() ? "" : ", " + faults);
  }

  // Why a dock call stops before its next request; "" when it goes on.
  std::string dock_stopped(uint64_t estop_epoch, uint64_t undock_epoch) const
  {
    if (shut_down_) {
      return "the driver stops";
    }
    if (estop_epoch_.load() != estop_epoch) {
      return "emergency_stop was called";
    }
    if (undock_epoch_.load() != undock_epoch) {
      return "undock was called";
    }
    if (!client_->linked()) {
      return "no link to the robot";
    }
    return "";
  }

  struct ChargeSeen
  {
    bool fresh{false};    // a basic status came after `since`
    int charge{-1};       // the robot's Charge (the state's, fresh or not)
    std::string stopped;  // why the dock call stops; "" when it goes on
  };

  // Waits for a basic status the robot sends after `since` (steady s) whose Charge `done`
  // accepts, for `timeout` s at most; a stop of the dock call ends the wait.
  ChargeSeen wait_charge(
    double since, double timeout, const std::function<bool(int)> & done, uint64_t estop_epoch,
    uint64_t undock_epoch)
  {
    const double deadline = since + timeout;
    ChargeSeen seen;
    while (true) {
      seen.stopped = dock_stopped(estop_epoch, undock_epoch);
      if (!seen.stopped.empty()) {
        return seen;
      }
      double stamp = 0.0;
      {
        std::lock_guard<std::mutex> lock(motion_mutex_);
        stamp = basic_stamp_;
      }
      seen.charge = client_->state().charge;  // read after the stamp: as new as that report
      if (stamp > since) {
        seen.fresh = true;
        if (done(seen.charge)) {
          return seen;
        }
      }
      if (steady_now() > deadline) {
        return seen;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

  // The clear of a dock call: Charge 2 while the robot reports its task in error, the robot's
  // report of idle within dock_clear_timeout, then Charge 1 once more. `before`: what came before
  // it, `what`: what is cleared, for the answer. Hands off all along (hold_for_dock).
  void clear_and_start(
    Trigger::Response & res, const std::string & before, const std::string & what,
    uint64_t estop_epoch, uint64_t undock_epoch)
  {
    const auto fail = [&](const std::string & message) {
        end_dock_call(true);  // no Charge 1 after the clear: no task started
        res.success = false;
        res.message = before + message;
        RCLCPP_WARN(get_logger(), "dock: %s", res.message.c_str());
      };
    // The latest Charge, from a basic status of this connection (a reconnect since the call's
    // status keeps the earlier connection's Charge until the first).
    const auto state = client_->state();
    auto stopped = dock_stopped(estop_epoch, undock_epoch);
    if (stopped.empty() && !state.have_basic) {
      stopped = "no basic status from the robot since it connected again";
    } else if (stopped.empty() && !dp::charge_clear_allowed(state.charge)) {
      stopped = "the robot reports " + dp::charge_task_text(state.charge) + (
        state.charge > 0 ? " (Charge 2 is never sent while the vendor's task runs)" : "");
    }
    if (!stopped.empty()) {
      fail(what + " not cleared: " + stopped);
      return;
    }
    const auto clear = client_->call(dp::autonomous_charge(dp::charge::kClear), request_timeout_);
    if (!clear.ok) {
      fail(
        "clearing " + what + " (Charge 2) failed: " + clear.message +
        "; the vendor remote or app may be needed");
      return;
    }
    const std::string cleared = "cleared " + what + " (Charge 2)";
    RCLCPP_INFO(get_logger(), "dock: %s, waiting for idle", cleared.c_str());
    const auto seen = wait_charge(  // the error gone: idle, or a task
      steady_now(), dock_clear_timeout_, [](int c) {return c != dp::kChargeError;}, estop_epoch,
      undock_epoch);
    if (!seen.stopped.empty()) {
      fail(cleared + ", then stopped: " + seen.stopped + "; Charge 1 not sent");
      return;
    }
    if (!seen.fresh) {
      fail(
        cleared + ", but no basic status from the robot in " +
        seconds_text(dock_clear_timeout_) + ": Charge 1 not sent");
      return;
    }
    if (seen.charge != dp::kChargeIdle) {
      fail(
        cleared + ", but the robot " + (seen.charge == dp::kChargeError ?
        "still reports " + charge_status(seen.charge) + " " + seconds_text(dock_clear_timeout_) +
        " after: Charge 1 not sent; the vendor remote or app may be needed" :
        "reports " + dp::charge_task_text(seen.charge) + ": Charge 1 not sent"));
      return;
    }
    stopped = dock_stopped(estop_epoch, undock_epoch);
    if (!stopped.empty()) {
      fail(cleared + ", then stopped: " + stopped + "; Charge 1 not sent");
      return;
    }
    RCLCPP_INFO(get_logger(), "dock: the robot reports idle: Charge 1 once more");
    hold_for_dock();  // held again for Charge 1: until the robot reports its task
    const auto r = client_->call(dp::autonomous_charge(dp::charge::kStart), request_timeout_);
    answer_dock(res, r, before + cleared + ", then ", true);
  }

  // Ends a dock call with the robot's answer to Charge 1; `prefix` says what came before it. A
  // refusal after a clear says what may help (the driver does not change the gait).
  void answer_dock(
    Trigger::Response & res, const dp::CallResult & r, const std::string & prefix,
    bool after_clear)
  {
    end_dock_call(!r.ok && r.error_code >= 0);
    if (r.ok) {
      res.success = true;
      res.message = prefix + "autonomous charging started: hands off until the robot has left "
        "the dock again (charge_state idle) and " + seconds_text(charge_settle_) + " after";
      RCLCPP_INFO(get_logger(), "dock: %s", res.message.c_str());
      return;
    }
    res.success = false;
    res.message = prefix + "start autonomous charging failed: " + r.message;
    const int charge = client_->state().charge;
    if (r.error_code < 0) {
      res.message += " (the robot may have started: hands off until it reports its task, or "
        "until undock)";
    } else if (!after_clear) {
      res.message += " (charge_state " + dp::charge_task_text(charge) + ")";
    } else {
      res.message += " (" + charge_status(charge) + "): the vendor remote or app may be needed";
      if (charge == dp::kChargeIdle) {
        res.message += "; the robot stays idle: the vendor's auto-charge may want the " +
          dp::gait_text(dp::gait::kBasic) + " gait, which the driver does not set";
      }
    }
    RCLCPP_WARN(get_logger(), "dock: %s", res.message.c_str());
  }

  // Always accepted, like emergency_stop: Charge 0 ends the vendor's task (a cancel on the way
  // to the dock, leaving the dock when on it). Hands off until the robot reports idle, and
  // settle_sec after.
  void on_undock(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    ++undock_epoch_;  // a dock call that clears stops before its next request
    const ReportFence fence(*this);
    if (!require_link(*res)) {
      return;
    }
    if (step(*res, "stop autonomous charging", dp::autonomous_charge(dp::charge::kStop))) {
      {
        std::lock_guard<std::mutex> lock(charge_mutex_);
        charge_.undock_accepted(steady_now());
      }
      res->success = true;
      res->message = "autonomous charging stopped: the robot ends its task by itself; hands "
        "off until charge_state is idle and " + seconds_text(charge_settle_) + " after";
      RCLCPP_INFO(get_logger(), "undock: %s", res->message.c_str());
    }
  }

  void switch_gait(Trigger::Response & res, int gait_code)
  {
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    if (!busy.owns_lock()) {
      res.success = false;
      res.message = busy_text("busy: another stand, sit or gait call runs");
      return;
    }
    if (!require_hands_on(res) || !require_link(res)) {
      return;
    }
    const auto state = client_->state();
    if (!control_held(state)) {
      res.success = false;
      res.message = "control not held: not in navigation mode (stand_up or control_right)";
      return;
    }
    bool moving = false;
    {
      std::lock_guard<std::mutex> lock(gate_mutex_);
      moving = gate_.moving(steady_now());
    }
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      moving = moving || std::abs(motion_.vx) > dp::kStoppedSpeed ||
        std::abs(motion_.vy) > dp::kStoppedSpeed || std::abs(motion_.wz) > dp::kStoppedSpeed;
    }
    if (moving) {
      res.success = false;
      res.message = "the robot moves: gaits switch only when it has stopped";
      return;
    }
    if (step(res, dp::gait_text(gait_code) + " gait", dp::set_gait(gait_code))) {
      res.success = true;
      res.message = dp::gait_text(gait_code) + " gait";
    }
  }

  void on_flat_gait(const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    switch_gait(*res, dp::gait::kFlatNavigation);
  }

  void on_stairs_gait(
    const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res)
  {
    switch_gait(*res, dp::gait::kStairNavigation);
  }

  // ---- taking control on a drive command (take thread) ----

  struct TakeRequest
  {
    dp::Velocity command;
    uint64_t estop_epoch{0};  // estop_epoch_ when the command came
  };

  // An emergency_stop since the last stand_up or control_right: no take.
  bool estopped() const
  {
    return estop_epoch_.load() != estop_cleared_.load();
  }

  // stand_up or control_right succeeded: the emergency stops before it was called
  // (`estop_epoch`) no longer forbid a take, and an unfinished take no longer drops cmd_vel.
  void control_given(uint64_t estop_epoch)
  {
    estop_cleared_ = estop_epoch;
    take_unfinished_ = false;
  }

  // A stand_up, sit_down, emergency_stop, control_right, dock or undock call, answered or not:
  // no take while it runs, nor until the robot's next basic status and motion report after it
  // (the state from before may not show the call yet). Some take no sequence lock.
  class ReportFence
  {
public:
    explicit ReportFence(DeepDriverNode & node)
    : node_(node)
    {
      ++node_.fenced_calls_;
    }

    ~ReportFence()
    {
      node_.report_fence_ = steady_now();  // before the count: a take that sees 0 sees this
      --node_.fenced_calls_;
    }

    ReportFence(const ReportFence &) = delete;
    ReportFence & operator=(const ReportFence &) = delete;

private:
    DeepDriverNode & node_;
  };

  // A dock call, from the sequence lock to its answer (busy_text).
  class DockRunning
  {
public:
    explicit DockRunning(DeepDriverNode & node)
    : node_(node)
    {
      node_.dock_running_ = true;
    }

    ~DockRunning()
    {
      node_.dock_running_ = false;
    }

    DockRunning(const DockRunning &) = delete;
    DockRunning & operator=(const DockRunning &) = delete;

private:
    DeepDriverNode & node_;
  };

  // Read before the robot's state: the reports it counts are in a state read after it.
  dp::TakeControlContext take_context(bool busy)
  {
    dp::TakeControlContext context;
    context.enabled = take_on_cmd_vel_;
    context.linked = client_->linked();
    context.hands_off = hands_off();
    context.busy = busy;
    context.estopped = estopped();
    context.unfinished = take_unfinished_;
    const double now = steady_now();
    const bool fenced = fenced_calls_.load() > 0;  // before the fence (~ReportFence)
    {
      std::lock_guard<std::mutex> lock(motion_mutex_);
      const double fence = report_fence_.load();
      context.reports_pending = fenced || !(basic_stamp_ > fence && motion_stamp_ > fence);
      context.motion_age = now - motion_stamp_;
    }
    context.since_failure = now - take_failed_at_.load();
    context.retry_period = take_retry_;
    return context;
  }

  // cmd_vel without control (the command is dropped): one that may take control wakes the take
  // thread, which waits for the robot's answers off the cmd_vel callback. A running stand, sit
  // or gait call: the take thread finds it (try_lock), so busy is false here.
  void request_take(const dp::Velocity & command)
  {
    const uint64_t estop_epoch = estop_epoch_.load();
    const auto context = take_context(false);
    const auto plan = dp::plan_take_control(client_->state(), *model_, command, context);
    if (!plan.take) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "cmd_vel ignored: %s", plan.reason.c_str());
      return;
    }
    {
      std::lock_guard<std::mutex> lock(take_mutex_);
      take_request_ = TakeRequest{command, estop_epoch};
      taking_ = true;
    }
    take_cv_.notify_one();
  }

  void take_loop()
  {
    std::unique_lock<std::mutex> lock(take_mutex_);
    while (true) {
      take_cv_.wait(lock, [this] {return shut_down_ || take_request_.has_value();});
      if (shut_down_) {
        return;
      }
      const TakeRequest request = *take_request_;
      take_request_.reset();
      lock.unlock();
      take_control(request);
      lock.lock();
      taking_ = false;
    }
  }

  // Shutdown, an emergency_stop since the command, or the vendor's charge task: the take sends
  // nothing more.
  bool take_stopped(const TakeRequest & request, const std::string & done)
  {
    if (shut_down_) {
      return true;
    }
    if (estop_epoch_.load() != request.estop_epoch) {
      RCLCPP_WARN(
        get_logger(), "taking control stopped by emergency_stop (%s): cmd_vel dropped until "
        "stand_up or control_right", done.c_str());
      return true;
    }
    const auto why = hands_off();
    if (!why.empty()) {
      RCLCPP_WARN(get_logger(), "taking control stopped (%s): %s", done.c_str(), why.c_str());
      return true;
    }
    return false;
  }

  void take_failed(const std::string & why)
  {
    take_failed_at_ = steady_now();
    if (!shut_down_) {
      RCLCPP_WARN(
        get_logger(), "taking control failed: %s; cmd_vel dropped, a drive command tries again "
        "in %.1f s (or stand_up / control_right)", why.c_str(), take_retry_);
    }
  }

  // Usage mode navigation, the robot's state again, a navigation gait when the robot has none,
  // then the robot's report of the Navigation usage mode. Holds the sequence lock: stand, sit
  // and gait calls are busy. From the usage mode request on, cmd_vel stays dropped until the
  // take finishes (take_unfinished_): after a failure or a stop too, where only a later take,
  // stand_up or control_right gives control.
  void take_control(const TakeRequest & request)
  {
    std::unique_lock<std::mutex> busy(sequence_mutex_, std::try_to_lock);
    const auto context = take_context(!busy.owns_lock());
    const auto before = client_->state();
    if (control_held(before) && !context.unfinished) {
      return;  // held meanwhile: stand_up, control_right
    }
    // Decided again: the state may have changed since the command.
    const auto plan = dp::plan_take_control(before, *model_, request.command, context);
    if (!plan.take) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "cmd_vel ignored: %s", plan.reason.c_str());
      return;
    }
    if (take_stopped(request, "nothing sent")) {
      return;
    }
    take_unfinished_ = true;
    auto r = client_->call(dp::set_usage_mode(dp::usage_mode::kNavigation), request_timeout_);
    if (!r.ok) {
      take_failed(
        "usage mode navigation: " + r.message +
        (r.error_code < 0 ? " (the robot may still switch)" : ""));
      return;
    }
    if (take_stopped(request, "usage mode navigation set")) {
      return;
    }
    // The robot's state again, after the answer (a sit, a stop or another controller since the
    // plan); gaits switch only when the robot stands still.
    const auto current = client_->state();
    const auto blocker = client_->linked() ?
      dp::take_control_blocker(current, *model_) : std::string("no link to the robot");
    if (!blocker.empty()) {
      take_failed(blocker + " (usage mode navigation set)");
      return;
    }
    std::string gait = dp::gait_text(current.gait) + " gait kept";
    if (const auto target = dp::navigation_gait_for(current.gait)) {
      r = client_->call(dp::set_gait(*target), request_timeout_);
      if (!r.ok) {
        take_failed(
          dp::gait_text(*target) + " gait: " + r.message + " (usage mode navigation set)");
        return;
      }
      gait = "gait " + dp::gait_text(current.gait) + " -> " + dp::gait_text(*target);
    }
    // Taken once the robot reports the Navigation usage mode: cmd_vel stays dropped till then.
    const std::string done = "usage mode navigation set, " + gait;
    const double deadline = steady_now() + request_timeout_;
    while (!control_held(client_->state())) {
      if (take_stopped(request, done)) {
        return;
      }
      if (!client_->linked() || steady_now() > deadline) {
        take_failed(
          client_->linked() ? "the robot still reports usage mode " +
          dp::usage_mode_text(client_->state().usage_mode) : "no link to the robot");
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (take_stopped(request, done)) {
      return;
    }
    take_unfinished_ = false;
    RCLCPP_INFO(
      get_logger(), "control taken on a drive command, the robot standing (%s) in the %s usage "
      "mode%s: usage mode navigation, %s", dp::motion_state_text(before.motion_state).c_str(),
      dp::usage_mode_text(before.usage_mode).c_str(),
      context.unfinished ? " (a take had not finished)" : "", gait.c_str());
  }

  // Parameters.
  const dp::ModelInfo * model_{nullptr};
  dp::ClientConfig client_config_;
  dp::VelocityLimits limits_;
  double request_timeout_{3.0};
  double stand_timeout_{15.0};
  bool take_on_cmd_vel_{true};
  double take_retry_{2.0};
  double charge_settle_{dp::kChargeSettle};
  bool dock_auto_clear_{true};
  double dock_clear_timeout_{5.0};
  double control_frequency_{20.0};
  bool send_on_command_{false};
  double min_send_gap_{0.02};
  double control_rate_{20.0};  // Hz, the control timer
  double odom_rate_{50.0};
  bool via_topic_{false};
  bool publish_tf_{false};
  std::string nav_cmd_topic_;
  std::string odom_frame_, base_frame_, odom_yaw_source_;
  std::string imu_source_, imu_input_topic_, imu_frame_;
  std::vector<std::string> joint_names_;

  // State.
  std::unique_ptr<dp::Client> client_;
  std::mutex gate_mutex_;  // guards gate_ and pacer_; a velocity command is sent under it
  dp::VelocityGate gate_;
  dp::SendPacer pacer_;
  std::mutex sequence_mutex_;  // one stand / sit / gait sequence at a time
  std::mutex motion_mutex_;
  dp::Velocity motion_;
  double motion_yaw_{0.0};
  double motion_stamp_{0.0};
  double basic_stamp_{0.0};  // the last basic status (steady s)
  std::optional<double> imu_yaw_;
  double imu_stamp_{0.0};
  dp::OdomIntegrator odom_;
  double last_odom_{0.0};
  std::string last_charge_state_;
  int last_charge_{-1};  // the last Charge logged (I/O thread)
  // The vendor's charge task: hands off while it runs (charge_mutex_ guards charge_; taken after
  // gate_mutex_ where both are held).
  std::mutex charge_mutex_;
  dp::ChargeGuard charge_;
  dp::ChargeTask logged_task_{dp::ChargeTask::kNone};  // control tick only
  std::atomic<bool> model_checked_{false};
  std::atomic<bool> ever_linked_{false};
  std::atomic<bool> shut_down_{false};
  mutable std::mutex reason_mutex_;
  std::string link_reason_;

  // Taking control on a drive command: one take at a time, on take_thread_.
  std::mutex take_mutex_;  // guards take_request_
  std::condition_variable take_cv_;
  std::optional<TakeRequest> take_request_;
  std::atomic<bool> taking_{false};       // from the command to the end of its take
  // From a take's usage mode request until it finishes; also after it failed or stopped: cmd_vel
  // stays dropped till a take finishes or stand_up / control_right succeeds.
  std::atomic<bool> take_unfinished_{false};
  std::atomic<uint64_t> estop_epoch_{0};    // emergency_stop calls: a take stops at a change
  std::atomic<uint64_t> estop_cleared_{0};  // estop_epoch_ cleared by stand_up, control_right
  std::atomic<uint64_t> undock_epoch_{0};   // undock calls: a dock call's clear stops at one
  std::atomic<bool> dock_running_{false};   // a dock call holds the sequence lock (DockRunning)
  // Service calls that change the robot's state, running, and when the last one ended (steady
  // s): a take needs reports after it (ReportFence).
  std::atomic<int> fenced_calls_{0};
  std::atomic<double> report_fence_{-std::numeric_limits<double>::infinity()};
  // The last failed take (steady s): none for take_control_retry_sec after.
  std::atomic<double> take_failed_at_{-std::numeric_limits<double>::infinity()};
  std::thread take_thread_;

  // ROS.
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr charge_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr height_pub_;
#ifdef DEEP_WITH_DRDDS
  rclcpp::Publisher<drdds::msg::NavCmd>::SharedPtr nav_cmd_pub_;
#endif
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::CallbackGroup::SharedPtr control_group_;  // cmd_vel and the control timer
  rclcpp::CallbackGroup::SharedPtr services_group_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::TimerBase::SharedPtr control_timer_, odom_timer_, slow_timer_;
};

namespace
{

// The node; when its context shuts down (SIGINT, SIGTERM) it sends zero and closes first, while
// the executor still spins (the NavCmd publisher needs the context).
std::shared_ptr<DeepDriverNode> make_node(const rclcpp::NodeOptions & options)
{
  auto node = std::make_shared<DeepDriverNode>(options);
  std::weak_ptr<DeepDriverNode> weak = node;
  node->get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [weak]() {
      if (auto n = weak.lock()) {
        n->shutdown_robot();
      }
    });
  return node;
}

}  // namespace

// The node for test/test_driver_node.cpp, which builds this file without main().
std::shared_ptr<rclcpp::Node> make_deep_driver_node(const rclcpp::NodeOptions & options)
{
  return make_node(options);
}

#ifndef DEEP_DRIVER_NODE_NO_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<DeepDriverNode> node;
  try {
    node = make_node(rclcpp::NodeOptions());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger(DEEP_DEFAULT_MODEL "_driver"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  node->shutdown_robot();
  rclcpp::shutdown();
  return 0;
}
#endif  // DEEP_DRIVER_NODE_NO_MAIN
