// The robot state assembled from the status reports the robot pushes after each heartbeat.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// Reports (Command 0x00f00000):
//   Basic status   Type 0x00100064, 2 Hz: MotionState, Gait, HES, ControlUsageMode, Model,
//                  Version, Charge, ...
//   Motion status  Type 0x00100001, 10 Hz: LinearX/Y, AngularZ, Roll/Pitch/Yaw, Acc, Omega,
//                  Height, MotorStatus.Joint[16]
//   Device status  Type 0x00100002, 2 Hz: BatteryList, DeviceTemperature, DevEnable, CPU
//   Abnormal       Type 0x0010007f, 2 Hz and on change: ErrorList
//   Navigation     Type 0x00100003, 1 Hz (vendor navigation, ignored)
#ifndef DEEP_PROTOCOL__STATE_HPP_
#define DEEP_PROTOCOL__STATE_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "deep_protocol/messages.hpp"

namespace deep_protocol
{

constexpr double kUnknown = std::numeric_limits<double>::quiet_NaN();

struct Battery
{
  double voltage{kUnknown};      // V
  double level{kUnknown};        // %, 0..100
  double temperature{kUnknown};  // deg C
  bool charging{false};
  std::string serial;
};

struct Fault
{
  int code{0};
  std::string name;
  int severity{0};  // 3 WARN, 4 ERROR, 5 FATAL (the highest of its resources)
};

struct RobotState
{
  // Basic status.
  bool have_basic{false};
  int motion_state{0};
  int gait{0};
  int hard_estop{0};    // HES: 1 triggered
  int usage_mode{-1};   // ControlUsageMode
  int sleep{0};
  int charge{-1};       // Charge 0..6
  std::string model;    // "CD1", "CA9C"
  std::string version;  // "STD", "PRO"

  // Motion status.
  bool have_motion{false};
  double linear_x{0.0};   // m/s, body frame
  double linear_y{0.0};   // m/s
  double angular_z{0.0};  // rad/s
  double roll{0.0};       // rad
  double pitch{0.0};
  double yaw{0.0};
  std::array<double, 3> acceleration{{0.0, 0.0, 0.0}};  // m/s^2
  std::array<double, 3> omega{{0.0, 0.0, 0.0}};         // rad/s
  double height{0.0};     // m
  std::vector<double> joints;  // rad, MotorStatus.Joint order

  // Device status.
  bool have_device{false};
  std::vector<Battery> batteries;
  std::vector<double> motor_temperatures;

  // Abnormal status: the faults active in the last report.
  bool have_faults{false};
  std::vector<Fault> faults;
};

enum class Report { kNone, kBasic, kMotion, kDevice, kAbnormal, kNavigation };

// Applies a status report to `state`; kNone when `message` is not a status report.
Report apply_report(const Message & message, RobotState & state);

// Charge (basic status) as the contract's charge_state: idle, docking, charging (on the dock),
// line_charging (by cable, off the dock), undocking, error; "" when unknown.
std::string charge_state_text(int charge);

// True while the robot reports a charging current: on the dock (Charge 2) or by cable (6).
bool charge_powered(int charge);

// Faults as one line: "0x8101 low_battery (WARN), ..."; "" when none.
std::string faults_text(const std::vector<Fault> & faults);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__STATE_HPP_
