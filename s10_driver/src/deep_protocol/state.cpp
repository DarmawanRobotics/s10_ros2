// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#include "deep_protocol/state.hpp"

#include <algorithm>
#include <cstdio>

namespace deep_protocol
{

namespace
{

using nlohmann::json;

// Reads a number (or a bool as 0/1); `fallback` when missing or of another type.
double number(const json & object, const char * key, double fallback)
{
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const auto & value = object[key];
  if (value.is_number()) {
    return value.get<double>();
  }
  if (value.is_boolean()) {
    return value.get<bool>() ? 1.0 : 0.0;
  }
  return fallback;
}

int integer(const json & object, const char * key, int fallback)
{
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const auto & value = object[key];
  if (value.is_number_integer() || value.is_number_unsigned()) {
    return static_cast<int>(value.get<int64_t>());
  }
  if (value.is_number_float()) {
    return static_cast<int>(value.get<double>());
  }
  if (value.is_boolean()) {
    return value.get<bool>() ? 1 : 0;
  }
  return fallback;
}

std::string text(const json & object, const char * key)
{
  if (object.is_object() && object.contains(key) && object[key].is_string()) {
    return object[key].get<std::string>();
  }
  return "";
}

std::vector<double> numbers(const json & array)
{
  std::vector<double> out;
  if (!array.is_array()) {
    return out;
  }
  for (const auto & value : array) {
    out.push_back(value.is_number() ? value.get<double>() : kUnknown);
  }
  return out;
}

void apply_basic(const json & items, RobotState & s)
{
  const auto & basic = items.contains("BasicStatus") ? items["BasicStatus"] : items;
  s.motion_state = integer(basic, "MotionState", s.motion_state);
  s.gait = integer(basic, "Gait", s.gait);
  s.hard_estop = integer(basic, "HES", s.hard_estop);
  s.usage_mode = integer(basic, "ControlUsageMode", s.usage_mode);
  s.sleep = integer(basic, "Sleep", s.sleep);
  s.charge = integer(basic, "Charge", s.charge);
  const auto model = text(basic, "Model");
  if (!model.empty()) {
    s.model = model;
  }
  const auto version = text(basic, "Version");
  if (!version.empty()) {
    s.version = version;
  }
  s.have_basic = true;
}

void apply_motion(const json & items, RobotState & s)
{
  if (items.contains("MotionStatus")) {
    const auto & m = items["MotionStatus"];
    s.linear_x = number(m, "LinearX", 0.0);
    s.linear_y = number(m, "LinearY", 0.0);
    s.angular_z = number(m, "AngularZ", 0.0);
    s.roll = number(m, "Roll", 0.0);
    s.pitch = number(m, "Pitch", 0.0);
    s.yaw = number(m, "Yaw", 0.0);
    s.acceleration = {number(m, "AccX", 0.0), number(m, "AccY", 0.0), number(m, "AccZ", 0.0)};
    s.omega = {number(m, "OmegaX", 0.0), number(m, "OmegaY", 0.0), number(m, "OmegaZ", 0.0)};
    s.height = number(m, "Height", 0.0);
    s.motion_state = integer(m, "MotionState", s.motion_state);
    s.gait = integer(m, "Gait", s.gait);
  }
  if (items.contains("MotorStatus") && items["MotorStatus"].is_object()) {
    const auto & motor = items["MotorStatus"];
    if (motor.contains("Joint")) {
      s.joints = numbers(motor["Joint"]);
    }
  }
  s.have_motion = true;
}

void apply_device(const json & items, RobotState & s)
{
  if (items.contains("BatteryList") && items["BatteryList"].is_array()) {
    s.batteries.clear();
    for (const auto & entry : items["BatteryList"]) {
      Battery b;
      b.voltage = number(entry, "Voltage", kUnknown);
      b.level = number(entry, "BatteryLevel", kUnknown);
      b.temperature = number(entry, "battery_temperature", kUnknown);
      b.charging = number(entry, "charge", 0.0) != 0.0;
      b.serial = text(entry, "serial");
      s.batteries.push_back(b);
    }
  }
  if (items.contains("DeviceTemperature") && items["DeviceTemperature"].is_object()) {
    const auto & t = items["DeviceTemperature"];
    if (t.contains("Motor")) {
      s.motor_temperatures = numbers(t["Motor"]);
    }
  }
  s.have_device = true;
}

void apply_abnormal(const json & items, RobotState & s)
{
  s.faults.clear();
  if (items.contains("ErrorList") && items["ErrorList"].is_array()) {
    for (const auto & entry : items["ErrorList"]) {
      if (integer(entry, "Type", 1) == 2) {
        continue;  // TYPE_STOP: the fault cleared
      }
      Fault f;
      f.code = integer(entry, "Code", 0);
      f.name = text(entry, "Name");
      if (entry.contains("Severities") && entry["Severities"].is_array()) {
        for (const auto & value : entry["Severities"]) {
          if (value.is_number()) {
            f.severity = std::max(f.severity, value.get<int>());
          }
        }
      }
      s.faults.push_back(f);
    }
  }
  s.have_faults = true;
}

}  // namespace

Report apply_report(const Message & message, RobotState & state)
{
  if (message.command != command::kStatusReport) {
    return Report::kNone;
  }
  switch (message.type) {
    case type::kHeartbeat:
      apply_basic(message.items, state);
      return Report::kBasic;
    case type::kMotion:
      apply_motion(message.items, state);
      return Report::kMotion;
    case type::kDevice:
      apply_device(message.items, state);
      return Report::kDevice;
    case type::kAbnormal:
      apply_abnormal(message.items, state);
      return Report::kAbnormal;
    case type::kNavigation:
      return Report::kNavigation;
    default:
      return Report::kNone;
  }
}

std::string charge_state_text(int charge)
{
  switch (charge) {
    case 0: return "idle";
    case 1: return "docking";       // goToPile
    case 2: return "charging";
    case 3: return "undocking";     // exitPile
    case 4: return "error";
    case 5: return "error";         // onPiling: on the dock but no current (0x1007)
    case 6: return "line_charging"; // charging by cable: never the dock
    default: return "";
  }
}

bool charge_powered(int charge)
{
  return charge == 2 || charge == 6;
}

std::string faults_text(const std::vector<Fault> & faults)
{
  std::string out;
  for (const auto & f : faults) {
    char code_text[16];
    std::snprintf(code_text, sizeof(code_text), "0x%04X", static_cast<unsigned>(f.code));
    const char * level = f.severity >= 5 ? "FATAL" : f.severity >= 4 ? "ERROR" : "WARN";
    if (!out.empty()) {
      out += ", ";
    }
    out += std::string(code_text) + (f.name.empty() ? "" : " " + f.name) + " (" + level + ")";
  }
  return out;
}

}  // namespace deep_protocol
