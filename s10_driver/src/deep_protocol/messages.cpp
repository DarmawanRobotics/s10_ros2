// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#include "deep_protocol/messages.hpp"

#include <cctype>
#include <cstdio>
#include <ctime>
#include <stdexcept>

namespace deep_protocol
{

namespace
{

Request make(uint32_t t, uint32_t c, nlohmann::json items, bool response = true)
{
  Request r;
  r.type = t;
  r.command = c;
  r.items = std::move(items);
  r.expects_response = response;
  return r;
}

// Type and Command are integers; the documents also write them as "0x0010 0064".
std::optional<uint32_t> code(const nlohmann::json & value)
{
  if (value.is_number_unsigned() || value.is_number_integer()) {
    return static_cast<uint32_t>(value.get<int64_t>());
  }
  if (value.is_string()) {
    std::string text;
    for (char ch : value.get<std::string>()) {
      if (!std::isspace(static_cast<unsigned char>(ch))) {
        text += ch;
      }
    }
    try {
      std::size_t used = 0;
      const auto parsed = std::stoul(text, &used, 0);
      if (used == text.size()) {
        return static_cast<uint32_t>(parsed);
      }
    } catch (const std::exception &) {
    }
  }
  return std::nullopt;
}

}  // namespace

Request heartbeat()
{
  return make(type::kHeartbeat, command::kHeartbeat, nlohmann::json::object());
}

Request set_usage_mode(int mode)
{
  return make(type::kDevice, command::kUsageMode, {{"Mode", mode}});
}

Request set_motion_state(int state)
{
  return make(type::kMotion, command::kMotionState, {{"MotionParam", state}});
}

Request set_gait(int gait_code)
{
  return make(type::kMotion, command::kGait, {{"GaitParam", gait_code}});
}

Request velocity(double vx, double vy, double wz)
{
  return make(
    type::kMotion, command::kVelocity,
    {{"X", vx}, {"Y", vy}, {"Z", 0.0}, {"Roll", 0.0}, {"Pitch", 0.0}, {"Yaw", wz}}, false);
}

Request autonomous_charge(int value)
{
  return make(type::kCharge, command::kCharge, {{"Charge", value}});
}

std::string format_time(std::chrono::system_clock::time_point time)
{
  const auto seconds = std::chrono::system_clock::to_time_t(time);
  const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
    time.time_since_epoch()).count() % 1000;
  std::tm local{};
  localtime_r(&seconds, &local);
  char text[64];
  std::snprintf(
    text, sizeof(text), "%04d-%02d-%02d %02d:%02d:%02d.%03d", local.tm_year + 1900,
    local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec,
    static_cast<int>(millis < 0 ? 0 : millis));
  return text;
}

std::string serialize(const Request & request, std::chrono::system_clock::time_point time)
{
  nlohmann::json body;
  body["PatrolDevice"] = {
    {"Type", request.type},
    {"Command", request.command},
    {"Time", format_time(time)},
    {"Items", request.items.is_null() ? nlohmann::json::object() : request.items},
  };
  return body.dump();
}

std::optional<Message> parse_message(const std::string & body, std::string * error)
{
  const auto fail = [error](const std::string & why) -> std::optional<Message> {
      if (error) {
        *error = why;
      }
      return std::nullopt;
    };
  const auto json = nlohmann::json::parse(body, nullptr, false);
  if (json.is_discarded()) {
    return fail("not JSON");
  }
  if (!json.is_object() || !json.contains("PatrolDevice") || !json["PatrolDevice"].is_object()) {
    return fail("no PatrolDevice object");
  }
  const auto & device = json["PatrolDevice"];
  const auto t = device.contains("Type") ? code(device["Type"]) : std::nullopt;
  const auto c = device.contains("Command") ? code(device["Command"]) : std::nullopt;
  if (!t || !c) {
    return fail("no Type or Command");
  }
  Message message;
  message.type = *t;
  message.command = *c;
  if (device.contains("Time") && device["Time"].is_string()) {
    message.time = device["Time"].get<std::string>();
  }
  if (device.contains("Items") && device["Items"].is_object()) {
    message.items = device["Items"];
  }
  return message;
}

std::optional<Response> as_response(const Message & message)
{
  if (message.command == command::kStatusReport || !message.items.contains("ErrorCode")) {
    return std::nullopt;
  }
  const auto ec = code(message.items["ErrorCode"]);
  if (!ec) {
    return std::nullopt;
  }
  Response response;
  response.type = message.type;
  response.command = message.command;
  response.error_code = static_cast<int>(*ec);
  if (message.items.contains("ErrorMessage") && message.items["ErrorMessage"].is_string()) {
    response.error_message = message.items["ErrorMessage"].get<std::string>();
  }
  return response;
}

std::string error_code_text(int code_value)
{
  switch (code_value) {
    case 0x0000: return "success";
    case 0xE001: return "unsupported data format";
    case 0xE002: return "data parsing failed";
    case 0xE003: return "unsupported protocol type";
    case 0xE004: return "missing necessary fields";
    case 0xE005: return "mismatched data type";
    case 0xE006: return "mismatched request client";
    case 0xE007: return "no operation permission";
    case 0xE008: return "operation not allowed";
    case 0xE009: return "operation failure";
    case 0xE00A: return "unsupported function";
    case 0xE00B: return "internal error";
    default: {
        char text[16];
        std::snprintf(text, sizeof(text), "0x%04X", static_cast<unsigned>(code_value));
        return std::string("error ") + text;
      }
  }
}

}  // namespace deep_protocol
