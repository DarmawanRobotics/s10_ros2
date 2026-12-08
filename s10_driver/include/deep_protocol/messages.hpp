// JSON ASDU messages of the DEEP Robotics protocol: the requests the driver sends and the
// parsing of what the robot sends back.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// Body: {"PatrolDevice": {"Type": .., "Command": .., "Time": "YYYY-MM-DD HH:MM:SS.mmm",
//        "Items": {..}}}
#ifndef DEEP_PROTOCOL__MESSAGES_HPP_
#define DEEP_PROTOCOL__MESSAGES_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

namespace deep_protocol
{

// ASDU Type codes.
namespace type
{
constexpr uint32_t kHeartbeat = 0x00100064;   // heartbeat, basic status report
constexpr uint32_t kMotion = 0x00100001;      // motion state, gait, velocity; motion report
constexpr uint32_t kDevice = 0x00100002;      // usage mode, sleep; device report
constexpr uint32_t kNavigation = 0x00100003;  // vendor navigation (not used); its report
constexpr uint32_t kCharge = 0x00100004;      // autonomous charging
constexpr uint32_t kAbnormal = 0x0010007f;    // abnormal status report
}  // namespace type

// ASDU Command codes.
namespace command
{
constexpr uint32_t kHeartbeat = 0x00000005;
constexpr uint32_t kStatusReport = 0x00f00000;  // every periodic status report
constexpr uint32_t kUsageMode = 0x00500002;     // Type kDevice
constexpr uint32_t kMotionState = 0x00200002;   // Type kMotion
constexpr uint32_t kGait = 0x00300002;          // Type kMotion
constexpr uint32_t kVelocity = 0x00110002;      // Type kMotion, real units, Navigation Mode
constexpr uint32_t kCharge = 0x00100002;        // Type kCharge
}  // namespace command

namespace usage_mode
{
constexpr int kRegular = 0;
constexpr int kNavigation = 1;
constexpr int kAssist = 2;
}  // namespace usage_mode

namespace gait
{
constexpr int kBasic = 0x1001;          // regular motion mode
constexpr int kHighObstacle = 0x1002;   // regular motion mode (M20 S)
constexpr int kStairRegular = 0x1003;   // regular motion mode (S10)
constexpr int kFlatNavigation = 0x3002;
constexpr int kStairNavigation = 0x3003;
}  // namespace gait

namespace charge
{
constexpr int kStop = 0;
constexpr int kStart = 1;
// Forced reset: clears the charge task (its error) and cuts the charging current. The driver
// sends it only from dock, while the robot reports its task in error (charge_clear_allowed).
constexpr int kClear = 2;
}  // namespace charge

// General error codes of the call status response (ErrorCode).
namespace error_code
{
constexpr int kNotAllowed = 0xE008;  // "operation not allowed" (the S10: "Not allowed operation")
}  // namespace error_code

// A request to the robot.
struct Request
{
  uint32_t type{0};
  uint32_t command{0};
  nlohmann::json items = nlohmann::json::object();
  bool expects_response{true};  // the velocity command has no response frame
};

Request heartbeat();
Request set_usage_mode(int mode);
Request set_motion_state(int state);
Request set_gait(int gait_code);
Request velocity(double vx, double vy, double wz);  // m/s, m/s, rad/s, body frame
Request autonomous_charge(int value);

// "YYYY-MM-DD HH:MM:SS.mmm", local time zone.
std::string format_time(std::chrono::system_clock::time_point time);

// The JSON body of a request.
std::string serialize(
  const Request & request,
  std::chrono::system_clock::time_point time = std::chrono::system_clock::now());

// A message from the robot.
struct Message
{
  uint32_t type{0};
  uint32_t command{0};
  std::string time;
  nlohmann::json items = nlohmann::json::object();
};

// Parses a JSON body; nullopt (and `error`) when it is not a PatrolDevice message.
std::optional<Message> parse_message(const std::string & body, std::string * error = nullptr);

// The general call status response: Type/Command of the request, Items.ErrorCode.
struct Response
{
  uint32_t type{0};
  uint32_t command{0};
  int error_code{0};
  std::string error_message;
};

std::optional<Response> as_response(const Message & message);

// Text of a general error code (0xE001..0xE00B).
std::string error_code_text(int code);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__MESSAGES_HPP_
