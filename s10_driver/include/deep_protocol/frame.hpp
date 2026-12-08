// Framing of the DEEP Robotics "Inspection Communication Protocol" (TCP/UDP, TLS/DTLS).
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// An APDU is a 16-byte header plus one ASDU (the JSON body):
//   0..3   sync EB 91 EB 90
//   4..5   ASDU length, little endian (at most 1000 bytes per frame)
//   6..7   message ID, little endian (the response repeats the request's)
//   8      ASDU format: 0x00 XML, 0x01 JSON
//   9      packet sequence number (sub-packets of one long ASDU: 0, 1, 2, ...)
//   10     protocol version 0x01
//   11..15 reserved, 0
#ifndef DEEP_PROTOCOL__FRAME_HPP_
#define DEEP_PROTOCOL__FRAME_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace deep_protocol
{

constexpr std::array<uint8_t, 4> kSync{0xEB, 0x91, 0xEB, 0x90};
constexpr std::size_t kHeaderSize = 16;
constexpr std::size_t kMaxPacketBody = 1000;     // per frame
constexpr std::size_t kMaxMessageBody = 65535;   // all sub-packets together
constexpr uint8_t kFormatXml = 0x00;
constexpr uint8_t kFormatJson = 0x01;
constexpr uint8_t kVersion = 0x01;

struct Frame
{
  uint16_t message_id{0};
  uint8_t format{kFormatJson};
  uint8_t sequence{0};
  uint8_t version{kVersion};
  std::string body;
};

// One frame: header + body (body at most kMaxPacketBody).
std::vector<uint8_t> encode_frame(const Frame & frame);

// A whole message: split into sub-packets of kMaxPacketBody with sequence 0, 1, ...
std::vector<uint8_t> encode_message(
  uint16_t message_id, const std::string & body, uint8_t format = kFormatJson);

// Cuts frames out of a byte stream; skips bytes before a sync word.
class FrameParser
{
public:
  void feed(const uint8_t * data, std::size_t size);
  // Pops the next complete frame; false when none is complete yet.
  bool next(Frame & out);
  void reset();
  std::size_t skipped_bytes() const {return skipped_;}

private:
  std::vector<uint8_t> buffer_;
  std::size_t skipped_{0};
};

// Joins the sub-packets of one message (same message ID, sequence 0, 1, ...). A message is
// complete when its joined body is valid JSON (the protocol has no "last packet" flag).
class MessageAssembler
{
public:
  // True when `frame` completes a message; the joined body goes to `body`.
  bool add(const Frame & frame, std::string & body);
  void reset();

private:
  bool active_{false};
  uint16_t message_id_{0};
  uint8_t next_sequence_{0};
  std::string joined_;
};

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__FRAME_HPP_
