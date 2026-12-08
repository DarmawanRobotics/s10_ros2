// The byte stream to the robot's protocol server: TLS over TCP (port 30003, the robot's
// default) or plain TCP (when DEEP Robotics support turned the encryption off).
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#ifndef DEEP_PROTOCOL__TRANSPORT_HPP_
#define DEEP_PROTOCOL__TRANSPORT_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace deep_protocol
{

struct TransportConfig
{
  std::string host{"10.21.33.103"};
  int port{30003};
  bool tls{true};
  bool tls_verify{false};   // the robot's certificate is self-signed
  std::string tls_ca_file;  // with tls_verify: the CA (or the robot's certificate) to trust
  double connect_timeout{2.0};  // s
  double io_timeout{1.0};       // s, a blocked read or write gives up after this
};

class Stream
{
public:
  virtual ~Stream() = default;
  // Writes everything; false (and `error`) on failure.
  virtual bool write_all(const uint8_t * data, std::size_t size, std::string & error) = 0;
  // Reads what is there: > 0 bytes read, 0 nothing yet, < 0 closed or failed (`error`).
  virtual long read_some(uint8_t * data, std::size_t size, std::string & error) = 0;
  // Bytes already decrypted and buffered (TLS): read them without waiting on the socket.
  virtual bool has_buffered() const {return false;}
  virtual int fd() const = 0;
  // "TLSv1.3 TLS_AES_256_GCM_SHA384", "TCP"
  virtual std::string describe() const = 0;
};

// Connects (TCP, then the TLS handshake); nullptr and `error` on failure.
std::unique_ptr<Stream> connect_stream(const TransportConfig & config, std::string & error);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__TRANSPORT_HPP_
