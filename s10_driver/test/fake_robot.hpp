// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// A fake robot on 127.0.0.1 for the tests: plain TCP or TLS (a self-signed certificate made at
// test time), the heartbeat, the status reports, and the answers to calls.
#ifndef FAKE_ROBOT_HPP_
#define FAKE_ROBOT_HPP_

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/ssl.h>
#include <openssl/x509v3.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "deep_protocol/frame.hpp"
#include "deep_protocol/messages.hpp"

namespace deep_protocol_test
{

namespace dp = deep_protocol;

inline bool wait_for(const std::function<bool()> & done, std::chrono::milliseconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return done();
}

// A self-signed certificate for 127.0.0.1, written to a PEM file for tls_ca_file.
struct Certificate
{
  EVP_PKEY * key{nullptr};
  X509 * cert{nullptr};
  std::string pem_path;

  Certificate()
  {
    key = EVP_EC_gen("P-256");
    cert = X509_new();
    ASN1_INTEGER_set(X509_get_serialNumber(cert), 1);
    X509_gmtime_adj(X509_getm_notBefore(cert), -60);
    X509_gmtime_adj(X509_getm_notAfter(cert), 3600);
    X509_set_pubkey(cert, key);
    X509_NAME * name = X509_get_subject_name(cert);
    X509_NAME_add_entry_by_txt(
      name, "CN", MBSTRING_ASC, reinterpret_cast<const unsigned char *>("robot"), -1, -1, 0);
    X509_set_issuer_name(cert, name);
    X509V3_CTX ctx;
    X509V3_set_ctx_nodb(&ctx);
    X509V3_set_ctx(&ctx, cert, cert, nullptr, nullptr, 0);
    for (const auto & ext : {std::pair<int, const char *>{NID_subject_alt_name, "IP:127.0.0.1"},
        std::pair<int, const char *>{NID_basic_constraints, "critical,CA:TRUE"}})
    {
      X509_EXTENSION * e = X509V3_EXT_conf_nid(nullptr, &ctx, ext.first, ext.second);
      X509_add_ext(cert, e, -1);
      X509_EXTENSION_free(e);
    }
    X509_sign(cert, key, EVP_sha256());
    char path[] = "/tmp/deep_protocol_test_XXXXXX.pem";
    const int fd = mkstemps(path, 4);
    FILE * file = fdopen(fd, "w");
    PEM_write_X509(file, cert);
    fclose(file);
    pem_path = path;
  }

  ~Certificate()
  {
    std::remove(pem_path.c_str());
    X509_free(cert);
    EVP_PKEY_free(key);
  }
};

// One client at a time; answers every request but the velocity command (`answer`, `error_code`,
// or `respond`) and pushes the status reports after each heartbeat while `push_reports` is set:
// the basic status (`push_basic`, RL control, flat navigation gait, `usage_mode`, `charge`), a
// motion report at rest (`push_motion`), the device status, and the abnormal report with
// `fault` (`push_faults`).
class FakeRobot
{
public:
  // What the robot answers a request (respond).
  struct Answer
  {
    bool answer{true};
    int error_code{0};
    std::string error_message;  // "": "Success", or "No operation permission" for an error
    std::chrono::milliseconds delay{0};  // before the answer; the reports go on meanwhile
  };

  // A message the robot received, and when.
  struct Received
  {
    dp::Message message;
    std::chrono::steady_clock::time_point at;
  };

  explicit FakeRobot(const Certificate * tls)
  : tls_(tls)
  {
    listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
    socklen_t len = sizeof(addr);
    getsockname(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &len);
    port_ = ntohs(addr.sin_port);
    listen(listen_fd_, 4);
    if (tls_) {
      ctx_ = SSL_CTX_new(TLS_server_method());
      SSL_CTX_use_certificate(ctx_, tls_->cert);
      SSL_CTX_use_PrivateKey(ctx_, tls_->key);
    }
    thread_ = std::thread([this] {serve();});
  }

  ~FakeRobot()
  {
    running_ = false;
    thread_.join();
    close(listen_fd_);
    if (ctx_) {
      SSL_CTX_free(ctx_);
    }
  }

  FakeRobot(const FakeRobot &) = delete;
  FakeRobot & operator=(const FakeRobot &) = delete;

  int port() const {return port_;}

  int count(uint32_t type, uint32_t command)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    int n = 0;
    for (const auto & r : received_) {
      n += (r.message.type == type && r.message.command == command) ? 1 : 0;
    }
    return n;
  }

  std::optional<dp::Message> last(uint32_t type, uint32_t command)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = received_.rbegin(); it != received_.rend(); ++it) {
      if (it->message.type == type && it->message.command == command) {
        return it->message;
      }
    }
    return std::nullopt;
  }

  // Every message received so far, in order.
  std::vector<Received> received()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return received_;
  }

  // What the robot answers from now on (called on the robot's thread); unset: answer and
  // error_code.
  void respond(std::function<Answer(const dp::Message &)> handler)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    respond_ = std::move(handler);
  }

  // The reported Charge becomes `value` once `delay` has passed.
  void set_charge_after(int value, std::chrono::milliseconds delay)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    charge_next_ = value;
    charge_due_ = std::chrono::steady_clock::now() + delay;
  }

  std::atomic<bool> push_reports{true};
  std::atomic<bool> push_basic{true};
  std::atomic<bool> push_motion{false};
  std::atomic<bool> push_faults{false};
  std::atomic<int> usage_mode{dp::usage_mode::kNavigation};
  std::atomic<int> charge{0};
  std::atomic<int> fault{0};  // an active fault's code in the abnormal report (0: none)
  std::atomic<bool> answer{true};
  std::atomic<int> error_code{0};
  std::atomic<int> accepted{0};

private:
  bool write_bytes(SSL * ssl, int fd, const std::vector<uint8_t> & bytes)
  {
    if (ssl) {
      return SSL_write(ssl, bytes.data(), static_cast<int>(bytes.size())) > 0;
    }
    return send(fd, bytes.data(), bytes.size(), MSG_NOSIGNAL) ==
           static_cast<ssize_t>(bytes.size());
  }

  bool push(SSL * ssl, int fd, uint16_t id, const std::string & body)
  {
    return write_bytes(ssl, fd, dp::encode_message(id, body));
  }

  // The Charge to report now (a change of set_charge_after applies once due).
  int reported_charge()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (charge_next_ && std::chrono::steady_clock::now() >= charge_due_) {
      charge = *charge_next_;
      charge_next_.reset();
    }
    return charge;
  }

  Answer answer_for(const dp::Message & m)
  {
    std::function<Answer(const dp::Message &)> handler;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      handler = respond_;
    }
    if (handler && m.command != dp::command::kHeartbeat) {
      return handler(m);
    }
    Answer a;
    a.answer = answer;
    a.error_code = m.command == dp::command::kHeartbeat ? 0 : error_code.load();
    return a;
  }

  bool handle(SSL * ssl, int fd, uint16_t id, const dp::Message & m)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      received_.push_back({m, std::chrono::steady_clock::now()});
    }
    if (m.type == dp::type::kMotion && m.command == dp::command::kVelocity) {
      return true;  // no response frame
    }
    const auto a = answer_for(m);
    if (a.answer) {
      nlohmann::json body;
      body["PatrolDevice"] = {{"Type", m.type}, {"Command", m.command},
        {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"ErrorCode", a.error_code},
            {"ErrorMessage", !a.error_message.empty() ? a.error_message :
              a.error_code == 0 ? "Success" : "No operation permission"}}}};
      if (a.delay.count() > 0) {  // the reports go on meanwhile
        delayed_.push_back({std::chrono::steady_clock::now() + a.delay, id, body.dump()});
      } else if (!push(ssl, fd, id, body.dump())) {
        return false;
      }
    }
    if (m.type == dp::type::kHeartbeat && m.command == dp::command::kHeartbeat && push_reports) {
      nlohmann::json basic;
      basic["PatrolDevice"] = {{"Type", dp::type::kHeartbeat},
        {"Command", dp::command::kStatusReport}, {"Time", "2026-01-01 00:00:00"},
        {"Items", {{"BasicStatus", {{"MotionState", 17}, {"Gait", 12290}, {"HES", 0},
              {"ControlUsageMode", usage_mode.load()}, {"PowerManagement", 0},
              {"Sleep", false}, {"Model", "CD1"}, {"Version", "STD"},
              {"Charge", reported_charge()}}}}}};
      const std::string motion =
        R"({"PatrolDevice":{"Type":1048577,"Command":15728640,"Time":"2026-01-01 00:00:00",
        "Items":{"MotionStatus":{"LinearX":0,"LinearY":0,"AngularZ":0,"MotionState":17,
        "Gait":12290,"Height":0.385}}}})";
      nlohmann::json device;
      device["PatrolDevice"] = {{"Type", dp::type::kDevice},
        {"Command", dp::command::kStatusReport}, {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"BatteryList", {{{"Voltage", 76.0}, {"BatteryLevel", 55},
              {"battery_temperature", 30.0}, {"charge", false},
              {"serial", std::string(1500, 'S')}}}}}}}; // > 1000 bytes: two sub-packets
      nlohmann::json abnormal;
      abnormal["PatrolDevice"] = {{"Type", dp::type::kAbnormal},
        {"Command", dp::command::kStatusReport}, {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"ErrorList", nlohmann::json::array()}}}};
      if (fault != 0) {
        abnormal["PatrolDevice"]["Items"]["ErrorList"].push_back(
          {{"Code", fault.load()}, {"Name", "charge_arrival_timeout"}, {"Type", 1},
            {"Severities", nlohmann::json::array({4})}});
      }
      return (!push_basic || push(ssl, fd, 900, basic.dump())) &&
             (!push_motion || push(ssl, fd, 902, motion)) && push(ssl, fd, 901, device.dump()) &&
             (!push_faults || push(ssl, fd, 903, abnormal.dump()));
    }
    return true;
  }

  // Sends the delayed answers that are due.
  bool push_due(SSL * ssl, int fd)
  {
    const auto now = std::chrono::steady_clock::now();
    for (auto it = delayed_.begin(); it != delayed_.end(); ) {
      if (it->due > now) {
        ++it;
        continue;
      }
      if (!push(ssl, fd, it->id, it->body)) {
        return false;
      }
      it = delayed_.erase(it);
    }
    return true;
  }

  void serve()
  {
    while (running_) {
      pollfd pfd{listen_fd_, POLLIN, 0};
      if (poll(&pfd, 1, 50) != 1) {
        continue;
      }
      const int fd = accept(listen_fd_, nullptr, nullptr);
      if (fd < 0) {
        continue;
      }
      ++accepted;
      SSL * ssl = nullptr;
      if (ctx_) {
        ssl = SSL_new(ctx_);
        SSL_set_fd(ssl, fd);
        if (SSL_accept(ssl) != 1) {
          ERR_clear_error();
          SSL_free(ssl);
          close(fd);
          continue;
        }
      }
      dp::FrameParser parser;
      dp::MessageAssembler assembler;
      std::vector<uint8_t> buffer(8192);
      delayed_.clear();
      bool open = true;
      while (running_ && open) {
        open = push_due(ssl, fd);
        pollfd cfd{fd, POLLIN, 0};
        if (!open || (!(ssl && SSL_pending(ssl) > 0) && poll(&cfd, 1, 10) != 1)) {
          continue;
        }
        const long got = ssl ? SSL_read(ssl, buffer.data(), static_cast<int>(buffer.size())) :
          recv(fd, buffer.data(), buffer.size(), 0);
        if (got <= 0) {
          break;
        }
        parser.feed(buffer.data(), static_cast<std::size_t>(got));
        dp::Frame frame;
        std::string body;
        while (open && parser.next(frame)) {
          if (assembler.add(frame, body)) {
            if (const auto m = dp::parse_message(body)) {
              open = handle(ssl, fd, frame.message_id, *m);
            }
          }
        }
      }
      if (ssl) {
        SSL_free(ssl);
      }
      close(fd);
    }
  }

  const Certificate * tls_;
  SSL_CTX * ctx_{nullptr};
  int listen_fd_{-1};
  int port_{0};
  std::atomic<bool> running_{true};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<Received> received_;
  std::function<Answer(const dp::Message &)> respond_;
  std::optional<int> charge_next_;
  std::chrono::steady_clock::time_point charge_due_{};

  struct Delayed
  {
    std::chrono::steady_clock::time_point due;
    uint16_t id;
    std::string body;
  };
  std::vector<Delayed> delayed_;  // answers still to send (the robot's thread only)
};

}  // namespace deep_protocol_test

#endif  // FAKE_ROBOT_HPP_
