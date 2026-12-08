// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
//
// The client against a fake robot on 127.0.0.1: plain TCP and TLS (a self-signed certificate
// made at test time), the heartbeat, the status reports, calls, link loss and reconnection.
#include <gtest/gtest.h>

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
#include <string>
#include <thread>
#include <vector>

#include "deep_protocol/charge.hpp"
#include "deep_protocol/client.hpp"
#include "deep_protocol/control.hpp"
#include "deep_protocol/frame.hpp"
#include "deep_protocol/messages.hpp"
#include "deep_protocol/model.hpp"

namespace dp = deep_protocol;
using namespace std::chrono_literals;

namespace
{

bool wait_for(const std::function<bool()> & done, std::chrono::milliseconds timeout)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    if (done()) {
      return true;
    }
    std::this_thread::sleep_for(10ms);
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

// One client at a time; answers every request but the velocity command and pushes the status
// reports after each heartbeat while `push_reports` is set: the basic status (`push_basic`,
// RL control, flat navigation gait, `usage_mode`, `charge`), a motion report at rest
// (`push_motion`) and the device status.
class FakeRobot
{
public:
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

  int port() const {return port_;}

  int count(uint32_t type, uint32_t command)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    int n = 0;
    for (const auto & m : received_) {
      n += (m.type == type && m.command == command) ? 1 : 0;
    }
    return n;
  }

  std::optional<dp::Message> last(uint32_t type, uint32_t command)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = received_.rbegin(); it != received_.rend(); ++it) {
      if (it->type == type && it->command == command) {
        return *it;
      }
    }
    return std::nullopt;
  }

  std::atomic<bool> push_reports{true};
  std::atomic<bool> push_basic{true};
  std::atomic<bool> push_motion{false};
  std::atomic<int> usage_mode{dp::usage_mode::kNavigation};
  std::atomic<int> charge{0};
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

  bool handle(SSL * ssl, int fd, uint16_t id, const dp::Message & m)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      received_.push_back(m);
    }
    if (m.type == dp::type::kMotion && m.command == dp::command::kVelocity) {
      return true;  // no response frame
    }
    if (answer) {
      nlohmann::json body;
      body["PatrolDevice"] = {{"Type", m.type}, {"Command", m.command},
        {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"ErrorCode", m.command == dp::command::kHeartbeat ? 0 : error_code.load()},
            {"ErrorMessage", error_code == 0 ? "Success" : "No operation permission"}}}};
      if (!push(ssl, fd, id, body.dump())) {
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
              {"Charge", charge.load()}}}}}};
      const std::string motion =
        R"({"PatrolDevice":{"Type":1048577,"Command":15728640,"Time":"2026-01-01 00:00:00",
        "Items":{"MotionStatus":{"LinearX":0,"LinearY":0,"AngularZ":0,"MotionState":17,
        "Gait":12290}}}})";
      nlohmann::json device;
      device["PatrolDevice"] = {{"Type", dp::type::kDevice},
        {"Command", dp::command::kStatusReport}, {"Time", "2026-01-01 00:00:00.000"},
        {"Items", {{"BatteryList", {{{"Voltage", 76.0}, {"BatteryLevel", 55},
              {"battery_temperature", 30.0}, {"charge", false},
              {"serial", std::string(1500, 'S')}}}}}}}; // > 1000 bytes: two sub-packets
      return (!push_basic || push(ssl, fd, 900, basic.dump())) &&
             (!push_motion || push(ssl, fd, 902, motion)) && push(ssl, fd, 901, device.dump());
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
      bool open = true;
      while (running_ && open) {
        pollfd cfd{fd, POLLIN, 0};
        if (!(ssl && SSL_pending(ssl) > 0) && poll(&cfd, 1, 50) != 1) {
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
  std::vector<dp::Message> received_;
};

dp::ClientConfig config_for(int port, bool tls)
{
  dp::ClientConfig config;
  config.transport.host = "127.0.0.1";
  config.transport.port = port;
  config.transport.tls = tls;
  config.transport.connect_timeout = 0.5;
  config.heartbeat_period = 0.1;
  config.link_timeout = 0.5;
  config.reconnect_period = 0.1;
  return config;
}

struct LinkLog
{
  std::mutex mutex;
  std::vector<std::pair<bool, std::string>> events;

  dp::Client::Callbacks callbacks()
  {
    dp::Client::Callbacks c;
    c.on_link = [this](bool up, const std::string & why) {
        std::lock_guard<std::mutex> lock(mutex);
        events.emplace_back(up, why);
      };
    return c;
  }

  std::size_t size()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return events.size();
  }
};

}  // namespace

TEST(Client, PlainTcpStateCallsAndVelocity)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_EQ(client.stream_description(), "TCP");
  ASSERT_TRUE(wait_for([&] {return client.state().have_device;}, 2000ms));
  const auto state = client.state();
  EXPECT_EQ(state.model, "CD1");
  EXPECT_EQ(state.usage_mode, 1);
  ASSERT_EQ(state.batteries.size(), 1u);
  EXPECT_DOUBLE_EQ(state.batteries[0].level, 55.0);
  EXPECT_EQ(state.batteries[0].serial.size(), 1500u);  // joined from two sub-packets

  const auto ok = client.call(dp::set_usage_mode(dp::usage_mode::kNavigation), 2.0);
  EXPECT_TRUE(ok.ok) << ok.message;
  EXPECT_EQ(ok.error_code, 0);
  const auto mode = robot.last(dp::type::kDevice, dp::command::kUsageMode);
  ASSERT_TRUE(mode.has_value());
  EXPECT_EQ(mode->items["Mode"], 1);

  robot.error_code = 0xE007;
  const auto denied = client.call(dp::set_motion_state(1), 2.0);
  EXPECT_FALSE(denied.ok);
  EXPECT_EQ(denied.error_code, 0xE007);

  EXPECT_TRUE(client.send(dp::velocity(0.2, 0.0, 0.1)));
  ASSERT_TRUE(
    wait_for(
      [&] {return robot.count(dp::type::kMotion, dp::command::kVelocity) == 1;}, 2000ms));
  EXPECT_DOUBLE_EQ(robot.last(dp::type::kMotion, dp::command::kVelocity)->items["X"], 0.2);
  EXPECT_GE(robot.count(dp::type::kHeartbeat, dp::command::kHeartbeat), 1);
  client.stop();
}

TEST(Client, CallWithoutAnswerTimesOut)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  robot.answer = false;
  const auto start = std::chrono::steady_clock::now();
  const auto r = client.call(dp::set_gait(dp::gait::kFlatNavigation), 0.3);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error_code, -1);
  EXPECT_NE(r.message.find("no answer"), std::string::npos) << r.message;
  EXPECT_LT(std::chrono::steady_clock::now() - start, 2s);
}

TEST(Client, StartWithoutRobotWaitsAndLogsOnce)
{
  int port = 0;
  {
    FakeRobot probe(nullptr);  // a port that is free once the probe is gone
    port = probe.port();
  }
  LinkLog log;
  dp::Client client(config_for(port, false), log.callbacks());
  client.start();
  std::this_thread::sleep_for(700ms);  // several attempts
  EXPECT_FALSE(client.linked());
  EXPECT_EQ(log.size(), 1u);
  EXPECT_FALSE(client.send(dp::velocity(0.1, 0.0, 0.0)));
  const auto r = client.call(dp::set_motion_state(1), 0.2);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.message, "no link to the robot");
  client.stop();
}

TEST(Client, LinkLossAndReconnect)
{
  FakeRobot robot(nullptr);
  LinkLog log;
  dp::Client client(config_for(robot.port(), false), log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  robot.push_reports = false;  // the robot stops reporting: link lost after link_timeout
  ASSERT_TRUE(wait_for([&] {return !client.linked();}, 3000ms));
  {
    std::lock_guard<std::mutex> lock(log.mutex);
    ASSERT_GE(log.events.size(), 2u);
    EXPECT_FALSE(log.events[1].first);
    EXPECT_NE(log.events[1].second.find("no status report"), std::string::npos);
  }
  robot.push_reports = true;
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_GE(robot.accepted.load(), 2);
  EXPECT_GE(client.reconnects(), 2u);
}

TEST(Client, ReportsCountOnTheirConnectionOnly)
{
  // A take needs the robot's state now: after a link loss, the basic status and the motion
  // report of the earlier connection no longer count, until they arrive again.
  FakeRobot robot(nullptr);
  robot.usage_mode = dp::usage_mode::kRegular;
  robot.push_motion = true;
  dp::Client client(config_for(robot.port(), false));
  client.start();
  const auto * s10 = dp::find_model("s10");
  ASSERT_NE(s10, nullptr);
  const auto plan = [&] {
      dp::TakeControlContext context;
      context.linked = client.linked();
      return dp::plan_take_control(client.state(), *s10, {0.3, 0.0, 0.0}, context);
    };
  ASSERT_TRUE(
    wait_for(
      [&] {
        const auto s = client.state();
        return client.linked() && s.have_basic && s.have_motion;
      }, 3000ms));
  EXPECT_TRUE(plan().take) << plan().reason;

  robot.push_basic = false;  // from the reconnect on: the device status only (the link is up)
  robot.push_motion = false;
  robot.push_reports = false;  // link lost after link_timeout
  ASSERT_TRUE(wait_for([&] {return !client.linked();}, 3000ms));
  robot.push_reports = true;
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  std::this_thread::sleep_for(300ms);  // device reports, nothing else
  ASSERT_TRUE(client.linked());
  EXPECT_FALSE(client.state().have_basic);
  EXPECT_FALSE(client.state().have_motion);
  EXPECT_EQ(plan().reason, "no basic status from the robot yet");

  robot.push_basic = true;
  ASSERT_TRUE(wait_for([&] {return client.state().have_basic;}, 2000ms));
  EXPECT_FALSE(client.state().have_motion);
  EXPECT_EQ(plan().reason, "no motion report from the robot yet");

  robot.push_motion = true;
  ASSERT_TRUE(wait_for([&] {return client.state().have_motion;}, 2000ms));
  EXPECT_TRUE(plan().take) << plan().reason;
  client.stop();
}

TEST(Client, ChargeTaskFromTheBasicStatusAndTheDockAnswer)
{
  // The guard follows the robot's Charge in the basic status; a Charge 1 the robot refuses
  // (0xE008: its task runs or is in error) releases the dock's hold, an accepted one keeps it
  // until the robot reports its task.
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked() && client.state().have_basic;}, 3000ms));
  const auto now = [] {
      return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    };
  dp::ChargeGuard guard(0.3);
  guard.report(client.state().charge, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kNone);

  guard.dock_sent(now());
  const auto accepted = client.call(dp::autonomous_charge(dp::charge::kStart), 2.0);
  ASSERT_TRUE(accepted.ok) << accepted.message;
  guard.dock_answered(!accepted.ok && accepted.error_code >= 0, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kDockCalled);
  const auto request = robot.last(dp::type::kCharge, dp::command::kCharge);
  ASSERT_TRUE(request.has_value());
  EXPECT_EQ(request->items["Charge"], 1);

  robot.charge = 1;  // the robot reports its task: going to the dock
  ASSERT_TRUE(wait_for([&] {return client.state().charge == 1;}, 2000ms));
  guard.report(client.state().charge, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kRunning);
  robot.charge = 0;  // cancelled: idle again
  ASSERT_TRUE(wait_for([&] {return client.state().charge == 0;}, 2000ms));
  guard.report(client.state().charge, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kSettling);
  EXPECT_TRUE(wait_for([&] {return guard.task(now()) == dp::ChargeTask::kNone;}, 2000ms));

  robot.error_code = 0xE008;  // "Not allowed operation"
  guard.dock_sent(now());
  const auto refused = client.call(dp::autonomous_charge(dp::charge::kStart), 2.0);
  EXPECT_FALSE(refused.ok);
  EXPECT_EQ(refused.error_code, 0xE008);
  guard.dock_answered(!refused.ok && refused.error_code >= 0, now());
  EXPECT_EQ(guard.task(now()), dp::ChargeTask::kNone);
  client.stop();
}

TEST(Client, StopSendsWhatIsQueued)
{
  FakeRobot robot(nullptr);
  dp::Client client(config_for(robot.port(), false));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_TRUE(client.send(dp::velocity(0.0, 0.0, 0.0)));
  client.stop();
  EXPECT_FALSE(client.linked());
  EXPECT_TRUE(
    wait_for(
      [&] {return robot.count(dp::type::kMotion, dp::command::kVelocity) == 1;}, 2000ms));
}

TEST(Client, TlsWithoutVerification)
{
  Certificate cert;
  FakeRobot robot(&cert);
  dp::Client client(config_for(robot.port(), true));
  client.start();
  ASSERT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
  EXPECT_NE(client.stream_description().find("TLS"), std::string::npos)
    << client.stream_description();
  EXPECT_TRUE(client.call(dp::set_usage_mode(1), 2.0).ok);
}

TEST(Client, TlsVerifiedWithTheRobotCertificate)
{
  Certificate cert;
  FakeRobot robot(&cert);
  auto config = config_for(robot.port(), true);
  config.transport.tls_verify = true;
  config.transport.tls_ca_file = cert.pem_path;
  dp::Client client(config);
  client.start();
  EXPECT_TRUE(wait_for([&] {return client.linked();}, 3000ms));
}

TEST(Client, TlsVerificationRejectsAnUnknownCertificate)
{
  Certificate cert;
  FakeRobot robot(&cert);
  auto config = config_for(robot.port(), true);
  config.transport.tls_verify = true;  // system CAs only: the self-signed certificate fails
  LinkLog log;
  dp::Client client(config, log.callbacks());
  client.start();
  ASSERT_TRUE(wait_for([&] {return log.size() == 1;}, 3000ms));
  EXPECT_FALSE(client.linked());
  std::lock_guard<std::mutex> lock(log.mutex);
  EXPECT_NE(log.events[0].second.find("TLS handshake"), std::string::npos)
    << log.events[0].second;
}
