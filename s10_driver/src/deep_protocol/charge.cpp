// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#include "deep_protocol/charge.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>

#include "deep_protocol/messages.hpp"

namespace deep_protocol
{

namespace
{

std::string seconds_text(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", std::max(0.0, value));
  return text;
}

// What ends a task the robot reports, after "hands off until it ends".
std::string ends_by(int charge)
{
  switch (charge) {
    case 1: return "; undock stops it";
    case 2:
    case 5: return "; undock leaves the dock";
    default: return "";
  }
}

}  // namespace

ChargeGuard::ChargeGuard(double settle_sec)
: settle_sec_(std::max(0.0, settle_sec))
{
}

void ChargeGuard::report(int charge, double now)
{
  if (charge < 0) {
    return;  // not reported: what is known stays
  }
  const bool was_running = charge_ > 0;
  charge_ = charge;
  if (charge > 0) {
    dock_held_ = false;  // the robot reports its task: the reports decide from here
    return;
  }
  if (was_running) {
    settle_end_ = now + settle_sec_;
  }
  if (dock_held_ && !dock_calling_ && now - dock_at_ > settle_sec_) {
    dock_held_ = false;  // idle all along: the dock call started no task
  }
}

void ChargeGuard::dock_sent(double now)
{
  dock_held_ = true;
  dock_calling_ = true;
  dock_at_ = now;
}

void ChargeGuard::dock_answered(bool refused, double now)
{
  dock_calling_ = false;
  if (refused) {
    dock_held_ = false;
    return;
  }
  dock_at_ = now;
}

void ChargeGuard::undock_accepted(double now)
{
  if (dock_held_ && charge_ < 0) {
    dock_held_ = false;
    settle_end_ = std::max(settle_end_, now + settle_sec_);
  }
}

ChargeTask ChargeGuard::task(double now) const
{
  if (charge_ > 0) {
    return ChargeTask::kRunning;
  }
  if (dock_held_ || dock_calling_) {
    return ChargeTask::kDockCalled;
  }
  if (now < settle_end_) {
    return ChargeTask::kSettling;
  }
  return ChargeTask::kNone;
}

std::string ChargeGuard::reason(double now) const
{
  switch (task(now)) {
    case ChargeTask::kRunning:
      if (charge_ == 4) {
        return "the vendor's charge task is in error: hands off until it is cleared with the "
               "vendor remote or app";
      }
      if (charge_ == 6) {
        return "the robot charges by cable: hands off until it reports idle";
      }
      if (charge_ > 6) {
        return "the robot reports " + charge_task_text(charge_) +
               ": hands off until it reports idle";
      }
      return "the vendor's auto-charge runs (" + charge_task_text(charge_) +
             "): hands off until it ends" + ends_by(charge_);
    case ChargeTask::kDockCalled:
      if (charge_ < 0) {
        return "dock called, the robot reports no charge state: hands off until undock";
      }
      return "dock called: hands off until the robot reports its charge task";
    case ChargeTask::kSettling:
      return "the vendor's charge task ended: hands off for " +
             seconds_text(settle_end_ - now) + " more";
    case ChargeTask::kNone:
    default:
      return "";
  }
}

std::string charge_task_text(int charge)
{
  switch (charge) {
    case 0: return "idle";
    case 1: return "docking";
    case 2: return "charging";
    case 3: return "undocking";
    case 4: return "error";
    case 5: return "on the dock, no current";
    case 6: return "charging by cable";
    default: return "Charge " + std::to_string(charge);
  }
}

bool charge_clear_allowed(int charge)
{
  return charge == kChargeIdle || charge == kChargeError;
}

bool charge_start_not_allowed(int error_code, const std::string & message)
{
  if (error_code == error_code::kNotAllowed) {
    return true;
  }
  if (error_code < 0) {
    return false;  // no answer
  }
  std::string lower;
  for (char ch : message) {
    lower += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return lower.find("not allowed operation") != std::string::npos;
}

std::vector<Fault> charge_faults(const std::vector<Fault> & faults)
{
  std::vector<Fault> out;
  for (const auto & f : faults) {
    if ((f.code & 0xFF00) == 0x9400) {
      out.push_back(f);
    }
  }
  return out;
}

std::string fault_status_text(const std::string & faults, const std::string & hands_off)
{
  return "fault: " + faults + (hands_off.empty() ? "" : "; control not held: " + hands_off);
}

}  // namespace deep_protocol
