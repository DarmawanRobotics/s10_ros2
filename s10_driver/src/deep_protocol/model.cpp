// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#include "deep_protocol/model.hpp"

#include <algorithm>
#include <cstdio>

namespace deep_protocol
{

namespace
{

// MotorStatus.Joint order (LeftFront, RightFront, LeftBack, RightBack) x (HipX, HipY, Knee,
// Wheel), named as in DEEP Robotics' URDF (deep_robotics_model).
std::vector<std::string> joint_names()
{
  std::vector<std::string> names;
  for (const char * leg : {"fl", "fr", "hl", "hr"}) {
    for (const char * joint : {"hipx", "hipy", "knee", "wheel"}) {
      names.push_back(std::string(leg) + "_" + joint + "_joint");
    }
  }
  return names;
}

const std::vector<ModelInfo> & models()
{
  static const std::vector<ModelInfo> table = [] {
      std::vector<ModelInfo> list;

      // Lynx S10 / S10 Pro: Software Development Guide V1.0.3-0.
      ModelInfo s10;
      s10.key = "s10";
      s10.name = "DEEP Robotics Lynx S10";
      s10.model_ids = {"CD1"};
      s10.soft_estop = -2;  // settable: Stand 1, Sit 4, Soft Emergency Stop -2
      s10.standing_states = {1, 17};
      s10.max_vx = 1.67;  // velocity command ranges of the guide
      s10.max_vy = 0.4;
      s10.max_wz = 1.0;
      s10.lidars = 1;  // the Pro has a second, rear LiDAR
      s10.joint_names = joint_names();
      list.push_back(s10);

      // Lynx M20 S: Software Development Guide V1.0.5-0.
      ModelInfo m20s;
      m20s.key = "m20s";
      m20s.name = "DEEP Robotics Lynx M20 S";
      m20s.model_ids = {"CA9C"};
      m20s.soft_estop = 2;  // settable: Stand 1, Joint Damping 2, Sit 4 (-2 is read-only)
      m20s.standing_states = {1, 17};  // 17: RL control, entered by itself after stand
      m20s.max_vx = 1.0;  // the guide gives no range: conservative values
      m20s.max_vy = 0.5;
      m20s.max_wz = 1.0;
      m20s.lidars = 2;
      m20s.joint_names = joint_names();
      list.push_back(m20s);

      return list;
    }();
  return table;
}

std::string hex(int value)
{
  char text[16];
  std::snprintf(text, sizeof(text), "0x%X", static_cast<unsigned>(value));
  return text;
}

}  // namespace

const ModelInfo * find_model(const std::string & key)
{
  for (const auto & model : models()) {
    if (model.key == key) {
      return &model;
    }
  }
  return nullptr;
}

std::vector<std::string> model_keys()
{
  std::vector<std::string> keys;
  for (const auto & model : models()) {
    keys.push_back(model.key);
  }
  return keys;
}

bool model_matches(const ModelInfo & model, const std::string & reported)
{
  return std::find(model.model_ids.begin(), model.model_ids.end(), reported) !=
         model.model_ids.end();
}

bool is_standing(const ModelInfo & model, int motion_state)
{
  return std::find(model.standing_states.begin(), model.standing_states.end(), motion_state) !=
         model.standing_states.end();
}

std::string motion_state_text(int state)
{
  switch (state) {
    case -2: return "soft emergency stop";
    case 0: return "idle";
    case 1: return "stand";
    case 2: return "joint damping";
    case 3: return "power-on damping";
    case 4: return "sit";
    case 5: return "zeroing";
    case 17: return "RL control";
    case 0x1001: return "damping sit";
    default: return "state " + std::to_string(state);
  }
}

std::string gait_text(int gait_code)
{
  switch (gait_code) {
    case 0x1001: return "basic";
    case 0x1002: return "high obstacle";
    case 0x1003: return "stair (regular)";
    case 0x3002: return "flat (navigation)";
    case 0x3003: return "stair (navigation)";
    default: return "gait " + hex(gait_code);
  }
}

std::string usage_mode_text(int mode)
{
  switch (mode) {
    case 0: return "regular";
    case 1: return "navigation";
    case 2: return "assist";
    default: return "mode " + std::to_string(mode);
  }
}

}  // namespace deep_protocol
