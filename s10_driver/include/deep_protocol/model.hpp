// The DEEP Robotics models this protocol library knows, and their differences.
//
// Shared with the other DEEP Robotics driver repository (s10_ros2 / m20s_ros2): change both.
#ifndef DEEP_PROTOCOL__MODEL_HPP_
#define DEEP_PROTOCOL__MODEL_HPP_

#include <string>
#include <vector>

namespace deep_protocol
{

struct ModelInfo
{
  std::string key;                     // parameter value: "s10", "m20s"
  std::string name;                    // for logs and diagnostics
  std::vector<std::string> model_ids;  // BasicStatus "Model" of this robot
  int stand{1};                        // MotionParam: stand (then RL control by itself)
  int sit{4};                          // MotionParam: sit
  int soft_estop{0};                   // MotionParam: soft emergency stop / joint damping
  std::vector<int> standing_states;    // MotionState values once standing
  double max_vx{0.0};                  // m/s, the velocity command's range (or conservative)
  double max_vy{0.0};                  // m/s
  double max_wz{0.0};                  // rad/s
  int lidars{1};                       // LiDARs merged into /LIDAR/POINTS
  std::vector<std::string> joint_names;  // MotorStatus.Joint order, names of the URDF
};

// nullptr for an unknown key.
const ModelInfo * find_model(const std::string & key);

// Every known key, for error messages.
std::vector<std::string> model_keys();

// True when `reported` (BasicStatus "Model") belongs to `model`.
bool model_matches(const ModelInfo & model, const std::string & reported);

// True when `motion_state` (BasicStatus "MotionState") is one of the model's standing states.
bool is_standing(const ModelInfo & model, int motion_state);

// Texts of the status codes, for diagnostics.
std::string motion_state_text(int state);
std::string gait_text(int gait_code);
std::string usage_mode_text(int mode);

}  // namespace deep_protocol

#endif  // DEEP_PROTOCOL__MODEL_HPP_
