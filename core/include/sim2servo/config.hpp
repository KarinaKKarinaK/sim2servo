#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace sim2servo {

struct JointConfig {
  std::string name;
  int id = 0;             // servo ID on the bus
  int offset = 2048;      // encoder ticks at the joint's zero
  int sign = 1;           // +1 or -1, servo direction relative to the model joint
  double min = -3.14159;  // limits in radians, applied to every goal
  double max = 3.14159;
  double home = 0.0;  // start pose in radians
};

// Policy observation and action layout.
// inputs:  "position:<joint>", "velocity:<joint>", "action:<joint>" (last goal), "sensor:<name>"
//          "sensor:<name>[i]" is component i of a vector sensor (MuJoCo only; quote it in YAML)
// outputs: joint names; goal = home + action_scale * action, clamped to the joint limits.
struct PolicyIo {
  std::vector<std::string> inputs;
  std::vector<std::string> outputs;
  double action_scale = 1.0;
};

// The built-in excite controller (`run --policy excite`, see ExciteController).
struct ExciteConfig {
  double amplitude = 0.05;  // peak offset from home per joint, rad
};

struct RobotConfig {
  std::string name;
  std::string bus_type = "feetech";  // "feetech" or "dynamixel"
  int baudrate = 1000000;
  int ticks_per_rev = 4096;
  double rate_hz = 50.0;
  // Linux real-time setup before each run (mlockall, SCHED_FIFO, CPU pinning; see realtime.hpp).
  // A simulated robot with realtime set is also paced by the wall clock.
  bool realtime = false;
  int realtime_priority = 80;
  int realtime_cpu = -1;            // -1: the last core
  std::filesystem::path sim_model;  // absolute after loading
  std::vector<JointConfig> joints;
  PolicyIo policy;
  ExciteConfig excite;

  // Index of a joint by name; throws std::invalid_argument if absent.
  [[nodiscard]] std::size_t joint_index(const std::string& name) const;
  [[nodiscard]] std::vector<std::string> joint_names() const;
  // Names used by "sensor:<name>" inputs, in input order.
  [[nodiscard]] std::vector<std::string> sensor_names() const;
};

// Parses YAML text. Relative paths resolve against `base_dir`. Throws std::runtime_error with the
// offending key on invalid input.
RobotConfig parse_config(const std::string& yaml, const std::filesystem::path& base_dir = {});
RobotConfig load_config(const std::filesystem::path& path);

}  // namespace sim2servo
