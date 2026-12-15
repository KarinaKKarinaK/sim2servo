#pragma once

#include <filesystem>

#include "open_duck_controller.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/loop.hpp"

namespace sim2servo::open_duck {

struct WalkResult {
  double forward_m = 0.0;   // base (imu site) x displacement
  double sideways_m = 0.0;  // base y displacement
  double min_height_m = 0.0;
  double min_up_z = 0.0;  // lowest z component of the base up vector (1: upright)
  bool fell = true;       // height below 0.08 m or tilted more than 60 deg at any tick
  TimingStats timing;
};

// Runs the walking policy in MujocoBus through sim2servo's run_loop.
WalkResult walk(RobotConfig config, const std::filesystem::path& policy_path,
                const Options& options, double seconds);

}  // namespace sim2servo::open_duck
