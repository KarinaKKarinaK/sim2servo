#pragma once

#include <memory>
#include <string>

#include "sim2servo/bus.hpp"
#include "sim2servo/clock.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/loop.hpp"
#include "sim2servo/policy.hpp"
#include "sim2servo/probe.hpp"

namespace sim2servo {

// A robot config plus the bus and clock to drive it: simulated or real, same loop.
class Robot {
 public:
  // MuJoCo model from config.sim_model; command_delay adds a transport delay (seconds).
  static Robot sim(RobotConfig config, double command_delay = 0.0);
  // Feetech servos on a serial port, steady clock.
  static Robot hardware(RobotConfig config, const std::string& port);

  LoopResult run(Policy& policy, double rate_hz, double duration_s);
  ProbeResult probe(const ProbeOptions& options);
  [[nodiscard]] const RobotConfig& config() const { return *config_; }

 private:
  Robot() = default;
  std::unique_ptr<RobotConfig> config_;  // heap, so references held by the bus stay valid
  std::unique_ptr<Bus> bus_;
  std::unique_ptr<Clock> owned_clock_;
  Clock* clock_ = nullptr;
};

[[nodiscard]] bool has_mujoco();
[[nodiscard]] bool has_onnx();
[[nodiscard]] bool has_feetech();

}  // namespace sim2servo
