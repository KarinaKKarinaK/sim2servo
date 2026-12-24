#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/clock.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/firmware.hpp"
#include "sim2servo/loop.hpp"
#include "sim2servo/policy.hpp"
#include "sim2servo/probe.hpp"

namespace sim2servo {

// A robot config plus the bus and clock to drive it: simulated or real, same loop.
class Robot {
 public:
  // MuJoCo model from config.sim_model; command_delay adds a transport delay (seconds). With
  // realtime the loop is paced by the wall clock instead of running as fast as possible. With
  // firmware the joints run ActuatorID's firmware servo model (MujocoBusOptions::firmware).
  static Robot sim(RobotConfig config, double command_delay = 0.0, bool realtime = false,
                   std::optional<FirmwareValues> firmware = std::nullopt);
  // Servos on a serial port (Feetech or Dynamixel, from the config's bus type), steady clock.
  static Robot hardware(RobotConfig config, const std::string& port);

  // With config.realtime, run and probe first call setup_realtime on the calling thread; a step
  // that is not permitted prints a warning and the run goes on. On hardware both first move every
  // joint from where it rests to its home pose over kHomeSeconds and afterwards back to where it
  // rested; the bus switches the motors off when the robot is destroyed.
  LoopResult run(Policy& policy, double rate_hz, double duration_s);
  LoopResult run(Controller& controller, double rate_hz, double duration_s);
  ProbeResult probe(const ProbeOptions& options);
  static constexpr double kHomeSeconds = 3.0;
  [[nodiscard]] const RobotConfig& config() const { return *config_; }

 private:
  Robot() = default;
  void go_home();
  void go_back();
  std::vector<double> rest_;             // hardware: where the joints were before the first go_home
  std::unique_ptr<RobotConfig> config_;  // heap, so references held by the bus stay valid
  std::unique_ptr<Bus> bus_;
  std::unique_ptr<Clock> owned_clock_;
  Clock* clock_ = nullptr;
};

[[nodiscard]] bool has_mujoco();
[[nodiscard]] bool has_onnx();
[[nodiscard]] bool has_feetech();
[[nodiscard]] bool has_dynamixel();

}  // namespace sim2servo
