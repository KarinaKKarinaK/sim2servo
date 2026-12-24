#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/clock.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/firmware.hpp"

namespace sim2servo {

struct MujocoBusOptions {
  // Extra transport delay added to every write, in seconds, on top of any actuator delay in the
  // model. Used to test that probe recovers a known delay.
  double command_delay = 0.0;
  // Wall-clock pacing. clock() then returns a steady clock whose sleep_until(t) first steps the
  // physics forward by the same amount of time and then sleeps until t. Used to measure loop
  // timing against the real clock (benchmarks/loop_bench.py) without hardware.
  bool realtime = false;
  // ActuatorID's firmware-emulating servo model in place of the model's actuators: each joint's
  // actuator becomes a torque motor driven by FirmwareLoop at 1 kHz, and the joint gets the
  // values' armature, damping (plus kemf, so MuJoCo integrates the back-EMF implicitly) and
  // friction loss. Every configured joint needs values; the model timestep must be 1 ms or 1 ms
  // divided by a whole number. The acceleration ramp then comes from the values' registers.
  std::optional<FirmwareValues> firmware;
};

// Bus backed by a MuJoCo model. Each configured joint needs a joint and an actuator of the same
// name. The run starts from the keyframe "home" if the model has one, with the joints set to
// their YAML home positions. By default simulated time is the clock: sleep_until() steps the
// physics, so a run is deterministic and faster than real time. Loop periods that are not a
// multiple of the physics timestep jitter by up to one timestep.
//
// A model calibrated by `sim2servo export` (ActuatorID values) loads like any other. Two things
// beyond plain MuJoCo: delayed actuators start with their history filled with the home command,
// and a joint with a numeric "sim2servo_acceleration_<joint>" has its commands ramped at that
// acceleration limit every physics step, as the servo firmware does.
class MujocoBus final : public Bus {
 public:
  MujocoBus(const RobotConfig& config, MujocoBusOptions options = {});
  ~MujocoBus() override;
  MujocoBus(const MujocoBus&) = delete;
  MujocoBus& operator=(const MujocoBus&) = delete;
  MujocoBus(MujocoBus&&) = delete;
  MujocoBus& operator=(MujocoBus&&) = delete;

  [[nodiscard]] std::size_t num_joints() const override;
  [[nodiscard]] std::size_t num_sensors() const override;
  void read(Reading& out) override;
  void write(const std::vector<double>& goal) override;
  [[nodiscard]] Clock& clock();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace sim2servo
