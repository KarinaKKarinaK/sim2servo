#pragma once

#include <cstddef>
#include <vector>

namespace sim2servo {

// One snapshot of the robot, joint order as in the robot YAML. Radians and radians per second.
struct Reading {
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> sensors;  // extra sensors named in the policy inputs (simulation only)
};

// Access to a set of position-controlled joints. FeetechBus and DynamixelBus talk to servos,
// MujocoBus to a simulation. Both are driven by the same loop.
class Bus {
 public:
  Bus() = default;
  Bus(const Bus&) = delete;
  Bus& operator=(const Bus&) = delete;
  Bus(Bus&&) = delete;
  Bus& operator=(Bus&&) = delete;
  virtual ~Bus() = default;

  [[nodiscard]] virtual std::size_t num_joints() const = 0;
  // Length of Reading::sensors, so the loop can size its buffers before the first tick.
  [[nodiscard]] virtual std::size_t num_sensors() const { return 0; }
  // Fills `out`; must not allocate once `out` has the right sizes.
  virtual void read(Reading& out) = 0;
  // Goal positions in radians, one per joint.
  virtual void write(const std::vector<double>& goal) = 0;
};

}  // namespace sim2servo
