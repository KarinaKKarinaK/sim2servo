#pragma once

#include <filesystem>
#include <limits>
#include <string>
#include <vector>

namespace sim2servo {

struct DelayExport {
  double delay = 0.0;      // nominal delay written to each actuator, seconds
  double range_min = 0.0;  // randomization range, stored as custom numeric sim2servo_delay_range
  double range_max = 0.0;
  std::vector<std::string> actuators;  // empty: all actuators
};

// Number of history samples an actuator needs to support delays up to max_delay.
int history_samples(double max_delay, double timestep);

// MJCF text to paste by hand: actuator delay attributes plus the custom range.
std::string delay_snippet(const DelayExport& spec, double timestep);

// Loads model_in, sets delay and nsample on the actuators, adds the range, compiles to check it,
// and saves model_out. Throws std::runtime_error on MuJoCo errors.
void export_delay(const std::filesystem::path& model_in, const std::filesystem::path& model_out,
                  const DelayExport& spec);

// Fitted values of one joint from ActuatorID (one [[joint]] table of its .toml). SI units: N m/rad,
// N m s/rad, N m, s, kg m^2, rad/s^2.
struct ActuatorValues {
  std::string joint;
  double kp = 0.0;
  double kv = 0.0;
  double damping = 0.0;
  double friction = 0.0;
  double limit = 0.0;  // force (torque) limit
  double delay = 0.0;
  double armature = 0.0;
  double acceleration = std::numeric_limits<double>::infinity();  // inf: no limit
};

// Prefix of the custom numerics that hold acceleration limits: "sim2servo_acceleration_<joint>".
// MuJoCo has no actuator acceleration limit; MujocoBus reads these and ramps commands instead.
inline constexpr const char* kAccelerationPrefix = "sim2servo_acceleration_";

// Writes a calibrated copy of model_in, with the mapping of ActuatorID's sim.apply_values: for each
// actuator whose target joint has values, joint armature, damping and frictionloss; actuator
// gainprm[0] = kp, biasprm[1] = -kp, biasprm[2] = -kv, forcerange = +-limit; and if delay > 0,
// actuator delay with nsample = ceil(delay / timestep) + 1. A finite acceleration limit is stored
// as a custom numeric (kAccelerationPrefix). Returns the joints that got values, in actuator order.
// Throws if no actuator matched or MuJoCo fails.
std::vector<std::string> export_actuatorid(const std::filesystem::path& model_in,
                                           const std::filesystem::path& model_out,
                                           const std::vector<ActuatorValues>& values);

}  // namespace sim2servo
