#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace sim2servo {

struct DelayExport {
  double delay = 0.0;       // nominal delay written to each actuator, seconds
  double range_min = 0.0;   // randomization range, stored as custom numeric sim2servo_delay_range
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

}  // namespace sim2servo
