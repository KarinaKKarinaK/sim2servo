#pragma once

#include <vector>

namespace sim2servo {

// Time from a step command to the first sample where the measured position has moved more than
// `threshold` from `x_before`, with the crossing linearly interpolated between samples.
// Returns NaN if the threshold is never crossed after t_command.
double step_onset(const std::vector<double>& t, const std::vector<double>& x, double t_command,
                  double x_before, double threshold);

// Lag in seconds that maximizes the cross-correlation of the first differences of command and
// position, searched over [0, max_lag], refined by a parabola through the peak. Assumes uniform
// sampling. Works for any command signal, but actuator lag (not only dead time) moves the peak,
// so on a real servo it reads larger than the onset delay.
double xcorr_delay(const std::vector<double>& t, const std::vector<double>& command,
                   const std::vector<double>& position, double max_lag);

struct DelaySummary {
  std::vector<double> samples;
  double mean = 0.0;
  double std = 0.0;
  double min = 0.0;
  double max = 0.0;
};

// Summary over finite samples; NaNs are dropped.
DelaySummary summarize(const std::vector<double>& samples);

}  // namespace sim2servo
