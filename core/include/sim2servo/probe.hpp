#pragma once

#include <ostream>
#include <string>

#include "sim2servo/bus.hpp"
#include "sim2servo/clock.hpp"
#include "sim2servo/config.hpp"
#include "sim2servo/delay.hpp"
#include "sim2servo/loop.hpp"

namespace sim2servo {

struct ProbeOptions {
  std::string joint;       // empty: the first policy output, or the first joint
  double amplitude = 0.1;  // radians, steps alternate +amplitude and -amplitude around the start
  int steps = 6;
  double hold_s = 1.0;  // time before the first step and between steps
  double rate_hz = 100.0;
  double threshold = 0.0;  // radians; 0 picks max(3 x noise std, 1.5 encoder ticks)
};

struct ProbeResult {
  std::string robot;
  std::string joint;
  double rate_hz = 0.0;
  double threshold = 0.0;
  DelaySummary delay;      // command-to-motion onset per step
  double range_min = 0.0;  // randomization range: [min, max] widened by half a loop period
  double range_max = 0.0;
  LoopResult run;
};

// Holds every joint at its start position and steps one joint. Measures loop timing and the delay
// from each step's write to the first detected motion (see delay.hpp: step_onset).
// Throws std::invalid_argument for options probe cannot run with; Robot::probe calls it before
// moving the arm.
void check_probe_options(const ProbeOptions& options);

ProbeResult probe(Bus& bus, Clock& clock, const RobotConfig& config, const ProbeOptions& options);

// TOML with the delay, the randomization range and the loop timing.
void write_probe_toml(const ProbeResult& result, std::ostream& out);

}  // namespace sim2servo
