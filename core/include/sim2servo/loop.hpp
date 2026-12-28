#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "sim2servo/bus.hpp"
#include "sim2servo/clock.hpp"
#include "sim2servo/policy.hpp"

namespace sim2servo {

struct LoopOptions {
  double rate_hz = 50.0;
  double duration_s = 10.0;
};

// Everything the loop measured, one row per tick. Matrices are row-major, ticks x joints.
// t_read is the midpoint of the read call; t_write is when the write call returned.
struct Log {
  std::vector<std::string> joints;
  std::vector<double> t_read;
  std::vector<double> t_write;
  std::vector<double> position;
  std::vector<double> goal;
  // Extra sensors named in the policy inputs, ticks x sensors (simulation only; not in the CSV).
  std::vector<double> sensors;

  [[nodiscard]] std::size_t size() const { return t_read.size(); }
  [[nodiscard]] double position_at(std::size_t tick, std::size_t joint) const {
    return position[tick * joints.size() + joint];
  }
  [[nodiscard]] double goal_at(std::size_t tick, std::size_t joint) const {
    return goal[tick * joints.size() + joint];
  }
};

struct TimingStats {
  std::size_t ticks = 0;
  std::size_t overruns = 0;  // ticks whose work ran past the next deadline
  double period_mean = 0.0;  // seconds between consecutive tick starts
  double period_std = 0.0;   // jitter
  double period_min = 0.0;
  double period_max = 0.0;
  double read_mean = 0.0;
  double read_max = 0.0;
  double compute_mean = 0.0;
  double compute_max = 0.0;
  double write_mean = 0.0;
  double write_max = 0.0;
};

struct LoopResult {
  Log log;
  TimingStats timing;
};

// Runs read, update, write at a fixed rate on one thread. Deadlines are absolute (k / rate), so
// timing errors do not accumulate. After an overrun the loop skips to the next free deadline
// instead of running late ticks back to back, so a run with overruns has fewer ticks. The log is
// preallocated; nothing is written to disk inside the loop.
LoopResult run_loop(Bus& bus, Clock& clock, Controller& controller,
                    const std::vector<std::string>& joint_names, const LoopOptions& options);

// Throws std::invalid_argument unless rate_hz is positive and finite and duration_s is zero or
// positive and finite. run_loop calls it; Robot::run calls it before moving the arm home.
void check_loop_options(const LoopOptions& options);

// Per-phase durations and tick start times to TimingStats. Exposed for tests.
TimingStats compute_timing(const std::vector<double>& tick_starts, const std::vector<double>& reads,
                           const std::vector<double>& computes, const std::vector<double>& writes,
                           std::size_t overruns);

}  // namespace sim2servo
