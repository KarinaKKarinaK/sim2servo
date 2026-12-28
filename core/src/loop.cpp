#include "sim2servo/loop.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace sim2servo {
namespace {

void mean_max(const std::vector<double>& v, double& mean, double& max) {
  if (v.empty()) return;
  mean = std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
  max = *std::max_element(v.begin(), v.end());
}

}  // namespace

TimingStats compute_timing(const std::vector<double>& tick_starts, const std::vector<double>& reads,
                           const std::vector<double>& computes, const std::vector<double>& writes,
                           std::size_t overruns) {
  TimingStats s;
  s.ticks = tick_starts.size();
  s.overruns = overruns;
  if (tick_starts.size() >= 2) {
    std::vector<double> periods(tick_starts.size() - 1);
    for (std::size_t i = 0; i + 1 < tick_starts.size(); ++i) {
      periods[i] = tick_starts[i + 1] - tick_starts[i];
    }
    const auto n = static_cast<double>(periods.size());
    s.period_mean = std::accumulate(periods.begin(), periods.end(), 0.0) / n;
    double var = 0.0;
    for (const double p : periods) var += (p - s.period_mean) * (p - s.period_mean);
    s.period_std = std::sqrt(var / n);
    const auto [lo, hi] = std::minmax_element(periods.begin(), periods.end());
    s.period_min = *lo;
    s.period_max = *hi;
  }
  mean_max(reads, s.read_mean, s.read_max);
  mean_max(computes, s.compute_mean, s.compute_max);
  mean_max(writes, s.write_mean, s.write_max);
  return s;
}

void check_loop_options(const LoopOptions& options) {
  if (!(options.rate_hz > 0.0) || !std::isfinite(options.rate_hz)) {
    throw std::invalid_argument("run_loop: rate_hz must be positive and finite");
  }
  if (!(options.duration_s >= 0.0) || !std::isfinite(options.duration_s)) {
    throw std::invalid_argument("run_loop: duration_s must be zero or positive and finite");
  }
}

LoopResult run_loop(Bus& bus, Clock& clock, Controller& controller,
                    const std::vector<std::string>& joint_names, const LoopOptions& options) {
  check_loop_options(options);
  if (joint_names.size() != bus.num_joints()) {
    throw std::invalid_argument("run_loop: joint names do not match the bus");
  }
  const double period = 1.0 / options.rate_hz;
  const auto max_ticks = static_cast<std::size_t>(std::floor(options.duration_s * options.rate_hz));
  const std::size_t nj = bus.num_joints();
  const std::size_t ns = bus.num_sensors();

  LoopResult result;
  Log& log = result.log;
  log.joints = joint_names;
  log.t_read.reserve(max_ticks);
  log.t_write.reserve(max_ticks);
  log.position.reserve(max_ticks * nj);
  log.goal.reserve(max_ticks * nj);
  log.sensors.reserve(max_ticks * ns);
  std::vector<double> tick_starts;
  std::vector<double> reads;
  std::vector<double> computes;
  std::vector<double> writes;
  tick_starts.reserve(max_ticks);
  reads.reserve(max_ticks);
  computes.reserve(max_ticks);
  writes.reserve(max_ticks);

  Reading reading;
  reading.position.resize(nj);
  reading.velocity.resize(nj);
  reading.sensors.resize(ns);
  std::vector<double> goal(nj, 0.0);
  std::size_t overruns = 0;

  const double t0 = clock.now();
  std::size_t deadline = 0;  // index of the next deadline, t0 + deadline * period
  while (deadline < max_ticks) {
    clock.sleep_until(t0 + static_cast<double>(deadline) * period);
    const double start = clock.now();
    bus.read(reading);
    const double after_read = clock.now();
    controller.update(after_read - t0, reading, goal);
    const double after_compute = clock.now();
    bus.write(goal);
    const double after_write = clock.now();

    tick_starts.push_back(start - t0);
    reads.push_back(after_read - start);
    computes.push_back(after_compute - after_read);
    writes.push_back(after_write - after_compute);
    log.t_read.push_back(0.5 * (start + after_read) - t0);
    log.t_write.push_back(after_write - t0);
    log.position.insert(log.position.end(), reading.position.begin(), reading.position.end());
    log.goal.insert(log.goal.end(), goal.begin(), goal.end());
    log.sensors.insert(log.sensors.end(), reading.sensors.begin(), reading.sensors.end());

    ++deadline;
    const double next = t0 + static_cast<double>(deadline) * period;
    if (after_write > next) {
      ++overruns;
      deadline = static_cast<std::size_t>(std::ceil((after_write - t0) / period));
    }
  }
  result.timing = compute_timing(tick_starts, reads, computes, writes, overruns);
  return result;
}

}  // namespace sim2servo
