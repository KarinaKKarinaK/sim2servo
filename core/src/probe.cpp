#include "sim2servo/probe.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <stdexcept>

#include "sim2servo/units.hpp"

namespace sim2servo {
namespace {

// Holds the start pose and steps one joint: +amplitude, -amplitude, ... every hold_s.
class StepController final : public Controller {
 public:
  StepController(const RobotConfig& config, std::size_t joint, const ProbeOptions& options)
      : config_(config), joint_(joint), options_(options) {}

  void update(double t, const Reading& reading, std::vector<double>& goal) override {
    if (!started_) {
      start_ = reading.position;
      t_start_ = t;
      started_ = true;
    }
    goal = start_;
    const auto k = static_cast<int>(std::floor((t - t_start_) / options_.hold_s));
    if (k >= 1) {
      const int step = std::min(k, options_.steps);
      const double sign = (step % 2 == 1) ? 1.0 : -1.0;
      const JointConfig& j = config_.joints[joint_];
      goal[joint_] = std::clamp(start_[joint_] + sign * options_.amplitude, j.min, j.max);
    }
  }

 private:
  const RobotConfig& config_;
  std::size_t joint_;
  ProbeOptions options_;
  bool started_ = false;
  double t_start_ = 0.0;
  std::vector<double> start_;
};

std::size_t pick_joint(const RobotConfig& config, const std::string& name) {
  if (!name.empty()) return config.joint_index(name);
  if (!config.policy.outputs.empty()) return config.joint_index(config.policy.outputs.front());
  return 0;
}

}  // namespace

void check_probe_options(const ProbeOptions& options) {
  if (options.steps < 1 || !(options.hold_s > 0.0) || !std::isfinite(options.hold_s) ||
      !(options.amplitude > 0.0) || !std::isfinite(options.amplitude)) {
    throw std::invalid_argument("probe: steps, hold_s and amplitude must be positive and finite");
  }
  check_loop_options({options.rate_hz, options.hold_s * (options.steps + 1)});
}

ProbeResult probe(Bus& bus, Clock& clock, const RobotConfig& config, const ProbeOptions& options) {
  check_probe_options(options);
  const std::size_t joint = pick_joint(config, options.joint);
  StepController controller(config, joint, options);
  LoopOptions loop;
  loop.rate_hz = options.rate_hz;
  loop.duration_s = options.hold_s * (options.steps + 1);

  ProbeResult result;
  result.robot = config.name;
  result.joint = config.joints[joint].name;
  result.rate_hz = options.rate_hz;
  result.run = run_loop(bus, clock, controller, config.joint_names(), loop);
  const Log& log = result.run.log;
  const std::size_t n = log.size();

  std::vector<double> x(n);
  for (std::size_t k = 0; k < n; ++k) x[k] = log.position_at(k, joint);

  // Ticks where the goal changes: each is one step command, written at t_write.
  std::vector<std::size_t> steps;
  for (std::size_t k = 1; k < n; ++k) {
    if (log.goal_at(k, joint) != log.goal_at(k - 1, joint)) steps.push_back(k);
  }
  if (steps.empty()) throw std::runtime_error("probe: no step was commanded (joint at its limit?)");

  // Threshold from the position noise while holding still before the first step.
  double threshold = options.threshold;
  if (threshold <= 0.0) {
    const std::size_t m = steps.front();
    double mean = 0.0;
    for (std::size_t k = 0; k < m; ++k) mean += x[k];
    mean /= static_cast<double>(m);
    double var = 0.0;
    for (std::size_t k = 0; k < m; ++k) var += (x[k] - mean) * (x[k] - mean);
    const double noise = std::sqrt(var / static_cast<double>(m));
    threshold = std::max(3.0 * noise, 1.5 * 2.0 * kPi / config.ticks_per_rev);
  }
  result.threshold = threshold;

  std::vector<double> onsets;
  for (std::size_t s = 0; s < steps.size(); ++s) {
    const std::size_t begin = steps[s];
    const std::size_t end = (s + 1 < steps.size()) ? steps[s + 1] : n;
    const std::vector<double> tw(log.t_read.begin() + static_cast<long>(begin),
                                 log.t_read.begin() + static_cast<long>(end));
    const std::vector<double> xw(x.begin() + static_cast<long>(begin),
                                 x.begin() + static_cast<long>(end));
    onsets.push_back(step_onset(tw, xw, log.t_write[begin], x[begin], threshold));
  }
  result.delay = summarize(onsets);
  const double half_period = 0.5 / options.rate_hz;
  result.range_min = std::max(0.0, result.delay.min - half_period);
  result.range_max = result.delay.max + half_period;
  return result;
}

void write_probe_toml(const ProbeResult& r, std::ostream& out) {
  const TimingStats& t = r.run.timing;
  out << std::setprecision(6);
  out << "# sim2servo probe result. Times in seconds.\n";
  out << "robot = \"" << r.robot << "\"\n";
  out << "joint = \"" << r.joint << "\"\n";
  out << "rate_hz = " << r.rate_hz << "\n";
  out << "threshold_rad = " << r.threshold << "\n\n";
  out << "[delay]\n";
  out << "mean = " << r.delay.mean << "\n";
  out << "std = " << r.delay.std << "\n";
  out << "min = " << r.delay.min << "\n";
  out << "max = " << r.delay.max << "\n";
  out << "samples = [";
  for (std::size_t i = 0; i < r.delay.samples.size(); ++i) {
    out << (i ? ", " : "") << r.delay.samples[i];
  }
  out << "]\n\n";
  out << "[randomization]\n";
  out << "delay_min = " << r.range_min << "\n";
  out << "delay_max = " << r.range_max << "\n\n";
  out << "[timing]\n";
  out << "ticks = " << t.ticks << "\n";
  out << "overruns = " << t.overruns << "\n";
  out << "period_mean = " << t.period_mean << "\n";
  out << "period_std = " << t.period_std << "\n";
  out << "period_min = " << t.period_min << "\n";
  out << "period_max = " << t.period_max << "\n";
  out << "read_mean = " << t.read_mean << "\n";
  out << "read_max = " << t.read_max << "\n";
  out << "write_mean = " << t.write_mean << "\n";
  out << "write_max = " << t.write_max << "\n";
}

}  // namespace sim2servo
