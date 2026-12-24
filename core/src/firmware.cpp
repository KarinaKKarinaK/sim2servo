#include "sim2servo/firmware.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace sim2servo {

namespace {

// Julia's sign: 0 at 0.
double sign(double x) { return x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0); }

}  // namespace

FirmwareLoop::FirmwareLoop(FirmwareValues values) : values_(std::move(values)) {
  if (values_.d_period < 1) throw std::invalid_argument("firmware: d_period must be at least 1");
  if (!(values_.counts > 0.0)) throw std::invalid_argument("firmware: counts must be positive");
  state_.resize(values_.joints.size());
  duty_.assign(values_.joints.size(), 0.0);
  for (std::size_t j = 0; j < values_.joints.size(); ++j) {
    const FirmwareJoint& v = values_.joints[j];
    if (v.delay < 0.0 || !std::isfinite(v.delay))
      throw std::invalid_argument("firmware: joint '" + v.joint + "' has a bad delay");
    if (v.torque_limit < 0) {
      throw std::invalid_argument("firmware: joint '" + v.joint + "' has a negative torque_limit");
    }
    const double ticks = v.delay / kFirmwareTick;
    State& s = state_[j];
    s.whole = static_cast<std::size_t>(std::floor(ticks + 1e-9));
    s.part = std::max(0.0, ticks - static_cast<double>(s.whole));
    if (s.part < 1e-9) s.part = 0.0;
    s.history.assign(s.whole + 2, 0.0);
  }
}

void FirmwareLoop::reset(const std::vector<double>& position) {
  if (position.size() != state_.size())
    throw std::invalid_argument("firmware: reset size mismatch");
  for (std::size_t j = 0; j < state_.size(); ++j) {
    state_[j].ramp_goal = position[j];
    state_[j].ramp_speed = 0.0;
    state_[j].last = 0.0;
    state_[j].change = 0.0;
  }
  ticks_ = 0;
  started_ = false;
}

void FirmwareLoop::tick(const double* goal, const double* position, const double* velocity,
                        double* torque) {
  const double h = kFirmwareTick;
  const double counts = values_.counts;
  const bool refresh = ticks_ % static_cast<std::uint64_t>(values_.d_period) == 0;
  for (std::size_t j = 0; j < state_.size(); ++j) {
    const FirmwareJoint& v = values_.joints[j];
    State& s = state_[j];
    // The acceleration ramp: this tick uses the goal reached so far, then moves it toward the
    // command as fast as it can while still able to stop on it.
    double ramped = goal[j];
    const double a = v.acceleration;
    if (std::isfinite(a)) {
      ramped = s.ramp_goal;
      const double gap = goal[j] - s.ramp_goal;
      const double wanted =
          sign(gap) * std::min(std::sqrt(2.0 * a * std::abs(gap)), std::abs(gap) / h);
      s.ramp_speed += std::clamp(wanted - s.ramp_speed, -a * h, a * h);
      s.ramp_goal += s.ramp_speed * h;
    }
    // The delay: before the first tick the goal is the first one.
    const std::size_t n = s.history.size();
    if (!started_) std::fill(s.history.begin(), s.history.end(), ramped);
    s.history[ticks_ % n] = ramped;
    const double recent = s.history[(ticks_ + n - s.whole) % n];
    double delayed = recent;
    if (s.part > 0.0) {
      const double w = 1.0 - s.part;
      delayed = (1.0 - w) * s.history[(ticks_ + n - s.whole - 1) % n] + w * recent;
    }
    // The loop, in whole encoder counts.
    const double raw = std::nearbyint(delayed * counts) - std::nearbyint(position[j] * counts);
    const double e =
        raw - std::clamp(raw, -static_cast<double>(v.dead_ccw), static_cast<double>(v.dead_cw));
    if (!started_) s.last = e;
    if (refresh) {
      s.change = e - s.last;
      s.last = e;
    }
    double out = v.p * e / 4.0 + v.d * s.change / 8.0;
    out += v.bias * sign(out);
    const double top = static_cast<double>(v.torque_limit);
    out = std::clamp(out, -top, top);
    duty_[j] = out / 1000.0;
    // The motor.
    const double wanted = v.tau * duty_[j] - v.kemf * velocity[j];
    torque[j] = std::isfinite(v.limit) ? std::clamp(wanted, -v.limit, v.limit) : wanted;
  }
  started_ = true;
  ++ticks_;
}

}  // namespace sim2servo
