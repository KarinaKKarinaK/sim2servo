#pragma once

namespace sim2servo {

// Time source for the control loop, in seconds. The loop never reads the system clock directly,
// so the same loop runs on hardware (SteadyClock), in simulation (MujocoBus steps physics in
// sleep_until) and in tests (ManualClock).
class Clock {
 public:
  Clock() = default;
  Clock(const Clock&) = delete;
  Clock& operator=(const Clock&) = delete;
  Clock(Clock&&) = delete;
  Clock& operator=(Clock&&) = delete;
  virtual ~Clock() = default;

  [[nodiscard]] virtual double now() const = 0;
  virtual void sleep_until(double t) = 0;
};

// Monotonic wall clock (std::chrono::steady_clock), zero at construction.
class SteadyClock final : public Clock {
 public:
  SteadyClock();
  [[nodiscard]] double now() const override;
  void sleep_until(double t) override;

 private:
  long long origin_ns_;
};

// Clock that only moves when told to. Used by tests to script read and compute durations.
class ManualClock final : public Clock {
 public:
  [[nodiscard]] double now() const override { return t_; }
  void sleep_until(double t) override {
    if (t > t_) t_ = t;
  }
  void advance(double dt) { t_ += dt; }

 private:
  double t_ = 0.0;
};

}  // namespace sim2servo
