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

// Monotonic wall clock (std::chrono::steady_clock), zero at construction. On Linux sleep_until
// is clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME), so a preempted sleep still wakes at the
// deadline; elsewhere it is std::this_thread::sleep_until. With spin_s > 0 it sleeps until
// spin_s before the deadline and busy-waits the rest: less wake-up jitter, one core at 100% for
// that time. Off by default.
class SteadyClock final : public Clock {
 public:
  explicit SteadyClock(double spin_s = 0.0);
  [[nodiscard]] double now() const override;
  void sleep_until(double t) override;

 private:
  long long origin_ns_;
  long long spin_ns_;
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
