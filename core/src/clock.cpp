#include "sim2servo/clock.hpp"

#include <chrono>
#include <thread>

#if defined(__linux__)
#include <cerrno>
#include <ctime>
#endif

namespace sim2servo {
namespace {

long long steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// Sleeps until the steady_clock time `target_ns` (absolute).
void sleep_until_ns(long long target_ns) {
#if defined(__linux__)
  // steady_clock is CLOCK_MONOTONIC on Linux, so the two share a time base.
  timespec ts{};
  ts.tv_sec = static_cast<time_t>(target_ns / 1000000000LL);
  ts.tv_nsec = static_cast<long>(target_ns % 1000000000LL);
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
  }
#else
  std::this_thread::sleep_until(
      std::chrono::steady_clock::time_point(std::chrono::nanoseconds(target_ns)));
#endif
}

}  // namespace

SteadyClock::SteadyClock(double spin_s)
    : origin_ns_(steady_ns()), spin_ns_(spin_s > 0.0 ? static_cast<long long>(spin_s * 1e9) : 0) {}

double SteadyClock::now() const { return static_cast<double>(steady_ns() - origin_ns_) * 1e-9; }

void SteadyClock::sleep_until(double t) {
  const long long target = origin_ns_ + static_cast<long long>(t * 1e9);
  if (spin_ns_ == 0) {
    sleep_until_ns(target);
    return;
  }
  if (target - spin_ns_ > steady_ns()) sleep_until_ns(target - spin_ns_);
  while (steady_ns() < target) {
  }
}

}  // namespace sim2servo
