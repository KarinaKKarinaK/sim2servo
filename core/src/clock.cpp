#include "sim2servo/clock.hpp"

#include <chrono>
#include <thread>

namespace sim2servo {
namespace {

long long steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

SteadyClock::SteadyClock() : origin_ns_(steady_ns()) {}

double SteadyClock::now() const { return static_cast<double>(steady_ns() - origin_ns_) * 1e-9; }

void SteadyClock::sleep_until(double t) {
  const auto target = std::chrono::steady_clock::time_point(
      std::chrono::nanoseconds(origin_ns_ + static_cast<long long>(t * 1e9)));
  std::this_thread::sleep_until(target);
}

}  // namespace sim2servo
