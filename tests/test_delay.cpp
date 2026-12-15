#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>

#include "sim2servo/delay.hpp"

namespace {

// Samples at `rate` for `seconds`.
std::vector<double> times(double rate, double seconds) {
  std::vector<double> t(static_cast<std::size_t>(rate * seconds));
  for (std::size_t i = 0; i < t.size(); ++i) t[i] = static_cast<double>(i) / rate;
  return t;
}

}  // namespace

TEST_CASE("step_onset recovers dead time with interpolation") {
  // Command at t = 0.1; the joint holds still for 35 ms, then moves at 1 rad/s.
  const auto t = times(100.0, 1.0);
  std::vector<double> x(t.size());
  for (std::size_t i = 0; i < t.size(); ++i) x[i] = std::max(0.0, t[i] - 0.135);
  CHECK(sim2servo::step_onset(t, x, 0.1, 0.0, 0.005) == Catch::Approx(0.040).margin(1e-9));
}

TEST_CASE("step_onset handles a negative step and returns NaN without motion") {
  const auto t = times(100.0, 1.0);
  std::vector<double> x(t.size(), 1.0);
  CHECK(std::isnan(sim2servo::step_onset(t, x, 0.1, 1.0, 0.005)));
  for (std::size_t i = 0; i < t.size(); ++i) x[i] = 1.0 - std::max(0.0, t[i] - 0.12);
  CHECK(sim2servo::step_onset(t, x, 0.1, 1.0, 0.01) == Catch::Approx(0.030).margin(1e-9));
}

TEST_CASE("xcorr_delay recovers a known delay from random steps") {
  const double rate = 100.0;
  const auto t = times(rate, 20.0);
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> level(-0.5, 0.5);
  std::vector<double> command(t.size());
  double value = 0.0;
  for (std::size_t i = 0; i < t.size(); ++i) {
    if (i % 37 == 0) value = level(rng);
    command[i] = value;
  }
  for (const std::size_t lag : {0U, 3U, 7U}) {
    std::vector<double> position(t.size(), command.front());
    for (std::size_t i = lag; i < t.size(); ++i) position[i] = command[i - lag];
    CHECK(sim2servo::xcorr_delay(t, command, position, 0.2) ==
          Catch::Approx(static_cast<double>(lag) / rate).margin(1e-9));
  }
}

TEST_CASE("summarize ignores NaN samples") {
  const auto s = sim2servo::summarize({0.02, std::nan(""), 0.04});
  CHECK(s.samples.size() == 2);
  CHECK(s.mean == Catch::Approx(0.03));
  CHECK(s.std == Catch::Approx(0.01));
  CHECK(s.min == 0.02);
  CHECK(s.max == 0.04);
  CHECK(std::isnan(sim2servo::summarize({}).mean));
}
