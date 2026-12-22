#include "sim2servo/delay.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace sim2servo {

double step_onset(const std::vector<double>& t, const std::vector<double>& x, double t_command,
                  double x_before, double threshold) {
  if (t.size() != x.size()) throw std::invalid_argument("step_onset: t and x differ in length");
  for (std::size_t i = 1; i < t.size(); ++i) {
    if (t[i] < t_command) continue;
    const double d1 = std::abs(x[i] - x_before);
    if (d1 <= threshold) continue;
    // Interpolate the crossing between the previous sample and this one. If the previous sample
    // is before the command, use the command itself (t_command, x_before) as the previous point.
    double t0 = t[i - 1];
    double d0 = std::abs(x[i - 1] - x_before);
    if (t0 < t_command) {
      t0 = t_command;
      d0 = 0.0;
    }
    double crossing = t[i];
    if (d1 > d0 && d0 <= threshold) crossing = t0 + (threshold - d0) / (d1 - d0) * (t[i] - t0);
    return std::max(crossing, t_command) - t_command;
  }
  return std::numeric_limits<double>::quiet_NaN();
}

double xcorr_delay(const std::vector<double>& t, const std::vector<double>& command,
                   const std::vector<double>& position, double max_lag) {
  const std::size_t n = t.size();
  if (n < 4 || command.size() != n || position.size() != n) {
    throw std::invalid_argument("xcorr_delay: need at least 4 samples of equal length");
  }
  const double dt = (t.back() - t.front()) / static_cast<double>(n - 1);
  std::vector<double> dc(n - 1);
  std::vector<double> dp(n - 1);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    dc[i] = command[i + 1] - command[i];
    dp[i] = position[i + 1] - position[i];
  }
  const auto max_k = std::min(static_cast<std::size_t>(std::floor(max_lag / dt)), dc.size() - 2);
  std::vector<double> corr(max_k + 1, 0.0);
  for (std::size_t k = 0; k <= max_k; ++k) {
    for (std::size_t i = 0; i + k < dc.size(); ++i) corr[k] += dc[i] * dp[i + k];
  }
  const auto best = static_cast<std::size_t>(
      std::distance(corr.begin(), std::max_element(corr.begin(), corr.end())));
  double offset = 0.0;
  if (best > 0 && best < max_k) {
    const double a = corr[best - 1];
    const double b = corr[best];
    const double c = corr[best + 1];
    const double denom = a - 2.0 * b + c;
    if (denom != 0.0) offset = 0.5 * (a - c) / denom;
  }
  return (static_cast<double>(best) + offset) * dt;
}

DelaySummary summarize(const std::vector<double>& samples) {
  DelaySummary s;
  std::copy_if(samples.begin(), samples.end(), std::back_inserter(s.samples),
               [](double v) { return std::isfinite(v); });
  if (s.samples.empty()) {
    s.mean = s.std = s.min = s.max = std::numeric_limits<double>::quiet_NaN();
    return s;
  }
  const auto n = static_cast<double>(s.samples.size());
  s.mean = std::accumulate(s.samples.begin(), s.samples.end(), 0.0) / n;
  double var = 0.0;
  for (const double v : s.samples) var += (v - s.mean) * (v - s.mean);
  s.std = std::sqrt(var / n);
  const auto [lo, hi] = std::minmax_element(s.samples.begin(), s.samples.end());
  s.min = *lo;
  s.max = *hi;
  return s;
}

}  // namespace sim2servo
