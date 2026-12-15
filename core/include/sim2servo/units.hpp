#pragma once

#include <algorithm>
#include <cmath>

#include "sim2servo/config.hpp"

namespace sim2servo {

inline constexpr double kPi = 3.14159265358979323846;

// Servo encoder ticks to joint radians, using the joint's offset and sign.
inline double ticks_to_rad(int ticks, const JointConfig& j, int ticks_per_rev) {
  return j.sign * (ticks - j.offset) * 2.0 * kPi / ticks_per_rev;
}

// Joint radians to servo ticks, clamped to the encoder range [0, ticks_per_rev - 1].
inline int rad_to_ticks(double rad, const JointConfig& j, int ticks_per_rev) {
  const double ticks = j.offset + j.sign * rad * ticks_per_rev / (2.0 * kPi);
  return std::clamp(static_cast<int>(std::lround(ticks)), 0, ticks_per_rev - 1);
}

}  // namespace sim2servo
