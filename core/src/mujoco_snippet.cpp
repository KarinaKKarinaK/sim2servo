#include <algorithm>
#include <cmath>
#include <sstream>

#include "sim2servo/mujoco_export.hpp"

namespace sim2servo {

int history_samples(double max_delay, double timestep) {
  if (max_delay <= 0.0) return 0;
  return static_cast<int>(std::ceil(max_delay / timestep)) + 2;
}

std::string delay_snippet(const DelayExport& spec, double timestep) {
  const int nsample = history_samples(std::max(spec.delay, spec.range_max), timestep);
  std::ostringstream out;
  out << "<!-- sim2servo: measured command-to-motion delay. Add the attributes to each actuator. "
         "-->\n";
  out << "<!-- delay=\"" << spec.delay << "\" nsample=\"" << nsample << "\" -->\n";
  out << "<custom>\n";
  out << "  <numeric name=\"sim2servo_delay_range\" data=\"" << spec.range_min << ' '
      << spec.range_max << "\"/>\n";
  out << "</custom>\n";
  return out.str();
}

}  // namespace sim2servo
