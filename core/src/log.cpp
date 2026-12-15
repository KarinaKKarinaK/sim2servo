#include "sim2servo/log.hpp"

#include <iomanip>

namespace sim2servo {

void write_csv(const Log& log, std::ostream& out) {
  out << "t,t_command";
  for (const auto& j : log.joints) out << ",command_" << j;
  for (const auto& j : log.joints) out << ",angle_" << j;
  out << '\n' << std::setprecision(9);
  const std::size_t nj = log.joints.size();
  for (std::size_t k = 0; k < log.size(); ++k) {
    out << log.t_read[k] << ',' << log.t_write[k];
    for (std::size_t j = 0; j < nj; ++j) out << ',' << log.goal_at(k, j);
    for (std::size_t j = 0; j < nj; ++j) out << ',' << log.position_at(k, j);
    out << '\n';
  }
}

}  // namespace sim2servo
