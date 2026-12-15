#pragma once

#include <ostream>

#include "sim2servo/loop.hpp"

namespace sim2servo {

// CSV with columns t, t_command, command_<joint>..., angle_<joint>... (seconds, radians).
// t is the read time, angle the reading at t, command the goal written right after it (at
// t_command). ActuatorID.jl reads the t, command_* and angle_* columns.
void write_csv(const Log& log, std::ostream& out);

}  // namespace sim2servo
