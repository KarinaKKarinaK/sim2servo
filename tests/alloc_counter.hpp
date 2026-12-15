#pragma once

#include <cstddef>

namespace sim2servo_test {

// Number of calls to the global operator new since the program started (tests only).
std::size_t allocation_count();

}  // namespace sim2servo_test
