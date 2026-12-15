#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace sim2servo {

// Best effort, Linux only: lowers the USB serial adapter's latency for `port`. Sets the FTDI
// latency_timer to 1 ms (default 16) through sysfs when the adapter has one, and ASYNC_LOW_LATENCY
// through TIOCSSERIAL. Never throws; returns one line per step for the caller to log. Elsewhere
// it does nothing and returns no lines. `sysfs` is a parameter for tests.
std::vector<std::string> reduce_serial_latency(
    const std::string& port, const std::filesystem::path& sysfs = "/sys/bus/usb-serial/devices");

}  // namespace sim2servo
